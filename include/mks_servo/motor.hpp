// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 mks-servo-cpp contributors
//
// Motor: Level 0 + Level 1 ergonomic API on top of RawDriver.
//
// The same role as `mks_servo.motor.Motor` in the Python reference:
//   - angle_deg ↔ encoder counts conversion (gear_ratio + origin_offset)
//   - write(angle) / read() / move_relative(delta)
//   - set_origin() / set_origin_offset_counts()
//   - optional soft limits on position and speed (in-memory, not persisted)
//   - blocking variants poll the encoder (NOT motor_status, which is
//     unreliable per HIL findings — see Python lib docstring)
//
// Design choices specific to C++:
//   - No exceptions: every method that can fail returns Result<T> or
//     Transport::Status.
//   - No allocation in the hot path.
//   - The mechanical config is value-typed (`Mechanical`) and copyable; a
//     full Profile (with YAML I/O) layers on top in a future header.

#ifndef MKS_SERVO_MOTOR_HPP
#define MKS_SERVO_MOTOR_HPP

#include <cmath>
#include <cstdint>
#include <ctime>

#include "mks_servo/protocol.hpp"
#include "mks_servo/raw_driver.hpp"
#include "mks_servo/transport.hpp"

namespace mks_servo {

inline constexpr std::int32_t ENCODER_COUNTS_PER_REV = 0x4000;  // 16384
inline constexpr std::int32_t ANGLE_ERROR_UNITS_PER_REV = 51200;

// What to do when a soft limit is exceeded.
enum class OnViolation : std::uint8_t {
    Reject,  // refuse the operation, return Status::LimitExceeded
    Clamp,   // silently clamp to the limit
    Warn,    // proceed but signal the violation via Status::LimitWarned
};

// Mechanical / configuration data. Mirrors the Python ProfileSection
// fields that are needed for math; full Profile lives elsewhere.
struct Mechanical {
    double       gear_ratio              = 1.0;    // motor_rev / output_rev
    std::int32_t origin_offset_counts    = 0;
};

struct PositionLimits {
    bool         enabled = false;
    double       min_deg = 0.0;
    double       max_deg = 0.0;
    OnViolation  policy  = OnViolation::Reject;
};

struct SpeedLimits {
    bool          enabled    = false;
    std::uint16_t max_rpm    = 0;
    OnViolation   policy     = OnViolation::Clamp;
};

// Move parameters with sensible defaults that match the Python lib.
struct MoveParams {
    std::uint16_t rpm = 300;
    std::uint8_t  acc = 50;
};

// Extended status enum for Motor-level operations: includes the
// soft-limit-related outcomes that don't exist at the Transport level.
enum class MotorStatusEx : std::uint8_t {
    OK              = 0,
    TransportError  = 1,
    ParseError      = 2,
    LimitExceeded   = 3,  // rejected by Reject policy
    LimitWarned     = 4,  // proceeded despite Warn policy
    Timeout         = 5,  // wait_until_idle gave up
    NotEnabled      = 6,  // command explicitly refused
    InvalidArg      = 7,
    DependencyFailed = 8,
    Cancelled       = 9,
    OriginUnknown   = 10,
};

template <typename T>
struct MResult {
    T              value   = T{};
    MotorStatusEx  status  = MotorStatusEx::OK;

    bool ok() const noexcept {
        return status == MotorStatusEx::OK || status == MotorStatusEx::LimitWarned;
    }
};

// ─── Motor ─────────────────────────────────────────────────────────
class Motor {
public:
    Motor(RawDriver& raw, Mechanical mech = {}) noexcept
        : raw_(raw)
        , mech_(mech) {}

    // ─── Configuration ─────────────────────────────────────────
    const Mechanical&     mechanical()      const noexcept { return mech_; }
    void set_mechanical(const Mechanical& m) noexcept { mech_ = m; }

    void set_gear_ratio(double r)                  noexcept { mech_.gear_ratio = r; }
    void set_origin_offset_counts(std::int32_t c)  noexcept { mech_.origin_offset_counts = c; }

    // Auto-clear stall protection on dispatch refusal.
    // If true, Motor::write detects when the firmware refuses a MOVE
    // (ack payload 0x00 — usually because stall protection latched),
    // confirms a stall before clearing protection and retrying once. The retry
    // result is what gets returned to the caller. Off by default so
    // applications make an explicit opt-in to silent recovery.
    bool auto_clear_protection() const noexcept { return auto_clear_protection_; }
    void set_auto_clear_protection(bool on) noexcept { auto_clear_protection_ = on; }

    const PositionLimits& position_limits() const noexcept { return pos_lim_; }
    void set_position_limits(double min_deg, double max_deg,
                             OnViolation policy = OnViolation::Reject) noexcept {
        pos_lim_.enabled = true;
        pos_lim_.min_deg = min_deg;
        pos_lim_.max_deg = max_deg;
        pos_lim_.policy  = policy;
    }
    void clear_position_limits() noexcept { pos_lim_.enabled = false; }

    const SpeedLimits&    speed_limits()    const noexcept { return spd_lim_; }
    void set_speed_limit_rpm(std::uint16_t max_rpm,
                             OnViolation policy = OnViolation::Clamp) noexcept {
        spd_lim_.enabled = true;
        spd_lim_.max_rpm = max_rpm;
        spd_lim_.policy  = policy;
    }
    void clear_speed_limit() noexcept { spd_lim_.enabled = false; }

    // ─── Conversions ───────────────────────────────────────────
    //
    // Two frames coexist after a SET_ZERO_POINT-based set_origin:
    //
    //  - The ENCODER FRAME: read_encoder_addition() returns a cumulative
    //    count that is NEVER reset by SET_ZERO_POINT. set_origin captures
    //    the encoder value at the moment of zeroing and stores it in
    //    mech_.origin_offset_counts; counts_to_angle subtracts it so
    //    m.read() returns 0 right after set_origin.
    //
    //  - The FIRMWARE FRAME: MOVE_ABS_AXIS targets are interpreted relative
    //    to the firmware's internal axis position, which SET_ZERO_POINT
    //    DOES reset to 0. So MOVE_ABS_AXIS(N) means "move to axis position
    //    N", where N=0 is wherever set_origin was called from.
    //
    // For a "move to angle X" operation we need:
    //   firmware_target_for(X) — what to send to MOVE_ABS_AXIS
    //   encoder_target_for(X)  — what the encoder will read when we get there
    // These differ by exactly mech_.origin_offset_counts.
    //
    // angle_to_counts / counts_to_angle below are inverses in the encoder
    // frame; they are kept for back-compat and diagnostics. Internal code
    // (Motor::write, dispatch_write, MotorGroup) uses firmware_target_for /
    // encoder_target_for explicitly to avoid frame ambiguity.

    // Counts to send to MOVE_ABS_AXIS for the requested angle. Independent
    // of origin_offset_counts because the firmware axis was zeroed by
    // set_origin and the angle is interpreted relative to that zero.
    std::int32_t firmware_target_for(double angle_deg) const noexcept {
        const double motor_deg = angle_deg * mech_.gear_ratio;
        const double counts    = motor_deg * ENCODER_COUNTS_PER_REV / 360.0;
        return static_cast<std::int32_t>(counts >= 0 ? counts + 0.5 : counts - 0.5);
    }

    // Expected encoder_addition reading when the motor reaches the
    // requested angle. Equals firmware_target_for(angle_deg) plus the
    // origin_offset_counts captured at set_origin time.
    std::int32_t encoder_target_for(double angle_deg) const noexcept {
        const std::int64_t target = static_cast<std::int64_t>(firmware_target_for(angle_deg))
                                  + static_cast<std::int64_t>(mech_.origin_offset_counts);
        return static_cast<std::int32_t>(target);
    }

    // Legacy: encoder-frame counts inverse of counts_to_angle. Kept so
    // existing user code that calls it directly keeps working. For
    // dispatching MOVE_ABS_AXIS, callers should use firmware_target_for
    // instead — angle_to_counts will produce wrong targets when offset != 0.
    std::int32_t angle_to_counts(double angle_deg) const noexcept {
        const double motor_deg = angle_deg * mech_.gear_ratio;
        const double counts    = motor_deg * ENCODER_COUNTS_PER_REV / 360.0;
        const std::int32_t rounded = static_cast<std::int32_t>(
            counts >= 0 ? counts + 0.5 : counts - 0.5);
        return static_cast<std::int32_t>(rounded - mech_.origin_offset_counts);
    }

    double counts_to_angle(std::int64_t counts) const noexcept {
        const double motor_counts = static_cast<double>(counts - mech_.origin_offset_counts);
        const double motor_deg    = motor_counts * 360.0 / ENCODER_COUNTS_PER_REV;
        return motor_deg / mech_.gear_ratio;
    }

    // ─── Level 0: write / read ─────────────────────────────────
    //
    // Move to an absolute output-axis angle. If blocking, polls the encoder
    // until the target is reached within `tolerance_counts`, or until
    // `timeout_us` elapses.
    //
    // Polling uses read_encoder_addition (safe during motion) — never
    // read_motor_status or read_speed_rpm (which sabotage closed-loop moves
    // when polled aggressively; see HIL findings in benchmark-mks-baseline).
    //
    // Default tolerance_counts=50 (~1.1°) matches the Python reference
    // and absorbs the firmware's transient overshoot at max acceleration
    // (HIL-measured ~3.5° peak at acc=255 before closed-loop convergence).
    // Tighter values like 16 (~0.35°) cause Motor::write blocking to wait
    // for full settle and time out for many users; pass a tighter value
    // explicitly only when you've verified the load + acc don't overshoot.
    MResult<bool> write(double         angle_deg,
                        MoveParams     mp                  = {},
                        bool           blocking            = true,
                        std::int32_t   tolerance_counts    = 50,   // ~1.1°
                        std::uint64_t  timeout_us          = 5'000'000) noexcept {
        MResult<bool> out;

        // Apply position policy (mutates angle_deg if Clamp).
        const auto pos_outcome = apply_position_policy(angle_deg);
        if (pos_outcome == MotorStatusEx::LimitExceeded) {
            out.status = MotorStatusEx::LimitExceeded;
            return out;
        }

        // Apply speed policy.
        std::uint16_t rpm = mp.rpm;
        const auto spd_outcome = apply_speed_policy(rpm);
        if (spd_outcome == MotorStatusEx::LimitExceeded) {
            out.status = MotorStatusEx::LimitExceeded;
            return out;
        }

        // Two targets — different frames. firmware_target is what
        // MOVE_ABS_AXIS understands (firmware axis position, zeroed by
        // SET_ZERO_POINT). encoder_target is what wait_for_position
        // compares against (encoder_addition, NOT reset by SET_ZERO_POINT).
        // They differ by origin_offset_counts; mixing them up after a
        // set_origin produces huge unintended moves.
        const std::int32_t firmware_target = firmware_target_for(angle_deg);
        const std::int32_t encoder_target  = encoder_target_for(angle_deg);
        // Use the ack-waiting MOVE: it reads the firmware's "started"
        // response (the 1st of two it emits per move). This leaves only
        // the "complete" response in the bus buffer, which drain_input on
        // the next transaction discards cleanly. Without this read, both
        // responses race against subsequent encoder polls and the scan
        // loop occasionally exceeds its byte budget under timing noise.
        // Users who need maximum dispatch speed can call dispatch_write()
        // and manage the bus state themselves.
        auto r = raw_.move_absolute_axis(firmware_target, rpm, mp.acc);
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        if (!r.value && auto_clear_protection_) {
            // A refusal alone does not establish a stall. Never reissue a
            // motion command after ambiguous feedback or a failed release.
            const auto stall = raw_.read_protect_status();
            if (!stall.ok() || !stall.value) {
                out.status = !stall.ok() ? io_error(stall) : MotorStatusEx::NotEnabled;
                return out;
            }
            const auto released = raw_.release_protection();
            if (!released.ok() || !released.value) {
                out.status = !released.ok() ? io_error(released) : MotorStatusEx::NotEnabled;
                return out;
            }
            sleep_us(200'000);
            r = raw_.move_absolute_axis(firmware_target, rpm, mp.acc);
            if (!r.ok()) {
                out.status = (r.t_status != Transport::Status::OK)
                    ? MotorStatusEx::TransportError
                    : MotorStatusEx::ParseError;
                return out;
            }
        }
        if (!r.value) {
            out.status = MotorStatusEx::NotEnabled;
            return out;
        }

        if (blocking) {
            const auto wait_status = wait_for_position(encoder_target,
                                                       tolerance_counts,
                                                       timeout_us);
            if (wait_status != MotorStatusEx::OK) {
                out.status = wait_status;
                return out;
            }
            // wait_for_position has its own settle_drain pass that absorbs
            // the firmware's trailing "complete" ack — no extra step needed.
        }

        out.value  = true;
        out.status = (pos_outcome == MotorStatusEx::LimitWarned
                   || spd_outcome == MotorStatusEx::LimitWarned)
                       ? MotorStatusEx::LimitWarned
                       : MotorStatusEx::OK;
        return out;
    }

    // Fire-and-forget move (no ack, no blocking wait). For RT use cases.
    Transport::Status dispatch_write(double angle_deg, MoveParams mp = {}) noexcept {
        // Clamp policy only; reject becomes a no-op here (no Result to signal).
        if (pos_lim_.enabled && pos_lim_.policy == OnViolation::Clamp) {
            if (angle_deg < pos_lim_.min_deg) angle_deg = pos_lim_.min_deg;
            if (angle_deg > pos_lim_.max_deg) angle_deg = pos_lim_.max_deg;
        }
        std::uint16_t rpm = mp.rpm;
        if (spd_lim_.enabled && rpm > spd_lim_.max_rpm
            && spd_lim_.policy == OnViolation::Clamp) {
            rpm = spd_lim_.max_rpm;
        }
        const std::int32_t firmware_target = firmware_target_for(angle_deg);
        return raw_.dispatch_move_absolute_axis(firmware_target, rpm, mp.acc);
    }

    MResult<double> read() noexcept {
        MResult<double> out;
        const auto r = raw_.read_encoder_addition();
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        out.value = counts_to_angle(r.value);
        return out;
    }

    // Following error in output-axis degrees (driver units → degrees).
    MResult<double> error() noexcept {
        MResult<double> out;
        const auto r = raw_.read_angle_error();
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        const double motor_deg = static_cast<double>(r.value) * 360.0
                                 / static_cast<double>(ANGLE_ERROR_UNITS_PER_REV);
        out.value = motor_deg / mech_.gear_ratio;
        return out;
    }

    MResult<bool> move_relative(double delta_deg,
                                MoveParams mp = {},
                                bool blocking = true,
                                std::int32_t tolerance_counts = 50,
                                std::uint64_t timeout_us = 5'000'000) noexcept {
        const auto current = read();
        if (!current.ok()) {
            MResult<bool> out;
            out.status = current.status;
            return out;
        }
        return write(current.value + delta_deg, mp, blocking,
                     tolerance_counts, timeout_us);
    }

    // Shortest-path variant of move_relative. Given a desired rotation
    // delta_deg, picks the equivalent rotation in [-180, 180] before
    // executing — so e.g. move_relative_shortest(+270°) actually rotates
    // -90°, ending up at the same orientation modulo 360°.
    //
    // ONLY safe when the motor's mechanical range is unbounded (no end
    // stops). If position limits are configured, those still apply to
    // the chosen (shorter) rotation; an absolute target outside the
    // limits will be Reject / Clamp / Warn per policy.
    //
    // Useful for cyclic / orientation tasks where what matters is the
    // final pose modulo 360°, not the path taken to get there (typical
    // for revolute joints, turret-style mechanisms, gripper rotation).
    MResult<bool> move_relative_shortest(double         delta_deg,
                                         MoveParams     mp                = {},
                                         bool           blocking          = true,
                                         std::int32_t   tolerance_counts  = 50,
                                         std::uint64_t  timeout_us        = 5'000'000) noexcept {
        // Wrap to [-180, 180]. fmod handles signs, then we shift by 180,
        // mod again, and subtract 180 to land in the symmetric range.
        double d = std::fmod(delta_deg + 180.0, 360.0);
        if (d < 0.0) d += 360.0;
        d -= 180.0;
        return move_relative(d, mp, blocking, tolerance_counts, timeout_us);
    }

    // ─── Origin ───────────────────────────────────────────────
    // Set the current physical position as the new zero (cmd 0x92).
    //
    // This is the "hard" variant: it writes the firmware's internal
    // absolute-position counter and persists in flash. Required before
    // MOVE_ABS_AXIS commands make sense in user-axis degrees, because
    // MOVE_ABS_AXIS targets are interpreted in the firmware's reference
    // frame — not the encoder accumulation register.
    //
    // After this call, the encoder addition value at this moment becomes
    // the new lib-side origin: m.read() will return ~0, and subsequent
    // counts_to_angle conversions are relative to that point. This matters
    // because SET_ZERO_POINT resets the FIRMWARE'S axis position, but
    // the encoder accumulation register (the one read_encoder_addition
    // reports) is NEVER reset by SET_ZERO_POINT — it keeps growing
    // monotonically from power-on. If we left the lib-side offset at 0
    // after a SET_ZERO_POINT that follows e.g. a long MOVE_SPEED rotation,
    // the two frames would diverge: m.read() would return a huge cumulative
    // angle while MOVE_ABS_AXIS targets would refer to a freshly-zeroed
    // axis. write(angle) would then compute angle_to_counts(read()+delta)
    // and dispatch nonsensical absolute targets. Capturing the encoder
    // here keeps everything consistent.
    //
    // The MKS firmware needs ~200 ms of settling time around flash writes
    // (matches the Python reference's handling). We sleep before, then
    // read the encoder post-write to capture the new origin.
    //
    // Caveat: origin_offset_counts is int32; if your application accumulates
    // more than ~130'000 motor revolutions without calling set_origin again
    // it will wrap. Call set_origin periodically in long-running rotational
    // applications, or use set_origin_soft if you only need a lib-side
    // origin shift without touching flash.
    MResult<bool> set_origin() noexcept {
        MResult<bool> out;
        sleep_us(200'000);
        auto r = raw_.set_zero_point();
        if (r.t_status == Transport::Status::ReadTimeout) {
            // Single retry, as the Python reference does.
            sleep_us(500'000);
            r = raw_.set_zero_point();
        }
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        if (!r.value) {
            out.status = MotorStatusEx::NotEnabled;
            return out;
        }
        sleep_us(200'000);
        // Capture the encoder reading post-SET_ZERO_POINT so the lib's
        // user frame is anchored at the moment of zeroing. If the read
        // fails we fall back to offset=0 (old behavior) — caller can
        // detect by checking m.read() after set_origin.
        auto e = raw_.read_encoder_addition();
        if (e.ok()) {
            mech_.origin_offset_counts = static_cast<std::int32_t>(e.value);
        } else {
            mech_.origin_offset_counts = 0;
        }
        out.value = true;
        return out;
    }

    // Software-only origin shift: captures the current encoder counts as
    // the new in-memory zero. Does NOT touch firmware. Use with caution —
    // MOVE_ABS_AXIS will still be interpreted in the firmware's frame, so
    // mixing this with absolute moves produces surprising results.
    MResult<bool> set_origin_soft() noexcept {
        MResult<bool> out;
        const auto r = raw_.read_encoder_addition();
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        mech_.origin_offset_counts = static_cast<std::int32_t>(r.value);
        out.value = true;
        return out;
    }

    // ─── Convenience pass-throughs ─────────────────────────────
    Result<bool> enable(bool on) noexcept { return raw_.enable(on); }
    RawDriver&   raw()           noexcept { return raw_; }

    // ─── Encoder-based idle wait (the only reliable signal) ────
    //
    // Polls read_encoder_addition until the value is within
    // `tolerance_counts` of `target_counts` for `consecutive_in_window`
    // consecutive reads (so a value drifting through the window doesn't
    // false-trigger). Returns Timeout if the window never holds.
    //
    // poll_interval_us throttles the gap between polls. There is no
    // universally-correct value — the right interval depends on the bus
    // baud rate (each encoder transact takes ~ FRAME_BYTES * 10 / baud
    // seconds). For 256k baud, 0 (back-to-back, ~1ms per poll) is both
    // safe and optimal. For 38400 baud you need ≥5 ms to avoid saturating
    // the firmware; users on default-baud setups should pass an explicit
    // value. Default is 0 since the lib targets 256k operation.
    //
    // settle_drain_ms: after the target is reached, drain the bus for up
    // to this many ms to absorb any pending "complete" ack from the
    // firmware. Default 15 ms is the empirically-measured ceiling for
    // the firmware's late-ack on FTDI (latency_timer=16ms bimodal,
    // worst-case ack at ~15.6 ms post-window). Chained MOVE_* calls
    // need this to avoid the next move picking up the stray ack as its
    // own response. Set to 0 if you'll handle drain yourself
    // (e.g. high-frequency pipelined use).
    MotorStatusEx wait_for_position(std::int32_t   target_counts,
                                    std::int32_t   tolerance_counts,
                                    std::uint64_t  timeout_us,
                                    int            consecutive_in_window = 2,
                                    std::uint64_t  poll_interval_us = 0,
                                    int            settle_drain_ms = 15) noexcept {
        const std::uint64_t deadline = monotonic_us() + timeout_us;
        int in_window = 0;
        // Tolerate up to 2 consecutive bus glitches before propagating —
        // back-to-back encoder polling occasionally races with a stray
        // "complete" ack frame from a previous move, which can produce a
        // transient ReadFailed at the transport layer even though the
        // motor itself is fine. A single failure was previously fatal,
        // making Motor::write blocking flaky right after aggressive
        // characterisation. The motor would land at target correctly but
        // the lib would still report TransportError. With this counter,
        // an isolated glitch is absorbed; a real bus failure (3+ in a row
        // at ~1 ms apart) still surfaces immediately.
        int consec_errors = 0;
        constexpr int MAX_CONSEC_ERRORS = 2;
        while (true) {
            const auto r = raw_.read_encoder_addition();
            if (!r.ok()) {
                if (++consec_errors > MAX_CONSEC_ERRORS) {
                    return (r.t_status != Transport::Status::OK)
                        ? MotorStatusEx::TransportError
                        : MotorStatusEx::ParseError;
                }
                if (monotonic_us() >= deadline) return MotorStatusEx::Timeout;
                // Small backoff helps the bus drain stray bytes before retry.
                sleep_us(2000);
                continue;
            }
            consec_errors = 0;
            const std::int64_t diff = r.value - target_counts;
            const std::int64_t adiff = diff < 0 ? -diff : diff;
            if (adiff <= tolerance_counts) {
                if (++in_window >= consecutive_in_window) {
                    if (settle_drain_ms > 0) {
                        raw_.transport_drain_settle(settle_drain_ms);
                    }
                    return MotorStatusEx::OK;
                }
            } else {
                in_window = 0;
            }
            if (monotonic_us() >= deadline) return MotorStatusEx::Timeout;
            if (poll_interval_us > 0) sleep_us(poll_interval_us);
        }
    }

private:
    template<class T>
    static MotorStatusEx io_error(const Result<T>& r) noexcept {
        return r.t_status == Transport::Status::OK
            ? MotorStatusEx::ParseError : MotorStatusEx::TransportError;
    }

    static std::uint64_t monotonic_us() noexcept {
        struct timespec ts;
        ::clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000ull
             + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ull;
    }

    static void sleep_us(std::uint64_t us) noexcept {
        struct timespec ts;
        ts.tv_sec  = static_cast<time_t>(us / 1'000'000ull);
        ts.tv_nsec = static_cast<long>((us % 1'000'000ull) * 1000ull);
        while (::nanosleep(&ts, &ts) != 0) {
            // EINTR: ts is updated with remaining time; loop.
        }
    }

    // Returns OK / LimitWarned / LimitExceeded. Mutates `angle_deg` on Clamp.
    MotorStatusEx apply_position_policy(double& angle_deg) const noexcept {
        if (!pos_lim_.enabled) return MotorStatusEx::OK;
        if (angle_deg >= pos_lim_.min_deg && angle_deg <= pos_lim_.max_deg) {
            return MotorStatusEx::OK;
        }
        switch (pos_lim_.policy) {
            case OnViolation::Reject: return MotorStatusEx::LimitExceeded;
            case OnViolation::Clamp:
                if (angle_deg < pos_lim_.min_deg) angle_deg = pos_lim_.min_deg;
                if (angle_deg > pos_lim_.max_deg) angle_deg = pos_lim_.max_deg;
                return MotorStatusEx::OK;
            case OnViolation::Warn:   return MotorStatusEx::LimitWarned;
        }
        return MotorStatusEx::OK;
    }

    // Returns OK / LimitWarned / LimitExceeded. Mutates `rpm` on Clamp.
    MotorStatusEx apply_speed_policy(std::uint16_t& rpm) const noexcept {
        if (!spd_lim_.enabled) return MotorStatusEx::OK;
        if (rpm <= spd_lim_.max_rpm) return MotorStatusEx::OK;
        switch (spd_lim_.policy) {
            case OnViolation::Reject: return MotorStatusEx::LimitExceeded;
            case OnViolation::Clamp:  rpm = spd_lim_.max_rpm; return MotorStatusEx::OK;
            case OnViolation::Warn:   return MotorStatusEx::LimitWarned;
        }
        return MotorStatusEx::OK;
    }

    RawDriver&     raw_;
    Mechanical     mech_{};
    PositionLimits pos_lim_{};
    SpeedLimits    spd_lim_{};
    bool           auto_clear_protection_ = false;
};

}  // namespace mks_servo

#endif  // MKS_SERVO_MOTOR_HPP
