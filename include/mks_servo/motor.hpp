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

#include <algorithm>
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
    std::int64_t origin_offset_counts    = 0;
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
        , mech_(mech)
        , firmware_origin_(mech.origin_offset_counts) {}

    // ─── Configuration ─────────────────────────────────────────
    const Mechanical&     mechanical()      const noexcept { return mech_; }
    void set_mechanical(const Mechanical& m) noexcept {
        mech_ = m;
        set_origin_offset_counts(m.origin_offset_counts);
    }

    void set_gear_ratio(double r)                  noexcept { mech_.gear_ratio = r; }
    // Caller asserts both zeros coincide at this encoder reading.
    void set_origin_offset_counts(std::int64_t c) noexcept {
        mech_.origin_offset_counts = firmware_origin_ = c;
        origin_known_ = true;
    }
    bool origin_known() const noexcept { return origin_known_ && valid_encoder(firmware_origin_); }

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
    // Absolute F5 targets and cumulative encoder readings can differ.
    // A soft zero changes only the user origin. A hard zero anchors both.
    struct PreparedMove {
        std::int32_t wire_counts{};
        std::int64_t encoder_target{};
        MoveParams params{};
    };

    // Pure preflight, including soft limits. Use this checked API for
    // motion planning. The scalar diagnostic helpers below ignore limits
    // and return zero when a conversion cannot be represented.
    MResult<PreparedMove> prepare_absolute(double angle, MoveParams mp = {}) const noexcept {
        return prepare(angle, mp, false, 0);
    }
    MResult<PreparedMove> prepare_relative(double delta, std::int64_t start,
                                           MoveParams mp = {}) const noexcept {
        return prepare(delta, mp, true, start);
    }

    std::int32_t firmware_target_for(double angle_deg) const noexcept {
        return prepare(angle_deg, {}, false, 0, false).value.wire_counts;
    }

    std::int64_t encoder_target_for(double angle_deg) const noexcept {
        return prepare(angle_deg, {}, false, 0, false).value.encoder_target;
    }

    // Legacy Q(angle) - offset, retained for source compatibility only.
    // This is neither a relative delta nor the inverse of counts_to_angle.
    std::int32_t angle_to_counts(double angle_deg) const noexcept {
        std::int64_t counts{};
        if (!valid_encoder(mech_.origin_offset_counts) || !quantize(angle_deg, counts)) return 0;
        counts -= mech_.origin_offset_counts;
        return fits_wire(counts) ? static_cast<std::int32_t>(counts) : 0;
    }

    double counts_to_angle(std::int64_t counts) const noexcept {
        const double diff = static_cast<double>(counts) - static_cast<double>(mech_.origin_offset_counts);
        return diff * 360.0 / ENCODER_COUNTS_PER_REV / mech_.gear_ratio;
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
        if (blocking && (tolerance_counts < 0 || !timeout_us))
            return {false, MotorStatusEx::InvalidArg};
        const auto move = prepare_absolute(angle_deg, mp);
        if (!move.ok()) return {false, move.status};
        auto result = send_prepared(move.value);
        if (!result.ok()) return result;
        if (blocking) {
            const auto status = wait_for_position(move.value.encoder_target, tolerance_counts, timeout_us);
            if (status != MotorStatusEx::OK) return {false, status};
        }
        return {true, move.status};
    }

private:
    friend class MotorGroup;

    MResult<bool> send_prepared(const PreparedMove& move) noexcept {
        MResult<bool> out;
        const auto firmware_target = move.wire_counts;
        const auto mp = move.params;
        const auto rpm = mp.rpm;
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

        return {true, MotorStatusEx::OK};
    }

public:
    // Fire-and-forget. Inspect prepare_absolute first for detailed status.
    Transport::Status dispatch_write(double angle_deg, MoveParams mp = {}) noexcept {
        const auto move = prepare_absolute(angle_deg, mp);
        if (!move.ok()) return Transport::Status::InvalidArg;
        return raw_.dispatch_move_absolute_axis(move.value.wire_counts,
                                                move.value.params.rpm, move.value.params.acc);
    }

    MResult<double> read() noexcept {
        if (!origin_known()) return {0, MotorStatusEx::OriginUnknown};
        if (!valid_ratio()) return {0, MotorStatusEx::InvalidArg};
        MResult<double> out;
        const auto r = raw_.read_encoder_addition();
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        out.value = counts_to_angle(r.value);
        if (!std::isfinite(out.value)) out.status = MotorStatusEx::InvalidArg;
        return out;
    }

    // Following error in output-axis degrees (driver units → degrees).
    MResult<double> error() noexcept {
        if (!valid_ratio()) return {0, MotorStatusEx::InvalidArg};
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
    // A missing acknowledgement can mean the device already changed
    // its zero. Never repeat the flash command on ambiguous feedback.
    MResult<bool> set_origin() noexcept {
        sleep_us(200'000);
        const auto r = raw_.set_zero_point();
        if (!r.ok()) {
            origin_known_ = false;
            return {false, io_error(r)};
        }
        if (!r.value) return {false, MotorStatusEx::NotEnabled};
        origin_known_ = false;
        sleep_us(200'000);
        const auto e = raw_.read_encoder_addition();
        if (!e.ok()) return {false, io_error(e)};
        set_origin_offset_counts(e.value);
        return {true, MotorStatusEx::OK};
    }

    // Shift user zero without changing the known firmware origin.
    MResult<bool> set_origin_soft() noexcept {
        if (!origin_known()) return {false, MotorStatusEx::OriginUnknown};
        MResult<bool> out;
        const auto r = raw_.read_encoder_addition();
        if (!r.ok()) {
            out.status = (r.t_status != Transport::Status::OK)
                ? MotorStatusEx::TransportError
                : MotorStatusEx::ParseError;
            return out;
        }
        mech_.origin_offset_counts = r.value;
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
    MotorStatusEx wait_for_position(std::int64_t   target_counts,
                                    std::int32_t   tolerance_counts,
                                    std::uint64_t  timeout_us,
                                    int            consecutive_in_window = 2,
                                    std::uint64_t  poll_interval_us = 0,
                                    int            settle_drain_ms = 15) noexcept {
        if (!valid_encoder(target_counts) || tolerance_counts < 0 ||
            consecutive_in_window <= 0 || settle_drain_ms < 0) return MotorStatusEx::InvalidArg;
        const auto deadline = detail::deadline_after(timeout_us);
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
        while (const auto budget = detail::remaining_us(deadline)) {
            const auto r = raw_.read_encoder_addition(budget);
            if (!detail::remaining_us(deadline)) return MotorStatusEx::Timeout;
            if (!r.ok()) {
                in_window = 0;
                if (++consec_errors > MAX_CONSEC_ERRORS) {
                    return (r.t_status != Transport::Status::OK)
                        ? MotorStatusEx::TransportError
                        : MotorStatusEx::ParseError;
                }
                // Small backoff helps the bus drain stray bytes before retry.
                sleep_us(std::min<std::uint64_t>(2000, detail::remaining_us(deadline)));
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
            if (poll_interval_us) sleep_us(std::min(poll_interval_us, detail::remaining_us(deadline)));
        }
        return MotorStatusEx::Timeout;
    }

private:
    template<class T>
    static MotorStatusEx io_error(const Result<T>& r) noexcept {
        return r.t_status == Transport::Status::OK
            ? MotorStatusEx::ParseError : MotorStatusEx::TransportError;
    }

    static bool valid_encoder(std::int64_t counts) noexcept {
        constexpr std::int64_t bound = std::int64_t{1} << 47;
        return counts >= -bound && counts < bound;
    }

    static bool fits_wire(std::int64_t n) noexcept { return n >= INT32_MIN && n <= INT32_MAX; }

    bool valid_ratio() const noexcept {
        return std::isfinite(mech_.gear_ratio) && mech_.gear_ratio > 0;
    }

    bool quantize(double angle, std::int64_t& counts) const noexcept {
        if (!valid_ratio() || !std::isfinite(angle)) return false;
        const auto n = std::round(static_cast<long double>(angle) * mech_.gear_ratio
                                  * ENCODER_COUNTS_PER_REV / 360.0L);
        // The largest possible difference between signed 48-bit readings.
        if (!std::isfinite(n) || std::abs(n) >= 0x1p48L) return false;
        counts = static_cast<std::int64_t>(n);
        return true;
    }

    MResult<PreparedMove> prepare(double angle, MoveParams mp, bool relative,
                                  std::int64_t start, bool limits = true) const noexcept {
        constexpr MResult<PreparedMove> invalid{{}, MotorStatusEx::InvalidArg};
        if (!origin_known()) return {{}, MotorStatusEx::OriginUnknown};
        if (!valid_ratio() || !std::isfinite(angle) || !valid_encoder(start)) return invalid;
        const double requested = relative ? counts_to_angle(start) + angle : angle;
        if (!std::isfinite(requested)) return invalid;
        double endpoint = requested;
        auto status = MotorStatusEx::OK;
        if (limits) {
            if (pos_lim_.enabled && (!std::isfinite(pos_lim_.min_deg) ||
                !std::isfinite(pos_lim_.max_deg) || pos_lim_.min_deg > pos_lim_.max_deg ||
                pos_lim_.policy > OnViolation::Warn)) return invalid;
            if (spd_lim_.enabled && spd_lim_.policy > OnViolation::Warn) return invalid;
            status = apply_position_policy(endpoint);
            if (status == MotorStatusEx::LimitExceeded) return {{}, status};
            const auto speed = apply_speed_policy(mp.rpm);
            if (speed == MotorStatusEx::LimitExceeded) return {{}, speed};
            if (speed == MotorStatusEx::LimitWarned) status = speed;
        }
        if (!mp.rpm || mp.rpm > 3000) return invalid;
        // An unclamped F4 is a pure delta. Only a clamped endpoint needs
        // converting back from the absolute user frame.
        const bool pure_delta = relative && endpoint == requested;
        std::int64_t counts{};
        if (!quantize(pure_delta ? angle : endpoint, counts)) return invalid;
        const auto target = counts + (pure_delta ? start : mech_.origin_offset_counts);
        const auto wire = target - (relative ? start : firmware_origin_);
        if (!valid_encoder(target) || !fits_wire(wire)) return invalid;
        return {{static_cast<std::int32_t>(wire), target, mp}, status};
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
    std::int64_t   firmware_origin_{};
    bool           origin_known_ = true;
    PositionLimits pos_lim_{};
    SpeedLimits    spd_lim_{};
    bool           auto_clear_protection_ = false;
};

}  // namespace mks_servo

#endif  // MKS_SERVO_MOTOR_HPP
