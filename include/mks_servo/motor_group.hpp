// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 mks-servo-cpp contributors
//
// MotorGroup: ergonomic batch operations over N motors, where each motor
// owns its own Transport (the "N-motor, N-bus" topology — N independent
// USB-RS485 adapters, one per motor).
//
// Design choices:
//   - Non-owning. The group holds references to Motors that the caller
//     constructs and keeps alive elsewhere. This keeps lifetime explicit
//     and avoids forcing one ownership model on every user.
//   - Single-threaded by default. Dispatch sends frames sequentially on
//     the calling thread (~400 μs per frame at 256 kbaud → ~2.5 ms total
//     skew across 6 motors, invisible to Rubik's-style use cases). If you
//     need sub-ms cross-motor synchronisation, run one thread per motor
//     blocked on a shared barrier and release them simultaneously — that
//     pattern lives in user code, not here.
//   - No shared-bus support in v1. Multi-motor-on-one-bus requires HIL
//     validation across multiple motors, which we don't have hardware
//     for yet.
//   - Hot-path methods (dispatch/wait) do no allocation. setup-time
//     `add()` uses std::vector which may allocate, but that runs once.

#ifndef MKS_SERVO_MOTOR_GROUP_HPP
#define MKS_SERVO_MOTOR_GROUP_HPP

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <vector>

#include "mks_servo/motor.hpp"
#include "mks_servo/raw_driver.hpp"
#include "mks_servo/transport.hpp"

namespace mks_servo {

// A per-motor move target.
struct MoveSpec {
    double     angle_deg;
    MoveParams params;
};

class MotorGroup {
public:
    MotorGroup() = default;

    // Register a motor. The motor must outlive the group.
    void add(Motor& m) { slots_.push_back(Slot{&m}); }

    std::size_t size() const noexcept { return slots_.size(); }

    Motor&       operator[](std::size_t i)       noexcept { return *slots_[i].motor; }
    const Motor& operator[](std::size_t i) const noexcept { return *slots_[i].motor; }

    // ─── enable / disable ────────────────────────────────────────
    //
    // Enable or disable every motor. Stops at the first transport-level
    // failure to surface a hard error fast, since enable issues are
    // almost always wiring/power problems that affect everything.
    // Per-motor results land in `out_per_motor` if non-null
    // (caller-allocated buffer of at least size() elements).
    Result<bool> enable_all(bool on, Result<bool>* out_per_motor = nullptr) noexcept {
        Result<bool> worst;
        worst.value = true;
        for (std::size_t i = 0; i < slots_.size(); ++i) {
            const auto r = slots_[i].motor->enable(on);
            if (out_per_motor) out_per_motor[i] = r;
            if (!r.ok()) {
                worst = r;
                return worst;
            }
            if (!r.value) {
                worst.value    = false;
                worst.t_status = r.t_status;
            }
        }
        return worst;
    }

    // ─── dispatch_all (with ack, sequential) ─────────────────────
    //
    // Send a MOVE_ABS_AXIS to each motor and read the firmware's
    // "started" 1-byte ack inline. The ack consumes the first of the
    // two responses the firmware emits per move; the second ("complete")
    // is drained naturally by subsequent encoder polls.
    //
    // Why ack-reading is the default: a fully fire-and-forget dispatch
    // leaves two pending response frames per motor on the bus, which can
    // race against the first encoder polls in wait_all_settled and cause
    // ReadFailed when MAX_SCAN_BYTES is reached. Reading the started ack
    // is ~1 ms at 256 kbaud — well worth the reliability.
    //
    // Sequential skew across N motors at 256 kbaud is roughly:
    //   ~400 us (write)  +  ~1 ms (ack)  =  ~1.4 ms per motor.
    //
    // For applications that need true fire-and-forget (e.g. user-managed
    // bus state with their own drain step), call Motor::dispatch_write
    // directly via operator[].
    //
    // specs must point to at least size() MoveSpec entries.
    //
    // Per-motor results land in out_per_motor if non-null (caller-allocated
    // buffer of at least size() elements). The per-motor entry carries the
    // full Motor::write outcome — TransportError, ParseError, NotEnabled
    // (firmware ack=0x00, typically refused due to power / coil state /
    // stall latch), LimitExceeded, LimitWarned — rather than collapsing
    // everything to a single Transport-level status. This matters: a
    // firmware-refused MOVE is silently broken if not caught here, since
    // wait_all_settled would then time out polling a motor that never
    // received its command.
    //
    // Check the whole batch before dispatch. A rejected preflight cancels
    // all valid siblings. Once transmission begins, try every motor and
    // preserve individual ACK outcomes even if another motor fails.
    MotorStatusEx dispatch_all(const MoveSpec* specs,
                               MotorStatusEx* out_per_motor = nullptr) noexcept {
        if (size() && !specs) return MotorStatusEx::InvalidArg;
        auto status = MotorStatusEx::OK;
        for (std::size_t i = 0; i < size(); ++i) {
            auto& slot = slots_[i];
            const auto plan = slot.motor->prepare_absolute(specs[i].angle_deg, specs[i].params);
            slot.move = plan.value;
            slot.status = plan.status;
            if (out_per_motor)
                out_per_motor[i] = plan.ok() ? MotorStatusEx::Cancelled : plan.status;
            if (!plan.ok() && status == MotorStatusEx::OK) status = plan.status;
        }
        if (status != MotorStatusEx::OK) return status;
        for (std::size_t i = 0; i < size(); ++i) {
            auto& slot = slots_[i];
            const auto sent = slot.motor->send_prepared(slot.move);
            if (!sent.ok()) slot.status = sent.status;
            if (out_per_motor) out_per_motor[i] = slot.status;
            if (status == MotorStatusEx::OK ||
                (status == MotorStatusEx::LimitWarned && !sent.ok())) status = slot.status;
        }
        return status;
    }

    // Encoder-frame targets. Accept both legacy int32 arrays and full
    // int64 readings. The group owns its polling scratch space.
    template<class Count = std::int32_t>
    MotorStatusEx wait_all_settled(const Count* target_counts,
                                   std::int32_t tolerance_counts,
                                   std::uint64_t timeout_us,
                                   int consecutive_in_window = 2,
                                   std::uint64_t poll_interval_us = 50'000,
                                   MotorStatusEx* out_per_motor = nullptr) noexcept {
        static_assert(std::is_same_v<Count, std::int32_t> || std::is_same_v<Count, std::int64_t>);
        if ((size() && !target_counts) || tolerance_counts < 0 || consecutive_in_window <= 0)
            return MotorStatusEx::InvalidArg;
        for (std::size_t i = 0; i < size(); ++i) {
            if (!Motor::valid_encoder(target_counts[i])) return MotorStatusEx::InvalidArg;
            slots_[i].move.encoder_target = target_counts[i];
            slots_[i].status = MotorStatusEx::OK;
        }
        return wait_impl(tolerance_counts, timeout_us, consecutive_in_window,
                         poll_interval_us, out_per_motor);
    }

    // A runtime error during dispatch leaves accepted moves in flight.
    // The caller owns recovery. Wait only when all starts are confirmed.
    MotorStatusEx move_all(const MoveSpec* specs,
                           std::int32_t tolerance_counts = 32,
                           std::uint64_t timeout_us = 5'000'000,
                           int consecutive_in_window = 2,
                           std::uint64_t poll_interval_us = 50'000,
                           MotorStatusEx* out_per_motor = nullptr) noexcept {
        if (tolerance_counts < 0 || consecutive_in_window <= 0 || !timeout_us)
            return MotorStatusEx::InvalidArg;
        const auto ds = dispatch_all(specs, out_per_motor);
        if (ds != MotorStatusEx::OK && ds != MotorStatusEx::LimitWarned) return ds;
        const auto ws = wait_impl(tolerance_counts, timeout_us, consecutive_in_window,
                                  poll_interval_us, out_per_motor);
        return ws == MotorStatusEx::OK ? ds : ws;
    }

private:
    struct Slot {
        Motor* motor;
        Motor::PreparedMove move{};
        MotorStatusEx status = MotorStatusEx::OK;
        int in_window = 0;
    };
    std::vector<Slot> slots_;

    MotorStatusEx wait_impl(std::int32_t tolerance, std::uint64_t timeout_us, int needed,
                            std::uint64_t interval, MotorStatusEx* out) noexcept {
        const auto deadline = detail::deadline_after(timeout_us);
        auto remaining = size();
        for (auto& slot : slots_) slot.in_window = 0;
        auto failure = MotorStatusEx::OK;
        while (remaining > 0) {
            for (auto& slot : slots_) {
                if (slot.in_window == needed) continue;
                const auto budget = detail::remaining_us(deadline);
                if (!budget) { failure = MotorStatusEx::Timeout; break; }
                const auto r = slot.motor->raw().read_encoder_addition(budget);
                if (!detail::remaining_us(deadline)) { failure = MotorStatusEx::Timeout; break; }
                if (!r.ok()) {
                    failure = slot.status = Motor::io_error(r);
                    break;
                }
                const auto diff = r.value - slot.move.encoder_target;
                if (std::abs(diff) > tolerance) slot.in_window = 0;
                else if (++slot.in_window == needed) --remaining;
            }
            if (failure != MotorStatusEx::OK || !remaining) break;
            if (interval) Motor::sleep_us(std::min(interval, detail::remaining_us(deadline)));
        }
        for (std::size_t i = 0; i < size(); ++i) {
            auto& slot = slots_[i];
            if (slot.in_window != needed && slot.status != failure)
                slot.status = failure == MotorStatusEx::Timeout ?
                              MotorStatusEx::Timeout : MotorStatusEx::Cancelled;
            if (out) out[i] = slot.status;
        }
        if (failure == MotorStatusEx::OK) {
            for (auto& slot : slots_) slot.motor->raw().transport_drain_settle(20);
        }
        return failure;
    }
};

}  // namespace mks_servo

#endif  // MKS_SERVO_MOTOR_GROUP_HPP
