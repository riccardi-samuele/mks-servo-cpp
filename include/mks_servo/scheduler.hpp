// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 mks-servo-cpp contributors
//
// Scheduler: DAG-based execution of moves across multiple Motors on
// independent buses. Each Motor is driven by a dedicated worker thread
// that owns the bus for the lifetime of the Scheduler. Workers spin-wait
// on per-move dependencies, publish progress to shared cache-line-aligned
// state, and signal completion via atomics.
//
// The model is "submit then run":
//   1. Register each Motor with `add()`. A worker thread is spawned for it.
//   2. Build the move plan with `move(...)` and the fluent dependency
//      operators on the returned `MoveHandle`.
//   3. Call `run()` to release the workers and block until the plan
//      finishes (or any motor errors).
//
// Dependency primitives on `MoveHandle`:
//   - `.after(other)`               — wait for `other` to complete
//   - `.at_progress(other, frac)`   — wait until `other` reaches `frac` of
//                                     its commanded delta (encoder-based)
//   - `.at_time_after_start(other, ms)` — wait until `now() >= other.t_start + ms`
//   - `.at_time_before_end(other, ms)`  — wait until `now() >=
//                                          other.t_start + other.t_expected - ms`
//
// Default dependency: if a motor has multiple moves queued without
// explicit dependencies, each waits for the previous one ON THE SAME
// MOTOR to complete (FIFO per motor). Cross-motor moves with no explicit
// dependency run concurrently.
//
// Threading:
//   - One worker thread per registered Motor. Worker owns the Transport,
//     so no cross-thread bus contention is possible.
//   - Workers yield while dependencies are pending.
//   - Workers spin-poll their own encoder during a move (~1 ms per poll
//     at 256k baud); progress is published as a fraction in [0, 1].
//   - On error, the worker marks its move as failed and stops; the main
//     thread can call `abort()` to emergency-stop all motors.
//
// Performance notes:
//   - MoveState is alignas(64) to avoid false sharing between workers on
//     different motors.
//   - No allocation in the hot path; the move pool is reserved up-front.
//   - One condition-variable barrier per plan, outside the polling loop.

#ifndef MKS_SERVO_SCHEDULER_HPP
#define MKS_SERVO_SCHEDULER_HPP

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <ctime>
#include <memory>
#include <thread>
#include <vector>

#include "mks_servo/motor.hpp"
#include "mks_servo/raw_driver.hpp"

namespace mks_servo {

// ─── MotorProfile: per-motor timing tunables ────────────────────────
//
// Per-motor tuning. Users construct one and call sched.set_motor_profile(
// motor, profile) before submitting moves; the values are copied onto
// every MoveState the scheduler allocates for that motor at sched.move()
// time. Default-constructed values mirror the conservative library-wide
// defaults (designed for V1.0.8 SR_vFOC).
//
// Presets cover the HIL-validated configurations we've shipped:
//   * MotorProfile::for_v1_0_8_sr_vfoc()  — A's setup on 12V/5A
//   * MotorProfile::for_v1_0_9_sr_close() — B & C's setup on 12V/5A
struct MotorProfile {
    int    settle_drain_ms     = 30;       // bus cleanup after target
    int    predispatch_drain_ms = 5;       // defensive flush before dispatch
    int    inter_move_rest_us  = 100'000;  // post-move worker rest on this bus
    int    consecutive_in_window = 2;      // in-tol reads to declare complete
    double t_90deg_ms          = 0;        // measured; 0 = unknown

    // ── Empirically-validated presets ────────────────────────────────
    //
    // Numbers come from hil_inter_move_rest_sweep + a later EXTREME
    // settle/at_progress sweep + a 1000-move soak on the dev fleet.
    // V1.0.9 SR_CLOSE motors stayed reliable at inter_move_rest_us=5000
    // AND settle_drain_ms=5 (the firmware's late-ack window in SR_CLOSE
    // mode is far shorter than V1.0.8 — settle_drain=2 also passed the
    // soak at 0/50 fails, but 5 keeps a small safety margin against
    // edge motor/cable conditions). V1.0.8 SR_vFOC was not swept
    // explicitly (the swept fleet held V1.0.8 at default 100 ms while
    // varying V1.0.9 only) — keep the conservative default here until
    // a V1.0.8-specific sweep has been done.
    //
    // Sequential-chain pattern: combine the preset with
    // `.at_progress(prev, 0.90)` triggers instead of `.after(prev)` to
    // hide the settle window inside the next move's acceleration ramp.
    // Measured floor on B↔C 20-move chain: 40.3 ms/move = 806 ms wall
    // (theoretical floor 40 ms × 20 = 800 ms).

    static MotorProfile for_v1_0_9_sr_close() {
        MotorProfile p;
        p.settle_drain_ms      = 5;        // V1.0.9 late-ack arrives early
        p.predispatch_drain_ms = 5;
        p.inter_move_rest_us   = 5'000;    // 20× shorter than V1.0.8 default
        p.consecutive_in_window = 2;
        p.t_90deg_ms           = 40.0;     // HIL: 39.89 ms ± 0.025 (clean bench)
        return p;
    }

    static MotorProfile for_v1_0_8_sr_vfoc() {
        MotorProfile p;
        p.settle_drain_ms      = 30;
        p.predispatch_drain_ms = 5;
        p.inter_move_rest_us   = 100'000;  // V1.0.8 late-ack window unmeasured
        p.consecutive_in_window = 2;
        p.t_90deg_ms           = 43.0;     // HIL: 43.19 ms ± 0.49
        return p;
    }
};

// ─── Trigger kinds ──────────────────────────────────────────────────
enum class TriggerKind : std::uint8_t {
    None = 0,             // dispatch immediately (no dependency)
    AfterCompleted,       // wait for ref move to complete
    AtProgress,           // wait until ref move encoder reaches val (0..1)
    AtTimeAfterStart,     // wait until now() >= ref.t_start + val_ms
    AtTimeBeforeEnd,      // wait until now() >= ref.t_start + ref.t_expected - val_ms
};

enum class MoveStatus : std::uint8_t {
    Pending = 0,
    WaitingDeps,
    Dispatching,
    Polling,
    Completed,
    Failed,
};

// ─── MoveState: per-move shared state ───────────────────────────────
//
// Cache-line-aligned to keep one move's state isolated from another's
// when both are mutated by different threads in tight loops.
struct alignas(64) MoveState {
    // Static (set at submission)
    Motor*       motor       = nullptr;
    double       angle_deg   = 0;
    MoveParams   params{};
    std::int32_t tol_counts  = 50;
    int          consecutive_in_window = 2;  // require N in-tol reads before completing
    double       expected_duration_ms = 0;   // for AtTimeBeforeEnd
    int          settle_drain_ms = 30;       // bus cleanup after target reached
    int          predispatch_drain_ms = 5;   // defensive flush before dispatch
    int          inter_move_rest_us = 100'000; // post-move worker rest on this bus

    // FIFO ordering remains mandatory when a cross-bus trigger is installed.
    MoveState* previous = nullptr;
    unsigned visit = 0;  // iterative cycle check, used only before publication
    MotorStatusEx result = MotorStatusEx::OK;  // inspect after run()

    // Trigger condition (one ref + one value)
    TriggerKind  trigger_kind = TriggerKind::None;
    MoveState*   trigger_ref  = nullptr;
    double       trigger_val  = 0.0;

    // Live state (workers publish, scheduler/other workers consume)
    std::atomic<MoveStatus>     status{MoveStatus::Pending};
    std::atomic<double>         progress{0.0};      // [0..1] during Polling
    std::atomic<std::uint64_t>  t_start_us{0};      // when dispatch began
    std::atomic<std::uint64_t>  t_end_us{0};        // when target reached

    // Diagnostic timestamps (worker publishes for skew analysis)
    std::atomic<std::uint64_t>  t_pickup_us{0};      // worker picked up Pending
    std::atomic<std::uint64_t>  t_predrain_us{0};    // after predispatch drain
    std::atomic<std::uint64_t>  t_e0_read_us{0};     // after encoder read

    // Internal (set by submitter before run)
    std::int64_t e0_counts = 0;          // encoder at dispatch
    std::int64_t target_counts = 0;       // computed target encoder
};

// ─── MoveHandle: fluent dependency builder ──────────────────────────
class MoveHandle {
public:
    // Wait for the other move to complete before dispatching this one.
    MoveHandle& after(const MoveHandle& other) noexcept {
        state_->trigger_kind = TriggerKind::AfterCompleted;
        state_->trigger_ref  = reference(other);
        state_->trigger_val  = 0.0;
        return *this;
    }

    // Wait until the other move reaches `fraction` (0..1) of its
    // commanded delta. Encoder-based trigger.
    MoveHandle& at_progress(const MoveHandle& other, double fraction) noexcept {
        state_->trigger_kind = TriggerKind::AtProgress;
        state_->trigger_ref  = reference(other);
        state_->trigger_val  = fraction;
        return *this;
    }

    // Wait until `ms` milliseconds have elapsed since the other move's
    // dispatch start.
    MoveHandle& at_time_after_start(const MoveHandle& other, double ms) noexcept {
        state_->trigger_kind = TriggerKind::AtTimeAfterStart;
        state_->trigger_ref  = reference(other);
        state_->trigger_val  = ms;
        return *this;
    }

    // Wait until `ms` milliseconds before the other move's expected end
    // (i.e. start B early to hide A's settle inside B's acceleration).
    // Requires `expected_duration_ms` to be set on the ref (otherwise
    // behaves like at_time_after_start with 0).
    MoveHandle& at_time_before_end(const MoveHandle& other, double ms) noexcept {
        state_->trigger_kind = TriggerKind::AtTimeBeforeEnd;
        state_->trigger_ref  = reference(other);
        state_->trigger_val  = ms;
        return *this;
    }

    // Set the expected duration (used by at_time_before_end).
    // Normally populated from a MotorProfile but exposed for manual override.
    MoveHandle& with_expected_duration_ms(double ms) noexcept {
        state_->expected_duration_ms = ms;
        return *this;
    }

    // Access the underlying state (advanced use).
    const MoveState* state() const noexcept { return state_; }

private:
    friend class Scheduler;
    MoveHandle(MoveState* s, const std::shared_ptr<int>& plan) noexcept
        : plan_(plan), state_(s) {}
    MoveState* reference(const MoveHandle& other) const noexcept {
        return !plan_.expired() && plan_.lock() == other.plan_.lock()
            ? other.state_ : nullptr;
    }
    std::weak_ptr<int> plan_;
    MoveState* state_;
};

// ─── Scheduler ──────────────────────────────────────────────────────
class Scheduler {
public:
    // Create an empty scheduler.
    Scheduler() = default;

    // The scheduler owns live threads and cannot be copied or moved.
    Scheduler(const Scheduler&) = delete;
    Scheduler& operator=(const Scheduler&) = delete;

    ~Scheduler() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            shutdown_ = true;
        }
        changed_.notify_all();
        for (auto& w : workers_) if (w.joinable()) w.join();
    }

    // Register a motor with the scheduler. The motor must outlive the
    // scheduler. Spawns a worker thread for this motor.
    //
    // Re-registering the same Motor returns its existing index.
    std::size_t add(Motor& m) {
        for (std::size_t i = 0; i < motors_.size(); ++i)
            if (motors_[i] == &m) return i;
        const std::size_t idx = motors_.size();
        motors_.push_back(&m);
        per_motor_queues_.emplace_back();
        per_motor_last_state_.push_back(nullptr);
        per_motor_profile_.emplace_back();  // default profile
        // The worker uses motors_[idx] and per_motor_queues_[idx].
        workers_.emplace_back([this, idx, seen = generation_]{
            worker_loop(idx, seen);
        });
        return idx;
    }

    // Install a per-motor MotorProfile. Affects all subsequent
    // sched.move() calls for this motor; in-flight moves are unaffected.
    // The motor must already be registered via add().
    void set_motor_profile(Motor& m, const MotorProfile& p) {
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            if (motors_[i] == &m) { per_motor_profile_[i] = p; return; }
        }
        std::abort();  // caller bug: motor not registered
    }

    const MotorProfile& motor_profile(Motor& m) const {
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            if (motors_[i] == &m) return per_motor_profile_[i];
        }
        std::abort();
    }

    // Probe a motor: measure its real t_90deg motion-only time and
    // populate the per-motor profile's t_90deg_ms. Uses the historical
    // hil_envelope::ec_do_90deg methodology (single-tolerance check,
    // motion-only timing) so the number is directly comparable to the
    // baselines in memory.
    //
    // The motor MUST be enabled, calibrated and at a stable position
    // before calling. Shaft must be free to rotate ±90° from current.
    //
    // Returns the measured t_90deg in ms, or 0.0 on failure (in which
    // case the profile's t_90deg_ms is NOT updated).
    double probe_motor(Motor& m, int samples = 5,
                       std::uint16_t rpm = 2000,
                       std::uint8_t  acc = 255) {
        auto& raw = m.raw();
        double sum = 0;
        int ok = 0;
        for (int i = 0; i < samples; ++i) {
            auto e0 = raw.read_encoder_addition();
            if (!e0.ok()) return 0;
            const auto angle = ((i % 2) ? -90.0 : 90.0) / m.mechanical().gear_ratio;
            const auto plan = m.prepare_relative(angle, e0.value, {rpm, acc});
            if (plan.status != MotorStatusEx::OK || plan.value.params.rpm != rpm ||
                plan.value.wire_counts != ((i % 2) ? -4096 : 4096)) return 0;
            const auto delta = plan.value.wire_counts;
            const auto target = plan.value.encoder_target;
            const std::uint64_t t0 = now_us();
            auto disp = raw.move_relative_axis(delta, rpm, acc);
            if (!disp.ok() || !disp.value) return 0;
            const std::uint64_t deadline = t0 + 2'000'000ull;
            bool reached = false;
            while (now_us() < deadline) {
                auto e = raw.read_encoder_addition(detail::remaining_us(deadline));
                if (!e.ok()) break;
                const std::int64_t diff = e.value - target;
                const std::int64_t adiff = diff < 0 ? -diff : diff;
                if (adiff <= 50) { reached = true; break; }
            }
            const std::uint64_t t1 = now_us();
            raw.transport_drain_settle(15);
            if (!reached) return 0;
            sum += static_cast<double>(t1 - t0) / 1000.0;
            ++ok;
            // brief inter-probe rest so the firmware late-ack doesn't
            // leak into the next probe
            sleep_us(80'000);
        }
        if (ok == 0) return 0.0;
        const double mean = sum / ok;
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            if (motors_[i] == &m) {
                per_motor_profile_[i].t_90deg_ms = mean;
                return mean;
            }
        }
        return mean;
    }

    // Submit a move. Default dependency: the previous move on the SAME
    // motor (FIFO per motor). Override via `.after()`, `.at_progress()`,
    // etc. on the returned handle.
    MoveHandle move(Motor& motor, double angle_deg, MoveParams params,
                    std::int32_t tol_counts = 50) {
        // Find the motor's index
        std::size_t idx = SIZE_MAX;
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            if (motors_[i] == &motor) { idx = i; break; }
        }
        if (idx == SIZE_MAX) std::abort();  // caller bug: motor not registered

        if (!plan_) plan_ = std::make_shared<int>(0);  // identity only, no move ownership
        // Allocate a new MoveState in the pool
        pool_.emplace_back(std::make_unique<MoveState>());
        MoveState* s = pool_.back().get();
        s->motor      = &motor;
        s->angle_deg  = angle_deg;
        s->params     = params;
        s->tol_counts = tol_counts;
        // Apply per-motor profile to this move
        const auto& prof = per_motor_profile_[idx];
        s->settle_drain_ms       = prof.settle_drain_ms;
        s->predispatch_drain_ms  = prof.predispatch_drain_ms;
        s->inter_move_rest_us    = prof.inter_move_rest_us;
        s->consecutive_in_window = prof.consecutive_in_window;
        if (prof.t_90deg_ms > 0) {
            // expected_duration scales with abs angle (assuming linear time)
            const double abs_deg = angle_deg < 0 ? -angle_deg : angle_deg;
            s->expected_duration_ms = (abs_deg / 90.0) * prof.t_90deg_ms;
        }

        if (stack_.capacity() < pool_.size() - begin_) stack_.reserve(pool_.capacity());
        s->previous = per_motor_last_state_[idx];
        // Default dependency: previous move on same motor
        if (per_motor_last_state_[idx] != nullptr) {
            s->trigger_kind = TriggerKind::AfterCompleted;
            s->trigger_ref  = per_motor_last_state_[idx];
        }

        per_motor_queues_[idx].push_back(s);
        per_motor_last_state_[idx] = s;
        return MoveHandle{s, plan_};
    }

    // Set an expected duration for moves on this motor, used by
    // at_time_before_end. Typical value: t_90deg_ms × |angle/90|. Set
    // automatically below, but exposed for callers that want manual control.
    void set_expected_duration(MoveHandle& h, double ms) noexcept {
        h.state_->expected_duration_ms = ms;
    }

    // One submitting thread. Only abort() may run concurrently with run().
    // Workers acknowledge a generation only after dropping all queue references.
    MotorStatusEx run() noexcept {
        std::unique_lock<std::mutex> lock(mutex_);
        if (running_) return MotorStatusEx::InvalidArg;
        if (begin_ == pool_.size()) return MotorStatusEx::OK;
        MotorStatusEx outcome = MotorStatusEx::OK;
        if (cancelled_ || !valid_plan()) {
            outcome = cancelled_ ? MotorStatusEx::Cancelled : MotorStatusEx::InvalidArg;
            for (auto i = begin_; i < pool_.size(); ++i) fail(pool_[i].get(), outcome);
        } else {
            running_ = true;
            remaining_ = workers_.size();
            ++generation_;
            changed_.notify_all();
            changed_.wait(lock, [this]{ return remaining_ == 0; });
            for (auto i = begin_; i < pool_.size(); ++i) {
                const auto r = pool_[i]->result;
                if (r == MotorStatusEx::OK ||
                    (r == MotorStatusEx::LimitWarned && outcome != MotorStatusEx::OK)) continue;
                if (outcome == MotorStatusEx::OK || outcome == MotorStatusEx::LimitWarned
                    || outcome == MotorStatusEx::DependencyFailed) outcome = r;
            }
            if (cancelled_) {
                stop_buses();
                outcome = MotorStatusEx::Cancelled;
            }
        }
        clear_queues();
        running_ = false;
        changed_.notify_all();
        return outcome;
    }

    // Invalidates all handles. Only call between runs.
    void reset() noexcept {
        pool_.clear();
        clear_queues();
    }

    // Revoke pending dispatches. A command admitted before cancellation may
    // already be in flight. Wait for bus ownership before attempting F7.
    void abort() noexcept {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!running_) {
            cancelled_ = begin_ != pool_.size();
            stop_buses();
            return;
        }
        const auto active = generation_;
        cancelled_ = true;
        changed_.notify_all();
        changed_.wait(lock, [&]{ return !running_ || active != generation_; });
    }

    // Inspect after abort returns. An ACK alone cannot prove physical rest.
    bool stop_acknowledged() const noexcept { return stopped_; }

    std::size_t motor_count() const noexcept { return motors_.size(); }

private:
    static std::uint64_t now_us() noexcept {
        struct timespec ts;
        ::clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000ull
             + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ull;
    }

    static void sleep_us(std::uint64_t us) noexcept {
        struct timespec ts;
        ts.tv_sec  = static_cast<time_t>(us / 1'000'000ull);
        ts.tv_nsec = static_cast<long>((us % 1'000'000ull) * 1000ull);
        while (::nanosleep(&ts, &ts) != 0) {}
    }

    void clear_queues() noexcept {
        for (auto& q : per_motor_queues_) q.clear();
        for (auto& last : per_motor_last_state_) last = nullptr;
        plan_.reset();
        begin_ = pool_.size();
        cancelled_ = false;
    }

    void stop_buses() noexcept {
        stopped_ = true;
        for (auto* motor : motors_) {
            auto r = motor->raw().emergency_stop();
            if (!r.ok() || !r.value) stopped_ = false;
        }
    }

    bool valid_plan() noexcept {
        for (auto i = begin_; i < pool_.size(); ++i) {
            auto& m = *pool_[i];
            const double v = m.trigger_val;
            if (!std::isfinite(m.angle_deg) || m.tol_counts < 0 ||
                m.consecutive_in_window < 1 || m.inter_move_rest_us < 0 ||
                m.predispatch_drain_ms < 0 || m.settle_drain_ms < 0 ||
                !std::isfinite(v) || v < 0 || v > 1e12 ||
                (m.trigger_kind != TriggerKind::None && !m.trigger_ref) ||
                (m.trigger_kind == TriggerKind::AtProgress && v > 1)) return false;
            if (m.expected_duration_ms == 0)
                m.expected_duration_ms = std::abs(m.angle_deg) / 90.0 * 45.0;
            if (!std::isfinite(m.expected_duration_ms) ||
                m.expected_duration_ms < 0 || m.expected_duration_ms > 1e12) return false;
        }
        // Depth-first search over both incoming edges, without recursion.
        for (auto i = begin_; i < pool_.size(); ++i) {
            stack_.clear();
            stack_.push_back(pool_[i].get());
            while (!stack_.empty()) {
                auto* m = stack_.back();
                if (m->visit == 2) { stack_.pop_back(); continue; }
                m->visit = 1;
                auto* dep = m->previous;
                if (!dep || dep->visit == 2) dep = m->trigger_ref;
                if (!dep || dep->visit == 2) {
                    m->visit = 2;
                    stack_.pop_back();
                } else if (dep->visit == 1) {
                    return false;
                } else stack_.push_back(dep);
            }
        }
        return true;
    }

    static void fail(MoveState* s, MotorStatusEx error) noexcept {
        s->result = error;
        s->status.store(MoveStatus::Failed, std::memory_order_release);
    }

    void worker_loop(std::size_t idx, std::uint64_t seen) noexcept {
        std::uint64_t ready_at = 0;
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            changed_.wait(lock, [&]{ return shutdown_ || generation_ != seen; });
            if (shutdown_) return;
            seen = generation_;
            lock.unlock();
            for (auto* move : per_motor_queues_[idx]) {
                const auto now = now_us();
                if (now < ready_at) {
                    lock.lock();
                    changed_.wait_for(lock, std::chrono::microseconds(ready_at - now),
                                      [this]{ return cancelled_.load(); });
                    lock.unlock();
                }
                process_move(move);
                ready_at = now_us() + static_cast<std::uint64_t>(move->inter_move_rest_us);
            }
            lock.lock();
            if (--remaining_ == 0) changed_.notify_all();
        }
    }

    void process_move(MoveState* s) noexcept {
        s->t_pickup_us.store(now_us(), std::memory_order_release);
        s->status.store(MoveStatus::WaitingDeps, std::memory_order_release);

        // 1. Resolve trigger
        if (!wait_for_trigger(s)) {
            fail(s, cancelled_ ? MotorStatusEx::Cancelled : MotorStatusEx::DependencyFailed);
            return;
        }

        s->status.store(MoveStatus::Dispatching, std::memory_order_release);

        // 2. Read e0, compute target. Drain defensively first to catch
        // any stray late ack the previous move's post-completion drain
        // might have missed (worst-case FTDI latency_timer is ~16 ms
        // bimodal, so a stray byte can arrive after our 30 ms drain
        // returned). Cheap if the bus is already clean.
        auto& raw = s->motor->raw();
        if (s->predispatch_drain_ms > 0) {
            raw.transport_drain_settle(s->predispatch_drain_ms);
        }
        s->t_predrain_us.store(now_us(), std::memory_order_release);
        auto e_start = raw.read_encoder_addition();
        s->t_e0_read_us.store(now_us(), std::memory_order_release);
        if (!e_start.ok()) {
            fail(s, MotorStatusEx::TransportError);
            return;
        }
        const auto move = s->motor->prepare_relative(s->angle_deg, e_start.value, s->params);
        if (!move.ok()) { fail(s, move.status); return; }
        s->result = move.status;
        const auto delta = move.value.wire_counts;
        s->e0_counts = e_start.value;
        s->target_counts = move.value.encoder_target;

        // 3. Dispatch. We use MOVE_REL because the firmware's internal
        // absolute-position tracker isn't kept in sync with the encoder
        // outside of SET_ZERO_POINT operations; MOVE_REL is self-consistent
        // because the firmware moves by the requested delta from wherever
        // it currently believes it is.
        std::uint64_t t0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (cancelled_ || dependency_failed(s)) {
                fail(s, cancelled_ ? MotorStatusEx::Cancelled : MotorStatusEx::DependencyFailed);
                return;
            }
            t0 = now_us();
            s->t_start_us.store(t0, std::memory_order_release);
        }
        auto disp = raw.move_relative_axis(delta,
                                            move.value.params.rpm,
                                            move.value.params.acc);
        if (!disp.ok() || !disp.value) {
            fail(s, disp.ok() ? MotorStatusEx::NotEnabled :
                 disp.t_status == Transport::Status::OK ? MotorStatusEx::ParseError :
                                                          MotorStatusEx::TransportError);
            return;
        }

        s->status.store(MoveStatus::Polling, std::memory_order_release);

        // 4. Poll until target within tolerance, mirroring the robustness
        // pattern from Motor::wait_for_position: require `consecutive_in_window`
        // in-tol reads before declaring completion, and tolerate up to 2
        // consecutive transient bus errors (a stray "complete" ack from a
        // previous move can momentarily desynchronise the response stream
        // even when the motor itself is fine).
        const std::uint64_t deadline = t0 + 5'000'000ull;
        const double inv_delta = (delta != 0) ? (1.0 / static_cast<double>(delta)) : 0;
        int in_window = 0;
        int consec_errors = 0;
        constexpr int MAX_CONSEC_ERRORS = 2;
        while (now_us() < deadline) {
            if (cancelled_) { fail(s, MotorStatusEx::Cancelled); return; }
            auto e = raw.read_encoder_addition(detail::remaining_us(deadline));
            if (!detail::remaining_us(deadline)) break;
            if (!e.ok()) {
                in_window = 0;
                if (++consec_errors > MAX_CONSEC_ERRORS) {
                    fail(s, MotorStatusEx::TransportError);
                    return;
                }
                // Backoff to let the bus drain any stray bytes before retry.
                sleep_us(std::min<std::uint64_t>(2000, detail::remaining_us(deadline)));
                continue;
            }
            consec_errors = 0;

            // Publish progress (clamped to [0, 1])
            const std::int64_t moved = e.value - s->e0_counts;
            double prog = static_cast<double>(moved) * inv_delta;
            if (prog < 0) prog = 0;
            if (prog > 1) prog = 1;
            s->progress.store(prog, std::memory_order_release);

            const std::int64_t diff = e.value - s->target_counts;
            const std::int64_t adiff = diff < 0 ? -diff : diff;
            if (adiff <= s->tol_counts) {
                if (++in_window >= s->consecutive_in_window) {
                    // Record physical-arrival timestamp before bus cleanup.
                    s->t_end_us.store(now_us(), std::memory_order_release);
                    s->progress.store(1.0, std::memory_order_release);
                    // Drain the trailing "complete" ack frame the firmware
                    // emits a few ms after the encoder reaches its window.
                    // Without this the next dispatch on this motor races
                    // against the pending ack and sees a corrupted
                    // response. Same idiom Motor::write blocking uses.
                    raw.transport_drain_settle(s->settle_drain_ms);
                    // Publish Completed only after the bus is clean, so
                    // AfterCompleted dependents on this motor don't
                    // dispatch into a half-drained transport.
                    s->status.store(MoveStatus::Completed, std::memory_order_release);
                    return;
                }
            } else {
                in_window = 0;
            }
        }
        fail(s, MotorStatusEx::Timeout);
    }

    static bool dependency_failed(const MoveState* s) noexcept {
        return (s->previous && s->previous->status.load() == MoveStatus::Failed)
            || (s->trigger_ref && s->trigger_ref->status.load() == MoveStatus::Failed);
    }

    bool wait_for_trigger(const MoveState* s) const noexcept {
        const auto* ref = s->trigger_ref;
        while (!cancelled_ && !dependency_failed(s)) {
            if (!ref) return true;
            const auto st = ref->status.load(std::memory_order_acquire);
            if (st == MoveStatus::Failed) return false;
            // Publish start-based triggers only after the start ACK.
            if (st != MoveStatus::Completed && st != MoveStatus::Polling) {
                std::this_thread::yield();
                continue;
            }
            if (s->trigger_kind == TriggerKind::AfterCompleted) {
                if (st == MoveStatus::Completed) return true;
            } else if (s->trigger_kind == TriggerKind::AtProgress) {
                if (ref->progress.load() >= s->trigger_val) return true;
            } else {
                double offset = s->trigger_val;
                if (s->trigger_kind == TriggerKind::AtTimeBeforeEnd) {
                    if (st == MoveStatus::Completed) return true;
                    offset = ref->expected_duration_ms - offset;
                    if (offset <= 0) return true;
                }
                if (now_us() - ref->t_start_us.load() >=
                    static_cast<std::uint64_t>(offset * 1000.0)) return true;
            }
            std::this_thread::yield();
        }
        return false;
    }

    // Members
    std::vector<Motor*>                       motors_;
    std::vector<std::unique_ptr<MoveState>>   pool_;
    std::vector<std::vector<MoveState*>>      per_motor_queues_;
    std::vector<MoveState*>                   per_motor_last_state_;
    std::vector<MotorProfile>                 per_motor_profile_;
    std::vector<std::thread>                  workers_;
    std::vector<MoveState*> stack_;
    std::shared_ptr<int> plan_;
    std::size_t begin_ = 0, remaining_ = 0;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::uint64_t generation_ = 0;
    std::atomic<bool> cancelled_{false};
    bool running_ = false, shutdown_ = false, stopped_ = false;
};

}  // namespace mks_servo

#endif  // MKS_SERVO_SCHEDULER_HPP
