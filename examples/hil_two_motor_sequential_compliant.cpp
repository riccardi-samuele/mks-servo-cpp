// SPDX-License-Identifier: Apache-2.0
//
// Sequential two-motor coordination on COMPLIANT mechanical loads.
//
// A compliant load is any external mechanism that resists motion through
// a stable rest state — detents, spring returns, magnetic centring,
// indexed couplings. The motor reaches firmware "Stopped" but the load
// keeps moving (slowly settling into its rest state) for several ms
// after. Starting the next motor in a coupled mechanism BEFORE the
// previous load is fully settled can lock the mechanism.
//
// This example demonstrates two patterns specific to coordinating
// two motors on a shared compliant mechanism:
//
//   1. ABSOLUTE TARGETS instead of relative deltas. Each move targets
//      an absolute axis position (multiples of the step size, here 90°)
//      so per-move closed-loop error does NOT accumulate across the
//      run — a single move's overshoot is just a static offset, not a
//      ratcheting drift.
//
//   2. SYMMETRIC "encoder-stable" settle after EVERY motor's move
//      (not just one of them). Polling read_encoder_addition until
//      consecutive reads agree estimates standstill at the encoder.
//      It cannot prove the external load is stationary. Applying the wait asymmetrically (e.g. only after M0)
//      makes the two motors behave differently even when they're
//      identical hardware — because M0 has time to settle but M1 does
//      not.
//
// Topology:
//   /dev/ttyUSB0 — addr 1 — motor "M0"
//   /dev/ttyUSB1 — addr 1 — motor "M1"
//   Both at 256000 baud, SR_CLOSE mode, holding_current=10% (so the
//   compliant load's centring force can pull the motor into the rest
//   state — required for the per-move offset to NOT accumulate).
//
// Expected behaviour with this configuration:
//   - 0 motor binds across a 50-cycle soak
//   - Encoder reading at each "+90°" target oscillates around a fixed
//     offset, but does NOT drift cycle-over-cycle.

#include <algorithm>
#include <charconv>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <vector>

#include "mks_servo/motor.hpp"
#include "mks_servo/raw_driver.hpp"
#include "mks_servo/transport.hpp"

using namespace mks_servo;

static std::uint64_t now_us() {
    struct timespec ts;
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000ull
         + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ull;
}
static void sleep_ms(int ms) {
    struct timespec ts{ms / 1000, (ms % 1000) * 1'000'000L};
    ::nanosleep(&ts, nullptr);
}

// Require a narrow encoder range across the entire observation
// window. Pairwise differences alone can mask steady drift.
static bool wait_until_stable(Motor& m, double target, int cap_ms, int poll_ms,
                              int needed, double& elapsed_ms, double& position) {
    const auto start = now_us();
    const auto deadline = start + static_cast<std::uint64_t>(cap_ms) * 1000;
    const auto expected = m.encoder_target_for(target);
    std::int64_t lo = 0, hi = 0;
    int stable = 0;
    while (const auto budget = detail::remaining_us(deadline)) {
        const auto e = m.raw().read_encoder_addition(budget);
        if (!e.ok() || !detail::remaining_us(deadline)) return false;
        if (std::abs(e.value - expected) > 50) stable = 0;
        else {
            lo = stable ? std::min(lo, e.value) : e.value;
            hi = stable ? std::max(hi, e.value) : e.value;
            if (hi - lo > 2) {
                stable = 0;
                hi = lo = e.value;
            }
            if (++stable >= needed) {
                elapsed_ms = static_cast<double>(now_us() - start) / 1000;
                position = m.counts_to_angle(e.value);
                return true;
            }
        }
        if (detail::remaining_us(deadline) <= static_cast<std::uint64_t>(poll_ms) * 1000)
            return false;
        sleep_ms(poll_ms);
    }
    return false;
}

int main(int argc, char** argv) {
    // Reject invalid input before opening either bus.
    int N = 20, settle_cap = 500, rpm = 800, acc = 255, poll_ms = 15, consec = 3;
    double step_deg = 90;
    auto parse = [&](int index, auto& value) {
        if (index >= argc) return true;
        const char* end = argv[index] + std::strlen(argv[index]);
        const auto parsed = std::from_chars(argv[index], end, value);
        return parsed.ec == std::errc{} && parsed.ptr == end;
    };
    if (argc > 8 || !parse(1, N) || !parse(2, step_deg) || !parse(3, settle_cap) ||
        !parse(4, rpm) || !parse(5, acc) || !parse(6, poll_ms) || !parse(7, consec) ||
        N <= 0 || !std::isfinite(step_deg) || step_deg == 0 || rpm < 1 || rpm > 3000 ||
        acc < 0 || acc > 255 || poll_ms < 1 || settle_cap <= poll_ms || consec < 2) {
        std::fprintf(stderr, "Invalid motion or sampling arguments\n");
        return 1;
    }

    Transport t0, t1;
    if (t0.open("/dev/ttyUSB0", 256000) != Transport::Status::OK) {
        std::fprintf(stderr, "open /dev/ttyUSB0 failed\n"); return 1;
    }
    if (t1.open("/dev/ttyUSB1", 256000) != Transport::Status::OK) {
        std::fprintf(stderr, "open /dev/ttyUSB1 failed\n"); return 1;
    }
    RawDriver d0(t0, 1), d1(t1, 1);

    Motor m0(d0), m1(d1);
    const MoveParams mp{static_cast<std::uint16_t>(rpm), static_cast<std::uint8_t>(acc)};
    if (!m0.prepare_absolute(step_deg, mp).ok()) return 1;

    const auto stop0 = d0.emergency_stop();
    const auto stop1 = d1.emergency_stop();
    if (!stop0.ok() || !stop0.value || !stop1.ok() || !stop1.value) return 2;
    sleep_ms(300);
    for (auto* driver : {&d0, &d1}) {
        const auto stall = driver->read_protect_status();
        if (!stall.ok() || stall.value) return 2;
    }
    for (auto* driver : {&d0, &d1}) {
        const auto enabled = driver->enable(true);
        if (!enabled.ok() || !enabled.value) return 2;
    }
    sleep_ms(100);
    if (!m0.set_origin().ok() || !m1.set_origin().ok()) return 2;
    sleep_ms(100);

    std::printf("=== two-motor sequential soak on compliant load ===\n");
    std::printf("    N=%d  step=%.1f deg  rpm=%d  acc=%d  settle_cap=%d ms  poll=%d ms x %d reads\n",
                N, step_deg, rpm, acc, settle_cap, poll_ms, consec);
    std::printf("    %-3s %-7s %-10s %-9s %-10s %-9s %-9s\n",
                "i", "dir", "m0_ms", "m0_pos", "m1_ms", "m1_pos", "settle");

    std::vector<double> cycle_ms;
    double m0_target = 0, m1_target = 0;
    const auto t_start_total = now_us();

    for (int i = 0; i < N; ++i) {
        const double dir = (i & 1) ? -step_deg : step_deg;
        m0_target += dir;
        m1_target += dir;

        const auto t_c0 = now_us();

        // ── motor 0 ───────────────────────────────────────────────
        const auto t_m0 = now_us();
        auto r0 = m0.write(m0_target, mp, /*blocking=*/true,
                           /*tol_counts=*/50, /*timeout_us=*/3'000'000);
        const double dt0 = static_cast<double>(now_us() - t_m0) / 1000.0;
        double s0 = 0, pos0 = 0;
        if (!r0.ok() || !wait_until_stable(m0, m0_target, settle_cap, poll_ms, consec, s0, pos0)) {
            std::fprintf(stderr, "M0 motion or settling failed at cycle %d\n", i);
            return 3;
        }

        // ── motor 1 ───────────────────────────────────────────────
        const auto t_m1 = now_us();
        auto r1 = m1.write(m1_target, mp, /*blocking=*/true,
                           /*tol_counts=*/50, /*timeout_us=*/3'000'000);
        const double dt1 = static_cast<double>(now_us() - t_m1) / 1000.0;
        double s1 = 0, pos1 = 0;
        if (!r1.ok() || !wait_until_stable(m1, m1_target, settle_cap, poll_ms, consec, s1, pos1)) {
            std::fprintf(stderr, "M1 motion or settling failed at cycle %d\n", i);
            return 3;
        }

        cycle_ms.push_back(static_cast<double>(now_us() - t_c0) / 1000.0);

        std::printf("    %-3d %+6.1f  %7.1f  %+8.2f   %7.1f  %+8.2f   %4.0f+%4.0f\n",
                    i, dir, dt0, pos0, dt1, pos1, s0, s1);
    }
    const double total = static_cast<double>(now_us() - t_start_total) / 1000.0;

    const double nd = static_cast<double>(cycle_ms.size());
    double mean = 0;
    for (double x : cycle_ms) mean += x;
    mean /= nd;
    double sigma = 0;
    for (double x : cycle_ms) sigma += (x - mean) * (x - mean);
    sigma = std::sqrt(sigma / nd);

    std::printf("\n  total wall: %.2f s   |   per cycle: %.1f ms (σ %.1f)\n",
                total / 1000.0, mean, sigma);
    std::printf("  per move:   %.1f ms\n", total / (2.0 * N));
    return 0;
}
