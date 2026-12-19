// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 mks-servo-cpp contributors
//
// Operating-point measurements for a specific motor, supply and load.
// Requires unrestricted shaft travel. Velocity probes may run for
// hundreds of turns. An I/O error can leave the drive moving.
// A cache hit verifies communication only. Use separate files for
// different hardware and discard cached data when the setup changes.

#ifndef MKS_SERVO_ENVELOPE_HPP
#define MKS_SERVO_ENVELOPE_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <array>
#include <cstdlib>
#include <memory>
#include <new>
#include <unistd.h>

#include "mks_servo/motor.hpp"
#include "mks_servo/raw_driver.hpp"

namespace mks_servo {

struct Envelope {
    // True only for a complete measurement and ten successful moves.
    bool           valid                = false;

    // Comms
    double         comms_latency_us_p50 = 0;
    double         comms_latency_us_p99 = 0;

    // Steady-state speed envelope (firmware-limited at given VIN/current)
    std::uint16_t  max_steady_rpm       = 0;   // highest measured plateau

    // Recommended operating point: the most aggressive {rpm, acc} that
    // passed the mini-soak (10 alternating 90° moves, all successful).
    std::uint16_t  recommended_rpm      = 0;
    std::uint8_t   recommended_acc      = 0;

    // Measured time for one 90° move at the recommended params (motion
    // only, time-to-window) and the worst overshoot observed.
    double         t_90deg_ms_mean      = 0;
    double         t_90deg_ms_sigma     = 0;
    double         overshoot_peak_deg   = 0;

    // Mini-soak result at recommended params (count of successes out of
    // soak_n). With healthy hardware this is soak_n/soak_n; partial means
    // either the load isn't supporting the params, or the supply is sagging.
    int            soak_n               = 0;
    int            soak_successes       = 0;
};

// ─── implementation ────────────────────────────────────────────────

namespace detail {

inline std::uint64_t ec_now_us() noexcept {
    struct timespec ts;
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000ull
         + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ull;
}

inline void ec_sleep_ms(int ms) noexcept {
    struct timespec ts;
    ts.tv_sec  = ms / 1000;
    ts.tv_nsec = (ms % 1000) * 1'000'000L;
    ::nanosleep(&ts, nullptr);
}

// One 90° relative move with motion-only timing + sampled overshoot.
// Frame-agnostic by going through move_relative_axis (no abs-frame
// dependency on prior MOVE_SPEED state).
struct EcMove90 {
    bool   ok                 = false;
    double t_window_ms        = 0;
    double overshoot_counts   = 0;
};
inline EcMove90 ec_do_90deg(Motor& m, int dir, MoveParams mp,
                            std::int32_t tol_counts = 50,
                            std::uint64_t timeout_us = 3'000'000) {
    EcMove90 r;
    auto& raw = m.raw();
    auto e0 = raw.read_encoder_addition();
    if (!e0.ok()) return r;
    if (dir != -1 && dir != 1) return r;
    const auto plan = m.prepare_relative(90.0 * dir / m.mechanical().gear_ratio, e0.value, mp);
    if (plan.status != MotorStatusEx::OK || plan.value.params.rpm != mp.rpm ||
        plan.value.wire_counts != dir * 4096) return r;
    const auto delta = plan.value.wire_counts;
    const auto target = plan.value.encoder_target;

    const std::uint64_t t0 = ec_now_us();
    auto disp = raw.move_relative_axis(delta, mp.rpm, mp.acc);
    if (!disp.ok() || !disp.value) return r;

    const auto deadline = deadline_after(timeout_us);
    bool reached = false;
    while (ec_now_us() < deadline) {
        auto e = raw.read_encoder_addition(remaining_us(deadline));
        if (!e.ok() || !remaining_us(deadline)) return r;
        const std::int64_t diff  = e.value - target;
        const std::int64_t adiff = diff < 0 ? -diff : diff;
        if (adiff <= tol_counts) { reached = true; break; }
    }
    const std::uint64_t t1 = ec_now_us();
    if (!reached) return r;

    // Sample for 15 ms after entering tolerance. This is an observed
    // maximum, with temporal resolution limited by bus latency.
    const auto until = deadline_after(15'000);
    do {
        const auto e = raw.read_encoder_addition();
        if (!e.ok()) return r;
        r.overshoot_counts = std::max(r.overshoot_counts,
                                       static_cast<double>(e.value - target) * dir);
    } while (remaining_us(until));
    raw.transport_drain_settle(15);

    r.ok           = true;
    r.t_window_ms  = static_cast<double>(t1 - t0) / 1000.0;
    return r;
}

// 250ms-window plateau-detected real RPM via MOVE_SPEED.
// Returns -1 if no plateau in max_windows iterations.
inline double ec_measure_rpm_plateau(RawDriver& raw, std::uint16_t cmd_rpm,
                                     std::uint8_t acc = 255,
                                     int window_ms = 250,
                                     int max_windows = 10) {
    if (!cmd_rpm || cmd_rpm > 3000 || window_ms <= 0 || max_windows < 3) return -1;
    auto mv = raw.move_speed(cmd_rpm, acc, Direction::CW);
    if (!mv.ok() || !mv.value) {
        (void)raw.stop_speed_and_wait(acc);
        return -1;
    }

    auto sample = [&]() -> double {
        auto a = raw.read_encoder_addition();
        if (!a.ok()) return -1;
        const std::uint64_t t0 = ec_now_us();
        ec_sleep_ms(window_ms);
        auto b = raw.read_encoder_addition();
        const std::uint64_t t1 = ec_now_us();
        if (!b.ok() || t1 <= t0) return -1;
        double dc = static_cast<double>(b.value - a.value);
        if (dc < 0) dc = -dc;
        return (dc / 16384.0) / (static_cast<double>(t1 - t0) / 1e6) * 60.0;
    };

    double prev = -1, prev2 = -1, plateau = -1;
    for (int k = 0; k < max_windows; ++k) {
        const double r = sample();
        if (r < 0) break;
        if (prev > 0 && prev2 > 0) {
            const double lo = std::min({r, prev, prev2});
            const double hi = std::max({r, prev, prev2});
            if (hi > 0 && (hi - lo) / hi < 0.03) {
                plateau = (r + prev + prev2) / 3.0;
                break;
            }
        }
        prev2 = prev;
        prev  = r;
    }
    if (!raw.stop_speed_and_wait(acc)) return -1;
    ec_sleep_ms(500);
    raw.transport_drain_settle(15);
    return plateau;
}

}  // namespace detail

// Enabled motor, unrestricted travel. Performs alternating relative
// quarter turns and up to two continuous velocity tests (2400/3000 rpm).
// Each test takes up to ten 250 ms sample windows plus communication
// and deceleration. Failure gives no assurance of physical standstill.
inline Envelope auto_calibrate(Motor& m) noexcept {
    Envelope env;
    if (m.position_limits().enabled || !m.origin_known() ||
        (m.speed_limits().enabled && m.speed_limits().max_rpm < 3000)) return env;
    auto& raw = m.raw();

    // ── Step 1: comms latency (100 samples) ───────────────────────────
    {
        std::array<double, 100> us{};
        for (auto& sample : us) {
            const auto t0 = detail::ec_now_us();
            if (!raw.read_encoder_addition().ok()) return env;
            sample = static_cast<double>(detail::ec_now_us() - t0);
        }
        std::sort(us.begin(), us.end());
        env.comms_latency_us_p50 = us[us.size() / 2];
        env.comms_latency_us_p99 = us[std::min(us.size() * 99 / 100, us.size() - 1)];
    }

    // ── Step 2: try param tiers, from aggressive down to safe ────────
    // Find the highest tier that passes a tiny pre-soak (4 alternating
    // 90° moves all ok with relative sigma <= 5%).
    struct Tier { std::uint16_t rpm; std::uint8_t acc; };
    static constexpr Tier TIERS[] = {
        {2000, 255},  // aggressive (40-41ms at 24V)
        {2000, 200},  // mid-aggressive
        {1500, 200},  // safe-fast
        {1000, 150},  // conservative
        { 600, 128},  // gentle (last resort)
    };

    Tier picked{0, 0};
    double picked_t_mean = 0, picked_t_sigma = 0, picked_overshoot = 0;
    for (const Tier& tier : TIERS) {
        std::array<double, 4> times{}, overshoots{};
        for (std::size_t i = 0; i < times.size(); ++i) {
            auto r = detail::ec_do_90deg(m, (i % 2 ? -1 : +1), {tier.rpm, tier.acc});
            if (!r.ok) return env;
            times[i] = r.t_window_ms;
            overshoots[i] = r.overshoot_counts;
            detail::ec_sleep_ms(80);
        }
        double sum = 0; for (double x : times) sum += x;
        const double mean = sum / static_cast<double>(times.size());
        double var = 0; for (double x : times) var += (x - mean) * (x - mean);
        const double sigma = std::sqrt(var / static_cast<double>(times.size()));
        if (mean <= 0 || sigma / mean > 0.05) continue;  // too noisy at this tier

        // Tier is good. Record and break.
        picked = tier;
        picked_t_mean = mean;
        picked_t_sigma = sigma;
        for (double o : overshoots) {
            if (std::fabs(o) > std::fabs(picked_overshoot)) picked_overshoot = o;
        }
        break;
    }
    if (picked.rpm == 0) return env;  // no tier worked

    env.t_90deg_ms_mean     = picked_t_mean;
    env.t_90deg_ms_sigma    = picked_t_sigma;
    constexpr double COUNTS_TO_DEG = 360.0 / 16384.0;
    env.overshoot_peak_deg  = picked_overshoot * COUNTS_TO_DEG;

    // ── Step 3: max steady RPM (quick plateau probe at cmd=2400) ─────
    // 2400 is comfortably above the typical 24V firmware knee (~2100)
    // so we observe saturation in a single shot. If real RPM ≈ cmd,
    // the motor isn't yet saturated → try higher (cmd=3000).
    {
        double r = detail::ec_measure_rpm_plateau(raw, 2400);
        if (!std::isfinite(r) || r < 1 || r > UINT16_MAX) return env;
        if (r > 2300) {
            const double higher = detail::ec_measure_rpm_plateau(raw, 3000);
            if (!std::isfinite(higher) || higher < 1 || higher > UINT16_MAX) return env;
            r = std::max(r, higher);
        }
        env.max_steady_rpm = static_cast<std::uint16_t>(r);
    }

    env.soak_n = 10;
    for (int i = 0; i < env.soak_n; ++i) {
        const auto r = detail::ec_do_90deg(m, i % 2 ? -1 : 1, {picked.rpm, picked.acc});
        if (!r.ok) return env;
        ++env.soak_successes;
        detail::ec_sleep_ms(80);
    }
    env.recommended_rpm = picked.rpm;
    env.recommended_acc = picked.acc;
    env.valid = true;
    return env;
}

// ─── persistence ────────────────────────────────────────────────────
//
// Local cache, native byte order. V2 stores explicit numeric fields
// without the padding or bool representation of a C++ object.
constexpr std::uint32_t ENVELOPE_MAGIC   = 0x4D4B4543;  // "MKEC" little-endian
constexpr std::uint32_t ENVELOPE_VERSION = 2;

struct EnvelopeFileHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint32_t struct_bytes;  // payload bytes
    std::uint32_t reserved;
};

namespace detail {
using EnvelopeFields = std::array<double, 10>;

inline bool valid_fields(const EnvelopeFields& v) noexcept {
    for (const auto x : v) if (!std::isfinite(x) || x < 0) return false;
    return v[0] <= v[1] && v[1] > 0 && v[2] >= 1 && v[2] <= UINT16_MAX &&
           v[3] >= 1 && v[3] <= 3000 && v[4] <= 255 && v[5] > 0 &&
           v[6] <= 0.05 * v[5] && v[8] == 10 && v[9] == 10 &&
           v[2] == std::floor(v[2]) && v[3] == std::floor(v[3]) && v[4] == std::floor(v[4]);
}
}  // namespace detail

inline bool save_envelope(const Envelope& e, const char* path) noexcept {
    if (!e.valid || !path || !*path) return false;
    const detail::EnvelopeFields fields{
        e.comms_latency_us_p50, e.comms_latency_us_p99, double(e.max_steady_rpm),
        double(e.recommended_rpm), double(e.recommended_acc), e.t_90deg_ms_mean,
        e.t_90deg_ms_sigma, e.overshoot_peak_deg, double(e.soak_n), double(e.soak_successes)};
    if (!detail::valid_fields(fields)) return false;
    const EnvelopeFileHeader h{ENVELOPE_MAGIC, ENVELOPE_VERSION, sizeof(fields), 0};
    const auto len = std::strlen(path) + sizeof(".XXXXXX");
    std::unique_ptr<char[]> tmp(new (std::nothrow) char[len]);
    if (!tmp) return false;
    std::snprintf(tmp.get(), len, "%s.XXXXXX", path);
    const int fd = ::mkstemp(tmp.get());
    if (fd < 0) return false;
    std::FILE* f = ::fdopen(fd, "wb");
    bool ok = false;
    if (f) {
        ok = std::fwrite(&h, sizeof(h), 1, f) == 1 &&
             std::fwrite(fields.data(), sizeof(fields), 1, f) == 1;
        if (std::fclose(f) != 0) ok = false;
    } else ::close(fd);
    if (ok && std::rename(tmp.get(), path) == 0) return true;
    std::remove(tmp.get());
    return false;
}

inline Envelope load_envelope(const char* path) noexcept {
    if (!path) return {};
    std::FILE* f = std::fopen(path, "rb");
    if (!f) return {};
    EnvelopeFileHeader h{};
    detail::EnvelopeFields v{};
    const bool ok = std::fread(&h, sizeof(h), 1, f) == 1 &&
        h.magic == ENVELOPE_MAGIC && h.version == ENVELOPE_VERSION &&
        h.struct_bytes == sizeof(v) && h.reserved == 0 &&
        std::fread(v.data(), sizeof(v), 1, f) == 1 &&
        std::fgetc(f) == EOF && !std::ferror(f);
    if (std::fclose(f) != 0 || !ok || !detail::valid_fields(v)) return {};
    return {true, v[0], v[1], static_cast<std::uint16_t>(v[2]),
            static_cast<std::uint16_t>(v[3]), static_cast<std::uint8_t>(v[4]),
            v[5], v[6], v[7], 10, 10};
}

// A cache miss is read-only unless the caller explicitly allows motion.
// Latency alone cannot identify the motor, firmware, supply or load.
inline Envelope auto_calibrate_cached(Motor& m, const char* path,
                                      bool allow_motion = false) noexcept {
    const auto cached = load_envelope(path);
    if (cached.valid) {
        double worst = 0;
        for (int i = 0; i < 50; ++i) {
            const auto t0 = detail::ec_now_us();
            if (!m.raw().read_encoder_addition().ok()) return {};
            worst = std::max(worst, static_cast<double>(detail::ec_now_us() - t0));
        }
        if (worst < 1.5 * cached.comms_latency_us_p99) return cached;
    }
    if (!allow_motion) return {};
    const auto fresh = auto_calibrate(m);
    if (fresh.valid) (void)save_envelope(fresh, path);
    return fresh;
}

}  // namespace mks_servo

#endif  // MKS_SERVO_ENVELOPE_HPP
