// SPDX-License-Identifier: Apache-2.0
//
// Unit tests for motor.hpp: math conversions, soft limits, set_origin.
//
// Motor talks to the bus through RawDriver, which we attach via socketpair
// just like in test_raw_driver_mock. The "motor side" of the socketpair
// just responds with canned encoder values when asked.

#include "doctest/doctest.h"

#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#include "mks_servo/motor.hpp"
#include "mks_servo/characterize.hpp"
#include "mks_servo/profile.hpp"
#include "mks_servo/envelope.hpp"
#include "mks_servo/protocol.hpp"
#include "mks_servo/raw_driver.hpp"
#include "mks_servo/transport.hpp"

using mks_servo::Motor;
using mks_servo::Mechanical;
using mks_servo::MoveParams;
using mks_servo::MotorStatusEx;
using mks_servo::OnViolation;
using mks_servo::RawDriver;
using mks_servo::Transport;

namespace {

// Mock side of socketpair: writes are fire-and-forget. We capture the
// return value and discard it, which (unlike a bare `(void)::write(...)`)
// satisfies glibc's warn_unused_result attribute on hardened toolchains.
inline void mock_write(int fd, const void* buf, std::size_t n) noexcept {
    const ssize_t r = ::write(fd, buf, n);
    (void)r;
}

struct PairedTransport {
    Transport transport;
    int       peer_fd = -1;
};

PairedTransport make_paired_transport() {
    int fds[2] = {-1, -1};
    const int rc = ::socketpair(AF_UNIX, SOCK_STREAM, 0, fds);
    REQUIRE(rc == 0);
    return PairedTransport{Transport(fds[0]), fds[1]};
}

// poll-based read with a timeout, so tests that expect "no data" don't
// hang. timeout_ms=0 means "drain whatever is already available right now".
std::vector<std::uint8_t> read_n(int fd, std::size_t n, int timeout_ms = 1000) {
    std::vector<std::uint8_t> out(n);
    std::size_t got = 0;
    while (got < n) {
        struct pollfd pfd{};
        pfd.fd     = fd;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, timeout_ms);
        if (pr <= 0) break;  // timeout or error
        const ssize_t r = ::read(fd, out.data() + got, n - got);
        if (r <= 0) break;
        got += static_cast<std::size_t>(r);
    }
    out.resize(got);
    return out;
}

// Helper: build an encoder-addition response carrying `counts` as int48 BE.
std::vector<std::uint8_t> make_encoder_response(std::int64_t counts) {
    // FB 01 31 <6 BE bytes> CRC
    std::uint8_t buf[10];
    buf[0] = 0xFB;
    buf[1] = 0x01;
    buf[2] = 0x31;
    const std::uint64_t u = static_cast<std::uint64_t>(counts) & 0x0000FFFFFFFFFFFFull;
    for (int i = 0; i < 6; ++i) {
        buf[3 + i] = static_cast<std::uint8_t>((u >> ((5 - i) * 8)) & 0xFF);
    }
    buf[9] = mks_servo::checksum8(buf, 9);
    return std::vector<std::uint8_t>(buf, buf + 10);
}

}  // namespace

// ─── pure math (no transport needed) ───────────────────────────────
TEST_CASE("Motor: angle_to_counts and counts_to_angle round-trip at gear_ratio=1") {
    int fds[2]; ::socketpair(AF_UNIX, SOCK_STREAM, 0, fds);
    Transport t(fds[0]);
    RawDriver d(t);
    Motor m(d, {/*gear_ratio=*/1.0, /*offset=*/0});

    // 90° at gear=1, offset=0 → 16384/4 = 4096 counts.
    CHECK(m.angle_to_counts(90.0) == 4096);
    CHECK(m.angle_to_counts(180.0) == 8192);
    CHECK(m.angle_to_counts(-90.0) == -4096);

    // Round-trip identity (within rounding).
    CHECK(m.counts_to_angle(m.angle_to_counts(45.0)) == doctest::Approx(45.0).epsilon(0.01));
    CHECK(m.counts_to_angle(m.angle_to_counts(-30.0)) == doctest::Approx(-30.0).epsilon(0.01));

    ::close(fds[1]);
}

TEST_CASE("Motor: gear_ratio scales motor revs vs output revs") {
    int fds[2]; ::socketpair(AF_UNIX, SOCK_STREAM, 0, fds);
    Transport t(fds[0]);
    RawDriver d(t);
    Motor m(d, {/*gear_ratio=*/4.0, /*offset=*/0});

    // gear_ratio=4: 4 motor turns = 1 output turn. So 90° output = 360° motor
    // = 16384 counts.
    CHECK(m.angle_to_counts(90.0) == 16384);
    CHECK(m.counts_to_angle(16384) == doctest::Approx(90.0));

    ::close(fds[1]);
}

TEST_CASE("Motor: origin_offset shifts the zero point") {
    int fds[2]; ::socketpair(AF_UNIX, SOCK_STREAM, 0, fds);
    Transport t(fds[0]);
    RawDriver d(t);
    Motor m(d, {/*gear_ratio=*/1.0, /*offset=*/4096});  // origin at counts=4096

    // 0° angle should now translate to counts=0 (since the firmware will
    // store target = encoder_value − offset). And reading counts=4096 should
    // give 0° (the origin).
    CHECK(m.angle_to_counts(0.0) == -4096);
    CHECK(m.counts_to_angle(4096) == doctest::Approx(0.0));

    ::close(fds[1]);
}

// ─── limits ───────────────────────────────────────────────────────
TEST_CASE("Motor: position Reject rejects out-of-range without sending a frame") {
    auto p = make_paired_transport();
    RawDriver d(p.transport);
    Motor m(d);
    m.set_position_limits(-90.0, 90.0, OnViolation::Reject);

    auto r = m.write(120.0, {}, /*blocking=*/false);
    CHECK_FALSE(r.ok());
    CHECK(r.status == MotorStatusEx::LimitExceeded);

    // Nothing should have hit the wire.
    auto leftover = read_n(p.peer_fd, 1, /*timeout_ms=*/50);
    CHECK(leftover.empty());

    ::close(p.peer_fd);
}

TEST_CASE("Motor: position Clamp silently clamps and sends the clamped target") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d, {/*gear=*/1.0, /*offset=*/0});
    m.set_position_limits(-90.0, 90.0, OnViolation::Clamp);

    std::thread t([&] {
        auto req = read_n(p.peer_fd, 11);
        REQUIRE(req.size() == 11);
        CHECK(req[2] == 0xF5);  // MOVE_ABS_AXIS
        // Frame: head[0] addr[1] code[2] rpm_hi[3] rpm_lo[4] acc[5]
        //        counts[6..9 BE signed] crc[10]
        const std::int32_t counts = static_cast<std::int32_t>(
            (std::uint32_t(req[6]) << 24) |
            (std::uint32_t(req[7]) << 16) |
            (std::uint32_t(req[8]) << 8)  |
             std::uint32_t(req[9]));
        CHECK(counts == 4096);  // clamped from 120° to 90° → 4096 counts

        // Send the "started" ack that move_absolute_axis reads.
        std::uint8_t body[] = {0xFB, 0x01, 0xF5, 0x01};
        std::uint8_t crc = mks_servo::checksum8(body, 4);
        std::uint8_t frame[5];
        std::memcpy(frame, body, 4);
        frame[4] = crc;
        mock_write(p.peer_fd, frame, 5);
    });

    auto r = m.write(120.0, {}, /*blocking=*/false);
    t.join();
    CHECK(r.ok());
    CHECK(r.status == MotorStatusEx::OK);

    ::close(p.peer_fd);
}

TEST_CASE("Motor: speed Reject blocks an over-RPM request") {
    auto p = make_paired_transport();
    RawDriver d(p.transport);
    Motor m(d);
    m.set_speed_limit_rpm(1000, OnViolation::Reject);

    auto r = m.write(45.0, MoveParams{/*rpm=*/2000, /*acc=*/255}, /*blocking=*/false);
    CHECK_FALSE(r.ok());
    CHECK(r.status == MotorStatusEx::LimitExceeded);
    CHECK(read_n(p.peer_fd, 1, /*timeout_ms=*/50).empty());

    ::close(p.peer_fd);
}

TEST_CASE("Motor: speed Clamp clamps RPM in the frame") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d);
    m.set_speed_limit_rpm(1000, OnViolation::Clamp);

    std::thread t([&] {
        auto req = read_n(p.peer_fd, 11);
        REQUIRE(req.size() == 11);
        // rpm is bytes 3..4 BE.
        const std::uint16_t rpm = static_cast<std::uint16_t>(
            (std::uint16_t(req[3]) << 8) | std::uint16_t(req[4]));
        CHECK(rpm == 1000);  // clamped from 2500

        std::uint8_t body[] = {0xFB, 0x01, 0xF5, 0x01};
        std::uint8_t crc = mks_servo::checksum8(body, 4);
        std::uint8_t frame[5];
        std::memcpy(frame, body, 4);
        frame[4] = crc;
        mock_write(p.peer_fd, frame, 5);
    });

    auto r = m.write(45.0, MoveParams{/*rpm=*/2500, /*acc=*/200}, /*blocking=*/false);
    t.join();
    CHECK(r.ok());

    ::close(p.peer_fd);
}

// ─── read ─────────────────────────────────────────────────────────
TEST_CASE("Motor::read returns angle in degrees from encoder counts") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d, {/*gear=*/1.0, /*offset=*/0});

    std::thread t([&] {
        auto req = read_n(p.peer_fd, 4);
        REQUIRE(req.size() == 4);
        CHECK(req[2] == 0x31);  // READ_ENCODER_ADDITION
        // Send back counts = 4096 → angle = 90°
        auto resp = make_encoder_response(4096);
        mock_write(p.peer_fd, resp.data(), resp.size());
    });

    auto r = m.read();
    t.join();
    REQUIRE(r.ok());
    CHECK(r.value == doctest::Approx(90.0).epsilon(0.01));

    ::close(p.peer_fd);
}

// ─── set_origin (hard) ─────────────────────────────────────────────
TEST_CASE("Motor::set_origin sends SET_ZERO_POINT and anchors offset to "
          "current encoder reading") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d, {/*gear=*/1.0, /*offset=*/9999});  // preload a nonzero offset

    constexpr std::int64_t ENC_AT_ZERO = 7'654'321;  // simulated post-MOVE_SPEED encoder

    std::thread t([&] {
        // 1) SET_ZERO_POINT request
        auto req = read_n(p.peer_fd, 4);
        REQUIRE(req.size() == 4);
        CHECK(req[2] == 0x92);  // SET_ZERO_POINT
        std::uint8_t body[] = {0xFB, 0x01, 0x92, 0x01};
        std::uint8_t frame[5];
        std::memcpy(frame, body, 4);
        frame[4] = mks_servo::checksum8(body, 4);
        mock_write(p.peer_fd, frame, 5);

        // 2) read_encoder_addition request (lib captures the new origin)
        auto req2 = read_n(p.peer_fd, 4);
        REQUIRE(req2.size() == 4);
        CHECK(req2[2] == 0x31);  // READ_ENCODER_ADDITION
        auto resp = make_encoder_response(ENC_AT_ZERO);
        mock_write(p.peer_fd, resp.data(), resp.size());
    });

    auto origin = m.set_origin();
    t.join();
    REQUIRE(origin.ok());
    // Offset is now anchored to the encoder reading at the zero point,
    // not blindly reset to 0 — that's how m.read() can return ~0 even
    // when encoder_addition is huge from prior MOVE_SPEED rotations.
    CHECK(m.mechanical().origin_offset_counts == static_cast<std::int32_t>(ENC_AT_ZERO));

    ::close(p.peer_fd);
}

// Regression test for the frame-mismatch bug discovered HIL via hil_envelope:
// after a long MOVE_SPEED rotation, the encoder_addition register holds a
// huge cumulative value (firmware never resets it). The old set_origin
// silently set the lib offset to 0, so m.read() returned a huge angle and
// any subsequent angle_to_counts(read()+delta) dispatched nonsense
// MOVE_ABS_AXIS targets. With the fix, m.read() returns ~0 right after
// set_origin regardless of how large encoder_addition is.
TEST_CASE("Motor::set_origin -> read() returns ~0 even with huge prior encoder") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d, {/*gear=*/1.0, /*offset=*/0});

    constexpr std::int64_t HUGE_ENC = 12'345'678'901;  // beyond int32

    std::thread t([&] {
        // set_origin sends SET_ZERO_POINT
        (void)read_n(p.peer_fd, 4);
        std::uint8_t body[] = {0xFB, 0x01, 0x92, 0x01};
        std::uint8_t frame[5];
        std::memcpy(frame, body, 4);
        frame[4] = mks_servo::checksum8(body, 4);
        mock_write(p.peer_fd, frame, 5);

        // then reads encoder (the new behavior)
        (void)read_n(p.peer_fd, 4);
        auto resp1 = make_encoder_response(HUGE_ENC);
        mock_write(p.peer_fd, resp1.data(), resp1.size());

        // user-side m.read() — encoder hasn't moved since
        (void)read_n(p.peer_fd, 4);
        auto resp2 = make_encoder_response(HUGE_ENC);
        mock_write(p.peer_fd, resp2.data(), resp2.size());
    });

    REQUIRE(m.set_origin().ok());
    auto angle = m.read();
    t.join();
    REQUIRE(angle.ok());
    CHECK(angle.value == doctest::Approx(0.0).epsilon(0.001));

    ::close(p.peer_fd);
}

// ─── set_origin_soft (software only) ───────────────────────────────
TEST_CASE("Motor::set_origin_soft captures encoder counts as new zero") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d, {/*gear=*/1.0, /*offset=*/0});

    std::thread t([&] {
        // First call: set_origin_soft — read encoder.
        (void)read_n(p.peer_fd, 4);
        auto resp = make_encoder_response(12345);
        mock_write(p.peer_fd, resp.data(), resp.size());
        // Second call: read() — same counts, but now we should see angle=0.
        (void)read_n(p.peer_fd, 4);
        mock_write(p.peer_fd, resp.data(), resp.size());
    });

    auto origin = m.set_origin_soft();
    REQUIRE(origin.ok());

    auto angle = m.read();
    t.join();
    REQUIRE(angle.ok());
    CHECK(angle.value == doctest::Approx(0.0).epsilon(0.001));

    ::close(p.peer_fd);
}

// ─── auto_clear_protection ────────────────────────────────────────
//
// When the firmware refuses a MOVE (ack payload 0x00, typically because
// stall protection has latched), Motor::write should — if auto_clear is
// enabled — issue RELEASE_PROTECTION and retry the MOVE once. The
// retry's result is what gets returned.

TEST_CASE("Motor::write returns NotEnabled on refused MOVE when auto_clear is off") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d);
    // auto_clear defaults to false

    std::thread t([&] {
        // Read MOVE_ABS_AXIS request (11 bytes), respond with refusal (0x00).
        (void)read_n(p.peer_fd, 11);
        std::uint8_t body[] = {0xFB, 0x01, 0xF5, 0x00};  // payload 0x00 = refused
        std::uint8_t frame[5];
        std::memcpy(frame, body, 4);
        frame[4] = mks_servo::checksum8(body, 4);
        mock_write(p.peer_fd, frame, 5);
    });

    auto r = m.write(45.0, {}, /*blocking=*/false);
    t.join();
    CHECK_FALSE(r.ok());
    CHECK(r.status == MotorStatusEx::NotEnabled);
    ::close(p.peer_fd);
}

static void confirm_stall(int fd) {
    auto req = read_n(fd, 4);
    REQUIRE(req.size() == 4);
    REQUIRE(req[2] == 0x3e);
    const std::uint8_t stall[]{0xfb,1,0x3e,1,0x3b};
    mock_write(fd, stall, 5);
}

TEST_CASE("Motor::write recovers via release_protection + retry when auto_clear is on") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d);
    m.set_auto_clear_protection(true);

    std::thread t([&] {
        // 1. First MOVE — respond with refusal (0x00).
        auto req1 = read_n(p.peer_fd, 11);
        REQUIRE(req1.size() == 11);
        CHECK(req1[2] == 0xF5);  // MOVE_ABS_AXIS
        {
            std::uint8_t body[] = {0xFB, 0x01, 0xF5, 0x00};
            std::uint8_t frame[5];
            std::memcpy(frame, body, 4);
            frame[4] = mks_servo::checksum8(body, 4);
            mock_write(p.peer_fd, frame, 5);
        }

        confirm_stall(p.peer_fd);
        // 2. RELEASE_PROTECTION (0x3D, 4 bytes request).
        auto req2 = read_n(p.peer_fd, 4);
        REQUIRE(req2.size() == 4);
        CHECK(req2[2] == 0x3D);
        {
            std::uint8_t body[] = {0xFB, 0x01, 0x3D, 0x01};
            std::uint8_t frame[5];
            std::memcpy(frame, body, 4);
            frame[4] = mks_servo::checksum8(body, 4);
            mock_write(p.peer_fd, frame, 5);
        }

        // 3. Second MOVE_ABS_AXIS — respond with success (0x01).
        auto req3 = read_n(p.peer_fd, 11);
        REQUIRE(req3.size() == 11);
        CHECK(req3[2] == 0xF5);
        {
            std::uint8_t body[] = {0xFB, 0x01, 0xF5, 0x01};
            std::uint8_t frame[5];
            std::memcpy(frame, body, 4);
            frame[4] = mks_servo::checksum8(body, 4);
            mock_write(p.peer_fd, frame, 5);
        }
    });

    auto r = m.write(45.0, {}, /*blocking=*/false);
    t.join();
    CHECK(r.ok());
    CHECK(r.value);
    ::close(p.peer_fd);
}

TEST_CASE("Motor::write surfaces NotEnabled if the retry also gets refused (auto_clear on)") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 0x01, 100'000);
    Motor m(d);
    m.set_auto_clear_protection(true);

    std::thread t([&] {
        // Both MOVEs respond with refusal, plus the release in between.
        for (int i = 0; i < 2; ++i) {
            auto req = read_n(p.peer_fd, 11);
            REQUIRE(req.size() == 11);
            std::uint8_t body[] = {0xFB, 0x01, 0xF5, 0x00};
            std::uint8_t frame[5];
            std::memcpy(frame, body, 4);
            frame[4] = mks_servo::checksum8(body, 4);
            mock_write(p.peer_fd, frame, 5);
            if (i == 0) {
                confirm_stall(p.peer_fd);
                auto rel = read_n(p.peer_fd, 4);
                REQUIRE(rel.size() == 4);
                std::uint8_t rb[] = {0xFB, 0x01, 0x3D, 0x01};
                std::uint8_t rf[5];
                std::memcpy(rf, rb, 4);
                rf[4] = mks_servo::checksum8(rb, 4);
                mock_write(p.peer_fd, rf, 5);
            }
        }
    });

    auto r = m.write(45.0, {}, /*blocking=*/false);
    t.join();
    CHECK_FALSE(r.ok());
    CHECK(r.status == MotorStatusEx::NotEnabled);
    ::close(p.peer_fd);
}

TEST_CASE("A refused move without a confirmed stall never clears or retries") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 20000);
    Motor m(d);
    m.set_auto_clear_protection(true);
    std::thread peer([&]{
        REQUIRE(read_n(p.peer_fd, 11).size() == 11);
        const std::uint8_t refusal[]{0xfb,1,0xf5,0,0xf1};
        mock_write(p.peer_fd, refusal, 5);
        auto req = read_n(p.peer_fd, 4);
        REQUIRE(req.size() == 4);
        CHECK(req[2] == 0x3e);
        const std::uint8_t no_stall[]{0xfb,1,0x3e,0,0x3a};
        mock_write(p.peer_fd, no_stall, 5);
    });
    const auto r = m.write(45, {}, false);
    peer.join();
    CHECK(r.status == MotorStatusEx::NotEnabled);
    CHECK(read_n(p.peer_fd, 1, 0).empty());
    ::close(p.peer_fd);
}

TEST_CASE("Invalid coordinates and rejected commands send no motion frames") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 2000);
    Motor m(d);
    m.set_position_limits(-10, 10);
    CHECK(m.dispatch_write(20) == Transport::Status::InvalidArg);
    m.clear_position_limits();
    CHECK(m.write(NAN).status == MotorStatusEx::InvalidArg);
    CHECK(m.write(1e30).status == MotorStatusEx::InvalidArg);
    CHECK(m.write(0, {}, true, -1).status == MotorStatusEx::InvalidArg);
    m.set_gear_ratio(0);
    CHECK(m.write(1).status == MotorStatusEx::InvalidArg);
    CHECK(read_n(p.peer_fd, 1, 0).empty());
    ::close(p.peer_fd);
}

TEST_CASE("Soft zero changes the user frame only") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 50000);
    Motor m(d, {1, 4096});
    const auto resp = make_encoder_response(-4096);
    std::thread peer([&]{
        (void)read_n(p.peer_fd, 4);
        mock_write(p.peer_fd, resp.data(), resp.size());
    });
    const auto zero = m.set_origin_soft();
    peer.join();
    REQUIRE(zero.ok());
    CHECK(m.firmware_target_for(90) == -4096);
    CHECK(m.encoder_target_for(90) == 0);
    ::close(p.peer_fd);
}

TEST_CASE("Missing post-zero encoder sample blocks motion until resynchronised") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 50000);
    Motor m(d, {1, 4096});
    std::thread peer([&]{
        (void)read_n(p.peer_fd, 4);
        const std::uint8_t ack[]{0xfb,1,0x92,1,0x8f};
        mock_write(p.peer_fd, ack, 5);
        (void)read_n(p.peer_fd, 4);
    });
    auto zero = m.set_origin();
    peer.join();
    CHECK_FALSE(zero.ok());
    CHECK(m.write(90).status == MotorStatusEx::OriginUnknown);
    CHECK(read_n(p.peer_fd, 1, 0).empty());
    m.set_origin_offset_counts(5678);
    CHECK(m.encoder_target_for(90) == 9774);
    ::close(p.peer_fd);
}

TEST_CASE("A missed encoder sample breaks the consecutive window") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 30000);
    Motor m(d);
    std::atomic<int> reads{0};
    std::thread peer([&]{
        while (reads < 4 && read_n(p.peer_fd, 4, 150).size() == 4) {
            if (++reads == 2) continue;
            const auto response = make_encoder_response(0);
            mock_write(p.peer_fd, response.data(), response.size());
        }
    });
    CHECK(m.wait_for_position(0, 0, 300000, 2, 0, 0) == MotorStatusEx::OK);
    peer.join();
    CHECK(reads.load() == 4);
    ::close(p.peer_fd);
}

TEST_CASE("Incomplete characterization never passes with no measurements") {
    Transport t;
    RawDriver d(t);
    Motor m(d);
    mks_servo::CharacterizationSuite suite(m);
    CHECK_FALSE(suite.run_p1_precision(0, 0).ok);
    CHECK_FALSE(suite.run_p3_error_vs_rpm({100}, 0).ok);
    CHECK_FALSE(suite.run_s2_acceleration(600, {100}, 1, 0.001, 0).ok);
    CHECK_FALSE(suite.run_s2_acceleration(600, {}, 1, 0.001, 0).ok);
    CHECK_FALSE(suite.run_p5_follow_error().ok);
}

TEST_CASE("Velocity measurements require a start, measured speed and a stop ACK") {
    for (int scenario = 0; scenario < 4; ++scenario) {
        auto p = make_paired_transport();
        RawDriver d(p.transport, 1, 50000);
        Motor m(d);
        mks_servo::CharacterizationSuite suite(m);
        std::atomic<int> stops{0};
        std::thread peer([&]{
            bool moving = false;
            for (int i = 0; i < 6; ++i) {
                auto req = read_n(p.peer_fd, 3, 150);
                if (req.size() != 3) break;
                if (req[2] == 0xf6) {
                    auto data = read_n(p.peer_fd, 4);
                    if (data.size() != 4) break;
                    const bool stop = data[0] == 0 && data[1] == 0;
                    if (stop) ++stops;
                    const bool refuse = (!stop && scenario == 1) || (stops == 2 && scenario == 3);
                    std::uint8_t ack[]{0xfb,1,0xf6,static_cast<std::uint8_t>(!refuse),0};
                    ack[4] = mks_servo::checksum8(ack, 4);
                    mock_write(p.peer_fd, ack, 5);
                    moving = !stop && !refuse;
                    if (stops == 2 && refuse) break;
                } else {
                    CHECK(req[2] == 0x32);
                    (void)read_n(p.peer_fd, 1);
                    std::uint8_t speed[]{0xfb,1,0x32,0,static_cast<std::uint8_t>(!moving || scenario == 2 ? 0 : 100),0};
                    speed[5] = mks_servo::checksum8(speed, 5);
                    mock_write(p.peer_fd, speed, 6);
                    if (stops == 2) break;
                }
            }
        });
        auto r = suite.run_s2_acceleration(100, {100}, 1, 0.001, 0);
        peer.join();
        CHECK(stops.load() == 2);
        CHECK(r.ok == (scenario == 0));
        ::close(p.peer_fd);
    }
}

TEST_CASE("Limited travel blocks velocity tests and invalid profiles cause no flash writes") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 1000);
    Motor m(d);
    m.set_position_limits(-180, 180);
    mks_servo::CharacterizationSuite suite(m);
    CHECK_FALSE(suite.run_s2_acceleration(100, {100}, 1, 0.001, 0).ok);
    CHECK_FALSE(mks_servo::auto_calibrate(m).valid);
    mks_servo::Profile profile{};
    profile.current_limits.max_ma = 500;
    auto r = mks_servo::apply_profile_to_firmware(profile, d);
    CHECK(r.t_status == Transport::Status::InvalidArg);
    CHECK(read_n(p.peer_fd, 1, 0).empty());
    ::close(p.peer_fd);
}

TEST_CASE("P5 loses validity when angle feedback is lost after a confirmed start") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 50000);
    Motor m(d);
    mks_servo::CharacterizationSuite suite(m);
    std::thread peer([&]{
        const std::uint8_t ack[]{0xfb,1,0xf5,1,0xf2};
        (void)read_n(p.peer_fd, 11);
        mock_write(p.peer_fd, ack, 5);
        for (int i = 0; i < 2; ++i) {
            (void)read_n(p.peer_fd, 4);
            const auto response = make_encoder_response(0);
            mock_write(p.peer_fd, response.data(), response.size());
        }
        (void)read_n(p.peer_fd, 11);
        mock_write(p.peer_fd, ack, 5);
        const auto req = read_n(p.peer_fd, 4);
        REQUIRE(req.size() == 4);
        CHECK(req[2] == 0x39);
    });
    const auto p5 = suite.run_p5_follow_error(60, 0.1);
    peer.join();
    CHECK_FALSE(p5.ok);
    CHECK(p5.samples == 0);
    ::close(p.peer_fd);
}

TEST_CASE("A cache miss never starts a calibration without permission") {
    auto p = make_paired_transport();
    RawDriver d(p.transport, 1, 1000);
    Motor m(d);
    CHECK_FALSE(mks_servo::auto_calibrate_cached(m, "").valid);
    CHECK(read_n(p.peer_fd, 1, 0).empty());
    ::close(p.peer_fd);
}

TEST_CASE("Quarter-turn preparation is offset independent across the encoder range") {
    Transport t;
    RawDriver d(t);
    Motor m(d);
    for (double ratio : {0.5, 1.0, 4.0}) {
        m.set_gear_ratio(ratio);
        for (std::int64_t start : {-9000000000LL, -4096LL, 0LL, 4096LL, 9000000000LL}) {
            m.set_origin_offset_counts(start);
            for (int sign : {-1, 1}) {
                const auto rel = m.prepare_relative(90.0 * sign, start);
                const auto abs = m.prepare_absolute(90.0 * sign);
                REQUIRE(rel.ok());
                REQUIRE(abs.ok());
                const auto delta = static_cast<std::int32_t>(4096 * ratio * sign);
                CHECK(rel.value.wire_counts == delta);
                CHECK(abs.value.wire_counts == delta);
                CHECK(rel.value.encoder_target == start + delta);
                CHECK(abs.value.encoder_target == start + delta);
            }
        }
    }
    m.set_origin_offset_counts((1LL << 47) - 1);
    CHECK_FALSE(m.prepare_absolute(1.0).ok());
    m.set_origin_offset_counts(-(1LL << 47));
    CHECK_FALSE(m.prepare_absolute(-1.0).ok());
}
