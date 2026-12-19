// SPDX-License-Identifier: Apache-2.0
//
// Linux transport smoke tests on local descriptors and a pseudo-terminal.

#include "doctest/doctest.h"

#include <cstdlib>
#include <cstdint>

#include "mks_servo/transport.hpp"

using mks_servo::Transport;
using mks_servo::TransactResult;
using mks_servo::transact;

TEST_CASE("Transport: default-constructed is closed") {
    Transport t;
    CHECK_FALSE(t.is_open());
    CHECK(t.fd() == -1);
}

TEST_CASE("Transport: opening a bogus path returns OpenFailed, not crash") {
    Transport t;
    const auto s = t.open("/dev/this-device-does-not-exist-xyz", 38400);
    CHECK(s == Transport::Status::OpenFailed);
    CHECK_FALSE(t.is_open());
}

TEST_CASE("Transport: open with null path returns InvalidArg") {
    Transport t;
    CHECK(t.open(nullptr, 38400) == Transport::Status::InvalidArg);
}

TEST_CASE("Transport: open with zero baud returns InvalidArg") {
    Transport t;
    CHECK(t.open("/dev/null", 0) == Transport::Status::InvalidArg);
}

TEST_CASE("Transport: write/read on closed transport returns NotOpen") {
    Transport t;
    const std::uint8_t buf[1] = {0};
    std::uint8_t out[1];
    CHECK(t.write_all(buf, 1) == Transport::Status::NotOpen);
    CHECK(t.read_exact(out, 1, 1000) == Transport::Status::NotOpen);
}

TEST_CASE("Transport: move construction transfers ownership") {
    Transport a;
    Transport b(std::move(a));
    CHECK_FALSE(a.is_open());
    CHECK_FALSE(b.is_open());
}

TEST_CASE("transact: rejects payload larger than MAX_FRAME_SIZE") {
    Transport t;
    const auto r = transact(t, 1, 0x30, nullptr, 0, 99, 1000);
    CHECK(r.t_status == Transport::Status::InvalidArg);
}

TEST_CASE("Transport opens a Linux PTY in nonblocking raw mode at 256000 baud") {
    Transport peer(::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK));
    REQUIRE(peer.is_open());
    REQUIRE(::grantpt(peer.fd()) == 0);
    REQUIRE(::unlockpt(peer.fd()) == 0);
    Transport t;
    REQUIRE(t.open(::ptsname(peer.fd()), 256000) == Transport::Status::OK);
    struct termios2 tio{};
    REQUIRE(::ioctl(t.fd(), TCGETS2, &tio) == 0);
    CHECK(tio.c_ispeed == 256000);
    CHECK(tio.c_ospeed == 256000);
    CHECK((::fcntl(t.fd(), F_GETFL) & O_NONBLOCK) != 0);
    const std::uint8_t binary[]{0xfb, 0x0d, 0x0a, 0, 0x13, 0x11};
    std::uint8_t out[sizeof(binary)]{};
    for (auto* sender : {&peer, &t}) {
        auto* receiver = sender == &t ? &peer : &t;
        REQUIRE(sender->write_all(binary, sizeof(binary)) == Transport::Status::OK);
        REQUIRE(receiver->read_exact(out, sizeof(out), 100000) == Transport::Status::OK);
        CHECK(std::memcmp(out, binary, sizeof(out)) == 0);
    }
    CHECK(t.read_exact(out, 1, 0) == Transport::Status::ReadTimeout);
}

TEST_CASE("A full nonblocking pipe cannot trap a timed write") {
    int fd[2]{};
    REQUIRE(::pipe2(fd, O_NONBLOCK | O_CLOEXEC) == 0);
    Transport peer(fd[0]), writer(fd[1]);
    std::uint8_t bytes[4096]{};
    while (::write(writer.fd(), bytes, sizeof(bytes)) > 0) {}
    REQUIRE(errno == EAGAIN);
    CHECK(writer.write_all(bytes, 1, 5000) == Transport::Status::WriteFailed);
    REQUIRE(peer.read_exact(bytes, sizeof(bytes), 50000) == Transport::Status::OK);
    CHECK(writer.write_all(bytes, 1, 50000) == Transport::Status::OK);
}
