// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 mks-servo-cpp contributors
//
// Serial transport for MKS SERVO42D over RS-485 (via a USB-RS485 adapter).
//
// Design constraints:
//   - Raw mode (no canonical processing, no echo, 8N1, no flow control).
//   - VMIN=0, VTIME=0: every read() is non-blocking; we use poll() to time
//     out at a precise microsecond granularity.
//   - Non-standard baud rates (notably 256000 — the firmware's fastest) via
//     Linux termios2 + BOTHER.
//   - No exceptions in the hot path; all errors are enum returns.
//   - Header-only, no thread safety at this layer (a SharedTransport wrapper
//     will add a mutex later for multi-driver-on-one-bus scenarios).
//
// Platform: Linux. macOS support (IOSSIOSPEED) and Windows (DCB) can be added
// later without changing this header's public surface.

#ifndef MKS_SERVO_TRANSPORT_HPP
#define MKS_SERVO_TRANSPORT_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>
#include <limits>

#include <string.h>  // memmove

#include "mks_servo/protocol.hpp"

#if defined(__linux__)
  #include <asm/termbits.h>     // struct termios2, BOTHER, TCGETS2/TCSETS2, CS8, CREAD, CLOCAL
  #include <errno.h>
  #include <fcntl.h>
  #include <poll.h>
  #include <sys/ioctl.h>
  #include <time.h>             // clock_gettime, CLOCK_MONOTONIC
  #include <unistd.h>
#else
  #error "mks_servo::Transport currently supports Linux only. Patches welcome."
#endif

namespace mks_servo {

namespace detail {
inline std::uint64_t monotonic_us() noexcept {
    struct timespec ts{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000ull
         + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ull;
}

inline std::uint64_t deadline_after(std::uint64_t us) noexcept {
    const auto now = monotonic_us();
    constexpr auto max = std::numeric_limits<std::uint64_t>::max();
    return us > max - now ? max : now + us;
}

inline std::uint64_t remaining_us(std::uint64_t deadline) noexcept {
    const auto now = monotonic_us();
    return deadline > now ? deadline - now : 0;
}
}  // namespace detail

class Transport {
public:
    enum class Status : std::uint8_t {
        OK             = 0,
        OpenFailed     = 1,
        ConfigFailed   = 2,
        WriteFailed    = 3,
        ReadTimeout    = 4,
        ReadFailed     = 5,
        NotOpen        = 6,
        InvalidArg     = 7,
    };

    Transport() noexcept = default;

    // Adopt an already-open file descriptor. The fd is closed when this
    // Transport is destroyed. Useful for:
    //   - tests using socketpair/pty to simulate a driver
    //   - advanced users who want to configure the fd themselves (e.g. with
    //     a custom termios layout, or on a non-Linux backend not yet
    //     supported by open()).
    // The fd is taken AS-IS — no termios reconfiguration is performed.
    explicit Transport(int adopted_fd) noexcept : fd_(adopted_fd) {}

    ~Transport() noexcept { close(); }

    Transport(const Transport&)            = delete;
    Transport& operator=(const Transport&) = delete;

    Transport(Transport&& other) noexcept : fd_(other.fd_) {
        other.fd_ = -1;
    }

    Transport& operator=(Transport&& other) noexcept {
        if (this != &other) {
            close();
            fd_       = other.fd_;
            other.fd_ = -1;
        }
        return *this;
    }

    // Open a serial device and configure it for raw, 8N1, no flow control,
    // at the requested baud rate.
    //
    //   path:  e.g. "/dev/ttyUSB0"
    //   baud:  any rate supported by the underlying USB-serial driver.
    //          Standard rates (38400, 115200) and non-standard (256000) all
    //          work via termios2 + BOTHER.
    Status open(const char* path, int baud) noexcept {
        close();
        if (!path || baud <= 0) return Status::InvalidArg;

        const int fd = ::open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) return Status::OpenFailed;

        struct termios2 tio{};
        if (::ioctl(fd, TCGETS2, &tio) != 0) {
            ::close(fd);
            return Status::ConfigFailed;
        }

        // Raw mode: zero all flags, then enable what we need.
        tio.c_iflag = 0;
        tio.c_oflag = 0;
        tio.c_lflag = 0;

        // Clear the baud bits, then enable BOTHER and explicit ispeed/ospeed.
        // 8N1, receiver on, ignore modem control lines (CLOCAL).
        // The bitwise-NOTs are cast to tcflag_t because some libc headers
        // define these constants as signed ints, producing sign-conversion
        // warnings under -Wsign-conversion.
        using Tcf = tcflag_t;
        tio.c_cflag &= static_cast<Tcf>(~static_cast<Tcf>(CBAUD));
        tio.c_cflag &= static_cast<Tcf>(~static_cast<Tcf>(CSIZE));
        tio.c_cflag &= static_cast<Tcf>(~static_cast<Tcf>(PARENB));
        tio.c_cflag &= static_cast<Tcf>(~static_cast<Tcf>(CSTOPB));
        tio.c_cflag &= static_cast<Tcf>(~static_cast<Tcf>(CRTSCTS));
        tio.c_cflag |= static_cast<Tcf>(BOTHER | CS8 | CREAD | CLOCAL);
        tio.c_ispeed = static_cast<speed_t>(baud);
        tio.c_ospeed = static_cast<speed_t>(baud);

        // VMIN=0, VTIME=0: read() returns immediately with whatever is in the
        // buffer (may be 0 bytes). We use poll() for the actual timeout.
        tio.c_cc[VMIN]  = 0;
        tio.c_cc[VTIME] = 0;

        if (::ioctl(fd, TCSETS2, &tio) != 0) {
            ::close(fd);
            return Status::ConfigFailed;
        }

        // Keep O_NONBLOCK so backpressure cannot trap a timed write.
        fd_ = fd;
        return Status::OK;
    }

    void close() noexcept {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool is_open() const noexcept { return fd_ >= 0; }
    int  fd()      const noexcept { return fd_; }

    // Discard any unread bytes in the input buffer.
    //
    // settle_ms: how long to wait for additional in-flight bytes to arrive
    // before considering the buffer drained. Useful immediately after a
    // MOVE_* dispatch where the firmware's "complete" response may still
    // be in transit across USB-FTDI when this is called. settle_ms=0
    // = best-effort drain of what's already buffered.
    //
    // Why a two-stage drain: TCFLSH alone does not always clear bytes
    // that are still sitting in the FTDI chip waiting to be pulled across
    // USB. The MKS firmware emits a "started" then a "complete" response
    // per MOVE_* command — without the wait, the complete response can
    // linger here and corrupt subsequent transactions.
    void drain_input(int settle_ms = 0) noexcept {
        if (fd_ < 0 || settle_ms < 0) return;
        std::uint8_t junk[64];
        // Cap work even if unsolicited telemetry arrives continuously.
        for (int batch = 0; batch < 16; ++batch) {
            struct pollfd pfd{};
            pfd.fd     = fd_;
            pfd.events = POLLIN;
            const int pr = ::poll(&pfd, 1, settle_ms);
            settle_ms = 0;  // only wait once; subsequent polls are immediate
            if (pr <= 0) break;
            const ssize_t r = ::read(fd_, junk, sizeof(junk));
            if (r <= 0) break;
        }
        ::ioctl(fd_, TCFLSH, TCIFLUSH);
    }

    Status write_all(const std::uint8_t* data, std::size_t n,
                     std::uint64_t timeout_us = 500'000) noexcept {
        return write_until(data, n, detail::deadline_after(timeout_us));
    }

    // Adopted descriptors must also be nonblocking for a hard write bound.
    Status write_until(const std::uint8_t* data, std::size_t n,
                       std::uint64_t deadline) noexcept {
        if (fd_ < 0) return Status::NotOpen;
        if (n && !data) return Status::InvalidArg;
        std::size_t off = 0;
        while (off < n) {
            if (wait_ready(POLLOUT, deadline, false) <= 0) return Status::WriteFailed;
            const ssize_t w = ::write(fd_, data + off, n - off);
            if (w < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            if (w <= 0) return Status::WriteFailed;
            off += static_cast<std::size_t>(w);
        }
        return Status::OK;
    }

    Status read_exact(std::uint8_t* out, std::size_t n,
                      std::uint64_t timeout_us) noexcept {
        return read_until(out, n, detail::deadline_after(timeout_us), timeout_us == 0);
    }

    Status read_until(std::uint8_t* out, std::size_t n,
                      std::uint64_t deadline, bool immediate = false) noexcept {
        if (fd_ < 0) return Status::NotOpen;
        if (n && !out) return Status::InvalidArg;
        std::size_t got = 0;
        while (got < n) {
            const int ready = wait_ready(POLLIN, deadline, immediate);
            if (ready == 0) return Status::ReadTimeout;
            if (ready < 0) return Status::ReadFailed;
            const ssize_t r = ::read(fd_, out + got, n - got);
            if (r < 0 && (errno == EINTR || errno == EAGAIN)) {
                if (immediate) return Status::ReadTimeout;
                continue;
            }
            if (r <= 0) return Status::ReadFailed;
            got += static_cast<std::size_t>(r);
            if (!immediate && !detail::remaining_us(deadline)) return Status::ReadTimeout;
        }
        return Status::OK;
    }

private:
    int fd_ = -1;

    int wait_ready(short events, std::uint64_t deadline, bool immediate) const noexcept {
        for (;;) {
            auto us = detail::remaining_us(deadline);
            if (!immediate && !us) return 0;
            // Keep each timespec representable even on 32-bit platforms.
            constexpr std::uint64_t chunk = 3'600'000'000ull;
            const auto part = us > chunk ? chunk : us;
            const timespec ts{static_cast<time_t>(part / 1'000'000),
                              static_cast<long>((part % 1'000'000) * 1000)};
            pollfd pfd{fd_, events, 0};
            const int rc = ::ppoll(&pfd, 1, &ts, nullptr);
            if (rc < 0 && errno == EINTR && !immediate) continue;
            if (rc == 0 && us > chunk) continue;
            if (rc <= 0) return rc;
            if (!immediate && !detail::remaining_us(deadline)) return 0;
            return (pfd.revents & events) ? 1 : -1;
        }
    }
};

// ─── transact: build frame, write, read, parse ─────────────────────
//
// One-shot request/response. The response payload is copied into the result
// (so the caller doesn't have to keep a buffer alive). Returns a result with
// a Transport::Status and (if Status==OK) a ParseStatus + payload.
//
// For fire-and-forget moves (no ack wanted), call write_all directly with a
// frame built via build_frame.

struct TransactResult {
    Transport::Status t_status     = Transport::Status::OK;
    ParseStatus       parse_status = ParseStatus::OK;
    std::uint8_t      addr         = 0;
    std::uint8_t      code         = 0;
    std::uint8_t      payload[MAX_FRAME_SIZE]{};
    std::size_t       payload_len  = 0;
};

inline TransactResult transact(Transport&    transport,
                               std::uint8_t  addr,
                               std::uint8_t  code,
                               const std::uint8_t* data,
                               std::size_t   data_len,
                               std::size_t   expected_payload_len,
                               std::uint64_t timeout_us,
                               bool expect_move_start = false) noexcept {
    TransactResult res;
    if (expected_payload_len > MAX_FRAME_SIZE - FRAME_OVERHEAD) {
        res.t_status = Transport::Status::InvalidArg;
        return res;
    }
    const auto deadline = detail::deadline_after(timeout_us);

    std::uint8_t req[MAX_FRAME_SIZE];
    const auto req_n = build_frame(req, sizeof(req), addr, code, data, data_len);
    if (req_n == 0) {
        res.t_status = Transport::Status::InvalidArg;
        return res;
    }

    transport.drain_input();

    res.t_status = transport.write_until(req, req_n, deadline);
    if (res.t_status != Transport::Status::OK) return res;

    const std::size_t want = FRAME_OVERHEAD + expected_payload_len;
    // Frame-scanning read loop. The MKS firmware sends *two* responses per
    // MOVE_* command (start + complete), so a previous fire-and-forget MOVE
    // can leave stray ack frames in the bus buffer. We sliding-window over
    // the input: at each scan position, check if a valid `want`-byte frame
    // with the right opcode starts there; if not, advance one byte. This
    // works even when stray frames have a different length than `want`,
    // because we never throw away bytes we haven't tried as a frame start.
    //
    // Bounded by MAX_SCAN_BYTES so line noise can't spin us forever.
    // Allow up to 16 frames worth of garbage before giving up; in practice
    // the firmware emits at most ~2 stray ack frames per pending MOVE_*.
    constexpr std::size_t MAX_SCAN_BYTES = MAX_FRAME_SIZE * 16;
    constexpr std::size_t BUF_CAPACITY   = MAX_FRAME_SIZE * 2;
    std::uint8_t buf[BUF_CAPACITY];
    std::size_t  buf_n    = 0;
    std::size_t  scan_pos = 0;

    for (std::size_t scanned = 0; scanned < MAX_SCAN_BYTES; ++scanned) {
        // Ensure buf[scan_pos..scan_pos+want) is filled. Compact when we'd
        // otherwise overflow the buffer.
        while (buf_n - scan_pos < want) {
            if (buf_n + (want - (buf_n - scan_pos)) > BUF_CAPACITY) {
                std::memmove(buf, buf + scan_pos, buf_n - scan_pos);
                buf_n   -= scan_pos;
                scan_pos = 0;
            }
            const std::size_t need = want - (buf_n - scan_pos);
            res.t_status = transport.read_until(buf + buf_n, need, deadline);
            if (res.t_status != Transport::Status::OK) return res;
            buf_n += need;
        }

        if (buf[scan_pos] == HEAD_UP) {
            const auto pf = parse_frame(buf + scan_pos, want);
            if (pf.status == ParseStatus::OK && pf.addr == addr
                && (code == 0 || pf.code == code)) {
                // A late completion of the previous move has the same opcode.
                // Consume it without treating it as a refusal or retrying.
                if (expect_move_start && pf.payload_len == 1 && pf.payload[0] == 2) {
                    scan_pos += want;
                    scanned += want - 1;
                    continue;
                }
                res.t_status     = Transport::Status::OK;
                res.parse_status = ParseStatus::OK;
                res.addr         = pf.addr;
                res.code         = pf.code;
                res.payload_len  = pf.payload_len;
                std::memcpy(res.payload, pf.payload, pf.payload_len);
                return res;
            }
        }
        // Not HEAD_UP or parse/code mismatch — advance one byte. Never
        // discard bytes we haven't tried as frame starts.
        scan_pos += 1;
    }

    res.t_status = Transport::Status::ReadFailed;
    return res;
}

}  // namespace mks_servo

#endif  // MKS_SERVO_TRANSPORT_HPP
