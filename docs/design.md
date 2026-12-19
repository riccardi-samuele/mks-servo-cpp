# Design notes

This document captures the non-obvious decisions in `mks-servo-cpp` and
the firmware quirks the design works around. It's intended for
contributors and curious users; everyday users only need the
[README](../README.md) and the inline header docs.

## API levels

Same architecture as the Python `mks-servo` reference. From top to
bottom:

```
┌────────────────────────────────────────────────────────────┐
│  Motor             ergonomic angle_deg / encoder-poll wait │  motor.hpp
├────────────────────────────────────────────────────────────┤
│  MotorGroup        N motors on N buses, batch dispatch     │  motor_group.hpp
├────────────────────────────────────────────────────────────┤
│  RawDriver         one method per firmware opcode (Level 3)│  raw_driver.hpp
├────────────────────────────────────────────────────────────┤
│  Transport         termios2 raw I/O + frame-scanning       │  transport.hpp
├────────────────────────────────────────────────────────────┤
│  protocol          build_frame / parse_frame / checksum8   │  protocol.hpp
└────────────────────────────────────────────────────────────┘
   rt.hpp adds optional mlockall / SCHED_FIFO / core pinning
   to any thread; the library doesn't call it internally.
```

Each level is usable independently. A power user can call `protocol` to
build a frame and write it to any fd; a typical user just touches
`Motor` and `MotorGroup`.

## Zero exceptions in the hot path

Every method that touches I/O returns an enum (`Transport::Status`,
`ParseStatus`, `MotorStatusEx`) or a `Result<T>` aggregate that bundles
the value with its status. No `throw` anywhere in headers. Reasons:

- Predictable cost. RT code can't tolerate stack unwinding mid-control
  loop.
- Easier to audit. Every failure point has an explicit branch.
- C linkage friendly. The header could be wrapped in a `extern "C"` API
  for FFI without changing the implementation.

Users who want exception ergonomics can wrap calls at the API edge:

```cpp
auto must_read(Motor& m) {
    auto r = m.read();
    if (!r.ok()) throw std::runtime_error("read failed");
    return r.value;
}
```

## Zero allocation in the hot path

Frame buffers have fixed capacity. Group polling uses scratch storage
allocated when adding motors. Scheduler registration and submission can
allocate. Keep plan building, characterization and cache I/O outside the
time-critical loop.

## Request and motion contracts

The driver uses one monotonic timeout across request writing and response
scanning. The scan budget also bounds work under continuous noise. A
descriptor supplied to the adopting constructor must be nonblocking to
bound writes under backpressure. Keep one owner per transport.

A blocking write first waits for the start response. Its position timeout
covers the subsequent encoder polls, including retries and intervals.
A failed read resets the consecutive sample count. Post-arrival draining
is separate and can add 15 ms for a motor or 20 ms per group member.
Operating-system scheduling and USB latency also affect observed duration.

[Coordinate conventions and regression tests](offline_validation.md)
describe absolute targets, pure deltas, limit policies and the cache.
The group validates the complete batch before issuing commands. During
transmission each motor receives an independent attempt. On a runtime
failure the caller can inspect the individual outcomes and must account
for already accepted moves.

## Firmware quirks the implementation works around

These are all real behaviours discovered during HIL bring-up on the
MKS SERVO42D V1.0.6 firmware. Understanding them is necessary to
understand why some methods do what they do.

### 1. Two responses per MOVE_*

With response notifications enabled, the development firmware emits
two responses for position commands.

- `0x01` ("started") within a few ms of the command landing
- `0x02` ("complete") when the motor's encoder has settled at the
  target — milliseconds to seconds later

Both frames share the same opcode (e.g. `0xF5`) and differ only in the
1-byte payload. The Python reference reads one ack synchronously and
its slow (200 ms) status polling effectively absorbs the second one
between calls. The C++ port polls encoder positions much faster, so we
need to be explicit:

- Wait for a start response matching address and opcode. Skip a stale
  completion within the same deadline. A limit-switch event or synchronous
  receipt cannot satisfy a start request.
- Drain briefly after reaching the encoder window. The protocol cannot
  distinguish two otherwise identical responses to successive commands.
- Automatic recovery defaults to off. When enabled for an absolute write,
  only an explicit refusal followed by confirmed stall and acknowledged
  release permits one retry. A timeout alone never authorizes a retry.

### 2. Feedback during position moves

Quoting the Python lib's own warning, confirmed in our HIL tests: polling
these registers during a closed-loop move can sabotage the move
(truncated frames, the motor undershooting). Position waits use
`read_encoder_addition`. S2 samples speed in velocity mode. P5 samples
following error during a commanded sweep.

### 3. Polling rate is bounded by the bus baud rate

Every encoder transact is roughly `frame_bytes * 10 / baud` seconds of
wire time:

- 38400 baud → ~5 ms per transact → max ~200 polls/s
- 256000 baud → ~1 ms per transact → max ~1000 polls/s

Motor and scheduler position waits poll back-to-back by default.
Group waits default to 50 ms between rounds. Choose an interval based
on the bus and controller under test.

### 4. Stall protection on unloaded motors

Aggressive moves (`acc=255`, `rpm=2000+`) on an unloaded NEMA17
sometimes trigger the firmware's stall-protection latch — transient
rotor vibration looks like a stall to the closed-loop FOC. After
protection trips, MOVE commands return `0x00` (refused) until you call
`RELEASE_PROTECTION` (cmd `0x3D`, exposed as
`RawDriver::release_protection()`). Mount the motor with realistic
inertia before pushing the parameters.

### 5. Flash writes need a settle window

`SET_ZERO_POINT`, `SET_BAUD`, `SET_WORK_CURRENT`, etc. are written to
the driver's flash. The firmware is briefly unresponsive immediately
after one of these (~200 ms). `Motor::set_origin` therefore sleeps
200 ms before the command and after a positive acknowledgement.
An uncertain result or a failed follow-up encoder sample invalidates
the origin. The library does not automatically repeat this flash write.

### 6. `MOVE_ABS_AXIS` "real-time target update" is conditional

The firmware spec lists MOVE_ABS_AXIS as supporting real-time target
updates (send a new MOVE_ABS_AXIS while the motor is already moving,
the firmware re-targets without stopping). The
[`hil_chained_moves` example](../examples/hil_chained_moves.cpp)
HIL-tested this on the development rig and found the behaviour to be
bimodal:

| When the second MOVE_ABS_AXIS is sent | Total time to final target | Behaviour |
|---|---|---|
| Before the motor enters its deceleration phase for the first target | ~2.7 × baseline | Firmware appears confused; enters a long low-velocity creep |
| After the motor would start decelerating (i.e. close to the first target) | ~0.9 × baseline (actually faster than baseline) | Firmware honors the new target cleanly; the original deceleration phase is replaced by continued cruise |

Practical consequence: the documented "real-time update" feature is
real but only works in a narrow window — specifically, when the
firmware is *about* to start decelerating for the original target. A
naive "retarget mid-motion" API would do the wrong thing most of the
time, so the library does **not** ship one in v1.0. Users who want to
chain moves on the same motor without a deceleration penalty can call
`RawDriver::dispatch_move_absolute_axis` directly with timing
estimated from a measured motion profile (peak rpm, acc time);
characterizing those numbers for the actual motor + load is part of
what the library expects callers to do upstream.

If you find a different firmware revision behaves differently, the
hil_chained_moves example can be re-run as a quick regression check.

### 7. Velocity-mode top speed is supply- and load-dependent

`MOVE_SPEED` (cmd 0xF6) runs the motor continuously at a commanded RPM
rather than to a position target. The firmware accepts targets up to
3000 RPM in vFOC work mode, but the actual sustained speed on a real
rig is bounded by supply voltage and load. The development
NEMA17 + 12V/3A + unloaded shaft caps out around 100 RPM in velocity
mode regardless of acc parameter; 24V + a representative load lifts
the same hardware to 1000+ RPM cleanly.

Practical consequence: do not assume `MOVE_SPEED(N)` reaches `N`.
Measure with `CharacterizationSuite::run_s2_acceleration()` on the
real setup and persist the achievable RPM in the application's motion
plan. Position-mode moves (`MOVE_ABS_AXIS`, `MOVE_REL_AXIS`) are NOT
subject to the same limit — they comfortably push the same hardware
above 2000 RPM transient.

## Why frame-scanning transact

The naive transact reads exactly `expected_bytes` from the fd and
parses them. That works if the bus is clean before every call. It
fails the moment any of the above quirks leave a stray frame in the
buffer — the naive parser reads the stray as the response and gets a
CRC mismatch.

`transact()` instead does a **sliding-window scan**:

1. Read enough bytes for one full frame.
2. Look for `HEAD_UP` (`0xFB`) at the current scan position.
3. Try `parse_frame` there.
4. Check checksum, address and opcode. Skip stale completion events when waiting for a move start.
5. Otherwise advance one byte and retry, refilling the buffer as needed.

Capped by `MAX_SCAN_BYTES = 256` to prevent spinning on line noise.

The scan counter survives buffer compaction. A single monotonic deadline
applies even when data arrives one byte at a time.

## Topology decisions

### v1.0: N motors, N buses (one motor per USB-RS485 adapter)

This is the only multi-motor topology supported in v1.0. Every motor
gets its own `Transport`, its own `RawDriver`, and its own `Motor`,
with no shared state between them. `MotorGroup` is a thin batch wrapper
over independent instances.

Skew across N motors when `dispatch_all` is called sequentially:
- ~1.4 ms per motor at 256k baud (frame write + start-ack read)
- 6 motors → ~8.4 ms first-to-last start skew
- At rpm=3000 that's ~150° of rotor difference — invisible to most
  applications

For sub-ms cross-motor synchronisation, run one thread per motor with
`rt::set_realtime_priority` + a shared `eventfd`/`futex` barrier, and
release them simultaneously. The library doesn't ship this pattern — it
lives in user code.

### Shared-bus (multiple motors on one fd) is **not** in v1.0

Implementable in principle (the firmware supports addressing up to 16
slaves on the same RS-485 line), but it requires a mutex over the
shared `Transport` and HIL coverage against multiple physical motors
on one bus. v1.0 ships only what has been HIL-validated; shared-bus
support is on the v1.1 roadmap once a multi-motor rig is available
for validation.

## Measured numbers (development NEMA17 + 12V/3A supply)

These historical values predate the current offline fixes.

| Operation | At 38400 baud | At 256000 baud |
|---|---:|---:|
| Single read_encoder transact | 4967 μs | 993 μs |
| Single MOVE dispatch (no ack) | ~5000 μs | ~1000 μs |
| Single MOVE dispatch + ack read | ~10000 μs | ~2000 μs |
| 90° quarter-turn, acc=255 | (saturates with poll) | **44.3 ms** |
| Fire-and-forget command queueing | n/a | **141 μs** |
| Soak — 200 moves continuous | n/a | 200/200, max 329 ms |

The 41–44 ms quarter-turn floor is firmware-limited (the acceleration
profile at `acc=255` reaches only ~730 rpm of peak velocity during a
90° turn — see [bench_quarter_turn](../examples/bench_quarter_turn.cpp)).
A higher-supply-voltage rig (24V) and a mechanically loaded shaft
would change these numbers; characterize your own setup before
publishing comparisons.

## What deliberately isn't here in v1.0

- **Profile YAML** — same schema as the Python lib, deferred to v1.1
  because it brings in a YAML parser dependency.
- **`SharedTransport`** — multiple motors on one bus. Deferred until
  multi-motor hardware is available for HIL.
- **macOS / Windows transport** — header-only API is portable but
  `transport.hpp` currently uses Linux termios2. Patches welcome.

## Acknowledgements

This port stands on the shoulders of the Python
[`mks-servo`](https://github.com/riccardi-samuele/mks-servo) library —
its protocol code, test vectors, and HIL learnings (especially the
firmware-quirk docstrings) directly informed every design decision
here. Wire-format compatibility with that library is enforced by the
test suite and is a load-bearing design constraint.
