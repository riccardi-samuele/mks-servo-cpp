# Working without a motor

The test suite runs without a USB adapter, motor, power supply or real serial
port. Linux tests use socket pairs, a pseudo-terminal and a nonblocking pipe.
The pseudo-terminal checks Linux configuration and byte transport. It cannot
reproduce USB latency, RS-485 turnaround or firmware timing.

## Run the regression suite

From the repository root, with CMake, GCC or Clang and a C++17 toolchain,
run the following commands. The first configure fetches doctest 2.4.11.
For an offline build, add `-DFETCHCONTENT_SOURCE_DIR_DOCTEST=/path/to/doctest`
with an existing source checkout.

```sh
cmake -S . -B build-offline -DCMAKE_CXX_STANDARD=17 \
  -DMKS_SERVO_BUILD_TESTS=ON -DMKS_SERVO_BUILD_EXAMPLES=OFF \
  -DMKS_SERVO_WERROR=ON
cmake --build build-offline --parallel
ctest --test-dir build-offline --output-on-failure
```

Set `CMAKE_CXX_STANDARD=20` to check the second supported standard.
For additional diagnostics, configure separate build directories with
`-DCMAKE_CXX_FLAGS="-fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all -fno-omit-frame-pointer"`
or `-DCMAKE_CXX_FLAGS="-fsanitize=thread -g"`. Run ThreadSanitizer separately.
A sanitizer runtime that fails to initialize produces no test result.

| Question | Test source | Evidence |
|---|---|---|
| Can an invalid request send bytes? | [Protocol](../tests/test_protocol.cpp) and [raw driver](../tests/test_raw_driver_mock.cpp) | Invalid lengths, pointers and out-of-range arguments are rejected. |
| Can a late reply satisfy the next request? | [Raw driver](../tests/test_raw_driver_mock.cpp) | Wrong addresses, corrupt frames and stale completion events are skipped. The protocol has no sequence number to distinguish identical replies. |
| Is the serial path bounded? | [Transport](../tests/test_transport_compile.cpp) and [raw driver](../tests/test_raw_driver_mock.cpp) | PTY configuration, blocked writes, fragmented replies, byte budget and time budget. |
| Does an offset change a relative command? | [Motor](../tests/test_motor.cpp) and [scheduler](../tests/test_scheduler_mock.cpp) | Positive and negative offsets, several gear ratios, encoder boundaries and relative commands observed by a simulated motor. |
| Can one axis start after another fails? | [Group](../tests/test_motor_group.cpp) and [scheduler](../tests/test_scheduler_mock.cpp) | Batch preflight, runtime ACK failures, FIFO, four trigger types, transitive failures, cycles, cancellation and repeated plans. |
| Can missing measurements produce a recommendation? | [Motor](../tests/test_motor.cpp) and [envelope](../tests/test_envelope_compile.cpp) | No samples, missed feedback, refused starts and stops, invalid cache fields and cache misses. |

## Inspect a move without opening a device

```cpp
#include <mks_servo/motor.hpp>

int main() {
    using namespace mks_servo;
    Transport closed;
    RawDriver raw(closed, 1);
    Motor axis(raw, Mechanical{1.0, -3000});
    axis.set_speed_limit_rpm(150);
    const auto plan = axis.prepare_relative(90, -3000, {600, 200});
    if (!plan.ok()) return 1;
    return plan.value.wire_counts == 4096 &&
           plan.value.encoder_target == 1096 &&
           plan.value.params.rpm == 150 ? 0 : 2;
}
```

Both preparation methods are pure calculations. They return effective
parameters, a signed 32-bit wire value and a signed 64-bit encoder target.
This is also the point to inspect `LimitWarned` before using fire-and-forget
dispatch. The lower-level `RawDriver` has no knowledge of the mechanical
limits configured on a `Motor`.

### Coordinate conventions

For output angle θ and positive motor-to-output ratio g, let
`Q(θ) = round(θ × g × 16384 / 360)`. The driver supplies signed 48-bit
encoder readings. The library stores them and both origins in 64 bits.

| Operation | Command | Expected encoder |
|---|---|---|
| Absolute, user zero U and firmware zero F | F5 with Q(θ) + U − F | Q(θ) + U |
| Relative from measured E, within limits | F4 with Q(δ) | E + Q(δ) |
| Relative clamped to output angle L | F4 with Q(L) + U − E | Q(L) + U |

`Motor::move_relative` reads the current user angle and uses the absolute
write path. `Scheduler::move` sends F4. The legacy `angle_to_counts`
subtracts the offset and is retained for compatibility. Avoid it in motion
code. Scalar conversion helpers can return zero for invalid input. Use
`prepare_absolute` or `prepare_relative` when zero must be distinguished
from an error.

Construction and `set_origin_offset_counts` assume U and F coincide at the
specified encoder reading. `set_origin_soft` changes U alone. After a
confirmed hard zero, the next encoder sample anchors both. An ambiguous
zero command or missing sample invalidates the mapping. Restore it only
from a verified reference. A restart, velocity-mode run, or direct raw
command may change the relationship outside the library's knowledge.

## Before interpreting a bench result

- Keep the revision, operating mode, adapter, baud, supply, gear ratio
  and mechanical load with the trace. The historical benchmark tables
  describe earlier configurations.
- Compare complete replies with the expected address, opcode, length and
  payload. Capture encoder readings across zeroing and restart to check
  the two origins against an independent position reference.
- Compare the effective target, motion direction, overshoot, settling
  and stop behavior against physical observations. An ACK records a
  firmware response. An encoder window measures rotor position. Neither
  observation proves that a coupled mechanism has stopped.
- S2 and automatic calibration command continuous velocity. They require
  unrestricted travel and can cover hundreds of revolutions. Lost feedback
  or a failed stop can leave the drive moving. Treat any failed experiment
  as requiring independent inspection before issuing more commands.
- P1 and P3 repeat a setpoint. Readback spread at a stationary setpoint
  cannot establish repeatability from different approach directions or
  tracking at the requested speed. P5 samples a time window after the
  start ACK. Its samples can include time after arrival.
- Cache version 2 requires ten successful moves at the recommended
  settings. Old files are rejected. A two-argument `auto_calibrate_cached`
  only reads and checks communication. Its optional third argument
  `allow_motion=true` permits calibration after a miss or latency change.
  Keep a separate cache per setup. A latency check cannot detect a change
  in motor identity, firmware, gearing, supply or load.

The example binaries are separate from CTest. Some change flash settings,
enable drivers, clear protection or initiate motion.
