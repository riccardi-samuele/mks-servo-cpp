# Motor Profile Provisioning Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a safe C++17 workflow that exports a known-good MKS SERVO42D profile, applies only cloneable settings to compatible motors, requires a manual power cycle, and certifies exact configuration plus five stable `+/-90 deg` motion cycles.

**Architecture:** Extend the existing header-only protocol layer with typed V1.0.9 configuration operations, then add small header-only domain, provisioning, and certification units that are testable with fake drivers and a fake clock. Keep YAML/JSON and the guided executable behind an optional CMake target so normal `mks_servo` consumers gain no link dependency.

**Tech Stack:** C++17, existing `mks_servo` header-only API, CMake 3.16+, doctest 2.4.11, Linux `socketpair` protocol tests, yaml-cpp 0.8.0 and nlohmann/json 3.11.3 for the optional CLI.

---

## Scope and safety decisions locked by this plan

- Target hardware and all three firmware-version bytes must exactly match the source.
- The supported first target is RS485 SERVO42D hardware ID `1`; other hardware is inspected but not provisioned.
- Use named setters only. Never expose or call bulk write opcode `0x46`.
- Preserve serial path, slave/group address, origin, zero/homing state, encoder calibration, PID, and per-motor characterization.
- Clone baud, work mode/current, hold current, subdivision, enable level, direction, screen-off, stall protection, interpolation, response behaviour, MODBUS state, heartbeat, and arrival threshold.
- Reject golden profiles with `respond_enabled=false` or `modbus_enabled=true`; such a target could not remain safely observable through this library. Require `active_enabled=true` for motion-completion telemetry.
- Holding-current opcode is `0x9B` and direction opcode is `0x86` for the V1.0.9 protocol. The current constants in `raw_driver.hpp` are corrected under exact-frame tests.
- Configuration application always returns `RebootRequired`; verification must happen in a new CLI invocation after manual power removal/restoration.
- A caller must supply the target's own encoder-origin count, gear ratio, and safe position limits before certification. These values are never copied from the source.
- One USB-RS485 adapter carries only one transaction at a time. Certification samples encoder and protection status in a tight deterministic loop; it does not issue overlapping frames on one adapter.

## File map

### Header-only library

- Modify `include/mks_servo/protocol.hpp`: allow V1.0.9's 38-byte configuration response.
- Modify `include/mks_servo/raw_driver.hpp`: typed firmware/configuration reads and semantic setters.
- Modify `include/mks_servo/profile.hpp`: keep existing runtime profile helpers compatible and apply the now-supported fields.
- Create `include/mks_servo/firmware_config.hpp`: firmware identity, normalized 34-byte configuration, baud conversion, and validation.
- Create `include/mks_servo/provisioning_types.hpp`: golden profile, snapshot, diff, journal, status, error, and report value types.
- Create `include/mks_servo/provisioning.hpp`: inspect, diff, apply, static verify, and restore algorithms.
- Create `include/mks_servo/certification.hpp`: injectable-clock dynamic certification state machine and source baseline export.

### Optional CLI

- Create `tools/profile_document.hpp`: YAML/JSON persistence declarations.
- Create `tools/profile_document.cpp`: strict schema parser/writer and atomic file replacement.
- Create `tools/mks_servo_profile.cpp`: command parsing and guided command orchestration.
- Modify `CMakeLists.txt`: optional CLI switch and dependency targets.

### Tests and documentation

- Modify `tests/test_raw_driver_mock.cpp`: exact V1.0.9 wire-frame coverage.
- Create `tests/test_firmware_config.cpp`: parsing and validation tests.
- Create `tests/test_provisioning.cpp`: fake-driver inspection/apply/restore tests.
- Create `tests/test_certification.cpp`: fake-motor/fake-clock motion tests.
- Create `tests/test_profile_document.cpp`: YAML/JSON round-trip and schema rejection.
- Create `tests/test_profile_cli.cpp`: subprocess-level CLI state/exit-code tests using a pseudo-terminal fixture.
- Modify `tests/CMakeLists.txt`: register the new tests conditionally.
- Create `docs/motor_profile_provisioning.md`: operator guide and HIL checklist.
- Modify `README.md`: link the provisioning guide and show the shortest safe workflow.
- Modify `CHANGELOG.md`: document the feature and corrected V1.0.9 opcodes.

## Task 1: Add exact V1.0.9 configuration protocol support

**Files:**

- Modify: `include/mks_servo/protocol.hpp`
- Modify: `include/mks_servo/raw_driver.hpp`
- Create: `include/mks_servo/firmware_config.hpp`
- Modify: `tests/test_raw_driver_mock.cpp`
- Create: `tests/test_firmware_config.cpp`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write failing tests for version and 34-byte configuration reads**

Add socketpair cases that require the exact request bytes and return exact payloads:

```cpp
TEST_CASE("RawDriver reads V1.0.9 identity") {
    // Request: FA 01 40 3B
    // Response payload: calibrated+hardware 0x11, firmware 1.0.9.
    auto r = drv.read_firmware_identity();
    REQUIRE(r.ok());
    CHECK(r.value.calibrated);
    CHECK(r.value.hardware_id == 1);
    CHECK(r.value.firmware == std::array<std::uint8_t, 3>{{1, 0, 9}});
}

TEST_CASE("RawDriver reads and normalizes the 34-byte config block") {
    auto r = drv.read_all_config();
    REQUIRE(r.ok());
    CHECK(r.value.mode == WorkMode::SR_vFOC);
    CHECK(r.value.work_current_ma == 1600);
    CHECK(r.value.hold_current_pct == 50);
    CHECK(r.value.microsteps == 16);
    CHECK(r.value.baud_bps == 256000);
    CHECK(r.value.raw.size() == 34);
}
```

Populate payload indexes `0..16` exactly as specified in manual section 5.7.2; retain all 34 bytes in `FirmwareConfig::raw`.

- [ ] **Step 2: Run the focused tests and verify the compile failure**

Run:

```bash
cmake -S . -B build -DMKS_SERVO_BUILD_TESTS=ON -DMKS_SERVO_BUILD_EXAMPLES=OFF
cmake --build build --target test_raw_driver_mock test_firmware_config -j2
```

Expected: FAIL because `FirmwareIdentity`, `FirmwareConfig`, and the two read methods do not exist.

- [ ] **Step 3: Add firmware types, strict decoding, and a large enough frame buffer**

Create the public types and validation surface in `firmware_config.hpp`:

```cpp
struct FirmwareIdentity {
    bool calibrated = false;
    std::uint8_t hardware_id = 0;
    std::array<std::uint8_t, 3> firmware{{0, 0, 0}};
};

enum class EnableLevel : std::uint8_t { ActiveLow = 0, ActiveHigh = 1, Always = 2 };

struct ArrivalThreshold {
    bool enabled = true;
    std::uint16_t counts = 200;
};

struct FirmwareConfig {
    WorkMode mode = WorkMode::SR_vFOC;
    std::uint16_t work_current_ma = 1500;
    std::uint8_t hold_current_pct = 50;
    std::uint16_t microsteps = 16;
    EnableLevel enable_level = EnableLevel::Always;
    Direction direction = Direction::CW;
    bool auto_screen_off = false;
    bool stall_protection = false;
    bool interpolation = true;
    int baud_bps = 38400;
    std::uint8_t slave_addr = 1;
    std::uint8_t group_addr = 0;
    bool respond_enabled = true;
    bool active_enabled = true;
    bool modbus_enabled = false;
    bool key_lock = false;
    std::uint32_t heartbeat_ms = 0;
    ArrivalThreshold arrival{};
    std::array<std::uint8_t, 34> raw{};
};

bool decode_firmware_config(const std::array<std::uint8_t, 34>& raw,
                            FirmwareConfig& out) noexcept;
bool baud_code_to_bps(std::uint8_t code, int& out) noexcept;
bool baud_bps_to_code(int bps, std::uint8_t& out) noexcept;
```

Move `WorkMode` and `Direction` from `raw_driver.hpp` into
`firmware_config.hpp`; `raw_driver.hpp` includes that header. This keeps the
configuration model independent and prevents a circular include. Preserve the
existing enum names and numeric values so current callers remain source
compatible.

Increase `MAX_FRAME_SIZE` in `protocol.hpp` from `16` to `64`. Decode hold index as `(raw[3] + 1) * 10`, subdivision byte `0` as `256`, direction from `raw[6]`, baud from `raw[10]`, and response flags from `raw[13]`/`raw[14]`. Reject unknown enum values, hold indexes above eight, and baud codes outside `1..7`.

Add `READ_VERSION = 0x40`; make `read_firmware_identity()` transact for four payload bytes and make `read_all_config()` transact for 34 bytes before calling the decoder.

- [ ] **Step 4: Write failing exact-frame tests for every cloneable setter**

Use a table-driven helper to verify opcode, payload, checksum, ACK propagation, and validation. The expected mapping is:

```cpp
CHECK_FRAME(set_work_mode(WorkMode::SR_vFOC),       0x82, {0x05});
CHECK_FRAME(set_work_current_ma(1600),              0x83, {0x06, 0x40});
CHECK_FRAME(set_hold_current_pct(50),               0x9B, {0x04});
CHECK_FRAME(set_subdivision(256),                    0x84, {0x00});
CHECK_FRAME(set_enable_level(EnableLevel::Always),  0x85, {0x02});
CHECK_FRAME(set_direction(Direction::CCW),           0x86, {0x01});
CHECK_FRAME(set_auto_screen_off(true),               0x87, {0x01});
CHECK_FRAME(set_stall_protection(true),              0x88, {0x01});
CHECK_FRAME(set_interpolation(true),                 0x89, {0x01});
CHECK_FRAME(set_baud_bps(256000),                    0x8A, {0x07});
CHECK_FRAME(set_response_behavior(true, true),       0x8C, {0x01, 0x01});
CHECK_FRAME(set_modbus_enabled(false),               0x8E, {0x00});
CHECK_FRAME(set_heartbeat_ms(1000),                  0x98, {0x00, 0x00, 0x03, 0xE8});
CHECK_FRAME(set_arrival_threshold({true, 50}),       0x95, {0x01, 0x00, 0x32});
```

Also assert invalid current, hold percentage, subdivision, baud, and zero arrival threshold return `Transport::Status::InvalidArg` without writing a byte.

- [ ] **Step 5: Implement semantic setters and parameter reads**

Correct the opcode constants and add the setters above. Add a private `invalid_result<T>()` helper so validation remains exception-free.

Implement individual read command `FA addr 00 parameter crc` for heartbeat and arrival threshold. The specialized helper must accept either the expected payload length or the documented two-byte `FF FF` unsupported response; do not use a fixed-length transaction that blocks waiting for four heartbeat bytes after receiving a six-byte unsupported frame.

Expose:

```cpp
template <typename T> struct SupportedValue {
    bool supported = false;
    T value{};
};

Result<SupportedValue<std::uint32_t>> read_heartbeat_ms() noexcept;
Result<SupportedValue<ArrivalThreshold>> read_arrival_threshold() noexcept;
```

- [ ] **Step 6: Run protocol tests and commit**

Run:

```bash
cmake --build build --target test_raw_driver_mock test_firmware_config -j2
ctest --test-dir build -R 'test_(raw_driver_mock|firmware_config)' --output-on-failure
```

Expected: both tests PASS.

Commit:

```bash
git add include/mks_servo/protocol.hpp include/mks_servo/raw_driver.hpp \
  include/mks_servo/firmware_config.hpp tests/test_raw_driver_mock.cpp \
  tests/test_firmware_config.cpp tests/CMakeLists.txt
git commit -m "feat(protocol): add V1.0.9 config access"
```

## Task 2: Define the golden profile, validation, and semantic diff

**Files:**

- Create: `include/mks_servo/provisioning_types.hpp`
- Modify: `include/mks_servo/profile.hpp`
- Create: `tests/test_provisioning.cpp`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write failing value-model and validation tests**

Cover exact compatibility, unsafe communication modes, per-motor exclusions, and deterministic diff ordering:

```cpp
TEST_CASE("golden profile rejects an unobservable transport") {
    auto p = valid_golden();
    p.configuration.respond_enabled = false;
    CHECK_FALSE(validate_golden_profile(p).ok());
    p = valid_golden();
    p.configuration.modbus_enabled = true;
    CHECK_FALSE(validate_golden_profile(p).ok());
}

TEST_CASE("semantic diff excludes target identity and origin") {
    auto p = valid_golden();
    auto s = matching_snapshot(p);
    s.config.slave_addr = 17;
    s.origin_encoder_counts = 123456;
    CHECK(diff_profile(p, s).fields.empty());
}

TEST_CASE("firmware patch mismatch is incompatible") {
    auto p = valid_golden();
    auto s = matching_snapshot(p);
    s.identity.firmware[2] = 8;
    CHECK(diff_profile(p, s).compatibility == Compatibility::FirmwareMismatch);
}
```

- [ ] **Step 2: Run the test target and verify it fails to compile**

Run:

```bash
cmake --build build --target test_provisioning -j2
```

Expected: FAIL because `provisioning_types.hpp` and its functions do not exist.

- [ ] **Step 3: Implement focused, versioned value types**

Define these stable public types:

```cpp
enum class ProvisioningPhase : std::uint8_t {
    Uninspected, Inspected, Applying, RebootRequired, Verifying, Certified, Failed
};
enum class Compatibility : std::uint8_t {
    Compatible, UnsupportedHardware, HardwareMismatch, FirmwareMismatch
};
enum class ProvisioningCode : std::uint8_t {
    Ok, InvalidProfile, TransportError, ParseError, UnsupportedParameter,
    AckRejected, PartialApply, RebootRequired, StaticMismatch, UnsafeRange,
    MotionTimeout, Unstable, ProtectionActive, PerformanceMismatch
};

struct DynamicAcceptance {
    std::uint8_t cycles = 5;
    double excursion_deg = 90.0;
    MoveParams move{600, 100};
    std::int32_t final_tolerance_counts = 50;
    std::int32_t stability_delta_counts = 2;
    std::uint8_t stable_samples = 3;
    std::uint64_t sample_interval_us = 15'000;
    std::uint64_t move_timeout_us = 2'000'000;
    std::uint64_t settle_timeout_us = 500'000;
    double baseline_ratio_limit = 1.15;
    std::uint64_t baseline_margin_us = 20'000;
};

struct GoldenMotorProfile {
    std::uint32_t schema_version = 1;
    std::string source_fingerprint;
    FirmwareIdentity identity{};
    FirmwareConfig configuration{};
    DynamicAcceptance acceptance{};
    DynamicBaseline baseline{};
};

struct ObservedMotorSnapshot {
    FirmwareIdentity identity{};
    FirmwareConfig config{};
    std::int64_t origin_encoder_counts = 0;
};
```

Add `FieldDiff {name, expected, observed}`, `ProfileDiff`, `FieldWrite`, `ApplyJournal`, `ProvisioningError`, `StaticVerificationReport`, `MoveMeasurement`, `DynamicBaseline`, `DynamicReport`, and `CertificationReport`. Use fixed or bounded containers in motion-path reports; strings and vectors are acceptable in provisioning/CLI paths.

- [ ] **Step 4: Implement strict validation and diff functions**

Implement:

```cpp
ValidationReport validate_golden_profile(const GoldenMotorProfile&) noexcept;
Compatibility compatibility_with(const GoldenMotorProfile&,
                                 const FirmwareIdentity&) noexcept;
ProfileDiff diff_profile(const GoldenMotorProfile&,
                         const ObservedMotorSnapshot&);
```

Validate schema `1`, hardware ID `1`, calibrated source, exact supported baud, safe response/MODBUS/active flags, five non-zero cycles, positive timeouts, positive gear-independent excursion, valid current/microsteps/hold percentage, and a non-empty certified baseline. Emit diffs in application order and never compare raw bytes, address/group, key lock, origin/homing bytes, calibration, PID, or characterization.

- [ ] **Step 5: Extend the legacy helper without changing its signature**

Make `apply_profile_to_firmware()` apply all fields currently present in `Profile::Config`, now including hold current and direction:

```cpp
if (!step(raw.set_hold_current_pct(p.config.hold_current_pct), "hold_current_pct")) return r;
if (!step(raw.set_direction(p.config.direction), "direction")) return r;
```

Keep slave address untouched. Add a regression test that captures the five expected setter frames.

- [ ] **Step 6: Run tests and commit**

Run:

```bash
cmake --build build --target test_provisioning test_raw_driver_mock -j2
ctest --test-dir build -R 'test_(provisioning|raw_driver_mock)' --output-on-failure
```

Expected: PASS.

Commit:

```bash
git add include/mks_servo/provisioning_types.hpp include/mks_servo/profile.hpp \
  tests/test_provisioning.cpp tests/test_raw_driver_mock.cpp tests/CMakeLists.txt
git commit -m "feat(profile): add golden profile model"
```

## Task 3: Implement inspection and fail-closed static verification

**Files:**

- Create: `include/mks_servo/provisioning.hpp`
- Modify: `tests/test_provisioning.cpp`

- [ ] **Step 1: Add fake-driver tests for inspection failures and optional parameters**

Define a `FakeProvisioningDriver` that scripts typed results and records calls. Test:

```cpp
TEST_CASE("inspection reads identity config heartbeat and arrival once") {
    FakeProvisioningDriver d;
    auto r = inspect_motor(d);
    REQUIRE(r.ok());
    CHECK(d.calls == std::vector<std::string>{
        "identity", "all_config", "heartbeat", "arrival", "encoder"});
}

TEST_CASE("inspection distinguishes unsupported parameter from bus failure") {
    FakeProvisioningDriver d;
    d.heartbeat.value.supported = false;
    CHECK(inspect_motor(d).error.code == ProvisioningCode::UnsupportedParameter);
    d.fail_heartbeat_transport = true;
    CHECK(inspect_motor(d).error.code == ProvisioningCode::TransportError);
}

TEST_CASE("static mismatch blocks motion eligibility") {
    auto report = verify_profile(golden, mismatching_snapshot);
    CHECK_FALSE(report.passed);
    CHECK(report.error.code == ProvisioningCode::StaticMismatch);
}
```

- [ ] **Step 2: Run and observe the missing API failure**

Run `cmake --build build --target test_provisioning -j2`.

Expected: FAIL because `inspect_motor()` and `verify_profile()` are undefined.

- [ ] **Step 3: Implement generic inspection with precise error mapping**

Add a template so tests do not require a real serial device:

```cpp
template <class Driver>
InspectionResult inspect_motor(Driver& driver) noexcept {
    InspectionResult out;
    // Read in the tested order. Convert each Result failure immediately to
    // phase=Inspected and TransportError/ParseError/UnsupportedParameter.
    // Copy heartbeat and arrival into the normalized FirmwareConfig.
    // Capture encoder only as target evidence, never as cloneable config.
    return out;
}
```

`InspectionResult` contains `ObservedMotorSnapshot`, an explicit `ok()` flag, and one structured error. It never substitutes defaults when V1.0.9 returns unsupported parameter `FF FF`.

- [ ] **Step 4: Implement static verification as a pure function**

`verify_profile(profile, snapshot)` first validates the golden document, then checks compatibility, then calls `diff_profile`. Return `passed=true` only for an empty cloneable-field diff. Preserve every field difference in the report and set `motion_allowed` equal to `passed`.

- [ ] **Step 5: Run tests and commit**

Run:

```bash
cmake --build build --target test_provisioning -j2
ctest --test-dir build -R test_provisioning --output-on-failure
```

Expected: PASS.

Commit:

```bash
git add include/mks_servo/provisioning.hpp tests/test_provisioning.cpp
git commit -m "feat(profile): inspect and verify motors"
```

## Task 4: Implement journaled apply and explicit restore

**Files:**

- Modify: `include/mks_servo/provisioning.hpp`
- Modify: `tests/test_provisioning.cpp`

- [ ] **Step 1: Add failing tests for dry-run, ordering, partial writes, and restore**

Assert the exact semantic order:

```cpp
const std::vector<std::string> expected = {
    "work_mode", "work_current_ma", "hold_current_pct", "microsteps",
    "enable_level", "direction", "auto_screen_off", "stall_protection",
    "interpolation", "heartbeat_ms", "arrival_threshold",
    "response_behavior", "modbus_enabled", "baud_bps"
};
CHECK(apply_profile(d, golden, before, false).journal.names() == expected);
```

Test that `dry_run=true` performs zero setter calls, unchanged fields are skipped, an ACK false on the fourth changed field stops all later setters, the journal marks the first three acknowledged fields, and every successful apply ends in `ProvisioningPhase::RebootRequired` with code `RebootRequired`.

For restore, build a restore profile only from the snapshot's cloneable values and assert address, group, origin, and raw reserved bytes are not written.

- [ ] **Step 2: Run and verify failures**

Run `ctest --test-dir build -R test_provisioning --output-on-failure`.

Expected: FAIL because apply/restore functions do not exist.

- [ ] **Step 3: Implement one write adapter and deterministic application**

Add one internal dispatcher:

```cpp
template <class Driver>
Result<bool> write_field(Driver& d, const FieldDiff& f,
                         const FirmwareConfig& desired) noexcept;
```

`apply_profile()` must:

1. validate profile and compatibility before disabling or writing;
2. retain the caller-provided `before` snapshot in the returned result;
3. disable the motor once, accepting only a successful ACK;
4. write changed fields in the tested order;
5. journal `Pending`, `Acknowledged`, `ObservedNow`, `PendingReboot`, or
   `Failed` per field;
6. attempt immediate readback through `read_all_config()` after each field represented in the 34-byte block;
7. read heartbeat/arrival through individual parameter reads;
8. put response, MODBUS, and baud last;
9. report partial application and the safe next action on first failure;
10. return `RebootRequired` after every successful non-dry apply.

An immediate mismatch for a documented boot-latched field is recorded as
`PendingReboot`, not treated as an apply failure after a successful ACK. A
mismatch for a live field is `Failed`. Exact equality for every field remains
mandatory during the fresh post-power-cycle verification.

Do not automatically re-enable a modified motor before the required reboot.

- [ ] **Step 4: Implement explicit restore through the same engine**

Expose:

```cpp
template <class Driver>
ApplyResult restore_snapshot(Driver& driver,
                             const ObservedMotorSnapshot& current,
                             const ObservedMotorSnapshot& saved,
                             bool dry_run = false) noexcept;
```

Require current identity to equal saved identity. Reuse semantic diff/order/journaling, restore only cloneable fields, and return `RebootRequired`. Never replay `saved.config.raw` through `0x46`.

- [ ] **Step 5: Run tests and commit**

Run:

```bash
cmake --build build --target test_provisioning -j2
ctest --test-dir build -R test_provisioning --output-on-failure
```

Expected: PASS including partial-apply and restore cases.

Commit:

```bash
git add include/mks_servo/provisioning.hpp tests/test_provisioning.cpp
git commit -m "feat(profile): journal apply and restore"
```

## Task 5: Implement deterministic dynamic certification

**Files:**

- Create: `include/mks_servo/certification.hpp`
- Create: `tests/test_certification.cpp`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write fake-clock tests for a successful 20-leg run**

Create a `FakeCertificationMotor` with this interface:

```cpp
Result<bool> enable(bool);
Result<bool> move_absolute_axis(std::int32_t counts,
                                std::uint16_t rpm,
                                std::uint8_t acc);
Result<std::int64_t> read_encoder_addition();
Result<bool> read_protect_status();
Result<bool> emergency_stop();
```

Create `FakeClock::now_us()` and `FakeClock::sleep_us()` that advance virtual time. Feed samples that enter the 50-count window and then produce three samples with deltas `2, 1`. Assert:

```cpp
auto r = run_dynamic_certification(motor, fixture, golden.acceptance,
                                   golden.baseline, clock);
REQUIRE(r.passed);
CHECK(r.moves.size() == 20);
CHECK(r.commanded_targets == std::vector<double>{
    90, 0, -90, 0, 90, 0, -90, 0, 90, 0, -90, 0,
    90, 0, -90, 0, 90, 0, -90, 0});
```

`CertificationFixture` contains only per-target facts:

```cpp
struct CertificationFixture {
    std::int64_t origin_encoder_counts = 0;
    double gear_ratio = 1.0;
    PositionLimits safe_limits{};
};
```

- [ ] **Step 2: Add one failing test per safety exit**

Test out-of-range `+90`/`-90`, static verification false, move ACK false, three consecutive transport errors, protection latch, move timeout, failure to obtain three stable samples, performance time above `max(source * 1.15, source + 20 ms)`, and emergency-stop failure. Each case must assert phase, specific code, failed move index, and that no later move was dispatched.

- [ ] **Step 3: Run and verify compile failure**

Run `cmake --build build --target test_certification -j2`.

Expected: FAIL because `certification.hpp` does not exist.

- [ ] **Step 4: Implement the injectable-clock runner**

Expose a header-only template:

```cpp
template <class MotorLike, class Clock>
DynamicReport run_dynamic_certification(
    MotorLike& motor,
    const CertificationFixture& fixture,
    const DynamicAcceptance& acceptance,
    const DynamicBaseline& baseline,
    Clock& clock,
    bool static_verification_passed = true) noexcept;
```

Before enabling motion, compute encoder targets using
`origin + round(angle * gear_ratio * 16384 / 360)` and prove both excursions are within enabled safe limits. Refuse a fixture without enabled limits.

For each target, dispatch once and then loop in this order: encoder read, protection read, threshold/stability evaluation, deadline evaluation, `sleep_us(15'000)`. Treat the target as reached only after entering the final tolerance; then require the configured consecutive inter-sample delta. Record entry and settle times separately.

On any failure, stop issuing moves, call `emergency_stop()`, then `enable(false)`, and retain failures from both cleanup calls. Do not hide the primary error. The single bus remains serialized; the whole runner may be hosted on a caller-owned worker thread.

- [ ] **Step 5: Add the real adapter overload**

Add a thin overload taking `Motor&`, using `motor.raw()` for protection/stop and absolute-axis dispatch. It must not call `Motor::set_origin()` and must not change `origin_offset_counts`.

- [ ] **Step 6: Run tests and commit**

Run:

```bash
cmake --build build --target test_certification -j2
ctest --test-dir build -R test_certification --output-on-failure
```

Expected: PASS for the successful 20-leg sequence and every fail-closed exit.

Commit:

```bash
git add include/mks_servo/certification.hpp tests/test_certification.cpp tests/CMakeLists.txt
git commit -m "feat(profile): certify dynamic behavior"
```

## Task 6: Compose golden export and final certification reports

**Files:**

- Modify: `include/mks_servo/certification.hpp`
- Modify: `include/mks_servo/provisioning.hpp`
- Modify: `tests/test_certification.cpp`
- Modify: `tests/test_provisioning.cpp`

- [ ] **Step 1: Write failing source-export and target-certification tests**

Cover these orchestration rules:

```cpp
TEST_CASE("golden export refuses an uncertified source") {
    auto r = export_golden_profile(driver, motor, fixture, acceptance, clock);
    CHECK_FALSE(r.ok());
    CHECK(r.profile.schema_version == 0);
}

TEST_CASE("target certification requires fresh static verification") {
    auto r = certify_motor(driver, motor, golden, fixture, clock);
    CHECK_FALSE(r.overall_passed);
    CHECK(r.dynamic.moves.empty());
    CHECK(r.error.code == ProvisioningCode::StaticMismatch);
}
```

Also test a valid source profile records identity, cloneable configuration, support flags, per-leg source timing, aggregate percentiles, and a non-empty deterministic source fingerprint without storing source port/address/origin.

- [ ] **Step 2: Run and verify missing composition functions**

Run:

```bash
cmake --build build --target test_certification test_provisioning -j2
```

Expected: FAIL because export/certify orchestration is undefined.

- [ ] **Step 3: Implement source export**

Expose:

```cpp
template <class Driver, class MotorLike, class Clock>
GoldenExportResult export_golden_profile(
    Driver& driver, MotorLike& motor,
    const CertificationFixture& fixture,
    const DynamicAcceptance& acceptance,
    Clock& clock) noexcept;
```

Inspect first, require calibrated exact SERVO42D V1.0.9-compatible reads, build a candidate profile, run dynamic certification without a comparison baseline, calculate min/median/p95/max entry and settle durations, and only then set schema version `1`. Construct the fingerprint from hardware ID, firmware bytes, and a specified 64-bit FNV-1a hash of normalized cloneable fields encoded in application order; exclude transport identity and origin. Do not use implementation-defined `std::hash`.

- [ ] **Step 4: Implement target composition**

`certify_motor()` performs fresh inspection, static verification, then dynamic certification. Populate separate compatibility, static, dynamic, performance, and overall outcomes. Overall pass is the conjunction of all required outcomes.

- [ ] **Step 5: Run tests and commit**

Run:

```bash
cmake --build build --target test_provisioning test_certification -j2
ctest --test-dir build -R 'test_(provisioning|certification)' --output-on-failure
```

Expected: PASS.

Commit:

```bash
git add include/mks_servo/provisioning.hpp include/mks_servo/certification.hpp \
  tests/test_provisioning.cpp tests/test_certification.cpp
git commit -m "feat(profile): compose export and certification"
```

## Task 7: Add strict optional YAML and JSON persistence

**Files:**

- Modify: `CMakeLists.txt`
- Create: `tools/profile_document.hpp`
- Create: `tools/profile_document.cpp`
- Create: `tests/test_profile_document.cpp`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Add the opt-in build surface**

Add:

```cmake
option(MKS_SERVO_BUILD_PROFILE_CLI "Build profile provisioning CLI" OFF)

if(MKS_SERVO_BUILD_PROFILE_CLI)
  include(FetchContent)
  FetchContent_Declare(yaml_cpp
    GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git
    GIT_TAG 0.8.0 GIT_SHALLOW TRUE)
  FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3 GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(yaml_cpp nlohmann_json)
  add_library(mks_servo_profile_document STATIC tools/profile_document.cpp)
  target_link_libraries(mks_servo_profile_document PUBLIC
    mks_servo::mks_servo yaml-cpp::yaml-cpp nlohmann_json::nlohmann_json)
endif()
```

Expected: the default interface library still has no YAML/JSON link dependency.

- [ ] **Step 2: Write failing round-trip and strict-schema tests**

Test a complete schema-1 fixture, unknown schema, missing `source.firmware`, duplicate/unknown fields, invalid enum text, unsafe response/MODBUS combinations, truncated snapshot raw bytes, and JSON report field names. Assert profile YAML never contains `port`, `slave_addr`, `group_addr`, `origin`, `pid`, or `characterization`.

Use this required top-level shape:

```yaml
schema_version: 1
source:
  fingerprint: "s42d-1.0.9-..."
  hardware_id: 1
  firmware: [1, 0, 9]
configuration:
  mode: SR_vFOC
  work_current_ma: 1600
  hold_current_pct: 50
  microsteps: 16
  enable_level: always
  direction: cw
  auto_screen_off: false
  stall_protection: true
  interpolation: true
  baud_bps: 256000
  respond_enabled: true
  active_enabled: true
  modbus_enabled: false
  heartbeat_ms: 1000
  arrival_threshold: {enabled: true, counts: 50}
acceptance:
  cycles: 5
  excursion_deg: 90.0
  rpm: 600
  acceleration: 100
  final_tolerance_counts: 50
  stability_delta_counts: 2
  stable_samples: 3
  sample_interval_us: 15000
  move_timeout_us: 2000000
  settle_timeout_us: 500000
  baseline_ratio_limit: 1.15
  baseline_margin_us: 20000
baseline:
  certified: true
  moves: []
  aggregates: {}
```

The real valid fixture must contain 20 baseline moves; the abbreviated example above is only the parser-rejection fixture for an empty baseline.

- [ ] **Step 3: Run and verify the tests fail**

Run:

```bash
cmake -S . -B build-cli -DMKS_SERVO_BUILD_TESTS=ON \
  -DMKS_SERVO_BUILD_EXAMPLES=OFF -DMKS_SERVO_BUILD_PROFILE_CLI=ON
cmake --build build-cli --target test_profile_document -j2
```

Expected: FAIL because the document codec does not exist.

- [ ] **Step 4: Implement strict codecs and atomic writes**

Declare:

```cpp
DocumentResult<GoldenMotorProfile> load_golden_yaml(const std::string& path);
DocumentResult<bool> save_golden_yaml_atomic(const GoldenMotorProfile&,
                                             const std::string& path);
DocumentResult<ObservedMotorSnapshot> load_snapshot_yaml(const std::string& path);
DocumentResult<bool> save_snapshot_yaml_atomic(const ObservedMotorSnapshot&,
                                               const std::string& path);
DocumentResult<bool> save_report_json_atomic(const CertificationReport&,
                                             const std::string& path);
```

Catch parser/filesystem exceptions at this optional boundary and convert them to `DocumentError {path, field, message}`. Validate allowed keys at every mapping level. Write beside the destination as `<name>.tmp.<pid>`, flush/close, then `std::rename`; delete only that explicit temporary path on failure.

- [ ] **Step 5: Run tests and commit**

Run:

```bash
cmake --build build-cli --target test_profile_document -j2
ctest --test-dir build-cli -R test_profile_document --output-on-failure
```

Expected: PASS.

Commit:

```bash
git add CMakeLists.txt tools/profile_document.hpp tools/profile_document.cpp \
  tests/test_profile_document.cpp tests/CMakeLists.txt
git commit -m "feat(profile): persist profiles and reports"
```

## Task 8: Build the guided `mks-servo-profile` CLI

**Files:**

- Modify: `CMakeLists.txt`
- Create: `tools/mks_servo_profile.cpp`
- Create: `tests/test_profile_cli.cpp`
- Modify: `tests/CMakeLists.txt`

- [ ] **Step 1: Write failing argument and exit-code tests**

Define stable exit codes:

```cpp
enum ExitCode {
    Success = 0,
    Usage = 2,
    Incompatible = 10,
    ApplyFailed = 11,
    RebootRequired = 12,
    VerifyFailed = 13,
    CertificationFailed = 14,
    IoFailed = 15
};
```

Test `--help`, unknown command, missing `--port`, dry-run writes nothing, apply emits exit `12`, verify mismatch emits `13` without a move frame, and certify requires all four motion-safety arguments:

```text
--origin-counts N --gear-ratio R --min-deg MIN --max-deg MAX
```

Use a pseudo-terminal fixture to serve exact frames; do not introduce a production-only mock flag.

- [ ] **Step 2: Run and verify the executable is absent**

Run:

```bash
cmake --build build-cli --target mks-servo-profile test_profile_cli -j2
```

Expected: FAIL because the target and source do not exist.

- [ ] **Step 3: Implement parsing and shared connection setup**

Support:

```text
mks-servo-profile export  --port P --addr A --baud B --out golden.yaml [motion safety args]
mks-servo-profile inspect --port P --addr A --baud B [--json-report report.json]
mks-servo-profile diff    --profile golden.yaml --port P --addr A --baud B
mks-servo-profile apply   --profile golden.yaml --port P --addr A --baud B \
                          --snapshot-out before.yaml [--dry-run]
mks-servo-profile verify  --profile golden.yaml --port P --addr A --baud B
mks-servo-profile certify --profile golden.yaml --port P --addr A --baud B \
                          [motion safety args] [--json-report report.json]
mks-servo-profile restore --snapshot before.yaml --port P --addr A --baud B [--dry-run]
```

Require explicit `--yes` before real motion or restoration when stdin is not a TTY. Open `Transport`, construct `RawDriver`, and print phase/field/value diagnostics from structured results.

- [ ] **Step 4: Implement the power-cycle boundary and baud fallback**

`apply` saves the snapshot before the first setter and prints an explicit power-cycle instruction. It exits `12` even after every ACK.

`verify` and `certify` first try the profile baud. If opening succeeds but identity/config reads time out, close the transport and try the operator-supplied previous `--baud` once. If fallback succeeds, report that the new boot-time baud did not take effect and fail verification; never modify the motor during probing.

- [ ] **Step 5: Register, build, and test the executable**

Add:

```cmake
add_executable(mks-servo-profile tools/mks_servo_profile.cpp)
target_link_libraries(mks-servo-profile PRIVATE
  mks_servo::mks_servo mks_servo_profile_document)
install(TARGETS mks-servo-profile RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
```

Run:

```bash
cmake --build build-cli --target mks-servo-profile test_profile_cli -j2
ctest --test-dir build-cli -R 'test_profile_(document|cli)' --output-on-failure
```

Expected: both tests PASS.

- [ ] **Step 6: Commit**

```bash
git add CMakeLists.txt tools/mks_servo_profile.cpp tests/test_profile_cli.cpp \
  tests/CMakeLists.txt
git commit -m "feat(cli): guide motor provisioning"
```

## Task 9: Document and verify the complete workflow

**Files:**

- Create: `docs/motor_profile_provisioning.md`
- Modify: `README.md`
- Modify: `CHANGELOG.md`

- [ ] **Step 1: Write the operator guide**

Document prerequisites, dedicated-adapter topology, backup, dry-run, apply, manual power cycle, verify, certify, restore, report interpretation, and the exact HIL sequence. Include prominent warnings that PID/calibration/origin/address are never cloned and that `certified` means "inside declared tolerances", not physical identity.

Use this executable sequence:

```bash
mks-servo-profile export --port /dev/ttyUSB0 --addr 1 --baud 256000 \
  --origin-counts 0 --gear-ratio 1 --min-deg -90 --max-deg 90 \
  --out golden.yaml --yes
mks-servo-profile diff --profile golden.yaml --port /dev/ttyUSB1 --addr 1 --baud 38400
mks-servo-profile apply --profile golden.yaml --port /dev/ttyUSB1 --addr 1 \
  --baud 38400 --snapshot-out motor-1-before.yaml --dry-run
mks-servo-profile apply --profile golden.yaml --port /dev/ttyUSB1 --addr 1 \
  --baud 38400 --snapshot-out motor-1-before.yaml
# Manually remove and restore motor power here.
mks-servo-profile verify --profile golden.yaml --port /dev/ttyUSB1 --addr 1 --baud 38400
mks-servo-profile certify --profile golden.yaml --port /dev/ttyUSB1 --addr 1 \
  --baud 38400 --origin-counts 0 --gear-ratio 1 --min-deg -90 --max-deg 90 \
  --json-report motor-1-certification.json --yes
```

- [ ] **Step 2: Add project-level links and release notes**

Add a short README section pointing to the guide. In the changelog, call out the corrected V1.0.9 holding-current/direction opcodes as a behaviour fix and note that the old `apply_profile_to_firmware()` now applies hold current and direction while still preserving slave address.

- [ ] **Step 3: Run default build and tests with strict warnings**

Run:

```bash
cmake -S . -B build-default -DMKS_SERVO_BUILD_TESTS=ON \
  -DMKS_SERVO_BUILD_EXAMPLES=ON -DMKS_SERVO_BUILD_PROFILE_CLI=OFF \
  -DMKS_SERVO_WERROR=ON
cmake --build build-default -j2
ctest --test-dir build-default --output-on-failure
```

Expected: all default tests PASS; no YAML or JSON target appears in `mks_servo`'s link interface.

- [ ] **Step 4: Run CLI build and complete automated suite**

Run:

```bash
cmake -S . -B build-cli -DMKS_SERVO_BUILD_TESTS=ON \
  -DMKS_SERVO_BUILD_EXAMPLES=OFF -DMKS_SERVO_BUILD_PROFILE_CLI=ON \
  -DMKS_SERVO_WERROR=ON
cmake --build build-cli -j2
ctest --test-dir build-cli --output-on-failure
```

Expected: all protocol, provisioning, certification, document, and CLI tests PASS.

- [ ] **Step 5: Perform the guarded hardware-in-the-loop checklist**

Only with the operator present and the motor unloaded or installed in an approved fixture:

1. export/certify the golden motor;
2. dry-run and review a target diff;
3. apply and confirm exit `12`;
4. manually power-cycle;
5. verify exact static equality;
6. certify all 20 motion legs;
7. change one cloneable field and confirm certification dispatches no movement;
8. restore the snapshot, power-cycle, and verify restored static values.

Record command output and JSON reports. Do not automate this step in CI and do not run it without explicit hardware authorization.

- [ ] **Step 6: Commit documentation**

```bash
git add docs/motor_profile_provisioning.md README.md CHANGELOG.md
git commit -m "docs: explain motor profile certification"
```

## Final review checkpoint

- [ ] Run `git diff --check` and confirm no unrelated user changes are included.
- [ ] Confirm no production path sends opcode `0x46`, changes slave/group address, calls calibration, writes PID, or sets zero.
- [ ] Confirm every motion path is preceded by exact firmware and static configuration verification.
- [ ] Confirm default consumers still link only the header-only `mks_servo` interface target.
- [ ] Confirm apply reports cannot be mistaken for certification before a manual power cycle.
- [ ] Request a code review using `superpowers:requesting-code-review`.
- [ ] Apply review feedback with `superpowers:receiving-code-review`, rerun both build matrices, and only then use `superpowers:verification-before-completion` before claiming completion.
