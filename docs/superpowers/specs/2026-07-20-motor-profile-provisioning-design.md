# Motor Profile Provisioning and Certification Design

Date: 2026-07-20

## Purpose

Add a safe provisioning system that exports a versioned profile from a known-good
MKS Servo motor, applies the common settings to other motors, and certifies that
each target has equivalent configuration and dynamic behaviour within explicit
tolerances.

This feature is the prerequisite for later scheduler work on stable, alternating
multi-motor motion. It does not change the scheduler itself.

"Identical" has a precise meaning in this system:

- cloneable software configuration matches exactly after a power cycle;
- the target passes the same bounded motion test as the source;
- measured behaviour remains inside the profile's declared tolerances.

The system does not claim that two physical motors are intrinsically identical.

## Scope

The first release provides:

- missing protocol support for reading firmware identity and configuration;
- semantic, field-by-field profile export and application;
- a versioned YAML profile format;
- snapshots and explicit restore support;
- configuration verification after a mandatory manual power cycle;
- a safe `+90 deg / 0 deg / -90 deg / 0 deg` dynamic certification test;
- a composable C++ API and an optional guided CLI;
- human-readable and JSON certification reports.

It does not provide automatic power cycling, automatic PID tuning, raw bulk
configuration cloning, or changes to multi-motor scheduling.

## Design principles

1. **Semantic cloning:** copy named, understood parameters instead of replaying an
   opaque 34-byte configuration block.
2. **Preserve identity:** never clone connection identity, mechanical origin,
   encoder calibration, factory tuning, or per-device characterization.
3. **Fail closed:** do not move a target whose configuration has not been verified.
4. **Evidence-based certification:** configuration equality and dynamic behaviour
   are reported independently before producing an overall result.
5. **No fictional transactions:** partial firmware writes are reported explicitly;
   recovery uses a captured snapshot and a separate restore operation.

## Architecture

### Protocol layer

`RawDriver` gains typed operations for:

- hardware and firmware version;
- the complete readable configuration block;
- supported individual configuration parameters;
- the individual setters required by the cloneable field set;
- protection and motion-status observations needed by certification.

The parser retains raw bytes for diagnostics but exposes named, validated values to
higher layers. Unsupported parameter reads are represented explicitly rather than
being confused with transport failures.

### Profile model

The existing `Profile` remains the runtime motor profile. Provisioning adds a
separate versioned `GoldenMotorProfile` with four sections:

- `source`: hardware/firmware identity and source fingerprint;
- `configuration`: cloneable firmware and runtime values;
- `acceptance`: exact and dynamic verification thresholds;
- `baseline`: measurements collected from the source certification run.

An `ObservedMotorSnapshot` stores a target's identity, normalized values, and raw
configuration before application. A `CertificationReport` stores every check,
measurement, and failure reason.

The core models and provisioning API remain header-only. YAML and command-line
support are optional build components and do not add a parser dependency to normal
library consumers.

### Provisioning service

A focused service exposes these logical operations:

```cpp
export_golden_profile(...)
inspect_motor(...)
diff_profile(...)
apply_profile(...)
verify_profile(...)
certify_motor(...)
restore_snapshot(...)
```

Each operation returns a typed result. The CLI delegates to this service rather
than duplicating protocol or validation logic.

## Configuration ownership

### Cloneable values

Subject to firmware support, the golden profile owns:

- work mode;
- work current;
- holding-current percentage;
- microstep subdivision;
- interpolation setting;
- motor direction;
- enable polarity/behaviour;
- stall-protection setting;
- screen/runtime behaviour that can affect operation;
- response and MODBUS communication behaviour;
- communication baud rate;
- heartbeat timeout;
- position-arrival threshold;
- library runtime limits and stability criteria used for certification.

Only parameters understood by the library and supported by both the source and
target firmware can be cloned. The exported profile records support information so
that absence cannot silently become a default value.

### Per-motor values

The following are always preserved on each target:

- serial device path;
- RS485 slave and group address;
- mechanical origin and homing offsets;
- zeroing state;
- encoder calibration data;
- factory PID values;
- characterization results specific to that motor/load;
- target fingerprint and provisioning history.

PID values may be inspected and reported but are never modified by this workflow.

## Compatibility rules

Certification requires an exact hardware identifier and exact firmware version
match with the golden source. A mismatch stops application before any write.

The YAML document has its own integer `schema_version`. Unknown versions are
rejected. Missing required fields, duplicate fields, invalid enum values, and
out-of-range numbers are validation errors, not defaults.

Future firmware families can add explicit compatibility policies in later schema
versions; the first release intentionally uses exact matching.

## State machine

Provisioning follows this state machine:

```text
uninspected
    -> inspected
    -> applying
    -> reboot-required
    -> verifying
    -> certified | failed
```

`apply_profile` can only start from a successful inspection and compatible diff.
Successful application always ends at `reboot-required`, even if some settings
appear to take effect immediately. Verification and certification cannot run in
the same powered firmware session.

A failed or interrupted application ends at `failed` with the last acknowledged
field recorded. It never advances to movement testing.

## Export flow

1. Connect to the source using its local transport settings.
2. Read hardware/firmware identity, full configuration, and supported individual
   parameters.
3. Normalize and validate all values.
4. Confirm that the requested motion range is safe and available.
5. Execute five baseline cycles of `0 -> +90 -> 0 -> -90 -> 0`.
6. Reject export if any configuration or dynamic check fails.
7. Save cloneable values, compatibility identity, support map, acceptance criteria,
   and baseline measurements to YAML.

An exported profile is therefore known-good evidence, not merely a configuration
dump.

## Apply flow

1. Inspect the target and enforce compatibility rules.
2. Capture and persist an `ObservedMotorSnapshot` before the first write.
3. Produce a semantic diff. `--dry-run` ends here without changing the motor.
4. Stop motion and disable the target when supported.
5. Apply changed fields individually in a deterministic, documented order.
6. Require an acknowledgement for every write and perform immediate readback where
   the firmware supports it.
7. Apply connection-affecting and boot-latched settings, including baud rate, last.
8. Persist the apply journal and return `reboot-required`.

The slave/group address is not changed. Because each motor has a dedicated
USB-RS485 adapter, no fleet-wide bus-address rewrite is needed.

The firmware does not expose a reliable atomic transaction. If a write fails, the
result identifies the exact field and whether earlier fields were acknowledged.
The user can later run `restore` with the captured snapshot; rollback is not
claimed to have happened automatically.

## Power-cycle and reconnect flow

The user manually removes and restores motor power after application. Verification
then reconnects using the profile baud rate. If that fails, it probes the previous
snapshot baud rate once to distinguish a missing boot-time application from a
general transport failure. The probe never changes configuration.

Successful reconnection starts a fresh firmware session and advances the state to
`verifying`. Failure reports the attempted rates and leaves the motor uncertified.

## Verification and certification

### Static verification

All supported cloneable values must match the profile exactly after reboot. Static
verification produces a field-level diff containing expected, observed, raw, and
normalized values.

No dynamic movement is allowed if static verification fails.

### Dynamic verification

The default test executes five cycles around the target's existing origin:

```text
0 deg -> +90 deg -> 0 deg -> -90 deg -> 0 deg
```

The test never changes or clones the origin. Before starting, it verifies that
configured limits allow the complete range.

During each move, independent observations monitor:

- encoder position;
- protection/stall state;
- RS485 errors and timeouts;
- time to enter the target tolerance;
- time to become stable after entering the tolerance.

A move completes only when all of these conditions hold:

- absolute final error is at most 50 encoder counts by default;
- three consecutive encoder samples, 15 ms apart, each differ by at most two
  counts;
- no protection, stall, transport, or protocol error occurred;
- completion and settling times are below configured absolute limits;
- aggregate target metrics remain within the configured tolerance from the source
  baseline.

All numeric thresholds are stored in the profile and may be made stricter. The
defaults above are explicit and never inferred from missing YAML fields.

### Certification result

The report contains separate outcomes for:

- firmware compatibility;
- configuration equality;
- dynamic correctness;
- performance similarity;
- overall certification.

Overall certification passes only if every required outcome passes. The report
never replaces a failure with a generic transport error.

## Error model and safety behaviour

Errors include:

- provisioning phase;
- operation and parameter name;
- expected and observed values where applicable;
- raw protocol status;
- transport cause;
- whether configuration may now be partially applied;
- safe next action.

Important status classes include `PreflightFailed`, `ApplyFailed`,
`RebootRequired`, `VerifyFailed`, `CertificationFailed`, and `Certified`.

On a dynamic failure the test stops issuing moves, attempts a safe stop/disable,
records the final observable state, and returns failure. A safe-stop communication
failure is included in the report rather than hidden.

## CLI

The optional executable is `mks-servo-profile` and provides:

```text
mks-servo-profile export
mks-servo-profile inspect
mks-servo-profile diff
mks-servo-profile apply
mks-servo-profile verify
mks-servo-profile certify
mks-servo-profile restore
```

Transport identity is supplied separately from the golden profile, for example by
CLI port arguments or a small target inventory. Relevant commands support:

- `--dry-run` for a read-only semantic diff;
- human-readable progress and diagnostics;
- `--json-report <path>` for automation;
- explicit confirmation before motion or restoration.

The CLI exits non-zero for incompatibility, partial application, required-but-not-
completed power cycle, verification failure, and certification failure.

## Persistence

YAML is used for the editable golden profile. Snapshots and certification reports
use a versioned representation that contains both normalized and raw diagnostic
values. Files are written atomically through a temporary file and rename so that
an interrupted process does not leave a valid-looking partial document.

Secrets are not part of any format. Device paths and target identifiers may be
included in reports but are not inherited by other motors.

## Testing strategy

### Unit tests

- exact request/response frame vectors for identity and configuration operations;
- complete 34-byte block parsing, bounds, and malformed responses;
- unsupported individual parameters;
- YAML round-trip and schema rejection;
- cloneable/per-motor field classification;
- exact compatibility checks;
- semantic diff generation;
- deterministic application order;
- missing acknowledgements, timeouts, and partial application journals;
- mandatory `reboot-required` state transition;
- reconnect at new baud and one-time fallback to the previous baud;
- stability sampling and every certification failure mode;
- snapshot restore diff and application.

### Integration tests

A scripted fake transport models immediate settings, boot-latched settings, power
cycles, failed writes, and motion telemetry. These tests exercise the complete
export/apply/verify state machine without hardware.

### Hardware-in-the-loop test

With a safe unloaded or approved test fixture:

1. export and certify one source motor;
2. dry-run a target and review the semantic diff;
3. apply the profile and confirm the `reboot-required` result;
4. manually power-cycle the target;
5. verify exact static equality;
6. run the five-cycle dynamic test;
7. confirm a complete certification report;
8. deliberately change one cloneable field and prove that movement is blocked;
9. restore the pre-apply snapshot and verify its static values.

## Acceptance criteria

The feature is complete when:

- a known-good motor can export a validated, versioned profile;
- a compatible target can be diffed without writes;
- profile application records every write and always requires a power cycle;
- identity, origin, address, calibration, PID, and characterization remain unchanged;
- a partial apply is diagnosable and recoverable through an explicit snapshot;
- post-reboot mismatch prevents all certification motion;
- five `+/-90 deg` cycles produce reproducible measurements and a deterministic
  pass/fail result;
- every failure identifies its phase and cause;
- the core library remains usable without CLI/YAML dependencies;
- all unit and fake-transport integration tests pass;
- the documented hardware-in-the-loop procedure passes on the intended motor and
  adapter setup.

## Follow-up work

After this feature certifies a uniform motor fleet, a separate design and
implementation will address strict alternating scheduling, completion semantics,
failure propagation, and the feasibility of twenty sequential movements in about
one second.
