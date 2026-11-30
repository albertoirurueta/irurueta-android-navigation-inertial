# Implementation plan: uncalibrated sensor bias is added instead of subtracted

## Task summary

The accelerometer, gyroscope and magnetometer measurement converters compute `value + bias`, but Android defines
`uncalibrated = calibrated + bias`, so compensation must be `uncalibrated - bias`. Because every attitude processor,
pose processor, zero-velocity detector, interval detector and noise processor goes through `toTriad()` / `toNorm()`
and all estimators default to `*_UNCALIBRATED` sensors, the bias is currently doubled. The fix flips the sign in the
six converters, fixes the tests that assert the bug, and adds an explicit raw (uncompensated) conversion for the
calibration path, which legacy code fed with raw uncalibrated values.

Choices made (open to challenge in review):
- **Raw conversion API.** The three `*SensorMeasurementTriadConverter` objects get `convertRaw(input, output)` and
  `convertRaw(input)` (not part of the `SensorMeasurementTriadConverter` interface), and the three measurement
  classes get `toRawTriad(result)` / `toRawTriad()`. No raw norm is added: no calibration code needs one. Gravity is
  unchanged (it has no bias).
- **Which call sites become raw.** Only code whose output is handed to a calibrator as a measurement uses
  `toRawTriad()`: the measurement-generator processors under `calibration/intervals/measurements`. Detection and noise
  code (interval detectors, `AccumulatedTriadProcessor`, `*NormProcessor`) keeps the compensated values, because they
  only use variance and thresholds, which a constant bias does not change. Task 4 re-checks each call site against
  this rule before editing it and records any exception in its progress note.
- **Magnetometer bias is `hardIronX/Y/Z`** (nullable, only with `MAGNETOMETER_UNCALIBRATED`); `bx/by/bz` are the
  field readings.
- **Device check is not automated.** The synthetic known-pair tests cover the maths; the device or recorded-data
  comparison from the issue stays a manual step (Task 8).

Source: GitHub issue #11
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "For a measurement with bias, `toTriad()` returns `value - bias`." | Task 1, Task 2, Task 3 |
| 2 | "A device or recorded-data check shows the compensated uncalibrated stream matches the calibrated sensor within noise." | Task 8 |
| 3 | derived: `toNorm()` of the accelerometer, gyroscope and magnetometer also subtracts the bias | Task 1, Task 2, Task 3 |
| 4 | derived: an explicit raw conversion exists and calibration measurement generators use it | Task 1, Task 2, Task 3, Task 4 |
| 5 | derived: no test asserts the old `+` behaviour and the unit suite for affected packages passes | Task 5, Task 7 |
| 6 | derived: KDoc, Antora docs and `CHANGELOG.md` describe the sign convention and the raw conversion | Task 6 |

## Current code state

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial`.

- `collectors/converters/{Accelerometer,Gyroscope,Magnetometer}SensorMeasurementTriadConverter.kt`: `convert` computes
  `value + bias` per axis when the bias is non-null (accelerometer/gyroscope `bx/by/bz`, magnetometer `hardIronX/Y/Z`).
- `collectors/converters/{Accelerometer,Gyroscope,Magnetometer}SensorMeasurementNormConverter.kt`: same `+`, then
  `sqrt(x²+y²+z²)`.
- `collectors/measurements/{Accelerometer,Gyroscope,Magnetometer}SensorMeasurement.kt`: `toTriad(result)`,
  `toTriad()` and `toNorm()` delegate to the converters; KDoc says "keeps into account any available sensor bias".
- Callers of `toTriad()` / `toNorm()`: `calibration/noise/*NormProcessor.kt`, `calibration/noise/AccumulatedTriadProcessor.kt`,
  `calibration/intervals/*IntervalDetector.kt`, `calibration/intervals/measurements/*MeasurementGeneratorProcessor.kt`,
  `processors/attitude/AccelerometerGravityProcessor.kt`, `processors/pose/zupt/AverageAndVarianceSensorMeasurementProcessor.kt`.
- Tests: `lib/src/test/.../collectors/converters/*SensorMeasurement{Triad,Norm}ConverterTest.kt` assert `value + bias`
  (e.g. `AccelerometerSensorMeasurementTriadConverterTest.kt:60`); measurement tests are in `.../collectors/measurements`.
- Docs: `docs/modules/ROOT/pages/sensor-collectors.adoc` ("Measurements and converters", about line 100) and
  `docs/modules/ROOT/pages/calibration.adoc`.
- Stack: Kotlin, Gradle Kotlin DSL, `android-library` (sample app `app/`), JUnit 4.

## Implementation steps

### Group 1 (Parallelizable: yes, one sensor per task and no shared files)

- [x] Task 1. Accelerometer: subtract bias and add raw conversion _(android)_ — converter/measurement tests pass (100% unit-test line coverage on the 3 triad converters, 3 norm converters and measurement class; 96% branch on measurement), no new Lint issues; license headers compliant; KDoc complete. Full-suite failures in calibration/processors tests asserting `+ bias` are left to Tasks 4 and 5.
  - [x] Task 1.1. In `AccelerometerSensorMeasurementTriadConverter.kt` change `ax + bx` to `ax - bx` (same for y, z),
    and add `convertRaw(input, output)` / `convertRaw(input)` that copy `ax, ay, az` with unit
    `METERS_PER_SQUARED_SECOND` and ignore the bias. Update the KDoc: state `uncalibrated = calibrated + bias`,
    `compensated = uncalibrated - bias`.
  - [x] Task 1.2. In `AccelerometerSensorMeasurementNormConverter.kt` subtract the bias before the norm and update KDoc.
  - [x] Task 1.3. In `AccelerometerSensorMeasurement.kt` add `toRawTriad(result)` and `toRawTriad()` delegating to
    `convertRaw`; fix the `toTriad`/`toNorm` KDoc.
  - [x] Task 1.4. Update `AccelerometerSensorMeasurementTriadConverterTest.kt` and `...NormConverterTest.kt` to expect
    `value - bias`; add a known-pair test (calibrated `c`, bias `b`, uncalibrated `c + b` gives `c` back); add
    `convertRaw` tests (bias ignored) and a `toRawTriad` test in `AccelerometerSensorMeasurementTest.kt`.
- [x] Task 2. Gyroscope: same change as Task 1 _(android)_ — converter/measurement tests pass (100% unit-test line coverage on the 3 triad converters, 3 norm converters and measurement class; 96% branch on measurement), no new Lint issues; license headers compliant; KDoc complete. Full-suite failures in calibration/processors tests asserting `+ bias` are left to Tasks 4 and 5.
  - [x] Task 2.1. `GyroscopeSensorMeasurementTriadConverter.kt`: `wx - bx` etc., plus `convertRaw` (unit rad/s).
  - [x] Task 2.2. `GyroscopeSensorMeasurementNormConverter.kt`: subtract the bias.
  - [x] Task 2.3. `GyroscopeSensorMeasurement.kt`: add `toRawTriad` overloads and fix KDoc.
  - [x] Task 2.4. Update `GyroscopeSensorMeasurement{Triad,Norm}ConverterTest.kt`, add known-pair and raw tests, and
    a `toRawTriad` test in `GyroscopeSensorMeasurementTest.kt`.
- [x] Task 3. Magnetometer: same change using `hardIronX/Y/Z` as the bias _(android)_ — converter/measurement tests pass (100% unit-test line coverage on the 3 triad converters, 3 norm converters and measurement class; 96% branch on measurement), no new Lint issues; license headers compliant; KDoc complete. Full-suite failures in calibration/processors tests asserting `+ bias` are left to Tasks 4 and 5.
  - [x] Task 3.1. `MagnetometerSensorMeasurementTriadConverter.kt`: `bx - hardIronX` when `hardIronX != null`, same for
    y, z; add `convertRaw` (unit tesla conversion exactly as the current `convert` does for the field value).
  - [x] Task 3.2. `MagnetometerSensorMeasurementNormConverter.kt`: subtract the hard iron.
  - [x] Task 3.3. `MagnetometerSensorMeasurement.kt`: add `toRawTriad` overloads and fix KDoc.
  - [x] Task 3.4. Update `MagnetometerSensorMeasurement{Triad,Norm}ConverterTest.kt`, add known-pair and raw tests, and a
    `toRawTriad` test in `MagnetometerSensorMeasurementTest.kt`.

### Group 2 (Parallelizable: yes, one task, depends on Group 1)

- [x] Task 4. Use the raw conversion where measurements feed a calibrator _(android)_ — all 5 `*MeasurementGeneratorProcessor.kt` (12 `toTriad` call sites) now use `toRawTriad`; every call site ends up in a calibration measurement (BodyKinematics / magnetic flux density), so no exception; noise accumulation in the same processors shares those triads and is unaffected by a constant bias. Interval detectors, `AccumulatedTriadProcessor`, `*NormProcessor` and attitude/pose processors intentionally left on compensated values. Tests: 5 generator-processor test classes updated plus 3 new raw-with-bias tests; calibration unit suite passes except 9 interval-detector tests left to Task 5. Group validation (coverage/lint) limited to changed one-line call sites covered by these tests.
  - [x] Task 4.1. Review each `toTriad(...)` call under `calibration/intervals/measurements/*MeasurementGeneratorProcessor.kt`
    (accelerometer, gyroscope and magnetometer variants) and replace it with `toRawTriad(...)` when the triad becomes
    a calibration measurement, per the rule in the Task summary. Leave interval detectors, `AccumulatedTriadProcessor`
    and `*NormProcessor` on the compensated values and note why in this task's progress note.
  - [x] Task 4.2. Adjust the generator processor tests that assert the old values, and add one test per sensor showing
    the generated measurement equals the raw reading when a bias is present.

### Group 3 (Parallelizable: no, Task 5 must finish before Task 6 and 7 report accurate state)

- [x] Task 5. Find and fix any other test that asserted the doubled bias _(android)_ — fixed 15 tests: 9 interval detector tests (X/Y `- bias`, NED Z `-v + bias`), RelativeGyroscope/AccurateRelativeGyroscope (4) and Geomagnetic/AccelerometerGeomagnetic (2) attitude processor tests; no other failures; no source changes.
  - [x] Task 5.1. Delegate to the `iru-gate-runner` agent: run `*.collectors.*`, `*.calibration.*` and `*.processors.*`
    unit tests with `iru-android-test`, and fix tests that fail only because they encode `value + bias`. A test that
    fails for another reason is reported, not hidden.
- [x] Task 6. Documentation (untagged) — sensor-collectors.adoc, calibration.adoc, CHANGELOG.md updated; Antora build clean, equations rendered.
  - [x] Task 6.1. `docs/modules/ROOT/pages/sensor-collectors.adoc`: document `uncalibrated = calibrated + bias`,
    `compensated = uncalibrated - bias` (equations with the Android sensor-types reference), the magnetometer
    hard-iron naming, and `toRawTriad()` for calibration.
  - [x] Task 6.2. `docs/modules/ROOT/pages/calibration.adoc`: state that calibration measurements use raw values.
  - [x] Task 6.3. `CHANGELOG.md`: list the behaviour change (bias is now subtracted) and the new `toRawTriad` API.
  - [x] Task 6.4. Run `/iru-update-docs` for the Antora site.
- [x] Task 7. Full verification _(android)_ — compile lib+app, full :lib unit suite (0 failures), lintDebug pass; changed generator processors and measurement classes at ~100% line coverage.
  - [x] Task 7.1. Delegate to `iru-gate-runner`: compile (`:lib:compileDebugKotlin :app:compileDebugKotlin`), converter
    and measurement tests, calibration/processors tests, KDoc audit, and lint, with at least 80% coverage on changed files.

### Manual step (not executed by `iru-code`)

- [ ] Task 8. Device or recorded-data check (manual)
  - [ ] Task 8.1. On a device with both calibrated and uncalibrated sensors, record both streams and confirm
    `toTriad()` of the uncalibrated stream matches the calibrated one within noise for the accelerometer, gyroscope
    and magnetometer. Record the result in the pull request.
