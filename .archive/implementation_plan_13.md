# Implementation plan: ground-truth simulation tests for attitude and pose

## Task summary

The ~16,000 unit tests check getters, defaults and mock wiring; nothing feeds a known trajectory through a processor and
compares the output with the truth (only `*RelativePoseProcessorTest` simulate a single kinematics step with
`NEDKinematicsEstimator`). This plan adds a documented JVM test fixture that synthesises accelerometer, gyroscope and
magnetometer streams in the Android device frame from a ground-truth trajectory, standard scenarios run at 50/200/500 Hz,
error metrics, a replay format for device recordings plus a minimal recorder in the sample app, and one scenario that
fails on a known bug of this milestone.

Choices made (open to challenge in review):
- **Everything lives in `lib/src/test`**, package `com.irurueta.android.navigation.inertial.simulation`. Later issues
  (#14-#17) are in the same module, so no `testFixtures` source set is needed. Fixture classes are plain Kotlin (no
  Robolectric, no MockK) so scenarios are fast pure-JVM tests.
- **Truth is analytic, not integrated.** A `Trajectory` returns attitude (device to ENU quaternion), angular rate (device
  frame), position and linear acceleration (ENU) as closed-form functions of time. Measurements are derived from them:
  `f_dev = Rᵀ (a_enu + g_up)`, `ω_dev` as given, `B_dev = Rᵀ B_enu`. Deriving them directly in the ENU/device frame
  keeps the fixture independent of the ENU/NED converters under test. Position/velocity come from the same functions,
  so there is no integration drift in the reference.
- **Errors**: `ImuErrorModel` (bias, scale/cross-coupling, white noise density, optional bias random walk) reusing upstream
  `IMUErrors` and `BodyKinematicsGenerator`/`BodyMagneticFluxDensityGenerator` where they apply cleanly in the device
  frame; otherwise a small seeded `java.util.Random` implementation. Always seeded, so tests are deterministic.
- **Magnetic field** is a fixed ENU vector from `WorldMagneticModel` at a fixed location/date (default Madrid, 2026),
  overridable per scenario.
- **Timestamps** are nanoseconds from a start offset, spaced by `1e9/rate` with optional seeded jitter, mimicking real
  sensor delivery.
- **Known-bug scenario is `@Ignore("fails until #14")`**, asserts the *correct* behaviour, and its failure is proved once
  with the ignore removed (output recorded in the PR). CI stays green; #14 removes the `@Ignore`.
- **Recorder format**: UTF-8 CSV, one line per raw event
  `sensorType,timestampNs,v0,v1,v2[,bias0,bias1,bias2]`, header line with `format=1`, device model, rate. The sample app
  writes it with its own tiny writer (the lib has no public recording API); the lib test reads it with `RecordingReader`.

Source: GitHub issue #13
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "A documented fixture that later issues reference for their acceptance criteria." | Task 1, Task 3, Task 5, Task 9 |
| 2 | "At least one scenario demonstrably fails on a known bug in this milestone before its fix (for example rotation from a yaw 90° start on the fused attitude processor)." | Task 7 |
| 3 | "Standard scenarios, each run at 50, 200 and 500 Hz" (static flat/upright/yaw 90°, rotation about each axis from non-identity start, slow translation and return, hand-held tremor) | Task 1, Task 6 |
| 4 | "Error metrics: attitude error angle, position error, convergence time, noise at rest." | Task 2, Task 6 |
| 5 | "An optional recorder in the sample app to dump raw sensor streams to a file, and a replay fixture" | Task 4, Task 8 |

## Current code state

- Processors (pure, ENU synced input, NED internally): `lib/src/main/java/com/irurueta/android/navigation/inertial/processors/attitude/`
  (`FusedGeomagneticAttitudeProcessor`, `DoubleFusedGeomagneticAttitudeProcessor`, `RelativeGyroscopeAttitudeProcessor`,
  `KalmanRelativeAttitudeProcessor`, `AccurateLevelingProcessor`, …) and `.../processors/pose/`. Fused processors expose
  `process(syncedMeasurement): Boolean` and `fusedAttitude`; location/date/`worldMagneticModel` are settable.
- Synced input types: `collectors/measurements/*SyncedSensorMeasurement.kt`, built from `AccelerometerSensorMeasurement`,
  `GravitySensorMeasurement`, `GyroscopeSensorMeasurement`, `MagnetometerSensorMeasurement` (ENU, float values, `timestamp`).
- `ENUtoNEDConverter` (`lib/.../ENUtoNEDConverter.kt`) converts triads and quaternions.
- Existing simulation precedent: `lib/src/test/.../processors/pose/FusedRelativePoseProcessorTest.kt:650` (single step
  with `NEDKinematicsEstimator`). No shared test helpers; `lib/src/test/resources` only has `robolectric.properties`.
- Upstream `irurueta-navigation-inertial` 1.12.1 (api dependency): `IMUErrors`, `BodyKinematicsGenerator`,
  `BodyMagneticFluxDensityGenerator`, `NEDKinematicsEstimator`, `WorldMagneticModel`.
- Sample app: `app/src/main/java/com/irurueta/android/navigation/inertial/*Activity.kt` (Compose, one per estimator);
  Antora UI pages under `docs/modules/ROOT/pages/ui`.
- Conventions (CLAUDE.md): quaternions body-to-navigation Hamilton, gyro increments multiply on the right, timestamps ns,
  magnetometer in µT, rates 50-500 Hz. Every new public class needs complete KDoc; license header on every file.
- Tech: Android library, Kotlin, Gradle (Kotlin DSL), JUnit 4. Run tests with `./gradlew :lib:testDebugUnitTest --tests '*.X'` on JDK 21.

User interface: one new screen (`SensorRecorderActivity`, Compose) — `Screen › Controls (Start/Stop, rate selector,
file name) › Status text (samples written, file path)`; all new. `.ui-quality.yml` is `accessibility: report`.

## Implementation steps

### Group 1 — Trajectories and metrics (Parallelizable: yes)

- [x] Task 1. Add trajectory model and sample types _(android)_ — implemented (SimulatedSample.kt, Trajectory.kt, Trajectories.kt, TrajectoriesTest.kt); group validation pending.
  - [x] Task 1.1. Create `lib/src/test/.../simulation/SimulatedSample.kt`: `data class SimulatedSample(timestampNs: Long, accelerometer: DoubleArray /*m/s²*/, gyroscope: DoubleArray /*rad/s*/, magnetometer: DoubleArray /*µT*/, truth: TruthState)`; `TruthState(attitude: Quaternion /*device→ENU*/, positionEnu: DoubleArray, velocityEnu: DoubleArray)`.
  - [x] Task 1.2. Create `Trajectory.kt`: `interface Trajectory { val durationSeconds: Double; fun truthAt(t: Double): TruthState; fun angularRateDevice(t: Double): DoubleArray; fun accelerationEnu(t: Double): DoubleArray }`.
  - [x] Task 1.3. Create `Trajectories.kt` with factories: `staticAt(attitude, duration)`, `staticFlat()`, `staticUprightPortrait()`, `staticYaw(degrees)`, `rotationAboutBodyAxis(axis, rateRadPerSec, start: Quaternion, duration)` (right-multiplied body increments, `q = q0 ⊗ exp(ω t)`), `slowTranslationAndReturn(amplitudeMeters, periodSeconds)` (smooth cosine profile, ends at origin with zero velocity), `handHeldTremor(seed, amplitudeRad, frequencyHz)` (small sinusoidal attitude wobble, no net translation).
  - [x] Task 1.4. Create `TrajectoriesTest.kt` checking analytic consistency: finite-difference of attitude equals `angularRateDevice`, finite-difference of position gives velocity, translation returns to origin, quaternions stay unit.
  - [x] Task 1.5. Every public declaration gets KDoc stating frames and units.
- [x] Task 2. Add error metrics _(android)_ — implemented (`Metrics.kt`, `MetricsTest.kt` under lib simulation package); group validation pending.
  - [x] Task 2.1. Create `Metrics.kt`: `attitudeErrorRad(estimated: Quaternion, truth: Quaternion): Double` (angle of `q_est⁻¹ ⊗ q_true`, handles double cover), `positionError(est, truth): Double`, `convergenceTimeSeconds(errors: DoubleArray, timestampsNs: LongArray, thresholdRad: Double, holdSeconds: Double): Double?` (first time the error stays below the threshold), `noiseAtRest(values: DoubleArray): Double` (standard deviation), `rmse(errors)`, `maxError(errors)`.
  - [x] Task 2.2. Create `MetricsTest.kt` with closed-form cases (known rotation angle, sign flip of the quaternion, step response for convergence, constant series gives zero noise).

### Group 2 — Stream synthesis and replay (Parallelizable: yes)

- [x] Task 3. Add the sensor stream simulator _(android)_ — ImuErrorModel.kt, SensorStreamSimulator.kt, SyncedMeasurements.kt (SensorFrame + toSynced* helpers), SensorStreamSimulatorTest (17 tests, pass); default field is a constant Madrid-like ENU vector, not WorldMagneticModel; no detekt/ktlint wired, lint covers main only; coverage tooling does not measure the test source set.
  - [x] Task 3.1. Create `ImuErrorModel.kt` (`NONE`, `TYPICAL_PHONE`, fields for accelerometer/gyroscope/magnetometer bias, scale factor, cross coupling, noise standard deviation, bias random walk) and `SensorStreamSimulator.kt`: `fun simulate(trajectory: Trajectory, sampleRateHz: Int, errors: ImuErrorModel = NONE, magneticFieldEnuMicroTesla: DoubleArray = defaultField(), seed: Long = 1, timestampJitterNs: Long = 0): List<SimulatedSample>`.
  - [x] Task 3.2. Per sample at `t`: `f = Rᵀ(a_enu + [0,0,g])` with `g = 9.80665` (reads `+g` on device z when flat, matching Android), `ω = trajectory.angularRateDevice(t)`, `B = Rᵀ B_enu`; then apply errors; timestamps from `1e9/rate` plus seeded jitter, strictly increasing.
  - [x] Task 3.3. Add `toSyncedAccelerometerGravityGyroscope`/`toSyncedGravityGyroscopeMagnetometer`/… extension helpers building the real `*SyncedSensorMeasurement` instances (float ENU values, `SensorAccuracy.HIGH`) for the processors used in later tasks; gravity sample = `Rᵀ[0,0,g]`.
  - [x] Task 3.4. Create `SensorStreamSimulatorTest.kt`: static flat gives `[0,0,9.80665]` and `B` equals the field; upright portrait gives `+g` on y; yaw 90° rotates the horizontal field components; rotation about an axis yields constant gyro on that axis; spacing equals `1e9/rate` at 50/200/500 Hz; same seed gives identical output; bias/noise statistics match the model within tolerance.
  - [x] Task 3.5. Complete KDoc, including the equations above and the frame conventions.
- [x] Task 4. Add the recording replay fixture _(android)_ — RecordingReader.kt, RecordingWriter.kt, RecordingReplay.kt, RecordingReaderTest (10 tests, pass), resources/recordings/static_flat_sample.csv; events carry optional bias array; timestamps checked strictly increasing per sensor type.
  - [x] Task 4.1. Create `RecordingReader.kt` in the simulation package: parses the CSV format described in the Task summary into `List<RecordedEvent(sensorType, timestampNs, values)>`, rejects unknown `format` versions and non-monotonic timestamps with `IllegalArgumentException`, and `RecordingWriter.kt` (used by tests and mirrored by the app recorder).
  - [x] Task 4.2. Create `RecordingReplay.kt`: turns events into synced measurements using the same helpers as the simulator, so a device recording and a simulated stream are consumed by identical test code.
  - [x] Task 4.3. Create `RecordingReaderTest.kt` (round trip write/read, malformed lines, version mismatch, uncalibrated bias columns) and add `lib/src/test/resources/recordings/static_flat_sample.csv` (a few seconds of synthetic data produced by the simulator) used by a replay test.

### Group 3 — Processor harness (Parallelizable: yes)

- [x] Task 5. Add the processor runner _(android)_
  - [x] Task 5.1. Create `AttitudeRunResult.kt` (`timestampsNs`, `estimated: List<Quaternion>`, `truth: List<Quaternion>`, `errorsRad: DoubleArray`) with `rmse()`, `max()`, `convergenceTime(threshold)`, `restNoise()` helpers built on `Metrics`.
  - [x] Task 5.2. Create `AttitudeRunner.kt`: `fun interface AttitudeRunnerAdapter { fun process(sample: SimulatedSample): Quaternion? }` and ready-made adapters for `FusedGeomagneticAttitudeProcessor`, `DoubleFusedGeomagneticAttitudeProcessor`, `RelativeGyroscopeAttitudeProcessor` and `KalmanRelativeAttitudeProcessor` (convert the NED output to the ENU device attitude through `ENUtoNEDConverter` so metrics compare like with like; relative processors are aligned to the truth at `t = 0`).
  - [x] Task 5.3. Create `AttitudeRunnerTest.kt` with a perfect pass-through adapter (error 0) and a fixed-offset adapter (constant known error) to prove the harness measures correctly.
    - Done: files `AttitudeRunResult.kt`, `AttitudeRunner.kt`, `AttitudeRunnerTest.kt` in the simulation test package; 5 tests pass (Robolectric runner needed because processors use `android.util.Log`); test-only code, so no production coverage change; no new lint issues observed.

### Group 4 — Scenarios, known-bug scenario and recorder (Parallelizable: yes — separate files and modules)

- [x] Task 6. Add standard scenarios at 50, 200 and 500 Hz _(android)_ — scenarios/AttitudeScenariosTest (7 tests), PoseScenariosTest (2), ScenarioSupport; 3 rates x 4 processors; fused processors are table-only while rotating and in upright pose (NaN), listed in KDoc (#14); pose asserts attitude only (<1 deg), speed/position TODO #16/#17; test-only code, no new lint issues.
  - [x] Task 6.1. Create `lib/src/test/.../simulation/scenarios/AttitudeScenariosTest.kt` (parameterized by rate and processor) covering: static flat, static upright portrait, static yaw 90°; pure rotation about each body axis from a non-identity start (use a start attitude with distinct yaw/pitch/roll); slow translation and return to origin; hand-held tremor at rest.
  - [x] Task 6.2. Assertions use metrics with tolerances derived from the scenario (e.g. noise-free static: attitude error below 1° after convergence; gyro-only relative processor: error grows no faster than the injected bias integrates). Where a processor is currently known to be wrong (issues #14-#17) the case is listed in the test KDoc, not asserted as correct, and never asserts the buggy value.
  - [x] Task 6.3. Add a pose-level scenario for `FusedLocalPoseProcessor` (or the closest local pose processor) on static and translation-and-return trajectories that only asserts quantities that are currently valid (attitude error, zero-velocity noise at rest); position-error thresholds are left to #16/#17 with a documented TODO referencing them.
  - [x] Task 6.4. Delegate running `*.AttitudeScenariosTest` to the `iru-gate-runner` agent and report the per-scenario metric table in the PR.
- [x] Task 7. Add the known-bug scenario _(android)_ — KnownBugScenariosTest (@Ignore restored). Measured with @Ignore removed: final attitude error 23.83 deg (>= 2 deg, AssertionError from the assertion, not a harness error). Scenario changed from the plan: yaw 90 + rotation about body z does NOT reproduce (error 0.94 deg, vertical axis commutes); yaw 90 start + rotation about body y at 45 deg/s for 2 s at 200 Hz fails (other axes/starts: 11-31 deg).
  - [x] Task 7.1. Create `.../simulation/scenarios/KnownBugScenariosTest.kt` with `@Ignore("fails until #14") @Test fun fusedAttitude_rotationFromYaw90Start_tracksTruth()`: start at yaw 90°, rotate 90°/s about the body z axis for 2 s at 200 Hz on `FusedGeomagneticAttitudeProcessor`, assert final attitude error < 2°.
  - [x] Task 7.2. Run the test once with the `@Ignore` removed, confirm it fails for the expected reason (not a harness error) and record the measured error in the PR description; restore the `@Ignore`. If the bug is not reproduced with yaw 90°, search the scenario matrix (other start attitudes/axes) for one that fails and use it instead, documenting the choice.
- [x] Task 8. Add the sample-app recorder _(android)_ — app: SensorRecorderActivity, SensorRecorderScreen, SensorRecordingWriter, manifest/launcher button/strings, debug manifest overlay (Robolectric rejects the reserved ACCESS_FINE_LOCATION declaration), compose UI test deps; tests SensorRecordingWriterTest (6), SensorRecorderScreenTest (4+1 a11y report), SensorRecorderScreenshotTest (12 captures in .ui-screenshots/screen/SensorRecorderScreen/); accessibility report: 0 unnamed clickable nodes; no instrumented/device run.
  - [x] Task 8.1. Create `app/src/main/java/.../SensorRecorderActivity.kt` (Compose): rate selector (50/100/200/500 Hz via `SensorDelay`/samplingPeriodUs), Start/Stop button, status text with sample count and output path; registers accelerometer, gyroscope, magnetometer and gravity listeners, writes the CSV format of the Task summary to `getExternalFilesDir(null)/recordings/<timestamp>.csv` on a background thread, never on the main thread; flushes on stop and on `onPause`.
  - [x] Task 8.2. Add `SensorRecordingWriter.kt` in `app/` (pure Kotlin, takes an `OutputStream`) and `SensorRecordingWriterTest.kt` under `app/src/test` verifying header, line format and monotonic timestamps; register the Activity in `app/src/main/AndroidManifest.xml` and link it from the existing launcher list.
  - [x] Task 8.3. UI test (Compose, robolectric or existing app UI test setup) for the screen states (idle, recording, stopped) in LTR/RTL × light/dark with screenshots under `.ui-screenshots/`, `contentDescription` on the controls and the accessibility check at `.ui-quality.yml` level (`report`).

### Group 5 — Documentation (Parallelizable: yes)

- [x] Task 9. Document the fixture — docs/modules/ROOT/pages/simulation-tests.adoc, ui/screens/SensorRecorderScreen.adoc (+ screenshots under images/ui/screen), nav, ui index/navigation, CLAUDE.md Testing note, CHANGELOG entry; Antora build OK (MathJax and Mermaid used; mermaid render validation not run, jsdom missing); detect-secrets: no findings.
  - [x] Task 9.1. Create `docs/modules/ROOT/pages/simulation-tests.adoc`: purpose, frame and unit conventions, the truth-to-measurement equations (MathJax only if the pipeline supports it), error model parameters and defaults, scenario catalogue with rates, metric definitions, how to add a scenario or a recording, the recording CSV format, and how later issues (#14-#17) should reference it in acceptance criteria. Add it to `docs/modules/ROOT/nav.adoc`.
  - [x] Task 9.2. Run `/iru-update-docs` to refresh the User interface pages for the new recorder screen (flow, screen page, screenshots from Task 8.3).
  - [x] Task 9.3. Add a short "Testing" note to `CLAUDE.md`'s known-state section pointing to the fixture, and a CHANGELOG entry under Unreleased.
