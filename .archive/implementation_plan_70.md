# Implementation plan: complete the use of calibration and prepare its device validation

## Task summary

Complete what is left of calibration use after #19, and make the sample app able to measure its benefit on a phone:

1. The sample app calibrates the accelerometer, the gyroscope and the magnetometer, and stores a noise profile.
2. `LocalPoseEstimator` with the Kalman attitude source takes the attitude filter noise from the profile.
3. The switch description of `AttitudeActivity.adoc` matches the code.
4. The calibration experiment screen measures every row of the results table (scope added by the user on
   2026-12-22): a rotation run, a half-turn (heading) run, a choice of attitude filter and a variant without the noise
   profile.

Not part of this run, because they need a person with phones: running the experiment on two devices, recording the
results and applying the decision rule (removing calibrators). Issue #70 therefore stays open: the pull request uses
`Refs #70`, **not** `Closes #70`.

Choices made (from the codebase, not asked):

- Use `StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator` and
  `CalibrationResult.fromAccelerometerGyroscopeAndMagnetometerCalibrator`; no new calibrator. A device without a
  magnetometer shows "sensor unavailable"; no accelerometer-and-gyroscope fallback.
- Measure the noise with `AccelerometerNoiseEstimator`, `GyroscopeNoiseEstimator` and `MagnetometerNoiseEstimator`
  running during the initialization at rest, and build it with `SensorNoiseProfile.fromEstimators`.
- No location is passed to the calibrator (gravity from the gravity sensor, magnetometer soft iron up to a global
  scale, as today documented).
- The attitude filter of the experiment is one selector (complementary or Kalman) for all variants, matching the
  `Comp` and `Kal` columns of the simulation table.

Source: GitHub issue #70
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "A calibration stored by the sample app covers the accelerometer, the gyroscope and the magnetometer, and carries a noise profile." | Task 3, Task 4 |
| 2 | "With a noise profile set, the Kalman attitude filter of `LocalPoseEstimator` uses it (unit test)." | Task 1 |
| 3 | "The device columns of the results table are filled for at least two devices." | Task 5, Task 6, Task 7 (tooling only; **not met by this run**) |
| 4 | "The calibration API that remains is the part shown to help." | Task 8 (rule documented; removal **not done by this run**) |
| 5 | "The documentation matches the code." | Task 2, Task 8 |

## Current code state

- Kotlin Android library (`lib/`) with a sample app (`app/`), Gradle on JDK 21.
- `app/.../AndroidCalibrationRunner.kt` runs only `StaticIntervalAccelerometerCalibrator` and builds the result with
  `CalibrationResult.fromAccelerometerCalibrator`, without noise. `CalibrationRunner` and its `Listener` are declared in
  `ExperimentModel.kt`.
- `app/.../CalibrationResultSummary.kt` and `CalibrationResultCard` of `CalibrationExperimentScreen.kt` show the
  accelerometer block only (NED to device axes).
- `lib/.../estimators/pose/LocalPoseEstimator.kt`: `kalmanProcessor` is a `val` built once with the default noise;
  `applyCalibration` (about line 1932) uses `calibration.noise` for `PoseFilterSettings` and
  `StationarityDetectorSettings` and only sets `measurementCorrector` on the Kalman processor.
- `KalmanAbsoluteAttitudeEstimator.fromCalibration` is the reference: `SensorNoiseProfile.toKalmanNoiseParameters()`
  plus `isAccelerometerNoiseMeasured` / `isMagnetometerNoiseMeasured` when the PSD is finite and positive. The noise
  values of `KalmanAbsoluteAttitudeProcessor` are constructor values.
- `AndroidExperimentEngine` runs one `LocalPoseEstimator` per `ExperimentVariant` with the complementary source.
  `ExperimentProtocol` has `REST_ATTITUDE`, `REST_POSE`, `MOVE`. `ExperimentMetrics` has drift, position error and an
  unused `errorAfterRotationDegrees`.
- `AttitudeActivity.kt` turns the calibration switch off for the rotation vector source;
  `docs/modules/ROOT/pages/ui/screens/AttitudeActivity.adoc` says it keeps its position.
- UI tests exist for every screen state: `ExperimentFixtures`, `CalibrationExperimentScreenTest`,
  `CalibrationExperimentScreenshotTest`; `.ui-quality.yml` has `accessibility: report`.
- UI tree: `CalibrationExperimentScreen › Calibrate region › CalibrationResultCard (in: summary, saved)` changed;
  `› Experiment region › protocol selector (in: protocol, running; out: onProtocolSelected)` changed;
  `› attitude filter selector (in: filter, running; out: onAttitudeFilterSelected)` new;
  `› VariantMetricsRow (in: VariantMetricsState)` changed.

## Implementation steps

### Group 1 — Parallelizable: yes

- [x] Task 1. Kalman attitude noise from the profile in `LocalPoseEstimator` _(android)_ — implemented (`LocalPoseEstimator.kt`, `SensorNoiseProfile.kt`, `KalmanAbsoluteAttitudeEstimator.kt`, `LocalPoseEstimatorTest.kt`). 6 tests added; unit-test line / branch coverage `LocalPoseEstimator` 99.8 / 94.5 %, `KalmanAbsoluteAttitudeEstimator` 100 / 95.7 %, `SensorNoiseProfile` 100 / 100 %; no new Lint issues (Detekt/ktlint not wired).
  - [x] Task 1.1. In `LocalPoseEstimator.kt` make `kalmanProcessor` a private `var` built by a
    `createKalmanProcessor(noise: SensorNoiseProfile?)` method. With a profile use `toKalmanNoiseParameters()` and set
    `isAccelerometerNoiseMeasured` / `isMagnetometerNoiseMeasured` as `fromCalibration` does; without one keep the
    processor defaults. `applyCalibration` rebuilds it (so clearing the calibration restores the defaults), keeping
    location, date, magnetometer and world magnetic model settings and the corrector. Check that no setting written to
    the old instance elsewhere (grep `kalmanProcessor`) is lost. Share the PSD validity check with
    `KalmanAbsoluteAttitudeEstimator` instead of copying it.
  - [x] Task 1.2. Tests in `LocalPoseEstimatorTest`: with a noise profile the Kalman processor has the profile noise and
    flags; without noise and after `calibration = null` it has the defaults; other sources are unaffected; releases
    mocks per the repository rule. Run them through `iru-gate-runner`.
  - [x] Task 1.3. Update the `calibration` KDoc and the class KDoc ("Calibration" section).
- [x] Task 2. In `docs/modules/ROOT/pages/ui/screens/AttitudeActivity.adoc`, say that the switch is turned off and
  disabled for the rotation vector source (it does not come back on when a fused source is selected) — implemented
  (`AttitudeActivity.adoc`, documentation only, verified against `AttitudeActivity.kt`; no tests or coverage apply; docs site not rebuilt).

### Group 2 — Parallelizable: no — both tasks edit the app strings and the calibration UI tests

- [x] Task 3. Sample app: calibrate the three sensors and store a noise profile _(android)_ — implemented (`AndroidCalibrationRunner.kt`, `NoiseEstimators.kt`, strings, `app/module.md`, test-only MockK in `app`, tests in `AndroidCalibrationRunnerTest` and `NoiseEstimatorsTest`); unit-test line / branch coverage `AndroidCalibrationRunner` 99.2 / 83.9 %, `NoiseEstimators` 100 / 100 %; no new Lint issues (Detekt/ktlint not wired). Not run on a device.
  - [x] Task 3.1. `AndroidCalibrationRunner`: use
    `StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator` (uncalibrated types, default delays) and
    `fromAccelerometerGyroscopeAndMagnetometerCalibrator`. Keep the run counter, main-thread posting, progress polling
    and solve-in-progress rules. Positions progress must not exceed the required count: report the smallest of the
    accelerometer, gyroscope and magnetometer counts. Map the unreliable gravity estimation event to a readable error.
  - [x] Task 3.2. Start the three noise estimators with the calibrator and pass
    `SensorNoiseProfile.fromEstimators(...)` to the result. Stop the ones still running when initialization ends, on
    `stop()` and on error; an estimator without a reliable result leaves its values null and does not fail the run.
    Capture their results on the main thread. Inject the estimator creation so tests can fake it.
  - [x] Task 3.3. Update `AndroidCalibrationRunnerTest` (all three blocks and the noise in the result, stop and error
    paths), the KDoc, and the strings that mention the accelerometer only.
- [x] Task 4. Result card shows the whole result _(android)_ — implemented (`CalibrationResultSummary.kt`, `CalibrationExperimentScreen.kt`, strings, tests); unit-test line / branch coverage `CalibrationResultSummary` 97.7 / 95.0 %, `CalibrationExperimentScreen` 99.2 / 88.7 %; no new Lint issues. UI: 108 screen captures, accessibility report level, 0 violations; device stage not run.
  - [x] Task 4.1. `CalibrationResultSummary`: add gyroscope bias (rad/s, device axes), magnetometer hard iron (µT,
    device axes) and whether a noise profile is present; each block optional, so a result stored by the previous app
    version still shows.
  - [x] Task 4.2. `CalibrationResultCard`: show them, with text states for absent blocks; update the content description.
    Extend `ExperimentFixtures`, `CalibrationResultSummaryTest`, `CalibrationExperimentScreenTest` and screenshots
    (left-to-right and right-to-left, light and dark) with the accessibility check.

### Group 3 — Parallelizable: no — each task builds on the model of the previous one

- [x] Task 5. Rotation and heading metrics, attitude filter and noise variant in the experiment model _(android)_ — implemented (`ExperimentModel.kt`, `ExperimentMetrics.kt`, `ExperimentReport.kt`, `CalibrationExperimentViewModel.kt`, their tests); unit-test line / branch coverage `ExperimentModel` 100 / 100 %, `ExperimentMetrics` 100 / 82.8 %, `ExperimentReport` 100 / 92.0 %, `CalibrationExperimentViewModel` 98.4 / 86.5 %; no new Lint issues (Detekt/ktlint not wired). Rows of a rotation protocol show the rotation error instead of the attitude drift.
  - [x] Task 5.1. `ExperimentProtocol`: add `ROTATION` (15 s, expected rotation 90°) and `HALF_TURN` (60 s, expected
    180°, time for the heading to settle), and `expectedRotationDegrees: Double?`.
  - [x] Task 5.2. `ExperimentMetrics`: add `rotationErrorDegrees(expected) = |angle(q_0, q_n) − expected|`; remove the
    unused `errorAfterRotationDegrees` (a rotation and return would cancel the gyroscope scale error). Cover 90° and
    180° in `ExperimentMetricsTest`, including values on both sides of 180°.
  - [x] Task 5.3. Add `ExperimentAttitudeFilter { COMPLEMENTARY, KALMAN }` to the state (default complementary),
    `ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE` (skipped with its own message when there is no result or
    it has no noise profile), `rotationErrorDegrees` in `VariantMetricsState`, and the filter and rotation error in
    `ExperimentReport` text and JSON. Update `CalibrationExperimentViewModel` and its tests.
- [x] Task 6. `AndroidExperimentEngine` runs the selected filter and the new variant _(android)_ — implemented (`AndroidExperimentEngine.kt`, `AndroidExperimentEngineTest.kt`); unit-test line / branch coverage 98.2 / 94.7 %; no new Lint issues. Not run on a device.
  - [x] Task 6.1. `ExperimentEngine.start` receives the filter and maps it to
    `AttitudeSource.COMPLEMENTARY` / `KALMAN`; the new variant applies `calibration.copy(noise = null)`. Keep the
    estimator creation testable and test the sensor types, source and calibration of each variant.
- [x] Task 7. Experiment UI for the new runs _(android)_ — implemented (`CalibrationExperimentScreen.kt`, `VariantMetricsRow.kt`, `CalibrationExperimentActivity.kt`, strings, fixtures, screen, row, screenshot and activity tests); unit-test line / branch coverage `CalibrationExperimentScreen` 99.2 / 89.7 %, `VariantMetricsRow` 97.6 / 85.0 %, `CalibrationExperimentActivity` 82.4 / 20.0 %; no new Lint issues. UI: 132 screen and 60 row captures, accessibility report level, 0 violations; device stage not run.
  - [x] Task 7.1. `CalibrationExperimentScreen`: attitude filter selector (disabled while running), the two new
    protocols, a short instruction per protocol ("rotate the device 90° flat on the table, then leave it still";
    "turn it half a turn flat on the table, then leave it still"), and the rotation error in `VariantMetricsRow`.
  - [x] Task 7.2. Strings, fixtures, screen and screenshot tests over every state, LTR and RTL, light and dark,
    accessibility check per `.ui-quality.yml`. Wire the new event in `CalibrationExperimentActivity`.

### Group 4 — Parallelizable: yes

- [x] Task 8. Documentation — implemented (documentation only; no tests or coverage apply; `antora` build and the 30 Mermaid
  diagrams pass; 26 screenshots replaced and 4 added from the fresh UI test captures).
  - [x] Task 8.1. `calibration-experiment.adoc`: three-sensor calibration steps, noise measurement, new protocols,
    filter selector and variant; one row per measurable metric; device columns stay "not measured"; decision rule
    unchanged (note that the single-sensor calibrators are not run by the app, so measure or remove them in the
    follow-up).
  - [x] Task 8.2. `calibration-application.adoc`, `pose-estimators.adoc`, `sample-app.adoc`,
    `ui/screens/CalibrationExperimentScreen.adoc`, `whats-new.adoc` and the "Calibration" and "Device" bullets of
    `CLAUDE.md`; run `/iru-update-docs` so the screenshots are refreshed.
