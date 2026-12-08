# Implementation plan: Pose estimator without magnetometer (#50)

## Task summary

Source: GitHub issue #50
Base branch: develop

Let `LocalPoseEstimator` produce a 6DoF pose without ever requesting the magnetometer, for every `AttitudeSource`.
The pose is already relative to the start frame, so the magnetometer only steers heading; without it, tilt stays
absolute (gravity) and heading drifts with the residual yaw gyroscope bias (or Android's own bias handling for the game
rotation vector). The attitude processors already support this (`KalmanAbsoluteAttitudeProcessor.useMagnetometer`,
`ComplementaryAttitudeProcessor.Mode.TILT_ONLY`, `AttitudeSensorType.RELATIVE_ATTITUDE`, and the
`process(AccelerometerAndGyroscopeSyncedSensorMeasurement)` overloads); the work is wiring, calibration checks,
NED/ECEF behaviour, the sample app, simulation evidence and documentation.

Choices made on the user's behalf:
- **API shape.** `useMagnetometer` is a constructor default argument (`useMagnetometer: Boolean = true`), a read-only
  `val` like `attitudeSource`, not a `var`. The collectors and processors are built once at construction from
  `attitudeSource`, and the project rule prefers default arguments in Kotlin; a mutable property would force
  rebuilding them on every change. The issue text says "settable while not running"; a new instance is the
  equivalent (the sample app already creates a new estimator per start). Reconsider only if the user wants a `var`.
- **`getNedFrame` / `getEcefFrame`** return `false` when `useMagnetometer` is `false` (no north reference), and
  this is documented; heading from a map comes with #55.
- **Device experiment** cannot be run by the agent; it is a task whose figures stay "not measured" in the docs until
  the user records them, following the existing convention of the docs.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "With `useMagnetometer = false` no magnetometer sensor is registered, for every attitude source (tested)." | Task 1, Task 2 |
| 2 | "The simulation scenarios of #17 pass unchanged without the magnetometer for the complementary and Kalman sources." | Task 4.1 |
| 3 | "In the simulated magnetic disturbance, the heading error without the magnetometer stays below the error with it, and the heading drift without it is documented with its measured value." | Task 4.2, Task 4.3, Task 7.2 |
| 4 | "The device experiment figures are recorded in the documentation." | Task 8 |
| 5 | derived: calibration accepts a result without magnetometer sensor type match and applies no magnetometer correction when the magnetometer is off | Task 3 |
| 6 | derived: the sample app exposes and persists a "use magnetometer" switch | Task 6 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` unless stated.

- `estimators/pose/LocalPoseEstimator.kt` (1003 lines). Constructor takes `attitudeSource`, sensor types,
  `magnetometerSensorType`, `tiltTimeConstant`, `headingTimeConstant`, `magnetometerNormTolerance`,
  `useWorldMagneticModel`, `worldMagneticModel`, `timestamp`, filter settings and listeners. Members built at
  construction:
  - `rotationVectorProcessor` (`AttitudeProcessor`) and `rotationVectorDeclination` (WMM declination at
    `initialLocation`), `rotationVectorCollector` with `AttitudeSensorType.ABSOLUTE_ATTITUDE` (ROTATION_VECTOR);
  - `complementaryProcessor` in `Mode.TILT_AND_HEADING` with magnetometer norm gate and WMM settings (COMPLEMENTARY);
  - `kalmanProcessor` with `useMagnetometer = true` and WMM settings (KALMAN);
  - `fusedCollector` (`AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector`) for both fused sources;
  - `start()` starts `rotationVectorCollector ?: fusedCollector`; `processRotationVector` / `processFused` feed
    `processPose`; `calibration` setter calls `CalibrationResult.requireSensorTypes(acc, gyro,
    if ROTATION_VECTOR null else magnetometerSensorType)`; `applyCalibration` builds a `MeasurementCorrector`.
  - `getNedFrame` / `getEcefFrame` delegate to `LocalPoseProcessor` (returns `false` only without initial location).
- Processors already supporting the mode: `processors/attitude/ComplementaryAttitudeProcessor.kt`
  (`Mode.TILT_ONLY`, `process(AccelerometerAndGyroscopeSyncedSensorMeasurement)`),
  `processors/attitude/KalmanAbsoluteAttitudeProcessor.kt` (`useMagnetometer`, same overload),
  `collectors/measurements/AttitudeSensorType.kt` (`RELATIVE_ATTITUDE` = game rotation vector). Collector
  `AccelerometerAndGyroscopeSyncedSensorCollector` exists.
- Calibration: `calibration/CalibrationResult.kt` `requireSensorTypes(...)` and `toMeasurementCorrector()`.
- Callers: `app/.../LocalPoseEstimatorActivity.kt` (`selectedAttitudeSource()`, estimator built at ~line 764, radio
  group `attitude_source`), `app/.../AndroidExperimentEngine.kt` (builds an estimator at line 70), layouts and
  prefs of the pose and attitude screens.
- Tests: `lib/src/test/.../estimators/pose/LocalPoseEstimatorTest.kt`; simulation fixture in
  `lib/src/test/.../simulation` (`SensorStreamSimulator`, `ImuErrorModel` with `magnetometerBias` hard iron,
  `AttitudeRunner`, `Metrics`) and scenarios `simulation/scenarios/PoseScenariosTest.kt`,
  `PoseDriftScenariosTest.kt`, `ComplementaryScenariosTest.kt`, `KalmanScenariosTest.kt`,
  `GeomagneticScenariosTest.kt`. `PoseScenariosTest` builds attitude sources from simulated samples and feeds a
  `LocalPoseProcessor` directly.
- Docs: `docs/modules/ROOT/pages/pose-estimators.adoc`, `attitude-estimators.adoc`, `sample-app.adoc`,
  `performance-and-limits.adoc`; `CHANGELOG.md` (`[Unreleased]`, `### Added`).
- Past plans in `.archive/` (17, 19, 20, 49) show the expected granularity for pose/calibration/app work.
- Stack: Kotlin, Android library (`lib/` + sample `app/`), Gradle Kotlin DSL, JUnit 4, Antora docs.

## Implementation steps

### Group 1 — Library wiring (Parallelizable: no — Tasks 2 and 3 edit `LocalPoseEstimator.kt` and its test, so they run in order)

- [x] Task 1. Add `useMagnetometer` to `LocalPoseEstimator` _(android)_ — LocalPoseEstimator.kt (99.6% line / 94.9% branch unit coverage, lint 0).
  - [x] Task 1.1. Add `val useMagnetometer: Boolean = true` to the constructor of
    `estimators/pose/LocalPoseEstimator.kt` (default arguments, no new overloads), placed with the other
    magnetometer settings; document it in the class KDoc `@property` list and state which settings it makes
    irrelevant: `magnetometerSensorType`, `magnetometerNormTolerance`, `worldMagneticModel`, `useWorldMagneticModel`,
    `timestamp`, `headingTimeConstant`, and the declination use of `initialLocation`.
  - [x] Task 1.2. Processors: `rotationVectorDeclination` is `0.0` and `declinationRotation` `null` when
    `!useMagnetometer` (no WMM is created); complementary processor uses `Mode.TILT_ONLY` and skips
    `magnetometerNormTolerance` / WMM / date; Kalman processor uses `useMagnetometer = useMagnetometer` and skips
    WMM settings.
  - [x] Task 1.3. Collectors: `rotationVectorCollector` uses `AttitudeSensorType.RELATIVE_ATTITUDE` when
    `!useMagnetometer`, ABSOLUTE otherwise; replace `fusedCollector` with two private collectors, the existing
    three-sensor one created only when `useMagnetometer` and fused source, and a new
    `AccelerometerAndGyroscopeSyncedSensorCollector` (`measurementListener -> processFusedWithoutMagnetometer`)
    created only when `!useMagnetometer` and fused source. `start()` starts whichever exists. The magnetometer is
    never requested in the disabled mode.
  - [x] Task 1.4. Add `processFusedWithoutMagnetometer(AccelerometerAndGyroscopeSyncedSensorMeasurement)` using the
    processors' `process(AccelerometerAndGyroscopeSyncedSensorMeasurement)` overloads and the same
    `processPose` path (complementary `fusedAttitude`, Kalman `bodyAttitude`). Keep a private helper shared with
    `processFused` to avoid duplicating the attitude selection. Keep member ordering per CLAUDE.md.
- [x] Task 2. Unit tests of the wiring in `LocalPoseEstimatorTest.kt` _(android)_ — 15 tests added, LocalPoseEstimatorTest all green.
  - [x] Task 2.1. For each `AttitudeSource` × `useMagnetometer` true/false: assert which collector is created
    (reflection or the existing test hooks in this test class), and, with the mocked `SensorManager`, that with
    `useMagnetometer = false` no magnetometer sensor (`TYPE_MAGNETIC_FIELD*`) is registered on `start()` and that the
    game rotation vector is registered for ROTATION_VECTOR.
  - [x] Task 2.2. A synthetic measurement fed to the disabled-mode listener produces a pose (complementary and Kalman),
    and `rotationVectorDeclination == 0.0` with an `initialLocation` when the magnetometer is off.
  - [x] Task 2.3. Run the touched tests via `iru-gate-runner` (`/iru-android-test '*.LocalPoseEstimatorTest'`).
- [x] Task 3. Calibration and NED/ECEF behaviour _(android)_ — LocalPoseEstimator.kt + tests; full :lib:testDebugUnitTest green, :app:compileDebugKotlin ok.
  - [x] Task 3.1. In the `calibration` setter pass `null` as magnetometer type when `!useMagnetometer` or the source is
    ROTATION_VECTOR; in `applyCalibration` do not apply magnetometer corrections to the attitude processors when
    the magnetometer is off (the pose and processor correctors keep accelerometer and gyroscope). Update KDoc.
  - [x] Task 3.2. `getNedFrame` and `getEcefFrame` return `false` when `!useMagnetometer` (result untouched); update
    KDoc of both, explaining there is no north reference and pointing to #55 for a map-referenced heading.
  - [x] Task 3.3. Tests in `LocalPoseEstimatorTest.kt`: a `CalibrationResult` with a magnetometer solved with another
    type is accepted when the magnetometer is off and rejected when on; both frame getters return `false` and leave
    the result untouched, and still work with the magnetometer on and an initial location.

### Group 2 — Simulation evidence (Parallelizable: no — Tasks 4.2 and 4.3 depend on the disturbance model added in 4.2; 4.1 shares scenario support code)

- [x] Task 4. Simulation scenarios (50, 200, 500 Hz) in `lib/src/test/.../simulation/scenarios` _(android)_ — done; full :lib:testDebugUnitTest green (simulation tests: 199, 8 skipped incl. 3 new @Ignore), lint 0 issues (test-only code, no main coverage change).
  - [x] Task 4.1. No-regression: add to `PoseScenariosTest.kt` / `PoseDriftScenariosTest.kt` the complementary — rest and move-and-stop pass for complementaryTiltOnly (known #17 limit, same ignored test) and kalmanRelative in PoseDriftScenariosTest; translation scenarios of PoseScenariosTest do NOT meet the magnetometer bounds without it (4-8x larger): @Ignore'd tests with the correct bounds plus tests of the measured bounds.
    (`TILT_ONLY`) and Kalman (`useMagnetometer = false`, accelerometer+gyroscope `process` overload) sources and
    assert the same bounds as the magnetometer versions of the #17 scenarios (rest, move-and-stop).
  - [x] Task 4.2. Magnetic disturbance: extend `ImuErrorModel` / `SensorStreamSimulator` (and their tests, — ImuErrorModel.magnetometerDisturbance/Start/End, SensorStreamSimulator, Metrics.headingErrorRad, with tests.
    `ImuErrorModelTest`, `SensorStreamSimulatorTest`) with an optional localized disturbance, a hard-iron offset that
    is added to the magnetometer only between `start` and `end` seconds; default off, existing behaviour unchanged.
  - [x] Task 4.3. Heading scenarios in a new `scenarios/NoMagnetometerScenariosTest.kt`: (a) heading drift over 60 s — NoMagnetometerScenariosTest (drift 4.97-5.31 deg at 60 s; disturbance 15 uT for 5 s holds at 50/200/500 Hz).
    with `TYPICAL_PHONE` gyroscope errors, with the measured value printed and asserted with a margin, for
    complementary and Kalman; (b) the disturbance of 4.2 for a few seconds: heading error with the magnetometer vs
    without it, asserting the error without it stays below the error with it. Heading error uses the yaw difference
    of the estimated and true attitude (see `Metrics`). Record any case that does not hold as an `@Ignore`d test
    asserting the correct behaviour, per the project rule.
  - [x] Task 4.4. Run `*.simulation.scenarios.*` tests via `iru-gate-runner`. — 199 tests, 0 failures, 8 skipped.

### Group 3 — Sample app (Parallelizable: yes — touches only `app/`, independent of Group 2)

- [x] Task 5. Pass the option through the estimators' callers _(android)_
  - [x] Task 5.1. `app/.../AndroidExperimentEngine.kt`: keep the default (`true`); no behaviour change, only confirm it
    compiles against the new signature.
- [x] Task 6. "Use magnetometer" switch on the pose screen _(android)_
  - [x] Task 6.1. `app/.../LocalPoseEstimatorActivity.kt` + layout: add a `Switch`/`CheckBox` `use_magnetometer`
    (default on), persisted in the same way as the other options (read the existing prefs code first), passed as
    `useMagnetometer` where the estimator is built (~line 764); when off, disable the declination/magnetometer
    related controls if any, and show the state in the status text.
  - [x] Task 6.2. Attitude screen (`AttitudeActivity` and layout): when the magnetometer is off, compare against the
    game rotation vector (`AttitudeSensorType.RELATIVE_ATTITUDE`) instead of the rotation vector, and label the
    comparison accordingly; offer the same persisted switch.
  - [x] Task 6.3. Unit tests in `app/src/test` (`LocalPoseEstimatorActivityTest.kt` and the attitude activity's test)
    for persistence and for the selected option reaching the estimator. Add content descriptions / labels like the
    neighbouring controls. Run via `iru-gate-runner`.
  - Done: `SampleOptions` (SharedPreferences, shared persisted switch), pose and attitude screens, layouts, strings; 6 new
    tests in `LocalPoseEstimatorActivityTest`/`AttitudeActivityTest`; `:app:testDebugUnitTest` 470 tests green, Android
    Lint 0 issues (app and lib).

### Group 4 — Documentation (Parallelizable: no — depends on the measured figures of Group 2)

- [x] Task 7. KDoc and Antora pages _(untagged)_
  - [x] Task 7.1. Finish the `LocalPoseEstimator` KDoc: a "Without magnetometer" section (mapping of each source to
    `RELATIVE_ATTITUDE`, `TILT_ONLY`, Kalman without magnetometer; irrelevant settings; heading drift of each source
    as residual yaw gyroscope bias × time, and that Android's game rotation vector applies its own bias estimation;
    `getGyroscopeBias` still is not the gyroscope bias for fused sources; NED/ECEF return `false`).
  - [x] Task 7.2. `pose-estimators.adoc`, `attitude-estimators.adoc`, `sample-app.adoc`: describe the mode, the
    switch and the comparison; `performance-and-limits.adoc`: the measured 60 s heading drift and the disturbance
    result from Task 4.3, with the scenario names.
  - [x] Task 7.3. `CHANGELOG.md` `[Unreleased]` → `### Added` entry referencing issue #50.
  - [x] Task 7.4. Run `/iru-update-docs`, `/iru-kotlin-kdoc` on `LocalPoseEstimator`, and build the docs with
    `/iru-build-docs`.
    - Done: KDoc of `LocalPoseEstimator`, `pose-estimators.adoc`, `attitude-estimators.adoc`, `sample-app.adoc`,
      `performance-and-limits.adoc`, the two UI screen pages and `CHANGELOG.md` updated. Acceptance criterion 2 only
      partly met (translation limit documented).
- [x] Task 8. Device experiment slot _(untagged)_
  - [x] Task 8.1. Add to `pose-estimators.adoc` (or `sample-app.adoc`) a "Device experiment: magnetometer on and off"
    procedure (run near a steel structure or laptop, heading read from the pose screen) and a results table with
    cells marked "not measured". The agent cannot record them; this task stays open for the user to fill in after
    a device run (acceptance criterion 4).
    - Done: slot added in `pose-estimators.adoc` ("Device experiment: magnetometer on and off", all device cells "not
      measured"). Device figures remain open for the user; acceptance criterion 4 stays pending.

### Group 5 — Final validation (Parallelizable: yes — single task)

- [x] Task 9. Full verification _(android)_
  - [x] Task 9.1. `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`, `:lib:testDebugUnitTest`,
    `:app:testDebugUnitTest`, `:lib:lintDebug`, license headers, 80 % coverage on the changed classes, detekt/ktlint
    as wired, via `iru-gate-runner`; Gradle on JDK 21.
