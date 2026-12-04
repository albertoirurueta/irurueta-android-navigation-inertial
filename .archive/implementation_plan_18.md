# Implementation plan: fix calibrators (initial bias, lifecycle and inputs)

## Task summary

Issue #18 asks to make the static-interval calibrators correct before judging whether calibration helps (goal 3).
Exploration against the current code shows the issue is partly stale or imprecise, so the plan is re-grounded:

- Item 1 (input bias sign) was fixed by #11: every interval detector and measurement-generator processor already feeds
  `toRawTriad()`; only noise estimation (`noise/AccumulatedTriadProcessor.kt`) uses compensated `toTriad()`, on purpose.
  Remaining work: confirm with a test and document the decision.
- Item 2: `StaticIntervalAccelerometerCalibrator.accelerometerInitialBias{X,Y,Z}` are public nullable `var`s that
  `reset()` sets to `null` (line ~1747) and nothing seeds from the Android-reported bias, so `start()` erases a value
  the user set and `is*GroundTruthInitialBias = true` ends up meaning "bias 0 / unset" in the builders. The gyroscope
  and magnetometer calibrators have the same shape (verify each; the issue calls them `private set`).
- Items 3 to 6 are confirmed in the source (see "Current code state").
- Item 7 is confirmed: nothing in the calibration package leaves the sensor callback thread.
- Item 8 is only a suspicion and is assessed by measurement before any change.

Choices made (open to challenge in review):
- **Raw input stays.** Calibrators receive raw uncalibrated values; the Android-reported bias is only an initial guess
  (matches the legacy behaviour and Android's `uncalibrated = calibrated + bias` convention in `CLAUDE.md`).
- **Initial bias is seeded at `start()` from the first accelerometer/gyroscope/magnetometer uncalibrated event's
  reported bias**, unless the caller set it explicitly (then the caller's value wins and survives `reset()`). With
  the calibrated sensor type the initial bias is 0, as the existing KDoc says.
- **Lifecycle contract**: `start()` is atomic (any failure leaves `running == false`, every started collaborator
  stopped, nothing registered). `calibrate()` is allowed whenever `isReadyToSolveCalibration` and no solve is in
  progress, instead of requiring `running == false`.
- **Solve thread (user decision): background executor.** The robust solve runs on a single-thread executor owned by
  the calibrator (injectable through an optional constructor/property for deterministic tests); listeners are posted to
  the main looper. The calibrator stays "running" until the solve ends, then `stop()` semantics apply.
- **Simulation tests feed the pure measurement-generator processors / interval detectors with synthetic NED/ENU
  measurements** built from the existing `simulation` fixture (`ImuErrorModel`, `Trajectories`), not real sensors, so
  they run on the JVM. Truth is the injected bias, scale and cross-coupling.
- **Item 8** gets a measurement task first; a code change is made only if the simulation shows a material error.

Source: GitHub issue #18
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "In simulation, each calibrator recovers injected bias and scale errors within the reported covariance." | Task 8, Task 10, Task 11, Task 12 |
| 2 | "A failed `start()` leaves the calibrator stopped with nothing registered." | Task 1 |
| 3 | "`calibrate()` works when the calibrator reports ready." | Task 2 |
| 4 | derived: the initial bias of each calibrator is seeded from the Android-reported bias, can be set explicitly, and survives `reset()`/`start()` when set | Task 5, Task 6 |
| 5 | derived: the gyroscope calibrators use the estimated/known accelerometer bias; public `gravityNorm` is correct after `start()` | Task 3, Task 4 |
| 6 | derived: the robust solve does not run on the sensor callback thread | Task 7 |
| 7 | derived: `calibration.adoc` and KDoc describe the corrected lifecycle, inputs and error reasons | Task 13 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial/calibration` (`C`).

- Lifecycle base: `C/BaseStaticIntervalWithMeasurementGeneratorCalibrator.kt`. `start()` does `check(!running)`,
  `reset()`, `running = true`, `generator.start()`, so a failing `generator.start()` leaves `running == true`.
  `calibrate()` does `check(!running); check(isReadyToSolveCalibration)`, and `internalStop(true)` (automatic stop on
  enough measurements) keeps `running == true`, so with `solveCalibrationWhenEnoughMeasurements = false` `calibrate()`
  throws until the user calls `stop()`.
- Same set-then-start pattern: `C/noise/AccumulatedMeasurementEstimator.kt` (`start()` ~319-328, throws
  `IllegalStateException("Unavailable sensor")` after `running = true`) and `C/noise/AccumulatedTriadEstimator.kt`
  (~744-753).
- Accelerometer calibrators: `C/StaticIntervalAccelerometerCalibrator.kt` (`start()` ~1688: `super.start()` then
  `gravityNormEstimator.start()`; `gravityNorm` assigned at ~233, ~327, ~685 and cleared in `reset()` ~1745) and
  `C/StaticIntervalAccelerometerAndGyroscopeCalibrator.kt`,
  `C/StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator.kt`,
  `C/SingleSensorStaticIntervalAccelerometerCalibrator.kt` (same fields).
- Initial bias: `accelerometerInitialBias{X,Y,Z}: Double?` (public `var`, `reset()` nulls them), gyroscope equivalents in
  `C/StaticIntervalGyroscopeCalibrator.kt` (`var ... = 0.0`), magnetometer hard iron in
  `C/StaticIntervalMagnetometerCalibrator.kt` (~1604). Builders default to `0.0`
  (`C/builder/InternalAccelerometerCalibratorBuilder.kt`, `InternalGyroscopeCalibratorBuilder.kt`,
  `InternalMagnetometerCalibratorBuilder.kt`).
- Gyroscope accelerometer bias: `C/StaticIntervalGyroscopeCalibrator.kt` passes `estimatedAccelerometerBias*` (never
  assigned, so `null`) to the builder near ~2430-2445.
- Generators and processors: `C/intervals/measurements/*GeneratorProcessor.kt` convert ENU to NED and use
  `toRawTriad()`; `GyroscopeMeasurementGeneratorProcessor.processAccelerometerData/processGyroscopeMeasurement` pair each
  accelerometer sample with the latest gyroscope sample (item 8).
- Solve entry points: `internalCalibrate()` in each calibrator; invoked from the generator's ready listener, i.e. on the
  sensor callback thread.
- Test fixture (#13): `lib/src/test/java/com/irurueta/android/navigation/inertial/simulation` (`ImuErrorModel`,
  `SensorStreamSimulator`, `Trajectories`, `Metrics`, `scenarios/ScenarioSupport.kt`). It has no static-interval /
  multi-pose generator yet. Existing calibration unit tests mostly verify getters, defaults and mock wiring.
- Docs: `docs/modules/ROOT/pages/calibration.adoc` (lifecycle step 3 and the error-reason list need correcting).
- Stack: `android-library` (Kotlin, Gradle Kotlin DSL, JUnit 4 + Robolectric + MockK); sample app `app/` is not touched.

## Implementation steps

Run test selectors through the `iru-gate-runner` agent (e.g. `Skill({skill: "iru-android-test", args: "*Calibrator*"})`)
so output stays out of the main context.

### Group 1: lifecycle contract. Parallelizable: no, all tasks edit `BaseStaticIntervalWithMeasurementGeneratorCalibrator.kt` or its subclasses

- [x] Task 1. Make `start()` atomic _(android)_
    Files: Base/SingleSensor calibrator bases, 4 accelerometer calibrators, AccumulatedMeasurementEstimator, AccumulatedTriadEstimator, IntervalDetector; tests in CalibratorLifecycleTest (98-100% line coverage, no new lint issues).
  - [x] Task 1.1. In `AccumulatedMeasurementEstimator.start()` and `AccumulatedTriadEstimator.start()` set `running = true`
    only after `collector.start()` succeeds (or reset it before throwing).
  - [x] Task 1.2. In `BaseStaticIntervalWithMeasurementGeneratorCalibrator.start()` wrap `generator.start()` in
    try/catch: on failure set `running = false`, stop whatever started, rethrow.
  - [x] Task 1.3. In `StaticIntervalAccelerometerCalibrator`, `...AccelerometerAndGyroscopeCalibrator`,
    `...AccelerometerGyroscopeAndMagnetometerCalibrator` and `SingleSensorStaticIntervalAccelerometerCalibrator` start the
    gravity-norm estimator first (or stop the generator when it throws), so a missing gravity sensor leaves nothing running.
  - [x] Task 1.4. Tests: for each calibrator and estimator, mock the collector start to fail and assert `running == false`,
    the generator/estimators stopped and no listener registered; a second `start()` then succeeds.
- [x] Task 2. Make `calibrate()` valid when ready _(android)_
    `running` now means collecting; `solve()` guards solve-in-progress; automatic stop leaves running=false. Tests in CalibratorLifecycleTest, 3 existing tests updated.
  - [x] Task 2.1. Replace `check(!running)` in `calibrate()` with a state check: ready to solve and no solve in progress.
    Track the automatic stop as "stopped, ready" instead of `running == true` (keep `running` meaning "collecting").
  - [x] Task 2.2. Review every override/usage of `internalStop(true)` and of `running` in the subclasses and the
    single-sensor variants so the new semantics are consistent.
  - [x] Task 2.3. Tests: `solveCalibrationWhenEnoughMeasurements = false` -> ready listener fires -> `calibrate()` works
    without `stop()`; `calibrate()` still throws when not ready or while collecting.
- [x] Task 3. Fix public `gravityNorm` after `start()` _(android)_
    reset() keeps location-derived value, estimator only overrides when isGravityNormEstimated; tests in CalibratorLifecycleTest, 4 stale assertions fixed.
  - [x] Task 3.1. Decide and implement: `gravityNorm` is kept from the location (or ground-truth value) across `start()`
    and only replaced by the estimator when it is used; `reset()` stops clearing a value that came from a location.
  - [x] Task 3.2. Tests for location-derived and sensor-estimated gravity norm before/after `start()`/`reset()`.

### Group 2: inputs and initial bias. Parallelizable: no, edits the same calibrator and builder files as Group 1 and each other

- [x] Task 4. Fix the gyroscope calibrator's accelerometer bias _(android)_
    StaticIntervalGyroscopeCalibrator (estimatedAccelerometerBias* assigned from the explicit/seeded accelerometer bias when the internal calibrator is built, cleared on start, KDoc with unit and NED frame); tests in CalibratorInitialBiasTest and StaticIntervalGyroscopeCalibratorTest (98.6% branch, 100% line coverage, no new lint issues).
  - [x] Task 4.1. In `StaticIntervalGyroscopeCalibrator` assign the accelerometer bias (user-provided or Android-reported)
    to the field read at ~1396 and pass it to the builder at ~2440; document the unit and frame (NED, m/s²).
  - [x] Task 4.2. Test that the builder receives the bias and the estimate changes accordingly.
- [x] Task 5. Restore initial-bias seeding _(android)_
    New internal InitialBiasSeeder; hooks in CalibrationMeasurementGeneratorProcessor/Generator, the gyroscope/magnetometer/combined processors and Accelerometer/MagnetometerIntervalDetector; seven calibrators wired (explicit values are public settable, kept by reset(), take precedence over seeded ones); the three builders throw IllegalStateException for ground truth without a value; KDoc updated. Tests in InitialBiasSeederTest, CalibratorInitialBiasTest, builder tests (24+11+14 converted) and calibrator tests (about 80 converted); 100% line coverage of InitialBiasSeeder and calibrators, full suite 7732 tests green, no new lint issues.
  - [x] Task 5.1. Add a small `InitialBiasSeeder` (internal) fed by the first uncalibrated accelerometer, gyroscope and
    magnetometer measurement (reported bias converted with `toNed`), exposing "seed once, unless explicitly set".
  - [x] Task 5.2. Wire it into the single-sensor, combined and generator-based calibrators; stop nulling explicit
    user values in `reset()` (track `explicit` vs `seeded`).
  - [x] Task 5.3. Update the builders so `is*GroundTruthInitialBias = true` without a value throws a clear
    `IllegalStateException` instead of using `0.0`.
  - [x] Task 5.4. Update the stale KDoc (`StaticIntervalAccelerometerCalibrator.kt:~392-405` and equivalents).
  - [x] Task 5.5. Tests: seeded value equals reported bias; calibrated sensor type seeds 0; explicit value survives
    `start()`; ground-truth flag without a value is rejected.
- [x] Task 6. Confirm the raw-input decision _(android)_
    Raw tests added to Gyroscope (accelerometer path), Magnetometer (accelerometer path), AccelerometerAndGyroscope (accelerometer, gyroscope) and AccelerometerGyroscopeAndMagnetometer (accelerometer, gyroscope, magnetometer) processor tests; Accelerometer, Gyroscope and Magnetometer processors already had them from #11.
  - [x] Task 6.1. Add a test per generator processor asserting it receives raw values (reported bias not subtracted),
    guarding the #11 decision against regression.

### Group 3: solve off the callback thread. Parallelizable: yes (single task)

- [x] Task 7. Run the robust solve on a background executor _(android)_
  - [x] Task 7.1. Add an injectable `solveExecutor: Executor` (default single-thread, daemon) and `callbackHandler`
    (main looper) to the base class; `internalCalibrate()` runs on the executor, ready/completed/error/stopped listeners
    are posted to the handler. Shutdown the executor on `stop()` only when idle.
  - [x] Task 7.2. Guard against double solve and against `start()` while a solve is running; define `stop()` during a
    solve (result discarded, no completed callback).
  - [x] Task 7.3. Tests with a direct executor (deterministic) and one with a real executor asserting the listener
    thread; update existing tests that assumed synchronous completion.
  - Done: new `CalibrationSolveDispatcher` (executor, handler, cancel, idle shutdown) used by both bases; `internalCalibrate()` is now solve-only and the base `solve()` posts started/completed/error to the handler; `calibrate()` returns true once solving is started. Tests: `CalibrationSolveDispatcherTest`, `CalibratorSolveExecutionTest`, existing calibrator tests inject a direct executor. Coverage 98 to 100% on touched classes; full `:lib:testDebugUnitTest` and `lintDebug` pass.

### Group 4: simulation tests. Parallelizable: Task 8 first, then Tasks 9 to 12 are parallel (separate new test files)

- [x] Task 8. Calibration scenario support in the simulation fixture _(android)_ — `StaticIntervalSimulator` + `CalibrationSimulationRunner` in `lib/src/test/.../simulation`, tests `StaticIntervalSimulatorTest` (11) and `CalibrationSimulationRunnerTest` (8) pass; test-only code (no main coverage target; no detekt/ktlint wired); documented in `simulation-tests.adoc`.
  - [x] Task 8.1. Add `StaticIntervalSimulator` in `lib/src/test/.../simulation`: a sequence of static poses (6+
    orientations), with gyroscope-integrated dynamic periods between them, through `ImuErrorModel` (bias, scale,
    cross-coupling, noise), emitting timed ENU samples at 50/200/500 Hz.
  - [x] Task 8.2. Helper that drives a calibrator's generator processors/interval detector with those samples and
    returns the calibrator result plus truth; add its own unit test.
- [x] Task 9. Assess gyroscope/accelerometer pairing (item 8) _(android)_
  - [x] Task 9.1. Run the gyroscope calibration with and without interpolating the gyroscope sample at the accelerometer
    timestamp at 50 and 500 Hz; record the error difference. If it is below the reported covariance, document and
    close; otherwise implement interpolation in `GyroscopeMeasurementGeneratorProcessor` (and the combined processors).
    - Measured: stale pairing changes bias by <= 5.3e-6 rad/s vs sigma ~1.6e-4 (30x below) at 50 and 500 Hz; no
      interpolation needed. `GyroscopePairingSimulationTest` + note in `simulation-tests.adoc`.
- [x] Task 10. Accelerometer calibrator recovers bias/scale/cross-coupling _(android)_ — tests in StaticIntervalAccelerometerCalibratorSimulationTest (test-only task; 4 pass, 1 `@Ignore`d: single-sensor reported bias sigma not consistent with real error); targeted run only.
  - [x] Task 10.1. `StaticIntervalAccelerometerCalibratorSimulationTest`: estimate within `k` sigma of the reported
    covariance (or documented tolerance) at three rates; also the single-sensor variant, with the known weak result
    recorded as `@Ignore`d if it fails.
- [x] Task 11. Magnetometer calibrator recovers hard iron and soft iron _(android)_
  - [x] Task 11.1. `StaticIntervalMagnetometerCalibratorSimulationTest` with a constant world field and injected hard
    iron; same tolerance rule; single-sensor variant likewise. 7 tests pass (no @Ignore): hard iron within max(5 sigma, 1e-7 T);
    M within 0.01 when the field norm equals the WMM norm; otherwise I+M is recovered only up to the global scale
    true/reference norm (inherent norm-reference ambiguity, not a defect). Group validation pending (coverage/lint not run).
- [x] Task 12. Gyroscope and combined calibrators recover bias, scale and G-dependent biases _(android)_ — 3 simulation test classes (17 tests, all passing at 50/200/500 Hz), no @Ignore needed; ImuErrorModel has no g-dependent bias so only estimation of it is exercised; gyroscope-only needs accelerometer bias/Ma as inputs, simulator uses 9.80665 so tests use a 45.5 deg sea-level location; antisymmetric cross-coupling is unobservable so M is compared on its symmetric part.
  - [x] Task 12.1. `StaticIntervalGyroscopeCalibratorSimulationTest`, `...AccelerometerAndGyroscopeSimulationTest`,
    `...AccelerometerGyroscopeAndMagnetometerSimulationTest`; failures that expose real defects are recorded as `@Ignore`d
    tests asserting the correct behaviour and noted in the PR.

### Group 5: documentation. Parallelizable: yes

- [x] Task 13. Update docs and KDoc _(untagged)_ — calibration.adoc and CLAUDE.md updated, docs build passes; KDoc already updated in Tasks 1-7.
  - [x] Task 13.1. Correct `docs/modules/ROOT/pages/calibration.adoc`: lifecycle step 3 (`calibrate()` when ready), the
    solve thread and listener dispatch, initial-bias seeding, error reasons, and the simulation results.
  - [x] Task 13.2. Update the "Calibration" bullet under "Known state" in `CLAUDE.md` once the above lands.
  - [x] Task 13.3. Run `/iru-update-docs`.
- [x] Task 14. Final gates _(android)_
  - [x] Task 14.1. `:lib:compileDebugKotlin :app:compileDebugKotlin`, the full `:lib:testDebugUnitTest` and `:lib:lintDebug`
    via `iru-gate-runner`; license header and KDoc audit on touched files.
