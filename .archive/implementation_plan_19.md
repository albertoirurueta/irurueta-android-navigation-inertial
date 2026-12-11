# Implementation plan: apply calibration results to measurements and measure whether they help

## Task summary

Issue #19 asks to connect calibration to the estimators (today `collectors`, `processors` and `estimators` import
nothing from `calibration`, and the only compensation is the bias Android reports) and then to decide with data whether
calibration is worth keeping for phone sensors (goal 3 in `CLAUDE.md`).

The plan delivers the link and the means to measure; it cannot produce the device numbers, which need a person with
phones.

Choices made (open to challenge in review):
- **Corrector at processor level, set through setters (user decision).** A `MeasurementCorrector` is set on each
  processor/estimator through a property setter (API design rule: setters, not constructor overloads) and replaces the
  `nedMeasurement.toTriad(...)` call at each call site. No per-sample allocation: the corrector keeps its parameters and
  the 3x3 inverses as primitives and writes into the caller's reusable triads.
- **Frame.** Calibrators report NED values and the processors already hold NED measurements at the `toTriad()` call
  sites, so the corrector acts on the NED *raw* triad: `corrected = M⁻¹·(raw − bias)` (gyroscope also subtracts
  `Gg·f`, f = corrected specific force). With a corrector set, the Android-reported bias is NOT subtracted any more (it
  is only the calibrators' initial guess, `uncalibrated = calibrated + bias`); without one behaviour is unchanged.
- **Units.** Magnetometer hard iron from the calibrators is in tesla while Android values are microtesla: the model
  stores SI units and the corrector converts once (task 2/4), covered by a unit test.
- **Calibration model** `CalibrationResult`: immutable, per sensor optional (accelerometer, gyroscope, magnetometer
  blocks), timestamp, optional temperature, optional noise profile; saved/restored as a flat key-value text
  (`java.util.Properties` format) so it needs no Android classes and runs in JVM tests.
- **Noise.** `SensorNoiseProfile` (accelerometer/gyroscope/magnetometer standard deviations and PSDs) is built from the
  `calibration/noise` estimators and converts through the existing `fromNoise`/`fromNoiseEstimators` factories to Kalman
  attitude parameters, `PoseFilterSettings` and `StationarityDetectorSettings`; estimators apply it when a
  `CalibrationResult` carrying noise is set and the corresponding settings were not given explicitly.
- **Experiment (user decision: build harness, defer data).** The plan builds (a) a JVM simulation comparison with and
  without calibration (evidence that the link works, not device evidence) and (b) a sample-app experiment screen that
  runs the variants live and exports the metrics, plus the results table in the docs with the simulation column filled
  and the device columns marked "not measured" (as #17 did for its device figures). Removing calibrators that show no
  measurable gain is NOT in this plan: it needs the device numbers and becomes a follow-up issue once they are recorded.
  Acceptance criteria 2 and 3 are therefore only partly met by this change (see the coverage table).
- Not planned: `RandomWalkEstimator`/`KalmanDriftEstimator` integration (the issue only mentions them as context; not
  verified locally), temperature compensation (no IMU temperature source on Android; the harness records battery
  temperature as a warm-device proxy only).

Source: GitHub issue #19
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "An estimator can be constructed with a calibration result and uses it." | Task 1, Task 2, Task 4, Task 5, Task 6, Task 7, Task 8 |
| 2 | "A documented table of measured results states, per sensor, whether calibration improves attitude and 6DoF on phone hardware." (simulation column filled; device columns are slots until a person measures them) | Task 9, Task 10, Task 11 |
| 3 | "The calibration API that remains is the part shown to help." (no removal now; decision rule documented, removal deferred to a follow-up issue once device data exists) | Task 11 |
| 4 | derived: measured noise levels reach the Kalman filters and the stationarity detector without manual copying | Task 3, Task 4, Task 7, Task 8 |
| 5 | derived: with a corrector set the processors apply `M⁻¹·(raw − bias)` (and the gyroscope G-dependent term) correctly in NED and SI units, and without one they behave as before | Task 2, Task 5, Task 6 |
| 6 | derived: a calibration result can be saved and restored losslessly | Task 1 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`L`) unless stated.

- `L/calibration/*Calibrator.kt`: `StaticIntervalAccelerometerCalibrator`, `...GyroscopeCalibrator`,
  `...MagnetometerCalibrator`, `...AccelerometerAndGyroscopeCalibrator`,
  `...AccelerometerGyroscopeAndMagnetometerCalibrator` and the two `SingleSensor...` variants. Results are exposed only
  as nullable properties: `estimatedAccelerometerBiasX/Y/Z`, `estimatedAccelerometerMa` and `Sx..Mzy`,
  `estimatedAccelerometerCovariance`, `estimatedGyroscopeMg`/Gg equivalents, `estimatedMagnetometerHardIronX/Y/Z`,
  `estimatedMagnetometerMm`. Nothing stores them. Values are NED.
- `L/calibration/noise/*Estimator.kt`: `AccelerometerNoiseEstimator`, `GyroscopeNoiseEstimator`,
  `MagnetometerNoiseEstimator` (`rootPsdX/Y/Z`, `averageNoisePsd`, `noiseRootPsdNorm` in `AccumulatedTriadEstimator`).
- Existing manual noise link: `PoseFilterSettings.fromNoiseEstimators(...)`, `StationarityDetectorSettings.fromNoise/
  fromEstimators(...)`; Kalman noise values are constructor `val`s of `KalmanAbsoluteAttitudeEstimator`
  (`gyroscopeNoisePsd`, `accelerometerNoiseStandardDeviation`, `magnetometerNoiseStandardDeviation`, bias PSDs).
- Measurement conversion: `L/collectors/measurements/{Accelerometer,Gyroscope,Magnetometer}SensorMeasurement.kt` have
  `toTriad()` (subtracts Android bias) and `toRawTriad()`; converters in `L/collectors/converters/*TriadConverter.kt`.
- Call sites of `toTriad(...)` on NED measurements: `L/processors/attitude/ComplementaryAttitudeProcessor.kt`
  (299, 318, 338, 365, 419, 434), `KalmanAbsoluteAttitudeProcessor.kt` (1759, 1776, 1793),
  `BaseGeomagneticAttitudeProcessor.kt` (412), `BaseRelativeGyroscopeAttitudeProcessor.kt` (100),
  `AccelerometerGravityProcessor.kt` (112), `GravityProcessor.kt` (63), `L/processors/pose/LocalPoseProcessor.kt` (1047
  and the gyroscope path in `processSample`); `StationarityDetector.process(...)` takes triads.
- Estimators wiring collector to processor: `L/estimators/attitude/{Complementary,KalmanAbsolute,Geomagnetic,Leveling,
  RelativeGyroscope}...Estimator.kt` and `L/estimators/pose/LocalPoseEstimator.kt` (constructor takes sensor types,
  `PoseFilterSettings`, `StationarityDetectorSettings`; processing under `lock` on the collector thread).
- Test fixture: `lib/src/test/.../simulation` (`ImuErrorModel` with `TYPICAL_PHONE`, `Trajectories`,
  `SensorStreamSimulator`, `AttitudeRunner`, `CalibrationSimulationRunner`, `Metrics`).
- Docs: `docs/modules/ROOT/pages/calibration.adoc`, `pose-estimators.adoc` (line ~486 states no calibration is applied
  beyond Android's bias), `attitude-estimators.adoc`, `stationarity-zero-updates.adoc`, `simulation-tests.adoc`; UI pages
  under `docs/modules/ROOT/pages/ui`. `.ui-quality.yml`: accessibility report, ltr/rtl, light/dark.
- Sample app `app/` (Jetpack Compose): no calibration screen; follow the structure of the existing screens (read them
  first; the Compose navigation graph and UI-test conventions are not recorded here).
- Precedent: `.archive/implementation_plan_18.md` (calibrator fixes) and `_17.md` (pose filter, device-figure slot).

User interface (task 10): `CalibrationExperimentScreen` (new) › region "Calibrate" (start/stop one calibrator, status
text, save/restore result; in: calibrator state; out: save/restore events) › region "Experiment" (run for N seconds at
rest, run a move; in: metrics per variant, running flag; out: start/stop/export events) › component
`VariantMetricsRow` (new, in: variant name, attitude drift, position drift; states default/running/empty/error).

## Implementation steps

### Group 1 — New independent value classes. Parallelizable: yes

- [x] Task 1. Calibration-result model with save/restore _(android)_ — CalibrationResultTest 11 tests, 95% line / 100% branch; no new Lint issues (Detekt/ktlint not wired)..
  - [x] Task 1.1. Create `L/calibration/CalibrationResult.kt`: immutable data classes `AccelerometerCalibration`
        (bias xyz m/s², `ma` 9 values row-major), `GyroscopeCalibration` (bias xyz rad/s, `mg` 9, `gg` 9),
        `MagnetometerCalibration` (hard iron xyz tesla, `mm` 9), and `CalibrationResult(accelerometer?, gyroscope?,
        magnetometer?, timestampMillis, temperatureCelsius?, noise?)`; defaults via Kotlin default arguments, validation
        (finite values, 9-element matrices), NED and SI units in KDoc.
  - [x] Task 1.2. `toProperties()/fromProperties()` (and `save(OutputStream)/load(InputStream)`) using the flat
        `java.util.Properties` format with a `version` key; unknown/missing blocks restore as `null`.
  - [x] Task 1.3. `CalibrationResultTest`: round trip is lossless (doubles via `toString`), partial results, invalid
        input rejected, version mismatch.
- [x] Task 2. `MeasurementCorrector` _(android)_ — MeasurementCorrectorTest 8 tests, 100% line / 69% branch; no new Lint issues (Detekt/ktlint not wired).
  - [x] Task 2.1. Create `L/processors/correction/MeasurementCorrector.kt` (no import from `calibration`): holds bias
        vectors, `Ma`, `Mg`, `Gg`, hard iron, `Mm` as primitive doubles plus precomputed closed-form 3x3 inverses
        (reject singular matrices), identity/zero by default per sensor.
  - [x] Task 2.2. Methods writing into caller triads, no allocation:
        `correctAcceleration(raw: AccelerationTriad, result)`,
        `correctAngularSpeed(raw: AngularSpeedTriad, specificForce: AccelerationTriad, result)`
        (`ω = Mg⁻¹(ω_raw − b_g − Gg·f)`), `correctMagneticFlux(raw: MagneticFluxDensityTriad, result)`
        (`Mm⁻¹(m_raw − hardIron)`), all in NED and SI units, with the unit of the input triad respected (Android
        magnetometer microtesla vs tesla hard iron).
  - [x] Task 2.3. `MeasurementCorrectorTest`: identity corrector leaves raw values unchanged, known bias/matrix/G cases
        against hand-computed values, singular matrix rejected, microtesla vs tesla conversion, no allocation per call
        (reuse of result instances).
- [x] Task 3. `SensorNoiseProfile` _(android)_ — SensorNoiseProfileTest 9 tests, 100% line / 100% branch; no new Lint issues (Detekt/ktlint not wired).
  - [x] Task 3.1. Create `L/calibration/noise/SensorNoiseProfile.kt`: standard deviations per sample and PSDs for
        accelerometer, gyroscope, magnetometer (all optional), `fromEstimators(accelerometer?, gyroscope?, magnetometer?)`
        reading `rootPsdX/Y/Z` / `averageNoisePsd` and ignoring estimators that did not finish.
  - [x] Task 3.2. Conversions reusing the existing factories: `toPoseFilterSettings(base)`
        (`PoseFilterSettings.fromNoise...`), `toStationarityDetectorSettings(base)`
        (`StationarityDetectorSettings.fromNoise`), `toKalmanNoiseParameters()` (data class of
        `gyroscopeNoisePsd`, `accelerometerNoiseStandardDeviation`, `magnetometerNoiseStandardDeviation`, falling back to
        the processor defaults for missing values). Check the unit convention of each (PSD vs per-sample) in the target
        KDoc before converting.
  - [x] Task 3.3. `SensorNoiseProfileTest` including missing/invalid values falling back to defaults. — implemented, tests added; group validation pending

### Group 2 — Join model, corrector and noise. Parallelizable: yes (single task)

- [x] Task 4. Connect results to the corrector _(android)_ — CalibrationResult.kt (toMeasurementCorrector + 5 calibrator factories, I+Ma convention), tests in CalibrationResultCalibratorsTest (6 tests); CalibrationResult 95% line / 82% branch (class+companion), no new Lint issues (Detekt/ktlint not wired); full :lib suite 7,847 tests green.
  - [x] Task 4.1. In `CalibrationResult.kt` (or a sibling `CalibrationResults.kt`) add `toMeasurementCorrector()` and
        factories from each calibrator family (`fromAccelerometerCalibrator`, `fromGyroscopeCalibrator`,
        `fromMagnetometerCalibrator`, `fromAccelerometerAndGyroscopeCalibrator`,
        `fromAccelerometerGyroscopeAndMagnetometerCalibrator`) that return `null` for a calibrator that has not solved and
        read the estimated properties (bias, `Ma`/`Mg`/`Gg`/`Mm`, hard iron) in NED SI units.
  - [x] Task 4.2. Tests with a calibrator solved from the simulation fixture
        (`CalibrationSimulationRunner`, `TYPICAL_PHONE`): the corrector built from the result removes the injected
        bias/scale errors from a raw sample within the reported tolerance.
  - [x] Task 4.3. Run the touched tests through the `iru-gate-runner` agent
        (`iru-android-test` with selectors `*CalibrationResult*`, `*MeasurementCorrector*`, `*SensorNoiseProfile*`).

### Group 3 — Apply the corrector in the processors. Parallelizable: yes (different files)

- [x] Task 5. Attitude processors _(android)_ — AccelerometerGravity, Complementary, KalmanAbsolute, BaseGeomagnetic, BaseRelativeGyroscope processors + AttitudeProcessorsMeasurementCorrectorTest (14 tests); unit line coverage 96.7-100%, no new Lint issues
  - [x] Task 5.1. Add `@Volatile var measurementCorrector: MeasurementCorrector? = null` (documented) to — implemented in ComplementaryAttitudeProcessor, KalmanAbsoluteAttitudeProcessor, BaseGeomagneticAttitudeProcessor, BaseRelativeGyroscopeAttitudeProcessor, AccelerometerGravityProcessor
        `ComplementaryAttitudeProcessor`, `KalmanAbsoluteAttitudeProcessor`, `BaseGeomagneticAttitudeProcessor`,
        `BaseRelativeGyroscopeAttitudeProcessor`, `AccelerometerGravityProcessor`; at each `toTriad(...)` call site use
        `toRawTriad` + corrector when set (gyroscope with the corrected specific force of the same sample), else the
        existing path. Reuse private triads: no per-sample allocation.
  - [x] Task 5.2. Tests per processor: with a corrector built from known errors, a simulated stream — AttitudeProcessorsMeasurementCorrectorTest added
        (`AttitudeRunner`, `ImuErrorModel` with the same errors) gives an attitude error smaller than with Android-bias-only
        compensation; with no corrector the output is bit-identical to before (existing tests unchanged).
- [x] Task 6. Pose processor and stationarity detector _(android)_ — LocalPoseProcessor.kt, LocalPoseProcessorMeasurementCorrectorTest.kt (8 tests); scoped *LocalPoseProcessor*/*scenarios* green; coverage 100% line, no new Lint issues.
  - [x] Task 6.1. `L/processors/pose/LocalPoseProcessor.kt`: same `measurementCorrector` property; replace
        `nedMeasurement.toTriad(specificForce)` (and the gyroscope read in `processSample`) with the corrected triads, so
        the stationarity detector and the Kalman filter also see corrected data. Document the interaction with the filter's
        accelerometer-bias state (the estimated bias is the residual after the calibration).
  - [x] Task 6.2. Tests: simulated rest and 0.5 m move with `TYPICAL_PHONE` errors; with the exact corrector the 10 s
        unfiltered drift is lower than with Android bias only; no corrector keeps all current scenario results. Add an
        `@Ignore`d test only if a known limit is found, per `CLAUDE.md`.
  - [x] Task 6.3. Run tests through `iru-gate-runner` (`*ComplementaryAttitudeProcessor*`, `*KalmanAbsoluteAttitudeProcessor*`,
        `*LocalPoseProcessor*`, `*GeomagneticAttitudeProcessor*`, `*RelativeGyroscope*`, `*scenarios*`).

### Group 4 — Expose it in the estimators. Parallelizable: yes (different files)

- [x] Task 7. Attitude estimators _(android)_ — AttitudeEstimatorsCalibrationTest (8 tests); unit line coverage 98.4-100% across the five estimator classes, no new Lint issues (Detekt/ktlint not wired). Deviation: these estimators have no lock, the setter applies immediately (volatile corrector), not rejected while running.
  - [x] Task 7.1. In `ComplementaryAttitudeEstimator`, `KalmanAbsoluteAttitudeEstimator`, `GeomagneticAttitudeEstimator`,
        `LevelingEstimator`/`BaseLevelingEstimator`, `RelativeGyroscopeAttitudeEstimator` add
        `var calibration: CalibrationResult?` (setter under the estimator's existing lock; rejected while running or
        applied on next `start()`, as the estimator already does for tunables) that sets the processors' corrector and,
        for `KalmanAbsoluteAttitudeEstimator`, applies the noise profile through a companion factory
        `fromCalibration(context, calibration, ...)` because its noise values are constructor `val`s.
  - [x] Task 7.2. Tests with a fake collector: setting a result changes the processor corrector, null restores old
        behaviour, Kalman noise values come from the profile when not given explicitly and the explicit ones win.
- [x] Task 8. `LocalPoseEstimator` _(android)_ — implemented in LocalPoseEstimator.kt and LocalPoseEstimatorTest.kt (9 new tests); 99.6% line / 94.4% branch, no new Lint issues; setter rejected while running; also sets correctors on the estimator's attitude processors; full :lib suite 7,886 tests green.
  - [x] Task 8.1. Add `var calibration: CalibrationResult?` with the same semantics; sets the pose processor's corrector
        and, when `poseFilterSettings`/`stationarityDetectorSettings` were left at defaults and the result carries a noise
        profile, derives them from it (explicit settings win).
  - [x] Task 8.2. Tests: an estimator with a calibration result uses it (corrected sample reaches the processor),
        derived settings equal `toPoseFilterSettings`/`toStationarityDetectorSettings`, explicit settings win.
  - [x] Task 8.3. Run tests through `iru-gate-runner` (`*Estimator*Test`). — `*LocalPoseEstimator*` run, 49 tests, 0 failures

### Group 5 — Measure. Parallelizable: yes (lib tests vs app module)

- [x] Task 9. Simulation comparison with and without calibration _(android)_ — CalibrationBenefitRunner + CalibrationBenefitSimulationTest (8 tests, 1 @Ignore'd: calibrated attitude at rest does not reach the oracle, 0.7-0.8 deg residual); test-only code so no coverage target; full suite green (lib 7,894 tests, 8 skipped); numbers in the test KDoc.
  - [x] Task 9.1. Create `lib/src/test/.../simulation/CalibrationBenefitRunner.kt`: for a trajectory and error model, run
        attitude (complementary, Kalman) and 6DoF (`LocalPoseEstimator` pipeline) with (a) Android-bias-only, (b) the
        corrector from a calibration solved on a simulated static-interval session, (c) the exact (oracle) corrector, and
        report attitude drift over 300 s at rest, error after a known rotation, 6DoF drift over 60 s at rest and error
        after 0.5 m move and stop, using `Metrics`.
  - [x] Task 9.2. `CalibrationBenefitSimulationTest` at 50/200/500 Hz: asserts the oracle never degrades results and that
        (b) improves the 6DoF accelerometer-bias-dominated cases; records the numbers in the test KDoc/doc table (task 11)
        and any case where calibration does not help as an `@Ignore`d test asserting the correct behaviour.
- [x] Task 10. Device experiment screen in the sample app _(android)_ — implemented, 200 app tests pass (0 failures); no new Lint issues (Detekt/ktlint not wired); app coverage not wired (no Kover/enableUnitTestCoverage on :app), so unmeasured; KDoc audited, dokkaGenerate OK. UI: 96 captures (VariantMetricsRow 48, CalibrationExperimentScreen 48), accessibility report level - 0 violations (own semantics check); device stage unverified (not run).
  - [x] Task 10.1. `app/.../CalibrationExperimentScreen.kt` and its view model, following the existing screens' structure:
        run one calibrator and save/restore its `CalibrationResult` (file in app storage), run the experiment variants at
        rest (attitude 300 s, 6DoF 60 s) and a 0.5 m move-and-stop, comparing Android calibrated sensor types, the
        uncalibrated types with Android bias, and the library calibration; show metrics per variant
        (`VariantMetricsRow`) and export them as text/JSON through the share sheet together with device model, Android
        version, timestamp and battery temperature (warm-device proxy).
  - [x] Task 10.2. Pure `ExperimentMetrics` class in the app (drift, error after rotation, position error) with unit
        tests; the screen only renders it.
  - [x] Task 10.3. UI tests for the screen and `VariantMetricsRow` over every state (default, running, empty, error),
        minimal/typical/many variants, ltr/rtl × light/dark, screenshots under `.ui-screenshots/`, and the accessibility
        check at the `report` level of `.ui-quality.yml` (content descriptions, touch targets). Add the screen to the
        navigation graph.
  - [x] Task 10.4. `./gradlew :app:compileDebugKotlin` and the app's unit tests through `iru-gate-runner`.

### Group 6 — Documentation. Parallelizable: no — task 12 needs the screenshots produced by task 10 and the page written in task 11

- [x] Task 11. Antora and KDoc documentation — calibration-application.adoc and calibration-experiment.adoc added and in nav; calibration, pose-estimators, attitude-estimators, stationarity-zero-updates, architecture and CLAUDE.md updated; KDoc audit clean, dokkaGenerate OK; device columns marked not measured
  - [x] Task 11.1. New page `docs/modules/ROOT/pages/calibration-application.adoc`: equations
        (`corrected = M⁻¹(raw − b − G·f)`, Groves §4.4), frames/units, data flow diagram (Mermaid), the replacement of
        Android's bias, the noise profile, parameters, assumptions and limits (temperature drift not modelled, antisymmetric
        cross-coupling unobservable, magnetometer soft iron only up to scale), and references; register it in the nav.
  - [x] Task 11.2. New page `calibration-experiment.adoc`: protocol (devices, durations, warm repeatability), the results
        table per sensor and per metric with the simulation column filled from task 9 and device columns marked
        "not measured" (slot, as in `stationarity-zero-updates.adoc`), and the decision rule for removing calibrators
        (single-sensor variants and duplicated combined calibrators are removed if no measurable gain on at least two
        devices) with the removal deferred to a follow-up issue.
  - [x] Task 11.3. Update `calibration.adoc`, `pose-estimators.adoc` (line ~486 and the "calibrated sensors" advice),
        `attitude-estimators.adoc`, `stationarity-zero-updates.adoc`, `architecture.adoc` and the "Calibration" and
        "Device" paragraphs of the "Known state" section in `CLAUDE.md`; complete KDoc on every new public class and
        property (iru-android-dokka over the changed files).
- [x] Task 12. — UI pages (CalibrationExperimentScreen, VariantMetricsRow, index, navigation, nav) with 17 screenshots; docs built OK (Antora 3.2.2, Pagefind, nav check, 10 Mermaid diagrams pass); Run `/iru-update-docs` to refresh the User interface pages (navigation flow, one page for
      `CalibrationExperimentScreen` and `VariantMetricsRow`) from the UI-test screenshots, and build the docs with
      `/iru-build-docs`.
