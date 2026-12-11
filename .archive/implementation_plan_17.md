# Implementation plan: bound 6DoF drift with an error-state Kalman filter and zero-velocity updates

## Task summary

Free integration of phone IMU data gives 1–3 s of plausible motion before metres of drift. `LocalPoseProcessor`
(from #16) is a pure strapdown mechanisation with no covariance, no bias states and a crude ZUPT that multiplies
velocity by `(1 - score)` on every sample with no `dt` normalisation. This plan adds a 15-state error-state Kalman
filter around that mechanisation, one stationarity detector whose thresholds come from measured sensor noise, and
zero-velocity updates as Kalman measurements. The five old ZUPT variants are removed. Everything is proven on the
ground-truth simulation fixture with injected bias and noise.

Decisions:

- **The filter is implemented in this library** (owner decision, 2026-12-03). The plan does not depend on pending
  changes in irurueta-navigation-inertial. Upstream has a loosely coupled ECEF filter that lacks the velocity-only
  zero-velocity update and the zero-angular-rate update (albertoirurueta/irurueta-navigation-inertial#61). Replacing
  the local filter with the upstream one later is tracked in #35.
- **Error-state, closed loop, local tangent frame.** The nominal state (velocity, position, injected attitude)
  stays in `LocalPoseProcessor` as built in #16. The filter carries the errors in Groves' order (eq. 15.29):
  `δψ, δv, δp, b_a, b_g`, with `δp` Cartesian in the local NED frame. After each measurement update the errors are
  fed back into the nominal state and biases and the error state returns to zero.
- **System model** (Groves eq. 14.73, the consumer-grade approximation without Earth-rate and transport-rate
  terms, written for a Cartesian local frame):
  `δψ' = C_b^n b_g`, `δv' = -[(C_b^n f_b)∧] δψ + C_b^n b_a`, `δp' = δv`, biases constant plus noise. The
  gravity-gradient block `F23'` (about 3e-6 s⁻²) is neglected and documented. Signs follow Groves' convention
  (error = estimate − truth), so corrections are subtracted: `v ← v − δv`, `C ← (I − [δψ∧]) C`, `b ← b + δb`.
  Groves Appendix I.2, which covers the Cartesian local-frame variant, is on the book's CD and was not available;
  the Cartesian position block is the direct analogue of the ECEF one (eq. 14.50).
- **Discrete model.** `Phi = I + F τ` (eq. 14.72) and `Q = diag(S_rg, S_ra, 0, S_bad, S_bgd) τ` (eq. 14.82), valid
  for `τ ≤ 0.2 s`; the filter propagates on every sample (2–20 ms). Covariance propagation
  `P = Phi (P + Q/2) Phi^T + Q/2` (eq. 3.46). Update in Joseph form.
- **Plain arrays, no allocation per sample.** 15×15 covariance in preallocated `DoubleArray`s; the 3×3 innovation
  covariance is inverted in closed form.
- **Attitude stays injected** per sample, as in #16. The filter's `δψ` corrects the injected attitude inside the
  processor. The attitude filters in `processors/attitude` are not modified.
- **Zero-velocity update** (Groves eq. 15.31, 15.33): innovation `δz = −v̂`, `H = (0 −I 0 0 0)`. The measurement
  noise is tied to the detector (§15.3.2: it must reflect the residual motion the detector allows) and grows as
  confidence drops. Updates repeat during a long rest (§15.3.1).
- **Zero position-displacement update** (eq. 15.26, 15.30, `H = (0 0 −I 0 0)`): §15.3.2 suggests it instead of ZVUs
  for extended stationary periods. It is evaluated in Task 10 and kept only if it measurably helps the 60 s rest.
  **Kept in Task 10**, off by default (see its notes).
- **Zero-angular-rate update** (eq. 15.35, 15.36): innovation `−ω̂_b`, `H = (0 0 0 0 −I)`. Implemented, off by
  default; when enabled it needs a longer stationary time and a rotation test (§15.3.3). **Removed in Task 10** (see its
  notes): it brought no measurable gain with the only attitude source it is valid for.
- **Detector** (§15.3.1): `| mean|f| − g |` under a threshold over a moving window of about 0.5 s, plus
  accelerometer variance and gyroscope mean and variance, with hysteresis. Thresholds are multiples of measured
  noise from `calibration/noise`, with documented defaults when nothing was measured.
- **Noise inputs** (eq. 14.83, 14.84): `S = σ² τ_i` from the noise estimators of `calibration/noise`; bias
  variation PSDs from documented consumer-grade defaults.
- **Heading.** §15.3.2: heading error and yaw gyroscope bias are weakly observable from ZVUs. No test asserts
  their convergence and the documentation says so.
- **Breaking change.** `ZuptSettings`, `ZuptProcessorType`, `ZuptProcessorBuilder` and the five processors are
  removed; `LocalPoseEstimator.zuptSettings` is replaced. Recorded in `CHANGELOG.md`.
- **Device figures are manual** (Task 12): nothing here can record on a phone.

Source: GitHub issue #17
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Simulation with consumer-grade errors (bias 0.05 m/s², 0.5°/s gyro bias, realistic noise): phone resting on a table for 60 s drifts less than 5 cm." | Task 2, Task 4, Task 8.1 |
| 2 | "Hand-held, move 0.5 m and stop: position settles and does not run away within 30 s." | Task 1, Task 4, Task 8.2 |
| 3 | "Measured drift figures on a real device are recorded in the documentation, so the limits are stated honestly." | Task 9, Task 11, Task 12 |
| 4 | derived: simulation drift figures with and without the filter are recorded in the documentation | Task 8.3, Task 11 |
| 5 | derived: unused zero-velocity variants are removed with no remaining references | Task 6 |

## Current code state

Paths under `lib/src/main/java/com/irurueta/android/navigation/inertial` unless stated otherwise. The line numbers in
the issue are stale: #16 deleted `BaseLocalPoseProcessor` and the ECEF and relative families.

- `processors/pose/LocalPoseProcessor.kt` (734 lines): `process(attitude, accelerometer, timestamp, zuptScore)`
  integrates `a_n = C_b^n f_b + [0, 0, g]` with the trapezoidal rule, then `v = (1 - zuptScore) v` (about line 487).
  Outputs `getVelocity`, `getNedDisplacement`, `getNedFrame`, `getEcefFrame`. No covariance, no bias.
- `estimators/pose/LocalPoseEstimator.kt` (663 lines): builds a `ZuptProcessor` per attitude source with
  `ZuptProcessorBuilder(zuptSettings)` (`rotationVectorZuptProcessor`, `fusedZuptProcessor`), computes a score per
  synced sample and passes it to `processPose`. Attitude sources: `ROTATION_VECTOR`, `COMPLEMENTARY`, `KALMAN`.
  Both synced measurement types carry the gyroscope.
- `processors/pose/zupt/`: `ZuptProcessor` (window setter updates only the accelerometer window, no `reset()`),
  `ThresholdZuptProcessor`, `NoneZuptProcessor`, `NonAdaptiveZuptProcessor`, `AdaptiveZuptProcessor`,
  `SoftZuptProcessor`, `AverageAndVarianceSensorMeasurementProcessor`, `ZuptSettings` (`location` never set by the
  estimator), `ZuptProcessorBuilder`, `ZuptProcessorType`.
- `processors/attitude/kalman/`: attitude-only error-state filter from #15; a source of conventions, not extended.
- `calibration/noise/`: `AccelerometerNoiseEstimator`, `GyroscopeNoiseEstimator`, `GravityNormEstimator` and the
  matching processors supply noise inputs.
- Usages of Zupt: `LocalPoseEstimator`, `LocalPoseProcessorTest`, `LocalPoseEstimatorTest`, the per-variant tests
  and `app/.../LocalPoseEstimatorActivity.kt`.
- Tests: `lib/src/test/.../simulation` (`Trajectories`, `SensorStreamSimulator`, `ImuErrorModel`, `AttitudeRunner`,
  `Metrics`, `RecordingReader/Writer/Replay`) and `simulation/scenarios` (`PoseScenariosTest`,
  `KnownBugScenariosTest`, `DeviceRecordingReplayTest`).
- Docs: `docs/modules/ROOT/pages/zupt.adoc`, `pose-estimators.adoc`, `calibration.adoc`, `simulation-tests.adoc`.
- Stack: Kotlin Android library (`lib/`) with a Compose sample (`app/`), Gradle Kotlin DSL, JUnit 4 + Robolectric.
  Member ordering and documentation rules from `CLAUDE.md` apply to every file created or edited.
- Precedent plans: `.archive/implementation_plan_16.md` (pose pipeline), `.archive/implementation_plan_15.md`.

Groves pages read for this plan (book page numbers): 587–592 (eq. 14.63–14.73, 14.80–14.84) and 637–641
(eq. 15.26–15.36).

## Implementation steps

Test runs inside each task go through the `iru-gate-runner` agent with `iru-android-test` and a narrow selector,
for example `Agent({description: "Run StationarityDetectorTest", subagent_type: "iru-gate-runner", prompt:
"Invoke Skill({skill: \"iru-android-test\", args: \"*.StationarityDetectorTest\"}) and report the summary"})`.

### Group 1 — independent building blocks (Parallelizable: yes, three new classes with separate files and tests)

- [x] Task 1. Stationarity detector _(android)_ — `StationarityDetector.kt`, `StationarityDetectorSettings.kt`; tests in `StationarityDetectorTest` (21, 1 `@Ignore`d known limit: a 0.5 m move spread over 4 s is reported stationary) and `StationarityDetectorSettingsTest` (7); 100% unit-test line and branch coverage on both classes; no new Lint issues (Detekt/Spotless/ktlint not wired). Gyroscope mean threshold is `kM·σg + gyroscopeBiasTolerance` (default 0.02 rad/s) so an uncompensated 0.5 °/s bias does not block detection.
  - [x] Task 1.1. Create `processors/pose/zupt/StationarityDetector.kt` with `process(accelerometer, gyroscope,
    timestamp): Double` returning a confidence in 0..1, `isStationary`, `stationarySinceNanos` and `reset()`. It
    may reuse `AverageAndVarianceSensorMeasurementProcessor`; both windows must follow `windowNanoseconds`.
  - [x] Task 1.2. Rule: `| mean|f| − g |` under tolerance, accelerometer variance under `kA * noiseVarA`,
    gyroscope **mean magnitude** under `kM * sigmaG`, gyroscope variance under `kG * noiseVarG`; window 0.5 s by
    default, expressed in time, not samples; separate enter and exit factors and a minimum dwell time. Confidence
    is a smooth function of the worst margin. NaN and empty-window inputs give 0.
  - [x] Task 1.3. Create `StationarityDetectorSettings` (window, factors, hysteresis, dwell, `location` for
    gravity, noise values with documented consumer-grade defaults) and a factory taking noise-estimator results.
  - [x] Task 1.4. `StationarityDetectorTest` on `SensorStreamSimulator` streams at 50/200/500 Hz: rest, steady
    rotation (must not be stationary: the gyroscope-mean bug of the issue), constant velocity (documented as
    undetectable with an IMU), gentle motion, chatter near the threshold, `reset()`, window change, NaN.
- [x] Task 2. 15-state error-state Kalman filter _(android)_ — `processors/pose/PoseErrorStateKalmanFilter.kt`; tests in `PoseErrorStateKalmanFilterTest` (24, none ignored); 99.6% unit-test line coverage (96.9% branch); no new Lint issues. Takes plain numeric parameters (no dependency on `PoseFilterSettings`); its defaults differ from those of `PoseFilterSettings` and are to be reconciled when Task 4 copies them.
  - [x] Task 2.1. Create `processors/pose/PoseErrorStateKalmanFilter.kt`. State order `δψ(0..2), δv(3..5),
    δp(6..8), b_a(9..11), b_g(12..14)`. `predict(dt, bodyToNav, specificForceBody)` builds `Phi = I + F dt` with
    `F` from the Task summary and `Q` from eq. 14.82, then `P = Phi (P + Q/2) Phi^T + Q/2`.
  - [x] Task 2.2. Measurement updates, each returning the 15 corrections for the caller to feed back:
    `updateZeroVelocity(velocityNed, noiseSd)` (eq. 15.31, 15.33), `updateZeroPositionDisplacement(positionNed,
    heldPositionNed, noiseSd)` (eq. 15.26, 15.30), `updateZeroAngularRate(gyroBody, noiseSd)` (eq. 15.35, 15.36).
    Joseph-form covariance update; `P` re-symmetrised.
  - [x] Task 2.3. No allocation per call. KDoc with the equations, Groves numbers, units, sign convention and the
    `dt ≤ 0.2 s` limit.
  - [x] Task 2.4. `PoseErrorStateKalmanFilterTest`: a hand-computed one-axis predict and update; `P` symmetric and
    positive semi-definite over 60 s; covariance grows without updates and shrinks after a ZVU; a ZVU reduces the
    position variance through the cross-covariance (§15.3.2); sign test: with a known injected accelerometer and
    gyroscope bias and repeated ZVUs at rest, the fed-back biases converge to the injected values on the
    observable axes; heading and yaw gyroscope bias are not asserted; same result at 50/200/500 Hz.
- [x] Task 3. Noise settings from the noise estimators _(android)_ — `processors/pose/PoseFilterSettings.kt`; tests in `PoseFilterSettingsTest` (33); 100% unit-test line and branch coverage; no new Lint issues. Default values are unvalidated orders of magnitude (documented), to be tuned in Task 8.
  - [x] Task 3.1. Create `processors/pose/PoseFilterSettings.kt`: accelerometer and gyroscope noise PSDs, bias
    variation PSDs, initial standard deviations (attitude, velocity, position, biases), ZVU noise bounds, and the
    switches for the zero-angular-rate and zero position-displacement updates (both off), with consumer-grade
    defaults.
  - [x] Task 3.2. Factories from `AccelerometerNoiseEstimator` and `GyroscopeNoiseEstimator` results using
    `S = σ² τ_i` (eq. 14.83); check the exact accessors while implementing.
  - [x] Task 3.3. `PoseFilterSettingsTest`: defaults, derived values, invalid input.

### Group 2 — integrate in the processor (Parallelizable: yes, single task)

- [x] Task 4. Use the filter and detector inside `LocalPoseProcessor` _(android)_ — implemented in `processors/pose/LocalPoseProcessor.kt` (filter defaults reconciled in `PoseErrorStateKalmanFilter.kt`, `zeroAngularRateMinimumStationaryNanoseconds` added to `PoseFilterSettings.kt`, minimal call-site adaptation in `estimators/pose/LocalPoseEstimator.kt`); tests in `LocalPoseProcessorTest` (52; 18 new, ZUPT-score tests removed), defaults assertions updated in `PoseErrorStateKalmanFilterTest`/`PoseFilterSettingsTest`, one obsolete `LocalPoseEstimatorTest` case `@Ignore`d for Task 5; unit-test line coverage `LocalPoseProcessor` 100% (92.4% branch), `PoseErrorStateKalmanFilter` 99.6%, `PoseFilterSettings` 100%, `LocalPoseEstimator` 100%; full suite green (7,801 run, 3 skipped); no new Lint issues (Detekt/Spotless/ktlint not wired). The estimator still runs the pure mechanisation through the 3-argument `process` and discards its ZUPT score until Task 5.
  - [x] Task 4.1. Replace the `zuptScore` parameter of `process(...)`: the processor owns a
    `PoseErrorStateKalmanFilter` and a `StationarityDetector`, takes the gyroscope measurement as well, subtracts
    the estimated accelerometer bias before integrating, predicts on every sample, applies the ZVU while the
    detector reports stationary (noise from the confidence), then feeds the corrections back
    (`v ← v − δv`, `p ← p − δp`, attitude correction `(I − [δψ∧])`, `b ← b + δb`).
  - [x] Task 4.2. Expose position and velocity standard deviations, the bias estimates and the stationary flag as
    read-only properties. `getVelocity`, `getNedDisplacement`, `getNedFrame`, `getEcefFrame` and the start-frame
    output keep their meaning. A processor built without filter settings behaves as the #16 pure mechanisation,
    so the existing ground-truth tests still give under 1 mm.
  - [x] Task 4.3. Update `LocalPoseProcessorTest`: filter disabled equals the #16 result; no per-sample velocity
    scaling remains; bias feedback converges with a constant injected bias at rest.

### Group 3 — estimator wiring (Parallelizable: yes, single task)

- [x] Task 5. Wire the estimator _(android)_ — implemented in `estimators/pose/LocalPoseEstimator.kt` (constructor takes `poseFilterSettings: PoseFilterSettings? = PoseFilterSettings()` and `stationarityDetectorSettings`; rejects `zeroAngularRateUpdateEnabled` because every attitude source is fused; exposes `isFilterEnabled`, `isStationary`, `stationarityConfidence`, position/velocity standard deviations and bias getters), minimal call-site adaptation in `app/.../LocalPoseEstimatorActivity.kt` (`zuptSettings` argument and its imports removed); tests updated in `LocalPoseEstimatorTest` (40, 1 `@Ignore`d known limit: a noise-free constant 1 m/s² acceleration is detected as rest); unit-test line coverage `LocalPoseEstimator` 100% (93.6% branch); full suite green (`./gradlew test`: lib 7,770 run, 3 skipped; app 40 run); no new Lint issues (Detekt/Spotless/ktlint not wired); license headers compliant; KDoc complete, `dokkaGenerate` passed.
  - [x] Task 5.1. In `estimators/pose/LocalPoseEstimator.kt` replace `zuptSettings` and the two zupt processor
    fields with `PoseFilterSettings` and `StationarityDetectorSettings` parameters (filter on by default), pass the
    gyroscope of the synced measurement to the processor and the initial location to the detector. Remove
    `buildRotationVectorZuptProcessor` and `buildFusedZuptProcessor`. Update the KDoc data-flow diagram.
  - [x] Task 5.2. Update `LocalPoseEstimatorTest`.

### Group 4 — cleanup and sample app (Parallelizable: yes, lib zupt files and `app/` do not overlap)

- [x] Task 6. Remove the unused zero-velocity variants _(android)_ — 10 main and 7 test files deleted under `processors/pose/zupt` (only `StationarityDetector` and `StationarityDetectorSettings` and their tests remain there); no test added, 7 test classes removed; scoped runs green (`*.processors.pose.*` 138 run, 1 skipped; `*.estimators.pose.*` 40 run, 1 skipped); full suite green (`./gradlew test`: lib 7,660 run, 3 skipped; app 43 run); no coverage target (deletion only); no new Lint issues (lib still 1 warning; Detekt/Spotless/ktlint not wired); `:lib:dokkaGenerate` passed.
  - [x] Task 6.1. Delete `NoneZuptProcessor`, `NonAdaptiveZuptProcessor`, `AdaptiveZuptProcessor`,
    `SoftZuptProcessor`, `ThresholdZuptProcessor`, `ZuptProcessor`, `ZuptProcessorBuilder`, `ZuptProcessorType`,
    `ZuptSettings` and their tests; keep `AverageAndVarianceSensorMeasurementProcessor` only if the detector uses
    it. — deleted, including `AverageAndVarianceSensorMeasurementProcessor` and its test (only `ZuptProcessor` used it).
  - [x] Task 6.2. `grep -rn "Zupt" lib app` returns nothing. — verified with `--exclude-dir=build`.
- [x] Task 7. Update the sample app _(android)_ — implemented in `app/.../LocalPoseEstimatorActivity.kt`, `activity_local_pose_estimator.xml` and `strings.xml` (stationary flag and position standard deviation fields, the latter hidden while the filter gives no value); tests in `LocalPoseEstimatorActivityTest` (14; 3 new, 1 extended); unit-test coverage not measurable (coverage is not wired for the `app` module); no new Lint issues (app still 23 warnings, no new unused resource); license headers compliant; KDoc complete. UI: 12 captures (LocalPoseEstimatorActivity: relative, absolute, stationary × ltr/rtl × light/dark), accessibility report — 0 violations; device stage unverified (not run, no androidTest change).
  - [x] Task 7.1. Update `app/.../LocalPoseEstimatorActivity.kt` to the new parameters; show the stationary flag
    and the position standard deviation. Compile with `:app:compileDebugKotlin`.

### Group 5 — evidence (Parallelizable: yes, separate test files)

- [x] Task 8. Simulation scenarios _(android)_ — implemented in `simulation/scenarios/PoseDriftScenariosTest.kt` (new: 9 tests, 2 `@Ignore`d known limits), `simulation/Trajectories.kt` (`moveAndStop`) and `simulation/TrajectoriesTest.kt` (5 new tests); KDoc pointer updated in `PoseScenariosTest.kt`; no main code or default changed; group validation done: scoped simulation tests green (145 run, 5 skipped: 2 `@Ignore`d known limits, 3 device-recording assumptions), full `./gradlew test` green (lib 7,678, app 43), no new Lint issues (Detekt/Spotless/ktlint not wired), license headers compliant, no main class changed so no coverage figure applies.
  - [x] Task 8.1. Rest for 60 s at 50/200/500 Hz with accelerometer bias 0.05 m/s², gyroscope bias 0.5 °/s and
    realistic noise (`ImuErrorModel`): final and maximum drift under 5 cm. The same stream with the filter disabled
    must drift by metres (guards against a vacuous test). — met with default settings for the true attitude and for every library attitude source (largest maximum 1.3 cm); 51 to 2499 m without the filter.
  - [x] Task 8.2. Add a move-0.5-m-and-stop trajectory to `Trajectories`; after the stop the position change over
    the last 10 s is a few millimetres and the error at 30 s is bounded, at the three rates. A case that fails is
    kept `@Ignore`d with the correct assertion, per `CLAUDE.md`. — `Trajectories.moveAndStop` added. Steady hold: change over the last 10 s under 5 mm with every source (largest 2.6 mm); error at 30 s under 10 cm (bound fixed before measuring, the plan gives no figure) with every source except `complementary` (0.27 to 0.30 m: `@Ignore`d). **Hand-held (tremor 0.2°, 5 Hz) fails with default settings** for every source: never detected stationary, drift equal to the unfiltered one (`@Ignore`d). It passes only with a non-default detector (`gyroscopeNoiseStandardDeviation = 0.06` rad/s), run as a labelled variant.
  - [x] Task 8.3. Produce a drift table (filter on and off, rate, attitude source) for Task 11. — printed by `PoseDriftScenariosTest.driftTable_printsEveryCombination` (`DRIFT|...` lines, deterministic, seed 17) and copied below.

    Drift table for Task 11. Sensor errors: accelerometer bias 0.05 m/s² and gyroscope bias 0.5 °/s (norm, spread
    evenly over the three axes), white noise per sample 0.015 m/s², 0.001 rad/s and 0.15 µT. Default
    `PoseFilterSettings` and default `StationarityDetectorSettings` unless a block says NON-DEFAULT. "Off" is the
    pure mechanisation, "On" the filter with zero-velocity updates. Drift is the distance between estimated and true
    displacement; without the filter the final drift is also the maximum. Rest: flat. Move: 2 s rest, 0.5 m east in
    1.5 s, rest until 30 s, attitude `ScenarioSupport.distinctStart()`. Hand-held: same with a tremor of 0.2° at
    5 Hz. NON-DEFAULT detector: `StationarityDetectorSettings(gyroscopeTremorTolerance = 0.0)`.

    Regenerated in Task 10 from a fresh run of `driftTable_printsEveryCombination`, after the detector got a
    tremor tolerance (default 0.1 rad/s). The rest and steady move blocks did not change. The hand-held block
    did: with the default settings the position now settles, so what Task 8.2 says above about the hand-held
    case failing with default settings no longer holds. The last block is the detector without the tolerance
    (the default Task 8 measured), which never reports rest.

    **rest 60 s**

    | Rate | Attitude source | Off: final = max (m) | On: final (m) | On: max (m) |
    |---|---|---|---|---|
    | 50 Hz | trueAttitude | 89.9 | 0.0014 | 0.0100 |
    | 50 Hz | relativeGyroscope | 2494.2 | 0.0016 | 0.0103 |
    | 50 Hz | complementary | 129.8 | 0.0130 | 0.0131 |
    | 50 Hz | kalmanAbsolute | 66.6 | 0.0065 | 0.0069 |
    | 50 Hz | kalmanRelative | 67.5 | 0.0062 | 0.0111 |
    | 50 Hz | geomagnetic | 51.5 | 0.0027 | 0.0055 |
    | 200 Hz | trueAttitude | 90.0 | 0.0008 | 0.0102 |
    | 200 Hz | relativeGyroscope | 2499.0 | 0.0007 | 0.0106 |
    | 200 Hz | complementary | 130.7 | 0.0095 | 0.0095 |
    | 200 Hz | kalmanAbsolute | 67.7 | 0.0041 | 0.0057 |
    | 200 Hz | kalmanRelative | 67.4 | 0.0040 | 0.0109 |
    | 200 Hz | geomagnetic | 51.9 | 0.0013 | 0.0056 |
    | 500 Hz | trueAttitude | 90.1 | 0.0006 | 0.0104 |
    | 500 Hz | relativeGyroscope | 2499.2 | 0.0005 | 0.0108 |
    | 500 Hz | complementary | 130.9 | 0.0078 | 0.0078 |
    | 500 Hz | kalmanAbsolute | 67.8 | 0.0040 | 0.0060 |
    | 500 Hz | kalmanRelative | 67.0 | 0.0040 | 0.0110 |
    | 500 Hz | geomagnetic | 52.0 | 0.0009 | 0.0058 |

    **move 0.5 m and stop, 30 s**

    | Rate | Attitude source | Off: error at 30 s = max (m) | Off: change in last 10 s (m) | On: error at 30 s (m) | On: max (m) | On: change in last 10 s (m) | On: stationary |
    |---|---|---|---|---|---|---|---|
    | 50 Hz | trueAttitude | 22.6 | 12.6 | 0.0051 | 0.0191 | 0.0012 | 90.5 % |
    | 50 Hz | relativeGyroscope | 371.8 | 261.6 | 0.0058 | 0.0564 | 0.0009 | 90.5 % |
    | 50 Hz | complementary | 34.7 | 19.8 | 0.2992 | 0.3579 | 0.0002 | 90.5 % |
    | 50 Hz | kalmanAbsolute | 9.2 | 4.6 | 0.0257 | 0.0645 | 0.0007 | 90.5 % |
    | 50 Hz | kalmanRelative | 21.4 | 11.9 | 0.0211 | 0.0683 | 0.0007 | 90.5 % |
    | 50 Hz | geomagnetic | 5.3 | 3.0 | 0.0062 | 0.0207 | 0.0026 | 90.5 % |
    | 200 Hz | trueAttitude | 22.4 | 12.5 | 0.0043 | 0.0190 | 0.0001 | 90.7 % |
    | 200 Hz | relativeGyroscope | 373.0 | 262.3 | 0.0032 | 0.0190 | 0.0001 | 90.7 % |
    | 200 Hz | complementary | 35.0 | 19.9 | 0.2852 | 0.3787 | 0.0000 | 90.7 % |
    | 200 Hz | kalmanAbsolute | 9.4 | 4.7 | 0.0273 | 0.0572 | 0.0001 | 90.7 % |
    | 200 Hz | kalmanRelative | 21.3 | 11.8 | 0.0237 | 0.0604 | 0.0001 | 90.7 % |
    | 200 Hz | geomagnetic | 5.4 | 3.0 | 0.0046 | 0.0340 | 0.0004 | 90.7 % |
    | 500 Hz | trueAttitude | 22.5 | 12.5 | 0.0028 | 0.0183 | 0.0002 | 90.7 % |
    | 500 Hz | relativeGyroscope | 373.1 | 262.3 | 0.0038 | 0.0220 | 0.0002 | 90.7 % |
    | 500 Hz | complementary | 35.0 | 20.0 | 0.2728 | 0.3707 | 0.0000 | 90.7 % |
    | 500 Hz | kalmanAbsolute | 9.2 | 4.5 | 0.0390 | 0.0711 | 0.0001 | 90.7 % |
    | 500 Hz | kalmanRelative | 21.5 | 11.9 | 0.0321 | 0.0742 | 0.0001 | 90.7 % |
    | 500 Hz | geomagnetic | 5.5 | 3.0 | 0.0064 | 0.0292 | 0.0002 | 90.7 % |

    **hand-held move 0.5 m and stop, 30 s**

    | Rate | Attitude source | Off: error at 30 s = max (m) | Off: change in last 10 s (m) | On: error at 30 s (m) | On: max (m) | On: change in last 10 s (m) | On: stationary |
    |---|---|---|---|---|---|---|---|
    | 50 Hz | trueAttitude | 22.6 | 12.6 | 0.0050 | 0.0132 | 0.0008 | 90.5 % |
    | 50 Hz | relativeGyroscope | 371.4 | 261.4 | 0.0056 | 0.1025 | 0.0011 | 90.5 % |
    | 50 Hz | complementary | 34.7 | 19.8 | 0.2925 | 0.3653 | 0.0006 | 90.5 % |
    | 50 Hz | kalmanAbsolute | 8.3 | 3.9 | 0.0196 | 0.0503 | 0.0018 | 90.5 % |
    | 50 Hz | kalmanRelative | 22.9 | 13.1 | 0.0162 | 0.0541 | 0.0018 | 90.5 % |
    | 50 Hz | geomagnetic | 5.3 | 3.0 | 0.0067 | 0.0162 | 0.0020 | 90.5 % |
    | 200 Hz | trueAttitude | 22.4 | 12.5 | 0.0045 | 0.0180 | 0.0002 | 90.6 % |
    | 200 Hz | relativeGyroscope | 373.0 | 262.3 | 0.0032 | 0.0310 | 0.0001 | 90.6 % |
    | 200 Hz | complementary | 35.0 | 19.9 | 0.2932 | 0.3790 | 0.0001 | 90.6 % |
    | 200 Hz | kalmanAbsolute | 8.8 | 4.3 | 0.0259 | 0.0537 | 0.0002 | 90.6 % |
    | 200 Hz | kalmanRelative | 22.2 | 12.3 | 0.0213 | 0.0571 | 0.0003 | 90.6 % |
    | 200 Hz | geomagnetic | 5.4 | 3.0 | 0.0046 | 0.0319 | 0.0005 | 90.6 % |
    | 500 Hz | trueAttitude | 22.5 | 12.5 | 0.0028 | 0.0176 | 0.0001 | 90.7 % |
    | 500 Hz | relativeGyroscope | 373.1 | 262.3 | 0.0040 | 0.0300 | 0.0002 | 90.7 % |
    | 500 Hz | complementary | 35.0 | 20.0 | 0.2860 | 0.3716 | 0.0001 | 90.7 % |
    | 500 Hz | kalmanAbsolute | 8.4 | 4.0 | 0.0388 | 0.0678 | 0.0001 | 90.7 % |
    | 500 Hz | kalmanRelative | 22.7 | 12.7 | 0.0309 | 0.0710 | 0.0001 | 90.7 % |
    | 500 Hz | geomagnetic | 5.5 | 3.0 | 0.0070 | 0.0283 | 0.0002 | 90.7 % |

    **hand-held move 0.5 m and stop, 30 s, NON-DEFAULT detector without tremor tolerance**

    | Rate | Attitude source | On: error at 30 s (m) | On: max (m) | On: change in last 10 s (m) | On: stationary |
    |---|---|---|---|---|---|
    | 50 Hz | trueAttitude | 22.6 | 22.6 | 12.6 | 0.0 % |
    | 50 Hz | relativeGyroscope | 371.4 | 371.4 | 261.4 | 0.0 % |
    | 50 Hz | complementary | 34.7 | 34.7 | 19.8 | 0.0 % |
    | 50 Hz | kalmanAbsolute | 8.3 | 8.3 | 3.9 | 0.0 % |
    | 50 Hz | kalmanRelative | 22.9 | 22.9 | 13.1 | 0.0 % |
    | 50 Hz | geomagnetic | 5.3 | 5.3 | 3.0 | 0.0 % |
    | 200 Hz | trueAttitude | 22.4 | 22.4 | 12.5 | 0.0 % |
    | 200 Hz | relativeGyroscope | 373.0 | 373.0 | 262.3 | 0.0 % |
    | 200 Hz | complementary | 35.0 | 35.0 | 19.9 | 0.0 % |
    | 200 Hz | kalmanAbsolute | 8.8 | 8.8 | 4.3 | 0.0 % |
    | 200 Hz | kalmanRelative | 22.2 | 22.2 | 12.3 | 0.0 % |
    | 200 Hz | geomagnetic | 5.4 | 5.4 | 3.0 | 0.0 % |
    | 500 Hz | trueAttitude | 22.5 | 22.5 | 12.5 | 0.0 % |
    | 500 Hz | relativeGyroscope | 373.1 | 373.1 | 262.3 | 0.0 % |
    | 500 Hz | complementary | 35.0 | 35.0 | 20.0 | 0.0 % |
    | 500 Hz | kalmanAbsolute | 8.4 | 8.4 | 4.0 | 0.0 % |
    | 500 Hz | kalmanRelative | 22.7 | 22.7 | 12.7 | 0.0 % |
    | 500 Hz | geomagnetic | 5.5 | 5.5 | 3.0 | 0.0 % |
- [x] Task 9. Recorded-data replay _(android)_ — implemented in `lib/src/test/.../simulation/scenarios/DeviceRecordingReplayTest.kt` (rest and move-and-stop replays through `LocalPoseProcessor` with rotation-vector, complementary and Kalman attitude, filter on and off; 2 device tests skipped by assumption until `recordings/device_pose_rest.csv` / `device_pose_move_and_stop.csv` exist, 2 simulated-recording tests added); group validation done: scoped simulation tests green (145 run, 5 skipped: 2 `@Ignore`d known limits, 3 device-recording assumptions), full `./gradlew test` green (lib 7,678, app 43), no new Lint issues (Detekt/Spotless/ktlint not wired), license headers compliant, no main class changed so no coverage figure applies.
  - [x] Task 9.1. Extend `DeviceRecordingReplayTest` with rest and move-and-stop replays through
    `LocalPoseProcessor`, skipped with an assumption when no recording exists.

### Group 6 — constraint evaluation (Parallelizable: yes, single task)

- [x] Task 10. Evaluate optional updates and constraints _(android)_ — evaluated on the Task 8 scenarios; kept the zero position-displacement update (off by default), removed the zero-angular-rate update, rejected the four experimental constraints (their code is deleted), and gave the stationarity detector a tremor tolerance so the hand-held case is detected with default settings. Main: `processors/pose/zupt/StationarityDetectorSettings.kt` and `StationarityDetector.kt` (new `gyroscopeTremorTolerance`, default 0.1 rad/s), `processors/pose/PoseFilterSettings.kt`, `PoseErrorStateKalmanFilter.kt`, `LocalPoseProcessor.kt`, `estimators/pose/LocalPoseEstimator.kt` (zero-angular-rate update removed), `lib/module.md`. Tests: `StationarityDetectorTest`, `StationarityDetectorSettingsTest`, `PoseFilterSettingsTest`, `PoseErrorStateKalmanFilterTest`, `LocalPoseProcessorTest`, `LocalPoseEstimatorTest`, `PoseDriftScenariosTest`, `DeviceRecordingReplayTest`. Group validation: scoped pose/scenario tests 239 run, 0 failed, 6 skipped; full `./gradlew testDebugUnitTest` green (lib 7,673 run, 0 failed, 6 skipped; app 43 run, 0 failed); unit-test line coverage 100% for `StationarityDetectorSettings`, `StationarityDetector`, `PoseFilterSettings`, `LocalPoseProcessor`, `LocalPoseEstimator` and 99.6% for `PoseErrorStateKalmanFilter`; no new Lint issues (Detekt/Spotless/ktlint not wired); license headers compliant; KDoc complete, `lib/module.md` refreshed, `dokkaGenerate` passed.
  - [x] Task 10.1. On the Task 8 scenarios compare: ZVU only, ZVU plus zero position displacement, ZVU plus
    zero angular rate, slow return of velocity to zero, bounded volume, and a height fix standing in for a
    barometer (no barometer collector exists). — done with temporary hooks in `LocalPoseProcessor` and
    `PoseErrorStateKalmanFilter` and a temporary test, all deleted afterwards. Numbers below.
  - [x] Task 10.2. Keep only what improves move-and-stop without hurting rest, behind settings that are off by
    default unless the numbers justify otherwise; delete the experiment code of the rest. Record the numbers and
    the decision for Task 11. A barometer that helps becomes a follow-up issue. — decision and numbers below. No
    barometer follow-up is recommended.

    **After the review of PR #36** the heading became a consider state the updates never correct, the default
    gravity tolerance of the detector went from 0.2 to 0.5 m/s² and a refused update restarts the covariance instead
    of throwing. The tables of this file were not regenerated; the current figures are in
    `docs/modules/ROOT/pages/stationarity-zero-updates.adoc` (rest unchanged, at most 1.3 cm; move and stop 0.3 to
    3.3 cm at 30 s, `complementary` 0.27 to 0.30 m). A second round made the zero-update noise scale with the sample interval,
    checked the quaternion norm in `predict` and kept a detected rest across a sample without gyroscope.

    **Numbers for Task 11.** Same streams as the Task 8.3 table (seed 17, same sensor errors, 50/200/500 Hz, six
    attitude sources). Every cell is the worst of the three rates. "Final" is the error at the end of the run
    (60 s or 30 s) given as the range over the attitude sources; "max" and "settle" (position change over the last
    10 s) are the largest over the sources. In the two move columns the ranges leave out `complementary`, whose
    final error is 0.27 to 0.30 m with every variant (0.28 to 0.30 m with the position hold) and is given in no
    cell. Millimetres unless a unit is shown. The hand-held column uses the final default detector (tremor
    tolerance 0.1 rad/s).

    | Variant | Rest 60 s: final / max / settle | Move and stop: final / max / settle | Hand-held move and stop: final / max / settle |
    |---|---|---|---|
    | ZVU only (default) | 1.4–13.0 / 13.1 / 0.1 | 5.1–39.0 / 74 / 2.6 | 5.0–38.8 / 103 / 2.0 |
    | ZVU + zero position displacement | 4.0–4.6 / 11.1 / 1.0 | 3.9–11.8 / 66 / 0.9 | 4.9–13.4 / 57 / 1.9 |
    | ZVU + zero angular rate | 1.5–18.2 / 18.2 / 1.7 | 5.4–45.7 / 74 / 13.1 | same as ZVU only (never applied) |
    | Velocity decay, τ = 2 s | 2.7–13.4 / 13.6 / 0.1 | 135–176 / 277 / 1.8 | 133–167 / 285 / 1.3 |
    | Velocity decay, τ = 5 s | 1.8–13.2 / 13.3 / 0.1 | 52–105 / 156 / 2.1 | 51–93 / 172 / 1.5 |
    | Velocity decay, τ = 20 s | 1.5–13.0 / 13.2 / 0.1 | 14–60 / 87 / 2.5 | 13–56 / 113 / 1.8 |
    | Weak always-on ZVU, 0.25 m²/s | 1.4–13.0 / 13.1 / 0.1 | 5.1–38.3 / 74 / 2.6 | 5.1–37.4 / 99 / 1.9 |
    | Weak always-on ZVU, 4 m²/s | 1.4–13.0 / 13.1 / 0.1 | 5.1–38.9 / 74 / 2.6 | 5.0–38.7 / 102 / 2.0 |
    | Bounded volume, radius 1 m | same as ZVU only | same as ZVU only | same as ZVU only |
    | Height fix, σ = 0.2 m at 10 Hz | 4.1–13.5 / 23.2 / 20.3 | 4.2–36.1 / 75 / 12.7 | 4.1–37.1 / 107 / 23.9 |
    | Height fix, σ = 0.05 m at 10 Hz | 4.3–13.6 / 21.8 / 15.7 | 4.4–36.1 / 76 / 12.0 | 6.2–39.2 / 106 / 17.6 |

    What each variant was: *velocity decay* multiplies the velocity by `exp(−dt/τ)` on every sample that is not
    stationary; *weak always-on ZVU* is a zero-velocity update on every non-stationary sample with `R = q/dt`
    (`q` in the table); *bounded volume* is a position update towards the surface of a sphere around the start
    whenever the position leaves it; *height fix* is a scalar update of the down position with the true height
    plus Gaussian noise, ten times per second.

    When the detector never reports rest (hand-held with the tremor tolerance set to 0, which was the default
    until this task), final error over the six sources: ZVU only 5.5–373 m (as without filter); decay τ = 2 s
    0.84–65 m; decay τ = 5 s 1.6–135 m; decay τ = 20 s 3.5–267 m; weak ZVU 0.25 m²/s 0.21–0.44 m (max 0.56 m,
    settle 5–16 cm); weak ZVU 4 m²/s 0.24–0.51 m; bounded volume 1.4–1.7 m (settle 2.2–2.9 m: the position keeps
    moving on the boundary); height fix 173–475 m, worse than no filter.

    **Decision.**

    - **Zero position-displacement update: kept, off by default.** It does not hurt rest (every source ends at
      4.0–4.6 mm, the maximum is never larger; `trueAttitude`, `relativeGyroscope` and `geomagnetic` end 1 to
      4 mm worse, `complementary` and both Kalman sources up to 9 mm better) and improves move-and-stop: with
      the Kalman attitude sources the error at 30 s drops from 21–39 mm to 7–12 mm (hand-held 16–39 mm to
      8–13 mm) at every rate, and the largest excursion of `relativeGyroscope` from 56 to 26 mm. Not made the
      default: the gain is millimetres, it changes no acceptance outcome (`complementary` stays at 0.28 m),
      three sources get slightly worse at rest, and nothing is validated on a device. A candidate for the
      default once Task 12 has device figures. Recorded by
      `PoseDriftScenariosTest.zeroPositionDisplacementUpdate_nonDefault_keepsRestBoundAndReducesKalmanErrorAfterMove`.
    - **Zero-angular-rate update: removed** (`PoseErrorStateKalmanFilter.updateZeroAngularRate`, the three
      `PoseFilterSettings` values, the rotation test of the processor, the rejection in the estimator, and
      their tests). It is only valid when the injected attitude is the plain gyroscope integration. There it
      changes nothing measurable (`relativeGyroscope`: rest 1.6 → 1.5 mm, move 5.8 → 5.4 mm, settle 0.9 → 0.3 mm).
      With every other source it makes move-and-stop worse (`trueAttitude` 5 → 44 mm, `geomagnetic` 6 → 44 mm,
      settle up to 13 mm, above the 5 mm bound) and rest worse for most (1.4 → 18 mm). The estimator rejected
      it for all its attitude sources, so it was unreachable from the public estimator.
    - **Velocity decay: rejected.** It removes real velocity during the move: 5–39 mm becomes 14–176 mm.
    - **Weak always-on ZVU: rejected.** No effect when the detector works (within 1 mm). It only bounds the
      drift when the detector fails (5–373 m to 0.2–0.5 m, without settling), which the tremor tolerance now
      solves at the source, and it would pull the velocity of a sustained motion to zero, which no scenario
      here measures. Worth reconsidering only if device data shows the detector missing rests.
    - **Bounded volume: rejected.** Never active at rest or after the move; when the detector fails it holds
      the error at the radius while the position keeps jumping.
    - **Height fix (barometer): rejected, no follow-up issue recommended.** The zero-velocity updates leave a
      vertical error of 0.4 mm at rest and 3–20 mm after the move (200 Hz); a height with 5 to 20 cm of noise
      cannot improve on that. It halves the vertical error of the Kalman sources after the move (20 → 11 mm)
      but adds 7 to 24 mm of jitter, so the position no longer settles within 5 mm, and raises the maximum at
      rest from 10 to 23 mm. The dominant error (`complementary`, 0.285 m) is horizontal (vertical part
      14 mm). When the detector fails the naive height update made the drift worse. A barometer could only
      matter in long phases without rest, which no scenario here covers.

    **Detector default (acceptance criterion 2).** With the Task 8 defaults the hand-held scenario failed on
    one statistic only. Largest values over the windows after the stop, hand-held, against the enter thresholds:
    gyroscope variance 0.0065 (rad/s)² against `kG σg²` = 4e-6 (ratio 1600); gyroscope mean 0.021–0.024 rad/s
    against 0.023 (0.92–1.03); accelerometer variance 0.00073–0.00080 (m/s²)² against 0.0009 (0.81–0.89);
    specific force error 0.015–0.021 m/s² against 0.2. Raising `gyroscopeNoiseStandardDeviation` (the Task 8
    workaround, 0.06 rad/s) also raises the gyroscope mean threshold to 0.2 rad/s, which would stop detecting
    the steady rotations of `process_whenSteadyRotation_isNotStationary` (3 °/s needs a threshold under
    0.026 rad/s), so it cannot be a default. Instead the settings got `gyroscopeTremorTolerance` `t`, default
    0.1 rad/s, and the enter threshold of the gyroscope variance became `kG σg² + t²` (Groves §15.3.3: the
    residual rotation of a hand-held device exceeds the gyroscope errors). The mean test and both
    accelerometer tests are unchanged. Result with default settings: hand-held is stationary 90.5–90.7 % of
    the run, as the steady case; error at 30 s 2.8–39 mm (`complementary` 0.29 m), settle change at most
    2.0 mm; rest and steady move figures identical to Task 8. Every existing detector assertion holds, with
    two tests adapted: the test that recorded the limit now asserts that the tremor is stationary with the
    default and never stationary with `t = 0`, and the gyroscope burst of
    `process_whenWindowChanges_bothSensorsFollowIt` is 10 rad/s instead of 1 rad/s (a 1 rad/s burst needs
    4.6 % of the window to be noticed with the tolerance, the timing assertions are unchanged).
    `handHeldMoveAndStop_defaultSettings_positionSettlesAndErrorStaysBounded` is no longer `@Ignore`d.

    Limits of the new default, measured over 6 seeds with the true attitude: detected (stationary at least
    99.7 % of the time after the stop, final error at most 13 mm) for a tremor of 0.1° at 2, 5 and 10 Hz and
    0.2° at 2 and 5 Hz; never detected for 0.2° at 10 Hz (gyroscope variance 0.032) and for 0.3° or more at any
    frequency (accelerometer variance 0.0015–0.0019 against 0.0009, gyroscope mean up to 0.037 against 0.023).
    A tolerance of 0.15 rad/s does not extend the range, because the other tests then limit it. The margins of
    the simulated 0.2° at 5 Hz case are thin (ratios 0.9 to 1.03 above; the hysteresis keeps the state). A real
    hand also translates, which this simulation does not model: the accelerometer variance threshold is the
    likely limit on a device (Task 12). Cost: a rotation that starts is noticed through the mean test only, so
    a 0.1 rad/s rotation takes up to 0.23 s to end the stationary state instead of one sample.

    Still `@Ignore`d (unchanged by this task): `moveAndStop_complementary_errorAtThirtySecondsStaysBelowTenCentimetres`
    (0.27–0.30 m), `StationarityDetectorTest.process_whenVerySlowMotionBetweenRests_isStationaryOnlyAtRest`,
    `LocalPoseEstimatorTest.measurement_whenConstantAcceleration_isNotStationary`.

### Group 7 — documentation and device measurement (Parallelizable: no, Task 11 is written from the final code and Task 12 needs the app build)

- [x] Task 11. Documentation and changelog — KDoc completed on the six pose classes and the sample activity; docs: new `pose-error-state-filter.adoc` and `stationarity-zero-updates.adoc` (replaces the deleted `zupt.adoc`), updated `pose-estimators.adoc`, `calibration.adoc`, `simulation-tests.adoc`, `architecture.adoc`, `index.adoc`, `sample-app.adoc`, `ui/index.adoc`, `ui/screens/LocalPoseEstimatorActivity.adoc`, `nav.adoc` and the pose screen captures; `CHANGELOG.md` and the "Known state" section of `CLAUDE.md`. No main code changed (comments only); one test line added in `LocalPoseEstimatorActivityTest` (a layout pass before the stationary capture, which showed "Stationary:" without its value). Validation: Antora build clean (no warning), nav check and the 9 Mermaid diagrams passed; `:lib:dokkaGenerate` and `:app:dokkaGenerate` passed; `./gradlew testDebugUnitTest` green (lib 7,673 run, 0 failed, 6 skipped; app 43 run, 0 failed); no new Lint issues (lib 1 warning, app 23, as before; Detekt/Spotless/ktlint not wired); license headers compliant; no coverage figure applies (no executable code changed).
  - [x] Task 11.1. Complete KDoc on every new or changed public class: equations with Groves numbers, data flow,
    parameters and their effect, assumptions and limits (heading observability, constant velocity undetectable).
    — audited `PoseErrorStateKalmanFilter`, `PoseFilterSettings`, `LocalPoseProcessor`, `StationarityDetector`,
    `StationarityDetectorSettings`, `LocalPoseEstimator` and `LocalPoseEstimatorActivity`; equation numbers checked
    against the Groves PDF (14.67, 14.72, 14.73, 14.82 to 14.84, 15.26, 15.29 to 15.33, 15.35, 15.36). Added: status
    and constant-velocity limit on the filter (simulation only, to be replaced by upstream, #35), the measured
    detector limits (slow move, constant acceleration, simulation-only thresholds), attitude-source and evidence
    limits on the processor and estimator, companion-object KDoc of both detector classes, member KDoc of the
    activity; the section of the zero position-displacement equations corrected to 15.2.2 in `PoseFilterSettings`.
    `:lib:dokkaGenerate` and `:app:dokkaGenerate` passed with no Dokka warning.
  - [x] Task 11.2. Run `/iru-update-docs`: new page for the pose error-state filter, `zupt.adoc` replaced by a
    stationarity and zero-update page, `pose-estimators.adoc`, `calibration.adoc`, `simulation-tests.adoc`, the
    nav, the Task 8.3 figures, the Task 10 decision, a marked slot for device figures, and a note that the filter
    is to be replaced by the upstream one (#35). — done. The device slot is the empty table of the "Device figures"
    section of `stationarity-zero-updates.adoc`, marked as pending Task 12. Pose screen captures synchronised (8
    replaced, 4 added for the new stationary state). No external documentation service was updated.
  - [x] Task 11.3. Breaking-change entry in `CHANGELOG.md`; update the "Known state" section of `CLAUDE.md`.
    — Unreleased section: Added, Changed (breaking), Fixed and Removed (breaking, with the `ZuptSettings` mapping)
    entries for #17; four older unreleased lines that quoted `zuptScore` or the ZUPT statistics adjusted. `CLAUDE.md`:
    only the 6DoF bullet of "Known state" rewritten.
- [ ] Task 12. Measure drift on a real device (manual, owner)
  - Archived with this task open (2026-12-04): it needs a device and is done by the owner outside this plan. The
    figures go in the marked slot of `docs/modules/ROOT/pages/stationarity-zero-updates.adoc`; issue #17 stays open
    until they are recorded.
  - [ ] Task 12.1. Record rest for 60 s and move-0.5-m-and-stop for 30 s with the sample app and add the figures
    to the documentation. Not automatable here.
