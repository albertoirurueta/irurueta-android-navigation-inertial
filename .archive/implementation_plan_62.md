# Implementation plan: pedestrian motion model (step detection and step length) for handheld walking

## Task summary

Issue #62 (part of the Wi-Fi fusion epic #55) asks the 6DoF pipeline for pedestrian dead reckoning (PDR, Groves 6.4, 16.2.4,
15.4.2): while a person walks with the phone in the hand, zero-velocity updates never fire and the free inertial position
drifts as `t²` between Wi-Fi measurements. PDR bounds the drift to a fraction of the distance walked. The work is a step
detector, an activity state (rest / walking / handheld non-walking), a step-length model, a boresight angle estimate, an
integration with the 15-state error-state filter that is **compared in simulation against an alternative and only the
winner is kept**, an optional constant-heading constraint, a settings class with a builder, simulation scenarios, a
device-recording replay check, KDoc, an Antora page and the changelog. Everything is off by default. Paths are relative to
`lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #62
Base branch: develop

Decisions made on the user's behalf (visible so they can be challenged at review):

- **Where things live.** New package `main/processors/pose/pdr` (pure algorithms, no Android sensor access, no allocation per
  sample once warm, thread-safe like the rest of the processor only through the processor). Settings go in a **dedicated**
  `PedestrianSettings` class with a builder, as the issue states (unlike #59 to #61, which extended `PoseFilterSettings`),
  following the CLAUDE.md "API design" rule: no-arg constructors, setters and builders, no constructor overloads.
  `LocalPoseProcessor` and `LocalPoseEstimator` get one optional `pedestrianSettings: PedestrianSettings? = null` property,
  like `headingAidingSettings`; `null` (default) means the pipeline is bit-for-bit what it is today.
- **Boresight angle and step length coefficient as separate scalar estimators, not new columns of the 15-state filter.**
  `ψ_bh` (boresight) and `c0` (step length offset) are scalar states with their own variance, updated outside the
  15-state matrix: the filter is a consider-state design for heading and is slated to be replaced by the upstream one (#35),
  and augmenting it would also touch `FilterAugmentation` and `RangeOffsetStates`. `c0` is observed against the distance
  between consecutive applied position fixes (separate online calibration, which the issue allows); `c1`, `c2`, `c3` are kept in
  the model with consumer defaults but are **not** estimated (the issue defers them: they need variation of pace).
- **Integration comparison.** Option 1 (horizontal velocity pseudo-measurement per step, along and across the walking
  direction, applied to the existing filter with a gain restricted to velocity and position, because heading is a consider
  state) is implemented first in production code. Option 2 (PDR position increment as horizontal prediction while walking) is
  implemented behind an internal switch only so it can be compared; CLAUDE.md says what does not measurably help is removed, so
  a task deletes the loser after the scenario results (Group 6).
- **Constant-heading constraint.** The filter never corrects heading from zero updates and a zero-angular-rate update was
  evaluated and removed in #17, so the constraint is implemented as the across-track velocity update of option 1 with a
  tighter noise while the heading change over a window is below a threshold. It is kept only if it helps in simulation.
- **Activity state.** `ActivityClassifier` combines `StationarityDetector` (REST), the step detector (WALKING) and a fallback
  (HANDHELD_MOTION). PDR updates apply only in WALKING and zero updates only in REST, which is already the processor's behaviour
  for rest; the classifier must give no steps for handheld AR-style motion (acceptance criterion 3).
- **Device figures.** The 20 m line and the loop need a phone; they cannot be recorded in this work. As with #59 to #61 the
  replay fixture and a check are built and the docs record "not measured on a device".
- **Acceptance criteria that are not met in simulation** are recorded as `@Ignore`d tests asserting the correct behaviour with the
  measured figure in the docs and the CLAUDE.md "Known state" bullet, as CLAUDE.md requires. Defaults are unvalidated orders of
  magnitude taken from Groves and the literature.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Simulated walking without Wi-Fi: horizontal drift under 5 % of the distance after step-length calibration (to be confirmed by simulation; record the figure)." | Task 3, Task 8, Task 9, Task 12, Task 17 |
| 2 | "With fixes of σ = 4 m every 3 s, the fused horizontal RMS error meets the 30 % improvement target of #55 together with #61." | Task 8, Task 9, Task 12, Task 17 |
| 3 | "Handheld non-walking motion is not counted as steps (no regression of the AR use case of `LocalPoseEstimator`)." | Task 1, Task 6, Task 12 |
| 4 | derived: step detector reports step time, duration τ and σ_f² within tolerance of the analytic gait of `WalkingTrajectory` at 50/200/500 Hz (step count error recorded). | Task 1, Task 2, Task 12 |
| 5 | derived: boresight angle is estimated within a stated error after turns and its variance stays large without turns. | Task 4, Task 12 |
| 6 | derived: with `pedestrianSettings = null` every existing result is unchanged; settings are validated and have documented defaults and a builder. | Task 7, Task 8, Task 14 |
| 7 | derived: device recordings of a measured 20 m line and a loop are replayed through the fixture (step count and distance check), recorded as not measured if absent. | Task 13 |
| 8 | derived: KDoc, Antora page `pedestrian-dead-reckoning.adoc`, `CHANGELOG.md` and the CLAUDE.md "Known state" bullet are updated. | Task 15, Task 16, Task 17 |

## Current code state

- `main/processors/pose/zupt/StationarityDetector.kt` (593 lines) and `StationarityDetectorSettings.kt`: windowed statistics in
  time units (window 0.5 s, dwell 0.25 s), norm-based (frame independent), allocation-free once the window is filled, `process(fx,
  fy, fz, wx, wy, wz, timestampNs)` returns a confidence, settings are a `data class` with `DEFAULT_*` constants. The step
  detector and the classifier copy this structure.
- `main/processors/pose/PoseErrorStateKalmanFilter.kt` (2310 lines): 15 states `[δψ, δv, δp, b_a, b_g]`, error = estimate −
  truth; updates `updateZeroVelocity`, `updateZeroPositionDisplacement`, `updatePosition`, `updateRange` (scalar, gain column,
  Joseph form, `augmentation?.update`, `rangeOffsets?.updateBlock`) and `updateVerticalPosition` / `updateVerticalVelocity`
  (#61, gain restricted to chosen states). A horizontal velocity update is added next to them.
- `main/processors/pose/LocalPoseProcessor.kt` (4809 lines): `processSample` (~line 2487) runs mechanisation, then
  `propagateCovariance`, `applyZeroUpdates` (only while `isStationary`, ~3039) and `applyFloorConstraint` (~3145); `feedBack(errors)`
  applies a correction; `applyHeadingAiding` / `updatePositionWithFix` (~4149) apply fixes; `StateHistory` and counters exist.
  PDR is applied after the zero updates in the same place.
- `main/processors/pose/PoseFilterSettings.kt` (1053 lines), `main/processors/external/HeadingAidingSettings.kt`,
  `MapAlignment` (map-frame heading of the start frame, used to express the walking direction in the map frame).
- `main/estimators/pose/LocalPoseEstimator.kt`: exposes the processor settings, counters and listeners behind a lock.
- Test fixture `test/simulation`: `WalkingTrajectory` / `WalkingParameters` (step frequency 1.9 Hz, step length 0.737 m, bounce 0.02 m,
  boresight yaw, tilt 30°, analytic gait phase `φ = 2π s / L`), `WalkingWifiScenario.standard` (73.85 m, ~60 s, 6 turns, 5 s stop,
  fixes of 4 m every 3 s), `PositionFixSimulator`, `SensorStreamSimulator` + `ImuErrorModel.TYPICAL_PHONE`, `Metrics`, `HeadingAidingFixture`,
  `RecordingReader` / `RecordingReplay`; scenario tests under `test/simulation/scenarios` (`WalkingWifiScenariosTest`,
  `PositionFixScenariosTest`, `FloorConstraintScenariosTest`, `DeviceRecordingReplayTest`) are the model for the new ones.
- Docs: `docs/modules/ROOT/pages/*.adoc` (no PDR page), `docs/modules/ROOT/nav.adoc`, `CHANGELOG.md` `[Unreleased]`, `CLAUDE.md`
  "Known state". Precedents: `.archive/implementation_plan_59.md`, `_60.md`, `_61.md`, `_17.md`.
- Known limits that bound this work: heading is a consider state (Kalman attitude heading biased in the #58 scenarios, complementary
  attitude reads acceleration as tilt), the vertical bounce of a handheld walk is small (0.02 m), constant velocity is undetectable.
- Project type: `android-library` (Kotlin, Gradle, JUnit 4 + MockK); no UI change. Every code task uses the key `android`.

## Implementation steps

Conventions for every code task: KDoc complete (equations, parameters, assumptions, limits, references); member order per CLAUDE.md;
no allocation or copy per sample; time constants derived from `dt`, never per-sample factors; a test class that uses MockK adds
`@AfterClass` releasing mocks through `releaseMocks()`; tests are run by delegating to the `iru-gate-runner` agent with
`Skill({skill: "iru-android-test", args: "<selector>"})`, never in the main conversation.

### Group 1 — Independent building blocks. Parallelizable: yes

- [x] Task 1. Step detector _(android)_ — StepDetector 100% line, StepDetectorSettings 100%; no new Lint issues (group validated)
  - [x] Task 1.1. Create `main/processors/pose/pdr/StepDetectorSettings.kt` (data class + `DEFAULT_*` constants): low-pass time
    constant (s), minimum step interval (s, 0.25 default), maximum step interval (s), peak amplitude threshold (m/s², physical
    units) and adaptive-threshold fraction, gravity reference (as `StationarityDetectorSettings`), with `init` validation.
  - [x] Task 1.2. Create `StepDetector.kt`: `process(fx, fy, fz, timestampNs): Boolean` and `process(accelerometer
    measurement, timestampNs)`; high-pass/low-pass filtered specific-force norm (first-order filters with `α = dt/(τ+dt)`), peak
    detection with the minimum interval and amplitude threshold, outputs of the last step (`stepTimeNs`, `durationSeconds` τ,
    `forceVariance` σ_f² over the step, in a reusable result held by the detector); `stepCount`, `reset()`; NaN/backwards time
    handling like `StationarityDetector`.
  - [x] Task 1.3. Create `StepDetectorTest.kt` / `StepDetectorSettingsTest.kt`: defaults, validation, sinusoidal gait at 50/200/500 Hz
    gives the right step count and τ, no step below the amplitude threshold, minimum interval respected, reset, bad input.
- [x] Task 2. Ground-truth helpers for steps in the fixture _(android)_ — test fixture only (WalkingTrajectory, HandheldMotion), 40 tests pass; no new Lint issues (group validated)
  - [x] Task 2.1. In `test/simulation/WalkingTrajectory.kt` add `stepTimesSeconds()` (times at which the gait phase `φ = 2πk`
    inside the walking blocks, none during stops), the true step length and the true heading of the walking direction; add
    boresight and tilt variants constructors through `WalkingParameters` (already present) and tests in `WalkingTrajectoryTest.kt`.
  - [x] Task 2.2. Add handheld non-walking trajectories to `test/simulation` (`HandheldMotion.kt`): slow swing, rotate-in-place
    AR-style motion and tremor with translation, built on `Trajectory`; plus `HandheldMotionTest.kt`.
- [x] Task 3. Step length model and `c0` calibration _(android)_ — StepLengthModel 100%, StepLengthSettings 100%, StepLengthCalibrator 89.8% line; no new Lint issues (group validated)
  - [x] Task 3.1. Create `main/processors/pose/pdr/StepLengthModel.kt` and `StepLengthSettings.kt`: `Δr = c0 + c1/τ + c2·σ_f² + c3·θ`
    (Groves eq. 6.43 / 16.51) with consumer defaults (`c0` about 0.5 m, others from the literature, `c3 = 0`), variance of `c0`,
    `stepLength(durationSeconds, forceVariance, slopeRad)`.
  - [x] Task 3.2. Create `StepLengthCalibrator.kt`: scalar online estimate of `c0` from the walked distance (steps counted) between two
    position references (fixes) with a covariance, gated against outliers; unit tests with exact and noisy distances.
  - [x] Task 3.3. Tests `StepLengthModelTest.kt`, `StepLengthCalibratorTest.kt`: equation values, validation, convergence, large
    initial variance.
- [x] Task 4. Boresight angle estimator _(android)_ — BoresightEstimator 91.3%, BoresightSettings 80.8% line; no new Lint issues (group validated)
  - [x] Task 4.1. Create `main/processors/pose/pdr/BoresightEstimator.kt` and settings: scalar state `ψ_bh` with initial σ of π,
    updated from the direction of the filter's horizontal velocity (or of the displacement between steps) against the device heading;
    observable only when the device heading changes (turns), so the update gain follows the heading-change information and the
    variance stays large without turns; angle wrap-around handled.
  - [x] Task 4.2. Tests `BoresightEstimatorTest.kt`: walk along a line (variance unchanged), walk with turns (converges for true
    boresight 0°, 30°, 90°, −120°), wrap-around, reset.
- [x] Task 5. Horizontal velocity update in the filter _(android)_ — PoseErrorStateKalmanFilter 98.6% line, 13 new tests; no new Lint issues (group validated)
  - [x] Task 5.1. In `main/processors/pose/PoseErrorStateKalmanFilter.kt` add `updateHorizontalVelocity(alongNorth, alongEast,
    along measurement, acrossMeasurement, alongVariance, acrossVariance)` (2 scalar rows or one 2-row update in the walking frame,
    `H` on velocity north/east, innovation `δz = v̂ − v_pdr`) with the gain restricted to velocity and position states (consider
    states for heading as in `updateVerticalPosition`), Joseph form, `augmentation?.update` and `rangeOffsets?.updateBlock`, and an
    innovation statistic method for gating, allocation-free.
  - [x] Task 5.2. Create `PoseErrorStateKalmanFilterHorizontalVelocityTest.kt`: equals the dense equations restricted to the states,
    covariance stays symmetric positive semi-definite, along-track only, across-track only, interaction with augmentation (distance
    clones) and range offsets, validation.

### Group 2 — Activity state. Parallelizable: yes (single task; needs Task 1)

- [x] Task 6. Activity classifier _(android)_ — ActivityClassifier 98.7% line, ActivityClassifierSettings 100%, ActivityState 100% (18 tests pass); no new Lint issues (group validated)
  - [x] Task 6.1. Create `main/processors/pose/pdr/ActivityState.kt` (enum `AT_REST`, `WALKING`, `HANDHELD_MOTION`, `UNKNOWN`) and
    `ActivityClassifierSettings.kt` (minimum steps in a window, window length in seconds, cadence range 1.2 to 2.8 Hz, walking exit
    timeout, hysteresis).
  - [x] Task 6.2. Create `ActivityClassifier.kt`: input the `StationarityDetector` verdict (rest) and the `StepDetector` events; walking when
    the cadence is regular and in range for the minimum number of steps, falls back to HANDHELD_MOTION after the timeout without steps;
    enter/exit hysteresis (time based), `reset()`, no allocation per sample (Groves 16.1.10 context-adaptive moding).
  - [x] Task 6.3. Create `ActivityClassifierTest.kt` with walking, rest, and the handheld trajectories of Task 2.2 (no WALKING, step
    count zero), walking-to-rest and rest-to-walking transitions at 50/200/500 Hz.

### Group 3 — Settings. Parallelizable: yes (single task; needs Tasks 1, 3, 4, 6)

- [x] Task 7. `PedestrianSettings` and its builder _(android)_ — implemented, tests added; group validation pending
  - [x] Task 7.1. Create `main/processors/pose/pdr/PedestrianSettings.kt`: holds `StepDetectorSettings`, `StepLengthSettings`,
    `ActivityClassifierSettings`, boresight settings, integration parameters (along/across pseudo-measurement noise, noise inflation,
    gate confidence, minimum speed), `constantHeadingEnabled` and its threshold/noise, `estimateStepLength` and `estimateBoresight`
    flags; no-arg construction with documented defaults, validation, `copy`-style builder `PedestrianSettings.Builder` with setters
    for every group.
  - [x] Task 7.2. Create `PedestrianSettingsTest.kt`: defaults, builder round trip, every validation failure.

### Group 4 — Integration in the processor. Parallelizable: no — Tasks 8 to 10 edit `LocalPoseProcessor.kt`

- [x] Task 8. Option 1: velocity pseudo-measurement per step _(android)_ — LocalPoseProcessor 97.8% line (PedestrianState 96.7%), 16 tests in LocalPoseProcessorPedestrianTest; no Lint issues (group validated)
  - [x] Task 8.1. In `main/processors/pose/LocalPoseProcessor.kt` add the constructor parameter `pedestrianSettings: PedestrianSettings? =
    null`, a private `PedestrianState` holding the detector, classifier, step length model, calibrator and boresight estimator, and
    counters (`stepCount`, `pedestrianUpdateCount`, `rejectedPedestrianUpdateCount`, `activityState`), reset in `reset()` and
    rate-restart paths like the stationarity detector.
  - [x] Task 8.2. Add `applyPedestrianUpdate(drift, accelerometerMeasurement, timestamp, dt)` called after `applyZeroUpdates` in
    `processSample`: only while WALKING and not stationary; per detected step compute `Δr` and the speed `Δr/τ`, rotate to NED with the
    walking direction `ψ_nav + ψ_bh` (device heading from the attitude, boresight from Task 4), call
    `updateHorizontalVelocity` (along = speed, across = 0), gated like the position fixes, feed back; step length and `c0`
    calibration against the applied fixes; no update with `pedestrianSettings == null`.
  - [x] Task 8.3. Tests `LocalPoseProcessorPedestrianTest.kt`: off by default and identical results, counters, update only while walking,
    not at rest, rejection of an outlier step, synthetic constant-speed walk, `reset()`.
- [x] Task 9. Option 2: PDR position increment as prediction (comparison variant) _(android)_ — same files/coverage as Task 8; internal switch `pedestrianIntegrationMode`; no Lint issues (group validated)
  - [x] Task 9.1. Add an internal `PedestrianIntegrationMode { VELOCITY, POSITION_INCREMENT }` (test-only switch, not public API) and the
    position-increment path in `applyPedestrianUpdate`: horizontal position advanced by `Δr` along the walking direction at each step
    while walking, inertial mechanisation kept for attitude and vertical motion, with the covariance grown by the step-length error.
  - [x] Task 9.2. Tests for the increment path in `LocalPoseProcessorPedestrianTest.kt`.
- [x] Task 10. Constant-heading constraint _(android)_ — in PedestrianState/LocalPoseProcessor, tests active on straights and inactive in turns; no Lint issues (group validated)
  - [x] Task 10.1. Add the optional constraint (heading change over a window of `constantHeadingWindowSeconds` below
    `constantHeadingThresholdRad`): the across-track variance of Task 8 is reduced to `constantHeadingNoise`; heading itself is never
    corrected. Tests: active on straights, inactive in turns.

### Group 5 — Simulation evidence and device replay. Parallelizable: yes (distinct test files)

- [x] Task 11. Pedestrian scenario fixture _(android)_ — PedestrianScenarioSupport.kt (test fixture, exercised by PedestrianScenariosTest; added internal `boresightStandardDeviation` getter to LocalPoseProcessor); no secrets flagged
  - [x] Task 11.1. Add `test/simulation/scenarios/PedestrianScenarioSupport.kt`: runner on `WalkingWifiScenario.standard`
    (seeds 1 to 10, 50/200/500 Hz, `ImuErrorModel.TYPICAL_PHONE`, true and Kalman attitude, boresight 0° and 35°), metrics for step count
    error, step length error, horizontal drift as a percentage of the distance walked, fused RMS with fixes every 3 and 5 s.
- [x] Task 12. Scenario tests and comparison _(android)_ — PedestrianScenariosTest: 19 tests, 15 pass, 4 @Ignore'd (unmet criteria). Figures (simulation, TYPICAL_PHONE, seeds 1-10, rates 50/200/500 Hz, `PDR|` lines printed):
    - Step detector (true 100 steps): count error 0 at all rates; mean delay 0.029 s; length error +0.039 m with c0=0.64 (distance +5.2 %), -0.100 m with default c0 0.5 (-13.4 %). Processor walking steps 94 (6 lost recognising the gait).
    - Drift without Wi-Fi, true attitude, option 1 (mean final error / distance walked 73.85 m): off 3.13 / 1.81 / 1.84 % (rms 3.999 / 3.912 / 3.906 m); default c0 2.84 / 2.87 / 2.87 % (rms 2.78-2.90 m); true c0 0.63 / 0.65 / 0.66 % (rms 0.254 / 0.343 / 0.360 m); c0 estimated from 3 s fixes (0.642 m) 0.77 / 0.80 / 0.77 % (rms 0.81-0.85 m). Acceptance 1 met (< 5 %) at 50 / 200 / 500 Hz.
    - Kalman attitude, no fixes, option 1 true c0: drift 81.89 % (worst 181 %) / 4.59 % / 5.52 % at 50 / 200 / 500 Hz (rms 16.893 / 2.003 / 2.445 m; off 52.267 / 28.055 / 20.041 m): @Ignore'd.
    - Fused with fixes of 4 m, true attitude (fixes alone 5.745 m every 3 s, 6.021 m every 5 s), 50 / 200 / 500 Hz: every 3 s off 5.023 / 4.995 / 4.996, off+floor 4.998 / 4.972 / 4.971, option 1 1.024 / 1.037 / 1.038, option 1 + floor 1.017 / 1.029 / 1.029 (0.18 of alone, target 0.7 met); every 5 s off 7.240 / 7.209 / 7.218, option 1 1.068 / 1.083 / 1.083 (+floor same). Kalman every 3 s: alone 5.745, off 20.939 / 7.163 / 6.477, option 1 14.360 / 1.696 / 1.862. Acceptance 2 met with true attitude; Kalman at 50 Hz diverges.
    - Option 1 (velocity) vs option 2 (position increment): no fixes true attitude rms 0.254 / 0.343 / 0.360 vs 0.807 / 0.768 / 0.761 m (drift 0.63-0.66 % vs 1.75-1.91 %): option 1 better; no fixes Kalman 200 / 500 Hz 2.003 / 2.445 vs 2.503 / 2.219 m (50 Hz both diverge: 16.893 vs 27.654); with fixes every 3 s true attitude 1.024 / 1.037 / 1.038 vs 0.758 / 0.710 / 0.703 m and every 5 s 1.068 / 1.083 / 1.083 vs 0.726 / 0.676 / 0.664 m: option 2 better (about 30 %). Neither wins everywhere.
    - Constant heading: no fixes true attitude rms 0.256 / 0.346 / 0.362 vs 0.254 / 0.343 / 0.360 m without (slightly worse); Kalman 50 / 200 / 500 Hz 26.711 / 2.051 / 2.351 vs 16.893 / 2.003 / 2.445 m (mixed); with fixes every 3 s 0.964 / 0.981 / 0.981 vs 1.024 / 1.037 / 1.038 m (5 % better). Option 2 with constant heading no fixes true 0.740 vs 0.768 m (200 Hz).
    - Boresight 35 degrees, true attitude, estimation on: error 35.0 (10 s, sigma 180 deg, no turn yet) / 24.0 / 23.6 / 18.1 / 14.7 degrees rms at 10 / 20 / 30 / 45 / 59 s, sigma 5.8 deg at 59 s (over-confident), same at all rates; drift 7.0 % (rms 7.34 m) vs 3.4 % (rms 7.49 m) without estimating: @Ignore'd (two tests).
    - Handheld (slow swing, rotate in place, tremor, 3 rates, 2 seeds): 0 steps, 0 updates, displacement identical to the processor without PDR (difference 0): acceptance 3 met.
  - [x] Task 12.1. Create `PedestrianScenariosTest.kt`: step count and step length error, drift per distance walked without Wi-Fi after
    `c0` calibration (acceptance 1), fused error with fixes every 3 and 5 s against the fixes alone and against #59/#61 figures
    (acceptance 2), handheld motion gives zero steps and no change of the AR result (acceptance 3), boresight convergence (acceptance
    5), the option 1 versus option 2 comparison, the constant-heading comparison. Record every unmet criterion as an `@Ignore`d test
    asserting the correct behaviour; print the figures that go to the docs.
- [x] Task 13. Device recording replay check _(android)_ — new PedestrianRecordingReplayTest: device tests (pdr-line-20m, pdr-loop) SKIPPED by Assume (not measured on a device); simulated replay through the recording format passes (14 steps vs 18 true, 10.78 m vs 13.30 m true over 10 s)
  - [x] Task 13.1. Extend `test/simulation/scenarios/DeviceRecordingReplayTest.kt` (or add `PedestrianRecordingReplayTest.kt`) with a replay
    through `LocalPoseProcessor(pedestrianSettings)` of recordings named `pdr-line-20m` and `pdr-loop` under the test resources when
    present: step count and distance within the stated tolerance of the measured 20 m line and of the loop closure; the test is skipped
    (`Assume`) when the recordings are absent, documented as not measured on a device.

### Group 6 — Decision, cleanup and estimator wiring. Parallelizable: no — Task 14 depends on the kept variant

- [x] Task 14. Keep the winner, wire the estimator _(android)_ — decision and figures in the notes below
    - Decision: option 1 (velocity pseudo-measurement per step) kept; option 2 (position increment), `PedestrianIntegrationMode` and the internal switch removed. Rationale: no fixes true attitude rms 0.254 / 0.343 / 0.360 m (drift 0.63-0.66 %) against 0.807 / 0.768 / 0.761 m (1.75-1.91 %); it is a regular measurement of a filter state with an honest covariance and a gate and bounds the drift alone when fixes are late or absent; both options meet the criteria (drift below 5 %, fused 0.18 of the fixes alone against the 0.7 target). Cost: with fixes of 4 m every 3 s option 2 was about 30 % better (0.758 / 0.710 / 0.703 m against 1.024 / 1.037 / 1.038 m; every 5 s 0.726 / 0.676 / 0.664 against 1.068 / 1.083 / 1.083 m), recorded as a known limit. Kalman attitude was mixed (200 / 500 Hz 2.003 / 2.445 against 2.503 / 2.219 m, both diverge at 50 Hz).
    - Constant-heading constraint removed (no measurable help: no fixes true attitude 0.256 / 0.346 / 0.362 against 0.254 / 0.343 / 0.360 m, Kalman 26.711 against 16.893 m at 50 Hz, 5 % better only with fixes). `c0` calibration from fixes kept (drift 0.77 % against 0.65 % oracle and 2.87 % with the default c0).
  - [x] Task 14.1. Removed the losing variant, the internal switch and the constant-heading constraint (`PedestrianIntegrationMode.kt` deleted; `LocalPoseProcessor`, `PedestrianSettings` without the four `constantHeading*` settings and builder setters; `PedestrianScenarioSupport`, `PedestrianScenariosTest` (option comparison replaced by `noWifi_pedestrianUpdate_boundsTheDriftAgainstNone`, constant-heading tests removed), `LocalPoseProcessorPedestrianTest`, `PedestrianSettingsTest` updated). Decision and figures are in the KDoc of `LocalPoseProcessor.applyPedestrianUpdate` and the scenario test.
  - [x] Task 14.2. `LocalPoseEstimator`: `pedestrianSettings` parameter passed to every processor it builds, `stepCount`, `activityState`, `pedestrianUpdateCount`, `rejectedPedestrianUpdateCount` under the lock, class KDoc section; `LocalPoseEstimatorPedestrianTest` (6 tests: default off, counters with a gait, rest, missing filter settings, calibration rebuild, concurrent reads).
  - [x] Task 14.3. Whole `processors.pose` and `estimators.pose` unit tests, the pedestrian scenario and replay tests, and `:lib:lintDebug`: 732 tests, 12 skipped (the `@Ignore`d and `Assume`d ones), 0 failures; lint: no issues; results with `pedestrianSettings = null` unchanged (the existing `processors.pose` and `estimators.pose` suites pass untouched).

### Group 7 — Documentation. Parallelizable: yes (distinct files)

- [x] Task 15. KDoc audit of the new and edited classes _(android)_ — KDoc audit: all public members already documented; stale option 2 / constant-heading text removed from PedestrianSettings, LocalPoseProcessor, lib/module.md; compileDebugKotlin OK
  - [x] Task 15.1. Run `Skill({skill: "iru-kotlin-kdoc"})` over `main/processors/pose/pdr`, `PoseErrorStateKalmanFilter`,
    `LocalPoseProcessor` and `LocalPoseEstimator`; every public member documented with equations and limits.
- [x] Task 16. Antora page and changelog — pedestrian-dead-reckoning.adoc, nav, index, pose-estimators, whats-new, CHANGELOG, plus architecture, pose-error-state-filter, simulation-tests, performance-and-limits; docs build clean
  - [x] Task 16.1. Create `docs/modules/ROOT/pages/pedestrian-dead-reckoning.adoc` (model, step detector, activity state, step length
    equation, boresight, integration equations, observability, limits: phone in pocket, running, stairs, the simulation figures and
    "not measured on a device"), add it to `docs/modules/ROOT/nav.adoc`, and mention it in `index.adoc`, `pose-estimators.adoc` and
    `whats-new.adoc`.
  - [x] Task 16.2. Add the `CHANGELOG.md` `[Unreleased]` / Added entry for issue #62.
- [x] Task 17. Known-state record — CLAUDE.md PDR bullet added; iru-update-docs and iru-build-docs run (no warnings); no new secret flagged
  - [x] Task 17.1. Add the PDR bullet to the `CLAUDE.md` "Known state" section with the figures of Task 12 and the unmet criteria, as done for
    #59 to #61; run `/iru-update-docs` and build the docs (`/iru-build-docs`).
