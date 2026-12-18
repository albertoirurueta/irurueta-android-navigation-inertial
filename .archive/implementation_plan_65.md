# Implementation plan: Kalman attitude filter, magnetometer correction scaled with the sample rate

## Task summary

The heading correction of the Kalman attitude filter (`KalmanAbsoluteAttitudeProcessor`) gets stronger as the sample
rate rises: the magnetometer measurement covariance `rm = σ²·I` of `KalmanMagnetometerCorrector` is per sample and
unscaled, so at 500 Hz the filter applies ten times as many updates per second as at 50 Hz with the same weight each.
The accelerometer corrector already multiplies its covariance by `REFERENCE_TIME_INTERVAL_SECONDS / dt` (reference
50 Hz). This violates the CLAUDE.md rule that filter gains are derived from `dt`. Evidence (`NoMagnetometerScenariosTest`,
15 µT for 5 s on a still phone): largest heading error 2.24° / 4.97° / 9.28° at 50 / 200 / 500 Hz (1.47° / 2.83° / 4.92° at
30 µT), against a complementary filter that gives the same error at every rate.

Choices made on the user's behalf:
- Scale `rm` with the sample rate exactly as the accelerometer covariance (`Δt_ref / Δt`, `Δt_ref = 0.02 s`), instead of
  a noise density: it reuses the existing constant and convention, keeps `magnetometerNoiseStandardDeviation` meaning "one
  sample at 50 Hz" (no change of the default or of the public meaning at 50 Hz), and keeps the two corrections consistent.
- The innovation gate keeps testing the residual against the per-sample (unscaled) covariance, as the accelerometer
  corrector does (`noiseScale = computeNoiseScale() * rateFactor()`); the rate factor is applied on top of it.
- `timeIntervalSeconds` defaults to 0.0 on the magnetometer corrector and the factor is then 1.0 (unscaled), so direct
  users of the corrector and the existing corrector tests keep their behaviour.

Source: GitHub issue #65
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Scale `rm` with the sample rate the same way as the accelerometer covariance (reference 50 Hz), or derive it from a noise density, and document the choice in the KDoc and `kalman-attitude.adoc`." | Task 1, Task 2, Task 6 |
| 2 | "Add a scenario asserting the heading error under a disturbance is about the same at 50, 200 and 500 Hz" | Task 4 |
| 3 | "check that the undisturbed heading accuracy (0.2 to 0.4°) is kept" | Task 4 |
| 4 | "Update the figures in `performance-and-limits.adoc` (\"Heading drift and disturbance without the magnetometer\") and the bounds of `NoMagnetometerScenariosTest`." | Task 5, Task 6 |
| 5 | derived: at a given `dt` the magnetometer measurement covariance used for the gain equals `σ²·Δt_ref/Δt`, and is unchanged when `timeIntervalSeconds` is 0 | Task 1, Task 3 |

## Current code state

Base package `com.irurueta.android.navigation.inertial`, under `lib/src/main/java/.../processors/attitude`:
- `kalman/KalmanMagnetometerCorrector.kt`: `magnetometerNoiseStandardDeviation` setter (~line 87) rebuilds the private
  `rm = σ²·I` (~line 323). `correct()` builds `sm = H P Hᵀ + rm`, inverts it, computes the residual, then
  `noiseScale = computeNoiseScale()` (Mahalanobis gate, 99% chi-squared 3 dof = 11.34); when `noiseScale > 1.0` it
  inflates `scaledRm = rm·noiseScale`, rebuilds `sm` and `invSm`. `scaledRm` is also used in the Joseph covariance update.
  It has no `timeIntervalSeconds` and no rate scaling. Companion has `INNOVATION_GATE` and the default σ (0.5e-6 T).
- `kalman/KalmanAccelerometerCorrector.kt`: `timeIntervalSeconds` property, `rateFactor()` (~line 672, `REFERENCE_TIME_INTERVAL_SECONDS / dt`
  or 1.0 when `dt` is not positive and finite), `noiseScale = computeNoiseScale() * rateFactor()` (~line 495) and the public
  `REFERENCE_TIME_INTERVAL_SECONDS = 0.02` in its companion.
- `KalmanAbsoluteAttitudeProcessor.kt`: `correctAccelerometer()` (~line 1479) sets `accelerometerCorrector.timeIntervalSeconds`;
  `correctMagnetometer()` (~line 1533) does not set anything for time. KDoc "Assumptions and limits" (~line 102) lists the
  accelerometer scaling only.
- Tests: `lib/src/test/.../processors/attitude/kalman/KalmanMagnetometerCorrectorTest.kt`,
  `.../KalmanAccelerometerCorrectorTest.kt` (pattern for rate-scaling tests), `.../KalmanAbsoluteAttitudeProcessorTest.kt`,
  `.../simulation/scenarios/NoMagnetometerScenariosTest.kt` (disturbed scenario at 15 µT and 30 µT; bounds
  `DRIFT_BOUND_DEG`, `DISTURBANCE_RUN_DRIFT_BOUND_DEG`, `STRONG_DISTURBANCE_KALMAN_BOUND_DEG`, test
  `strongDisturbance_kalmanWithMagnetometerBeatsWithoutOnlyAtLowRate`; every run prints `HEADING_DISTURBANCE|...`).
- Docs under `docs/modules/ROOT/pages`: `kalman-attitude.adoc` (rate scaling section `[[rate-scaling]]` ~line 261, magnetometer update
  ~line 336, parameter table ~line 412, defaults ~line 685), `performance-and-limits.adoc` (magnetic disturbance paragraphs ~lines
  374 and 406, device procedure table ~line 514).
- Mock rule (CLAUDE.md): a test class creating MockK mocks releases them in an `@AfterClass` calling `releaseMocks()`.
- Member ordering rule (CLAUDE.md) applies to edited files only where a member is added (properties first, public before private).

## Implementation steps

### Group 1 (Parallelizable: no — Task 2 and Task 3 depend on the corrector change of Task 1; Task 3 edits the corrector's test file)

- [x] Task 1. Rate-scale the magnetometer measurement covariance in `KalmanMagnetometerCorrector` _(android)_ — done: KalmanMagnetometerCorrector.kt (100% line / 75% branch unit coverage, Lint 0 issues).
  - [x] Task 1.1. Add public `var timeIntervalSeconds: Double = 0.0` (documented as the interval since the previous sample, used to scale the
    measurement covariance with the sample rate; 0 or non-finite means unscaled) placed with the other public properties.
  - [x] Task 1.2. Add `private fun rateFactor(): Double` mirroring `KalmanAccelerometerCorrector.rateFactor()` and reference
    `KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS` (do not duplicate the constant). Document why (information per second constant; magnetic
    disturbances are correlated in time, so sampling faster adds no information).
  - [x] Task 1.3. In `correct()` compute `noiseScale = computeNoiseScale() * rateFactor()` after the gate, which still uses the unscaled `sm`/`invSm`;
    rebuild `sm`/`invSm` and `scaledRm` whenever `noiseScale != 1.0` (also when below 1.0 at rates under 50 Hz), so the gain and the Joseph update use
    the same scaled covariance. No allocation per sample.
  - [x] Task 1.4. Update the class KDoc and the `magnetometerNoiseStandardDeviation` KDoc: it is the standard deviation of one sample at 50 Hz.
- [x] Task 2. Propagate the time interval from `KalmanAbsoluteAttitudeProcessor` _(android)_ — done: KalmanAbsoluteAttitudeProcessor.kt (97% line coverage, Lint 0 issues).
  - [x] Task 2.1. In `correctMagnetometer()` set `magnetometerCorrector.timeIntervalSeconds = timeIntervalSeconds`.
  - [x] Task 2.2. Update the "Assumptions and limits" KDoc and the `magnetometerNoiseStandardDeviation` KDoc: the magnetometer covariance is scaled with the sample rate
    (reference 50 Hz) like the accelerometer one.
- [x] Task 3. Unit tests of the corrector and the processor wiring _(android)_ — done: 6 corrector tests + 1 processor wiring test; 75 tests in the 3 selectors pass.
  - [x] Task 3.1. In `KalmanMagnetometerCorrectorTest` (tests first, then helpers, then companion): with the same inputs, the gain and the corrected
    covariance at `timeIntervalSeconds = 0.002` (500 Hz) equal those obtained with an unscaled corrector whose σ is `σ·sqrt(10)`; at 0.02 s equal the
    unscaled result; at 0 / NaN / negative equal the unscaled result; the innovation gate decision is unaffected by the interval.
  - [x] Task 3.2. In `KalmanAbsoluteAttitudeProcessorTest` add a test that processing the same disturbed magnetometer sample sequence resampled at 50 and 500 Hz
    gives a heading correction of the same order (the existing wiring tests keep passing; fix any that asserted the unscaled behaviour at non-50 Hz rates).
  - [x] Task 3.3. Run the touched tests with the `iru-gate-runner` agent: selector `*KalmanMagnetometerCorrectorTest`, `*KalmanAbsoluteAttitudeProcessorTest`, `*KalmanAccelerometerCorrectorTest`.

### Group 2 (Parallelizable: no — measures the behaviour produced by Group 1 and the docs quote its figures)

- [x] Task 4. Add the rate-invariance scenario to `NoMagnetometerScenariosTest` _(android)_ — done: NoMagnetometerScenariosTest (3 new/renamed tests; 15 uT 2.24/2.31/2.28 deg, 30 uT 1.47/1.54/1.51 deg, undisturbed final 0.32-0.34 deg); test-only changes, scenario package passes.
  - [x] Task 4.1. New test (named after the behaviour, e.g. `disturbance_kalmanWithMagnetometer_headingErrorSimilarAtAllRates`): 15 µT for 5 s on a still phone at 50, 200 and 500 Hz,
    assert the largest heading error differs by at most a factor (choose from the measured figures, e.g. max/min below 1.5) and stays below a bound; print the
    `HEADING_DISTURBANCE|...` figures.
  - [x] Task 4.2. New test (or extension) with no disturbance: the Kalman heading with magnetometer stays within 0.2 to 0.4° (use a measured bound, the issue states 0.2 to 0.4°) at 50 / 200 / 500 Hz.
  - [x] Task 4.3. Run the scenario tests with `iru-gate-runner` (selector `*NoMagnetometerScenariosTest`), record the new figures at 15 µT and 30 µT.
- [x] Task 5. Update the bounds and comments of `NoMagnetometerScenariosTest` _(android)_ — done: strong bound 6.0 -> 2.0, test renamed `...BeatsWithoutAtAllRates`; KalmanScenariosTest Suh reference now uses the rate-scaled sigma (KalmanScenariosTest + NoMagnetometerScenariosTest pass).
  - [x] Task 5.1. Adjust `STRONG_DISTURBANCE_KALMAN_BOUND_DEG`, the KDoc figures (1.47 deg at 50 Hz etc.) and the measured-bound comments to the new numbers; re-evaluate
    `strongDisturbance_kalmanWithMagnetometerBeatsWithoutOnlyAtLowRate` (its name and assertions encode the rate dependence: if it no longer holds, assert the new, rate-independent
    behaviour and rename). Keep bounds as measured bounds with margin; do not weaken other tests.
  - [x] Task 5.2. Run the other scenario classes that use the Kalman filter with magnetometer (search `AttitudeRunner.kalman` in `simulation/scenarios`) with `iru-gate-runner`; fix any bound that moved
    for a documented reason.

### Group 3 (Parallelizable: no — documents the final figures of Group 2)

- [x] Task 6. Documentation (Antora and KDoc review) — done: kalman-attitude.adoc, performance-and-limits.adoc; CLAUDE.md needs no change; attitude/scenario tests, compile and lint pass.
  - [x] Task 6.1. `docs/modules/ROOT/pages/kalman-attitude.adoc`: extend the rate-scaling section to the magnetometer (equation `R_m' = R_m · Δt_ref/Δt`, innovation gate on the unscaled covariance, why), update the
    magnetometer update description (~line 336) and the `magnetometerNoiseStandardDeviation` row (~line 412, "standard deviation of one sample at 50 Hz"), and the defaults note (~line 685).
  - [x] Task 6.2. `docs/modules/ROOT/pages/performance-and-limits.adoc`: update the magnetic disturbance figures (~lines 374 and 406) and the "Known state" limits with the new 50 / 200 / 500 Hz results; remove the statement that the heading error grows with the rate.
  - [x] Task 6.3. Update the `CLAUDE.md` "Known state" only if it mentions this rate dependence (check with a grep for `rate`/`magnetometer`; the current text does not).
  - [x] Task 6.4. Run `/iru-update-docs`, then the whole attitude unit test set, `:lib:compileDebugKotlin` and `:lib:lintDebug` through `iru-gate-runner`.
