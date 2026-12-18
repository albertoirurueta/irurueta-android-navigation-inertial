# Implementation plan: Kalman attitude filter, accelerometer correction after a gap and measured noise profile

## Task summary

Two defects in the accelerometer path of the Kalman attitude filter, both left out of #90 (issue #65) because they change tilt behaviour:

1. `KalmanAccelerometerCorrector.correct()` computes `noiseScale = computeNoiseScale() * rateFactor()` with `rateFactor() = 0.02 / dt`. After
   a gap the factor is below 1 (0.022 after 0.9 s; gaps up to `maxTimeIntervalSeconds`, 1 s, are accepted), so it also cancels the
   inflation the innovation gate applied to an inconsistent sample (extra 0.5 m/s² on one sample: 0.0011° without a gap, 0.1617° after 0.9 s).
2. `SensorNoiseProfile.toKalmanNoiseParameters()` passes `accelerometerStandardDeviation` (one sample at the rate it was measured) as
   `accelerometerNoiseStandardDeviation`, which the processor reads as one sample at 50 Hz and scales by rate again. For white noise the
   per-sample variance grows with the rate, so the covariance ends up 4 times too large at 200 Hz and 10 times at 500 Hz.

Choices made on the user's behalf (both mirror what #90 did for the magnetometer):
- Accelerometer: `noiseScale = if (gateScale > 1.0) gateScale * max(rateScale, 1.0) else rateScale`, exactly as
  `KalmanMagnetometerCorrector` (lines 527-529). Rates below 50 Hz keep the reduced covariance when the gate does not inflate; the Joseph
  update keeps using the same `noiseScale`, so gain and covariance stay consistent.
- Noise profile: `sqrt(accelerometerPsd / KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS)`, then
  `accelerometerStandardDeviation`, then the processor default, using the existing `validOrNull`. Without a valid PSD the deviation is
  used as it is, which is only right if it was measured at 50 Hz (documented).
- No public API change: the property meaning "standard deviation of one sample at 50 Hz" stays.

Source: GitHub issue #91
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "After a 0.9 s gap, an inconsistent accelerometer sample does not get more weight because of the gap." | Task 1, Task 3, Task 5 |
| 2 | "The accelerometer noise parameter does not depend on the rate at which white noise was measured." | Task 2, Task 4 |
| 3 | "The tilt accuracy of the existing scenarios is kept at 50, 200 and 500 Hz." | Task 5 |
| 4 | derived: rates below 50 Hz still behave (a consistent sample below 50 Hz keeps the reduced covariance) | Task 1, Task 3 |
| 5 | derived: KDoc and the three Antora pages describe the new behaviour and any figure that changes | Task 6 |

## Current code state

Base package `com.irurueta.android.navigation.inertial`, Android library (Kotlin, Gradle Kotlin DSL, `lib/` + sample `app/`), JUnit4 + MockK.
- `lib/src/main/.../processors/attitude/kalman/KalmanAccelerometerCorrector.kt`: `correct()` at ~line 494 does `noiseScale = computeNoiseScale() * rateFactor()`;
  when `noiseScale != 1.0` it rebuilds `sa` with `(qab + ra) * (noiseScale - 1)` and its inverse; the Joseph update multiplies by `noiseScale`
  (~line 576). `rateFactor()` (~line 672) is `REFERENCE_TIME_INTERVAL_SECONDS / dt`, or 1.0 when `dt` is not positive and finite.
  `REFERENCE_TIME_INTERVAL_SECONDS = 0.02` is public in its companion.
- `.../kalman/KalmanMagnetometerCorrector.kt` (~line 527): the #90 pattern to copy; its test (`KalmanMagnetometerCorrectorTest`, around lines
  263-395) has the tests to mirror (default 0, scaled, below 50 Hz, gate against the unscaled covariance, after a gap at 1.0 s).
- `.../calibration/noise/SensorNoiseProfile.kt`: `toKalmanNoiseParameters()` (~line 115) already derives the magnetometer value from the PSD;
  the accelerometer line is `validOrNull(accelerometerStandardDeviation) ?: DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION`. Only caller:
  `estimators/attitude/KalmanAbsoluteAttitudeEstimator.kt:573` (`fromCalibration`; KDoc at ~line 523).
- Tests: `KalmanAccelerometerCorrectorTest`, `SensorNoiseProfileTest` (PSD cases ~lines 102-160), `simulation/scenarios/KalmanScenariosTest.kt`,
  `AttitudeScenariosTest`, `NoMagnetometerScenariosTest`, `PoseScenariosTest`, `PoseDriftScenariosTest`, calibration scenarios.
- Docs under `docs/modules/ROOT/pages`: `kalman-attitude.adoc` (`[[rate-scaling]]` ~line 261, already describes the magnetometer rule at ~line 291;
  parameter table ~line 435; defaults ~line 716), `noise-estimation.adoc` (~lines 339-346), `calibration-application.adoc` (~line 119),
  possibly `performance-and-limits.adoc` and `whats-new.adoc`.
- Precedent: `.archive/implementation_plan_65.md` (same fix for the magnetometer: corrector, processor wiring, tests, scenarios, docs).
- Mock rule (CLAUDE.md): a test class creating MockK mocks releases them in an `@AfterClass` calling `releaseMocks()`. Member ordering applies to
  edited files only where a member is added (tests first, then helpers, then companion).

## Implementation steps

### Group 1 (Parallelizable: yes — Task 1 and Task 2 edit different main files; Task 3 and Task 4 edit different test files)

- [x] Task 1. Do not let a rate factor below 1 cancel the gate inflation in `KalmanAccelerometerCorrector` _(android)_
  - Done: KalmanAccelerometerCorrector.kt; tests in KalmanAccelerometerCorrectorTest (3 new). Group validation: scoped attitude/estimator/calibration suites green.
  - [x] Task 1.1. In `correct()` replace `noiseScale = computeNoiseScale() * rateFactor()` with
    `val gateScale = computeNoiseScale(); val rateScale = rateFactor(); noiseScale = if (gateScale > 1.0) gateScale * max(rateScale, 1.0) else rateScale`
    (import `kotlin.math.max`). Keep the `if (noiseScale != 1.0)` block and the Joseph update unchanged. No allocation per sample.
  - [x] Task 1.2. Update the comment in `correct()`, the KDoc of `timeIntervalSeconds` and of `rateFactor()`, and the class KDoc ("the rate scaling"):
    the rate factor is applied on top of the gate, and a factor below 1 is not applied when the gate inflates.
- [x] Task 2. Derive the accelerometer noise parameter from the PSD in `SensorNoiseProfile.toKalmanNoiseParameters()` _(android)_
  - Done: SensorNoiseProfile.kt, KalmanAbsoluteAttitudeEstimator.kt KDoc.
  - [x] Task 2.1. Set `accelerometerNoiseStandardDeviation = validOrNull(accelerometerPsd)?.let { sqrt(it / KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS) } ?: validOrNull(accelerometerStandardDeviation) ?: DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION`.
  - [x] Task 2.2. Update the KDoc of `toKalmanNoiseParameters()` (accelerometer now like the magnetometer, fallback only right at 50 Hz), the `KalmanNoiseParameters`
    property docs (~line 182) and the `fromCalibration` KDoc in `KalmanAbsoluteAttitudeEstimator.kt` (~line 523) if they say "per sample".
- [x] Task 3. Unit tests of the corrector _(android)_
  - Done: 3 tests added; selectors run green.
  - Note: `noiseScale` is private in this corrector, so the tests check the resulting correction instead of its value.
  - [x] Task 3.1. In `KalmanAccelerometerCorrectorTest`, mirroring the magnetometer tests: an inconsistent sample after a 0.9 s gap gets the same
    (not larger) gain and correction as with no gap, and `noiseScale` equals the gate scale; a consistent sample at 20 Hz (`dt = 0.05`) and below
    keeps the covariance scaled by `0.02 / dt`; at 200 Hz and 500 Hz the existing scaling is unchanged; `timeIntervalSeconds = 0` unchanged.
  - [x] Task 3.2. Run the selector `*.KalmanAccelerometerCorrectorTest` and `*.KalmanAbsoluteAttitudeProcessorTest` through the `iru-gate-runner` agent.
- [x] Task 4. Unit tests of the noise profile _(android)_
  - Done: 3 tests added, 1 updated; selectors run green.
  - [x] Task 4.1. In `SensorNoiseProfileTest`: the same white noise measured at 50, 200 and 500 Hz (deviation `sqrt(S / τ)`, PSD `S`) gives the same
    `accelerometerNoiseStandardDeviation` (`sqrt(S / 0.02)`); without a valid PSD (null, NaN, negative, zero as in the existing `validOrNull` rule) the
    deviation is used; without either the processor default; update the existing assertions that expect the deviation when a PSD is present.
  - [x] Task 4.2. Run `*.SensorNoiseProfileTest` and the `KalmanAbsoluteAttitudeEstimator` tests through the `iru-gate-runner` agent.

### Group 2 (Parallelizable: yes — one task; depends on Group 1)

- [x] Task 5. Scenario and regression check _(android)_
  - Done: 2 scenarios in KalmanScenariosTest (both fail on the old code: gap 0.151 deg, profile bound); no figure of the existing scenarios changed; corrector 98.3% line / 84.6% branch, SensorNoiseProfile 100%; full suite 9062 tests green; lintDebug green.
  - [x] Task 5.1. In `KalmanScenariosTest` add a scenario with the issue's setup (still phone, ideal sensors, clean samples for 5 s, then one sample with an
    extra horizontal acceleration of 0.5, 1 and 2 m/s², no gap and 0.9 s gap, with and without magnetometer, 50 Hz) asserting the attitude error after a
    0.9 s gap is not larger than a small multiple of the no-gap error (issue: 0.1617° before, expected near the no-gap value).
  - [x] Task 5.2. Add a scenario in which a profile measured at 50, 200 and 500 Hz (via `SensorNoiseProfile` from the simulated noise) built with
    `KalmanAbsoluteAttitudeEstimator.fromCalibration`-equivalent parameters gives the same tilt error at the three rates (within a tolerance chosen from the run).
  - [x] Task 5.3. Rerun through `iru-gate-runner`: `KalmanScenariosTest`, `AttitudeScenariosTest`, `NoMagnetometerScenariosTest`, `PoseScenariosTest`,
    `PoseDriftScenariosTest`, `UncertaintyScenariosTest` and the calibration scenarios, at 50, 200 and 500 Hz. Record every figure that changes;
    if a bound fails, report it with its value instead of loosening it silently (an `@Ignore`d test only for a documented known limit).

### Group 3 (Parallelizable: no — documents the results of Group 2)

- [x] Task 6. KDoc and documentation _(untagged)_
  - [x] Task 6.1. `kalman-attitude.adoc`: in `[[rate-scaling]]` state that the accelerometer, like the magnetometer, does not apply a rate factor below 1
    when the gate inflates the noise, with the measured table of Task 5.1; update the parameter table row of `accelerometerNoiseStandardDeviation` if needed.
  - [x] Task 6.2. `noise-estimation.adoc` (~line 339-346) and `calibration-application.adoc` (~line 119): `toKalmanNoiseParameters()` derives the accelerometer value
    from the PSD (`σ = sqrt(S / 0.02)`), with the fallback and its limit.
  - [x] Task 6.3. Update any figure that changed in `performance-and-limits.adoc` and add an entry to `whats-new.adoc`; update the "Known state" lines of
    `CLAUDE.md` only if a figure quoted there changed.
  - [x] Task 6.4. Run `/iru-update-docs` and `./gradlew :lib:lintDebug` at the end; check license headers on edited files.
    - Note: `/iru-update-docs` was not run; the four pages were edited by hand.
