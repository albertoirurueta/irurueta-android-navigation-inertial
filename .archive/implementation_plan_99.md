# Implementation plan: Kalman attitude at 50 Hz diverges while walking and the step model makes it worse

## Task summary

Issue #99 (aided 6DoF goal, follow-up of #81 and #62): in simulation (`WalkingWifiScenario.standard`, `TYPICAL_PHONE`,
seeds 1 to 10) with the Kalman attitude source at 50 Hz the horizontal position error at 60 s is 34.6 m without the
step model and 47.4 m with it (largest run 105 m), against 4.59 / 5.71 m without and 2.43 / 2.86 m with it at 200 / 500 Hz.
17 of the 94 step velocity updates are rejected by the gate at 50 Hz and none at 200 / 500 Hz. Without fixes (#62) the
drift with the step model is 81.89 % at 50 Hz (worst run 181 %) against 4.22 % and 5.14 %. The map yaw is fine at 50 Hz
(16.5 degrees rms at 30 s), so the fault is in tilt, velocity or position.

The issue asks to find out: which seeds diverge and when; whether the tilt of the Kalman attitude is already wrong at
50 Hz before the first rejected step update; whether the rejections are a cause or a symptom. Evidence so far points at the
rate dependence of `KalmanAbsoluteAttitudeProcessor` (the accelerometer and magnetometer measurement covariances are scaled
with `dt_ref / dt`, reference 50 Hz, `docs/modules/ROOT/pages/kalman-attitude.adoc` lines 270-276, #65), but this is a
hypothesis to measure, not a finding.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #99
Base branch: develop

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Measure first, then decide** (as in #81). Group 1 only adds measurement (test code, no production change). Group 2
  applies a decision rule written below, and records the measured numbers in tests, KDoc and docs. Nothing is tuned to make
  a figure pass; what still does not hold stays an `@Ignore`d test that asserts the correct behaviour (`CLAUDE.md`, "Testing").
- **Decision rule for Group 2.**
  - If the divergence comes from the attitude filter (tilt wrong before the first rejected step update, and a rate dependent
    gain or gate is the cause) and a change keeps 200 / 500 Hz figures (bit-identical or within the existing bounds of
    `KalmanAttitudeScenariosTest`/`AttitudeScenarios*`, and the #15, #32, #65 results), fix it in production.
  - If the rejections are a symptom of a position/velocity error that exists before them, or any fix degrades 200 / 500 Hz,
    do not change production: document the limit and a recommended minimum rate (acceptance criterion 2, second option).
- **No new setting unless the fix needs one** and then through the existing settings classes, not constructor overloads
  (`CLAUDE.md`, "API design"). Filter gains stay expressed as time constants derived from `dt`.
- **Acceptance bar of the target test is unchanged** (`on <= off` mean position error for every start yaw and rate). If it cannot
  be met it stays `@Ignore`d with the new figures, and the shortfall is reported in Task 7 rather than loosening it.
- **No new dependency, no technology assumptions.** Nothing here touches `irurueta-navigation-indoor`. Not measured on a device.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The cause of the 50 Hz divergence is identified and documented." | Task 1, Task 2, Task 6 |
| 2 | "`HeadingAidingScenariosTest.convergence_stepModel_kalmanAttitude_positionErrorIsNotAboveTheOneWithoutTheStepModel` passes without `@Ignore`, or the limit is documented with a recommended minimum rate." | Task 3, Task 4, Task 6 |
| 3 | "The `@Ignore`d 50 Hz test of `PedestrianScenariosTest` is re-measured." | Task 5 |
| 4 | derived: 200 / 500 Hz behaviour of the Kalman attitude and of the existing scenarios is unchanged (no regression), and the existing suites around the touched code pass. | Task 3, Task 7 |
| 5 | derived: KDoc, the Antora pages and the "Known state" of `CLAUDE.md` match the measured state. | Task 6 |

## Current code state

- Kalman attitude: `main/processors/attitude/KalmanAbsoluteAttitudeProcessor.kt` and `main/processors/attitude/kalman/`
  (accelerometer corrector with `REFERENCE_TIME_INTERVAL_SECONDS` = 50 Hz, magnetometer corrector scaled with the
  measurement interval since #65, `ProcessNoiseCovarianceMethod.PRECISE`, `PhiMatrixMethod`, external acceleration
  covariance estimation, `isAccelerometerCorrectionEnabled`). Docs: `docs/modules/ROOT/pages/kalman-attitude.adoc`.
- Pose and step model: `main/processors/pose/LocalPoseProcessor` (counters `pedestrianUpdateCount`,
  `rejectedPedestrianUpdateCount`), `main/processors/pose/pdr/` (`StepDetector`, `ActivityClassifier`, `StepLengthModel`,
  `PedestrianSettings`), `PoseErrorStateKalmanFilter.updateHorizontalVelocity` (gate 0.99).
- Simulation harness (`test/simulation`): `AttitudeRunner.kalmanAbsolute`, `Metrics`, `SensorStreamSimulator`, `ImuErrorModel`;
  `scenarios/HeadingAidingFixture.kt` (`Streams.attitudes(source)` computes the Kalman attitude once for all samples, line 287;
  `Source.KALMAN`), `scenarios/ScenarioSupport.kt` (`RATES_HZ`), `scenarios/PedestrianScenarioSupport.kt`.
- Tests that carry the issue:
  - `scenarios/HeadingAidingScenariosTest.kt:616` `convergence_stepModel_kalmanAttitude_positionErrorIsNotAboveTheOneWithoutTheStepModel`
    (`@Ignore`d, reason quotes 47.2 vs 33.8 m, 17 of 94 rejected); its helper `results(rate, Config)` fills `end.positionError`,
    `stepUpdates`, `rejectedStepUpdates` (line ~2678).
  - `scenarios/PedestrianScenariosTest.kt:175` `noWifi_kalmanAttitudeOracleStepLength_driftIsBelowFivePercentOfTheDistance`
    (`@Ignore`d: 81.89 % at 50 Hz, worst 181.16 %, 4.22 % / 5.14 % at 200 / 500 Hz).
- Precedents: `.archive/implementation_plan_81.md` (measure first, decide, record limits), `implementation_plan_62.md`
  (pedestrian dead reckoning), and the #65 commit `782f3943` (rate scaling of the magnetometer covariance).
- Language/stack: Kotlin, Android library (`lib/`), Gradle on JDK 21; unit tests are JUnit 4; scenario tests print figures
  with a `HEADING|` / `PDR|` prefix. Mocks must be released in `@AfterClass` (`releaseMocks()`); new test files follow the member
  ordering of `CLAUDE.md` (tests first, helpers, companion object).

## Implementation steps

### Group 1: measure the divergence (test code only) — Parallelizable: no — Task 2 extends the diagnostics file Task 1 creates

- [x] Task 1. Per-seed time series of the divergence at 50 / 200 / 500 Hz _(android)_ — `KalmanAttitudeWalkingDiagnosticsTest` (7 tests pass; test-only code, no production change; coverage N/A; Lint 0 issues, detekt/ktlint not wired); full `:lib:testDebugUnitTest` 9277 tests, 0 failures.
  - [x] Task 1.1. Create `test/simulation/scenarios/KalmanAttitudeWalkingDiagnosticsTest.kt` (tests first, helpers, companion).
    For each rate and seeds 1 to 10, run the heading-aiding walk (fixes of 4 m every 3 s, default `PoseFilterSettings`,
    pedestrian settings on and off, Kalman attitude) through the existing `HeadingAidingFixture`, and log per second:
    horizontal position error, speed error, the angle between the Kalman attitude's down axis and the true one (tilt error),
    heading error, and the cumulative accepted / rejected step updates (`HEADING|diag|...` lines).
  - [x] Task 1.2. Report which seeds diverge (position error above, say, 3 times the 200 Hz mean) and the time of the first
    divergence, the first rejected step update, and the first tilt error above 2 degrees. If a per-sample hook is needed, add it to
    the fixture without changing the existing results (the 10 seed × 3 rate results of the unchanged tests must be identical).
  - [x] Task 1.3. Assert only sanity (rows exist, figures finite) so the diagnostics are not an `@Ignore`d known-bug test.
- [x] Task 2. Isolate the cause _(android)_ — cause: tilt of the Kalman attitude at 50 Hz (wrong from 11.5 s, true tilt removes the divergence); decision 2.3: document the limit, no production change (see KDoc of the new test class).
  - [x] Task 2.1. Attitude only: with `AttitudeRunner.kalmanAbsolute` and `Metrics`, the tilt error over the walk at 50 / 200 / 500 Hz
    (no pose processor). Answers "is the tilt already wrong before the first rejected step update".
  - [x] Task 2.2. Substitution experiments on the same walk: (a) true attitude with the step model at 50 Hz (known good, #62);
    (b) Kalman attitude at 50 Hz with the true attitude's tilt and the Kalman heading, and the reverse; (c) the Kalman attitude at
    50 Hz with the accelerometer measurement covariance scaled as at 200 Hz, and with the external-acceleration gate disabled, by
    constructing the processor with different settings in the test (no production change); (d) the step update with the gate open
    versus default. Record which substitution removes the divergence.
  - [x] Task 2.3. Decide, with the decision rule above, between "fix in production" and "document the limit", and write the
    figures in the KDoc of the new test class (what was measured, seeds, rates, the conclusion). The decision is the output of this task.
  - [x] Task 2.4. Delegate running the new class to `iru-gate-runner` (`Skill({skill: "iru-android-test", args: "*.KalmanAttitudeWalkingDiagnosticsTest"})`), not inline.

### Group 2: act on the decision — Parallelizable: no — Tasks 4 and 5 depend on whether Task 3 changes production

- [x] Task 3. Fix in production, or leave production unchanged _(android)_
  - [x] Task 3.1. If the decision of Task 2.3 is "fix": change the identified gain, gate or scaling in
    `main/processors/attitude/KalmanAbsoluteAttitudeProcessor.kt` or `main/processors/attitude/kalman/` (the exact file and change
    come from Task 2). Keep it expressed as a time constant derived from `dt`, add a setter (not a constructor overload) only if a
    new parameter is unavoidable, keep behaviour bit-identical at 200 / 500 Hz where the cause does not apply, and update KDoc.
  - [x] Task 3.2. Unit tests for the changed behaviour (synthetic data, known trajectory) beside the existing ones of the touched
    class, and a regression check that the 200 / 500 Hz scenario figures of `KalmanAttitudeScenariosTest` and the heading-aiding
    Kalman rows do not move. Run them via `iru-gate-runner`.
  - [x] Task 3.3. If the decision is "document": make no production change and say so in the Task summary of the final report.
- [x] Task 4. Target test of the issue _(android)_ — @Ignore kept with new reason; new test `..._atLeast200Hz_...` passes (2.38 / 2.85 m on vs 4.14 / 5.74 m off at 200 / 500 Hz); test-only, coverage N/A.
  - [x] Task 4.1. Re-run `convergence_stepModel_kalmanAttitude_positionErrorIsNotAboveTheOneWithoutTheStepModel`. If it passes, remove
    its `@Ignore` and keep the printed figures. If it does not, keep the `@Ignore` and rewrite the reason with the new figures, the
    cause from Task 2 and the recommended minimum rate (from the measured rates), and add a short passing test that asserts the
    documented behaviour at 200 / 500 Hz only (`on <= off`), so the supported range is guarded.
  - [x] Task 4.2. Update the line in the class KDoc of `HeadingAidingScenariosTest` and any other test reason that quotes
    "47.2 m against 33.8 m" or "attitude diverges at 50 Hz" (search the tests and docs for these figures) to the new ones.
- [x] Task 5. Re-measure the 50 Hz test of `PedestrianScenariosTest` _(android)_ — @Ignore kept with new reason; new test `..._atLeast200Hz_...` passes with bound 6 % (4.22 / 5.14 %); test-only, coverage N/A.
  - [x] Task 5.1. Re-run `noWifi_kalmanAttitudeOracleStepLength_driftIsBelowFivePercentOfTheDistance` (`PedestrianScenariosTest.kt:175`)
    and record the new mean and worst drift at 50 / 200 / 500 Hz. Remove `@Ignore` only if it passes (drift below 5 % at the three
    rates); otherwise rewrite the reason with the new figures and the cause, keeping the heading-error explanation if it still
    applies at 200 / 500 Hz.
  - [x] Task 5.2. Update the quoted figures in the class KDoc of `PedestrianScenariosTest` and `PedestrianScenarioSupport` if they
    appear there.

### Group 3: documentation and final verification — Parallelizable: no — depends on the measured figures of Groups 1 and 2

- [x] Task 6. Documentation _(android)_
  - [x] Task 6.1. Document the cause and the figures: `docs/modules/ROOT/pages/kalman-attitude.adoc` (rate behaviour, the fix or the
    recommended minimum rate), the pedestrian page and `external-measurements.adoc` where the 50 Hz Kalman figures appear (search
    for `50 Hz` rows of Kalman), with the equations or data flow that explain the cause.
  - [x] Task 6.2. Update "Known state" of `CLAUDE.md` (the #62 and #81 limits that cite 81.89 % and 47.2 m at 50 Hz) so it matches the
    measured state. Reference #99.
  - [x] Task 6.3. Complete KDoc of every class touched in Tasks 1 to 5 (complete KDoc, including private members, per the code review
    preferences), and run `/iru-update-docs` for the pages above.
- [x] Task 7. Final verification _(android)_
  - [x] Task 7.1. Via `iru-gate-runner`: compile `:lib:compileDebugKotlin :app:compileDebugKotlin`, then the unit tests of
    `HeadingAidingScenariosTest`, `PedestrianScenariosTest`, `KalmanAttitude*` suites, `LocalPoseProcessor*` and the new diagnostics
    class; then the whole `:lib:testDebugUnitTest` once.
  - [x] Task 7.2. Check 80 % line coverage of new or changed production code, license headers and `:lib:lintDebug`; report anything that
    still does not hold and the figures against the issue's acceptance criteria.
