# Implementation plan: heading aiding with the Kalman and complementary attitude sources

## Task summary

Issue #81 (part of the aided 6DoF goal #55, follow-up of #58) asks to make heading aiding usable with the attitude
sources of a real device. With the Kalman attitude the map yaw is biased and its reported sigma does not cover the error
(27.5 to 36.0 degrees rms at 30 s, 0.55 / 0.55 / 0.825 of 40 seeds aligned below 45 degrees at 50 / 200 / 500 Hz); with the
complementary attitude it does not converge (131 to 157 degrees rms). The cause recorded in #58: both attitude filters
take the acceleration of walking as tilt, so the inertial track of the 6.5 to 15.5 s before the alignment is 9 to 36 m
off, and the rigid fit of the coarse initialisation (`MapYawInitializer`) is taken from that track. The error is in no
covariance.

The issue proposes: (1) measure heading aiding with `LocalPoseEstimator.maxTiltCorrectionPauseSeconds` enabled and with
shorter initialisation windows; (2) decide from that: fix it for the Kalman source and either support or explicitly
reject the complementary one.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #81
Base branch: develop

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Measure first, then decide.** The tasks of group 1 only add measurement (no production change). Groups 2 and 3 are
  written with the decision rule that selects between the options, and the numbers that were measured are recorded in the
  tests, KDoc and docs. Nothing is tuned to make a figure pass; what still does not hold stays an `@Ignore`d test that
  asserts the correct behaviour (`CLAUDE.md`, "Testing").
- **The existing harness cannot exercise the pause.** `HeadingAidingFixture.Streams.attitudes(source)` computes the
  attitude of each source once, for all samples, before the processor exists, whereas the pause is driven by
  `LocalPoseProcessor.isStationary` (as `LocalPoseEstimator` does at `estimators/pose/LocalPoseEstimator.kt:1996`, and
  as `DistanceScenariosTest` does at line ~347). Group 1 therefore adds a closed-loop attitude source to the
  heading-aiding run: the Kalman attitude is advanced sample by sample inside the run loop and its
  `isAccelerometerCorrectionEnabled` is set from `TiltCorrectionPause.update(processor.isStationary, ...)`.
- **Pause is a Kalman-only mechanism today.** `KalmanAbsoluteAttitudeProcessor.isAccelerometerCorrectionEnabled` exists;
  the complementary filter has no such switch (to be confirmed in Task 2). Task 2 evaluates whether an equivalent is
  cheap and safe for the complementary filter; otherwise the complementary source is rejected with heading aiding.
- **Where a rejection would live.** `LocalPoseProcessor` receives an attitude and does not know its source, so a
  rejection of the complementary source can only be in `LocalPoseEstimator` (it owns `AttitudeSource` and the
  filters). It would be a validation at construction, with a documented reason (no setter, per `CLAUDE.md` "API design").
- **Acceptance bars are the existing ones.** The tests to un-`@Ignore` keep their assertions (yaw error below 3 times the
  information bound, consistent with the reported sigma, and the 45 degree / 95% decision rule). If the measurement shows
  they cannot be met, the tests stay `@Ignore`d with the new figures and the shortfall is reported to the user in Task 7
  instead of loosening a threshold silently. The issue's 5 degrees is not an acceptance criterion (the information bound of
  these fixes is 9.77 degrees at 30 s).
- **No new dependency, no technology assumptions.** Nothing here touches `irurueta-navigation-indoor`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`HeadingAidingScenariosTest.convergence_kalmanAttitude_…` and `initialisation_kalmanAttitude_…` pass without their `@Ignore`." | Task 1, Task 2, Task 3, Task 4 |
| 2 | "`convergence_complementaryAttitude_…` passes, or the complementary source is rejected with heading aiding and the test is removed." | Task 2, Task 5, Task 6 |
| 3 | derived: the measurement of the issue's proposed work (pause enabled, shorter initialisation windows) is recorded with its figures in the tests' documentation and the docs. | Task 2, Task 7 |
| 4 | derived: every change is documented (KDoc and the Antora pages) and the known limits in `CLAUDE.md` match the measured state. | Task 7 |
| 5 | derived: with `HeadingAidingSettings` and the pause both off the behaviour is bit-identical to today. | Task 3, Task 4 |

## Current code state

- Heading aiding (#58): `processors/external/HeadingAidingSettings.kt` (`initDistanceMeters` 8, `maxInitialYawStandardDeviationRad`
  0.5, `initBufferCapacity`, `aidingTimeoutSeconds`, `estimateHeadingDrift`, `useMagneticHeading`, `alignmentKnown`, ...),
  `HeadingAidingState` (`UNALIGNED`, `ALIGNED`, `LOST`), `MapAlignment`, `MapYawInitializer` (closed-form weighted 2D rigid
  fit), and the built-in updater in `processors/pose/LocalPoseProcessor.kt` that applies position fixes with
  `PoseErrorStateKalmanFilter.updatePosition` and routes the heading correction to `attitudeCorrection`.
- Pause (#53): `processors/pose/TiltCorrectionPause.kt` (internal, `update(stationary, timestamp, maximumSeconds)`, never
  pauses before the first rest, pauses at most `maximumSeconds` after the last rest) and
  `LocalPoseEstimator.maxTiltCorrectionPauseSeconds` (`estimators/pose/LocalPoseEstimator.kt:619`, default 0.0 = off) which
  sets `kalman.isAccelerometerCorrectionEnabled` (line ~1996). Not tried with heading aiding. Note the pause can only start
  after a first rest, and the walking scenario starts at rest, so the pause covers the first walk.
- Harness: `test/simulation/scenarios/HeadingAidingFixture.kt` (`Source` TRUE / KALMAN / COMPLEMENTARY, `FixNoise`,
  `Streams` with precomputed attitudes), `HeadingAidingScenariosTest.kt` (1,616 lines; `run(...)` at ~985 builds a
  `LocalPoseProcessor` with `HeadingAidingSettings`, `campaign()` / `alignmentCampaign()` gather runs per rate and seed,
  `convergence(source)`, `decisionRuleFailures(source, noise)`), `HeadingHypothesisBankScenariosTest.kt` (earlier negative
  evaluation), `DistanceScenariosTest.kt` (pattern for the pause in a closed loop).
- `@Ignore`d tests this issue targets in `HeadingAidingScenariosTest.kt`: `convergence_kalmanAttitude_yawErrorIsBelowThreeTimesTheInformationBoundAndConsistent`
  (~193), `convergence_complementaryAttitude_yawErrorIsBelowThreeTimesTheInformationBoundAndConsistent` (~214),
  `initialisation_kalmanAttitude_yawErrorAtAlignmentIsBelow45DegreesInAtLeast95PercentOfTheSeeds` (~623). Also related and
  not required: the true-attitude ones (~174, ~610), and `convergence_defaultGateOfTheFixes_kalmanAttitude_...` (~280).
- Docs: `docs/modules/ROOT/pages/pose-estimators.adoc` (`#heading-aiding`, `#heading-limits`),
  `external-measurements.adoc`, `simulation-tests.adoc` (`#heading-aiding`), `whats-new.adoc`; KDoc of
  `HeadingAidingSettings` ("Measured accuracy") and the `HeadingAidingScenariosTest` class comment ("Outcome"); `CLAUDE.md`
  "Known state" (#58 and #53 bullets).
- Related archived plans: `.archive/implementation_plan_58.md` (structure and decisions of the aiding), `_53.md` (pause),
  `_59.md`, `_62.md` (PDR may give a better pre-alignment track; not in scope, not measured here).
- Stack: Kotlin, Android library (`lib/`), Gradle Kotlin DSL, JUnit4 + Robolectric, MockK. No UI is involved.

## Implementation steps

### Group 1: measurement harness and measurement (Parallelizable: no — Task 2 uses the run mode Task 1 adds in the same test file)

- [x] Task 1. Add a closed-loop attitude source with the tilt pause to the heading-aiding run _(android)_ — `HeadingAidingFixture.Streams.simulatedSamples` and `Config.tiltPauseSeconds` / `pauseArmedAtStart` in `HeadingAidingScenariosTest.run`, sanity test `run_tiltPause_...`; validated: HeadingAidingScenariosTest and HeadingHypothesisBankScenariosTest pass; test-only change, no production coverage applicable, Lint unaffected. Finding: the walk starts moving at once, the detector is never stationary before the first stop (20 to 35 s), so an unarmed pause does nothing before the alignment; `pauseArmedAtStart` simulates a start at rest.
  - [x] Task 1.1. In `test/simulation/scenarios/HeadingAidingFixture.kt` add to the run configuration (`Config` of
    `HeadingAidingScenariosTest`, or a new field in the fixture) a `tiltPauseSeconds: Double = 0.0` option. Semantics: `0.0` keeps
    the precomputed `streams.attitudes(source)` (bit-identical to today); a positive value makes `run(...)` build the Kalman
    absolute processor (`AttitudeRunner.kalmanAbsolute(KalmanAbsoluteAttitudeProcessor(useMagnetometer = true))`, keep a reference
    to the underlying processor) and advance it per sample inside the loop, setting
    `kalman.isAccelerometerCorrectionEnabled = !pause.update(processor.isStationary, sample.timestampNs, tiltPauseSeconds)` before
    `process(sample)`, exactly as `DistanceScenariosTest` does. `TiltCorrectionPause` is `internal` and the test source set is in the
    same module, so no visibility change is needed.
  - [x] Task 1.2. Make the shared `Streams` samples reachable from `run(...)` (it currently only has the decoded arrays). Expose the
    underlying `SimulatedSample` list read-only, or move the closed-loop attitude into `Streams` as `closedLoopKalmanAttitude(pauseSeconds, processorProvider)`. Keep
    `Streams.attitudes(source)` and its cache unchanged so the existing tests do not change.
  - [x] Task 1.3. A unit-level sanity test in `HeadingAidingScenariosTest` (or a small test class beside the fixture):
    `tiltPauseSeconds = 0.0` gives exactly the same `RunResult` (yaw error at 30 s, alignment time) as the cached run for one seed
    and rate, and a positive value changes it.
- [x] Task 2. Measure heading aiding with the pause and with shorter initialisation windows _(android)_
  - [x] Task 2.1. Add a measurement test `convergence_tiltPauseAndInitialisationWindows_isMeasuredForTheKalmanAttitude` to
    `HeadingAidingScenariosTest` (it asserts only what always holds: every seed aligned, no exception, finite figures) that prints
    `HEADING|pause|...` lines (the existing `line(...)` / `initialisationLine(...)` helpers) for: `tiltPauseSeconds` in 0 (off), 2, 4, 6,
    10; `initDistanceMeters` in 8 (default), 6, 4; `maxInitialYawStandardDeviationRad` 0.5 (default) and 0.35; `initBufferCapacity` default and a
    smaller one that bounds the fit to the last 6 to 9 s; rates 50 / 200 / 500 Hz; `FixNoise.INDEPENDENT` seeds (40 for the
    initialisation, the usual set for the convergence). Report, per cell: alignment time, yaw error at alignment, share below
    45 degrees, yaw error rms at 30 s and 60 s, share within 2 sigma, mean horizontal position error, count of seeds that never align.
  - [x] Task 2.2. In the same test, measure the track error before the alignment (inertial track against the truth at the fixes used by
    the fit, rms and maximum, in metres) with and without the pause, to confirm that the pause is what removes the cause recorded in #58.
    - Done (validated: HeadingAidingScenariosTest and HeadingHypothesisBankScenariosTest pass; test-only change, no production coverage applicable, Lint unaffected): test `convergence_tiltPauseAndInitialisationWindows_isMeasuredForTheKalmanAttitude` (66 cells, 773 s). Findings: the walk starts moving at once so the pause never arms before the first stop (unarmed pause = identical alignment); an ARMED Kalman pause is no better (31 to 53 degrees at 30 s; corrected after review: the first measurement, 100 to 138 degrees, paused from the first sample, when the covariance has not converged and the magnetometer update corrupts the tilt; it now starts after 2 s and the grid has 10 cells); the complementary filter has a cheap switch (gate on `isTiltReliable`) and with an armed pause it converges (22 deg at 30 s); `initDistanceMeters` 8/6/4 gives identical results. Raw lines: scratchpad `pause.table`.
  - [x] Task 2.3. Measure the complementary attitude with the same grid, and determine from the source
    (`processors/attitude/...`, the complementary filter used by `AttitudeRunner.complementary`) whether it has, or can cheaply get, an
    equivalent of `isAccelerometerCorrectionEnabled` without altering its default behaviour. Record the finding as a comment in the test.
  - [x] Task 2.4. Run the new measurement (and only it) through the `iru-gate-runner` agent (`Skill iru-android-test`, selector
    `*.HeadingAidingScenariosTest`), capture the printed `HEADING|pause|` table, and keep the figures: they are the input of Task 3 and Task 5 and
    of the documentation of Task 7. The suite is slow: run the selector in the background.

### Group 2: the Kalman source (Parallelizable: no — Task 3 and Task 4 depend on the decision from Group 1, and Task 4 uses the API Task 3 adds)

- [x] Task 3. Fix the track before the alignment for the Kalman source, chosen from the measurement _(android)_
  - [x] Task 3.1. (Option 3 chosen: figures in pause.table; production code unchanged.) Decision rule (record the figures in the KDoc of the setting that is chosen): pick the smallest change that makes the Kalman
    cells pass the criteria with the 3 rates, in this order of preference:
    1. `maxTiltCorrectionPauseSeconds` alone (already public, opt-in): then only document that heading aiding should be used with it, and
       decide whether `LocalPoseEstimator` should default it to a positive value, but only while the heading aiding state is `UNALIGNED` (a pause
       after the alignment is not needed to fix the track), with `0.0` still meaning off. A default that changes the behaviour of estimators
       without heading aiding is not acceptable (acceptance 5).
    2. Shorter windows in `HeadingAidingSettings` (new defaults of `initDistanceMeters`, `maxInitialYawStandardDeviationRad`,
       `initBufferCapacity`) combined with the pause. Changing defaults of a data class in `HeadingAidingSettings.kt` requires updating the
       tests that assert default values (`test/processors/external/HeadingAidingSettingsTest.kt`).
    3. If neither reaches the criteria: keep the production code unchanged, update the `@Ignore` messages with the new measured figures and
       report it in Task 7 (do not loosen a threshold).
  - [x] Task 3.2. (Not applicable: option 3, no production change.) Implement the chosen option in `main/estimators/pose/LocalPoseEstimator.kt` (the pause is applied there, around the
    existing `tiltCorrectionPause.update(...)` call at ~1996: for option 1, make the effective pause seconds depend on
    `headingAidingState`, read under `lock`; no allocation per sample) and/or `main/processors/external/HeadingAidingSettings.kt`
    (option 2). Complete KDoc of every new or changed member, with the measured figures and the limits.
  - [x] Task 3.3. (Not applicable: option 3, no production change.) Unit tests: `LocalPoseEstimatorHeadingAidingTest` (the pause is applied while `UNALIGNED` and not after, never without heading aiding
    unless the caller set `maxTiltCorrectionPauseSeconds`), `HeadingAidingSettingsTest` for any new default or validation.
- [x] Task 4. Make (replaced by 4.3: @Ignore messages of the two Kalman tests updated with the #81 figures; measured baseline is the existing measurement test; no threshold loosened) the Kalman scenario tests pass without `@Ignore` _(android)_
  - [x] Task 4.1. (Not applicable: option 3.) In `HeadingAidingScenariosTest`, make the Kalman `convergence_…`, `initialisation_…` (and, if it now holds,
    `convergence_defaultGateOfTheFixes_kalmanAttitude_…`) runs use the chosen configuration (pause through the closed-loop source of Task 1, and the chosen
    `HeadingAidingSettings`), remove their `@Ignore`, and keep their assertions. Keep a variant without the pause as a measured baseline test
    (not ignored; it asserts only what holds), so the benefit of the change stays visible.
  - [x] Task 4.2. (Test classes run; Outcome comment unchanged.) Update the class comment ("Outcome") and the `HEADING|` expectations that changed. Run the whole `HeadingAidingScenariosTest`,
    `LocalPoseEstimatorHeadingAidingTest`, `LocalPoseProcessorHeadingAidingTest` and `HeadingAidingSettingsTest` through the `iru-gate-runner` agent.
  - [x] Task 4.3. If Task 3.1 ended in option 3, replace this task by updating the `@Ignore` messages of the Kalman tests with the figures of the
    pause (what the issue's measurement found), and mark this task done with a note.

### Group 3: the complementary source (Parallelizable: no — Task 5 reads the figures of Task 2.3 and Task 6 depends on the decision)

- [x] Task 5. Decide and implement: support or reject the complementary source _(android)_
  - [x] Task 5.1. (REJECT, decided from the Group 1 figures: the pause never arms before the first stop; armed from the start it gives 22-26 deg at 30 s and 25-32 deg at 60 s, above 22.5 deg; off 134-157 deg.) Decision rule: support it only if Task 2.3 shows a cheap, default-preserving switch for the complementary filter and the
    criteria of `convergence_complementaryAttitude_…` hold with it at the 3 rates; otherwise reject it. The reason to expect rejection: the
    issue records 131 to 157 degrees rms and the same tilt error leaves 0.27 m after a 0.5 m move in `CLAUDE.md`.
  - [x] Task 5.2. Not applicable: the complementary source is rejected (Task 5.1). If supported: add the switch to the complementary attitude processor in `main/processors/attitude/` (default keeps today's behaviour),
    wire it next to the Kalman one in `LocalPoseEstimator`, KDoc and tests; Task 4 style scenario change for the complementary source.
  - [x] Task 5.3. If rejected: in `LocalPoseEstimator` make the combination of a complementary attitude source (see how `AttitudeSource` and the
    filter are selected in the class) with heading aiding (`HeadingAidingSettings` not `null`) fail at construction with `IllegalArgumentException`
    (message naming both and the reason), documented in the KDoc of the constructor parameter and of `HeadingAidingSettings`. Do not add a
    constructor overload; keep the check where the other argument validations are. Add tests (`LocalPoseEstimatorHeadingAidingTest`) for the
    rejection and for the allowed combinations. The processor itself stays source-agnostic.
- [x] Task 6. Resolve the complementary scenario tests _(android)_
  - [x] Task 6.1. If supported: remove the `@Ignore` of `convergence_complementaryAttitude_…` and make its run use the chosen configuration.
    If rejected: delete that test and the `Source.COMPLEMENTARY` heading-aiding runs that exist only for it (`convergence_complementaryAttitude_alignsBefore30s`
    too, if it asserts only that the state aligns under a configuration that is now rejected; keep the measurement of the failure only as a comment in the class
    documentation). Keep `Source.COMPLEMENTARY` where other test classes (`PedestrianScenarioSupport`, `FloorConstraintScenariosTest`, ...) still use
    the fixture enum, so check usages before removing anything from `HeadingAidingFixture.kt`.
  - [x] Task 6.2. Run the affected test classes through the `iru-gate-runner` agent and then `Skill iru-android-test` for
    `*.LocalPoseEstimator*` and `*.simulation.scenarios.*Heading*`.

### Group 4: documentation and checks (Parallelizable: yes — one task, nothing else in the group)

- [x] Task 7. Document the result and run the final checks _(android)_ — KDoc (HeadingAidingSettings, LocalPoseEstimator pause), Antora (pose-estimators `#heading-pause`/`#heading-measured`/`#heading-limits`, simulation-tests, external-measurements, whats-new), CLAUDE.md #58, CHANGELOG; validated: license compliant, tests pass (LocalPoseEstimator*, HeadingAiding*, HeadingHypothesisBank), LocalPoseEstimator 99.79% line / 94.30% branch, Lint 0 issues (detekt/ktlint not wired), security 0 new (15 pre-existing in .claude/skills), lib+app compile.
  - [x] Task 7.1. KDoc: `HeadingAidingSettings` ("Measured accuracy": replace the Kalman and complementary sentences with the new measured figures), the
    changed members of Group 2 and 3, and the class comment ("Outcome") of `HeadingAidingScenariosTest` (via `iru-kotlin-kdoc`-style audit,
    `Skill iru-android-dokka` scoped to the changed files).
  - [x] Task 7.2. Antora: `docs/modules/ROOT/pages/pose-estimators.adoc` (`#heading-aiding`, `#heading-limits`: how to use heading aiding with the Kalman source and
    the pause, what happens with the complementary one, the measured table with the figures of Task 2), `simulation-tests.adoc` (`#heading-aiding`: the closed-loop run
    and the new measurement), `external-measurements.adoc` if its heading text mentions the limit, and `whats-new.adoc`. Use `Skill iru-update-docs`.
  - [x] Task 7.3. `CLAUDE.md` "Known state": update the #58 bullet (Kalman and complementary limits, the number of `@Ignore`d tests, the pause) and the #53 bullet
    if the pause now also applies with heading aiding. Add `CHANGELOG.md` entry if the project keeps one for unreleased changes (check its head first).
  - [x] Task 7.4. Final gates through the `iru-gate-runner` agent: `Skill iru-check-license` on the changed files, `Skill iru-android-test` for the changed classes, `Skill iru-android-code-quality`
    (lint, detekt, ktlint where wired), `Skill iru-android-coverage` for the changed production classes (80%), and `Skill iru-check-security`.
  - [x] Task 7.5. Compile the sample app (`./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`): the app constructs `LocalPoseEstimator`, so a rejection or a new
    default must not break it (check `app/` for heading aiding with the complementary source and fix the sample accordingly if it does).
  - [x] Task 7.6. In the final report to the user state, per criterion, which of the issue's options was taken and the figures; if any Kalman test remained `@Ignore`d (Task 3.1 option 3),
    say so explicitly.
