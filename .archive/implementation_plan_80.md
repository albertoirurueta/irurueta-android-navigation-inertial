# Implementation plan: heading aiding, yaw error at twice the information bound and early coarse alignment

## Task summary

Issue #80 (part of the aided 6DoF goal #55, follow-up of #58) reports that, with the true attitude, the map yaw estimated
from position fixes is about twice what the fixes allow: 19.4 to 19.8 degrees rms at 30 s and 15.5 to 15.9 at 60 s against
an information bound of 9.77 and 7.50 degrees, up to 48.6 and 36.9 degrees in single seeds, and the same with ideal
sensors (21.9 and 16.8). The coarse initialisation is accepted at 12.5 s with a predicted yaw sigma of about 24 degrees,
and its error at that moment is below 45 degrees in only 0.925 of 40 seeds (0.95 required by the rule of #58). The cause
is therefore in how the alignment is started and how the filter uses the fixes, not in the sensors.

The issue asks to (1) measure three candidates one at a time: the acceptance threshold of the initialisation, re-fitting
the alignment with every fix until its sigma is a few degrees before handing it to the linear filter, and the heading
process noise; and (2) implement the one that the measurements support.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #80
Base branch: develop

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Measure first, then decide by a written rule** (as in #81). Group 1 adds measurements only. Group 2 adds the one
  candidate that needs production code (the re-fit) as an opt-in that is bit-identical when off. Group 3 applies the
  decision rule of Task 5, changes the defaults accordingly and removes whatever the measurements do not support
  (`CLAUDE.md`: no unused variants). Nothing is tuned to make a figure pass.
- **Restated target** (the issue's note on #58): the "within 5 degrees after 30 s" of #58 is below the bound and is
  dropped. The target is the one the existing tests already assert: yaw error of every seed below 3 times the information
  bound at 30 s and at 60 s (29.3 and 22.5 degrees), rms over the seeds below 2 times the bound as a new, stricter
  reporting figure (not asserted unless the measurement shows it holds), at least 0.90 of the errors within twice the
  reported sigma, and below 45 degrees at alignment in at least 0.95 of 40 seeds.
- **Acceptance outcome when a test cannot pass.** The issue allows "a documented reason why they cannot and they are
  removed". If, after Group 3, one of the two tests still fails, it is removed (not left `@Ignore`d), its figures and the
  reason go to the class KDoc, the docs and `CLAUDE.md`, and the shortfall is reported to the user.
- **Not repeated:** the bank of 12 yaw hypotheses (#58) and the shorter windows `initDistanceMeters` 8 / 6 / 4 (#81,
  identical results).
- **Scope:** true attitude first, since the issue isolates the estimator from the attitude source. The Kalman and
  step-model cells are measured as regression guards only; fixing them is not in scope (#81).
- **No new dependency, no technology assumptions.** Nothing here touches `irurueta-navigation-indoor` or assumes Wi-Fi.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`HeadingAidingScenariosTest.convergence_trueAttitude_yawErrorOfEverySeedIsBelowThreeTimesTheInformationBound` and `initialisation_trueAttitude_yawErrorAtAlignmentIsBelow45DegreesInAtLeast95PercentOfTheSeeds` pass without their `@Ignore`, or the issue ends with a documented reason why they cannot and they are removed." | Task 1, Task 2, Task 3, Task 4, Task 5, Task 6 |
| 2 | "The reported yaw sigma still covers the error." | Task 5, Task 6 |
| 3 | "Zero-velocity updates still apply no heading gain." | Task 4, Task 6 |
| 4 | derived: each of the three candidates of the issue is measured on its own, and its figures are recorded in the tests' documentation and the docs. | Task 1, Task 2, Task 3, Task 4, Task 7 |
| 5 | derived: the target of #58 is restated relative to the information bound in the docs and `CLAUDE.md`. | Task 7 |
| 6 | derived: with heading aiding off, or with the new opt-in off before the decision, the behaviour is bit-identical to today. | Task 4, Task 6 |

## Current code state

- **Coarse initialisation.** `main/processors/external/MapYawInitializer.kt`: ring buffer of fixes with the filter
  position at each fix time; `fit(mapFrame, result)` is a closed-form weighted rigid fit
  (`yaw = atan2(S, C)`), with `MapYawFit.yawStandardDeviation = 1/sqrt(spread)` (first order, optimistic for errors of
  tens of degrees) and `distanceMeters` the sum of inertial chords.
- **Acceptance.** `main/processors/pose/LocalPoseProcessor.kt`, `initializeAlignment` (about line 4505): while
  `HeadingAidingState.UNALIGNED` each fix is added and the fit is accepted once
  `fit.distanceMeters >= settings.initDistanceMeters` (8 m) and
  `fit.yawStandardDeviation <= settings.maxInitialYawStandardDeviationRad` (0.5 rad). It then writes `mapAlignment`
  once, stores the uncertainty with `HeadingAiding.setAlignmentUncertainty(yawSigma, translationSigma, pivotN, pivotE)`
  (private class at about line 4971), adds it to the covariance with `addAlignmentUncertainty` (line 4160, which calls
  `PoseErrorStateKalmanFilter.addAlignmentUncertainty`) and calls `acceptFix`.
- **After the alignment.** `updatePositionWithFix` applies every fix with
  `PoseErrorStateKalmanFilter.updatePosition(innovation, size, R, headingGain = state == ALIGNED)`
  (`main/processors/pose/PoseErrorStateKalmanFilter.kt:766`) and feeds the heading correction back to the attitude
  correction. Since #82 the part of the correction that the heading explains is applied as a turn
  (`rotateHorizontalErrors`). The implementer must confirm what a fix does to the filter position while `UNALIGNED`
  (the buffered track of the fit must stay purely inertial).
- **Heading process noise.** `main/processors/pose/PoseFilterSettings.kt` has no heading-specific term: the heading
  variance grows from `gyroscopeNoisePsd` and the gyroscope-bias states. Zero updates use a zero heading gain (consider
  state).
- **Settings.** `main/processors/external/HeadingAidingSettings.kt` (data class, defaults in its companion:
  `DEFAULT_INIT_DISTANCE_METERS = 8.0`, `DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD = 0.5`,
  `DEFAULT_INIT_BUFFER_CAPACITY = 32`), tested by `test/processors/external/HeadingAidingSettingsTest.kt`.
- **Scenario tests.** `test/simulation/scenarios/HeadingAidingScenariosTest.kt` (2106 lines) with
  `HeadingAidingFixture.kt`. `Config` (line 1740) already carries `maxInitialYawStandardDeviationRad`,
  `initDistanceMeters`, `initBufferCapacity`, `idealSensors`, `fixNoise`, `defaultGate`, `stepLengthC0`. `convergence()`
  (line 1039) returns a `Verdict` (`notAligned`, `inconsistent`, `rmsAboveBound`, `aboveBound`, `notImproving`);
  `decisionRuleFailures()` (line 1121) is the 45 degree / 95% rule over `DECISION_SEEDS = 1..40`. Runs are cached per
  campaign (`campaign()`, `alignmentCampaign()`, `gather`). The bound is `HeadingOffsets.yawInformationBound`
  (`test/simulation/HeadingOffsets.kt:120`). Target tests: lines 418 to 431 and 962 to 974. The existing measurement
  tests (`convergence_tiltPauseAndInitialisationWindows_isMeasuredForTheKalmanAttitude`, line 228, with `pauseCells()`
  and `measurementLine()`) are the pattern for new measurement tests.
- **Other tests that depend on the alignment** and must not regress: `LocalPoseProcessorHeadingAidingTest`,
  `PositionFixScenariosTest`, `RangeScenariosTest` (estimated alignment cells), `DistanceHeadingAidingScenariosTest`,
  `PedestrianScenariosTest`.
- **Docs.** `docs/modules/ROOT/pages/external-measurements.adoc`, `pose-error-state-filter.adoc`,
  `pose-estimators.adoc`, `performance-and-limits.adoc`, `wifi-fusion.adoc`, `whats-new.adoc`; known state in
  `CLAUDE.md`.
- **Precedent.** `.archive/implementation_plan_81.md` (same measure, decide, record structure) and
  `.archive/implementation_plan_58.md`.

## Implementation steps

Tests are run through the `iru-gate-runner` agent so their output stays out of the main context, for example:
`Agent({description: "Run heading aiding scenarios", subagent_type: "iru-gate-runner", prompt: "Invoke
Skill({skill: \"iru-android-test\", args: \"*.HeadingAidingScenariosTest\"}) and report pass/fail plus every line that
starts with HEADING|"})`. Gradle runs on JDK 21.

### Group 1: measurements with the existing production code

Parallelizable: no — the three tasks edit `HeadingAidingScenariosTest.kt` and share its campaign cache.

- [x] Task 1. Measure the acceptance threshold of the coarse initialisation _(android)_ — implemented in `HeadingAidingScenariosTest.kt` (test code only); group validated: `HeadingAidingScenariosTest` 32 tests, 0 failures, 8 ignored; full `testDebugUnitTest` green (lib 9097, app 668); coverage not applicable (no production class changed); no new Lint issues (Detekt/ktlint not wired); license header compliant.
  - [x] Task 1.1. In `test/simulation/scenarios/HeadingAidingScenariosTest.kt` add
    `initialisation_acceptanceThreshold_isMeasuredForTheTrueAttitude` (a measurement test that prints a table and asserts
    only that every run is finite, like the test at line 228). Cells: `Source.TRUE`, `TYPICAL_PHONE` and ideal sensors,
    `maxInitialYawStandardDeviationRad` in 0.5 (current), 0.35, 0.25, 0.17 and 0.10 rad, at 50 / 200 / 500 Hz, one start
    yaw for the sweep and the four `START_YAWS_DEG` for the best cell. Raise `initBufferCapacity` in the cells where the
    default 32 would drop fixes before acceptance.
  - [x] Task 1.2. Per cell print: time of alignment (median and largest), share of `DECISION_SEEDS` aligned below 45
    degrees, rms and largest yaw error at alignment, the predicted sigma at alignment, the ratio of the actual rms to
    the predicted sigma (measures how optimistic the first-order sigma of `MapYawInitializer` is), rms and largest yaw
    error at 30 s and 60 s against the bound, the share within twice the reported sigma, and the share of runs not
    aligned before 30 s.
  - [x] Task 1.3. Run the test through `iru-gate-runner` and keep the printed table for Task 5.
- [x] Task 2. Measure the heading process noise _(android)_ — implemented in `HeadingAidingScenariosTest.kt` (test code only, 200 Hz, 28 cells, 40 seeds); group validated: `HeadingAidingScenariosTest` 32 tests, 0 failures, 8 ignored; full `testDebugUnitTest` green (lib 9097, app 668); coverage not applicable (no production class changed); no new Lint issues (Detekt/ktlint not wired); license header compliant.
  - [x] Task 2.1. In the same file add `convergence_headingProcessNoise_isMeasuredForTheTrueAttitude`. Add a
    `gyroscopeNoisePsdScale: Double = 1.0` field to `Config` (applied to `PoseFilterSettings.gyroscopeNoisePsd` where the
    run builds its filter settings) and, if the run can set them separately, a scale for the gyroscope-bias PSD. Cells:
    scales 1, 0.3, 0.1 and 0 for each, true attitude, `TYPICAL_PHONE` and ideal sensors.
  - [x] Task 2.2. Besides the figures of Task 1.2, print the reported yaw sigma just before and just after each fix
    between 15 s and 60 s for one seed, so that the growth between turns named in the issue is a number.
  - [x] Task 2.3. Add one cell that starts with `alignmentKnown = true` and the true alignment with a yaw sigma equal to
    the bound at 12.5 s: it separates "the filter loses information after the alignment" from "the alignment starts
    wrong". Record its rms at 30 s and 60 s against the bound.
  - [x] Task 2.4. Run through `iru-gate-runner` and keep the table for Task 5.
- [x] Task 3. Measure what a batch fit of all the fixes achieves (ceiling of the re-fit) _(android)_ — implemented in `HeadingAidingScenariosTest.kt` (test code only, 3 rates, 2 cells, 40 seeds, 5 s); group validated: `HeadingAidingScenariosTest` 32 tests, 0 failures, 8 ignored; full `testDebugUnitTest` green (lib 9097, app 668); coverage not applicable (no production class changed); no new Lint issues (Detekt/ktlint not wired); license header compliant.
  - [x] Task 3.1. In the same file add `refit_batchOverAllTheFixes_isMeasuredAgainstTheInformationBound`: a test-only
    replay that runs the processor without heading aiding corrections (true attitude, fixes not applied), collects the
    inertial position at each fix time and calls the production `MapYawInitializer.fit` over all fixes up to 12.5, 20, 30
    and 60 s with a capacity that holds them. Print the rms and largest yaw error and the predicted sigma against
    `HeadingOffsets.yawInformationBound` at each time, for `TYPICAL_PHONE` and ideal sensors.
  - [x] Task 3.2. Interpretation recorded in the test KDoc: if the batch fit reaches the bound and the filter does not,
    the loss is in the linear filter (supports the re-fit); if the batch fit is also near twice the bound, the loss is
    in the inertial track or in the bound's assumptions (supports a documented reason).
  - [x] Task 3.3. Run through `iru-gate-runner` and keep the table for Task 5.

### Group 2: the re-fit as an opt-in

Parallelizable: yes

- [x] Task 4. Re-fit the alignment with every fix until its sigma is small, behind an opt-in _(android)_ — implemented in `HeadingAidingSettings.kt`, `HeadingAidingState.kt` (KDoc), `LocalPoseProcessor.kt`, `LocalPoseEstimator.kt`; tests added in `HeadingAidingSettingsTest`, `LocalPoseProcessorHeadingAidingTest`, `LocalPoseEstimatorHeadingAidingTest`, `HeadingAidingScenariosTest`; fixes are not applied while refining (the variant that applies them was measured and was worse); validated: unit-test line coverage `HeadingAidingSettings` 100%, `HeadingAidingState` 100%, `LocalPoseProcessor` 97.95%, `LocalPoseEstimator` 99.79% (only the non-finite guards of `initializeAlignment` / `refineAlignment` are uncovered in the new code); `./gradlew testDebugUnitTest` green (lib 9112, app 668); no new Lint issues (Detekt/ktlint/Spotless not wired); license headers compliant; KDoc complete, `lib/module.md` extended, `dokkaGenerate` passes. Table of `convergence_refit_isMeasuredForTheTrueAttitude` kept in the test KDoc and in the scratchpad file `group2_refit_table.txt`.
  - [x] Task 4.1. `main/processors/external/HeadingAidingSettings.kt`: add
    `refinedYawStandardDeviationRad: Double = DEFAULT_REFINED_YAW_STANDARD_DEVIATION_RAD` with the default
    `Double.NaN` meaning "off, hand the alignment to the filter as soon as it is accepted" (today's behaviour). A finite
    value must be positive and not above `maxInitialYawStandardDeviationRad` (`IllegalArgumentException` otherwise).
    Complete KDoc: what it does, its effect, limits.
  - [x] Task 4.2. `main/processors/external/HeadingAidingState.kt`: decide between a new state (for example
    `REFINING`) and an internal flag of `HeadingAiding`; prefer the internal flag plus a read-only
    `isAlignmentRefining` on `LocalPoseProcessor` and `LocalPoseEstimator` so existing `when` branches of callers and of
    the sample app do not change. Document the choice.
  - [x] Task 4.3. `main/processors/pose/LocalPoseProcessor.kt`: when the opt-in is on, after the first acceptance of
    `initializeAlignment` keep adding each fix to `aiding.initializer` and re-fit. While the fit sigma is above
    `refinedYawStandardDeviationRad`:
    - write the new fit into `mapAlignment` (the published map pose follows it);
    - apply the fix to the filter without the heading gain, or not at all, whichever keeps the buffered track of the fit
      inertial. If position corrections are applied, the buffer must store the position with the accumulated
      corrections removed; measure both and keep the simpler one that is not worse;
    - replace, not add, the alignment uncertainty (`setAlignmentUncertainty` with the new sigma and pivot), so the
      covariance is not counted twice.
    When the sigma falls below the threshold, or the buffer is full, hand over once to the linear filter exactly as
    today (`addAlignmentUncertainty`, heading gain active). No allocation on the per-sample or per-fix path. Member order
    as in `CLAUDE.md`.
  - [x] Task 4.4. Marks of a distance in progress (`cloneAlignmentSensitivity`, #82): each re-fit moves the alignment,
    not the start frame, so the clones need the uncertainty of the final hand-over only. Add a unit test that a distance
    in progress does not change with a re-fit.
  - [x] Task 4.5. Unit tests in `test/processors/pose/LocalPoseProcessorHeadingAidingTest.kt` (or its closest existing
    class): opt-in off is bit-identical to today (same positions, covariance and alignment over a run); opt-in on
    updates `mapAlignment` with each fix until the threshold and then hands over once; zero-velocity updates during the
    refinement apply no heading gain and do not change the heading correction; a covariance fault during refinement is
    handled as today; `reset()` clears the refinement. `HeadingAidingSettingsTest`: default, validation, `copy`.
    Release mocks in `@AfterClass` with `releaseMocks()` if the class creates any.
  - [x] Task 4.6. `HeadingAidingScenariosTest.kt`: add `refinedYawStandardDeviationRad` to `Config` and a measurement
    test `convergence_refit_isMeasuredForTheTrueAttitude` with thresholds of 0.26, 0.17, 0.10 and 0.05 rad combined with
    the acceptance thresholds 0.5 and the best one of Task 1, printing the figures of Task 1.2 plus the time of the
    hand-over. Run through `iru-gate-runner` and keep the table for Task 5.

### Group 3: decision and defaults

Parallelizable: no — Task 6 applies the decision that Task 5 records, in the same files.

- [x] Task 5. Apply the decision rule and record it _(android)_ — decision: no candidate adopted, no default changes (the re-fit is not adopted; both target tests cannot pass); recorded in the class KDoc of `HeadingAidingScenariosTest.kt` (plus paired `HEADING|threshold|improvement|` lines and guard cells in the threshold measurement test) and in the KDoc of `HeadingAidingSettings.kt`. Group validation: license headers compliant, KDoc complete and `dokkaGenerate` passes, no new Lint issues (0; Detekt/Spotless/ktlint not wired).
  - [x] Task 5.1. Decision rule, evaluated on the tables of Tasks 1 to 4 with the true attitude at 50 / 200 / 500 Hz and
    the four start yaws. A candidate (or a combination of two) is adopted as the default when all hold:
    1. largest yaw error of every seed below 3 times the bound at 30 s and at 60 s;
    2. below 45 degrees at alignment in at least 0.95 of 40 seeds;
    3. at least 0.90 of the errors within twice the reported sigma at both checkpoints (the sigma still covers);
    4. the rms at 60 s is below the rms at 30 s;
    5. a map pose is published before 30 s in every seed (`initialisation_overFortySeeds_alwaysAlignsBefore30s`; with the
       re-fit the provisional alignment counts);
    6. the Kalman and step-model cells and the fused position RMS of `PositionFixScenariosTest` are not worse than
       today beyond the spread of the seeds.
    If several pass, take the one with the fewest new settings. If none passes 1 and 2 but one improves the rms at 30 s
    and 60 s by more than the seed spread while keeping 3 to 6, adopt it and treat the remaining test as "cannot pass"
    with the reason the measurements of Tasks 2.3 and 3 give. If nothing improves, change no default.
  - [x] Task 5.2. Write the decision, with the figures of every candidate, into the class KDoc of
    `HeadingAidingScenariosTest` and into the KDoc of `HeadingAidingSettings` (next to the #81 paragraph).
- [x] Task 6. Change the defaults and settle the two target tests _(android)_ — no default changed (decision of Task 5); the re-fit of Task 4 removed from `HeadingAidingSettings.kt`, `HeadingAidingState.kt`, `LocalPoseProcessor.kt`, `LocalPoseEstimator.kt`, `lib/module.md` and their unit tests (production identical to HEAD except the "Decision of #80" KDoc of `HeadingAidingSettings`); in `HeadingAidingScenariosTest.kt` both target tests and the re-fit measurement test removed with their figures kept in the class KDoc, stale quoted figures updated (a run of the class at HEAD prints the same figure lines, so the texts were stale before this change). Group validation: `HeadingAidingSettings` 100% unit-test line and branch coverage; the 9 scoped classes 177 tests, 0 failures, 24 skipped; whole `:lib:testDebugUnitTest` 9095 tests, 0 failures, 51 skipped; `:lib:lintDebug` 0 issues; `@Ignore`d tests of `HeadingAidingScenariosTest` 8 -> 6.
  - [x] Task 6.1. Apply the adopted values in `HeadingAidingSettings` (`DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD`,
    `DEFAULT_REFINED_YAW_STANDARD_DEVIATION_RAD`, `DEFAULT_INIT_BUFFER_CAPACITY` if needed) and, if the heading process
    noise is adopted, the corresponding change of `PoseFilterSettings` or of the propagation while `ALIGNED`, with its
    KDoc. If the re-fit is not adopted, remove everything Task 4 added (setting, processor code, tests) and keep only its
    measurement figures in the documentation; if the sigma of `MapYawInitializer` is found optimistic by a stable factor
    (Task 1.2) and correcting it is part of the adopted candidate, correct `MapYawFit.yawStandardDeviation` and its unit
    tests in `MapYawInitializerTest`.
  - [x] Task 6.2. In `HeadingAidingScenariosTest.kt` remove the `@Ignore` of
    `convergence_trueAttitude_yawErrorOfEverySeedIsBelowThreeTimesTheInformationBound` and of
    `initialisation_trueAttitude_yawErrorAtAlignmentIsBelow45DegreesInAtLeast95PercentOfTheSeeds` if they pass. A test
    that cannot pass is removed and its figures and reason are kept in the class KDoc. Do not loosen `BOUND_FACTOR`,
    `DECISION_SHARE` or `MIN_CONSISTENT_SHARE`.
  - [x] Task 6.3. Keep one measurement test per candidate (merge Tasks 1 to 4 tests into as few as stay readable) so
    the figures are reproducible; delete cells that only duplicate the adopted default.
  - [x] Task 6.4. Update the figures quoted in the `@Ignore` texts and KDoc of the other tests of the class that the new
    defaults change (Kalman, step model, default gate, ideal sensors), and re-check with `iru-gate-runner`:
    `*.HeadingAidingScenariosTest`, `*.LocalPoseProcessorHeadingAidingTest`, `*.HeadingAidingSettingsTest`,
    `*.MapYawInitializerTest`, `*.PositionFixScenariosTest`, `*.RangeScenariosTest`,
    `*.DistanceHeadingAidingScenariosTest`, `*.PedestrianScenariosTest`, then the whole `:lib:testDebugUnitTest` and
    `:lib:lintDebug`. A bound of another scenario test that now fails is reported, not adjusted, unless its new figure is
    recorded with the reason.
  - [x] Task 6.5. Confirm
    `stop_withFixesWithheld_zeroUpdatesLeaveTheHeadingCorrectionWithinASecondOrderTwist` and the rest-only scenarios pass
    unchanged (zero-velocity updates still apply no heading gain).

### Group 4: documentation

Parallelizable: yes

- [x] Task 7. Document the measurements, the decision and the restated target — documentation only: new section "How the estimated alignment is accepted, and what was measured to improve it (#80)" in `external-measurements.adoc` (fit and sigma, acceptance, hand-over, parameters, table of the candidates, decision, restated target, remaining limits; the re-fit documented as measured, rejected and removed); heading aiding figures updated in `pose-estimators.adoc`, `pose-error-state-filter.adoc`, `performance-and-limits.adoc`, and also `uncertainty.adoc` and `simulation-tests.adoc` (found by `/iru-update-docs`); `wifi-fusion.adoc` has no heading aiding figure (unchanged); one entry in `whats-new.adoc`; `CLAUDE.md` #58 bullet (plus the stale Kalman default-gate figure of the #59 bullet). No tests or coverage apply; license headers not applicable to `.adoc`/`.md`. Antora 3.2.2 build, Pagefind index, nav dead-end check, size measure and Mermaid check (30 diagrams) pass. Per-rate figures of the tables were taken from the `HEADING|` lines of the last run of `HeadingAidingScenariosTest`; the drift figures printed (16.1 / 15.9 / 16.0 degrees, 18.0 / 17.7 / 17.4 with the removal) differ from the 15.7 and 17.9 still quoted in the class KDoc.
  - [x] Task 7.1. `docs/modules/ROOT/pages/external-measurements.adoc` (heading aiding section): how the alignment is
    accepted and, if adopted, refined (equations of the fit and its sigma, the hand-over, parameters and their effect),
    the table of the three candidates, the restated target relative to the information bound (3 times the bound per
    seed; the 5 degrees of #58 is below the bound of 9.77 degrees and is withdrawn) and the remaining limits.
  - [x] Task 7.2. `pose-error-state-filter.adoc`, `pose-estimators.adoc`, `performance-and-limits.adoc`,
    `wifi-fusion.adoc`: update every figure of heading aiding that changed; `whats-new.adoc`: one entry.
  - [x] Task 7.3. `CLAUDE.md`, "Known state", the #58 bullet: new figures, the number of `@Ignore`d tests, the new
    setting if any, what was tried and rejected in #80, and "not measured on a device".
  - [x] Task 7.4. Run `/iru-update-docs` and build the docs (`/iru-build-docs`) to check the pages render.
