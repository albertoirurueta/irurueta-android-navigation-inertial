# Implementation plan: position fixes must not change a distance in progress between marks

## Outcome (added after implementation)

The plan as written (options A and B) did not meet the criteria; the tasks below record that first pass. A follow-up in the
same branch found the cause and fixed it:

- The marks did not share the uncertainty of the map alignment, and the heading part of each fix correction was added to
  the velocity and to the chord instead of turning them, which lengthens both by `ε²/2` at every fix.
- Implemented: `FilterAugmentation.addAlignmentUncertainty` (the clones receive the yaw and translation uncertainty),
  `LocalPoseProcessor.turnExplained` (the part of a position-fix correction of the velocity and of the chord that the heading
  explains is a rotation) and `PoseErrorStateKalmanFilter.rotateHorizontalErrors` (the covariance follows the turn).
- Measured (10 seeds, 50 / 200 / 500 Hz): with exact sensors the fixes change the distance by 0.0000 m (before 9 mm /
  10.3 cm / 72.7 cm for fixes of 0.05 / 0.5 / 2 m); with `TYPICAL_PHONE` the error is 0.195 / 0.44 / 1.26 m (before
  0.196 / 0.46 / 1.31) and the share inside 1.96 sigma 0.40 / 1.00 / 1.00 (unchanged).
- Rejected variants: turning the whole track about the pivot (the heading no longer converges after a turn), every
  correction across the chord as a turn (`TYPICAL_PHONE` 2.0 m with 2 m fixes), and the same handling for range updates (a
  bound of `RangeScenariosTest` passed by centimetres), so it applies to position fixes only.
- Criterion 1 is met (the `@Ignore`d test is enabled). Criterion 2 holds as before the change (not covered with fixes of
  0.05 m, before and now). Criterion 3 is met.

## Task summary

Issue #82 (part of the aided 6DoF goal #55, follow-up of #53 and #58). The distance between two marked points
(`LocalPoseProcessor.markDistanceStart/markDistanceEnd/getDistance`, #53) is accurate to millimetres from the inertial
solution. With heading aiding on (#58), a position fix corrects the *current* position (`dn`, `de`, `dd`) and, through the
filter's cross covariance, the cloned start estimate only partly (`feedBackDistance` subtracts the clone corrections from
`segmentStart`). `getDistance` computes `Δ = current − segmentStart`, so a distance in progress takes the fix error: with a
44.7 m straight walk, ideal sensors and a filter told they are exact, the error is 1.8 cm / 8.7 cm / 0.52 m for fixes of
0.05 / 0.5 / 2 m (within about 2 reported sigmas). A first-order sharing of the alignment uncertainty with the clones was tried
in #58 and rejected (a first-order rotation of a long chord lengthens it).

The issue proposes two options to evaluate: (A) keep the distance in a frame/quantity that the alignment and the fixes do not
touch (integrate the displacement since the mark separately from the absolute position); (B) apply the alignment correction to
the clones as a proper rotation about a pivot instead of a first-order term.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #82
Base branch: develop

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Measure first, then decide.** Group 1 only adds measurement (no production change) and decomposes where the error comes
  from (position part of the fix correction vs. heading/alignment part). Group 2 implements option A, and option B only if the
  decision rule below says A is not enough. Nothing is tuned to make a figure pass; whatever does not hold stays an
  `@Ignore`d test that asserts the correct behaviour (`CLAUDE.md`, "Testing") and is reported to the user.
- **Decision rule.** Option A is accepted when, in the harness of Task 1 (exact sensors, fix sigma 0.05 / 0.5 / 2 m, seeds
  `HeadingAidingFixture.INDEPENDENT_FIX_SEEDS`, 50 / 200 / 500 Hz), the distance changes by less than 1 cm **and** with
  `TYPICAL_PHONE` the share of runs whose error is inside the reported 95% region of the horizontal distance is not worse than
  today's (measured in Task 2) and not over-confident (the estimate is not made worse than the unaided one). If the covariance
  of A is inconsistent, the sigma is taken from an unaided path (see Task 4) before falling back to B.
- **Scope of the exclusion.** Only the position correction produced by position fixes (and, only if the decomposition shows it
  matters, ranges) is kept out of the displacement. Corrections of the zero-velocity / zero-displacement updates keep
  correcting the segment as today, because they are what makes the distance accurate at rest (#53).
- **Bit-identical when heading aiding is off.** `headingAidingSettings == null` and `distanceSettings == null` paths are not
  touched; a test compares results before/after the change.
- **No new dependency, no technology assumptions.** Nothing here touches `irurueta-navigation-indoor`, nor Wi-Fi names.
- **API.** No new public setter is planned: the behaviour is the correct one, not an option. If the measurement shows a real
  trade-off (a distance that no longer benefits from fixes at all), a setting on `DistanceSettings` is added per
  `CLAUDE.md` "API design" and the user is told.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The `@Ignore`d test passes: with exact inertial sensors the fixes move the distance by less than 1 cm." | Task 1, Task 3, Task 5 |
| 2 | "The reported distance sigma still covers the error with `TYPICAL_PHONE` sensors." | Task 2, Task 4, Task 5 |
| 3 | "No change when heading aiding is off." | Task 3.4 |
| 4 | derived: the options of the issue are evaluated with recorded figures (error, sigma coverage, cost) in tests and docs. | Task 2, Task 5, Task 6 |
| 5 | derived: KDoc, the Antora pages and the "Known state" of `CLAUDE.md` match the final behaviour and its measured limits. | Task 6 |

## Current code state

- `main/processors/pose/LocalPoseProcessor.kt`
  - `markDistanceStart()` (~2153) stores the nominal position in `segmentStart[]` and clones the position error with
    `PoseErrorStateKalmanFilter.markClone(FilterAugmentation.START)`; `markDistanceEnd()` (~2203) does the same into
    `segmentEnd[]`.
  - `getDistance()` (~2258): `Δ = (dn,de,dd) − segmentStart` (or `segmentEnd − segmentStart`), covariance from
    `filter.getDisplacementCovariance(distanceCovariance)`.
  - `feedBackDistance(filter)` (~3092) subtracts `filter.augmentedCorrections` of every active clone from the estimates after
    each filter update (`subtractClone`); `segmentStart[2] += correction` at ~3741 is the vertical re-initialisation hook.
  - Class KDoc ~line 310 records the limit ("the fixes move the current position and not the marks").
- `main/processors/pose/FilterAugmentation.kt`: clone slots START/END/ROLLING/PATH, joint covariance `C`, `Σ`; `update`
  overloads (full-`R` position update with the optional heading gain row) give `K_a` for the clones.
- `main/processors/pose/PoseErrorStateKalmanFilter.kt`: `updatePosition`, `updateRange`, `markClone`, `releaseClone`,
  `getDisplacementCovariance`, `augmentedCorrections`.
- `main/processors/distance/{DistanceMath,DistanceEstimate,DistanceSettings}.kt`.
- Tests: `test/processors/pose/LocalPoseProcessorHeadingAidingRobustnessTest.kt` (`walk(...)` helper, active test
  `distanceBetweenMarks_withFixesAfterTheStartMark_staysWithinItsReportedSigma`, `@Ignore`d
  `distanceBetweenMarks_withExactInertialSensors_isNotMovedByTheFixes`), `LocalPoseProcessorDistanceTest.kt`,
  `test/simulation/scenarios/{DistanceScenariosTest,HeadingAidingFixture,HeadingAidingScenariosTest,WalkingWifiScenario}.kt`.
- Docs: `docs/modules/ROOT/pages/distance-estimation.adoc`, `pose-estimators.adoc` ("Heading aiding and the map alignment"),
  `external-measurements.adoc`, `whats-new.adoc`; `CLAUDE.md` "Known state" (items #53 and #58).
- Tech stack: Kotlin, Android library (`lib`), Gradle Kotlin DSL, JUnit4 + MockK; Gradle on JDK 21. Mocks must be released in an
  `@AfterClass` calling `releaseMocks()` (`CLAUDE.md`, "Mocks").

## Implementation steps

### Group 1 — Measure (Parallelizable: no — Task 2 uses the harness of Task 1)

- [x] Task 1. Parametrise the walk harness of the robustness test _(android)_
  - [x] Task 1.1. In `test/processors/pose/LocalPoseProcessorHeadingAidingRobustnessTest.kt` make `walk(...)` accept the fix
    sigma, the fix seed and the sample rate (defaults keep the current 0.5 m case) and return the error, the reported sigma,
    the alignment state and the *unaided* distance (same walk with `heading = null`) so the change caused by fixes is
    `aided − plain`.
  - [x] Task 1.2. Keep the active 3-sigma test unchanged in meaning; add the `TYPICAL_PHONE` variant (sensors from
    `SensorStreamSimulator` + `ImuErrorModel` as in `DistanceScenariosTest`) behind the same helper.
- [x] Task 2. Decompose and record the error _(android)_
  - [x] Task 2.1. Add a test-only measurement (in a new `test/simulation/scenarios/DistanceHeadingAidingScenariosTest.kt`) that
    runs fix sigma 0.05 / 0.5 / 2 m × seeds `INDEPENDENT_FIX_SEEDS` × 50 / 200 / 500 Hz, exact sensors, and reports the change of
    the distance caused by the fixes, split into the part caused by the position correction and by the heading/alignment
    correction (read the processor's `dn,de,dd` and the map heading before/after each fix; no production change).
  - [x] Task 2.2. Record the same for `TYPICAL_PHONE` sensors: error and the share of runs inside the reported 95% region
    (`processors.uncertainty` helpers, as in `UncertaintyScenariosTest`). Write the figures in the test KDoc: they are the
    baseline of the decision rule.
  - [x] Task 2.3. Run with `iru-gate-runner` (`Skill iru-android-test`, selector `*DistanceHeadingAidingScenariosTest`,
    `*LocalPoseProcessorHeadingAidingRobustnessTest`); the measurement is reported, not asserted.
  - Group 1 done: harness shared in `test/simulation/scenarios/DistanceFixWalk.kt` (the `walk(...)` of the robustness test delegates to it), measurement in `DistanceHeadingAidingScenariosTest` (baseline figures in its KDoc); tests pass (2 new + 2 added in the robustness test; the `@Ignore`d test stays ignored). Test-only change: coverage and Dokka gates not applicable; selectors run directly with Gradle.

### Group 2 — Implement (Parallelizable: no — Tasks 3, 4 and 5 edit `LocalPoseProcessor.kt` and the same tests)

- [x] Task 3. Option A: keep the fix-induced correction out of the displacement _(android)_ — **prototyped, measured, rejected by the decision rule; production unchanged.**
  - [x] Task 3.1 / 3.2. Prototyped in `LocalPoseProcessor` (accumulated position correction of fixes and ranges, `getDistance` on `(dn - fixCorrection) - segmentStart`) and an extended variant that also leaves out the velocity correction and its integral. Results in the KDoc of `DistanceHeadingAidingScenariosTest`: as written, exact sensors 0.3 mm / 2.8 cm / 43 cm (1 cm met only for 0.05 m), TYPICAL_PHONE error 0.56 / 2.48 / 7.7 m and shares `d` 0.00 / 0.30 / 0.40 (worse than 0.20 / 0.46 / 1.31 m and 0.40 / 1.00 / 1.00); extended, exact 0.0000 but TYPICAL_PHONE 2.77 / 9.0 / 20.6 m, shares 0.00 / 0.10 / 0.20 and over-confident. Not kept: it would make the distance worse with real sensors. No new setting added (the plan's optional `DistanceSettings` flag was prototyped and removed: with it the reported sigma is wrong by design).
  - [x] Task 3.3. `distanceBetweenMarks_withExactInertialSensors_isNotMovedByTheFixes` stays `@Ignore`d (message updated with the new figures); it asserts the correct behaviour.
  - [x] Task 3.4. Added in `LocalPoseProcessorHeadingAidingRobustnessTest`: three tests comparing exactly (hex-float recorded values, taken on the code before this issue) the distance without heading aiding, with heading aiding and no fix, and with fixes and TYPICAL_PHONE. 11 tests, 1 skipped, all pass; DistanceHeadingAidingScenariosTest, LocalPoseProcessorDistanceTest, DistanceScenariosTest, HeadingAidingScenariosTest, PositionFixScenariosTest pass.
- [x] Task 4. Consistency of the reported sigma _(android)_ — measured on the prototype (4.1), consider-style clone gain (`K_a = 0`) tried (4.2): it does not change the sigma (0.0947 vs 0.0924 m) while the error of the estimate is 2.7 m; the honest sigma of that estimate is the unaided one (498 m). Not kept; 4.3 not applicable (no production behaviour to assert; shares recorded in KDoc).
- [x] Task 5. Option B only if the decision rule rejects A _(android)_ — rule rejects A; B evaluated on paper and with the decomposition: the across-walk displacement is produced by the velocity and tilt corrections of the fixes, not by a rotation of the position, so rotating the clones about the pivot cannot remove it. Not implemented; the issue test stays `@Ignore`d and the shortfall is reported (see KDoc).

### Group 3 — Documentation and wrap-up (Parallelizable: no — depends on the final behaviour)

- [x] Task 6. Document the behaviour and its measured limits _(android)_
  - [x] Task 6.1. Update the KDoc of `LocalPoseProcessor` (class KDoc ~line 310, `getDistance`, `markDistanceStart`), of
    `FilterAugmentation` if Task 4.2 changed it, and of the new test classes with the figures.
  - [x] Task 6.2. Update `docs/modules/ROOT/pages/distance-estimation.adoc` (new section: distance and fixes: what the estimate
    is, the equations of the displacement without fix correction, the covariance, the options evaluated with their figures
    and the decision), `pose-estimators.adoc` and `external-measurements.adoc` (remove the statement that fixes change a
    distance in progress), and add a line to `whats-new.adoc`.
  - [x] Task 6.3. Update `CLAUDE.md` "Known state" (items #53 and #58: the limit "a distance in progress takes the error of the
    fixes" is replaced by the measured state) and the `@Ignore` counts that change.
- [x] Task 7. Run `/iru-update-docs` for the Antora pages of this change (documentation-only, untagged).
- [x] Task 8. Final verification _(android)_
  - [x] Task 8.1. With `iru-gate-runner`: `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`, then the selectors
    `*LocalPoseProcessor*`, `*FilterAugmentation*`, `*DistanceScenariosTest`, `*DistanceHeadingAidingScenariosTest`,
    `*HeadingAidingScenariosTest`, `*PositionFixScenariosTest`, `*WalkingWifiScenariosTest`; confirm that the figures recorded in
    `CLAUDE.md` for #58, #59 and #53 do not change (the absolute position still takes the fixes).
  - [x] Task 8.2. `./gradlew :lib:lintDebug` and the license-header, KDoc and coverage (≥ 80% of the touched classes) gates of
    `iru-code`; verify the cost of `getDistance` and of a processor step did not grow (`DistanceCostBenchmarkTest`).
