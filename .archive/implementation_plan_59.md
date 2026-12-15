# Implementation plan: absolute position updates from Wi-Fi fixes in the pose error-state filter

## Task summary

Issue #59 (part of the Wi-Fi fusion epic #55) asks the 6DoF pipeline to correct the inertial solution with Wi-Fi
position fixes in a robust way (loosely coupled integration, Groves 14.1.2, 14.3.1, 16.3.1): the drift must be bounded
while walking and a position with its uncertainty must stay available at the IMU rate. #57 and #58 already built most
of the plumbing; this issue adds what makes the update robust (gating, re-initialisation, correlated-error policy,
settings) and the simulation evidence.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #59
Base branch: develop

What already exists and is **not** redone (verified in the code, tasks only add a check where listed):

- **Update.** `PoseErrorStateKalmanFilter.updatePosition(innovation, size, R, applyHeadingGain)` takes a 3D fix or a
  horizontal 2D fix with a full `R`, in Joseph form, without allocation (#58). The issue task "Update" is therefore
  done; Task 1 only adds the pieces gating needs.
- **Frames and latency.** `ExternalMeasurementPipeline` rotates the fix covariance map → NED (`MapFrame.rotateCovarianceMapToNed`)
  and computes the innovation against the historic state at the fix time (`StateHistory`), and the NIS. The yaw
  uncertainty of the alignment is in `P` (`addAlignmentUncertainty`, heading–position correlation), so `S = H P Hᵀ + R`
  already includes it. Task 7 verifies this with a test instead of re-implementing it.
- **Feedback.** `LocalPoseProcessor.updatePositionWithFix` feeds the errors back (`feedBack`, heading through the
  attitude correction) as the zero-velocity update does.

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Where gating lives.** In the built-in updater of `LocalPoseProcessor` (`updatePositionWithFix`), not in the
  pipeline: the pipeline stays a pure time-alignment and NIS reporter, and the gate needs to change the filter and the
  nominal state. A fix applied by the caller's own `externalMeasurementUpdater` is **not** gated (the caller owns that
  policy); documented.
- **Gate statistic.** NIS `δzᵀ S⁻¹ δz` with `S = P[pos,pos] + R_eff`, computed by the filter with the same closed-form
  2×2 / 3×3 inverse as the update (new `positionInnovationStatistic`, no allocation). Threshold = `ConfidenceFactor.joint(confidence, size)²`
  (the squared standard-deviation factor of the joint region, already in `processors.uncertainty`), so 2D and 3D fixes
  use the right degrees of freedom. Default confidence 0.99 as the issue says.
- **Reject or inflate.** Both, selected by `PositionFixGateAction` (`REJECT` default, `INFLATE`): `INFLATE` scales `R` by
  `nis / threshold` so the update is applied at the edge of the gate (Groves 17.3.1 covariance scaling).
- **Re-initialisation.** After `positionFixReinitialisationCount` consecutive rejections (default 5; 0 disables) the
  position states are replaced by the fix: nominal position set to the fix in the local NED frame, the position block of
  `P` set to the rotated `R` (plus the alignment-uncertainty term already held by the filter is *not* kept: documented),
  and the cross-covariances of the position states cleared (new filter method `reinitialisePosition`). Velocity, tilt,
  heading and biases keep their estimates and variances.
- **Correlated errors.** Two settings, defaults chosen by Task 6 from simulation (placeholders until then:
  inflation 1.0, interval 0.0): `positionFixNoiseInflation` (factor ≥ 1 on `R`) and `minPositionFixIntervalSeconds`
  (a fix closer than this to the last applied one is skipped, not counted as a rejection). The Groves 3.4.3 rationale
  and the outcome go to the docs.
- **Settings location.** The new parameters go in `PoseFilterSettings` as the issue says, with units and the reason of
  each default in KDoc; the built-in updater already requires `filterSettings`. They apply only to fixes the built-in
  updater handles (needs `headingAidingSettings`, possibly with `alignmentKnown = true`, which is the way to use fixes
  without estimating the alignment).
- **Not gated:** fixes received while the aiding state is `UNALIGNED` (they only feed the alignment fit; gating them
  against an unaligned map is meaningless).
- **Outputs.** The processor and estimator expose counters (`rejectedFixCount`, `inflatedFixCount`, `skippedFixCount`,
  `reinitialisationCount`), reset with the processor, so tests and the sample app can show them.
- **Defaults are unvalidated orders of magnitude** and the figures are simulation only (nothing is measured on a
  device); the docs say so. Acceptance figures that are not met are recorded as `@Ignore`d tests asserting the
  correct behaviour, as `CLAUDE.md` requires.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Walking scenario, σ = 4 m fixes every 3 s: the fused horizontal RMS error is lower than that of the fixes alone, and the reported covariance is consistent (NEES within the 95 % bounds). The target improvement of #55 (30 %) is expected only with #61 and #62; record the figure this issue reaches." | Task 6, Task 8 |
| 2 | "A single outlier fix 20 m away is rejected and does not move the position by more than 0.5 m." | Task 3, Task 6 |
| 3 | "Zero-velocity scenarios of #17 pass unchanged." | Task 7 |
| 4 | derived: gate and re-initialisation do not lock out a correct source after a large drift (consecutive rejections re-initialise from the fix with its covariance). | Task 1, Task 3, Task 6 |
| 5 | derived: with a persistent non-line-of-sight bias and a 0.5 s latency the filter stays consistent or the limit is recorded. | Task 6, Task 8 |
| 6 | derived: settings are in `PoseFilterSettings` with units and the reason of each default; documented in KDoc, `pose-error-state-filter.adoc` and `CHANGELOG.md`. | Task 2, Task 8 |
| 7 | derived: zero-velocity updates and fixes coexist (zero updates at rest, fixes always) and the frame/yaw-uncertainty chain is verified. | Task 7 |

## Current code state

- `main/processors/pose/PoseErrorStateKalmanFilter.kt`: 15-state filter. `updatePosition(innovationNed, size, noiseCovarianceNed, applyHeadingGain)`
  (line ~733) with private `invertPositionInnovationCovariance(size)` (2×2 closed form or 3×3) and scratch arrays
  `noise`, `innovationCovariance`, `innovationCovarianceInverse`, `gain`, `scratch`. `addAlignmentUncertainty`.
  Package-internal `markClone`/`releaseClone`/`FilterAugmentation` carry the distance states (clones of position).
- `main/processors/pose/PoseFilterSettings.kt`: data class of filter parameters with `DEFAULT_*` constants and
  validation in `init`; `main/processors/pose/LocalPoseProcessor.kt`: `applyHeadingAiding` → `initializeAlignment`
  (UNALIGNED) or `updatePositionWithFix(aiding, filter, fix, innovation)` (applies, `feedBack`, `acceptFix`);
  `recoverFromFilterFault`; `heldDisplacement`/`positionHeld` for the zero-displacement update; `headingUpdater`
  chains the caller's updater first. Nominal state `dn/de/dd`, `vn/ve/vd`.
- `main/processors/external/ExternalMeasurementPipeline.kt`: time alignment, history shift after an applied update
  (shifts by the nominal state difference), `result.normalisedInnovationSquared`.
- `main/estimators/pose/LocalPoseEstimator.kt`: wraps the processor and exposes its settings and states.
- `main/processors/uncertainty/ConfidenceFactor.kt`: `joint(confidence, dimensions)` standard-deviation factor.
- Test fixtures (`test/simulation`): `WalkingWifiScenario.standard`, `PositionFixSimulator`, `SyntheticFixSettings`,
  `HeadingAidingFixture` (streams, `FixNoise`, `Source`, `INDEPENDENT_FIX_SEEDS`), `Metrics`,
  `ExternalMeasurementLatencyScenariosTest`, `HeadingAidingScenariosTest`, `PoseDriftScenariosTest` (#17 scenarios).
- Docs: `docs/modules/ROOT/pages/pose-error-state-filter.adoc` (section "Position update", "Assumptions and limits"),
  `external-measurements.adoc` ("no gating and no outlier rejection" is stated there and in the `ExternalMeasurementUpdater`
  contract text), `pose-estimators.adoc`; `CHANGELOG.md` `[Unreleased]`; `CLAUDE.md` "Known state".
- Stack: Kotlin, Android library (`lib/`), JUnit 4 + MockK (mocks released with `releaseMocks()` in `@AfterClass`), Gradle on JDK 21.
  Key for tasks: `android`.

## Implementation steps

### Group 1 — filter statistic/re-initialisation and settings. Parallelizable: yes (different files and test classes)

- [x] Task 1. Gate statistic and position re-initialisation in the filter _(android)_ — implemented in PoseErrorStateKalmanFilter.kt (+ FilterAugmentation.clearCrossRows), tests added in PoseErrorStateKalmanFilterTest.kt (11 tests; 100% line, 97.3% branch; Lint 0 issues)
  - [x] Task 1.1. In `main/processors/pose/PoseErrorStateKalmanFilter.kt` add
    `fun positionInnovationStatistic(innovationNed: DoubleArray, size: Int, noiseCovarianceNed: Matrix): Double`:
    validates like `updatePosition` (size 2 or 3, finite, valid `R`), builds `S = P[pos,pos] + R` through the existing
    scratch arrays, reuses `invertPositionInnovationCovariance`, returns `δzᵀ S⁻¹ δz`; changes no state of the filter
    (it must not leave `innovationCovarianceInverse` in a state another method relies on), allocates nothing, returns
    `Double.NaN` when `S` is not positive definite instead of throwing.
  - [x] Task 1.2. Add `fun reinitialisePosition(noiseCovarianceNed: Matrix, size: Int)`: sets the leading `size`×`size`
    block of the position covariance to the symmetrised `R`, zeroes the covariance between the replaced position
    states and every other state, keeps the other variances, and re-symmetrises. Check `FilterAugmentation`:
    decide (and document in KDoc) whether the clone/path-length states must also drop their correlation with the
    replaced states (preferred, to keep `P` consistent) or the distance in progress is invalidated.
  - [x] Task 1.3. Tests in `test/processors/pose/PoseErrorStateKalmanFilterTest.kt`: the statistic equals a hand-computed
    value for 2D and 3D with correlated `R`; it leaves the filter bit-identical (compare covariance before/after);
    `NaN` for a non positive definite `S`; `reinitialisePosition` sets the block, clears cross terms, keeps `P`
    symmetric and positive semi-definite; argument validation; no allocation (follow the existing allocation tests).
- [x] Task 2. New parameters in `PoseFilterSettings` _(android)_ — implemented (PoseFilterSettings.kt, PoseFilterSettingsTest.kt) (5 new tests; 100% line and branch; Lint 0 issues)
  - [x] Task 2.1. In `main/processors/pose/PoseFilterSettings.kt` add an enum `PositionFixGateAction { REJECT, INFLATE }`
    and the properties `positionFixGateConfidence` (0.99), `positionFixGateAction` (`REJECT`),
    `positionFixReinitialisationCount` (5, 0 disables), `positionFixNoiseInflation` (1.0, ≥ 1) and
    `minPositionFixIntervalSeconds` (0.0, ≥ 0), each with a `DEFAULT_*` constant, validation in `init`
    (confidence in (0,1), finite values) and KDoc with units and the reason of the default; update the class KDoc.
    Keep a single constructor with default arguments (no overloads, `CLAUDE.md` "API design").
  - [x] Task 2.2. Extend `test/processors/pose/PoseFilterSettingsTest.kt`: defaults, validation of every new property,
    `copy` keeps them; check that `SensorNoiseProfile`-derived settings keep the new fields at their defaults.

### Group 2 — processor and estimator. Parallelizable: no — Task 4 exposes what Task 3 adds to `LocalPoseProcessor`

- [x] Task 3. Gate, inflation, rate limit and re-initialisation in the built-in updater _(android)_ — implemented in LocalPoseProcessor.kt, tests in LocalPoseProcessorPositionFixGatingTest.kt (11 tests; LocalPoseProcessor 98.7% line, 91.3% branch; Lint 0 issues); HeadingAidingScenariosTest and HeadingHypothesisBankScenariosTest now pass explicit gate settings so they keep characterising aiding without the gate.
  - [x] Task 3.1. In `main/processors/pose/LocalPoseProcessor.kt`, in `updatePositionWithFix`, after the rotated `R` is
    validated: skip the fix when `minPositionFixIntervalSeconds` has not elapsed since the last applied fix
    (`skippedFixCount`); multiply `R` by `positionFixNoiseInflation` in the scratch covariance (no allocation);
    compute `nis = filter.positionInnovationStatistic(...)` against the threshold `ConfidenceFactor.joint(confidence, size)²`
    (precompute per size once, not per fix). `nis ≤ threshold` → apply as today and reset the consecutive-rejection
    counter. Otherwise `REJECT` → return `false`, count `rejectedFixCount`; `INFLATE` → scale `R` by `nis / threshold`,
    count `inflatedFixCount`, apply. A `NaN` statistic is treated as a rejection.
  - [x] Task 3.2. Re-initialisation: when consecutive rejections reach `positionFixReinitialisationCount`, call
    `filter.reinitialisePosition`, set `dn/de(/dd)` from the fix (`innovation` is the fix minus the historic state: add it to the
    current nominal position, i.e. the position at the fix time moved to the fix), move `heldDisplacement` as the update path
    does, `computeAcceleration`, `acceptFix`, `reinitialisationCount++`, reset the consecutive counter, return `true` so the
    pipeline shifts the history by the position change. Heading and tilt corrections are not applied by this path.
  - [x] Task 3.3. Reset all counters and the consecutive counter in `reset()` and in `adoptExternalMeasurements`; the
    fault path (`recoverFromFilterFault`) must also clear the consecutive counter. Public read-only
    properties `rejectedFixCount`, `inflatedFixCount`, `skippedFixCount`, `reinitialisationCount` with KDoc; update the
    "Heading aiding" / position fix KDoc that says there is no gating.
  - [x] Task 3.4. Tests in `test/processors/pose/LocalPoseProcessorExternalMeasurementsTest.kt` and
    `LocalPoseProcessorHeadingAidingTest.kt` (or a new `LocalPoseProcessorPositionFixGatingTest.kt` if the files are too
    long): a fix inside the gate is applied; one 20 m away is rejected and the position moves by less than 0.5 m;
    `INFLATE` applies it with a smaller correction than the plain update; the rate limit skips a close fix and counts
    it; re-initialisation after N consecutive outliers moves the position to the fix, shrinks the covariance to `R`,
    and does not fire with count 0; a fix while `UNALIGNED` is never gated; a caller-supplied updater is not gated;
    counters reset on `reset()`.
- [x] Task 4. Expose the counters in `LocalPoseEstimator` _(android)_ — implemented in LocalPoseEstimator.kt, tests in LocalPoseEstimatorExternalMeasurementsTest.kt (3 tests; LocalPoseEstimator 99.8% line, 94.4% branch; Lint 0 issues).
  - [x] Task 4.1. In `main/estimators/pose/LocalPoseEstimator.kt` delegate the four counters (same KDoc style as the
    existing external-measurement counters); no new constructor parameters (the settings travel in `PoseFilterSettings`).
  - [x] Task 4.2. Tests in `test/estimators/pose/LocalPoseEstimatorExternalMeasurementsTest.kt` (delegation, reset).

### Group 3 — simulation fixture. Parallelizable: yes (single task)

- [x] Task 5. Fix corruptions in the simulation fixture _(android)_ — new test helper FixCorruptions.kt (outlier, burst, nonLineOfSightBias, delayed) and FixCorruptionsTest.kt (11 tests, all pass; test-only code so no main coverage; Lint 0 issues; secrets scan clean)
  - [x] Task 5.1. In `test/simulation/scenarios/HeadingAidingFixture.kt` (or a new helper next to it) add reusable
    corruptions of a fix list: a single outlier of a given offset at a given time, a burst of outliers, a persistent
    non-line-of-sight bias (offset in the map frame that lasts N seconds, correlated in time), and a measurement latency
    (timestamp delay applied at submission, 0.5 s) — deterministic with `INDEPENDENT_FIX_SEEDS`. Test the corruptions in
    the existing fixture tests (or a new `HeadingAidingFixtureTest`).

### Group 4 — simulation scenarios and interaction checks. Parallelizable: yes (different test files)

- [x] Task 6. Walking scenarios with fixes: accuracy, gate, outliers, bias, latency, NEES _(android)_ — implemented in `PositionFixScenariosTest.kt` (23 tests, 11 `@Ignore`d with the correct assertion), defaults 1.5 / 2.5 s in `PoseFilterSettings`; validated: full suite 8634 tests 0 failed, PoseFilterSettings 100% line and branch, Lint 0 issues, license ok
  - [x] Task 6.1. New `test/simulation/scenarios/PositionFixScenariosTest.kt`: walking scenario (`WalkingWifiScenario.standard`) — group validation pending
    with σ = 4 m fixes every 1, 3 and 5 s at 50/200/500 Hz, true attitude and the known alignment (`alignmentKnown`) so the
    fixes are applied from the start. Report (in the failure message and printed table) the horizontal RMS of the fixes alone
    versus fused and the NEES per run; assert fused < fixes alone for the 3 s case and NEES inside the 95 % bounds at the
    rates where it holds; record every case that fails as an `@Ignore`d test with the correct assertion.
  - [x] Task 6.2. Outlier cases: one fix 20 m away is rejected and moves the position by ≤ 0.5 m; a burst of consecutive — group validation pending
    outliers re-initialises after N fixes; a drift far larger than the gate (start the filter with a wrong position) is
    recovered by re-initialisation instead of locking out the source. Persistent NLOS bias (several seconds) and a
    0.5 s latency (with the history of #57): report RMS and NEES, assert what holds, `@Ignore` what does not.
  - [x] Task 6.3. Choose the defaults of `positionFixNoiseInflation` and `minPositionFixIntervalSeconds` from the NLOS — group validation pending
    scenarios (sweep a small grid, keep the one with consistent NEES and the lowest RMS), set the constants in
    `PoseFilterSettings`, update their KDoc with the figures, and make sure tests that assert the placeholder defaults are
    updated.
  - [x] Task 6.4. Delegate the run to `iru-gate-runner` (Skill `iru-android-test`, selector `*PositionFixScenariosTest`) — run directly with Gradle (no sub-agent available): 23 tests, 11 skipped, 0 failures; group validation pending
    so the output stays out of the main context.
- [x] Task 7. Interaction with zero-velocity updates and the frame chain _(android)_ — LocalPoseProcessorPositionFixInteractionTest.kt; validated: 6 tests pass, 1 @Ignored (fused error at the stop worse than without fixes), Lint 0 issues, license ok
  - [x] Task 7.1. New test (in `test/processors/pose/LocalPoseProcessorPositionFixInteractionTest.kt`): zero-velocity updates at
    rest and fixes always — a walk with a stop shows both kinds of update applied in the same run, the position error at
    the stop does not exceed that of the same run without fixes (`@Ignore`d: fused 0.45 to 3.1 m vs 0.08 to 0.93 m, known limit), and the heading is still never changed by a zero update. Group validation pending.
  - [x] Task 7.2. Frame/uncertainty check: with a map frame rotated by a known yaw and a large yaw uncertainty added with
    `addAlignmentUncertainty`, the NIS of a fix computed by `positionInnovationStatistic` is smaller than with no yaw
    uncertainty (S grows with the lever arm), and the gate admits a fix that is consistent with that uncertainty.
  - [x] Task 7.3. Run the #17 zero-velocity scenarios (`PoseDriftScenariosTest`, `PoseScenariosTest`, `DistanceScenariosTest`,
    `UncertaintyScenariosTest`) through `iru-gate-runner` and confirm they pass unchanged and bit-identical when fixes are off. (Done: 49 tests, 8 already `@Ignore`d, 0 failures, files unedited; group validation pending.)

### Group 5 — documentation and changelog. Parallelizable: yes (single task)

- [x] Task 8. KDoc, Antora pages, changelog, project notes — PoseFilterSettings.kt, PoseErrorStateKalmanFilter.kt (KDoc), pose-error-state-filter.adoc, external-measurements.adoc, pose-estimators.adoc, CHANGELOG.md, CLAUDE.md; docs build and mermaid validation ok, lintDebug ok, full testDebugUnitTest ok (8634 tests, 37 skipped, 0 failed), secrets scan: no new entries
  - [x] Task 8.1. Complete KDoc of every new public member (filter methods, settings, counters), with the equations of the
    gate and the references (Groves 3.4.3, 14.3.1, 16.3.1, 17.3.1).
  - [x] Task 8.2. `docs/modules/ROOT/pages/pose-error-state-filter.adoc`: new section "Absolute position fixes: gate,
    inflation and re-initialisation" (equations of `S`, NIS and the chi-square threshold, the Mermaid flow of
    skip/gate/apply/re-initialise, latency and frames, parameters and their effect, limits) and the figures of Task 6
    (RMS fixes alone vs fused, NEES, outlier, NLOS, latency, chosen defaults). Remove "no gating" statements from
    `external-measurements.adoc` and `pose-estimators.adoc` and point to the new section; list what remains for #60 and #61.
  - [x] Task 8.3. `CHANGELOG.md` under `[Unreleased]` → Added (settings, counters, filter methods, simulation figures,
    known limits); `CLAUDE.md` "Known state" bullet for #59 in the same style as #57 and #58.
  - [x] Task 8.4. Run `/iru-update-docs`, build the docs with `iru-build-docs`, and run `:lib:lintDebug` and the full
    `:lib:testDebugUnitTest` through `iru-gate-runner`.

## Verification (every code group)

- Compile: `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`.
- Tests of the touched classes through `iru-gate-runner` (`iru-android-test`), then the full unit suite and lint once at the end.
- Coverage of new code at least 80 % (`iru-android-coverage`), KDoc audit (`iru-android-dokka`), license headers
  (`iru-check-license`), secrets scan (`iru-check-security`).
- Member ordering as required by `CLAUDE.md` in every file the change creates or edits; mocks released in `@AfterClass`.
