# Implementation plan: settings and counters per profile for position fixes, and time-correlated fix errors

## Task summary

The robust position updates of #59 have one set of settings for every source of fixes, tuned for fixes of 4 m every
3 s: the 2.5 s minimum interval discards most fixes of a source that gives one per second. This change gives position
fixes a caller-chosen **profile** (as ranges have since #93), with per-profile overrides of the gate and rate settings
and per-profile counters, and measures three ways of handling time-correlated fix errors with the simulated source of
#112 (noise inflation, minimum interval, an offset state per source). The offset state is kept only if it passes the
rule of the issue.

Source: GitHub issue #115
Base branch: develop

Decisions:

- **Run of rejections per `sourceId`** (chosen by the user). The issue says it is tracked per source "as today", but in
  the code it is one for all sources (`LocalPoseProcessor.consecutiveGateFailures`). It becomes per source: identical
  with one source of fixes, different when several sources interleave. This is the one change of behaviour without
  profiles and must be stated in the docs and in the PR.
- **Counters are read as a snapshot** into a reusable `PositionFixCounts` (consistent under the estimator lock, no
  allocation), and a global `appliedFixCount` is added.
- **A profile without element counts as profile 0**, as it behaves as profile 0. To count a profile separately without
  changing its behaviour, give it an element with every property `null`.
- **"Applied"** is an update applied by the built-in updater, inflated ones included. A re-initialisation is counted
  apart, so `applied + skipped + rejected + reinitialisations` is every fix the built-in gate handled.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "A unit test shows that two profiles with different minimum intervals and inflations are applied to the fixes of their own profile only, and that the per-profile counters of applied, skipped, rejected and inflated fixes and of re-initialisations are right for each and add up to the global ones." | Task 3, Task 3.3 |
| 2 | "In simulation (seeds 1 to 10, 50 / 200 / 500 Hz, true attitude and Kalman attitude, outdoor walk of #112 with fixes every second), the fused horizontal RMS error is lower than that of the fixes alone with the proposed profile. A case where it is not is reported with its figures and recorded as an `@Ignore`d test that asserts the correct behaviour." | Task 8 |
| 3 | "In the same runs the share of position errors inside the reported 95 % region is given for the default settings and for the proposed profile; where it is below 0.90 the limit is recorded as an `@Ignore`d test and in the documentation." | Task 8, Task 9 |
| 4 | "The comparison of the three ways (RMS error, consistency and cost per update) is in the Antora page of external measurements, with the decision on the offset state." | Task 5, Task 6, Task 7, Task 9 |
| 5 | "A test shows no allocation when reading the per-profile counters." | Task 3.4 |
| 6 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 9.4 |

## Current code state

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` unless stated otherwise.

- `processors/pose/PoseFilterSettings.kt`: data class with `positionFixGateConfidence`, `positionFixGateAction`,
  `positionFixReinitialisationCount`, `positionFixNoiseInflation`, `minPositionFixIntervalSeconds`, and
  `rangeProfiles: List<RangeProfileSettings>` with `...Of(profile)` accessors.
- `processors/pose/RangeProfileSettings.kt`: the pattern to copy (nullable overrides, `require` in `init`).
- `processors/pose/LocalPoseProcessor.kt`:
  - gate path of a fix around line 5000: interval per source (`fixSourceIds`, `fixSourceTimesNs`, 8 slots),
    inflation, `positionInnovationStatistic`, run of rejections, `reinitialisePositionFromFix`, `markFixApplied`;
  - global counters `rejectedFixCount`, `inflatedFixCount`, `skippedFixCount`, `reinitialisationCount`; reset in
    `resetFixGate`; no applied counter;
  - gate thresholds `gateThreshold2D` / `gateThreshold3D` computed once in the private `HeadingAiding` class, with
    per-profile thresholds for ranges already.
- `processors/pose/PoseErrorStateKalmanFilter.kt`: `updatePosition`, `positionInnovationStatistic`,
  `reinitialisePosition`; augmentation states are updated through `augmentation` and `rangeOffsets`.
- `processors/pose/RangeOffsetStates.kt`: scalar augmented states with joint covariance `[P C; Cᵀ Σ]`, constant or
  Gauss-Markov dynamics, `updateBlock` (any 15-state measurement), `updateRange`, slot recycling.
- `processors/external/`: `PositionFixMeasurement`, `GlobalPositionFixMeasurement` (no profile), `RangeMeasurement`
  (`profile` + `setProfile`, reset to 0 by `set`), `MeasurementQueue` (copies into slots), `GeoReferenceSupport`
  (global to map fix), `ExternalMeasurementPipeline.profileOf` (result profile, ranges only).
- `estimators/pose/LocalPoseEstimator.kt`: `submitPositionFix`, `submitGeodeticPositionFix`,
  `submitEcefPositionFix` (`@JvmOverloads`, no profile), counter properties under `lock`.
- Tests (`lib/src/test/java/com/irurueta/android/navigation/inertial/simulation`): `SyntheticFixSettings.outdoor()`
  (1 s, 3 m correlated over 30 s plus 1 m white, 0.5 s latency), `scenarios/IndoorOutdoorScenario.outdoor(rate, seed)`,
  `scenarios/HandoverRunFixture`, `scenarios/ExternalRunFixture`. Baseline on that walk at 200 Hz: fused 5.33 / 5.73 m
  against 4.51 m for the fixes alone (true / Kalman); Kalman at 50 Hz diverges to 26.8 m (#99).

Conventions (`CLAUDE.md`): setters rather than constructor overloads, no allocation on per-sample paths, member
ordering, mocks released in `@AfterClass`, complete KDoc plus Antora pages, no technology names.

## Implementation steps

### Group 1 — Public types (Parallelizable: yes)

- [x] Task 1. Give position fixes a profile _(android)_ — tests in the measurement, queue, pipeline, global conversion and estimator test classes (unit-test line / branch coverage: PositionFixMeasurement and GlobalPositionFixMeasurement 100 / 100%, GeoReferenceSupport 98.5 / 88.6%, ExternalMeasurementPipeline 97.5 / 89.1%, LocalPoseEstimator 99.8 / 93.9%), no new Lint issues.
  - [x] Task 1.1. Add `profile: Int` (private set) and `setProfile(profile)` to
    `processors/external/PositionFixMeasurement.kt` and `GlobalPositionFixMeasurement.kt`, as in `RangeMeasurement`:
    `set` / `setGeodetic` / `setEcef` reset it to 0, `copyFrom` copies it, negative throws. KDoc: a number chosen by
    the caller, with no meaning about the technology.
  - [x] Task 1.2. Keep the profile through `MeasurementQueue`, the global-to-map conversion in
    `GeoReferenceSupport.resolve`, and report it in `ExternalMeasurementResult.profile`
    (`ExternalMeasurementPipeline.profileOf`).
  - [x] Task 1.3. Add a trailing `profile: Int = 0` to the primitive `submit*PositionFix` methods of
    `LocalPoseEstimator` (`@JvmOverloads` keeps the existing Java signatures).
  - [x] Task 1.4. Tests: extend the measurement, queue, pipeline, global conversion and estimator tests.
- [x] Task 2. Add the settings and counts classes _(android)_ — tests in PositionFixProfileSettingsTest and PositionFixCountsTest (PositionFixProfileSettings 100 / 100%, PositionFixCounts 100% line, PoseFilterSettings 93.9 / 76.2%), no new Lint issues.
  - [x] Task 2.1. New `processors/pose/PositionFixProfileSettings.kt`: data class with nullable
    `positionFixGateConfidence`, `positionFixGateAction`, `positionFixReinitialisationCount`,
    `positionFixNoiseInflation`, `minPositionFixIntervalSeconds`, validated as in `PoseFilterSettings`.
  - [x] Task 2.2. Add `positionFixProfiles: List<PositionFixProfileSettings> = emptyList()` to `PoseFilterSettings`
    with internal `...Of(profile)` accessors (element `k - 1` for profile `k`; profile 0 or beyond the list uses
    the values of the class).
  - [x] Task 2.3. New `processors/pose/PositionFixCounts.kt`: reusable result with `profile`, `applied`, `skipped`,
    `rejected`, `inflated`, `reinitialisations`; values set only inside the library.
  - [x] Task 2.4. Unit tests of validation, inheritance and the empty default.

### Group 2 — Gate per profile (Parallelizable: no — both tasks edit the gate path of `LocalPoseProcessor`)

- [x] Task 3. Apply the settings of each fix's profile and count per profile _(android)_ — tests in LocalPoseProcessorPositionFixProfileTest and LocalPoseEstimatorExternalMeasurementsTest (unit-test line / branch coverage: LocalPoseProcessor 98.0 / 89.2%, LocalPoseEstimator 99.8 / 93.9%, PositionFixCounts 100% line), full :lib suite passing, no new Lint issues.
  - [x] Task 3.1. In the gate path, read interval, inflation, gate action and re-initialisation count of
    `fix.profile`; compute the 2D and 3D gate thresholds of each profile once in `HeadingAiding`.
  - [x] Task 3.2. Counters in preallocated arrays of size `positionFixProfiles.size + 1`, cleared by `resetFixGate`;
    add `appliedFixCount`; add `getPositionFixCounts(profile, result): Boolean` (`false` for a profile without
    counters: negative or beyond the list) to the processor, and the same plus `appliedFixCount` to
    `LocalPoseEstimator` under `lock`. The existing global counters keep their meaning.
  - [x] Task 3.3. Unit test: two profiles with different intervals and inflations, with applied, skipped, rejected,
    inflated (profile with `INFLATE`) and re-initialised fixes; each profile's counts and their sum equal to the
    global ones; a fix without profile behaves as before.
  - [x] Task 3.4. Test that reading the counts 1000 times allocates 0 bytes, with the allocation helper of the
    existing allocation tests (skipped under the JaCoCo agent, as they are).
- [x] Task 4. Track the run of rejections per `sourceId` _(android)_ — tests in LocalPoseProcessorPositionFixGatingTest (LocalPoseProcessor 98.0 / 89.2%, PoseFilterSettings 100 / 100%), full :lib suite passing, no new Lint issues.
  - [x] Task 4.1. A table of its own (preallocated, 8 slots, keyed by `sourceId`, recycling the least recently
    rejected) with the count, the time and the innovation of the first rejection. The interval table is unchanged.
  - [x] Task 4.2. An applied fix ends only the run of its source. A re-initialisation (the position is replaced) and
    a filter fault end every run.
  - [x] Task 4.3. Keep the velocity growth of `reinitialisePositionFromFix` right when another source corrects the
    position during a run: accumulate the position corrections of applied fixes and compare
    `innovation + accumulated` of the first and last fix. With one source nothing is applied during a run, so the
    result is unchanged.
  - [x] Task 4.4. Tests: two interleaved sources where the good one does not reset the run of the bad one; the
    velocity variance with a correction in between; single-source behaviour unchanged.
  - [x] Task 4.5. Update the gating KDoc of `LocalPoseProcessor` and of `PoseFilterSettings`.

### Group 3 — Inflation and interval (Parallelizable: yes)

- [x] Task 5. Sweep noise inflation and minimum interval on the outdoor walk _(android)_
  - [x] Task 5.1. New `simulation/scenarios/CorrelatedFixFixture.kt`: run `IndoorOutdoorScenario.outdoor` with a
    given `PoseFilterSettings` and attitude, returning horizontal RMS of the fused position and of the fixes alone,
    the share of samples with `eᵀ P_h⁻¹ e ≤ 5.991` (horizontal 95 % region), and the fix counts.
  - [x] Task 5.2. Sweep at 200 Hz, both attitudes, seeds 1 to 10: inflation {1, 1.5, 3, 5, 8, 12} × interval
    {0, 1, 2.5, 5, 10, 30} s. Then confirm the best candidates of each way at 50 and 500 Hz. The sweep itself is not
    committed as a test.
  - [x] Task 5.3. New `CorrelatedFixScenariosTest.kt` asserting the recorded figures of the default, the best
    inflation and the best interval. Keep the added run time small (simulations run in PR CI): share the inertial
    samples and attitudes between cases, seeds in parallel.
  Done: CorrelatedFixFixture and CorrelatedFixScenariosTest (3 tests, about 24 s; test code only, so no coverage
  target), full :lib suite passing, no new Lint issues. No case beats the fixes alone (4.51 m). Default 5.33 / 5.73 m
  (share 0.96 / 0.96), best inflation 3 with interval 0: 4.90 / 5.16 m (0.93 / 0.91), best interval 5 s with inflation
  1: 6.14 / 6.76 m (0.97 / 0.96), 200 Hz, true / Kalman.

### Group 4 — Offset state (Parallelizable: no — Task 7 measures what Task 6 builds)

- [x] Task 6. Prototype an offset state per source of fixes _(android)_
  - [x] Task 6.1. Add nullable `positionFixOffsetStandardDeviation` and `positionFixOffsetTimeConstantSeconds` to
    `PositionFixProfileSettings`; off when `null`, and bit-identical then.
  - [x] Task 6.2. Hold north and east offsets of each source as Gauss-Markov slots of the augmented-state structure
    of `RangeOffsetStates`, so the cross covariance with range offsets comes for free. Fix and range slots have
    separate capacities and are never recycled into each other.
  - [x] Task 6.3. With `δp = p̂ − p` and `δo = o − ô`: `δz = z − p̂ − ô`, `H_a = [−I on position, +I on the offsets]`,
    `S = P_pp − C_po − C_poᵀ + Σ_oo + R_w`. Use it in `updatePosition`, `positionInnovationStatistic` and
    `reinitialisePosition` (clear the cross rows). `R_w` is the reported horizontal covariance times the inflation
    minus `σ_o²`, floored to a positive fraction of it so it stays valid.
  - [x] Task 6.4. Tests: the update against a dense reference computation of the augmented system; symmetric and
    positive semi-definite covariance over a long run; a known constant offset is absorbed; 0 bytes allocated per
    update; defaults unchanged.
- [x] Task 7. Compare the three ways and decide _(android)_
  - [x] Task 7.1. Sweep `σ_o` and time constant at 200 Hz, confirm at 50 and 500 Hz; measure the cost per update of
    the three ways (as `DistanceCostBenchmarkTest` does).
  - [x] Task 7.2. Apply the rule, against the best per-profile inflation, at **each** of 50 / 200 / 500 Hz: keep the
    offset state only if it lowers the fused horizontal RMS by at least 10 % or brings the 95 % share closer to 0.95
    by at least 0.05. State how the true and Kalman attitudes are counted: the rule must hold with both, excluding a
    case that diverges for every way (Kalman at 50 Hz, #99), which is reported.
  - [x] Task 7.3. If it fails, remove Task 6 entirely (settings, states, tests) and keep the figures for the docs.
    If it passes, keep it, extend `CorrelatedFixScenariosTest` and handle its counters and reset.
  Done: **offset state removed (rule failed)**. Prototyped (checked against a dense reference, SPD, 0 bytes per
  update), swept with 536 configurations of sigma_o / tau / inflation at 200 Hz (interval 0), confirmed at 50 and
  500 Hz. Rule (10 % lower RMS or share 0.05 closer to 0.95, at each rate, true and Kalman) not met: true attitude
  best 4.412 m against 4.406 needed at 200 Hz (4.407 / 4.400 at 50 Hz, 4.414 / 4.406 at 500 Hz; the share can gain
  at most 0.020), and 4.454 m among the configurations that pass with the Kalman one. Kalman alone passes at 200 and
  500 Hz (sigma_o 3 m, tau 10 s, inflation 1: 4.540 / 4.518 m against 5.155 / 5.170); Kalman at 50 Hz diverges
  (12.9 m or more, #99). Cost per delivered fix: inflation about 6.3 us, offset state 6.3 us plus about 0.2 us per
  sample of propagation (1.81 to 2.02 us), interval 5 s about 1.4 us (most fixes skipped). All Task 6 code and tests
  were removed; no production or test file differs from the state after Group 3.

### Group 5 — Acceptance and documentation (Parallelizable: no — the docs report the figures of Task 8)

- [x] Task 8. Choose the example profile and record the acceptance figures _(android)_
  - [x] Task 8.1. Choose the profile for a source of one fix per second with a time-correlated error from Tasks 5
    and 7. Example values only; no default changes.
  - [x] Task 8.2. In `CorrelatedFixScenariosTest`, for seeds 1 to 10, 50 / 200 / 500 Hz, true and Kalman attitude:
    fused RMS lower than the fixes alone with the proposed profile, and the 95 % share for the default and the
    proposed settings. A case that fails (RMS not lower, or share below 0.90) is an `@Ignore`d test asserting the
    correct behaviour, with its figures in the KDoc.
  - [x] Task 8.3. If the Kalman figures at 50 Hz or elsewhere differ between processors (diverging filter), assert
    them as bounds, as `IndoorOutdoorBaselineScenariosTest` does.
  Done: proposed profile noise inflation 3, minimum interval 0. CorrelatedFixScenariosTest: 5 tests, 2 of them
  `@Ignore`d (fused error not lower than the fixes alone in any case; Kalman at 50 Hz share below 0.90, default 0.558,
  proposed 0.535); test code only, no added CI time.
- [x] Task 9. Document and verify
  - [x] Task 9.1. `docs/modules/ROOT/pages/external-measurements.adoc`: a section on profiles and counters (data
    flow, equations, parameters, the per-source run), the comparison table of the three ways (RMS, consistency, cost
    per update), the decision on the offset state, the example profile and the limits.
  - [x] Task 9.2. `whats-new.adoc` (including the change of the rejection run), `reference.adoc` and
    `pose-error-state-filter.adoc` where they describe the gate or the offset states.
  - [x] Task 9.3. "Known state" of `CLAUDE.md`: a #115 entry with the figures and known limits, and correct the #59
    text on the run of rejections.
    (drafted, not applied: patch outside the repository, `claude_md_115.patch` in the session scratchpad.)
  - [x] Task 9.4. Run `:lib:testDebugUnitTest` and `:lib:lintDebug` through `iru-gate-runner`; confirm
    `git diff develop -- gradle/libs.versions.toml` is empty.
  Done (9.1, 9.2, 9.4): external-measurements, pose-error-state-filter, reference and whats-new pages updated;
  `:lib:testDebugUnitTest` 9496 tests, 0 failures, 79 skipped; `:lib:lintDebug` 0 issues; no change in
  `libs.versions.toml`. Task 9 stays open until 9.3 is applied.
