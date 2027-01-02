# Implementation plan: smooth handover between sources of position

## Task summary

Issue #117, part of epic #88. The filter weighs every measurement by its covariance, so there is no
switch between sources, but the published position can still jump when the available signals change:
a constant disagreement between systems, a source that degrades without saying so, and a source that
returns after a long gap. This change defines "smooth" as a metric of the test fixture, measures the
current library on the walks of #112, tries the candidate remedies in order and keeps only what the
measurement supports, and reports each re-initialisation to the caller with a new listener.

Source: GitHub issue #117
Base branch: develop

Decisions taken (challenge them at review):

- The "reported standard deviation of the horizontal position" is `s = sqrt(σN² + σE²)`, from
  `LocalPoseProcessor.getPositionCovariance` in NED. The error is the norm of the horizontal vector
  `(p̂(b) − p̂(a)) − (p(b) − p(a))`.
- Transitions are the instants the walker leaves the building, enters it, enters and leaves the
  degraded zone, and the start and end of the gap. Condition 2 is evaluated over every 1 s window
  that starts in `[T − 1 s, T + 10 s]`; condition 1 over every pair of consecutive samples of the
  run, reported both for the whole run and for the transition windows.
- The re-initialisation listener is notified on the sample thread, as
  `OnExternalMeasurementProcessedListener` is, with primitives only, so nothing is allocated.
- Decision rule for a candidate remedy, fixed before measuring it: keep it only if it makes strictly
  more cells (case × rate × attitude × criterion) pass, raises no 10 s RMS of a non-diverging cell by
  more than 5 % or 0.05 m, and leaves the existing scenarios bit-identical when off. A candidate that
  fails the rule is removed from production code and its figures are recorded in the docs.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "In the scenario of #112 (seeds 1 to 10, 50 / 200 / 500 Hz, true attitude and Kalman attitude) both conditions hold at every transition without offset between systems and with an offset of up to 3 m. A case that does not hold is reported with its figures and recorded as an `@Ignore`d test that asserts the correct behaviour." | Task 1, Task 3, Task 8 |
| 2 | "In the 10 s after each transition the fused horizontal RMS error is not higher than that of the best single source available in that period. A case where it is higher is reported with its figures and recorded as an `@Ignore`d test." | Task 3, Task 8 |
| 3 | "The figures measured before any change (second requirement) and after are in the Antora page, for every case." | Task 3, Task 8, Task 9 |
| 4 | "A test checks that every re-initialisation of each kind raises exactly one event, with the right size for the position ones, and none otherwise." | Task 2, Task 4 |
| 5 | "A test mixes ranges, ranges from received power and fixes of two sources in one run and checks the per-profile counters of #115 and the range counters." | Task 5 |
| 6 | "The Antora page of external measurements has a section on mixing sources, with the settings used and the limits." | Task 9 |
| 7 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 10 |

## Current code state

Production, under `lib/src/main/java/com/irurueta/android/navigation/inertial`:

- `processors/pose/LocalPoseProcessor.kt`:
  - `updatePositionWithFix` (rate limit, inflation, gate, run of rejections per `sourceId`) calls
    `reinitialisePositionFromFix`, which moves `dn`, `de` (and `dd`) by the innovation, increments
    `reinitialisationCount` and tells nobody.
  - `updateRangeWithRange` calls `recordRejectedRange`, which calls
    `PoseErrorStateKalmanFilter.reinitialiseHorizontalCovariance`, increments
    `rangeReinitialisationCount` and tells nobody. The nominal state does not change.
  - `externalMeasurementListener`, `getPositionCovariance`, `getMapPosition`,
    `getPositionFixCounts(profile, result)`.
- `estimators/pose/LocalPoseEstimator.kt` forwards `externalMeasurementListener` through
  `externalListenerForwarder` and exposes the counters under `lock`.
- Settings: `PoseFilterSettings.positionFixProfiles` (#115), `rangeProfiles` (#93),
  `rangeUpdateMode`, offset states per point (`RangeOffsetStates`, #60). There is no offset state
  between groups of sources and no blending of corrections.

Tests, under `lib/src/test/java/com/irurueta/android/navigation/inertial/simulation`:

- `scenarios/IndoorOutdoorScenario.kt`, `IndoorOutdoorWalk.kt`: the walk of #112, with ranges
  indoors, fixes outdoors (degraded within 10 m of the door), a 60 s gap and optional `MapOffset`.
- `scenarios/HandoverRunFixture.kt`: runs one walk through a processor with `rangeUpdateMode` `BOTH`
  and pools horizontal RMS per phase (`AFTER_EXIT`, `AFTER_ENTRY`, `AFTER_GAP` are 10 s windows).
- `scenarios/IndoorOutdoorBaselineScenariosTest.kt`: baseline figures (seeds 1 to 10). The fused
  position is already worse than the source alone after each transition (true attitude, 200 Hz:
  14.5 against 12.4 m after exit, 5.3 against 1.3 m after entry, 89 against 5.1 m after the gap), and
  the Kalman attitude diverges at 50 Hz (#99).
- `PowerToRangeAdapter.kt`, `ReceivedPowerSimulator.kt`, `scenarios/ExternalRunFixture.kt`
  (`fixOf`, `rangeOf`): helpers for a run that mixes sources.

Constraints: no dependency added; no `irurueta-navigation-indoor`; new algorithms pure under
`processors`; no allocation on per-sample paths; every new setting off by default; names independent
of the technology; KDoc on private members; member ordering of `CLAUDE.md`.

## Implementation steps

### Group 1 — Metric and listener

Parallelizable: yes (test fixture only, and production listener only; no shared file).

- [x] Task 1. Implement the smoothness metric in the test fixture _(android)_ — tests in `HandoverSmoothnessMetricTest` (19, all pass; test fixture, outside the coverage report), 0 lint issues.
  - [x] Task 1.1. Add `simulation/HandoverSmoothnessMetric.kt`: fed once per published sample with
    time, estimated and true horizontal position and `s`; given the transition instants, it keeps
    the worst ratio `error / (3 s)` of condition 1 (whole run and transition windows) and
    `error / (3 sqrt(s1² + s2²))` of condition 2 per transition, the count of violations and the
    instant of the worst. A ratio below 1 holds. Reusable across seeds with `add(other)`.
  - [x] Task 1.2. Add `simulation/HandoverSmoothnessMetricTest.kt` with hand-made sequences: no error,
    a single step just below and above each threshold, a step outside any transition window, a
    window that straddles the transition, `s = 0`.
- [x] Task 2. Report re-initialisations with a listener _(android)_ — implemented (`OnReinitialisationListener`, `LocalPoseProcessor`, `LocalPoseEstimator`), minimal tests added (thorough ones in Task 4); line coverage 98.1 % `LocalPoseProcessor`, 99.8 % `LocalPoseEstimator`, new lines all covered, 0 lint issues.
  - [x] Task 2.1. Add `processors/pose/OnReinitialisationListener.kt`: an interface with
    `onPositionReinitialised(timestampNs, sourceId, profile, deltaNorthMeters, deltaEastMeters,
    deltaDownMeters)` (`deltaDown` is 0 for a horizontal-only fix) and
    `onRangeCovarianceReinitialised(timestampNs, sourceId, positionStandardDeviationMeters)`,
    each with KDoc: when it is raised, thread, units, frame (NED), what an application can do, and
    that the floor and alignment re-initialisations do not raise it.
  - [x] Task 2.2. In `LocalPoseProcessor` add `var reinitialisationListener` and call it once at the
    end of `reinitialisePositionFromFix` (state already consistent) and of the re-initialising
    branch of `recordRejectedRange`. Counters unchanged. No allocation.
  - [x] Task 2.3. In `LocalPoseEstimator` add `var reinitialisationListener` forwarded the same way as
    `externalMeasurementListener`, with KDoc on the thread and on reading pose getters inside it.

### Group 2 — Baseline measurement and listener tests

Parallelizable: yes (separate new test files).

- [x] Task 3. Measure the current library against both conditions (before any other change) _(android)_ — `HandoverRunFixture`, `IndoorOutdoorScenario`, `HandoverSmoothnessScenariosTest`; group validated: affected tests pass, 0 lint issues (test code only, no production coverage to measure).
  - [x] Task 3.1. Extend `HandoverRunFixture`: enable the position covariance, feed
    `HandoverSmoothnessMetric`, add the transition instants (degraded zone found from
    `IndoorOutdoorWalk.doorDistance` and `Options.degradedRadiusMeters`) to
    `IndoorOutdoorScenario.Data`, and add 10 s phases after the degraded zone boundaries only if
    they differ from exit and entry. Processor settings become a parameter with today's as default.
    `IndoorOutdoorBaselineScenariosTest` must pass unchanged.
  - [x] Task 3.2. Add `scenarios/HandoverSmoothnessScenariosTest.kt`: cases offset 0 / 1 / 3 / 5 m
    (default walk), no gap (degraded zone on its own) and the 60 s gap; 50 / 200 / 500 Hz; true and
    Kalman attitude; seeds 1 to 10 in parallel. Print and assert the measured worst ratios,
    violation counts, re-initialisations and 10 s RMS against the best source, with the tolerance and
    the diverging-figure policy of the baseline test. Save the printed table for the docs.
- [x] Task 4. Test the re-initialisation events _(android)_ — implemented (`LocalPoseProcessorReinitialisationListenerTest`, `LocalPoseEstimatorExternalMeasurementsTest`), tests added and passing; group validated: affected tests pass, 0 lint issues (test code only, no production coverage to measure).
  - [x] Task 4.1. Add `processors/pose/LocalPoseProcessorReinitialisationListenerTest.kt`: a run of
    far fixes re-initialises the position with one event whose size equals the change of
    `getPosition` across that sample (3D and horizontal-only); ranges of two points re-initialise the
    covariance with one event; accepted, skipped, rejected-below-count and `INFLATE`d measurements
    raise none; two re-initialisations raise two; `null` listener is accepted; events equal the
    counters over a scenario run.
  - [x] Task 4.2. In `LocalPoseEstimator`'s tests check the forwarding and that the listener can be
    replaced after construction; release any mock in `@AfterClass`.

### Group 3 — Mixed sources and first candidate

Parallelizable: yes (separate new test files; test code only).

- [x] Task 5. Mix ranges, power ranges and fixes of two sources in one run _(android)_ — `MixedSourcesScenariosTest` (2 tests pass), 0 lint issues (test code only, no production coverage to measure).
  - [x] Task 5.1. Add `scenarios/MixedSourcesScenariosTest.kt`: RTT-like ranges (profile 0), ranges
    from received power through `PowerToRangeAdapter` (own range profile), range fixes of one
    `sourceId` and profile, and global (geodetic) fixes of another on the geo-referenced map; assert
    each per-profile `PositionFixCounts` against what was submitted, their sum against the totals,
    and the range counters (rejected, ignored, inflated, re-initialised).
- [x] Task 6. Evaluate settings per profile (candidate 1, no production change) _(android)_ — `HandoverCandidatesScenariosTest` (1 test passes, the full sweep is skipped unless `HANDOVER_SWEEP_OUTPUT` is set), 0 lint issues. **Decision: no candidate kept**: none of the 23 passes more than the defaults' 22 of 90 cells (best that changes a verdict: inflation 3, interval 0, 21 cells, rises up to 14.5 m).
  - [x] Task 6.1. Add `scenarios/HandoverCandidatesScenariosTest.kt`: sweep with the existing
    settings of the outdoor fix profile (inflation 1.5 / 3, minimum interval 2.5 / 0 s, gate `REJECT`
    / `INFLATE`, re-initialisation count 5 / 10 / 0) over the failing cells of Task 3; apply the
    decision rule; assert the figures of the chosen profile and of the defaults.

### Group 4 — Offset between systems (candidate 2)

Parallelizable: yes (single task). Depends on Group 3.

- [x] Task 7. Prototype, measure and keep or remove an offset state between groups of sources _(android)_ — **Decision: removed**: on the #112 walk it passes 13 of 90 cells against 22, with 54 non-diverging 10 s RMS windows risen above 5 % or 0.05 m (largest 1.742 m); overlap case (ranges also outdoors within 10 m of the door) 29 against 25 but 40 windows risen (largest 7.663 m). No production or test code left, lint 0 issues, no coverage to measure. Figures in the session file `handover-candidate2.txt`.
  - [x] Task 7.1. Only for the cells still failing after Task 6 that involve an offset between
    systems: a horizontal offset (north, east) of the fixes of a position fix profile relative to
    the other sources, estimated as augmented states while both are observable, following the
    mechanism of `RangeOffsetStates`, enabled by a new `PositionFixProfileSettings` value off by
    default, with a getter of the estimate and its sigma. Add a rotation only if the offset alone is
    kept and a rotated-map case needs it.
  - [x] Task 7.2. Unit tests of the update (observability, slot reset, no allocation, bit-identical
    when off) and the comparison of Task 6.1 with and without it.
    The unit tests (observability, slot reset, no allocation) were not written: the decision rule
    removed the prototype after the measurement. Only the comparison and a check of the update
    against a dense 17-state Kalman update were done.
  - [x] Task 7.3. Apply the decision rule. If it fails, remove the production code and its unit tests
    and record the figures and the reason. Note that an offset is only observable while both groups
    are available, which in the walk of #112 is nowhere (ranges only indoors, fixes only outdoors);
    add the overlap case needed to measure it fairly, and report both.

### Group 5 — Blend after a re-initialisation (candidate 3)

Parallelizable: yes (single task). Depends on Group 4 (same files).

- [x] Task 8. Prototype, measure and keep or remove a slower blend, then fix the acceptance tests _(android)_ — group validated: affected tests pass, 0 lint issues (test code only, no production coverage to measure).
  - [x] Task 8.1. Only if the violations that remain come from re-initialisations: publish the jump of
    a position re-initialisation over a configurable time constant (state of the filter unchanged,
    published position offset decaying with `exp(−dt / τ)`), new `PoseFilterSettings` value off by
    default, consistent across `getPosition`, `getMapPosition` and the global outputs. Unit tests and
    measurement; keep or remove with the decision rule. If no violation comes from a
    re-initialisation, do not write it and record that.
    **Decision: removed.** Prototyped in the test fixture only with τ = 1, 5, 20 and 60 s, fixed before
    measuring: 0 of the 15 cells that it can change (Kalman attitude, 50 Hz) pass with any of them, so the
    total stays 22 of 90; condition 2 gets worse (worst ratio up to 31). No production or test code left.
  - [x] Task 8.2. In `HandoverSmoothnessScenariosTest` add one test per criterion and case asserting
    the correct behaviour (both ratios below 1; fused 10 s RMS not above the best source): active
    where it holds, `@Ignore` with the figures in the reason where it does not. Record the "after"
    table next to the "before" one of Task 3.
    20 tests added to `HandoverSmoothnessScenariosTest`: 5 active (C2 cells that pass), 15 `@Ignore`d (all 15
    fail when enabled). No remedy was kept, so the "after" table equals the "before" one (22 of 90 cells);
    saved in the session file `handover-after.txt`.

### Group 6 — Documentation

Parallelizable: yes (single task).

- [x] Task 9. Document the metric, the listener, mixing sources and the limits
  - [x] Task 9.1. `docs/modules/ROOT/pages/external-measurements.adoc`: section on mixing sources
    (settings used, metric definition, before and after figures for every case, candidates kept and
    removed, limits) and the listener.
  - [x] Task 9.2. Update `pose-estimators.adoc`, `simulation-tests.adoc`, `whats-new.adoc` and
    `reference.adoc` where they list listeners, fixtures or settings.
  - [x] Task 9.3. Add the #117 entry to "Known state" of `CLAUDE.md`: measured figures, decisions,
    known limits, number of `@Ignore`d tests, added CI time.
    Done after the user approved the draft.

### Group 7 — Final verification

Parallelizable: yes (single task).

- [x] Task 10. Verify the whole change
  - [x] Task 10.1. Run `./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` through
    `iru-gate-runner`; confirm `gradle/libs.versions.toml` is unchanged and that the existing
    scenario tests pass without changed figures.
