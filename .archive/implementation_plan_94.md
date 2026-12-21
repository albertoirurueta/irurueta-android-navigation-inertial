# Implementation plan: fused map position (and covariance) at a past timestamp

## Task summary

Issue #94 (part of the aided 6DoF epic #55) asks for a query that gives the **map-frame position at a past
timestamp**, with its **covariance**, into a reusable result and with a status (available, too old, in the future, not
aligned). The future fusion library needs it to locate radio readings that arrive late (a scan result carries the time
at which each access point was seen) while the user walks. `StateHistory` already stores and interpolates the nominal
position, velocity and attitude of the last `historyWindowSeconds` (2 s), but only the external-measurement pipeline
uses it, and it stores no covariance. Estimating access point positions is out of scope (it belongs to the fusion
library). Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #94
Base branch: develop

Decisions made on the user's behalf (visible so they can be challenged at review):

- **Technology-independent API.** Names say "map position at a time", not Wi-Fi or RTT. The timestamp is the caller's, on
  the clock of the inertial sensors (the readings of `irurueta-navigation-indoor` carry none). No dependency on
  `irurueta-navigation-indoor`; accepts and returns primitives (`DoubleArray`, `Long`).
- **Status.** New enum `HistoricPositionStatus`: `AVAILABLE`, `TOO_OLD` (before the oldest stored state, or older than
  the window), `IN_FUTURE` (after the newest stored state), `NOT_ALIGNED` and `NOT_AVAILABLE` (no history: no
  `externalSettings`, or no sample processed yet; the issue's four statuses plus the case that cannot be avoided).
  `NOT_ALIGNED` means the map alignment is not known: `headingAidingSettings` given and `headingAidingState ==
  UNALIGNED`. Without heading aiding the alignment is whatever the caller wrote in `mapAlignment`, exactly as for
  `getMapPosition`, so it is not `NOT_ALIGNED`. The status is returned, the result is left untouched unless `AVAILABLE`.
- **Positions are always expressed with the current alignment and the current (corrected) history.** A past position is
  a snapshot of today's best estimate, not a replay of what was reported then. This is documented (task 15), measured
  (task 12) and not "fixed".
- **Covariance: both options are implemented, measured and the better one documented, as #93 did.**
  Option A (always available, no cost): the **current** 3x3 position block `P` rotated to the map. Option B (opt-in
  `ExternalMeasurementSettings.historyStoresCovariance`, default `false`): the 3x3 block stored per history entry
  (6 doubles of the upper triangle per entry: 48 KB with the 1002 entries of the defaults) and interpolated linearly.
  Neither is smoothed: the stored one does not learn from later corrections. The default stays `false` unless the
  simulation shows B is materially more consistent (decision rule written into the test class KDoc before the numbers
  are read, task 12); if B is not better it is removed again.
- **No change to the default `historyWindowSeconds` (2 s)**: tests assert defaults. A caller with older readings raises
  it through the existing setting; the docs say how much memory it costs.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "In simulation, the position at a past timestamp matches the one that was reported at that time, apart from later corrections, at 50/200/500 Hz." | Task 8, Task 9 |
| 2 | "The covariance is consistent with the real error wherever the current one is." | Task 5, Task 9 |
| 3 | "No allocation per sample or per query, and no extra cost when the history is not enabled." | Task 1, Task 2, Task 5, Task 8, Task 10 |
| 4 | derived: a query on `LocalPoseProcessor` and `LocalPoseEstimator` gives the map position at a timestamp into a reusable result with a status (available, too old, in the future, not aligned) | Task 3, Task 5, Task 6, Task 7 |
| 5 | derived: the covariance is given, and storing the 3x3 block per entry was evaluated against the current covariance, with error and cost documented | Task 1, Task 2, Task 9, Task 11 |
| 6 | derived: whether and how a later correction changes past positions already read is stated | Task 9, Task 11 |
| 7 | derived: `external-measurements.adoc` explains how to locate readings, including the limit that an access point that already corrects the filter counts information twice | Task 11 |

## Current code state

- `main/processors/external/StateHistory.kt` (373 lines): preallocated ring buffer, `capacity = ceil(window / minInterval) + 2`.
  `record(t, dn, de, dd, vn, ve, vd, qa, qb, qc, qd)` keeps a sample if `minIntervalNs` passed, else stores it as a
  *provisional* newest entry that the next sample replaces. `shift(dn, de, dd, dvn, dve, dvd)` adds one correction to
  **every** entry. `interpolate(t, ExternalHistoricState, attitude?)` returns `Status.OK / TOO_OLD / IN_FUTURE / EMPTY`
  and does not allocate (position and velocity linear, attitude nlerp). No covariance.
- `main/processors/external/ExternalHistoricState.kt`: reusable snapshot `timestampNs`, `position[3]`, `velocity[3]`,
  `attitude`, `copyFrom`.
- `main/processors/external/ExternalMeasurementPipeline.kt`: owns `val history = StateHistory(window, minInterval)`
  (line ~164), `record(...)` (line ~299, also sets `lastSampleNs` and `ready`), `shiftHistory`, `restartHistory`, `reset`.
  `process()` rejects a measurement older than the window (`timestampNs - measurement.timestampNs > windowNs`) as
  `TOO_OLD` even when the ring still holds a state of that time (line ~343): the new query must apply the same rule.
- `main/processors/external/ExternalMeasurementSettings.kt`: data class `queueCapacity`, `historyWindowSeconds` (2.0),
  `historyMinIntervalSeconds` (0.002), `maxFutureSeconds` (1.0) with companion defaults and `requirePositive`.
- `main/processors/pose/LocalPoseProcessor.kt` (5354 lines): `getMapPosition(result)` (line ~1871) =
  `mapFrame.localNedToMap(dn, de, dd, mapAlignment, result)`; `getPositionCovariance(result, PositionFrame.MAP)`
  (line ~1843) = `readPositionBlock(mapCovariance)` (line ~4892) + `mapFrame.rotateCovarianceNedToMap(...)`;
  `externalPipeline` is `@Volatile` and `null` without `externalSettings` (line ~1110); `recordExternal` (line ~4113) writes
  the state of each sample into the history; `headingAidingState` (line ~945), `headingAidingSettings`, `mapAlignment`.
  `shiftHistory` is called from the correction paths (lines ~3870 and ~4010). A processor can adopt the pipeline of another
  one (`externalPipeline = pipeline`, line ~2612), which restarts the history.
- `main/estimators/pose/LocalPoseEstimator.kt`: `getMapPosition` is `synchronized(lock) { poseProcessor.getMapPosition(result) }`
  (line ~1493); `externalSettings` and `headingAidingSettings` are constructor properties passed to the processor.
- `main/processors/uncertainty/PositionCovariance.kt` (`PositionCovariance`, frame-tagged 3x3, allocation-free `set`) and
  `PositionFrame.MAP` hold the covariance output of `getPositionCovariance`. Read both before choosing the result type.
- Tests to extend or imitate: `test/processors/external/StateHistoryTest.kt`, `ExternalMeasurementPipelineTest.kt`,
  `ExternalMeasurementSettingsTest.kt`, `AllocationTestSupport.kt`, `CovarianceTestSupport.kt`;
  `test/simulation/scenarios/ExternalMeasurementLatencyScenariosTest.kt`, `UncertaintyScenariosTest.kt`,
  `WalkingWifiScenario.kt`, `HeadingAidingFixture.kt`, `DistanceCostBenchmarkTest.kt` (cost measurement style).
- Docs: `docs/modules/ROOT/pages/external-measurements.adoc` (section `[#history]` "The history and its approximation",
  `[#threading]`), `pose-estimators.adoc`, `uncertainty.adoc`, `whats-new.adoc`; `CLAUDE.md` "Known state".
- Conventions that apply: setters over constructor overloads, no allocation on per-sample paths, member ordering
  (public surface first; tests: `@Test` first, then helpers, then companion), KDoc on every member including private ones,
  MockK mocks released in `@AfterClass releaseMocks()`, no `println` (loggers), irurueta types reused in tests.
  Android key `android` (`iru-android-code-one-task`).

## Implementation steps

### Group 1 — Storage of the covariance in the history _(Parallelizable: yes)_

- [x] Task 1. Optional covariance storage in `StateHistory` and `ExternalHistoricState` _(android)_ — implemented (`ExternalHistoricState.kt`, `StateHistory.kt`), tests in `StateHistoryTest` (23, 10 new) and new `ExternalHistoricStateTest` (4), all passing; unit-test line coverage `StateHistory` 98.56% (branch 95.45%), `ExternalHistoricState` 100%; no new Lint issues (Detekt/Spotless/ktlint not wired); KDoc completed and `lib/module.md` extended; full `testDebugUnitTest` green. Beyond the plan: `record` zeroes the covariance of the entry it writes when enabled (no stale values), public `ExternalHistoricState.COVARIANCE_SIZE`, `recordCovariance` on an empty history is a no-op.
  - [x] Task 1.1. `ExternalHistoricState.kt`: add `val covariance = DoubleArray(6)` (upper triangle of the NED position
    block, order `c00, c01, c02, c11, c12, c22`, m²) and `var hasCovariance = false`; include both in `copyFrom`; KDoc.
  - [x] Task 1.2. `StateHistory.kt`: add a third constructor argument `val storesCovariance: Boolean = false`. Allocate
    `covariances = DoubleArray(if (storesCovariance) capacity * 6 else 0)`, so nothing is allocated when not enabled.
    Add `fun recordCovariance(c00, c01, c02, c11, c12, c22)` that writes into the **newest** entry (including a
    provisional one, which the next sample replaces together with its covariance); a no-op when not enabled. `interpolate`
    fills `result.covariance` (linear in each of the six values, which keeps a positive semidefinite matrix) and sets
    `result.hasCovariance`; when not enabled it sets `hasCovariance = false` and costs one branch. `shift` and `clear` do
    not touch covariances (document that the stored matrix is the one of the time of the sample and is not smoothed).
    Update the class KDoc (memory: `+ 6 doubles per entry`).
  - [x] Task 1.3. Extend `test/processors/external/StateHistoryTest.kt`: exact value at stored timestamps, linear value
    between them, provisional entry replaced with its covariance, overwritten entries when the ring is full,
    `storesCovariance = false` leaves `hasCovariance` false and the arrays empty, and a no-allocation test with
    `AllocationTestSupport` for `recordCovariance` and `interpolate`. Add `ExternalHistoricStateTest` cases for `copyFrom`.
  - [x] Task 1.4. Run the tests with the `iru-gate-runner` agent (`iru-android-test` selector `*.StateHistoryTest,*.ExternalHistoricState*`).

- [x] Task 2. Setting `historyStoresCovariance` in `ExternalMeasurementSettings` _(android)_ — implemented in `ExternalMeasurementSettings.kt`, tests in `ExternalMeasurementSettingsTest` (10, 6 new), all passing; unit-test line and branch coverage 100%; no new Lint issues (Detekt/Spotless/ktlint not wired); full `testDebugUnitTest` green.
  - [x] Task 2.1. `ExternalMeasurementSettings.kt`: add `val historyStoresCovariance: Boolean = false` as the last
    constructor property (default keeps every existing call and `copy` valid), companion
    `DEFAULT_HISTORY_STORES_COVARIANCE = false`, KDoc with the memory cost and the "not smoothed" note.
  - [x] Task 2.2. Extend `ExternalMeasurementSettingsTest.kt` (default, `copy`, equality).
  - [x] Task 2.3. Run the tests with `iru-gate-runner` (`*.ExternalMeasurementSettingsTest`).

### Group 2 — Result types _(Parallelizable: yes)_

- [x] Task 3. `HistoricPositionStatus` and `HistoricMapPosition` _(android)_ — implemented (`HistoricPositionStatus.kt`, `HistoricMapPosition.kt`), tests added (`HistoricPositionStatusTest.kt`, `HistoricMapPositionTest.kt`); covariance is a `PositionCovariance` (frame `MAP`); validated: 9 tests pass (7 + 2), 100% unit-test line coverage on both classes and the nested enum (branch 2/2), no new Lint issues (Detekt/Spotless/ktlint not wired), license headers compliant, KDoc complete (`lib/module.md` extended, `dokkaGenerate` passes), full `./gradlew testDebugUnitTest` green (9908 tests, 62 skipped).
  - [x] Task 3.1. New `main/processors/external/HistoricPositionStatus.kt`: enum with `AVAILABLE`, `TOO_OLD`, `IN_FUTURE`,
    `NOT_ALIGNED`, `NOT_AVAILABLE`, each entry documented as in the task summary.
  - [x] Task 3.2. New `main/processors/external/HistoricMapPosition.kt`: reusable result, no allocation after construction:
    `var timestampNs`, `val position = DoubleArray(3)` (map x, y, height above the floor, m), `val covariance = DoubleArray(9)`
    (row-major 3x3 in map axes x, y, height, m²), `var covarianceSource: HistoricCovarianceSource` (nested enum `NONE`
    without filter, `CURRENT`, `STORED`), `val hasCovariance` derived from it, `copyFrom`, `reset()`. Decide after reading
    `PositionCovariance` whether the covariance is a `PositionCovariance` (frame `MAP`) instead of a raw array, and say why
    in the KDoc; prefer reuse.
  - [x] Task 3.3. Tests `HistoricMapPositionTest` (defaults, `copyFrom`, `reset`) and `HistoricPositionStatusTest` if the
    repository tests enums.
  - [x] Task 3.4. Run the tests with `iru-gate-runner`.

### Group 3 — Pipeline and processor query _(Parallelizable: no — Task 5 calls the API that Task 4 adds to the pipeline and uses the types of Group 2)_

- [x] Task 4. Expose the history through `ExternalMeasurementPipeline` _(android)_ — `ExternalMeasurementPipeline.kt` (`storesCovariance`, `recordCovariance`, `stateAt`), 11 tests added in `ExternalMeasurementPipelineTest` (97.8% unit-test line coverage of the class, new members fully covered), no new Lint issues.
  - [x] Task 4.1. Build the history with `settings.historyStoresCovariance`; add
    `fun recordCovariance(c00, c01, c02, c11, c12, c22)` forwarding to the history (sensor thread), and
    `val storesCovariance`.
  - [x] Task 4.2. Add `fun stateAt(timestampNs: Long, state: ExternalHistoricState): StateHistory.Status` that applies the
    same window rule as `process()` (older than `windowNs` before `lastSampleNs` is `TOO_OLD`) and then `history.interpolate`;
    `IN_FUTURE` when after `lastSampleNs`. KDoc: sensor thread (or under the estimator lock) only.
  - [x] Task 4.3. Extend `ExternalMeasurementPipelineTest.kt` (window rule, status mapping, covariance forwarded, no
    allocation).

- [x] Task 5. `LocalPoseProcessor.getMapPositionAt` _(android)_ — `LocalPoseProcessor.kt` (`getMapPositionAt`, `recordExternalCovariance`, class KDoc), 14 tests added in `LocalPoseProcessorExternalMeasurementsTest` and 3 in `LocalPoseProcessorHeadingAidingTest` (98.0% unit-test line coverage of the class, new members fully covered), no new Lint issues. Deviation: the covariance of a sample is stored after the measurements of that sample are processed (in `recordAndProcessExternal`), not right after `pipeline.record`, so that it matches the corrected state.
  - [x] Task 5.1. Add `fun getMapPositionAt(timestampNs: Long, result: HistoricMapPosition): HistoricPositionStatus` next to
    `getMapPosition`. Order of checks: no pipeline or no sample recorded -> `NOT_AVAILABLE`; heading aiding configured and
    `UNALIGNED` -> `NOT_ALIGNED`; `pipeline.stateAt` -> `TOO_OLD` / `IN_FUTURE`; otherwise `mapFrame.localNedToMap` of the
    interpolated NED position with the **current** `mapAlignment`, into `result.position`; leave `result` untouched unless
    `AVAILABLE`. No allocation: reuse a private `ExternalHistoricState` and the existing `mapCovariance` scratch.
  - [x] Task 5.2. Covariance in the same call: with a stored covariance (`historyStoresCovariance`) rotate the interpolated
    block with `mapFrame.rotateCovarianceNedToMap` (`covarianceSource = STORED`); otherwise rotate the current block read
    with `readPositionBlock` (`CURRENT`); no filter -> `NONE`. Do not change `getPositionCovariance` or the sample path
    when `historyStoresCovariance` is `false`.
  - [x] Task 5.3. In `recordExternal` (line ~4113), after `pipeline.record(...)`, call `pipeline.recordCovariance(...)` with
    `filter.getCovarianceAt` of the position block only when `pipeline.storesCovariance` and the filter exists (one
    boolean check otherwise). Clamp negative variances as `readPositionBlock` does.
  - [x] Task 5.4. Verify `reset()` and the adoption of another processor's pipeline (line ~2612) leave the query returning
    `NOT_AVAILABLE` until a new sample is recorded; add a test for both.
  - [x] Task 5.5. Extend `LocalPoseProcessorTest` (or the existing external-measurement test class of the processor):
    every status, the answer equals `getMapPosition` at the last sample time, equals the value read at an earlier sample
    time (no corrections), uses the new alignment after `mapAlignment` changes, `NOT_ALIGNED` before heading aiding
    aligns and available after, covariance `CURRENT` / `STORED` / `NONE`, result untouched when not `AVAILABLE`.
  - [x] Task 5.6. KDoc of the new method and of the class (section about the history, the correction caveat of Task 11).
  - [x] Task 5.7. Run the tests with `iru-gate-runner` (`*.LocalPoseProcessor*`, `*.ExternalMeasurementPipelineTest`).

### Group 4 — Estimator query _(Parallelizable: yes)_

- [x] Task 6. `LocalPoseEstimator.getMapPositionAt` _(android)_ — implemented in `LocalPoseEstimator.kt`, six `getMapPositionAt_*` tests in `LocalPoseEstimatorTest` (class at 80.12% unit-test line and 80.43% branch coverage, the new method fully covered), no new Lint issues (Detekt/Spotless/ktlint not wired), license headers compliant, `./gradlew test` green.
  - [x] Task 6.1. Add `fun getMapPositionAt(timestampNs: Long, result: HistoricMapPosition): HistoricPositionStatus` as
    `synchronized(lock) { poseProcessor.getMapPositionAt(timestampNs, result) }`, next to `getMapPosition`. KDoc: the
    timestamp is on the clock of the inertial samples (sensor timestamps), callable from any thread, bounded by
    `externalSettings.historyWindowSeconds`; `NOT_AVAILABLE` without `externalSettings`.
  - [x] Task 6.2. Tests in `LocalPoseEstimatorTest`: delegates under the lock, `NOT_AVAILABLE` without `externalSettings`,
    after a `reset`, and with the processor rebuilt by a settings change.
- [x] Task 7. Document the estimator in KDoc of the class (`@see` to the new `external-measurements.adoc` section) _(android)_ — class KDoc of `LocalPoseEstimator.kt` updated (no tests of its own), `dokkaGenerate` passes with every link resolved, no new Lint issues; the `@see` anchor `external-measurements.adoc#locating-readings` does not exist until Group 6.
  - [x] Task 7.1. Add a paragraph and the `@see` to the class KDoc; mention `historyWindowSeconds` for late readings. — section *Map position at a past time* and `@see` added to `LocalPoseEstimator.kt`.
  - [x] Task 7.2. Run the tests with `iru-gate-runner` (`*.LocalPoseEstimatorTest`). — run in the group validation: 92 tests, 0 failures, 1 skipped (an existing `@Ignore`d test).

### Group 5 — Ground truth in simulation and cost _(Parallelizable: no — both tasks add test classes that share one fixture)_

- [x] Task 8. Simulation: past position matches the reported one at 50/200/500 Hz _(android)_ — implemented in
  `test/simulation/scenarios/HistoricMapPositionScenariosTest.kt` and `HistoricMapPositionFixture.kt` (figures in the class
  KDoc; 1 `@Ignore`d test: 24 bytes allocated once at the first stationary sample, also without external settings).
  Group validation: 6 tests (0 failed; under Gradle's coverage agent the 2 allocation tests skip themselves, without the
  agent they pass), test-only so no coverage of its own, no new Lint issues, license headers compliant.
  - [x] Task 8.1. New `test/simulation/scenarios/HistoricMapPositionScenariosTest.kt` over `WalkingWifiScenario.standard`
    (seeds 1 to 10) with `externalSettings`, `headingAidingSettings(alignmentKnown = true)` and the true attitude. At every
    sample record the reported `getMapPosition`; later, with delays of 0.5, 1.0 and 1.9 s, query `getMapPositionAt` at the
    recorded timestamps. Write the criterion in the class KDoc **before** reading numbers: without fixes (no corrections
    other than zero-velocity ones, already fed into `shiftHistory`) the difference between the queried and the reported
    value is below `1e-6` m plus the shift applied in between, which the test sums from the position the filter reports.
  - [x] Task 8.2. Same with fixes and ranges submitted: the difference equals the corrections applied after the report
    (measured as the change of `getMapPosition` at the last sample minus its change by propagation); record the
    distribution (rms, largest) at 50/200/500 Hz as the figures of Task 9.
  - [x] Task 8.3. No allocation per sample or per query: test with `AllocationTestSupport` over 10 000 samples and
    queries with and without `historyStoresCovariance`; with `externalSettings = null` the sample path is unchanged
    (same count of allocations as before this change).
  - [x] Task 8.4. Edge cases: a query exactly at the oldest stored time, one sample older (`TOO_OLD`), one sample after the
    last (`IN_FUTURE`), a timestamp older than the window while the ring still holds it (`TOO_OLD`).
- [x] Task 9. Covariance: current against stored block, and the effect of later corrections _(android)_ — implemented in
  `test/simulation/scenarios/HistoricMapPositionCovarianceScenariosTest.kt` (rule, tables and 2 `@Ignore`d tests in the class
  KDoc; fixture extended: estimated attitude sources and `trueHeights`). **Option B failed the rule (closer to 0.95 at 50 and
  200 Hz, not at 500 Hz) and was removed**: `historyStoresCovariance`, the covariance storage of `StateHistory` /
  `ExternalHistoricState` / `ExternalMeasurementPipeline`, the stored branch of `LocalPoseProcessor`, `HistoricCovarianceSource.STORED`
  and their tests, KDoc and `lib/module.md`; the mentions of the setting in Tasks 10.1 and 11.1 (and in the done Groups 1 to 3 above) no longer apply.
  Group validation: 8 tests (0 failed, 2 `@Ignore`d); unit-test line coverage of the classes changed by the removal `StateHistory` 98.3%,
  `ExternalMeasurementSettings` 100%, `ExternalHistoricState` 100%, `ExternalMeasurementPipeline` 97.8%, `HistoricMapPosition` 100%,
  `LocalPoseProcessor` 98.1%, `LocalPoseEstimator` 99.8%; no new Lint issues; `dokkaGenerate` passes; the allocation test
  `processing_tenSecondsAt500HzWithQueriesOfAPastPosition_doesNotAllocateAfterWarmUp` now takes the smallest of 10 windows (with 3 it
  failed without the coverage agent on one-off allocations of 352 / 744 bytes).
  - [x] Task 9.1. In the same test class (or `HistoricMapPositionCovarianceScenariosTest`), fix the decision rule in the KDoc
    first: option B (stored) is kept as a documented opt-in default-off setting only if its share of errors inside the 95%
    region (`ConfidenceFactor`, as in `UncertaintyScenariosTest`) is closer to 0.95 than option A's at 3 of 3 rates, without
    being over-confident (share not below A's by more than 0.05).
  - [x] Task 9.2. Measure the true error of the queried position against the ground trajectory at the time of the query
    with delays of 0.5, 1.0 and 1.9 s, for A and B, with the true and the Kalman attitude, and record the shares, the mean
    NEES and the rate/delay table. Record known failures as `@Ignore`d tests asserting the correct behaviour.
  - [x] Task 9.3. Measure how much a later correction changes a position already read (rms and largest, per rate)
    and how much of it a stored covariance does not know about.
  - [x] Task 9.4. If B fails the rule, delete `historyStoresCovariance` and the storage of Groups 1 and 3 in this same
    change (as #93 removed its prototype) and keep A only; otherwise keep B as opt-in.
- [x] Task 10. Cost _(android)_ — implemented in
  `test/simulation/scenarios/HistoricMapPositionCostBenchmarkTest.kt` (criteria and figures in the class KDoc). Group validation: 4 tests, 0 failed, test-only, no new Lint issues;
  whole `:lib` unit suite (9 338 tests) and `:app:testDebugUnitTest` (668 tests) green.
  - [x] Task 10.1. Benchmark in the style of `DistanceCostBenchmarkTest`: processor step with `externalSettings` and without
    the query (baseline), with the query per sample, with `historyStoresCovariance`; record microseconds per sample and the
    memory of the history (1002 entries: 48 KB for the stored covariance). The criterion "no extra cost when the history is
    not enabled" means `externalSettings = null` and `historyStoresCovariance = false` are bit-identical and not slower.
    _Adapted: `historyStoresCovariance` was removed by Task 9.4, so there is no such variant; the benchmark records its
    would-be 48 bytes per entry (48 096 bytes) and measures the history as it is (1002 entries of 88 bytes, 88 176 bytes).
    Asserted: without `externalSettings` the queries are `NOT_AVAILABLE` and the outputs bit-identical; with them the
    queries do not change the outputs. Timings are logged, not compared (history 0.18 to 0.21 µs per sample with a filter,
    a query 84 to 98 ns, 2.5 ns without external settings)._
  - [x] Task 10.2. Run the new scenarios with `iru-gate-runner` (`*.HistoricMapPosition*`) and then the existing
    `*.ExternalMeasurementLatencyScenariosTest` and `*.WalkingWifiScenariosTest` to prove nothing else changed.
    _Run directly with Gradle: `*.HistoricMapPosition*` 25 tests, 0 failed, 5 skipped (2 `@Ignore`d of Task 9, 1 of Task 8
    and 2 allocation tests skipped under the coverage agent); the two existing classes 17 tests, 0 failed, 0 skipped._

### Group 6 — Documentation _(Parallelizable: no — one page and the figures of Group 5 feed the others)_

- [x] Task 11. Documentation of the query and its limits — docs only (no tests of its own): `external-measurements.adoc`
  (`[#locating-readings]` with `locating-corrections` / `locating-covariance` / `locating-cost` / `locating-limits`, `[#history]`,
  Outputs, Settings, `[#page-limits]`), `pose-estimators.adoc` (`[#map-position-at]`), `uncertainty.adoc` (`[[past-position]]`,
  consistency table), `simulation-tests.adoc` (`[#historic-position-scenarios]`), `whats-new.adoc`, `CLAUDE.md`; by
  `iru-update-docs`: `performance-and-limits.adoc`, `index.adoc`, `wifi-fusion.adoc`, `CHANGELOG.md`. Adapted: option B was
  removed in Task 9.4, so no `historyStoresCovariance` setting or settings-table row is documented; the docs record it as
  evaluated and removed, with its figures. Validation: KDoc audit complete with no edits needed and `dokkaGenerate` passing
  with no unresolved links; Android Lint 0 issues (Detekt/Spotless/ktlint not wired); license headers compliant in the 17
  changed Kotlin files (none generated); Antora build without warnings, Mermaid validation 30 of 30.
  - [x] Task 11.1. `docs/modules/ROOT/pages/external-measurements.adoc`: new section "Locating readings with the fused
    position" (`[#locating-readings]`): the call, the statuses, the timestamp clock, `historyWindowSeconds` for old scan
    results and its memory, a worked example (Kotlin) that converts a late reading with
    `LocalPoseEstimator.getMapPositionAt(timestampNs, result)` into the position and covariance a located reading needs,
    the table of Task 8 and 9 figures (current against stored covariance, positions at past times against reported),
    what a later correction does to a position already read (it changes it: the history is shifted, and a new alignment
    re-expresses it), and the limit: **if an access point already corrects the filter (ranges or fixes), the positions
    depend on it, so using them to estimate that same access point counts information twice**; recommend estimating
    with readings the filter did not use or with a separate filter run. Extend the `[#history]` section (covariance
    storage, cost) and the settings table (`historyStoresCovariance`). Mermaid only if it already renders.
  - [x] Task 11.2. `pose-estimators.adoc` (the query next to `getMapPosition`), `uncertainty.adoc` (the covariance at a
    past time and which one is used), `whats-new.adoc`.
  - [x] Task 11.3. `CLAUDE.md` "Known state": add a short entry (#94) with the measured figures and known limits.
  - [x] Task 11.4. Complete KDoc audit of every new or changed member (Task 1 to 9) with `iru-android-dokka`, then
    `iru-android-code-quality` and `iru-check-license` on the changed files, and build the docs with `iru-build-docs`.
  - [x] Task 11.5. Run `/iru-update-docs` over the branch changes (no UI pages are affected).
