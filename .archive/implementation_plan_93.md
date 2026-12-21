# Implementation plan: evaluate received power (RSSI) measurements in the pose filter

## Task summary

Issue #93 (part of the aided 6DoF epic #55) asks whether received power (RSSI, dBm) can be fused well enough by
converting it to a range in the caller (option 1, documentation only) or whether the pose filter needs a power
measurement of its own (option 2: innovation in dB, `∂Pr/∂p = −(10·n / (ln(10)·d))·uᵀ`, `δp = p̂ − p`). The decision
must come from a simulation, not from the model alone. Either way, RTT ranges and power must be tunable separately,
and `sourceId` must have a defined meaning when one source gives both. Paths are relative to
`lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #93
Base branch: develop

Approach and decisions made on the user's behalf (visible so they can be challenged at review):

- **Prototype, measure, then keep or remove.** Option 2 is implemented first as a prototype in the pose filter (it cannot
  be compared otherwise), compared with option 1 in simulation, and **removed again** unless it is "clearly better". The
  project already did this with the opt-in alignment re-fit of #80. "Clearly better" is fixed before measuring, in Task 7:
  lower horizontal RMS than option 1 at 3 of 3 rates and both attitudes, in power-only and in power + RTT, with covariance
  consistency (NEES) not worse. The gate is written into the test class KDoc before the numbers are read.
- **No dependency on `irurueta-navigation-indoor`** (project rule). The model `Pr = n·kdB + Pt − 10·n·log10(d)` is
  re-implemented as a small test-fixture class; the caller-side adapter is only shown in the documentation.
- **Technology-independent API.** Names must not say Wi-Fi or RTT: tuning is per *measurement profile*, not per radio
  technology (Bluetooth beacons give power too). `sourceId` stays the identifier of the *located point*; the state of the
  filter is keyed by `(sourceId, kind)` (see Task 8), so one access point giving ranges and power uses two slots.
- **Simulation only.** The path-loss figures come from the model, not from a device; the docs must say so (the issue's
  "Not verified" section).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The documentation records the figures of both options and the decision." | Task 5, Task 7, Task 10 |
| 2 | "Adding power to RTT ranges does not make the position worse in the simulated scenarios." | Task 5, Task 8 |
| 3 | "With the new option unused, the existing scenarios give the same results." | Task 4, Task 5, Task 8, Task 9 |
| 4 | "No dependency on `irurueta-navigation-indoor`." | Task 1, Task 4, Task 10 |
| 5 | derived: allow different tuning for RTT ranges and for power, and define `sourceId` when one source gives both | Task 8, Task 10 |
| 6 | derived: the queue and the history window are checked with scan results several seconds old and Bluetooth rates | Task 6, Task 10 |

## Current code state

- `main/processors/external/RangeMeasurement.kt`: range in m, σ in m, located point (x, y, height), 3×3 point covariance,
  `sourceId`. `ExternalMeasurementKind` has `POSITION_FIX` and `RANGE` only.
- `main/processors/external/ExternalMeasurementPipeline.kt` (689 lines): aligns a measurement in time with `StateHistory`,
  converts the point map → NED, gives `δz = r − ‖p̂(t_m) − a‖`, the unit vector `u` (`rangeUnitNed`), `R = σ² + uᵀΣ_ap u`
  (`rangeVariance`), rejects distances below `MIN_RANGE_DISTANCE` (0.05 m).
- `main/processors/external/MeasurementQueue.kt`: `queueCapacity` (32) preallocated slots ordered by timestamp, drops the
  oldest when full, counters. `ExternalMeasurementSettings`: `queueCapacity`, `historyWindowSeconds` (2.0 s),
  `historyMinIntervalSeconds`, `maxFutureSeconds`. A measurement older than the window is rejected.
- `main/processors/pose/LocalPoseProcessor.kt`: `applyHeadingAiding` → `updateRangeWithRange` (line ~4331) applies, for every
  range, `rangeNoiseInflation`, `positiveRangeInnovationInflation`, the gate `rangeGateConfidence`/`rangeGateAction`, the
  rejection score and re-initialisation (`rangeReinitialisationCount`), the acceleration PSD
  (`rangeAccelerationNoisePsd`) and the offset states keyed by `sourceId`.
- `main/processors/pose/PoseErrorStateKalmanFilter.kt`: `updateRange` / `rangeInnovationStatistic` with
  `H = (0 0 −uᵀ 0 0)`; `RangeOffsetStates` (up to 8 slots recycled by `sourceId`); `PoseFilterSettings` (1053 lines) holds
  the range settings and `RangeUpdateMode`, `RangeOffsetModel`.
- Test fixtures (`test/simulation`): `RttRangeSimulator` + `RttErrorModel`, `SimulatedRange`, `FloorPlan`/`AccessPoint`,
  `PositionFixSimulator.fromRanges`, `WalkingWifiScenario.standard` (50/200/500 Hz), `scenarios/RangeScenariosTest.kt`
  (the template: offsets, NLOS, outliers, latency, hidden access points, true/Kalman/complementary attitude).
- Docs: `docs/modules/ROOT/pages/external-measurements.adoc` (`#queue`, `#history`, `#time-base`, `#adapter`, Limits),
  `pose-error-state-filter.adoc#range-update`, `wifi-fusion.adoc`, `simulation-tests.adoc`, `whats-new.adoc`.
  Tech stack: Kotlin Android library, Gradle KTS, JUnit4/Robolectric/MockK; Antora docs in `docs/`.

## Implementation steps

### Group 1 — Received power simulator (Parallelizable: yes, single task)

- [x] Task 1. Add the received power simulator to the test fixture _(android)_
  - [x] Task 1.1. Create `test/simulation/PathLossModel.kt`: `Pr = n·kdB + Pt − 10·n·log10(d)` dBm with
    `kdB = 10·log10(c / (4πf))` (no dependency on `irurueta-navigation-indoor`); functions `power(distance)`,
    `distance(power)`, `dPowerDDistance(distance)`. Unit test `PathLossModelTest` (round trip, derivative against finite
    differences, the log-normal figures of the issue: mean 11.1 m, std 5.4 m for `n = 2`, `σ = 4 dB`, 10 m, 400,000 draws).
  - [x] Task 1.2. Create `test/simulation/ReceivedPowerSimulator.kt` next to `RttRangeSimulator.kt` with
    `ReceivedPowerErrorModel` (documented like `RttErrorModel`): shadowing in dB (white, and correlated in space with
    decorrelation distance in m, applied through the travelled distance of the trajectory), per-source error of `Pt`
    (constant) and of `n` (constant), scan interval, latency and its jitter, age of the result (a scan result keeps the
    time the access point was last seen, so `timestampNs` may be several seconds before `deliveryTimestampNs`), dropout,
    range limit, reported standard deviation in dB. Output `SimulatedPower(sourceId, timestampNs, deliveryTimestampNs,
    powerDbm, reportedStdDb, trueDistanceMeters)`, deterministic per seed with the same SplitMix streams as
    `RttRangeSimulator`.
  - [x] Task 1.3. `ReceivedPowerSimulatorTest`: statistics of the shadowing (std, spatial autocorrelation `e^(−Δs/d_c)`),
    effect of `Pt` and `n` errors on the distance, scan period, latency/age ordering, determinism.
  - [x] Task 1.4. Run `*.ReceivedPowerSimulatorTest` and `*.PathLossModelTest` through the `iru-gate-runner` agent.
  - Done: PathLossModel.kt, ReceivedPowerSimulator.kt (+ `RttRangeSimulator.streamSeed` made internal), PathLossModelTest (9 tests), ReceivedPowerSimulatorTest (19 tests); 52/52 pass with RttRangeSimulatorTest. Coverage, lint and full suite not run (test fixtures only).

### Group 2 — Option 1, conversion in the caller (Parallelizable: no — Task 3 uses the converter of Task 2)

- [x] Task 2. Add the caller-side converter of option 1 to the test fixture _(android)_
  - [x] Task 2.1. Create `test/simulation/PowerToRangeAdapter.kt`: converts a `SimulatedPower` into a `RangeMeasurement`
    with the distance from `PathLossModel.distance`, and the standard deviation evaluated at a distance that does **not**
    depend on the measured one (a fixed reference distance or the filter's predicted one), versus the naive propagation at
    the measured distance (to reproduce the 27 % short bias of the issue). Uses its own `sourceId` per access point.
  - [x] Task 2.2. `PowerToRangeAdapterTest`: the numeric figures of the issue (4.6 m linear, 5.4 m real, 7.3 m weighted).
- [x] Task 3. Add `test/simulation/scenarios/PowerScenariosTest.kt` with the option 1 scenarios _(android)_
  - [x] Task 3.1. Power only, `WalkingWifiScenario.standard`, 50/200/500 Hz, true and Kalman attitude, seeds 1 to 10: horizontal
    RMS, NEES, against the inertial sensors alone and against fixes of the same ranges. Use `RangeScenariosTest` helpers
    (extract shared ones into a fixture file rather than copying).
  - [x] Task 3.2. Power + RTT together on the same access points (RTT `sourceId` and power `sourceId` different), same grid.
  - [x] Task 3.3. Error sources one at a time: shadowing white / correlated, `Pt` error, `n` error, scan interval of 30 s and
    of 1 s, age of 0 / 2 / 5 s. Record figures in the KDoc of the class, as the other scenario classes do.
  - [x] Task 3.4. Run `*.PowerScenariosTest` through the `iru-gate-runner` agent.
  - Done: `PowerToRangeAdapter.kt` (+ `PowerToRangeAdapterTest`, 16 tests: 4.6 m linear, 5.4 m / 11.1 m log-normal, 7.3 m weighted = 27 % short), `scenarios/ExternalRunFixture.kt` (run loop, metrics, plans and measurement conversion extracted from `RangeScenariosTest`, which now uses it; its 28 active tests still pass), `scenarios/PowerScenariosTest.kt` (17 tests, 12 active, 5 `@Ignore`d known limits; figures in the class KDoc). Test-fixture code only: coverage and lint not run, licence headers compliant, no new secrets flagged.

### Group 3 — Option 2 prototype in the filter (Parallelizable: no — each task builds on the previous one)

- [x] Task 4. Prototype the received power measurement _(android)_
  - [x] Task 4.1. Create `main/processors/external/PowerMeasurement.kt` (`ExternalMeasurement`, new `ExternalMeasurementKind.POWER`):
    `powerDbm`, `powerStandardDeviationDb`, located point (x, y, height, covariance), `transmittedPowerDbm`,
    `pathLossExponent`, `frequencyHz`, optional standard deviations of `Pt` and `n`; mutable and reusable, `set(...)` with no
    allocation, no builder, no constructor overloads (CLAUDE.md "API design"). Technology-independent names. KDoc with the model.
  - [x] Task 4.2. `ExternalMeasurementPipeline`: process `PowerMeasurement` like a range up to the unit vector `u` and distance
    `d`, then `δz = Pr_measured − Pr(d̂)` in dB, `H = −(10·n / (ln(10)·d))·uᵀ` (with `δp = p̂ − p`), `R = σ² + (∂Pr/∂Pt)²σ_Pt² +
    (∂Pr/∂n)²σ_n² + hᵀΣ_ap h`. Reject `d < MIN_RANGE_DISTANCE`. Counters as for ranges.
  - [x] Task 4.3. `PoseErrorStateKalmanFilter`: `updatePower(innovationDb, unit, slope, variance, ...)` as a scalar update restricted
    like `updateRange` (same consider-state restrictions, same covariance handling); optional offset in dB per source reusing
    the structure of `RangeOffsetStates` (decide in the prototype whether it is worth generalising or leaving out).
  - [x] Task 4.4. `PoseFilterSettings` / `LocalPoseProcessor`: apply power in `applyHeadingAiding` (new `updateRangeWithPower`
    sharing the gate, the rejection score and the re-initialisation code with `updateRangeWithRange` instead of copying it),
    off unless explicitly enabled so the existing scenarios do not change. New settings are fields with defaults (no new
    constructor overloads). Settings and processor tests for the new path (valid, gated, ignored while `UNALIGNED`, disabled).
  - [x] Task 4.5. Regression: run `RangeScenariosTest`, `PositionFixScenariosTest`, `HeadingAidingScenariosTest`,
    `LocalPoseProcessor*Test` and `PoseErrorStateKalmanFilter*Test` through `iru-gate-runner`; the figures must be unchanged.
  - Done: PowerMeasurement, POWER kind, queue slot, pipeline (powerSlope), filter updatePower/powerInnovationStatistic (+RangeOffsetStates.updateGradient, no dB offset state), settings powerUpdateEnabled etc., processor updateRangeWithPower sharing applyGatedScalarUpdate, enqueue/submitPower, ExternalRunFixture Pending.power. 805 regression tests pass (31 @Ignore), new code 100% except a few branches, lint 0 issues.

### Group 4 — Comparison and queue checks (Parallelizable: yes — different test files, no shared edits)

- [x] Task 5. Compare the options in `PowerScenariosTest` _(android)_ — done in PowerScenariosTest (31 tests, 9 @Ignore, 0 failures); test-only change, no production code touched; gate verdict: option 2 NOT clearly better (9 of 18); no default changed.
  - [x] Task 5.1. Add option 2 to the scenarios of Task 3 (same seeds, rates and attitudes), including "option unused" runs of
    the existing scenarios that must be identical to the figures before the change (acceptance criterion 3).
  - [x] Task 5.2. Power + RTT together with option 2: not worse than RTT alone at any rate/attitude (acceptance criterion 2);
    record the NEES and the largest-seed error.
  - [x] Task 5.3. Sweep the power-specific tuning that the prototype introduced (noise inflation, gate) in a small grid and pick
    one default only if a cell is not worse in the others; record the grid like #60 did.
  - [x] Task 5.4. Record every number in the class KDoc; a case where the correct behaviour is not met is an `@Ignore`d test that
    asserts the correct behaviour (project convention).
- [x] Task 6. Check the queue and the history window with old scan results and Bluetooth rates _(android)_
  - [x] Task 6.1. New `test/simulation/scenarios/PowerQueueScenariosTest.kt` (or a section of `PowerScenariosTest` if the fixture is
    shared): scan results aged 0.5 / 2 / 5 / 10 s against `historyWindowSeconds` = 2 s and a larger window, with the counters
    (`externalStaleCount`-style, see the counters of `external-measurements.adoc#queue`) and the position error.
  - [x] Task 6.2. Bluetooth-like advertisements at 10 / 50 Hz from several sources against the queue of 32: number dropped, which
    are dropped (oldest first), error with `queueCapacity` 32 vs 128, effect of `historyMinIntervalSeconds`.
  - [x] Task 6.3. Conclusion for the docs: recommended `historyWindowSeconds` and `queueCapacity` for scan results and for
    advertisements, and whether any default must change (if so, it is a separate, explicit decision recorded in the plan notes,
    not a silent edit).
  - [x] Task 6.4. Run both test classes through the `iru-gate-runner` agent.
  - Note (Task 6): `PowerQueueScenariosTest` (11 tests, 5 `@Ignore`d known limits). Scan results: window 2 s drops results of 2 s or more (37.9 and 55 of 60 stale at 2 s and 5 s); a wide window is better at 2 s (9.8 vs 18.3 m) but worse at 5 s and 10 s (14.7 / 35.0 vs 6.2 m). Advertisements: one by one never drop; bursts over 32 keep the 32 newest; queue 128 is 5 to 7 % worse; `historyMinIntervalSeconds` has no effect. Recommendation: keep defaults (window 2 s, queue 32, min interval 0.002 s), submit scan results at most about 1.5 s old, thin advertisements per source. No default changed; if one is to change, decide it explicitly in Task 7/10. Documented in `external-measurements.adoc`.

### Group 5 — Decision and API (Parallelizable: no — Task 8 depends on the decision of Task 7)

- [x] Task 7. Decide option 1 or option 2 _(android)_ — option 2 removed (9 of 18, not clearly better); figures kept in PowerScenariosTest KDoc; full lib suite green (9,207 tests).
  - [x] Task 7.1. Apply the gate fixed in the Task summary to the figures of Task 5 and write the decision and the numbers in the
    KDoc of `PowerScenariosTest`.
  - [x] Task 7.2. **If option 2 is not clearly better:** remove `PowerMeasurement`, `ExternalMeasurementKind.POWER`, the pipeline,
    filter, settings and processor code and tests added in Task 4 (keep the simulator, the adapter and the scenarios), and keep
    the figures in the docs as "implemented, measured and removed".
    **If it is clearly better:** keep it, finish KDoc, complete unit tests (80 % coverage) and name the defaults.
- [x] Task 8. Separate tuning for RTT and power, and `sourceId` when one source gives both (both outcomes) _(android)_ — RangeMeasurement.profile, RangeProfileSettings, PoseFilterSettings.rangeProfiles, RangeOffsetStates keyed by (sourceId, profile); tests added; coverage tool not run.
  - [x] Task 8.1. Option 1 outcome: ranges converted from power need their own inflation and gate. Add a technology-independent
    way to mark a `RangeMeasurement` (a profile identifier) and per-profile overrides in `PoseFilterSettings`
    (`rangeNoiseInflation`, `positiveRangeInnovationInflation`, gate, offset model) with the current values as the default
    profile, so nothing changes when unused. Option 2 outcome: power has its own settings (Task 4.4); a profile is then only
    needed if the sweep shows it is.
  - [x] Task 8.2. Define and enforce the `sourceId` rule: it identifies the located point; filter state is keyed by
    `(sourceId, kind or profile)` so the offset of RTT and the offset (or `Pt` error) of power never share a slot; the
    rejection score of `recordRejectedRange` counts distinct located points, not slots. Update `RangeOffsetStates` and its tests.
  - [x] Task 8.3. Tests: one access point with RTT and power gets two independent states; existing single-kind scenarios give
    identical results (acceptance criterion 3); power added to RTT is not worse (acceptance criterion 2).
  - [x] Task 8.4. Run `RangeScenariosTest`, `PowerScenariosTest`, `PoseFilterSettingsTest` and the range tests of
    `LocalPoseProcessor` through `iru-gate-runner`.

### Group 6 — Documentation, quality gates (Parallelizable: no — documents the final result)

- [x] Task 9. Quality gates _(android)_
  - [x] Task 9.1. License headers on new files, KDoc on every new public and private member (project rule), member ordering of
    `CLAUDE.md` in files created or edited, `@AfterClass releaseMocks()` in any test class that creates mocks.
  - [x] Task 9.2. `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`, `:lib:lintDebug`, coverage of the new code at
    80 %, and the full `:lib:testDebugUnitTest` once at the end through `iru-gate-runner`. Security scan with
    `iru-check-security`.
- [x] Task 10. Document the decision and the figures
  - [x] Task 10.1. `docs/modules/ROOT/pages/external-measurements.adoc`: a section "Received power" with the log-normal figures,
    the figures of both options, the decision, the adapter example (variance at a distance independent of the measured one,
    separate `sourceId`/profile), the `sourceId` rule, the queue/history findings, and the limit "path-loss figures come from the
    model, not from a device". Mention that nothing depends on `irurueta-navigation-indoor`.
  - [x] Task 10.2. `pose-error-state-filter.adoc`, `wifi-fusion.adoc`, `simulation-tests.adoc` (new simulator and scenario class),
    `whats-new.adoc`, `CHANGELOG.md`; update the "Known state" bullet of `CLAUDE.md` with the one-paragraph result and limits.
  - [x] Task 10.3. Run `/iru-update-docs` and `/iru-build-docs` to check the Antora build.
