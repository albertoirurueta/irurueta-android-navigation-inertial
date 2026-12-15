# Implementation plan: range updates to located Wi-Fi access points in the pose error-state filter

## Task summary

Issue #60 (part of the Wi-Fi fusion epic #55) asks the 6DoF pipeline to fuse individual Wi-Fi RTT ranges to access
points of known map position (tightly coupled integration, Groves 14.1.3, 16.3.2), as well as, or instead of, position
fixes. Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #60
Base branch: develop

What already exists and is **not** redone (verified in the code):

- `processors/external/RangeMeasurement` (range, σ, access point x/y/height, 3×3 point covariance, `sourceId`).
- `ExternalMeasurementPipeline` already aligns a range in time (`StateHistory`), converts the point map → NED
  (`MapAlignment`), computes `δz = r − ‖p̂(t_m) − a‖`, the unit vector, `R = σ² + uᵀΣ_ap u` and rejects ranges closer than
  `MIN_RANGE_DISTANCE` (0.05 m). The ticket tasks "Geometry" and "Latency" are therefore verification tasks (sign
  convention against `δp = p̂ − p`, 2D horizontal range), not new code.
- The gap: `LocalPoseProcessor.applyHeadingAiding` returns `false` for every measurement that is not a
  `PositionFixMeasurement`, and `PoseErrorStateKalmanFilter` has no range update.
- Simulation: `RttRangeSimulator` / `RttErrorModel` (per-access-point offset, Gauss-Markov NLOS bias, outliers, dropouts,
  range limit, latency), `WalkingWifiScenario.standard`, `FixCorruptions`, `HeadingAidingFixture` and the #59 figures.

Decisions made on the user's behalf (visible so they can be challenged at review):

- **No dependency on `irurueta-navigation-indoor`.** The user stated the library is only about inertial navigation. The
  access points of that library (`RadioSourceLocated<P>`: `getPosition()`, `getPositionCovariance()`; `WifiAccessPointLocated2D/3D`;
  `RangingReading` with distance and σ but no timestamp) are consumed by a caller-side adapter that fills a
  `RangeMeasurement`; the docs show the mapping (it already does for fixes, `external-measurements.adoc#adapter`).
- **Data models for future callers** (a Wi-Fi or calibration library on top of this one) are added now as plain, primitive
  typed classes, with no dependency on any Wi-Fi type: `RangeMeasurement` gets optional quality fields (attempted and
  successful measurement counts, from Android RTT) set with a setter, not constructor overloads; `RangeOffsetPrior`
  (initial offset and standard deviation for a `sourceId`, to accept an offset calibration from a Wi-Fi library);
  `RangeOffsetEstimate` (estimated offset, standard deviation, slot status, number of updates, per `sourceId`); and
  `RangeUpdateMode`. A stable integer id per access point stays the caller's responsibility (documented).
- **Where the update lives.** Scalar update in `PoseErrorStateKalmanFilter` (`updateRange`), gating and policy in the built-in
  updater of `LocalPoseProcessor`, as #59 did for fixes. A range applied by the caller's `externalMeasurementUpdater` is not gated.
- **Alignment.** A range needs the map alignment, so it is applied only while the aiding is `ALIGNED`; while `UNALIGNED` it
  is ignored (counted), because fixes feed the alignment fit. Ranges count for the aiding timeout.
- **Heading.** Ranges use the same heading path as fixes (the alignment uncertainty is in `P`), heading gain active only
  while `ALIGNED`, as for `updatePosition`.
- **Mixed use.** `RangeUpdateMode { FIXES, RANGES, BOTH }` in `PoseFilterSettings`, default `FIXES` (today's behaviour, no surprise for
  existing callers). `BOTH` is allowed but documented as counting the information twice when fixes are computed from the same ranges.
- **Gating.** Per-range `d² = δz² / S` against `ConfidenceFactor` for one degree of freedom; asymmetric: a positive innovation
  (measured longer than predicted, typical of non-line-of-sight) uses a tighter threshold or an `R` multiplied by an inflation
  factor; chosen by simulation (Task 6), placeholders until then.
- **Offset states.** A dedicated block of at most `maxRangeOffsetSlots` (default 4) states of random constant or first-order
  Gauss-Markov, kept in its own small class (`RangeOffsetStates`) with fixed arrays and slot recycling by `sourceId`, not
  inside `FilterAugmentation` (its 10 columns serve distance marks; sharing would couple the two features). Open to challenge.
- Defaults are unvalidated orders of magnitude and every figure is simulation only; criteria not met are recorded as `@Ignore`d
  tests asserting the correct behaviour, as `CLAUDE.md` requires.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "On the walking scenario, ranges give a horizontal RMS error lower than or equal to that of fixes from the same ranges (#59), with a consistent covariance." | Task 3, Task 6 |
| 2 | "With only two access points visible for 20 s, the error stays bounded where fixes would be unavailable." | Task 3, Task 6 |
| 3 | "With offset states enabled, a 1.5 m offset on one access point is estimated to within 0.3 m after 60 s of walking with turns (to be confirmed by simulation)." | Task 5, Task 6 |
| 4 | derived: scalar update has no allocation and no matrix inversion, and equals the 3-row update on a 1-D check. | Task 2 |
| 5 | derived: per-range gating handles positive (NLOS) outliers; mixed use of ranges and fixes follows a configurable mode. | Task 3, Task 6 |
| 6 | derived: settings in `PoseFilterSettings` with documented defaults; data models for future callers exist and are documented. | Task 1, Task 7 |
| 7 | derived: existing fix, heading and zero-velocity scenarios pass unchanged with ranges off. | Task 4, Task 6 |

## Current code state

- `main/processors/pose/PoseErrorStateKalmanFilter.kt` (1706 lines): 15 states; `updatePosition`, `positionInnovationStatistic`,
  `reinitialisePosition`, `addAlignmentUncertainty`; scratch arrays, Joseph form. `updateZeroPositionDisplacement` documents `H = −I`.
- `main/processors/pose/LocalPoseProcessor.kt` (3680 lines): `headingUpdater`, `applyHeadingAiding` (fixes only),
  `updatePositionWithFix` (gate, counters), `acceptFix`; `LocalPoseEstimator` forwards settings and counters.
- `main/processors/pose/PoseFilterSettings.kt`: #59 fix-gate settings; `main/processors/pose/FilterAugmentation.kt`: 10 columns.
- `main/processors/external/*`: `RangeMeasurement`, `ExternalMeasurementPipeline`, `ExternalMeasurementUpdater`,
  `ExternalMeasurementResult`, `MeasurementStatus`.
- Tests in `test/processors/pose`, `test/processors/external` and `test/simulation/scenarios`
  (`WalkingWifiScenario`, `PositionFixScenariosTest`). Docs: `docs/modules/ROOT/pages/external-measurements.adoc`,
  `pose-error-state-filter.adoc`, `simulation-tests.adoc`; `CHANGELOG.md` `[Unreleased]`; `CLAUDE.md` "Known state".

## Implementation steps

### Group 1 (Parallelizable: yes — Task 1 edits `RangeMeasurement`, `PoseFilterSettings` and new files; Task 2 edits only the filter and its tests)

- [x] Task 1. Settings and data models for ranges _(android)_
  - Done: `PoseFilterSettings` (+ `RangeUpdateMode`, `RangeOffsetModel`), `RangeMeasurement` (`setQuality`; `set` resets quality to 0), new `RangeOffsetPrior`/`RangeOffsetEstimate`; tests in `PoseFilterSettingsRangeTest`, `RangeMeasurementTest`, `RangeOffsetPriorTest`, `RangeOffsetEstimateTest`; line coverage 100% (PoseFilterSettings, Range*), lint clean.
  - [x] Task 1.1. Add `RangeUpdateMode` (`FIXES`, `RANGES`, `BOTH`) and range settings to `PoseFilterSettings` with KDoc of units and why
        of each default: `rangeUpdateMode`, `rangeGateConfidence`, `rangeGateAction`, `positiveRangeInnovationInflation`,
        `minRangeDistanceMeters`, `rangeNoiseInflation`, `maxRangeOffsetSlots`, `rangeOffsetModel`
        (`NONE`, `RANDOM_CONSTANT`, `GAUSS_MARKOV`), `rangeOffsetInitialSd`, `rangeOffsetProcessNoise`/time constant. Validate in `init`.
  - [x] Task 1.2. Add optional quality fields to `RangeMeasurement` (`numAttemptedMeasurements`, `numSuccessfulMeasurements`, default 0 =
        unknown) with a setter, kept in `set`/`copyFrom`; no new constructors.
  - [x] Task 1.3. Add `RangeOffsetPrior` (sourceId, offset, sd) and `RangeOffsetEstimate` (sourceId, offset, sd, updates, active) as
        reusable mutable classes in `processors/external`.
  - [x] Task 1.4. Tests for validation, defaults, `copyFrom` and the new classes.
- [x] Task 2. Scalar range update in the filter _(android)_
  - Done: `updateRange`, `rangeInnovationStatistic` in `PoseErrorStateKalmanFilter` plus `FilterAugmentation.updateRange` (needed so active distance clones stay consistent); tests in `PoseErrorStateKalmanFilterRangeTest` (12); line coverage 100% filter, 99.7% augmentation, lint clean.
  - [x] Task 2.1. `PoseErrorStateKalmanFilter.updateRange(innovation: Double, unitNed: DoubleArray, variance: Double, applyHeadingGain: Boolean)`:
        `H = (0 0 −uᵀ 0 0)`, scalar `S = H P Hᵀ + R`, gain column, Joseph form, no allocation, returns the correction; plus
        `rangeInnovationStatistic(...)` returning `δz²/S` without changing the state.
  - [x] Task 2.2. Tests: one range equals `updatePosition` on a 1-D geometry; covariance stays symmetric positive; several ranges of an
        epoch applied sequentially equal the batch; allocation test; sign test against `δp = p̂ − p`.

### Group 2 (Parallelizable: no — Task 4 extends the processor API that Task 3 introduces)

- [x] Task 3. Built-in range updater in `LocalPoseProcessor` _(android)_
  - Done: `updateRangeWithRange` in `LocalPoseProcessor` (+ counters, `gateThresholdRange`, `RANGES` mode ignores fixes after the alignment fit); `ExternalMeasurementPipeline` exposes `rangeUnitNed`, `rangeDistance`, `rangeVariance` to the updater; tests in `LocalPoseProcessorRangeUpdateTest` (12) and `ExternalMeasurementPipelineTest`; unit line coverage LocalPoseProcessor 98.5%, pipeline 97.7%, new code 100%; full suite 8656 passed, lint clean.
  - [x] Task 3.1. In `applyHeadingAiding` handle `RangeMeasurement`: skip while `UNALIGNED` or when the mode is `FIXES`; compute the
        statistic, apply the asymmetric gate (`REJECT`/`INFLATE`), apply `updateRange`, call `feedBack`, `acceptFix`-style timeout update.
  - [x] Task 3.2. Mixed use: with `RANGES` position fixes are ignored by the built-in updater (still used for the alignment fit); with
        `BOTH` both apply; document double counting.
  - [x] Task 3.3. Counters (`rejectedRangeCount`, `inflatedRangeCount`, `ignoredRangeCount`) reset with the processor; guard the unit
        vector below `minRangeDistanceMeters` using the pipeline result.
  - [x] Task 3.4. Tests with synthetic ranges (applied, gated, positive outlier, unaligned, mode matrix, caller updater not gated).
- [x] Task 4. Expose ranges in `LocalPoseEstimator` _(android)_
  - Done: `rejectedRangeCount`, `inflatedRangeCount`, `ignoredRangeCount` in `LocalPoseEstimator` (settings already flow through `poseFilterSettings`, `submitRange` kept); 3 tests in `LocalPoseEstimatorExternalMeasurementsTest`; estimator coverage 99.8%; existing suite unchanged and green with the default mode.
  - [x] Task 4.1. Forward the counters and settings; keep `enqueue(RangeMeasurement)`; check that existing fix, heading and
        zero-velocity tests pass unchanged with the default mode.
  - [x] Task 4.2. Tests for the estimator wiring.

### Group 3 (Parallelizable: yes — one task)

- [x] Task 5. Per-access-point range-offset states _(android)_
  - Done: new `RangeOffsetStates` (slots by `sourceId` with LRU recycling, priors, random constant / Gauss-Markov, joint `C`/`Σ` with the 15 states, no allocation); `PoseErrorStateKalmanFilter.rangeOffsets` (propagation, block updates, `reinitialisePosition`, `reset`) and `updateRange` / `rangeInnovationStatistic` with `sourceId` (joint update `H_o = 1`); `LocalPoseProcessor.setRangeOffsetPrior` / `getRangeOffsetEstimate` (+ forwards in `LocalPoseEstimator`); tests `RangeOffsetStatesTest`, `PoseErrorStateKalmanFilterRangeOffsetTest` (dense Joseph reference), `LocalPoseProcessorRangeOffsetTest`, 2 in `LocalPoseEstimatorExternalMeasurementsTest`; unit line coverage RangeOffsetStates 99.1%, filter 98.6%, processor 98.3%; full suite green, lint clean, no secrets flagged. Limit: distance clones keep no correlation with offsets; the offset of an access point is unobservable at rest with a single access point (needs a calibrated prior or access points on both sides).
  - [x] Task 5.1. New `processors/pose/RangeOffsetStates`: fixed `maxRangeOffsetSlots`, slot assignment and recycling by `sourceId`
        (least recently used), random constant or Gauss-Markov propagation, covariance and cross-covariance with the 15 states, no allocation.
  - [x] Task 5.2. Extend `updateRange` with the offset column `H_o = 1` (`ĥ + o`), initial value from a `RangeOffsetPrior`
        (`LocalPoseProcessor.setRangeOffsetPrior`), and a getter filling `RangeOffsetEstimate`.
  - [x] Task 5.3. Tests: convergence of a constant offset, recycling, prior, Gauss-Markov, no allocation.

### Group 4 (Parallelizable: yes — one task)

- [x] Task 6. Simulation scenarios with #56 _(android)_
  - Done: new `RangeScenariosTest` (22 tests, 5 `@Ignore`d, about 60 s; seeds 1 to 10, rates 50, 200 and 500 Hz, the sweeps at 50 Hz) in
    `test/simulation/scenarios`; ranges simulated by `RttRangeSimulator` with `INDEPENDENT_FIX_SEEDS`, plans of 3, 5 and 8 access points,
    compared with the fixes of `PositionFixSimulator.fromRanges` of the same ranges (#59 pipeline), the inertial sensors alone and the
    synthetic fixes of the standard scenario. Defaults of `PoseFilterSettings` changed by the sweeps (and `PoseFilterSettingsRangeTest`
    and KDoc updated): `rangeGateConfidence` 0.99 to 0.999, `positiveRangeInnovationInflation` 2 to 9, `rangeNoiseInflation` 1 to 2,
    `maxRangeOffsetSlots` 4 to 8, `rangeOffsetInitialSd` 1 to 4 m, `rangeOffsetProcessNoise` 1e-6 to 1e-2 m²/s,
    `rangeOffsetTimeConstantSeconds` 600 to 300 s; unchanged: mode `FIXES`, action `REJECT`, offset model `NONE`, `minRangeDistanceMeters`.
    Figures (horizontal RMS in m, NEES against the 95 % bounds [1.76, 2.26]; 50 Hz, 200 and 500 Hz within 3 %):
    - Geometry, ranges without offsets: 3 / 5 / 8 access points, fixes alone 1.084 / 0.696 / 0.555, fused with fixes 1.894 / 1.279 / 1.105,
      fused with ranges 1.114 / 0.687 / 0.633 (NEES 0.84 / 0.84 / 1.19: conservative). With drawn offsets (0.5 to 2 m, standard scenario):
      fixes alone 2.188 / 1.645 / 1.615, fused with fixes 34.5 / 2.88 / 12.2 (NEES 26.8 / 8.6 / 12.6), fused with ranges 1.371 / 0.839 / 0.748
      (NEES 1.40 / 0.80 / 0.95). Standard scenario synthetic fixes of #59 (sigma 4 m, every 3 s): 5.745 alone, 5.023 fused; ranges 0.839.
      Criterion 1 holds (ranges not above the fixes of the same ranges, not over-confident); the NEES is below the lower bound (`@Ignore`d).
    - Hidden: only ap-5 (one) or ap-3 and ap-5 (two) visible from 20 to 40 s: largest error from 20 to 43 s, mean (worst of 10) of
      inertial alone 11.2 (11.4), fixes 7.1 (13.4; unavailable with fewer than 3 access points), ranges one 1.88 (3.92), two 1.73 (2.64);
      fused RMS inertial 3.998, fixes 1.996, ranges 0.819 / 0.752; NEES 0.76 / 0.69. Criterion 2 holds.
    - Offsets: 1.5 m on every access point: fixes 11.4 (NEES 12.6), ranges 0.907 (0.90), ranges with offset states 0.647 (0.52). 1.5 m on
      ap-3 only: fixes 1.513 (NEES 2.94), ranges 0.916 (1.63), with states 0.644 (0.58); estimated offset error rms 0.218 to 0.225 m,
      largest 0.54 to 0.56 m, within 0.3 m in 9 of 10 runs, reported sd 0.47 m (criterion 3 holds as rms, not in every run: `@Ignore`d).
      With 5 access points and 4 slots (the old default) the fused RMS is 1.293 against 0.647 with 8.
    - NLOS (23 % of the time obstructed, 2 m + 1 m Gauss-Markov): inertial 3.998, fixes 20.0 (NEES 11.8), ranges 0.895 (1.05), with
      states 1.199 (NEES 2.38 to 2.41: slightly over-confident, `@Ignore`d); with drawn offsets fixes 40.0 (NEES 72.0), ranges 1.274 (1.75).
      Without inflation (positive 1, noise 1, 0.99) ranges lock out: 14.7 m at 50 Hz and 42.6 m at 200 and 500 Hz (`@Ignore`d, nothing
      re-initialises the position after a range lock-out).
    - Outliers (5 % of 5 to 20 m): fixes 42.0 (NEES 85.8), ranges 0.756 (0.84), 10.5 ranges rejected per run of 290.
    - Latency 0.1 / 0.5 / 1.0 s: fixes 1.279 / 1.871 / 5.013 (NEES 1.35 / 3.27 / 13.9), ranges 0.687 / 0.793 / 1.274 (NEES 0.84 / 1.02 /
      2.49: the 1.0 s case is slightly over-confident, `@Ignore`d).
    - Sweeps (96, 48 and 24 cells; consistent = no scenario above the upper NEES bound and the largest NEES at least 90 % of the lower
      bound; chosen = lowest mean RMS): gate REJECT, 0.999, positive 9, noise 2 (mean 0.944 m); offsets Gauss-Markov, 300 s, sd 4 m,
      psd 0.01 (mean 0.738 m); with offset states positive 2 and noise 2 (mean 0.738 m, offset error 0.225 m), constants
      `STATES_POSITIVE_INFLATION` / `STATES_NOISE_INFLATION` of the test, not defaults of the settings.
    - Limits found: the fix pipeline (#59) is very over-confident and unstable on ranges with unmodelled offsets (NEES up to 72); the NEES of
      ranges with the defaults is conservative (0.5 to 1.2); no range re-initialisation after a lock-out; offset states with an obstruction
      and 1 s latency are slightly over-confident. Unit tests only on the processor; not measured on a device.
  - [x] Task 6.1. `RangeScenariosTest` in `test/simulation/scenarios` using `WalkingWifiScenario.standard`: 3 to 8 access points; only one or
        two visible for 20 s; per-access-point offset 1.5 m with and without offset states; NLOS bias; 0.5 s latency; comparison with #59 on the
        same scenario; NEES.
  - [x] Task 6.2. Choose by sweep the asymmetric gate and the offset defaults; record figures; criteria not met become `@Ignore`d tests
        asserting the correct behaviour. Run via the `iru-gate-runner` agent with a selector.

### Group 5 (Parallelizable: yes — documentation only, after the figures exist)

- [x] Task 7. Documentation and changelog _(untagged)_
  - Done: KDoc enriched (`RangeMeasurement`, `RangeOffsetPrior`, `RangeOffsetEstimate`; the other classes already complete); Antora range section in `pose-error-state-filter.adoc`, updates in `external-measurements.adoc`, `simulation-tests.adoc`, `pose-estimators.adoc`; `CHANGELOG.md` and `CLAUDE.md` #60 bullets; Antora build clean, lib compiles, no secrets flagged.
  - [x] Task 7.1. Complete KDoc of every new or edited public class (equations, parameters, limits, references).
  - [x] Task 7.2. Antora: range-update section in `pose-error-state-filter.adoc` (model, `δp = p̂ − p` convention, offsets, gating, mixed use,
        limits), update `external-measurements.adoc` ("ranges change nothing") and the adapter example with `RadioSourceLocated`, and
        `simulation-tests.adoc`; run `/iru-update-docs`.
  - [x] Task 7.3. `CHANGELOG.md` `[Unreleased]` entry and a #60 bullet in the "Known state" of `CLAUDE.md` with the measured figures.
