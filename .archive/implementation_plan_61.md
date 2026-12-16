# Implementation plan: floor (constant height) constraint for indoor walking in the pose error-state filter

## Task summary

Issue #61 (part of the Wi-Fi fusion epic #55) asks the 6DoF pipeline for an opt-in constant-height constraint for a
walking user indoors (Groves 15.4.2, 15.2.2, 15.4.3): a vertical-only zero-position-displacement update with a noise that
covers the up and down motion of the phone in the hand (about 0.2 m), an optional vertical zero-velocity update, a reference
height (from the map frame of #57 or from the height at which the constraint started), a way to accept a floor change
reported by the caller, and automatic suspension while a sustained vertical displacement or velocity (stairs, ramp,
escalator, lift) is detected. Off by default. Paths are relative to
`lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #61
Base branch: develop

What already exists and is **not** redone (verified in the code):

- `PoseErrorStateKalmanFilter.updateZeroPositionDisplacement` (3D, `H = (0 0 -I 0 0)`), `updateZeroVelocity` (3D),
  `updatePosition` (size 2 or 3, measured block always starts at north) and `updateRange` (scalar, `H = (0 0 -uT 0 0)`). Each
  one also updates the distance `augmentation` and the `rangeOffsets` block. The "generalised update of #59" the ticket mentions
  is `updatePosition`; a vertical row is not expressible with it, so a scalar vertical update is added next to `updateRange`.
- `LocalPoseProcessor.applyZeroUpdates` / `feedBack` / `positionHeld` (zero updates at rest), `applyHeadingAiding`
  (fixes and ranges), `MapFrame.floorHeightMeters`, `MapAlignment.height`, `StateHistory`.
- Simulation: `WalkingTrajectory` (vertical bounce 0.02 m, carry height 1.2 m), `WalkingWifiScenario.standard`, `FloorPlans.office`,
  `PositionFixSimulator`, `RttRangeSimulator`, `HeadingAidingFixture`, `Metrics`.
- Not existing: any barometer code (`TYPE_PRESSURE` appears nowhere in `lib`), a stairs trajectory.

Decisions made on the user's behalf (visible so they can be challenged at review):

- **Where the update lives.** Scalar vertical updates in `PoseErrorStateKalmanFilter` (`updateVerticalPosition`,
  `updateVerticalVelocity`, `verticalPositionInnovationStatistic`), policy, reference height and suspension in `LocalPoseProcessor`,
  settings in `PoseFilterSettings` (a new `FloorConstraintSettings` is **not** introduced: the existing data class is where every
  other filter setting lives; the new fields follow its pattern with defaults, off by default).
- **Reference height.** Three sources, in this order: an explicit caller value in the map frame (`setFloorReferenceHeight`,
  which adds the `MapFrame.floorHeightMeters`-relative device height once the aiding is `ALIGNED`), else the filter's own estimate
  captured when the constraint starts (`initialHeightMeters`). A floor change is accepted through
  `notifyFloorChange(newReferenceHeightMeters: Double?)`: a setter-style method on the processor and estimator, thread-safe like the
  external measurement queue. It is not a new `ExternalMeasurementKind` (a floor change is an event, not a measurement with an
  innovation).
- **Suspension.** Suspended when the estimated vertical velocity filtered over `floorChangeWindowSeconds` exceeds
  `floorChangeVelocityThresholdMetersPerSecond`, or the height departs from the reference by more than
  `floorChangeHeightThresholdMeters`; resumed after `floorChangeSettleSeconds` of quiet, re-anchoring the reference to the current
  height (or to the value given by `notifyFloorChange`). All thresholds in metres and seconds, filters derived from `dt`
  (CLAUDE.md "Rates"). The detector input is the filter's own vertical channel, so it needs no new sensor.
- **Barometer.** The ticket says to evaluate it and keep it only if it measurably helps in simulation **and** on a device. The
  device half cannot be done in this work, so: a test-only pressure simulator and detector sketch are evaluated in simulation and
  the result is recorded in the docs; **no production barometer collector or setting is added in this issue** (a production
  input would be unvalidated, against the project's rule that benefits are shown, not assumed). The recorded outcome decides a
  follow-up issue.
- **Vertical velocity update** is optional (`floorVerticalVelocityUpdateEnabled`, default `false`) because the ticket makes it
  optional and handheld motion has vertical velocity of a few cm/s.
- **Interaction with zero updates.** While stationary the existing 3D zero updates already hold the position; the floor constraint
  is applied only while walking (not stationary), to avoid applying the same information twice.
- **Gating.** The vertical update uses the same innovation statistic gate as the fixes (`positionFixGateConfidence`-style, one
  degree of freedom, new `floorGateConfidence`) so a floor change not yet detected is rejected instead of dragging the height.
- Defaults are unvalidated orders of magnitude and every figure is simulation only; criteria not met are recorded as `@Ignore`d
  tests asserting the correct behaviour, as `CLAUDE.md` requires.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "On the flat walking scenario the vertical RMS error drops below 0.3 m and the horizontal error does not get worse." | Task 4, Task 5 |
| 2 | "On a 3 m staircase segment the estimated height follows the true change within 0.5 m after the stairs." | Task 3, Task 4, Task 5 |
| 3 | derived: the vertical update is scalar, allocation-free and equals the 3-row `updateZeroPositionDisplacement` restricted to the down axis. | Task 2 |
| 4 | derived: settings are off by default, validated, in metres and seconds, and results are identical to today with the constraint off. | Task 1, Task 3 |
| 5 | derived: a floor change reported by the caller moves the reference and does not fight the true motion. | Task 3 |
| 6 | derived: the barometer evaluation outcome is recorded; nothing is added to production unless it is shown to help. | Task 5 |
| 7 | derived: KDoc, Antora section, `CHANGELOG.md` and the CLAUDE.md "Known state" bullet are updated. | Task 6 |

## Current code state

- `main/processors/pose/PoseErrorStateKalmanFilter.kt` (2091 lines): 15 states `[δψ, δv, δp, b_a, b_g]`, error = estimate - truth;
  `updateZeroVelocity`, `updateZeroPositionDisplacement` (`H = -I`), `updatePosition`, `updateRange` (scalar, gain column, Joseph form,
  heading gain zeroed unless requested, `augmentation?.update`, `rangeOffsets?.updateBlock`), `reinitialisePosition`.
- `main/processors/pose/LocalPoseProcessor.kt` (4042 lines): `applyZeroUpdates` (about line 2760, only when `isStationary`),
  `feedBack(errors)` (subtracts `δψ, δv, δp`, adds biases, shifts the external history), `applyHeadingAiding`,
  `updatePositionWithFix`, counters, `recoverFromFilterFault`; `LocalPoseEstimator` (estimators) forwards settings and counters.
  The vertical state is `dd` (NED down displacement) and `vd`.
- `main/processors/pose/PoseFilterSettings.kt` (950 lines): data class with about 30 fields and validation in `init`, `DEFAULT_*`
  constants in the companion, enums at the end (`PositionFixGateAction`, `RangeUpdateMode`, `RangeOffsetModel`).
- `main/processors/external/MapFrame.kt` (`floorHeightMeters`, height above the floor, up positive), `MapAlignment.height`.
- `test/simulation/WalkingTrajectory.kt` (`WalkingParameters`: `carryHeightMeters` 1.2, `verticalAmplitudeMeters` 0.02, `speed` 1.4);
  `test/simulation/scenarios/WalkingWifiScenario.kt`, `PositionFixScenariosTest`, `RangeScenariosTest`, `HeadingAidingFixture`,
  `PoseScenariosTest`, `Metrics`.
- Docs: `docs/modules/ROOT/pages/pose-error-state-filter.adoc`, `stationarity-zero-updates.adoc`, `external-measurements.adoc`,
  `simulation-tests.adoc`, `pose-estimators.adoc`; `CHANGELOG.md` `[Unreleased]`; `CLAUDE.md` "Known state".
- Project type: android-library (Kotlin, Gradle Kotlin DSL, JDK 21 for Gradle, JVM 17 target). Every code task is tagged `android`.

## Implementation steps

### Group 1 (Parallelizable: yes - Task 1 edits `PoseFilterSettings` and its tests; Task 2 edits only the filter and its tests)

- [x] Task 1. Settings for the floor constraint _(android)_ — PoseFilterSettings (100% line/branch), PoseFilterSettingsFloorTest (13 tests); defaults chosen as unvalidated orders of magnitude (velocity noise 0.05 m/s, change velocity 0.3 m/s, height 0.5 m, window 2 s, settle 1 s).
  - [x] Task 1.1. In `main/processors/pose/PoseFilterSettings.kt` add, with KDoc of unit and reason for each default and validation in `init`:
        `floorConstraintEnabled` (`false`), `floorHeightNoiseStandardDeviation` (0.2 m), `floorVerticalVelocityUpdateEnabled` (`false`),
        `floorVerticalVelocityNoiseStandardDeviation` (m/s), `floorGateConfidence` (0.99), `floorChangeVelocityThresholdMetersPerSecond`,
        `floorChangeHeightThresholdMeters` (about 0.5 m), `floorChangeWindowSeconds`, `floorChangeSettleSeconds`. Defaults as `DEFAULT_*`
        constants in the companion. Everything in metres and seconds; no per-sample factor.
  - [x] Task 1.2. Tests in a new `test/processors/pose/PoseFilterSettingsFloorTest.kt`: defaults (constraint off), validation of every
        field, `copy`, equality.
- [x] Task 2. Scalar vertical updates in the filter _(android)_ — PoseErrorStateKalmanFilter (98.7% line), PoseErrorStateKalmanFilterVerticalTest (17 tests); shared private `updateScalar`; augmentation via `update(offset, 1, ...)`, offsets via `updateBlock(offset, 1, ...)`.
  - [x] Task 2.1. In `PoseErrorStateKalmanFilter.kt` add `updateVerticalPosition(innovationDown: Double, variance: Double): DoubleArray`
        (`H = (0 0 0 0 0 -1 0 0 0 0 0 0 0 0 0)`, i.e. `-e_d` on the position block, innovation `δz = d_ref - d̂`, scalar `S = P[dd,dd] + R`,
        gain column `K = -P[:, dd] / S`, heading row zeroed as in the zero updates, Joseph form, augmentation and range-offset blocks updated
        with the same gain), `updateVerticalVelocity(velocityDown: Double, variance: Double)` (`H` on `δv_d`) and
        `verticalPositionInnovationStatistic(innovationDown, variance): Double` returning `δz²/S` without changing the state. No allocation.
  - [x] Task 2.2. Tests in new `test/processors/pose/PoseErrorStateKalmanFilterVerticalTest.kt`: equals the down row of
        `updateZeroPositionDisplacement` with north and east innovations zero and a very large noise on them; sign test against `δp = p̂ - p`;
        covariance symmetric positive semi-definite; horizontal states change only through correlations; vertical velocity variant; invalid
        arguments leave the state untouched; allocation test; augmentation consistency.

### Group 2 (Parallelizable: no - Task 3 uses the settings of Task 1 and the filter methods of Task 2)

- [x] Task 3. Floor constraint in `LocalPoseProcessor` and `LocalPoseEstimator` _(android)_ — LocalPoseProcessor (98.3% line / 89.3% branch of the file, floor code fully covered except the unreachable `IllegalStateException` catch and a non-finite `dd` guard), LocalPoseEstimator (99.8% line), new `FloorConstraintState.kt` (100%); LocalPoseProcessorFloorConstraintTest (18 tests) and LocalPoseEstimatorFloorConstraintTest (5 tests); lint 0 issues. Reference height is a height above the map floor (`mapAlignment.height - h` in the start frame).
  - [x] Task 3.1. In `LocalPoseProcessor` add the reference height handling (`setFloorReferenceHeight`, captured at start when absent) and
        the built-in vertical update applied each sample while not stationary and not suspended (innovation `d_ref - dd`, gate with
        `verticalPositionInnovationStatistic`, `feedBack`, optional vertical velocity update), guarded by `recoverFromFilterFault`. Nothing
        is executed with `floorConstraintEnabled = false`.
  - [x] Task 3.2. Floor-change detection: filtered vertical velocity over `floorChangeWindowSeconds` and height departure from the reference
        suspend the constraint; resume after `floorChangeSettleSeconds` of quiet and re-anchor the reference; state exposed as
        `FloorConstraintState { INACTIVE, ACTIVE, SUSPENDED }` plus counters (`floorUpdateCount`, `rejectedFloorUpdateCount`,
        `suspendedSeconds`). Derived from `dt`, independent of the rate.
  - [x] Task 3.3. `notifyFloorChange(newReferenceHeightMeters: Double?)` on the processor, thread-safe handoff (same mechanism as the
        external measurement queue), applied at the next sample: suspends, then re-anchors to the given or the current height.
  - [x] Task 3.4. Forward settings, state, counters, `setFloorReferenceHeight` and `notifyFloorChange` in
        `estimators/.../LocalPoseEstimator` without constructor overloads.
  - [x] Task 3.5. Tests `test/processors/pose/LocalPoseProcessorFloorConstraintTest.kt` and additions to the estimator tests with synthetic
        samples: off by default and identical output, applies while walking, not while stationary, gate, suspension on a ramp, resume,
        `notifyFloorChange`, reset clears the state, caller updater unaffected.

### Group 3 (Parallelizable: no - the staircase fixture is used by the scenarios)

- [x] Task 4. Staircase and pressure fixtures _(android)_
  - [x] Task 4.1. In `test/simulation` extend `WalkingTrajectory` (or add `StairsWalkingTrajectory`) with a segment that climbs 3 m at a
        stated slope and speed, keeping the existing trajectories unchanged; analytic position, velocity, acceleration, tests in the
        existing `WalkingTrajectoryTest`.
        Done: `WalkSegment.Climb(lengthMeters, riseMeters)` in `WalkingTrajectory.kt` (smootherstep rise, mean slope R/D, steepest 1.875 R/D, no pitch change); 5 new tests in `WalkingTrajectoryTest` (21 pass).
  - [x] Task 4.2. Test-only `PressureSimulator` (barometer: pressure from height with a standard-atmosphere slope, white noise, slow drift
        and a door/HVAC step) with its own test; used only by Task 5.4.
        Done: `PressureSimulator.kt` (`PressureErrorModel`, `SimulatedPressure`, `pressureAtHeight`/`heightFromPressure`) and `PressureSimulatorTest` (9 pass); test-only, not instrumented for coverage.

### Group 4 (Parallelizable: no - one scenario file shares fixtures)

- [x] Task 5. Simulation scenarios with #56 _(android)_ — FloorConstraintScenariosTest (16 tests: 7 pass, 9 `@Ignore`d with the measured figures). Corrective follow-up done: the gain of `updateVerticalPosition` / `updateVerticalVelocity` is now restricted to the down velocity and down position (consider-state treatment; Joseph form valid, augmentation uses the applied gain, range offsets keep their own gain, `PoseErrorStateKalmanFilterVerticalTest` updated). Flat horizontal RMS is back to the unconstrained values (3.999 / 3.912 / 3.907 m against 3.998 / 3.912 / 3.906 m, vertical 0.018 m against 2.65 m). Still unmet (`@Ignore`d): NEES slightly over the bound, ranges horizontal +29%, stairs automatic 3.1 m (reported at start 0.32 m passes), ramp 1.03 m, lift 3.2 to 4.1 m, sweep (best cell noise 0.5 / velocity 0.15 gives 0.70 m on stairs, no cell meets criteria; defaults unchanged).
  - [x] Task 5.1. New `test/simulation/scenarios/FloorConstraintScenariosTest.kt` using `WalkingWifiScenario.standard`, seeds 1 to 10, rates
        50, 200 and 500 Hz: flat walking with and without the constraint (vertical RMS, horizontal RMS, effect through tilt and accelerometer
        bias, true and Kalman attitude, with and without fixes or ranges); NEES of the height.
  - [x] Task 5.2. Staircase scenario: 3 m climb with the constraint on (automatic suspension) and with the caller reporting the floor change;
        the height after the stairs against truth (criterion 0.5 m); a ramp and a lift-like constant-velocity vertical segment.
  - [x] Task 5.3. Sweep of `floorHeightNoiseStandardDeviation`, `floorChangeVelocityThresholdMetersPerSecond` and `floorChangeHeightThresholdMeters`
        by cell count as in #59 and #60; set defaults from the sweep and record the figures; criteria not met become `@Ignore`d tests
        asserting the correct behaviour (run through the `iru-gate-runner` agent with a selector).
  - [x] Task 5.4. Barometer evaluation in simulation: detection latency and false suspensions of the pressure-based detector against the
        inertial one on the staircase and flat scenarios (with drift and a step); record the outcome and the "not measured on a device"
        limit; no production code.

### Group 5 (Parallelizable: yes - documentation only, after the figures exist)

- [x] Task 6. Documentation and changelog _(untagged)_
  - [x] Task 6.1. Complete KDoc of every new or edited public class and method (equations, parameters, limits, Groves 15.2.2, 15.4.2, 15.4.3).
  - [x] Task 6.2. Antora: floor-constraint section in `pose-error-state-filter.adoc` (model, sign convention, reference height, suspension,
        barometer outcome, limits), notes in `stationarity-zero-updates.adoc`, `pose-estimators.adoc` and `simulation-tests.adoc`; run `/iru-update-docs`.
  - [x] Task 6.3. `CHANGELOG.md` `[Unreleased]` entry and a #61 bullet in the "Known state" of `CLAUDE.md` with the measured figures and the
        `@Ignore`d limits.
    - Done: KDoc in LocalPoseProcessor/LocalPoseEstimator class docs; Antora section `floor-constraint` plus notes in 4 other pages; Antora build and `:lib:compileDebugKotlin` pass (docs only, no tests run).

## Follow-up after the review of the result

The first implementation left 3.1 m of error after the stairs (criterion 2 not met) and dropped a height given by the caller when it was
further than 0.5 m from the estimate. Both were fixed afterwards; figures above that differ from these are superseded:

- The detector watches the vertical motion integrated from the accelerometer alone since a checkpoint 2 to 4 s old, and the height and
  velocity are replaced by that integration on suspension and on resuming (`PoseErrorStateKalmanFilter.reinitialiseVertical`).
- A height given with `notifyFloorChange` or `setFloorReferenceHeight` always replaces the estimate.
- Stairs: at most 0.22 m (0.39 m with fixes); ramp 0.23 m; lift 3.1 m, 0.024 m with the reported height. `@Ignore`d floor
  scenarios: 5 instead of 9.
- The review of the pull request led to: a caller height that follows `mapAlignment.height`, survives a suspension, is replaced by
  `notifyFloorChange`, is forgotten when the device leaves the floor and does not change a distance in progress; and the drift of a
  suspension taken from the mean velocity of the quiet time, not from a lagging filter (a 14 m climb was 0.76 m short).
