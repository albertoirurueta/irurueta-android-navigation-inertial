# Implementation plan: simulated Wi-Fi measurements and walking scenarios in the test fixture

## Task summary

Issue #56 is the first sub-issue of #55 (fuse Wi-Fi location with inertial navigation). Every later fusion change (#57
to #62) must be measured against ground truth, but the simulation fixture has no walking motion and no radio
measurements. This plan adds, in the test fixture only: an analytic walking trajectory, a floor plan with a map frame
and access points, an RTT range simulator with realistic (non-white) errors, a position-fix simulator, error metrics
with covariance consistency (NEES), recording support for ranges and fixes, a seeded standard scenario at 50, 200 and
500 Hz, and the documentation of all of it.

All paths are relative to `lib/src/test/java/com/irurueta/android/navigation/inertial/simulation` unless stated
otherwise. No production code (`lib/src/main`, `app`) changes.

Choices made:

- **Self-contained position fixes** (decided by the user). `irurueta-navigation-indoor` is not added as a test
  dependency; #55 requires no dependency between the two libraries. Fixes come from a small weighted Gauss-Newton solve
  over the simulated ranges, plus a synthetic mode with a configurable sigma.
- **Recording format stays `format=1`** (decided by the user). Ranges, fixes and access points are new line types with
  their own column counts. Existing recordings stay valid.
- **The sample app's `SensorRecordingWriter` is not touched** (decided by the user). It is left to #63.
- **Truth stays analytic** (rule of the fixture, `.archive/implementation_plan_13.md`). The walking trajectory is a
  closed-form function of time: the gait is a function of the distance walked, so it stops when the walker stops and no
  numerical integration is needed.
- **Two fix modes.** "From the simulated ranges" and "configurable sigma" in the issue cannot both hold for one
  mechanism: a least-squares fix has the sigma its geometry gives. The range-based mode has the real error structure;
  the synthetic mode gives the `sigma = 4 m every 3 s` fixes that the acceptance criteria of #55 name.
- **Access point lines in recordings.** A recording with ranges cannot be replayed without the access point positions,
  so the format also gets an `ACCESS_POINT` line. The issue does not ask for it; it is small and #63 needs it.
- **Seeded and independent streams.** Each simulator uses `java.util.Random` with its own generator per stream (per
  access point for ranges), as `SensorStreamSimulator` does, so adding a stream does not change the others.
- **Time base.** Radio timestamps use the time base of the IMU samples: `SensorStreamSimulator.START_TIMESTAMP_NS` plus
  the trajectory time, in nanoseconds (the elapsed-realtime base on a device).

Source: GitHub issue #56
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "A seeded walking scenario at 50, 200 and 500 Hz produces IMU samples, ranges and fixes whose statistics match the configured values within tolerance (tested)." | Task 1, Task 2, Task 4, Task 5, Task 7 |
| 2 | "A recording with ranges and fixes round-trips through writer and reader." | Task 6 |
| 3 | derived: the metrics give horizontal and vertical RMS, 95th percentile, maximum, heading error and NEES with its 95 % bounds, each checked against a hand-computed case | Task 3 |
| 4 | derived: `docs/modules/ROOT/pages/simulation-tests.adoc` documents every new piece with its equations, parameters and limits | Task 8 |

## Current code state

- `Trajectory.kt`: interface with `durationSeconds`, `truthAt(t)` (`TruthState`: device-to-ENU attitude, position and
  velocity in ENU), `angularRateDevice(t)` (device frame, rad/s) and `accelerationEnu(t)` (kinematic, without gravity).
- `Trajectories.kt` (716 lines): factories for static, rotation, tremor and short path trajectories (`moveAndStop`,
  `lShapedMove`, `circularArc`, `outAndBack`) on private `PathLeg` / `StraightLeg` / `ArcLeg` with rest-to-rest
  profiles. None has gait or a boresight yaw. `PathTrajectory` wraps a trajectory with its analytic path length.
- `SensorStreamSimulator.kt`: `simulate(trajectory, sampleRateHz, errors, field, seed, timestampJitterNs)` returns
  `SimulatedSample`s from `START_TIMESTAMP_NS = 1_000_000_000L`, one per period; `GRAVITY = 9.80665`. Specific force is
  `Rᵀ (a_enu + g_up)`.
- `ImuErrorModel.kt`: bias, scale, cross-coupling, white noise and random walk; `TYPICAL_PHONE` budgets are used by the
  scenarios.
- `Metrics.kt`: `attitudeErrorRad`, `headingErrorRad` (quaternions), `positionError`, `convergenceTimeSeconds`,
  `noiseAtRest`, `rmse`, `maxError`. No horizontal or vertical split, no percentile, no NEES.
- `RecordingReader.kt`: `RecordedSensorType`, `RecordedEvent` (3 values and an optional 3 bias values), `Recording`
  (`formatVersion`, `deviceModel`, `rateHz`, `events`) and `RecordingReader` (`SUPPORTED_FORMAT = 1`; `parseEvent`
  accepts only 5 or 8 columns and a known sensor type; timestamps strictly increasing per sensor type).
  `RecordingWriter.kt` writes the header, `write(event)` and `writeSamples(samples)`.
- `app/src/main/java/com/irurueta/android/navigation/inertial/SensorRecordingWriter.kt` writes the same format on a
  device. Not touched by this plan.
- `scenarios/ScenarioSupport.kt`: `RATES_HZ = intArrayOf(50, 200, 500)` and the `SCENARIO|...` report line.
  `scenarios/PoseScenariosTest.kt` runs `LocalPoseProcessor` on simulated samples with the true attitude
  (`run`, `attitudeSource`), the pattern to copy to validate the walking samples.
- `lib/src/main/.../processors/uncertainty/ConfidenceFactor.kt` already uses the chi-square distribution of
  `irurueta-statistics`; the NEES bounds must use the same upstream class, not a hand-written quantile.
- `docs/modules/ROOT/pages/simulation-tests.adoc`: sections "Trajectories", "Metrics", "Scenario catalogue",
  "Recordings", "How to add a scenario" and "Referencing the fixture from later issues".
- Conventions that apply (see `CLAUDE.md`): ENU world frame in the fixture, quaternions device-to-world (Hamilton),
  timestamps in nanoseconds, parameters as times and frequencies and never per-sample factors, member ordering (tests
  first, helpers, companion), KDoc that explains how each piece works, and reading the source of an irurueta class
  (version in `gradle/libs.versions.toml`) before using it.

## Implementation steps

### Group 1: independent building blocks

Parallelizable: yes

- [x] **Task 1. Walking trajectory** _(android)_ — `WalkingTrajectory.kt`, tests in `WalkingTrajectoryTest` (15 pass; 100% line coverage of the fixture classes, measured with JaCoCo off the standard report, which excludes test sources), no new Lint issues or compiler warnings (Detekt/ktlint not wired). Deviation: the up coordinate is `carryHeight + A_v (1 − cos φ)` without the `/ 2`, to agree with "half of the peak-to-peak" and "up to `2 A_v`".
  - [x] Task 1.1. Create `WalkingTrajectory.kt` with the path description and the parameters:
    ```kotlin
    sealed interface WalkSegment {
        class Straight(val lengthMeters: Double) : WalkSegment
        class Turn(val angleRad: Double, val radiusMeters: Double) : WalkSegment   // positive = left (counter-clockwise)
        class Stop(val seconds: Double) : WalkSegment
    }

    class WalkingParameters(
        val speedMetersPerSecond: Double = 1.4,
        val stepFrequencyHz: Double = 1.9,          // required in [1.5, 2.2]
        val accelerationSeconds: Double = 1.0,      // time to reach the speed from rest, and to stop
        val verticalAmplitudeMeters: Double = 0.02, // half of the peak-to-peak vertical bounce
        val forwardAmplitudeMeters: Double = 0.01,  // along-track oscillation
        val boresightYawRad: Double = 0.0,          // device y axis to walking direction
        val tiltRad: Double = Math.toRadians(30.0), // device pitched up towards the user
        val carryHeightMeters: Double = 1.2,
        val startHeadingRad: Double = 0.0,          // ENU, counter-clockwise from east
        val startPositionEnu: DoubleArray = DoubleArray(3)
    )
    ```
    Validate every argument with `require` (positive speed, frequency range, non-negative amplitudes, a monotonic
    along-track coordinate: `forwardAmplitude * 2π / stepLength < 1`).
  - [x] Task 1.2. Implement `class WalkingTrajectory(segments, parameters) : Trajectory` with closed-form truth:
    - nominal arc length `s(t)`: piecewise profile that ramps from rest to the speed and back with a smooth
      (at least C2, for example quintic) ramp of `accelerationSeconds` at the start, at every `Stop` and at the end;
      constant speed through `Straight` and `Turn` segments; the duration follows from the segments;
    - step length `L = speed / stepFrequency`, gait phase `φ = 2π s / L`, so the step frequency at cruise is the
      configured one and the gait freezes at a stop;
    - along-track coordinate `σ = s + A_f sin φ`; horizontal position is the path (straight lines and circular arcs)
      evaluated at `σ`; up coordinate `carryHeight + A_v (1 − cos φ) / 2`;
    - velocity and acceleration by the chain rule (`σ̇ = ṡ (1 + A_f k cos φ)`,
      `σ̈ = s̈ (1 + A_f k cos φ) − A_f k² ṡ² sin φ`, with `k = 2π / L`, and the centripetal term `σ̇² κ` on arcs);
    - attitude `q = Rz(θ) ⊗ Rx(tilt)` with `θ` such that the device y axis points to the walking direction rotated by
      the boresight yaw (`Rz(θ)` takes `(0, 1, 0)` to `(−sin θ, cos θ, 0)`); angular rate in the device frame
      `Rᵀ (0, 0, σ̇ κ)`, with `κ` the signed curvature;
    - extra members for tests and later issues: `walkingHeadingRadAt(t)`, `distanceWalkedAt(t)`, `pathLengthMeters`,
      `stepCount`, `isWalkingAt(t)`.
    Document in the KDoc: the equations, that the centripetal acceleration and the yaw rate are discontinuous where an
    arc starts and ends, that the height at a stop depends on the gait phase there (up to `2 A_v`), and that there is no
    lateral sway and no attitude oscillation.
  - [x] Task 1.3. Create `WalkingTrajectoryTest.kt`:
    - velocity equals the numerical derivative of the position, and acceleration that of the velocity, at many times
      (tolerance from the step of the finite difference), on straights, arcs, ramps and stops;
    - the angular rate equals the one derived from two close attitudes;
    - at cruise, the vertical acceleration is periodic with the configured step frequency (count the zero crossings
      over a known time) for 1.5, 1.9 and 2.2 Hz, and the mean horizontal speed is the configured speed;
    - velocity and acceleration are zero during a `Stop`; the end position equals the analytic end of the path;
    - the device y axis, rotated to ENU and projected on the horizontal plane, makes the boresight angle with the
      walking direction;
    - invalid arguments throw `IllegalArgumentException`.
  - [x] Task 1.4. Run the tests through the `iru-gate-runner` agent:
    `Agent({description: "Run tests for WalkingTrajectoryTest", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-android-test\", args: \"*.WalkingTrajectoryTest\"}) and report the result."})`.

- [x] **Task 2. Floor plan and map frame** _(android)_ — `FloorPlan.kt`, tests in `FloorPlanTest` (17 pass; 100% line coverage of the fixture classes, measured with JaCoCo off the standard report), no new Lint issues or compiler warnings (Detekt/ktlint not wired). Note for Task 4: `enuToMap` already returns the height above the floor, so the floor height must not be added again.
  - [x] Task 2.1. Create `FloorPlan.kt`:
    ```kotlin
    class MapFrame(
        val originEnu: DoubleArray,      // map origin in ENU, meters
        val xAxisYawRad: Double = 0.0,   // angle of the map x axis from east, counter-clockwise
        val yDown: Boolean = false,      // true: left-handed plan, y grows to the right of x (image convention)
        val floorHeightMeters: Double = 0.0, // height of the floor above the map origin
        val floor: Int = 0
    ) {
        fun enuToMap(positionEnu: DoubleArray): DoubleArray   // [x, y, height above the floor]
        fun mapToEnu(positionMap: DoubleArray): DoubleArray
        fun enuHeadingToMap(headingRad: Double): Double
    }
    class AccessPoint(val id: String, val positionMap: DoubleArray, val positionStdMeters: Double = 0.0)
    class FloorPlan(val frame: MapFrame, val accessPoints: List<AccessPoint>)
    object FloorPlans { fun office(): FloorPlan }   // 20 m x 15 m, 5 access points at heights of 2 to 3 m
    ```
    Access point ids are unique, non-blank and contain no comma (they are written in recordings); validate with
    `require`. The KDoc states the frame definition: origin, axes, handedness, units and height reference.
  - [x] Task 2.2. Create `FloorPlanTest.kt`: `mapToEnu(enuToMap(p)) == p` for a rotated, translated and `yDown` frame;
    a hand-computed point for each of the three cases; distances are preserved; the heading conversion changes sign
    with `yDown`; `office()` has 3 to 8 access points at 2 to 3 m; invalid arguments throw.
  - [x] Task 2.3. Run `*.FloorPlanTest` through the `iru-gate-runner` agent (`iru-android-test`).

- [x] **Task 3. Position, heading and consistency metrics** _(android)_ — `Metrics.kt`, tests in `MetricsTest` (35 pass, 1 `@Ignore`d for an upstream `ChiSqDist.invcdf` defect at about 98 to 199 degrees of freedom, where `averageNeesBounds` throws `IllegalStateException`; 97.5% line coverage of `Metrics`, measured with JaCoCo off the standard report), no new Lint issues or compiler warnings (Detekt/ktlint not wired).
  - [x] Task 3.1. Add to `Metrics.kt` (keep the member order of the file: public first):
    - `horizontalError(estimated, truth)` (first two components) and `verticalError(estimated, truth)` (signed third);
    - `percentile(errors, fraction)` with linear interpolation between order statistics (`fraction` in `[0, 1]`,
      0 for an empty series), used for the 95th percentile;
    - `angleDifferenceRad(estimated, truth)` wrapped into `(−π, π]`, for the walking heading;
    - `nees(error, covarianceRowMajor)`: `eᵀ P⁻¹ e` for dimension 2 or 3, with the inverse from `irurueta-algebra`
      (read its source first); throws `IllegalArgumentException` when the sizes do not match or `P` is singular;
    - `averageNeesBounds(dimension, samples, confidence = 0.95)`: the two-sided bounds of the mean NEES of `samples`
      independent errors, `χ²_{N·n}((1 ∓ c) / 2) / N`, with the chi-square distribution of `irurueta-statistics` as
      `ConfidenceFactor` uses it. The KDoc states that the bounds assume independent samples, so a time-correlated
      error series must be thinned or the result read as indicative.
  - [x] Task 3.2. Extend `MetricsTest.kt`: hand-computed cases for each function (for example
    `nees([1, 2], diag(1, 4)) == 2`, the percentile of `1..100`, the wrap at `±π`), the bounds against tabulated
    chi-square values, and a seeded check that the mean NEES of 2,000 draws from a known covariance falls inside the
    bounds.
  - [x] Task 3.3. Run `*.MetricsTest` through the `iru-gate-runner` agent (`iru-android-test`).

### Group 2: RTT ranges

Parallelizable: yes

- [x] **Task 4. RTT range simulator and the radio measurement types** _(android)_ — `WifiMeasurements.kt`, `RttRangeSimulator.kt`, tests in `RttRangeSimulatorTest` (22 pass; 100% line coverage of the fixture classes, branch 83% for `RttErrorModel` and 100% for the others, measured with JaCoCo off the standard report), no new Lint issues or compiler warnings (Detekt/ktlint not wired). Deviations: the floor height is counted once (`enuToMap` already returns the height above the floor); the generators are seeded from `seed` and the access point id, not its index, so removing any access point leaves the others unchanged; the unspecified defaults are `meanLineOfSightSeconds` 30, `meanNonLineOfSightSeconds` 0, `nlosBiasMeanMeters` 2, `nlosBiasStdMeters` 1, `nlosCorrelationSeconds` 5, outliers 5 to 20 m.
  - [x] Task 4.1. Create `WifiMeasurements.kt` with the value types both simulators and the recording use:
    ```kotlin
    class SimulatedRange(
        val accessPointId: String,
        val timestampNs: Long,            // time of the measurement
        val deliveryTimestampNs: Long,    // time at which the application receives it
        val distanceMeters: Double,
        val reportedStdMeters: Double,
        val trueDistanceMeters: Double,
        val nonLineOfSight: Boolean,
        val outlier: Boolean
    )
    class SimulatedPositionFix(
        val timestampNs: Long,            // time of the ranges used
        val deliveryTimestampNs: Long,
        val positionMap: DoubleArray,     // [x, y, height above the floor]
        val covariance: DoubleArray,      // row-major 3x3, map frame, m²
        val floor: Int,
        val truePositionMap: DoubleArray,
        val accessPointIds: List<String>  // empty for a synthetic fix
    )
    ```
  - [x] Task 4.2. Create `RttRangeSimulator.kt` with `class RttErrorModel` (defaults in parentheses) and
    `object RttRangeSimulator { fun simulate(trajectory, floorPlan, errors, seed = 1): List<SimulatedRange> }`:
    - `noiseStdMeters` (0.75): white noise per range;
    - `offsetMinMeters` / `offsetMaxMeters` (0.5, 2.0): constant offset per access point, drawn once, or
      `offsets: Map<String, Double>` to fix them;
    - non-line-of-sight: a two-state chain per access point with `meanLineOfSightSeconds` and
      `meanNonLineOfSightSeconds` (0 = never), and while in it a bias `max(0, nlosBiasMeanMeters + g)`, where `g` is a
      first-order Gauss-Markov process (Groves 3.4.3) with `nlosBiasStdMeters` and `nlosCorrelationSeconds`, advanced
      with `g ← e^(−Δt/τ) g + σ sqrt(1 − e^(−2Δt/τ)) w` so it does not depend on the ranging period;
    - `outlierProbability` (0) with a positive error uniform in `[outlierMinMeters, outlierMaxMeters]`;
    - `dropoutProbability` (0) per request, and `maxRangeMeters` (40) beyond which an access point is not in range;
    - `rangingPeriodSeconds` (1.0, required in `[0.2, 5]`);
    - `latencySeconds` (0.1) and `latencyJitterSeconds` (0) for the delivery timestamp;
    - `reportedStdFactor` (1.0): the reported standard deviation is `noiseStdMeters * reportedStdFactor`, so a value
      other than 1 is wrong on purpose.
    The true distance is between the device position (`MapFrame.enuToMap` of the truth, plus the floor height) and the
    access point. The result is ordered by measurement time. One `Random` per access point, derived from `seed` and the
    index of the access point; a separate one for the state chain. The KDoc explains each term and what is not
    modelled (multipath fading, a bias that depends on distance, clock drift between the IMU and the Wi-Fi time base).
  - [x] Task 4.3. Create `RttRangeSimulatorTest.kt` on a long seeded walk (or a static trajectory where simpler):
    - with only white noise: mean error near 0 and standard deviation near the configured one (tolerance from the
      sample count), reported standard deviation as configured, also with a factor other than 1;
    - the mean error per access point equals its offset; fixed offsets are honoured;
    - the measurement period, the latency and its jitter range; ranges ordered in time;
    - the dropout share and the outlier share within a binomial tolerance; outliers are flagged and positive;
    - no range beyond `maxRangeMeters`;
    - the non-line-of-sight bias is never negative, its share of time matches the two mean durations, and its
      autocorrelation at one correlation time is near `e⁻¹` of the variance (checked on the Gauss-Markov term);
    - same seed gives the same list; removing one access point does not change the ranges of the others;
    - invalid arguments throw.
  - [x] Task 4.4. Run `*.RttRangeSimulatorTest` through the `iru-gate-runner` agent (`iru-android-test`). — 22 tests pass (re-run through `iru-gate-runner` in the group validation).

### Group 3: fixes and recordings

Parallelizable: yes

- [x] **Task 5. Position-fix simulator** _(android)_ — implemented in `PositionFixSimulator.kt`, tests added in `PositionFixSimulatorTest.kt` (20 pass); `fromRanges` takes the trajectory as first parameter (for the truth) and a trailing `heightStdMeters`; 98% line / 89% branch coverage of `PositionFixSimulator` and 100% of `SyntheticFixSettings` (JaCoCo on the test classes), no new Lint issues or compiler warnings (no linter analyses test sources), full suite green.
  - [x] Task 5.1. Create `PositionFixSimulator.kt` with two entry points:
    - `fromRanges(ranges, floorPlan, periodSeconds, latencySeconds = 0.0, solve3D = false, deviceHeightMeters = 1.2)`:
      every period, take the latest range of each access point inside the period and solve the position with a weighted
      Gauss-Newton least squares (weights `1 / reportedStd²`, start at the centroid of the access points used, stop on
      a small step or 20 iterations). 2D needs at least 3 access points and uses the given height; 3D needs at least 4.
      Covariance `(Jᵀ W J)⁻¹` (in 2D the vertical variance is a configurable value and the cross terms are zero).
      Timestamp: the mean of the timestamps of the ranges used. No fix when there are too few ranges or the solve does
      not converge. Use `irurueta-algebra` for the linear solve after reading its source.
    - `synthetic(trajectory, floorPlan, settings, seed = 1)` with `class SyntheticFixSettings(periodSeconds = 3.0,
      horizontalStdMeters = 4.0, verticalStdMeters = 2.0, correlationSeconds = 0.0, latencySeconds = 0.5)`: truth plus
      a first-order Gauss-Markov error per axis (white when the correlation time is 0), covariance
      `diag(σ_h², σ_h², σ_v²)`.
    The KDoc states that the range-based covariance ignores the offsets and the non-line-of-sight bias (so it is
    optimistic when they are present, as a real Wi-Fi fix is) and that the truth of the fix is the true position at the
    fix timestamp.
  - [x] Task 5.2. Create `PositionFixSimulatorTest.kt`:
    - noise-free ranges give the true position (below 1 mm) in 2D and 3D;
    - with white range noise only, on a static trajectory, the mean NEES of the horizontal error is inside
      `Metrics.averageNeesBounds` (Task 3, Group 1);
    - with an access point offset the error is biased and the NEES leaves the bounds (asserted, as the documented
      limit);
    - fewer than 3 (2D) or 4 (3D) access points give no fix;
    - synthetic fixes: period, latency, horizontal and vertical standard deviation and, with a correlation time, the
      autocorrelation at one correlation time; the covariance is the configured one;
    - the timestamp is the mean of the ranges used; same seed, same fixes; invalid arguments throw.
  - [x] Task 5.3. Run `*.PositionFixSimulatorTest` through the `iru-gate-runner` agent (`iru-android-test`).

- [x] **Task 6. Ranges, fixes and access points in recordings** _(android)_ — implemented in `RecordingReader.kt`, `RecordingWriter.kt`, tests in `RecordingReaderTest.kt` (25 pass, 15 added); 100% line coverage of `RecordingReader`, `RecordingWriter` and the new `Recorded*` classes (JaCoCo on the test classes), no new Lint issues or compiler warnings (no linter analyses test sources), full suite green.
  - [x] Task 6.1. In `RecordingReader.kt` add `RecordedRange(accessPointId, timestampNs, deliveryTimestampNs,
    distanceMeters, stdMeters)`, `RecordedPositionFix(timestampNs, deliveryTimestampNs, floor, positionMap,
    covariance)` (row-major 3x3) and `RecordedAccessPoint(id, positionMap, positionStdMeters)`, and give `Recording`
    three new properties with empty defaults (`ranges`, `fixes`, `accessPoints`) so existing callers compile unchanged.
  - [x] Task 6.2. Parse the new line types in `RecordingReader.read`, dispatching on the first field before the
    sensor-type path:
    ```
    ACCESS_POINT,id,x,y,z,positionStd
    RANGE,timestampNs,deliveryTimestampNs,accessPointId,distance,std
    POSITION_FIX,timestampNs,deliveryTimestampNs,floor,x,y,z,c00,c01,c02,c11,c12,c22
    ```
    Units are meters, map frame; the covariance is the upper triangle of the symmetric matrix. Reject with
    `IllegalArgumentException` and the line number: a wrong column count, a non-finite number, a negative standard
    deviation, a delivery time before the measurement time, range timestamps that are not strictly increasing per
    access point, fix timestamps that are not strictly increasing, and a duplicated access point id. A range may name
    an access point with no `ACCESS_POINT` line (a device may not know its position). `SUPPORTED_FORMAT` stays 1.
  - [x] Task 6.3. In `RecordingWriter.kt` add `write(range: RecordedRange)`, `write(fix: RecordedPositionFix)`,
    `write(accessPoint: RecordedAccessPoint)` and the helpers `writeFloorPlan(floorPlan)`,
    `writeRanges(ranges: List<SimulatedRange>)` and `writeFixes(fixes: List<SimulatedPositionFix>)`. An id with a comma
    throws.
  - [x] Task 6.4. Extend `RecordingReaderTest.kt` (the writer is tested there today): a recording with IMU samples,
    access points, ranges and fixes round-trips with equal values; a recording without the new lines reads as before
    with three empty lists; each rejection above; the existing `recordings/static_flat_sample.csv` still parses.
  - [x] Task 6.5. Run `*.RecordingReaderTest` and `*.DeviceRecordingReplayTest` through the `iru-gate-runner` agent
    (`iru-android-test`).

### Group 4: standard scenario

Parallelizable: yes

- [x] **Task 7. Seeded walking and Wi-Fi scenario at 50, 200 and 500 Hz** _(android)_ — implemented in `scenarios/WalkingWifiScenario.kt` and `scenarios/WalkingWifiScenariosTest.kt` (11 tests, none `@Ignore`d; `WalkingWifiScenario` 100% line coverage, measured with JaCoCo on the test classes; `*.simulation.*` 347 tests and `./gradlew test` green; no new Lint issues, but Lint does not scan test sources and Detekt/ktlint are not wired; license headers compliant). Notes for Task 8: about 59.750 s walk, 19 range fixes with seed 1 (the window ending at 50 s gives none), ideal-sensor dead reckoning error of 0.88 / 0.19 / 0.065 m at 50 / 200 / 500 Hz from the curvature steps of the fixture.
  - [x] Task 7.1. Create `scenarios/WalkingWifiScenario.kt`: `internal object WalkingWifiScenario` with
    `fun standard(rateHz: Int, seed: Long = 1, imuErrors: ImuErrorModel = <typical phone>)` returning a small class with
    `trajectory`, `floorPlan`, `samples`, `ranges`, `rangeFixes` and `syntheticFixes`. The walk stays inside
    `FloorPlans.office()`: straights, left and right turns and one stop, about 60 s. Defaults: ranges every 1 s with
    the default `RttErrorModel`, synthetic fixes of `sigma = 4 m` every 3 s (the figures of #55). The KDoc lists every
    value so later issues can cite the scenario by name.
  - [x] Task 7.2. Create `scenarios/WalkingWifiScenariosTest.kt`, for each rate in `ScenarioSupport.RATES_HZ`:
    - the sample count and period match the rate, and the ranges and fixes do not depend on the rate (same seed, same
      lists at 50, 200 and 500 Hz);
    - the dominant frequency of the vertical accelerometer signal at cruise is the configured step frequency;
    - range and fix statistics (noise, offsets, period, latency, fix sigma) match the configured values within a
      tolerance derived from the sample count;
    - every range and fix timestamp lies within the time span of the samples;
    - with ideal sensors and the true attitude, `LocalPoseProcessor` without the filter reproduces the walked position
      (copy the pattern of `PoseScenariosTest.run`); assert a bound derived from the sample period, not from the
      current output, and print a `SCENARIO|...` line with the horizontal RMS, the 95th percentile and the maximum.
      If the processor cannot follow the walk for a reason that is a defect of the library, record it as an
      `@Ignore`d test that asserts the correct behaviour and say so in the docs; do not loosen the bound.
    - the scenario writes to a recording and reads back equal (uses Task 6).
  - [x] Task 7.3. Run `*.WalkingWifiScenariosTest` through the `iru-gate-runner` agent (`iru-android-test`), then the
    whole `*.simulation.*` package to check nothing else changed.

### Group 5: documentation

Parallelizable: yes

- [x] **Task 8. Document the new fixture pieces** — `docs/modules/ROOT/pages/simulation-tests.adoc` (new: Walking, Floor plan and map frame, Wi-Fi RTT ranges, Position fixes, Covariance consistency (NEES), Walking and Wi-Fi scenario, Access points/ranges/position fixes in recordings, Wi-Fi fusion issues, References) and one sentence in `CLAUDE.md`. No tests (documentation only). Antora build succeeds with no warnings; the 8 new anchors exist and the equations render (13 stem blocks, no leaked markup). The page documents the code where it differs from the plan. Groves 16.2.4 and 17.3 are cited by number only (titles not checked against the book).
  - [x] Task 8.1. Update `docs/modules/ROOT/pages/simulation-tests.adoc`:
    - "Trajectories": a "Walking" subsection with the equations of Task 1.2, the parameters and their effect, and the
      limits;
    - new section "Floor plan and map frame": the frame definition and the ENU conversion;
    - new section "Wi-Fi RTT ranges": the error terms, the Gauss-Markov update, the defaults, what is not modelled;
    - new section "Position fixes": both modes, the least-squares covariance and when it is optimistic;
    - "Metrics": the new functions, the NEES and its bounds with the independence assumption;
    - "Recordings": the three new line types, their rules, and that the sample app does not write them until #63;
    - "Scenario catalogue": `WalkingWifiScenario.standard` with its values and the figures printed by Task 7.2;
    - "Referencing the fixture from later issues": how #57 to #62 should cite the scenario and the metrics.
    References: Groves 3.4.3, 16.2.4 and 17.3.
  - [x] Task 8.2. Add one sentence to the "Testing" paragraph of `CLAUDE.md` naming the walking trajectory and the
    Wi-Fi range and fix simulators.
  - [x] Task 8.3. Build the docs (`/iru-build-docs`) to check the page renders, including the equations.
