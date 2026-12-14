# Implementation plan: external measurements in the 6DoF pipeline (map frame, time alignment, thread handoff)

## Task summary

Issue #57 (part of the Wi-Fi fusion epic #55) asks `LocalPoseEstimator` / `LocalPoseProcessor` to accept measurements
that do not come from their own sensors (position fixes and ranges to a located point), expressed in a map frame defined
by the caller, submitted from any thread and applied on the sensor thread **at the timestamp of the measurement**
(RTT results arrive hundreds of milliseconds late; using them as if current biases the innovation by `v·latency`).
This is only the plumbing; the Kalman updates are #59 (position), #60 (range), #61 (floor) and the map/start-frame
alignment and observable heading are #58.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #57
Base branch: develop

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Where the code lives.** A new pure package `processors/external` (no Android sensor access, unit-testable with
  synthetic data) holds `MapFrame`, `MapAlignment`, `MapGeoReference`, the measurement classes, the result types,
  `ExternalMeasurementSettings`, `MeasurementQueue` and `StateHistory`. `LocalPoseProcessor` owns the processing,
  `LocalPoseEstimator` only adds thread-safe delegation, exactly as it already does for the distance feature.
- **Opt-in, zero cost when off.** `ExternalMeasurementSettings` is an optional constructor argument with default `null`
  (= off) of `LocalPoseProcessor` and `LocalPoseEstimator`, like `distanceSettings`: the queue and the history are
  allocated once at construction and cannot change while samples are processed. No constructor overload is added
  (`CLAUDE.md` "API design"). The map frame and the alignment are plain setters.
- **Map frame vs. alignment.** The issue asks for conversions "between map coordinates and the local NED frame used by
  the filter". That needs the relation between the map and the start frame, which is not observable until #58. So
  `MapFrame` describes the map (axis convention, floor height, optional geo-reference) and `MapAlignment` holds the pose
  of the filter's start frame in the map (translation x, y, height and yaw). It is an input here (default identity,
  settable by the caller or by tests) and is what #58 will later estimate. Conversions combine both.
- **Convention of the map frame.** x, y horizontal, third coordinate = height above the floor reference, up positive.
  Right-handed (`yDown = false`, y 90° counter-clockwise from x) or the image convention (`yDown = true`, y 90°
  clockwise from x, so `(x, y, height)` is left-handed and must be documented as such). The conversion formulas are
  those of the test fixture `test/simulation/FloorPlan.kt` (#56), made production code, with the geo-reference replacing
  the fixture's ENU origin.
- **No Kalman correction in this issue.** The processor aligns each measurement in time, computes the innovation against
  the interpolated historic state and its normalised value (using the current position covariance, the documented
  approximation), reports it and offers it to an optional `ExternalMeasurementUpdater` (a `fun interface`, `null` by
  default). #59 and #60 implement that interface and apply the correction. The issue's "correction applied to the
  current state" is therefore delivered as the hook plus a tested contract, not as a filter update.
- **Drain point.** The queue is drained on the sensor thread **after** each sample is processed, not before the next one:
  the history then already contains the state at that sample's timestamp, so every measurement with
  `timestamp ≤ sample time` is interpolated instead of extrapolated. This is equivalent to "before processing the next
  sample" for the filter and is documented.
- **Queue.** Bounded, preallocated, ordered by measurement timestamp (insertion into a small array, capacity default 32),
  guarded by a short dedicated lock (several submitter threads are possible, so a single-producer lock-free queue does not
  fit; the lock is never the estimator lock, so a submitter never waits for sample processing). Full: the oldest
  (smallest timestamp) is dropped and counted. A measurement newer than the last sample is held in the queue until a
  sample reaches its time; one more than `maxFutureSeconds` (default 1 s) ahead is rejected as invalid.
- **History.** Ring buffer of nominal states (position, velocity, attitude) preallocated for
  `historyWindowSeconds / historyMinIntervalSeconds + 2` entries (defaults 2 s and 2 ms, i.e. 1002 entries, enough for
  500 Hz); a sample is stored only if at least `historyMinIntervalSeconds` passed since the stored one. Position and
  velocity are interpolated linearly, attitude by normalised linear interpolation.
- **Ids and counters.** `sourceId` is an `Int` chosen by the caller (an access point or a fix source), so no string is
  held or allocated. Counters are `droppedCount` (queue full), `staleCount` (older than the window), `invalidCount`
  (not finite, bad covariance, too far in the future, processor not initialised) and `processedCount`.
- **Public API names** (the issue leaves them "to be agreed"): `submitPositionFix(...)` and `submitRange(...)` on
  `LocalPoseEstimator`, `processPositionFix(...)` / `processRange(...)` (same thread) and `drain`-free processor entry
  `enqueue*` on `LocalPoseProcessor`; each has a primitive form with default arguments and a form that takes the
  measurement object.
- **Outputs.** Map-frame position, velocity and heading through getters that fill caller-provided arrays;
  `PositionFrame.MAP` is added to `getPositionCovariance` / `getPositionErrorMargins` (coordination with #51). The
  start-frame pose used for rendering is untouched. A listener `OnExternalMeasurementProcessedListener` is notified for
  every processed measurement, accepted or rejected, with a reused result object.
- **Out of scope.** The Kalman updates and gating (#59, #60), estimating the alignment and heading (#58), the floor
  constraint (#61), an adapter module for the Wi-Fi library (only a documented example), device validation (#63).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "A measurement submitted from another thread is applied on the sensor thread, at its own timestamp, with no data race (tested)." | Task 3, Task 5, Task 6, Task 7 |
| 2 | "With a simulated latency of 0.5 s at walking speed, the innovation computed with the history buffer is unbiased, while the naive current-state innovation is biased by `v·latency` (test with the fixture of #56)." | Task 4, Task 5, Task 8 |
| 3 | "No allocation per sample or per measurement." | Task 3, Task 4, Task 5, Task 6, Task 7 |
| 4 | derived: map frame conversions between map coordinates (both axis conventions) and local NED are exact round trips and respect the geo-reference. | Task 1, Task 5 |
| 5 | derived: measurements older than the window are rejected and counted; future ones are held; a full queue drops the oldest and counts it. | Task 3, Task 4, Task 5, Task 7 |
| 6 | derived: a listener is notified for every processed measurement with innovation and normalised innovation, and map-frame position, velocity, covariance and heading are available. | Task 2, Task 5, Task 6 |
| 7 | derived: KDoc and the Antora page `external-measurements.adoc` document frames, time base, latency handling, threading and a Wi-Fi adapter example. | Task 9 |

## Current code state

Project type `android-library` (`lib/` + sample `app/`), Gradle Kotlin DSL, key `android` for every code task.

- `main/processors/pose/LocalPoseProcessor.kt` (2226 lines): `processSample(attitude, accelerometerMeasurement,
  gyroscopeMeasurement?, timestamp)` initialises on the first sample, integrates `vn/ve/vd` and `dn/de/dd` (NED
  displacement from the start, trapezoidal), propagates the filter (`propagateCovariance`), applies zero updates, sets
  `previousTimestamp`, calls `updatePose()` (start frame rotated by `cosHeading` / `sinHeading`, `inverseHeading`) and the
  `OnProcessedListener`. Optional features are constructor arguments with defaults (`filterSettings`, `distanceSettings`,
  `distanceAugmentation`) and getters that fill caller arrays (`getVelocity`, `getNedDisplacement`,
  `getPositionCovariance(result, frame)`, `getPositionStandardDeviations`). `reset()` clears everything.
  It is not thread safe. It has no history of past states and no way to receive an external measurement.
- `main/processors/pose/PoseErrorStateKalmanFilter.kt`: 15 error states (attitude 0..2, velocity 3..5, position 6..8,
  accelerometer bias 9..11, gyroscope bias 12..14), error convention `δp = p̂ − p`, heading a consider state with zero
  gain row, closed loop via `feedBack`. No allocation, not thread safe. Not modified by this issue.
- `main/estimators/pose/LocalPoseEstimator.kt` (1466 lines): constructor with defaults, `private val lock`, every getter
  `synchronized(lock)`. Samples arrive on the `SensorCallbackThread` of the synced collector through
  `processRotationVector`, `processFused` and `processFusedWithoutMagnetometer`, which take the lock and end in
  `processPose(attitude, accel, gyro?, timestamp)` (processor call, then `poseAvailableListener`, `notifyUncertainty`,
  `notifyDistance`). That method is the single drain point. `reset()` resets processor and attitude filters under the lock.
- `main/processors/uncertainty/PositionCovariance.kt` with `enum PositionFrame { LOCAL_NED, POSE, ECEF, GEODETIC }`
  (to gain `MAP`), `ConfidenceFactor`, `CovarianceTransforms.propagate` (`J Σ Jᵀ` without allocation).
- `main/processors/distance` (`DistanceSettings`, `DistanceEstimate`) is the precedent for an optional settings class with
  `init` validation and a reused result object.
- Test fixture (#56): `test/simulation/FloorPlan.kt` (map frame, `yDown`, yaw, ENU conversion), `WifiMeasurements.kt`
  (`SimulatedRange` with `timestampNs` and `deliveryTimestampNs`, simulated position fixes), `RttRangeSimulator`,
  `PositionFixSimulator`, `WalkingTrajectory`, `WalkingWifiScenario.standard`, `SensorStreamSimulator`, `ImuErrorModel`,
  `Metrics`. Existing tests: `test/processors/pose/LocalPoseProcessorTest.kt`, `test/estimators/pose/LocalPoseEstimatorTest.kt`,
  `LocalPoseEstimatorDistanceTest.kt`, `test/processors/uncertainty/PositionCovarianceTest.kt`.
- Docs: `docs/modules/ROOT/pages/{pose-estimators,pose-error-state-filter,pose-mechanisation,uncertainty,
  simulation-tests,conventions}.adoc`, `docs/modules/ROOT/nav.adoc` (the Pose (6DoF) section lists the pose pages),
  `CHANGELOG.md`. No UI work: the sample app is not touched (#63).
- Precedents in `.archive/`: `implementation_plan_53.md` (optional settings on processor and estimator, no allocation,
  reused result object, thread-safe getters, `@Ignore`d known limits), `implementation_plan_51.md`,
  `implementation_plan_56.md` (the fixture).

### Design sketch (for the KDoc and the tests)

```
submit (any thread) ──► MeasurementQueue (lock, ordered by timestamp, drop oldest when full)
sensor thread: processPose(sample t_k)
   poseProcessor.process(...)                      // history.record(t_k, p, v, q)
   poseProcessor.processPendingMeasurements(t_k)   // pop every m with m.t <= t_k
       state_m = history.interpolate(m.t)          // stale if m.t < t_k - window  -> rejected, counted
       innovation  δz = z_m (in NED) − h(state_m)   // position fix: p_fix − p̂(t_m); range: r − |p̂(t_m) − a|
       S = H P_current Hᵀ + R ; nis = δzᵀ S⁻¹ δz    // current covariance: documented approximation
       updater?.update(...)  ;  listener.onMeasurementProcessed(result)
```

Approximation to document: the correction computed at `t_m` is applied to the state at `t_k` with the covariance at `t_k`;
that is valid when the latency is much shorter than the error correlation time (about a second for the attitude and bias
errors that make position drift), and the window bounds it. Groves 3.3.4 and 17.3 are the references.

## Implementation steps

### Group 1 — independent value types. Parallelizable: yes

New files only, in separate files and test files.

- [x] Task 1. Map frame, alignment and geo-reference _(android)_ — tests in MapFrameTest, MapAlignmentTest, MapGeoReferenceTest (MapFrame 100%, MapAlignment 100%, MapGeoReference 88% unit-test line coverage); Lint clean (Detekt, Spotless, ktlint not wired); license headers compliant; KDoc complete, dokkaGenerate passed.
  - [x] Task 1.1. Create `main/processors/external/MapFrame.kt`: `class MapFrame(val yDown: Boolean = false,
    val floorHeightMeters: Double = 0.0, val geoReference: MapGeoReference? = null)` with the axis convention
    documented in KDoc (x, y horizontal; third coordinate height above the floor, up positive; right-handed when
    `yDown = false`, left-handed when `true`; how to convert a floor-plan image with y down: use `yDown = true`, metres,
    origin at the plan origin). Validation in `init` (finite height).
  - [x] Task 1.2. Create `MapAlignment.kt`: mutable, reusable, `x`, `y`, `height`, `yawRad` of the filter's start frame in
    the map (yaw measured from the map x axis counter-clockwise seen from above), `set(...)`, `copyFrom`, `identity()`.
    Document that it is an input here and what #58 will estimate.
  - [x] Task 1.3. Create `MapGeoReference.kt` (origin latitude and longitude in radians or degrees as the library
    already does elsewhere, height in metres, `northAngleRad` of the map x axis to true north) and its conversion to the
    `NEDFrame`/`ECEFFrame` helpers only if they can reuse `irurueta-navigation` classes (read their source first, see
    `CLAUDE.md`); otherwise keep the data and the angle, and leave NED/ECEF output to #58.
  - [x] Task 1.4. Conversions without allocation, on `MapFrame` taking the alignment and a result `DoubleArray`:
    `mapToLocalNed(x, y, height, alignment, result)`, `localNedToMap(...)`, the same for direction vectors and for
    velocities (rotation only), `rotateCovarianceMapToNed(...)` / back (`R Σ Rᵀ`, 3×3 row-major), and
    `localNedToMapHeading(...)` (yaw of the device in the map). Use the formulas of `test/simulation/FloorPlan.kt` and the
    start-frame convention of `LocalPoseProcessor` (`dn/de/dd` are NED displacements from the start; the published pose
    removes the start heading with `cosHeading`/`sinHeading`).
  - [x] Task 1.5. Tests `test/processors/external/MapFrameTest.kt`: round trips for `yDown` false and true, yaw 0°, 90°,
    179°, −135°, floor height, preserved distances, covariance rotation keeps trace and symmetry, the result of the fixture
    `FloorPlan` and of `MapFrame` agree for the same inputs.
- [x] Task 2. Measurement, settings and result types _(android)_ — tests in PositionFixMeasurementTest, RangeMeasurementTest, ExternalMeasurementSettingsTest, ExternalMeasurementResultTest (97 to 100% unit-test line coverage); Lint clean; license headers compliant; KDoc complete. Support types added: ExternalMeasurement, ExternalMeasurementKind, ExternalHistoricState, ExternalFrameTransform, CovarianceChecks.
  - [x] Task 2.1. `PositionFixMeasurement.kt`: reusable, primitives and preallocated arrays only: `timestampNs`, `sourceId`,
    `x`, `y`, `height` (NaN when 2D, `is2D` derived), `covariance` (`DoubleArray(9)` row-major, 3×3, the 2D case uses the
    upper-left 2×2), `set(...)` overloads by default arguments, `copyFrom`, `isValid()` (finite, symmetric positive
    semi-definite diagonal > 0). No dependency on the Wi-Fi library.
  - [x] Task 2.2. `RangeMeasurement.kt`: `timestampNs`, `sourceId`, `rangeMeters`, `rangeStandardDeviation`, located-point
    position `x`, `y`, `height` and its covariance (`DoubleArray(9)`, optional, zeros when exact), `set`, `copyFrom`, `isValid()`.
  - [x] Task 2.3. `ExternalMeasurementSettings.kt`: data class with `init` validation like `DistanceSettings`:
    `queueCapacity = 32`, `historyWindowSeconds = 2.0`, `historyMinIntervalSeconds = 0.002`, `maxFutureSeconds = 1.0`;
    documented defaults and the reason for each (500 Hz, RTT latency up to about 1 s).
  - [x] Task 2.4. `ExternalMeasurementResult.kt` (reused, filled in place) and enum `MeasurementStatus { ACCEPTED,
    REJECTED_STALE, REJECTED_INVALID, REJECTED_NOT_READY }` with `kind` (position fix or range), `sourceId`, `timestampNs`,
    `latencySeconds`, `innovation` (`DoubleArray(3)` in NED, only the first `innovationSize` entries valid),
    `normalisedInnovationSquared` (NaN when no filter), `updateApplied`. `fun interface
    OnExternalMeasurementProcessedListener` and `fun interface ExternalMeasurementUpdater` (called with the aligned
    innovation, the measurement, the historic state and the transform; returns whether it corrected the state).
  - [x] Task 2.5. Tests for each class (defaults, validation, `copyFrom`, `isValid` edge cases, settings rejecting
    non-positive or non-finite values).
  - [x] Task 2.6. Delegate the tests of Group 1 to the `iru-gate-runner` agent with `iru-android-test`
    (`*.processors.external.*`), plus the license check and the KDoc audit of the new files.

### Group 2 — thread handoff and time alignment. Parallelizable: yes

Both tasks only need Group 1 types and touch distinct files and tests.

- [x] Task 3. Bounded preallocated measurement queue _(android)_ — tests in MeasurementQueueTest, 12 tests (MeasurementQueue 100% line, 96% branch unit-test coverage); Lint clean (Detekt, Spotless, ktlint not wired); license headers compliant; KDoc complete, dokkaGenerate passed.
  - [x] Task 3.1. `main/processors/external/MeasurementQueue.kt`: `class MeasurementQueue(capacity: Int)` preallocates
    `capacity` slots holding one `PositionFixMeasurement` and one `RangeMeasurement` plus the kind (object pool; no
    allocation per submission). `submit(measurement): Boolean` copies into a free slot under a dedicated lock, keeping the
    slots ordered by timestamp (ties by arrival); when full it drops the oldest and increments `droppedCount`, returning
    `true` for the new one. `pollUpTo(timestampNs, slot)`: copies the oldest measurement with `timestamp ≤ limit` into a
    caller-owned reusable slot and removes it; measurements newer than the limit stay (held). Also `size`, `clear()`,
    `droppedCount` (thread-safe read).
  - [x] Task 3.2. Document the threading model (many submitters, one consumer; lock held for a copy only; the consumer
    never holds it while processing) and the behaviour when full.
  - [x] Task 3.3. Tests `MeasurementQueueTest`: order by timestamp, ties, drop-oldest and counter, held future items,
    `clear`, capacity 1; concurrency: N submitter threads × M measurements against one consumer, every measurement is either
    consumed once or counted as dropped (no loss, no duplicates), run repeatedly; no allocation after warm-up measured with
    `com.sun.management.ThreadMXBean.getThreadAllocatedBytes` over thousands of submit/poll cycles (assert 0 bytes).
- [x] Task 4. State history and interpolation _(android)_ — tests in StateHistoryTest, 10 tests (StateHistory 97.8% line, 93.5% branch unit-test coverage); Lint clean; license headers compliant; KDoc complete, dokkaGenerate passed.
  - [x] Task 4.1. `main/processors/external/StateHistory.kt`: ring buffer preallocated for
    `ceil(window / minInterval) + 2` entries of `timestampNs`, position `(n, e, d)` (NED displacement from the start, the
    same fields as `LocalPoseProcessor.dn/de/dd`), velocity `(vn, ve, vd)` and attitude quaternion. `record(timestampNs, ...)`
    stores a sample only if `minInterval` has passed, always overwriting the oldest; `oldestTimestampNs`, `clear()`.
    `interpolate(timestampNs, result): Status` returns `OK`, `TOO_OLD` (before the oldest entry still inside the window),
    `IN_FUTURE` (after the newest) or `EMPTY`; linear for position and velocity, normalised linear (shortest arc) for the
    attitude; exact at the stored timestamps.
  - [x] Task 4.2. Tests `StateHistoryTest`: wrap-around of the ring, interpolation exactness for a constant-acceleration
    trajectory (position is quadratic, so the error is bounded by the documented step: assert it for the 2 ms spacing at
    walking acceleration), boundaries (`TOO_OLD`, `IN_FUTURE`, `EMPTY`), decimation by `minInterval`, attitude interpolation
    at 0°, 90°, 179°, no allocation in `record` and `interpolate` (same technique as Task 3.3).
  - [x] Task 4.3. Delegate the tests of Group 2 to the `iru-gate-runner` agent (`iru-android-test`, license and KDoc audits).

### Group 3 — processor and estimator integration. Parallelizable: no — Task 6 delegates to the processor API that Task 5 introduces, and both extend the same large classes and test files.

- [x] Task 5. Process external measurements in `LocalPoseProcessor` _(android)_ — new `processors/external/ExternalMeasurementPipeline.kt` (queue, history, alignment, innovation, NIS) wired into LocalPoseProcessor (also records at the first sample); `PositionFrame.MAP` added; tests in LocalPoseProcessorExternalMeasurementsTest (23) and PositionCovarianceTest (1 added); unit-test line coverage: ExternalMeasurementPipeline 96.9%, LocalPoseProcessor 100%, PositionCovariance 100%; Lint clean (Detekt, Spotless, ktlint not wired); license headers compliant; KDoc complete, dokkaGenerate passed.
  - [x] Task 5.1. Add the optional constructor argument `externalSettings: ExternalMeasurementSettings? = null` (Kotlin
    default, no overload) and the properties `mapFrame: MapFrame`, `mapAlignment: MapAlignment`, `externalMeasurementUpdater`,
    `externalMeasurementListener`, plus read-only counters `externalDroppedCount`, `externalStaleCount`,
    `externalInvalidCount`, `externalProcessedCount`. Allocate queue, history and scratch arrays once, only when the
    settings are not `null` (zero cost when off, one null check per sample).
  - [x] Task 5.2. In `processSample`, after `updatePose()` and the `OnProcessedListener` call, call
    `history.record(timestamp, dn, de, dd, vn, ve, vd, nedAttitude)` and then `processPendingMeasurements(timestamp)`.
    `reset()` clears history, queue and counters. Keep the ordering rule: a measurement whose timestamp is not after the
    last sample is processed immediately on the next call.
  - [x] Task 5.3. Add `enqueue(PositionFixMeasurement)` / `enqueue(RangeMeasurement)` (thread safe, these are the only
    entry points that may be called from another thread, the first two methods of the processor without the lock of the
    estimator) and `processPendingMeasurements(timestampNs)` (sensor thread only; documented).
  - [x] Task 5.4. Alignment logic per measurement: reject as `REJECTED_NOT_READY` before the first sample, as
    `REJECTED_INVALID` when `isValid()` fails or the timestamp is more than `maxFutureSeconds` after the last sample, as
    `REJECTED_STALE` when `StateHistory.interpolate` says `TOO_OLD`; otherwise compute the aligned innovation in NED:
    fix `δz = R(map→NED)·p_fix(map) + translation − p̂(t_m)` (3D, or the two horizontal rows for a 2D fix),
    range `δz = r − ‖p̂(t_m) − a‖` with `a` converted from the map frame, guarded when the distance is below a minimum
    (document it; the unit vector is the future Jacobian row). Convert `R` and the located-point covariance through
    `MapFrame`. Compute `S = H P_current Hᵀ + R` and `nis = δzᵀ S⁻¹ δz` from the position block of
    `PoseErrorStateKalmanFilter` (a public read of the block that already backs `getPositionCovariance`; `NaN` without a
    filter), with no allocation (closed-form 1×1, 2×2 and 3×3 inverses, as the filter does). Call the updater, fill the
    reused `ExternalMeasurementResult`, call the listener, and update the counters.
  - [x] Task 5.5. Outputs: `getMapPosition(result: DoubleArray)`, `getMapVelocity(result)`, `getMapHeading(): Double`
    (yaw of the device in the map frame; document the sign and the relation to the pose heading) and
    `PositionFrame.MAP` in `getPositionCovariance` (rotate the NED covariance through `MapFrame`) and in the margins of
    `PositionCovariance`; extend `PositionCovarianceTest` for the new frame. The start-frame pose
    (`poseTransformation`) stays byte-identical; assert it in a test with and without external settings.
  - [x] Task 5.6. Tests in a new `test/processors/pose/LocalPoseProcessorExternalMeasurementsTest.kt` (a new file, so the
    existing 7,700-test suite files are not touched): disabled mode is a no-op, statuses and counters for each rejection
    path, a measurement exactly at a sample timestamp, between two samples (interpolated), the future-hold rule, ordering of
    two measurements submitted in the wrong order, the listener content, the updater called with the right innovation,
    `reset()`, map-frame outputs for `yDown` false and true and a 90° alignment, and no allocation per sample and per
    processed measurement (the technique of Task 3.3). Delegate to `iru-gate-runner`.
- [x] Task 6. Thread-safe API on `LocalPoseEstimator` _(android)_ — tests in LocalPoseEstimatorExternalMeasurementsTest (9); LocalPoseEstimator 99.8% line coverage; Lint clean; license headers compliant; KDoc complete. `submitPositionFix` takes `covariance` before `height`/`sourceId` (required argument); the no-allocation test is skipped under the coverage agent.
  - [x] Task 6.1. Add the constructor argument `externalSettings: ExternalMeasurementSettings? = null` (after
    `distanceSettings`), passed to the processor, and `@Volatile var mapFrame`, `var mapAlignment` setters (applied under
    `lock`, so a change never interleaves with a sample), `@Volatile var externalMeasurementListener` and
    `externalMeasurementUpdater`.
  - [x] Task 6.2. Public `submitPositionFix(timestampNs, x, y, height = Double.NaN, covariance: DoubleArray, sourceId = 0):
    Boolean`, `submitRange(timestampNs, rangeMeters, rangeStandardDeviation, x, y, height, locatedPointCovariance:
    DoubleArray? = null, sourceId = 0): Boolean` and the two forms taking the measurement object; they copy into the queue
    **without taking the estimator `lock`**, return `false` when the feature is off or the measurement is invalid, and
    never block on sample processing. Document that the timestamp must be in the `SystemClock.elapsedRealtimeNanos` base
    (the Wi-Fi ranging timestamp base) and how to convert a Wi-Fi library timestamp.
  - [x] Task 6.3. Thread-safe getters under `lock`: `getMapPosition`, `getMapVelocity`, `getMapHeading`, counters, and
    `PositionFrame.MAP` through the existing `getPositionCovariance` / `getPositionErrorMargins`. In `processPose`, nothing
    changes except that the processor drains after the sample; the listener is invoked on the sensor thread, documented.
  - [x] Task 6.4. Tests in a new `test/estimators/pose/LocalPoseEstimatorExternalMeasurementsTest.kt` following
    `LocalPoseEstimatorDistanceTest.kt` (mock collector and attitude source as that test does): submit from another thread
    while samples are processed, the measurement is applied on the sensor thread (assert the thread of the listener
    callback), the submit never takes the estimator lock (a submit succeeds while another thread holds `lock`), disabled
    mode, getters before start, `reset()` / `stop()` behaviour. Delegate to `iru-gate-runner`.

### Group 4 — simulation and concurrency tests. Parallelizable: yes (the two test classes use separate files and fixtures)

- [x] Task 7. Concurrency and allocation tests _(android)_ — ExternalMeasurementConcurrencyTest (3 tests, 20 seeded iterations each) and the consolidated allocation test in LocalPoseProcessorExternalMeasurementsTest (skips under the coverage agent); package processors.external 98.2% line / 93.5% branch; Lint 0 issues.
  - [x] Task 7.1. `test/estimators/pose/ExternalMeasurementConcurrencyTest.kt`: several submitter threads with random
    delays against a processor fed from a simulated stream; assert that every submitted measurement ends as processed,
    rejected (counted) or dropped (counted) with `submitted = processed + rejected + dropped + held`, that each was applied
    on the consumer thread, and that processing order follows the measurement timestamps. Run with many iterations and
    different seeds; no sleeps that make it flaky (use latches and bounded loops).
  - [x] Task 7.2. Consolidate the allocation test: a full run of the processor for 10 s at 500 Hz with a measurement every
    10 ms reports no bytes allocated by the thread after warm-up.
- [x] Task 8. Latency simulation with the fixture of #56 _(android)_ — ExternalMeasurementLatencyScenariosTest (5 tests + 1 `@Ignore`d: default 2 s window is not enforced by timestamp at rates below 500 Hz because the history capacity covers 5 to 20 s); Lint 0 issues.
  - [x] Task 8.1. `test/simulation/scenarios/ExternalMeasurementLatencyScenariosTest.kt`: use `WalkingTrajectory`,
    `SensorStreamSimulator` (with `ImuErrorModel.TYPICAL_PHONE`), `PositionFixSimulator` / `RttRangeSimulator` and
    `WalkingWifiScenario.standard`, at 50, 200 and 500 Hz. Feed the processor with the **true attitude** (so the attitude
    error does not hide the effect), submit each simulated measurement at its `deliveryTimestampNs` (latency 0.5 s) with the
    map frame and alignment of the scenario's `FloorPlan`.
  - [x] Task 8.2. Assert, with the mean over the walk: the innovation with the history buffer (`position fix − state(t_m)`
    projected on the direction of walking) has a mean near zero (inside a bound of a few centimetres plus the fix noise
    over `√n`), while the naive current-state innovation has a mean of `v·0.5 s` in magnitude (about 0.5 m at 1.2 m/s,
    assert within 20%). Do it for fixes and for ranges (range innovation projected on the line of sight). Report the
    figures in the test output for the documentation.
  - [x] Task 8.3. A scenario with a latency larger than the window (stale rejection counted) and one with a delivered
    measurement ahead of the clock (held), as `@Test`; any behaviour found wrong is recorded as an `@Ignore`d test that
    asserts the correct behaviour (`CLAUDE.md` testing rule).
  - [x] Task 8.4. Delegate the tests of Group 4 to `iru-gate-runner` with `iru-android-test`, then coverage
    (`iru-android-coverage` on the new package, at least 80%) and `iru-android-code-quality`.

### Group 5 — documentation. Parallelizable: yes (one task)

- [x] Task 9. KDoc and the Antora page _(untagged, documentation)_ — new page external-measurements.adoc; xrefs in nav, pose-estimators, pose-error-state-filter, uncertainty, conventions, simulation-tests; CHANGELOG and whats-new; KDoc gaps filled, dokkaGenerate passed; Antora build clean (no warnings, 25 Mermaid diagrams valid); full suite 8418 tests, 0 failures, 18 skipped; lintDebug 0 issues; detect-secrets: no new secrets.
  - [x] Task 9.1. Complete KDoc for every public class, property and function added or edited (equations of the alignment,
    the innovation, the NIS, parameters and their effect, assumptions, limits, references to Groves 3.3.4, 14.1.2 and 17.3);
    run `iru-android-dokka` over the new package and the two edited classes.
  - [x] Task 9.2. Create `docs/modules/ROOT/pages/external-measurements.adoc`: the architecture diagram (Mermaid: Wi-Fi
    library → adapter → queue → sensor thread → history → innovation → updater/listener), the map frame (axis convention,
    how to convert an image with y down, floor height, geo-reference), the alignment and what #58 will estimate, the time
    base (`elapsedRealtimeNanos`, RTT timestamp, latency, why the naive innovation is biased by `v·latency` with the
    measured figures of Task 8), the threading model (submit from any thread, never blocks on processing, drained on the
    sensor thread after each sample), the bounded queue and the counters, the history window and its approximation, the
    outputs and the listener, settings with defaults and reasons, limits, and an **adapter example** from the Wi-Fi
    library's types (`WifiAccessPointLocated2D/3D`, `RangingReading`, a position fix) to `submitRange` /
    `submitPositionFix`, noting that readings carry no timestamp and that the caller must supply it.
  - [x] Task 9.3. Add the page to `docs/modules/ROOT/nav.adoc` under Pose (6DoF); cross-reference it from
    `pose-estimators.adoc`, `pose-error-state-filter.adoc` (the hook for #59 and #60), `uncertainty.adoc` (the new `MAP`
    frame), `conventions.adoc` (the map frame) and `simulation-tests.adoc` (the new scenarios); add the entry to
    `CHANGELOG.md` and `whats-new.adoc`.
  - [x] Task 9.4. Build the site with `/iru-build-docs`, fix any broken xref, then run the full unit suite once
    (`./gradlew :lib:testDebugUnitTest`, delegated to `iru-gate-runner`), `:lib:lintDebug` and `iru-check-security`.
