# Implementation plan: positions far from the origin of the local frame

## Task summary

Issue #118, part of epic #88. The filter works in a plane tangent to the Earth at the origin of its
map. Outdoors a user can walk kilometres, so the plane leaves the surface (about 8 cm at 1 km and
7.8 m at 10 km) and true north turns with respect to its axes. This change documents and measures
those errors, moves the origin of a **library-created** map when the device is far from it
(re-anchoring), and reports for a **caller-given** map when the device is beyond the range of the
plane.

Source: GitHub issue #118
Base branch: develop

Decisions taken by the user:

- Re-anchoring is **off by default** (`reanchoringDistanceMeters = null`). A caller enables it,
  usually with the constant `DEFAULT_REANCHORING_DISTANCE_METERS`.
- Measurements **still queued** in map coordinates are converted to the new map. Measurements
  submitted afterwards are read in the new map; the caller converts them with the reported
  geo-reference.
- A re-anchoring preserves **global continuity**: position, velocity and heading read the same before
  and after. The small north error is left to the position fixes.

Decisions taken in this plan (challenge them at review):

- The range of the plane is **1120 m**: the largest round figure that keeps the height error below
  0.1 m at every latitude (7.89e-8 m⁻¹ at latitude 0 towards north, the worst case).
- The new origin is at the latitude and longitude of the device and at the **height of the old
  origin**, so the floor level of the map does not change.
- The attitude of the filter is **not** tilted by a re-anchoring. It is relative to the local level
  at the device, which is exactly the level of the new frame; tilting it would add about 1.7 mm/s² of
  gravity error. The globally read tilt therefore changes by `d/R` (about 0.01 degrees at 1.1 km),
  which removes an error. Heading does not change.
- "Covariance read in global coordinates" means `GlobalPosition.covarianceEcef`, which is invariant.
  `covarianceNed` is given in the NED axes at the map origin, which move with the origin.
- The published local pose and the local and map coordinates **do** jump. Only global coordinates
  are continuous; the event tells the caller.
- `reanchoringDistanceMeters` needs `createGeoReferenceFromFirstFix`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The error table (distance against position, height and heading error) is in the Antora documentation, with the simulated values next to the analytic ones up to 5 km." | Task 10, Task 11, Task 13 |
| 2 | "In the 5 km path, the position read in geodetic coordinates is continuous across every re-anchoring (step below 1 mm), the covariance read in global coordinates changes across it by less than 1e-6 relative, and the horizontal RMS error over the run is not more than 10 % above that of the first 500 m." | Task 10, Task 12 |
| 3 | "A distance in progress (#53) and a past position (#94) read before and after a re-anchoring are equal to under 1 mm in global coordinates." | Task 2, Task 3, Task 8, Task 12 |
| 4 | "A test checks one event per re-anchoring, and no allocation in a re-anchoring." | Task 1, Task 8, Task 12 |
| 5 | "With a map given by the caller, a test checks the status on both sides of the documented distance and that the origin does not move." | Task 7, Task 8, Task 12 |
| 6 | "A walk that stays within the threshold gives results identical to those before this change." | Task 12 |
| 7 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 14 |

## Current code state

Paths are under `lib/src/main/java/com/irurueta/android/navigation/inertial`.

- `processors/external`:
  - `MapGeoReference` (all `val`) and `MapFrame` (`val yDown`, `floorHeightMeters`,
    `geoReference`) are immutable. `MapAlignment` is mutable (`set`, `copyFrom`).
  - `GeodeticMapConverter(mapFrame)` caches the origin in ECEF and the rotation in its `init`, which
    allocates (`CoordinateTransformation.nedToEcefMatrix`).
  - `GeoReferenceSupport.createMapFrame(fix)` builds the library-created map: east-north
    (`MapGeoReference.eastNorth`), floor height 0, origin at the first fix. `converter(mapFrame)`
    caches **one** converter, by identity.
  - `StateHistory` (history of #94) has `shift`, but no rotation.
  - `MeasurementQueue` holds `PositionFixMeasurement`, `RangeMeasurement` and
    `GlobalPositionFixMeasurement` slots under its own lock.
- `processors/pose`:
  - `LocalPoseProcessor`: nominal state `dn, de, dd, vn, ve, vd`, `nedAttitude`,
    `attitudeCorrection`; distance points `segmentStart`, `segmentEnd`, `chordStart`,
    `pathDirection`; `floorReferenceDown`; `rejectionRunFirstInnovations`; `headingAiding`,
    `pedestrian`; `resolveGlobalFix` creates the map and calls `onMapFrameCreated`;
    `getGeoReferencedEcefFrame` caches `GeoReferencedOrigin` by identity of the frame;
    `processSample` ends with `recordAndProcessExternal`.
  - `PoseErrorStateKalmanFilter` (15 states), `FilterAugmentation` (position clones and path length
    of #53), `RangeOffsetStates` (cross covariance rows with the 15 states).
  - `pdr/PedestrianCalibrator` keeps `meanFixNorth` / `meanFixEast`, absolute local positions.
- `estimators/pose/LocalPoseEstimator` keeps `currentMapFrame`, updated through
  `onMapFrameCreated`, and forwards listeners so they can change after construction.
- Tests, under `lib/src/test/.../simulation`: `WalkingTrajectory`, `PositionFixSimulator`,
  `scenarios/IndoorOutdoorScenario` (the fix model of #112), `GlobalPositionFixScenariosTest`.
  The simulator works on a flat plane; nothing generates a truth that follows the ellipsoid.

### The transformation

With `C0`, `C1` the NED-to-ECEF rotations at the old and new origins and `θ` the twist between the
local axes and true north (as in `getGeoReferencedEcefFrame`), `M = C · Rz(θ)` takes local NED to
ECEF. A re-anchoring is the rigid transform `p' = C_r p + t`, `v' = C_r v`, with `C_r = M1ᵀ M0` and
`t = M1ᵀ (e(0) − r1)`, where `e(0)` is the old local origin in ECEF and `r1` the new origin.
`θ1 = θ0 + ψ`, with `ψ` the twist about down of `C1ᵀ C0`, so that `C_r` is a pure tilt. The new
alignment is `(0, 0, 0, α_T − θ1)`. The device ends at `(0, 0, d')`.

## Implementation steps

### Group 1 (Parallelizable: yes): state holders that can be transformed

Each task touches different files.

- [x] Task 1. Update a geo-reference and its converter in place _(android)_ — implemented in MapGeoReference, MapFrame, GeoReferenceSupport, GeodeticMapConverter, tests in GeodeticMapConverterTest, MapGeoReferenceTest, MapFrameTest and GeoReferenceSupportTest (unit-test line coverage 97 to 100 %), no new Lint issues.
  - [x] Task 1.1. `processors/external/MapGeoReference.kt`: make the fields `var` with `private set`
    and add `internal fun update(latitudeRadians, longitudeRadians, heightMeters)`, with the same
    validation. Add `internal val isLibraryCreated` to `MapFrame` (`internal` constructor or
    factory), and set it in `GeoReferenceSupport.createMapFrame`.
  - [x] Task 1.2. `GeodeticMapConverter`: move the `init` work into `internal fun refresh()` that
    allocates nothing: `CoordinateTransformation.ecefToNedMatrix` into the scratch matrix and a
    transpose by hand. Read the upstream source of `irurueta-navigation` first to confirm which
    calls allocate (also `Quaternion.fromMatrix`).
  - [x] Task 1.3. Tests in `GeodeticMapConverterTest` / `MapGeoReferenceTest`: a refreshed converter
    gives the same results as a new one at latitudes 0 / 45 / 80, and `refresh` and `update`
    allocate 0 bytes.
- [x] Task 2. Rigid rotation of the filter covariance _(android)_ — implemented (`PoseErrorStateKalmanFilter`, `FilterAugmentation`, `RangeOffsetStates`, new `FrameRotation.kt`), tests in PoseErrorStateKalmanFilterRotateFrameTest (line coverage 99.5 to 100 %), no new Lint issues.
  - [x] Task 2.1. `PoseErrorStateKalmanFilter.rotateFrame(rotation: DoubleArray /* 3x3 */)`:
    `P ← T P Tᵀ` with `T = diag(C, C, C, I, I)` (position, velocity, attitude error; the biases are
    in the body frame). No allocation.
  - [x] Task 2.2. `FilterAugmentation.transform(rotation, translation)`: rotate each position clone
    column and its cross covariance, and move the stored nominal positions. `RangeOffsetStates`:
    rotate the cross rows of position, velocity and attitude with the full 3x3.
  - [x] Task 2.3. Tests against an explicit `T P Tᵀ` with irurueta `Matrix`, including the clones and
    offsets; distances between clones and their variance are unchanged.
    Note: `rotateFrame` already forwards to the augmentation (`transform(rotation)`, no translation: it
    stores no positions) and to the range offsets (`transform(rotation)`); callers must not call them again.
- [x] Task 3. `StateHistory.transform(rotation, translation)` _(android)_: positions
  `C p + t`, velocities `C v`, attitudes unchanged; forwarded by
  `ExternalMeasurementPipeline.transformHistory`. Tests for a wrapped ring and a provisional newest
  entry. Implemented in `StateHistory.kt` and
  `ExternalMeasurementPipeline.kt`, tests in StateHistoryTest and ExternalMeasurementPipelineTest (line coverage 98.5 % and 97.6 %), no new Lint issues.
- [x] Task 4. Convert queued map-frame measurements _(android)_: implemented (`MeasurementQueue`,
  `MapMeasurementConverter`, measurement classes), tests in MapMeasurementConverterTest (line coverage 100 %), no new Lint issues.
  For Task 8: the pipeline needs a `transformPending` forwarder; call `set(oldConverter, newConverter, mapAlignment.height - dd)` before
  the alignment and state are transformed. `headingAiding.callerAlignment` is still in old map coordinates (Task 8.4).
  - [x] Task 4.1. `MeasurementQueue.transformPending(action)` (internal), under the queue lock, over
    the pending slots only; global fixes are left as they are.
  - [x] Task 4.2. A pure converter from old to new map with two `GeodeticMapConverter`s: points with
    `mapToEcef` then `ecefToMap`, covariances (fix `R`, access point `Σ_ap`) with
    `rotateCovarianceMapToEcef` then back. A horizontal-only fix stays horizontal-only.
  - [x] Task 4.3. Tests: the geodetic position of each converted measurement is unchanged to 1e-6 m,
    no allocation, order kept.
- [x] Task 5. `PedestrianCalibrator.transform(...)` (internal) _(android)_: move `meanFixNorth` /
  `meanFixEast` with the horizontal part of the transform; integrated paths do not change. Test that
  the next `c0` and boresight estimates equal those of the untransformed run with transformed fixes.
  Implemented in `PedestrianCalibrator.kt`, tests added to `PedestrianCalibratorTest.kt` (line coverage
  99.2 %), no new Lint issues.

### Group 2 (Parallelizable: yes): transform and public types

- [x] Task 6. `processors/external/Reanchoring.kt` (internal, pure) _(android)_ — implemented, tests in ReanchoringTest (line coverage 98.8 %, allocation test also run without the coverage agent: 0 bytes), no Lint issues. The horizontal position of the device after a move is zero to the accuracy of the upstream ECEF to geodetic inversion (about 7e-6 m), not below 1e-6 m.
  - [x] Task 6.1. Holds the two library-owned `MapFrame` buffers and their converters, allocated once
    when the map is created. `compute(frame, alignment, dn, de, dd)` writes the new origin into the
    spare buffer, refreshes its converter and fills `rotation`, `translation` and the new alignment,
    as in "The transformation".
  - [x] Task 6.2. `ReanchoringTest`: ECEF of random local points and vectors equal before and after
    (< 1e-6 m), `C_r` has no twist, the device has zero horizontal position, no allocation, at
    latitudes 0 / 45 / 80 and across longitude ±180°.
- [x] Task 7. Settings, status and listener _(android)_ — implemented, tests in ExternalMeasurementSettingsTest (100 % line coverage) and MapPlaneStatusTest, no Lint issues.
  - [x] Task 7.1. `ExternalMeasurementSettings.reanchoringDistanceMeters: Double? = null`, with
    `DEFAULT_REANCHORING_DISTANCE_METERS = 1120.0`; finite, positive and only with
    `createGeoReferenceFromFirstFix`.
  - [x] Task 7.2. `processors/external/MapPlaneStatus.kt`: `NOT_AVAILABLE`, `WITHIN_RANGE`,
    `BEYOND_RANGE`.
  - [x] Task 7.3. `processors/pose/OnReanchoringListener.kt`, primitives only:
    `onReanchored(processor, timestampNs, latitudeRadians, longitudeRadians, heightMeters,
    previousLatitudeRadians, previousLongitudeRadians, previousHeightMeters)`.
  - [x] Task 7.4. Tests for the settings validation and defaults.

### Group 3 (Parallelizable: no — Task 9 forwards what Task 8 adds)

- [x] Task 8. Wire re-anchoring into `LocalPoseProcessor` _(android)_
  - [x] Task 8.1. Public `reanchoringListener`, `reanchoringCount`, `mapPlaneStatus` (horizontal
    distance from the map origin above 1120 m; needs a geo-reference and, with heading aiding, an
    alignment).
  - [x] Task 8.2. After `recordAndProcessExternal`, when the setting is on, the map is library
    created, the aiding is `ALIGNED` or `LOST` and the horizontal distance is above the threshold:
    compute the transform and apply it to the nominal position and velocity, filter, augmentation,
    offsets, history, queue, calibrator, distance points, `floorReferenceDown` (by the change of the
    down position of the device), rejection-run innovations, `mapFrame` and `mapAlignment`; then
    `updatePose()` and notify once.
  - [x] Task 8.3. `GeoReferenceSupport` and `GeoReferencedOrigin` keep the converters of both
    buffers, so that a swap does not allocate or serve a stale origin.
  - [x] Task 8.4. `reset` / `adoptExternalMeasurements`: reset the count; the estimator's new
    processor keeps the current library-created map.
  - [x] Task 8.5. `LocalPoseProcessorReanchoringTest`: one event per move, state read globally
    unchanged, distance in progress and `getMapPositionAt` unchanged globally, a caller map never
    moves, no allocation in a re-anchoring. Release mocks in `@AfterClass`.
  Implemented in `LocalPoseProcessor`, `GeoReferenceSupport`, `ExternalMeasurementPipeline.transformPending`, tests in
  LocalPoseProcessorReanchoringTest (line coverage 98.2 %, allocation test run without the coverage agent: 0 bytes), no Lint
  issues. With a caller floor height the constraint takes the new plane as reference and removes the height difference
  through its updates, without a step. Task 13 documents that.
- [x] Task 9. `LocalPoseEstimator` _(android)_: forward `reanchoringListener`, `reanchoringCount` and
  `mapPlaneStatus` under `lock`; update `currentMapFrame` and the current alignment on each move.
  Tests in a new `LocalPoseEstimatorReanchoringTest`, including a restart after a move.
  Implemented in `LocalPoseEstimator`, tests in LocalPoseEstimatorReanchoringTest (line coverage 99.8 %), no Lint issues.

### Group 4 (Parallelizable: yes): fixture

- [x] Task 10. A 5 km walk with a truth on the ellipsoid _(android)_
  - [x] Task 10.1. `simulation/GeodeticTruth.kt`: dead-reckons a flat trajectory along the surface at
    its azimuth from local north (`d` is height above the origin), in small steps with the upstream
    converters; no allocation needed.
  - [x] Task 10.2. `simulation/scenarios/LongWalkScenario.kt`: straight walk of 5 km at walking speed
    (about 1 h) at 50 Hz, azimuth 45°, fixes of the #112 model every 1 s applied in the local level of
    the true position and submitted as geodetic fixes. Samples are generated lazily if the memory of
    a full list is too large. True attitude (the Kalman one diverges at 50 Hz, #99).
  - [x] Task 10.3. Tests of both: geodetic distance walked, constant azimuth, fix statistics.
  Implemented in `simulation/GeodeticTruth.kt`, `scenarios/LongWalkScenario.kt` and `SensorStreamSimulator.stream` (lazy
  samples), tests in GeodeticTruthTest, LongWalkScenarioTest and SensorStreamSimulatorTest (all pass; test code, so no
  coverage figure). A 5 km run takes about 1.5 s and keeps no samples. For Task 11: the truth is a rhumb line, so the
  free (no fix) horizontal error of the simulation is dominated by meridian convergence, about `d_e² tan φ / (2R)`
  (`d_e` the easting), not by `d³/(3R²)`.

### Group 5 (Parallelizable: yes): figures and acceptance

- [x] Task 11. Error table of the current approach _(android)_:
  `PlaneErrorScenariosTest`. Analytic position (`d³/(3R²)`), height (`d²/(2R)`) and heading
  (`d tan φ / R`) errors at 100 m, 500 m, 1, 2, 5, 10 and 20 km and latitudes 0 / 45 / 80, checked
  against `GeodeticMapConverter`; simulated values up to 5 km from a noise-free walk against
  `GeodeticTruth`, re-anchoring off. A simulated value that disagrees is reported, not tuned away.
  Implemented in `scenarios/PlaneErrorScenariosTest.kt` (2 tests pass, no new Lint issues). The converter agrees with the
  three analytic formulas within 1 %. A walk's horizontal error is dominated by `d² sin A tan φ / (2R)` (meridian
  convergence, `A` the azimuth), not by `d³/(3R²)`: 1.38 m at 5 km, azimuth 45, latitude 45. Task 13 states both.
- [x] Task 12. `ReanchoringScenariosTest` on the 5 km walk with `reanchoringDistanceMeters = 900`
  _(android)_
  - [x] Task 12.1. At least four moves, one event each; geodetic step across each below 1 mm after
    removing the motion of the sample; ECEF covariance change below 1e-6 relative.
  - [x] Task 12.2. Horizontal RMS of the run at most 10 % above that of the first 500 m.
  - [x] Task 12.3. A distance in progress and a past position read before and after a move, equal to
    under 1 mm in global coordinates.
  - [x] Task 12.4. A caller map: status on both sides of 1120 m, origin unchanged.
  - [x] Task 12.5. A walk within the threshold: bit-identical with the setting on and off.
  - [x] Task 12.6. Record the run time; keep it in PR CI. A criterion that does not hold is reported
    with its figures and recorded as an `@Ignore`d test that asserts the correct behaviour.
  Implemented in `scenarios/ReanchoringScenariosTest.kt` (4 tests pass, 1 `@Ignore`d, about 22 s), no new Lint issues.
  Criterion 2's 10 % bound does not hold in every run (seed 3: ratio 1.29; 8 of seeds 1 to 40 above 1.1; pooled over
  seeds 1 to 10: 1.0038); re-anchoring changes the RMS by about 1 mm at most. The horizontal (map level) distance in
  progress changes by up to 1.7 mm at a move, the 3D distance and path length by under 1e-12 m. A 1000 m walk with the
  setting at 1120 m is bit-identical to the base commit 5f93f146 without it (temporary worktree, removed).

### Group 6 (Parallelizable: no — documents the measured figures, then verifies everything)

- [x] Task 13. Documentation _(android)_ — KDoc (one wrong statement fixed in `LocalPoseEstimator.reanchoringListener`: the pose
  delivered at a move is already in the new frame), `external-measurements.adoc`, `whats-new.adoc`, `reference.adoc`,
  `lib/module.md`, `CLAUDE.md`; `dokkaGenerate`, the Antora build and the Mermaid check pass; re-anchoring and new scenario
  tests pass. Figures of Tasks 11 and 12 match a rerun.
  - [x] Task 13.1. Complete KDoc, including private members, on everything added or changed.
  - [x] Task 13.2. `docs/modules/ROOT/pages/external-measurements.adoc` (new section: the error
    table with analytic and simulated values, re-anchoring, the event, what jumps and what does not,
    the status, limits: height error kept at each move without a vertical measurement, frames from
    `initialLocation` do not move, vehicle speeds out of scope) and `whats-new.adoc`,
    `reference.adoc`.
  - [x] Task 13.3. "Known state" of `CLAUDE.md` with the measured figures and known limits.
- [x] Task 14. Final verification _(android)_: `./gradlew :lib:testDebugUnitTest`,
  `./gradlew :lib:lintDebug`, `./gradlew :app:compileDebugKotlin`, and no change in
  `gradle/libs.versions.toml`. Delegate test runs to the `iru-gate-runner` agent.
  (Done: lib 9673 tests, 0 failures, 103 skipped; app 760, 0 failures; lint 0 issues; app compiles;
  `libs.versions.toml` unchanged.)
