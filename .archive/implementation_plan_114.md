# Implementation plan: accept position fixes and report the position in global coordinates

## Task summary

`LocalPoseProcessor` and `LocalPoseEstimator` must accept position fixes in geodetic and ECEF coordinates and report the
current and a past position, with covariance, in those coordinates. Without a map, an opt-in setting lets the first
accepted global fix create the geo-reference. A map without geo-reference rejects global fixes with a new status.

Source: GitHub issue #114
Base branch: develop

Decisions taken (challenge them in review):

- **Conversion happens on the sample thread**, not on the submitting thread: the global fix is queued as submitted and
  converted to a map fix in `ExternalMeasurementPipeline.process`. The geo-reference is read and created there, so no
  locking is added, and the gate, rate limit, updater and listener see an ordinary map fix.
- **`createGeoReferenceFromFirstFix` needs `headingAidingSettings`** (`IllegalArgumentException` otherwise): both
  alignment paths of the issue are part of heading aiding, and without it the alignment would be meaningless.
- **Global outputs are available** under the same rule as `getMapPositionAt`: a geo-reference exists and, with heading
  aiding, the state is not `UNALIGNED`. `getNedFrame` / `getEcefFrame` do not change.
- **The created map** is `MapFrame(yDown = false, floorHeightMeters = 0.0, geoReference = eastNorth(fix))`. A
  horizontal-only first fix gives origin height 0 (documented limit). It survives `start` / `reset`.
- **A horizontal-only fix** is converted with the height of the map floor; an ECEF one carries a `horizontalOnly` flag.
- **NED axes** of a covariance are those at the map origin, as in `GeodeticMapConverter` (#111).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "the run with fixes submitted in geodetic coordinates, and the run with fixes in ECEF coordinates, give a position equal to the run with the same fixes in map coordinates to under 1 mm; the same holds for horizontal-only fixes (no height) and for covariances given in NED and in ECEF axes" | Task 7 |
| 2 | "the position read in geodetic and in ECEF coordinates, converted to the map frame with #111, equals the map position to under 1 mm, and its covariance equals the rotated map covariance to 1e-9 relative. The same holds for a past position read 1 s back" | Task 5, Task 7 |
| 3 | "A run without a map, with the option of case 2 and an attitude with absolute heading, reports positions in latitude, longitude and height after the first accepted fix and the \"not available\" status before it; the created geo-reference read back has its origin at that fix" | Task 4, Task 7 |
| 4 | "The same run with an attitude without absolute heading reports \"not available\" until the heading aiding is aligned" | Task 7 |
| 5 | "Global fixes on a map without geo-reference (option off) raise the new status in the listener and leave the state unchanged" | Task 3, Task 7 |
| 6 | "A test shows no allocation per submitted global fix and per global query after the first call" | Task 8 |
| 7 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`" | Task 10 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial`.

- `processors/external/PositionFixMeasurement.kt`: mutable map-frame fix. `ExternalMeasurement.kt`: common interface.
- `processors/external/MeasurementQueue.kt`: preallocated `Slot`s (`kind`, `positionFix`, `range`), sorted by time.
- `processors/external/ExternalMeasurementPipeline.kt`: `enqueue` (any thread), `process(timestampNs, mapFrame,
  alignment, …)` on the sample thread; innovation, NIS, updater, listener, counters.
- `processors/external/GeodeticMapConverter.kt` (#111): needs `mapFrame.geoReference`; allocates only when built; not
  thread safe. `MapGeoReference.eastNorth` creates the case 2 reference.
- `processors/pose/LocalPoseProcessor.kt`: `var mapFrame` (line 644), `enqueue` (2045), `processPendingMeasurements`
  (2103), `getMapPosition` / `getMapPositionAt` (1920 / 1960), `initializeAlignment` (4656, already uses
  `geoReference.trueNorthYawRad` with `useMagneticHeading`), `headingAidingState`, `readPositionBlock`.
- `estimators/pose/LocalPoseEstimator.kt`: `mapFrame` property (797), `submitPositionFix` with a `ThreadLocal` scratch
  fix, `getMapPositionAt` under `lock`, `createPoseProcessor` / `applyCalibration` rebuild the processor.
- Tests: `lib/src/test/java/.../{processors/external, processors/pose, estimators/pose, simulation/scenarios}`;
  `AllocationTestSupport.kt`; `WalkingWifiScenario.standard`, `HeadingAidingFixture`, `HistoricMapPositionFixture`.
- Docs: `docs/modules/ROOT/pages/external-measurements.adoc`; "Known state" of `CLAUDE.md`.

Language: Kotlin / Android library. No UI. New classes follow `CLAUDE.md`: setters rather than constructor overloads,
member ordering, complete KDoc on every member including private ones, license header, no allocation on sample paths.

## Implementation steps

### Group 1 — Value types

Parallelizable: yes

- [x] **Task 1. Global position fix input type** _(android)_ — implemented; tests in GlobalPositionFixMeasurementTest (unit-test line coverage: GlobalPositionFixMeasurement 95% with 100% branch, enums 100%), no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 1.1. Add `processors/external/GlobalCoordinateSystem.kt` (`GEODETIC`, `ECEF`) and
    `GlobalCovarianceAxes.kt` (`NED`, `ECEF`).
  - [x] Task 1.2. Add `processors/external/GlobalPositionFixMeasurement.kt : ExternalMeasurement`, mutable and reusable:
    `coordinateSystem`, `covarianceAxes`, `horizontalOnly`, the three coordinates and a 3x3 `covariance`.
    Setters: `setGeodetic(timestampNs, sourceId, latitudeRadians, longitudeRadians, covariance, heightMeters = NaN,
    covarianceAxes = NED)`, `setEcef(timestampNs, sourceId, x, y, z, covariance, covarianceAxes = ECEF,
    horizontalOnly = false)`, overloads taking `NEDPosition` and `ECEFPosition`, `copyFrom`, `isValid`.
    A 2x2 covariance is accepted only for NED axes of a horizontal-only fix. `isValid`: finite coordinates, latitude in
    [-π/2, π/2], valid covariance (leading 2x2 for NED horizontal-only; 3x3 positive semi-definite for ECEF axes).
  - [x] Task 1.3. Add `GlobalPositionFixMeasurementTest` (both setters, 2x2 / 3x3, invalid values, copy).
- [x] **Task 2. Global position result, status and settings** _(android)_ — tests in GlobalPositionTest, GlobalPositionStatusTest and ExternalMeasurementSettingsTest (100% unit-test line coverage of GlobalPosition, GlobalPositionStatus, ExternalMeasurementSettings, MeasurementStatus), no new Lint issues (Detekt/Spotless/ktlint not wired). App unit tests fail with a Robolectric Typeface error that also occurs on an unchanged HEAD.
  - [x] Task 2.1. Add `processors/external/GlobalPositionStatus.kt`: `AVAILABLE`, `TOO_OLD`, `IN_FUTURE`,
    `NOT_ALIGNED`, `NO_GEO_REFERENCE`, `NOT_AVAILABLE`.
  - [x] Task 2.2. Add `processors/external/GlobalPosition.kt`, reusable: `timestampNs`, `latitudeRadians`,
    `longitudeRadians`, `heightMeters` (and degree getters), ECEF `x`, `y`, `z`, `covarianceNed` and `covarianceEcef`
    (`PositionCovariance` with their `PositionFrame`), `hasCovariance`, `copyFrom`, `reset`.
  - [x] Task 2.3. Add `MeasurementStatus.REJECTED_NO_GEO_REFERENCE` and check the `when` / counter code that reads
    statuses (`app/`, `ExternalMeasurementPipeline.reject`).
  - [x] Task 2.4. Add `createGeoReferenceFromFirstFix: Boolean = false` as the last parameter of
    `ExternalMeasurementSettings`.
  - [x] Task 2.5. Tests: `GlobalPositionTest`, `GlobalPositionStatusTest`, extend `ExternalMeasurementSettingsTest`.

### Group 2 — Conversion, queue and pipeline

Parallelizable: no — Task 4 uses the queue and pipeline hook added by Task 3.

- [x] **Task 3. Queue and process global fixes** _(android)_ — tests in MeasurementQueueTest and ExternalMeasurementPipelineTest (unit-test line coverage: MeasurementQueue 100%, ExternalMeasurementPipeline 98%), no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 3.1. `MeasurementQueue`: `Slot` gets a preallocated `globalFix` and an internal `isGlobal`; `submit` and
    `copyFrom` handle `GlobalPositionFixMeasurement` (kind stays `POSITION_FIX`).
  - [x] Task 3.2. `ExternalMeasurementPipeline`: add `internal fun interface GlobalFixResolver { fun resolve(fix,
    result: PositionFixMeasurement): MapFrame? }` and pass it to `process`. For a global slot that passed the history
    check, resolve into `slot.positionFix`; `null` → `REJECTED_NO_GEO_REFERENCE` (counted in `invalidCount`), no updater
    call; an invalid converted fix → `REJECTED_INVALID`. Otherwise continue exactly as a map fix, and use the returned
    `MapFrame` for this and every later measurement of the same call.
  - [x] Task 3.3. Extend `MeasurementQueueTest` and `ExternalMeasurementPipelineTest` (ordering with map fixes, counters,
    listener status, frame change mid-loop).
- [x] **Task 4. Geo-reference support and processor inputs** _(android)_ — tests in GeoReferenceSupportTest and LocalPoseProcessorGlobalPositionTest (unit-test line coverage: GeoReferenceSupport 98%, LocalPoseProcessor 98%), no new Lint issues (Detekt/Spotless/ktlint not wired). The fixes stored for the coarse alignment are also discarded when the geo-reference is created.
  - [x] Task 4.1. Add `internal class processors/external/GeoReferenceSupport.kt`: caches one `GeodeticMapConverter` per
    `MapFrame`; converts a global fix to a map fix (geodetic or ECEF position; NED or ECEF covariance through
    `rotateCovarianceNedToMap` / `rotateCovarianceEcefToMap`, then `CovarianceChecks.removeRotationResidue`; a
    horizontal-only fix becomes a 2D map fix, converted at the floor height); builds the case 2 `MapFrame` from a fix
    (`ECEFtoNEDPositionConverter` for ECEF input, height 0 when horizontal-only).
  - [x] Task 4.2. `LocalPoseProcessor`: add `enqueue(measurement: GlobalPositionFixMeasurement)`; implement the resolver
    (create and assign `mapFrame` only when it has no geo-reference and the setting is on); require
    `headingAidingSettings` when the setting is on; add `internal var onMapFrameCreated: ((MapFrame) -> Unit)?`.
  - [x] Task 4.3. Add `GeoReferenceSupportTest` and `LocalPoseProcessorGlobalPositionTest` (the three cases, equality
    with a map fix, `externalSettings == null`, the setting check).

### Group 3 — Outputs and estimator

Parallelizable: no — Task 6 forwards what Task 5 adds to the processor.

- [x] **Task 5. Global outputs of the processor** _(android)_ — implemented in LocalPoseProcessor, tests in LocalPoseProcessorGlobalPositionTest (98% unit-test line, 88% branch coverage of LocalPoseProcessor), no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 5.1. `LocalPoseProcessor.getGlobalPosition(result: GlobalPosition): GlobalPositionStatus`: `NOT_AVAILABLE`
    before the first sample, `NO_GEO_REFERENCE`, `NOT_ALIGNED` (heading aiding `UNALIGNED`), else map position → ECEF →
    geodetic; with a filter, position block → map (`rotateCovarianceNedToMap` with `mapAlignment`) →
    `covarianceNed` (`converter.rotateCovarianceMapToNed`) and `covarianceEcef` (`rotateCovarianceMapToEcef`).
  - [x] Task 5.2. `getGlobalPositionAt(timestampNs, result)`: same, on the history state, with the statuses of
    `getMapPositionAt` and the current covariance. The result is written only when `AVAILABLE`.
  - [x] Task 5.3. Extend `LocalPoseProcessorGlobalPositionTest`: every status; agreement with `getMapPosition` /
    `getMapPositionAt` under 1 mm and covariance to 1e-9 relative.
- [x] **Task 6. Estimator API** _(android)_ — implemented in LocalPoseEstimator, tests in LocalPoseEstimatorGlobalPositionTest (99.8% unit-test line, 94% branch coverage of LocalPoseEstimator), no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 6.1. `LocalPoseEstimator`: `submitGeodeticPositionFix(timestampNs, latitudeRadians, longitudeRadians,
    covariance, heightMeters = NaN, sourceId = 0, covarianceAxes = NED)`, `submitEcefPositionFix(timestampNs, x, y, z,
    covariance, sourceId = 0, horizontalOnly = false, covarianceAxes = ECEF)`,
    `submitPositionFix(GlobalPositionFixMeasurement)`, with a `ThreadLocal` scratch.
  - [x] Task 6.2. `getGlobalPosition` / `getGlobalPositionAt` under `lock`.
  - [x] Task 6.3. `mapFrame` returns the created frame (backing property updated through `onMapFrameCreated`, so that a
    processor rebuild and `start` keep it); KDoc says how to read and keep the geo-reference.
  - [x] Task 6.4. Add `LocalPoseEstimatorGlobalPositionTest` (forwarding, any-thread submit, frame read back and kept
    after `calibration` and restart).

### Group 4 — Acceptance scenarios

Parallelizable: yes

- [x] **Task 7. Simulation scenarios** _(android)_ — implemented in simulation/scenarios/GlobalPositionFixScenariosTest (7 tests pass, no @Ignore, figures in its class KDoc); test-only, no production change; full :lib suite passes, Lint 0 issues.
  - [x] Task 7.1. Add `simulation/scenarios/GlobalPositionFixScenariosTest` (`WalkingWifiScenario.standard`, seeds 1 to
    10, 50 / 200 / 500 Hz, true attitude, geo-referenced map at latitude 45): map against geodetic and ECEF fixes, 3D
    and horizontal-only, NED and ECEF covariance axes, position difference under 1 mm.
  - [x] Task 7.2. Same runs: current and 1 s old global position converted back with `GeodeticMapConverter` (position
    under 1 mm, covariance 1e-9 relative).
  - [x] Task 7.3. Case 2 with `useMagneticHeading` and without it; case 3 compared with a run without global fixes
    (identical state).
  - [x] Task 7.4. Record the measured maxima for the docs. A criterion that cannot be met is recorded as an `@Ignore`d
    test asserting it and reported, not weakened.
- [x] **Task 8. No-allocation test** _(android)_ — implemented in LocalPoseProcessorGlobalPositionTest.kt (4 tests, 0 bytes; executed without the coverage agent, skipped with it); test-only; full :lib suite passes, Lint 0 issues.
  - [x] Task 8.1. In `LocalPoseProcessorGlobalPositionTest` or a new test, with `AllocationTestSupport`: 0 bytes per
    submitted and processed geodetic and ECEF fix, and per `getGlobalPosition` / `getGlobalPositionAt`, after the first
    call.

### Group 5 — Documentation and verification

Parallelizable: no — the docs need the figures of Task 7, and Task 10 checks everything.

- [x] **Task 9. Documentation** — documentation only (no tests or coverage); `:lib:compileDebugKotlin`, `:lib:dokkaGenerate`, Antora build and Mermaid validation pass.
  - [x] Task 9.1. New section "Global inputs and outputs (#114)" in `external-measurements.adoc`: the three cases, data
    flow (Mermaid), equations, statuses, settings, measured figures, limits, example.
  - [x] Task 9.2. KDoc of the processor and estimator class documentation; "Known state" of `CLAUDE.md`.
- [x] **Task 10. Verification** — compile, 9456 lib unit tests (0 failures, 75 skipped) and Lint (0 issues) pass; version catalog unchanged.
  - [x] Task 10.1. Through `iru-gate-runner`, with JDK 21: `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`,
    `./gradlew :lib:testDebugUnitTest`, `./gradlew :lib:lintDebug`.
  - [x] Task 10.2. Check that `gradle/libs.versions.toml` is unchanged.
