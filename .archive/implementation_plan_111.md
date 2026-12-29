# Implementation plan: convert between geodetic, ECEF and map coordinates

## Task summary

Add public, pure and allocation-free code that converts positions, 3x3 position covariances and velocities between
geodetic coordinates, ECEF, true-north NED at the map origin and the map frame of a geo-referenced `MapFrame`, and make
`LocalPoseProcessor` use it instead of its private copy. Parent epic: #88. Behaviour of the processor and of the
estimator does not change (that is #114).

Source: GitHub issue #111
Base branch: develop
Upstream prerequisite: albertoirurueta/irurueta-navigation#37, closed on 29 December 2026 (pull request 49, commit `cacec300` on `develop`). It is published as `1.9.0-SNAPSHOT` in the Central Portal snapshots repository; `1.9.0` is not released (latest release `1.8.3`).

Decision (user): the issue asks both for no allocation per call and for no geodetic formula in this library, but every
geodetic ↔ ECEF converter of `irurueta-navigation` 1.8.3 creates matrices on each call. **The conversions were added to
`irurueta-navigation` first** (done, see below). No formula is written here.

### What upstream now offers (`com.irurueta.navigation.frames.converters`, read from `origin/develop`)

- `NEDtoECEFPositionConverter.convertNEDtoECEF(latitude, longitude, height, destination: ECEFPosition)` and the
  overload taking a `NEDPosition`: radians and meters, WGS84, Groves (2.105) and (2.112), no object created.
- `ECEFtoNEDPositionConverter.convertECEFtoNED(x, y, z, destination: NEDPosition)` and the overload taking an
  `ECEFPosition`: Groves (2.113) and (C.29) to (C.38), no object created. On the polar axis the latitude is ±π/2, the
  height is along the axis and the longitude is `atan2(y, x)` (finite). Within about 1 m of the axis the horizontal
  error can reach about 15 cm; within about 43 km of the centre of the Earth the result can be NaN.
- Both also have instance methods `convert(...)` with the same arguments.
- `NEDtoECEFPositionVelocityConverter`, `ECEFtoNEDPositionVelocityConverter` and the frame converters no longer
  allocate and give the same position results.
- Unchanged: `CoordinateTransformation.nedToEcefMatrix(lat, lon, result)` still calls `Matrix.transpose()`.
- Also in `1.9.0-SNAPSHOT`, unrelated to this issue: `irurueta-geometry` 1.7.0-SNAPSHOT and `irurueta-numerical`
  1.9.0-SNAPSHOT as dependencies, a changed meaning of the confidence of `Accuracy2D` / `Accuracy3D`, and a refactor
  of the robust lateration solvers (76 main files differ from 1.8.3).

Decision (user, 29 December 2026): depend on `irurueta-navigation` `1.9.0-SNAPSHOT` now; change to `1.9.0` when it is released.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Converting a point from geodetic or ECEF coordinates to the map frame and back gives the same point to under 1 mm, for points within 1 km of the origin, at latitudes of 0, 45 and 80 degrees and for map x axes pointing north, east and at 30 degrees." | Task 2.6 |
| 2 | "A covariance converted to another frame and back equals the original to 1e-9 relative and stays symmetric; a velocity vector converted and back equals the original to 1e-12 m/s and keeps its norm." | Task 2.4, Task 2.6 |
| 3 | "A unit test compares geodetic to ECEF results with closed-form values that do not come from the library: ..." (equator, pole, 100 m north and east of an equatorial origin) | Task 2.6 |
| 4 | "A geo-reference built from one global position maps that position to (0, 0) and a point 10 m to the east to (10, 0) within 1 mm." | Task 2.1, Task 2.6 |
| 5 | "A test checks the exception for a map without geo-reference." | Task 2.2, Task 2.6 |
| 6 | "The existing tests of `getNedFrame` and `getEcefFrame` pass without changes to their expected values." | Task 3 |
| 7 | "A test shows that no object is allocated per conversion call." | Task 2.7 |
| 8 | "The Antora page has the table of the tangent-plane error against distance." | Task 4 |
| 9 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 1, Task 5 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial`.

- `processors/external/MapGeoReference.kt`: latitude, longitude, ellipsoidal height and bearing of the map x axis;
  `trueNorthAlignment(result)` gives the `MapAlignment` of true-north NED at the map origin.
- `processors/external/MapFrame.kt`: allocation-free `mapToLocalNed`, `localNedToMap`, vector, velocity and
  covariance rotations. `floorHeightMeters` is above `geoReference.heightMeters`.
- `processors/pose/LocalPoseProcessor.kt`: private class `GeoReferencedOrigin` (about line 5257) caches the ECEF
  origin and `C_n^e` once per map frame; `getGeoReferencedEcefFrame` (about line 4957) uses them for position,
  velocity and attitude. The upstream converter is only called when the map frame changes.
- `LocationExtensions.kt` is not touched.
- Tests: `MapFrameTest`, `MapGeoReferenceTest`, `LocalPoseProcessorHeadingAidingTest` (`geoReferencedFrame*`);
  `processors/external/AllocationTestSupport.kt` has `minAllocatedBytes`.
- Upstream: see "What upstream now offers". `CoordinateTransformation.ecefToNedMatrix(lat, lon, result)` does not
  allocate; `nedToEcefMatrix(lat, lon, result)` does (`Matrix.transpose`), so it is for construction only.
- Docs: `docs/modules/ROOT/pages/external-measurements.adoc` ("The map frame") and
  `pose-estimators.adoc` (anchor `geo-referenced`).

## Implementation steps

### Group 1 — Upstream version. Parallelizable: yes

- [x] Task 1. Use the `irurueta-navigation` version that has the position converters _(android)_ — `gradle/libs.versions.toml` (`1.9.0-SNAPSHOT`), class KDoc of `PositionCovariance.kt` and `uncertainty.adoc` (upstream `setConfidence` is now chi-square); no test added or changed and none broken by the version change (`:lib:testDebugUnitTest`: 9315 tests, 0 failures, 69 skipped); `PositionCovariance` 100% unit-test line coverage (95.65% branch); `:lib:lintDebug` 0 issues (Detekt/Spotless/ktlint not wired); license header and KDoc compliant, `dokkaGenerate` passes.
  - Note (Task 1.2): the description is confirmed except one point: the frame converters (`ECEFtoNEDFrameConverter`, `NEDtoECEFFrameConverter`) still allocate (a `NEDPosition`, matrices and a `CoordinateTransformation` per call); only the position and position-velocity converters are allocation-free. Do not use the frame converters on a per-sample path.
  - Note (Task 1.3): `:app:testDebugUnitTest` has 395 of 760 Robolectric tests failing on this machine (`Typeface` initialisation, `NullPointerException` on `family`); the same 395 fail with 1.8.3, so it is not caused by this change and was not fixed.
  - [x] Task 1.1. Set `iruruetaNavigation` in `gradle/libs.versions.toml` to `1.9.0-SNAPSHOT` (a version change, no new
    dependency; the snapshots repository is already declared in `settings.gradle.kts` for `irurueta-algebra`). Change
    it to `1.9.0` when that is released.
  - [x] Task 1.2. Read the sources of the resolved artifact and confirm they match the description above (units,
    argument order, pole behaviour, no object created).
  - [x] Task 1.3. Check the resolved versions (`./gradlew :lib:dependencies`): `irurueta-navigation-inertial` 1.12.1 and
    `irurueta-navigation-inertial-extra` 1.9.1 were built against 1.8.3, and geometry and numerical snapshots come
    with 1.9.0-SNAPSHOT. Compile and run the whole unit suite; report any test that breaks because of the changed
    `Accuracy2D` / `Accuracy3D` confidence or another upstream change, and fix only what this version change breaks.

### Group 2 — Converter. Parallelizable: yes

- [x] Task 2. Add `GeodeticMapConverter` _(android)_ — implemented (`processors/external/GeodeticMapConverter.kt`, `MapGeoReference.eastNorth`), tests in `GeodeticMapConverterTest` (27, the allocation test skipped under JaCoCo and passing with 0 bytes without the agent) and `MapGeoReferenceTest` (5 added); unit-test line coverage 100% (`GeodeticMapConverter`, branches 100%) and 90% (`MapGeoReference.kt`, branches 100%); no new Lint issues (Detekt, Spotless and ktlint are not wired); headers compliant; KDoc complete, `lib/module.md` extended, `dokkaGenerate` passes; `:lib:testDebugUnitTest` 9,347 run, 0 failures. `:app:testDebugUnitTest` fails in 395 Robolectric UI tests on this machine (`Typeface` system font map, "family is null"), also on an unmodified checkout of HEAD, so not caused by this group.
  - [x] Task 2.1. In `MapGeoReference`, add factories that build a geo-reference from one global position with the x axis
    east and y north (`northAngleRad = π/2`, for a `MapFrame` with `yDown = false`): `eastNorth(latitudeRadians,
    longitudeRadians, heightMeters)` and an overload taking a `NEDPosition`. `fromDegrees(lat, lon, h, 90.0)` covers degrees.
  - [x] Task 2.2. New `processors/external/GeodeticMapConverter.kt`, no Android types:
    `class GeodeticMapConverter(val mapFrame: MapFrame)`; `IllegalArgumentException` when `mapFrame.geoReference` is
    `null`. At construction: true-north alignment, ECEF position of the map origin at floor level
    (`heightMeters + floorHeightMeters`) and `C_n^e` there. No settings.
  - [x] Task 2.3. Positions, through `NEDtoECEFPositionConverter.convertNEDtoECEF` and
    `ECEFtoNEDPositionConverter.convertECEFtoNED` (no formula here), results into a `DoubleArray` `[x, y, height]`, a `NEDPosition` or an `ECEFPosition`:
    `geodeticToEcef`, `ecefToGeodetic`, `geodeticToMap`, `mapToGeodetic`, `ecefToMap`, `mapToEcef`. Inputs as
    primitives in radians, as `NEDPosition` / `ECEFPosition`, and geodetic also in degrees
    (`geodeticDegreesToMap`, `geodeticDegreesToEcef`; kept as separate names, not a unit flag).
  - [x] Task 2.4. Vectors and covariances, both directions between map, true-north NED at the origin and ECEF:
    `mapToNedVelocity`, `nedToMapVelocity`, `mapToEcefVelocity`, `ecefToMapVelocity`, `nedToEcefVelocity`,
    `ecefToNedVelocity` and the matching `rotateCovariance*`. Map ↔ NED delegates to `MapFrame` with the true-north
    alignment; NED ↔ ECEF is `C Σ Cᵀ` with cached elements and scratch arrays, result symmetrised, input and result may
    be the same matrix, `IllegalArgumentException` when not 3x3. Velocities also accept `NEDVelocity` / `ECEFVelocity`.
  - [x] Task 2.5. KDoc of every member: frames, units, equations of the rotations, that NED and the covariances refer to
    the tangent plane at the origin, the error table of Task 4.1, and that an instance is not thread safe.
  - [x] Task 2.6. `GeodeticMapConverterTest`: round trips (criterion 1, latitudes 0 / 45 / 80, bearings 0 / 90 / 30,
    `yDown` both); covariance and velocity round trips through every pair; closed forms (equator `(6378137, 0, 0)`,
    pole `(0, 0, 6356752.314)` to 1 mm, pole back to geodetic finite; 100 m north and east of an equatorial origin with
    `Δlat = 100 / (a(1 − e²))` and `Δlon = 100 / a` written in the test); `eastNorth` cases (criterion 4); the exception.
  - [x] Task 2.7. Allocation test with `minAllocatedBytes` over every conversion method, expecting 0 (skipped under the
    JaCoCo agent as the existing allocation tests are).

### Group 3 — Processor. Parallelizable: no — depends on Task 2

- [x] Task 3. Replace the private geodetic code of `LocalPoseProcessor` _(android)_ — implemented (`processors/pose/LocalPoseProcessor.kt`; `GeodeticMapConverter` unchanged), 2 tests added to `LocalPoseProcessorHeadingAidingTest` (bit-exact comparison with a converter, allocation); no expected value edited. Validated: the classes of Task 3.2 pass (267 tests, 0 failures) and the full `:lib` unit suite passes (9,349 tests); unit-test line coverage `LocalPoseProcessor` 97.99 % (branch 88.59 %), `GeoReferencedOrigin` 100 %, `GeodeticMapConverter` 100 %; no new Lint issue (Detekt, Spotless and ktlint are not wired); license headers compliant; KDoc complete, `dokkaGenerate` passes. Notes: `GeoReferencedOrigin` also keeps one `point` scratch array; a change of `mapFrame` now allocates one new origin; the new allocation test is skipped under the JaCoCo agent and passes (0 bytes) without it.
  - [x] Task 3.1. `GeoReferencedOrigin` holds a `GeodeticMapConverter` created when the map frame changes, plus only the
    attitude scratch values (`twist`, `attitude`, `nedToEcefRotation` from the converter as an `internal` value).
    `getGeoReferencedEcefFrame` uses `mapToEcef` and `mapToEcefVelocity`. Keep the order of the arithmetic so results
    are unchanged; update the KDoc of `getEcefFrame`.
  - [x] Task 3.2. Run `LocalPoseProcessorHeadingAidingTest`, `LocalPoseProcessorTest`, `LocalPoseEstimator*Test` and
    `PoseScenariosTest` through the `iru-gate-runner` agent with `iru-android-test`; expected values are not edited.
    Add one case that `getEcefFrame` allocates nothing once the converter exists.

### Group 4 — Documentation. Parallelizable: no — reports the figures of Task 2

- [x] Task 4. Document the conversions and the tangent-plane error — 2 tests added to `GeodeticMapConverterTest` (29 tests, 0 failures, the allocation test skipped under JaCoCo), class KDoc table of `GeodeticMapConverter.kt` replaced by the measured values, section "Geodetic, ECEF and map coordinates" in `external-measurements.adoc`, links in `pose-estimators.adoc` and `reference.adoc` (new `processors.external` row), entry in `whats-new.adoc`, bullet in `CLAUDE.md`; `GeodeticMapConverter` unit-test coverage 100 % line and branch; Lint 0 issues (Detekt, Spotless and ktlint not wired); license headers compliant; `dokkaGenerate` passes; Antora build without warnings, 31 Mermaid diagrams valid; no `nav.adoc` page added (one section of about 170 lines).
  - Note (Task 4.1): measured with the converter (WGS84), floor point to the north, at 10 m / 100 m / 500 m / 1 km / 5 km / 10 km: 0.0079 mm / 0.789 mm / 1.97 cm / 7.89 cm / 1.97 m / 7.89 m at latitude 0, 0.0079 mm / 0.785 mm / 1.96 cm / 7.85 cm / 1.96 m / 7.85 m at 45 and 0.0078 mm / 0.782 mm / 1.95 cm / 7.82 cm / 1.95 m / 7.82 m at 80 (a point to the east is up to 0.7 % lower); north at a point to the east is turned by 0 at latitude 0, 0.0000897 / 0.000897 / 0.00448 / 0.00897 / 0.0448 / 0.0897 degrees at 45 and 0.000508 / 0.00508 / 0.0254 / 0.0508 / 0.254 / 0.508 degrees at 80. Both within 1 % of `d² / 2R` and `d tan φ / R` (R = 6371 km). The earlier KDoc table (from the formulas) differed in the last digit (for example 0.026 and 0.26 degrees at 80 for 500 m and 5 km) and was corrected. The test asserts each quoted value within one unit of its last digit.
  - [x] Task 4.1. A test in `GeodeticMapConverterTest` that computes, at 10 m, 100 m, 500 m, 1 km, 5 km and 10 km from
    the origin and at latitudes 0 / 45 / 80: the height above the ellipsoid of a floor point (about `d² / 2R`) and the
    angle between map north at the origin and true north at the point (about `d tan φ / R`). Assert the values the docs quote.
  - [x] Task 4.2. Section in `external-measurements.adoc` (data flow, equations, the table, assumptions, limits, example),
    links from `pose-estimators.adoc` and `reference.adoc`, a line in `whats-new.adoc`; add a page to `nav.adoc` only if the section becomes too long.
  - [x] Task 4.3. Add a bullet to "Known state" of `CLAUDE.md` with the measured figures and limits.

### Group 5 — Verification. Parallelizable: no — checks everything above

- [x] Task 5. Full verification _(android)_ — no code written; `:lib:testDebugUnitTest` 9351 tests, 0 failures, 0 errors, 71 skipped; `:lib:lintDebug` 0 errors, 0 warnings (both BUILD SUCCESSFUL on JDK 21, tasks UP-TO-DATE against the current working tree, reports of 29 Dec 2026 15:51 / 15:52).
  - [x] Task 5.1. `./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` through `iru-gate-runner` (JDK 21).
  - [x] Task 5.2. Confirm `gradle/libs.versions.toml` differs from `develop` only in the `irurueta-navigation` version. — one line changed: `iruruetaNavigation` 1.8.3 to 1.9.0-SNAPSHOT; no dependency added.
