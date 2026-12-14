# Implementation plan: map-frame alignment and an observable heading for aided 6DoF

## Task summary

Issue #58 (part of the Wi-Fi fusion epic #55) asks the 6DoF pipeline (`LocalPoseProcessor` / `LocalPoseEstimator`) to
find, and keep tracking, the transform between its start frame and the floor-plan map frame (a translation and a yaw),
and to make the heading observable from absolute position measurements while walking. Today heading is a Schmidt-Kalman
*consider* state of `PoseErrorStateKalmanFilter` (zero gain row) and `MapAlignment` is only an input set by the caller.
Zero-velocity updates must keep never changing the heading.

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #58
Base branch: develop

Decisions made on the user's behalf (visible here so they can be challenged at review):

- **Absolute update scope (confirmed by the user).** #59 (absolute position updates from Wi-Fi fixes) is open and is not
  a dependency, but heading cannot become observable without an absolute position update. This issue adds the
  **minimal** one: a position update of the filter (2 or 3 components, full `R`, heading gain active) driven by the
  position fixes of the #57 pipeline. #59 later adds gating and outlier rejection, the covariance policy and the Wi-Fi
  wiring on top. No range update (#60) and no floor constraint (#61) here: ranges are ignored by the built-in updater.
- **No new yaw-offset field: the closed loop already exists.** `LocalPoseProcessor` already keeps
  `attitudeCorrection` (`q = q_c ⊗ q_inj`, `rotateAttitudeCorrection`), which is exactly "a yaw offset applied to the
  injected attitude, not to the attitude source". Its down component is never used today because `feedBack` receives a
  heading error that is always zero and `removeAttitudeDrift` passes `0.0` about down. The feedback task therefore only
  lets the down component through; nothing else is added. It needs the filter (`filterSettings != null`).
- **One heading error, two places.** A constant error of `MapAlignment.yawRad` and a constant heading error of the
  injected attitude rotate the trajectory in the same way, so they are one quantity for the filter. `MapAlignment`
  (x, y, yaw) is written **once** by the coarse initialisation and then stays fixed; its remaining error (yaw and
  translation) is moved into the covariance of the filter (heading and position states, correlated through the lever
  arm), and from then on the filter heading state (`HEADING_INDEX`) holds residual alignment error plus the heading
  drift of the attitude source, corrected through `attitudeCorrection`. Frame chain: body → injected attitude →
  `q_c` (tilt and, now, heading correction) → local NED of the start → `MapAlignment` → map.
- **Coarse initialisation and its trigger.** A closed-form weighted 2-D rigid fit (rotation + translation) between the
  inertial horizontal positions at the fix times and the fixes, over a small sliding buffer. It handles any initial yaw
  (±180°). It triggers when the walked distance is at least `initDistanceMeters` (default 8 m, the issue's 5 to 10 m)
  **and** the predicted yaw standard deviation `σ_fix / sqrt(Σ|a_k − ā|²)` is below `maxInitialYawStandardDeviationRad`
  (default 0.5 rad). The second condition is needed because a distance alone says nothing about the accuracy: with
  σ = 4 m fixes every 3 s, 8 m of walking gives about 30° to 40°. The small-angle filter tolerates that because the
  linearisation error (`(1 − cos ε)·lever`, about 1 m at 25° and 10 m) is below the fix noise; this is to be confirmed
  by Task 9.
- **Expected accuracy (to be confirmed by simulation, as the issue says).** In `WalkingWifiScenario.standard` the fixes
  of the first 30 s have `Σ|a_k − ā|² ≈ 550 m²`, so the information bound of the yaw with σ = 4 m per axis is about
  `4 / sqrt(550) ≈ 0.17 rad ≈ 10°` (1σ) for *any* estimator with a perfect inertial track. The issue's "within 5° after
  30 s" is therefore not expected to be met with position fixes alone. Task 9 measures it, asserts consistency with the
  reported standard deviation and with the bound, and records the figures (30 s and 60 s) in the docs; the 5° figure is
  reported as met or not met, never forced.
- **Multiple hypotheses (Groves 3.4.5, 14.4.4).** Evaluated only if the simple initialisation fails the decision rule of
  Task 9.5, and then as a test-only evaluation (a bank of processors with alignment yaws every 30°, selected by
  accumulated normalised innovation). A production filter bank is a follow-up issue, not part of this plan.
- **Opt-in, zero cost when off.** `HeadingAidingSettings` is an optional argument (default `null` = today's behaviour,
  bit-identical) of `LocalPoseProcessor` and `LocalPoseEstimator`, next to `externalSettings`; no constructor overloads
  (`CLAUDE.md` "API design"). It requires `externalSettings` and `filterSettings`.
- **Heading is corrected only by absolute updates.** `updateZeroVelocity` and `updateZeroPositionDisplacement` keep the
  zero heading gain row and stay bit-identical; the new position update takes `applyHeadingGain`, true only while the
  aiding state is `ALIGNED`.
- **Gyroscope bias about the vertical.** With heading observable, the vertical component of `b_g` is the heading drift
  rate of the injected attitude. It is applied (the `0.0` of `removeAttitudeDrift`) only behind
  `HeadingAidingSettings.estimateHeadingDrift` (default decided by Task 9.3) and only while `ALIGNED`.
- **Loss of aiding.** After `aidingTimeoutSeconds` (default 30 s) without an accepted fix the state is `LOST`: the
  heading gain row is zero again and the drift about down is no longer removed; the heading variance grows through the
  existing propagation (gyroscope noise and the bias coupling). The next accepted fix returns to `ALIGNED`.
- **NED/ECEF output.** With `MapFrame.geoReference` and state `ALIGNED` (or `LOST`), `getNedFrame` / `getEcefFrame` are
  computed from the map position and heading through the geo-reference, also when `useMagnetometer = false` (#50).
- **Published pose.** The start-frame pose used for rendering keeps `inverseHeading` of the first sample, so a heading
  correction rotates the published pose by the same small angle. Documented; smoothing it is out of scope.
- **Defaults are unvalidated orders of magnitude**, documented as such. Nothing is measured on a device.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "In the walking scenario with fixes of σ = 4 m every 3 s, the map yaw converges from any initial offset to within 5° after 30 s of walking with turns (to be confirmed by simulation; record the figure in the docs)." | Task 1, Task 4, Task 5, Task 6, Task 9, Task 11 |
| 2 | "At rest with only zero-velocity updates the heading behaves exactly as today (existing scenarios pass unchanged)." | Task 4, Task 6, Task 8 |
| 3 | derived: the map transform (translation and yaw) is a state of the processor and the published map-frame position, velocity and heading go through it. | Task 6, Task 7 |
| 4 | derived: heading is corrected by absolute updates only, `P` stays consistent with the applied gain (Joseph form), and zero-velocity / zero-displacement updates never change heading (tested). | Task 4, Task 8, Task 9 |
| 5 | derived: heading corrections are closed loop in the correction applied to the injected attitude; the attitude source is not changed; the frame chain is documented. | Task 6, Task 11 |
| 6 | derived: the gyroscope bias about the vertical is decided from simulation and documented for each attitude source. | Task 6, Task 9, Task 11 |
| 7 | derived: after `aidingTimeoutSeconds` without absolute measurements heading returns to consider-state behaviour and its variance grows. | Task 6, Task 9 |
| 8 | derived: with a geo-referenced map, `getNedFrame` / `getEcefFrame` are valid without the magnetometer. | Task 7, Task 9 |
| 9 | derived: initial yaw offsets of 0°, 90°, 179° and −135°, attitude source with and without heading drift, tested with the #56 fixture, with a stated bound. | Task 3, Task 9, Task 10 |
| 10 | derived: KDoc and the pages `pose-error-state-filter.adoc` and `pose-estimators.adoc` document observability, initialisation, consider versus corrected state and limits. | Task 11 |

## Current code state

Project type `android-library` (`lib/` + sample `app/`), Gradle Kotlin DSL, key `android` for every code task. No UI work.

- `main/processors/pose/PoseErrorStateKalmanFilter.kt` (1037 lines). 15 error states (`δψ` 0..2, `δv` 3..5, `δp` 6..8,
  `b_a` 9..11, `b_g` 12..14), error = estimate − truth, `HEADING_INDEX = 2`. Private `update(offset, noiseSd)` (line 824):
  `H = −I` on one 3-element block, `R = σ² I`, closed-form 3×3 inverse (`invertInnovationCovariance`), zeroes the gain row
  of `HEADING_INDEX` (line 842), calls `augmentation?.update(offset, covariance, gain, inverse, r, innovation, …)` with a
  **scalar** `r` (`FilterAugmentation.update`, line 381, uses `r K_a K_aᵀ`), then the Joseph form. `buildTransition` has
  `F(v, ψ) = −[(C f)∧]` and `F(ψ, b_g) = C`, so the heading error is already coupled to velocity, position and the
  vertical gyroscope bias in `P`; only the gain is withheld. `reset()` rebuilds a diagonal `P`
  (`DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION = 0.05` rad).
- `main/processors/pose/LocalPoseProcessor.kt` (2486 lines). `processSample` (line 1615): `readSample` →
  `removeAttitudeDrift` (line 1882, passes `0.0` about down) → `computeAcceleration` (line 1825,
  `nedAttitude = attitudeCorrection ⊗ injectedAttitude` when there is a filter) → integration of `vn/ve/vd`, `dn/de/dd` →
  `propagateCovariance` → `applyZeroUpdates` (line 2133, `feedBack` line 2267 already applies `−errors[HEADING_INDEX]` to
  `attitudeCorrection` and shifts the history) → `updatePose` (line 2377, `inverseHeading` fixed at the first sample) →
  `recordAndProcessExternal` (line 2349). `processPendingMeasurements` (line 1124) passes `mapFrame`, `mapAlignment`,
  `externalMeasurementUpdater` and `externalStateSource` to the pipeline. `getMapPosition/Velocity/Heading` (lines
  1057 to 1089) go through `mapAlignment`. `getEcefFrame` (line 1254) needs `initialLocation` and assumes the local NED is
  geodetic. `reset()` at line 1541, `adoptExternalMeasurements` at line 1595.
- `main/processors/external/` (#57). `ExternalMeasurementPipeline.applyMeasurement`: position-fix innovation
  `δz = mapToLocalNed(fix) − p̂(t_m)` (2 components for a 2D fix), fix covariance rotated to NED, then
  `updater.update(innovation, measurement, state, transform)`; after an applied update it shifts the history by the
  change of the nominal position and velocity. `MapFrame.mapToLocalNed`: `n = dx·c + dy'·s`, `e = dx·s − dy'·c` with
  `dy' = ySign·(y − a.y)`, `c, s` of `MapAlignment.yawRad`; inverse `x = a.x + n·c + e·s`, `y = a.y + ySign·(n·s − e·c)`.
  `MapGeoReference.trueNorthYawRad` is the alignment yaw when the local NED is true north. `MapAlignment` is mutable.
- `main/estimators/pose/LocalPoseEstimator.kt` (1864 lines). Lock + delegation; `externalUpdaterForwarder` (line 712) is
  always installed in the processor and forwards to the user updater or returns `false`; `mapAlignment` getter returns
  a copy; `getNedFrame` / `getEcefFrame` (lines 1199, 1219) return `false` with `useMagnetometer = false`.
- Fixture (#56): `test/simulation/scenarios/WalkingWifiScenario.kt` (`standard`: start (2, 2) heading east, 14 m, left,
  7 m, left, 6 m, stop 5 s, …; 1.4 m/s; `syntheticFixes` with σ = 4 m per horizontal axis every 3 s, latency 0.5 s),
  `ScenarioSupport.kt`, `ExternalMeasurementLatencyScenariosTest.kt` (how fixes are fed to a processor),
  `ImuErrorModel.TYPICAL_PHONE`, `Metrics`. Regression: `PoseScenariosTest`, `PoseDriftScenariosTest`,
  `NoMagnetometerScenariosTest`, `DistanceScenariosTest`, `UncertaintyScenariosTest`, `KnownBugScenariosTest`.
- Docs: `docs/modules/ROOT/pages/{pose-error-state-filter,pose-estimators,external-measurements,uncertainty,
  performance-and-limits,simulation-tests,whats-new}.adoc`, `CHANGELOG.md`, "Known state" of `CLAUDE.md`.
- Precedents in `.archive/`: `implementation_plan_57.md` (pipeline, settings as optional argument, no allocation),
  `implementation_plan_53.md` (augmentation, `@Ignore`d known limits), `implementation_plan_17.md` (the filter, why the
  heading is a consider state), `implementation_plan_50.md` (no magnetometer), `implementation_plan_56.md` (fixture).
- Conventions (`CLAUDE.md`): default arguments and setters instead of constructor overloads, no allocation per sample
  or per measurement, member ordering, mocks released in `@AfterClass`, complete KDoc plus Antora page in the same
  change, read the irurueta sources at the version of `gradle/libs.versions.toml` before using them (frame conversions
  `NEDtoECEFPositionVelocityConverter` and similar for Task 7).

### Design sketch (for the KDoc and the tests)

```
fix (map, covariance, t_m) ─► pipeline ─► built-in updater (position fixes only)
UNALIGNED: initializer.add(t_m, fix.x, fix.y, σ, p̂_n(t_m), p̂_e(t_m))      // historic NED state, raw fix
   fit over the buffer (centred, weights w = 1/σ²,  y' = ySign·y):
      C = Σw(ñ x̃ − ẽ ỹ') ,  S = Σw(ẽ x̃ + ñ ỹ') ,  yaw = atan2(S, C)
      a.x = x̄ − (c n̄ + s ē) ,  a.y = ȳ − ySign (s n̄ − c ē)
      σ_yaw² = 1 / Σw(ñ² + ẽ²) ,  σ_t² = 1 / Σw   (per axis, at the centroid)
   when distance ≥ initDistance and σ_yaw ≤ maxInitialYawStandardDeviation:
      mapAlignment ← (a.x, a.y, yaw) ; filter.addAlignmentUncertainty(σ_yaw, lever = p̂ − p̄, v̂, σ_t) ; ALIGNED
ALIGNED:  x̂ = filter.updatePosition(δz, size, R_ned, applyHeadingGain = true) ; feedBack(x̂)
          // feedBack rotates attitudeCorrection about down by −x̂[HEADING_INDEX]
LOST (no accepted fix for aidingTimeoutSeconds): updatePosition(…, applyHeadingGain = false)
```

`addAlignmentUncertainty` adds to `P` the rank-one term `σ_yaw² j jᵀ` with `j[HEADING_INDEX] = 1`,
`j[δp] = ẑ × (p̂ − p̄)` and `j[δv] = ẑ × v̂` (signs fixed by the error convention and verified numerically in Task 5),
plus `σ_t²` on the two horizontal position variances: a yaw error rotates the estimated track about the centroid of
the fit, so position, velocity and heading errors are fully correlated through the lever arm.

## Implementation steps

### Group 1 — independent new classes and fixture helpers. Parallelizable: yes

New files only, each with its own test file.

- [x] Task 1. `MapYawInitializer` _(android)_ — `MapYawInitializer.kt` (with `MapYawFit`), tests in `MapYawInitializerTest` (13 tests; 100% unit-test line and branch coverage), no new Lint issues (Detekt/Spotless/ktlint not wired). `add` takes the weight `1/σ²`, not `σ`; the noise test draws its 500 seeds from a master generator (consecutive `java.util.Random` seeds are correlated).
  - [x] Task 1.1. Create `main/processors/external/MapYawInitializer.kt` (internal, pure): preallocated ring buffer of
    `capacity` entries `(timestampNs, mapX, mapY, weight, north, east)`; `add(...)` overwrites the oldest and never
    allocates; `clear()`. `fit(mapFrame, result): Boolean` computes the closed-form weighted rigid fit of the design
    sketch (both axis conventions through the `ySign` of `MapFrame.yDown`), the walked distance (sum of the inertial
    chords between consecutive buffered points) and the standard deviations `σ_yaw`, `σ_t`; returns `false` with fewer
    than 3 points or a degenerate spread (`Σw(ñ² + ẽ²)` below a constant). Reused result class `MapYawFit`
    (`x`, `y`, `yawRad`, `yawStandardDeviation`, `translationStandardDeviation`, `centroidNorth`, `centroidEast`,
    `distanceMeters`, `pointCount`).
  - [x] Task 1.2. `test/processors/external/MapYawInitializerTest.kt`: exact recovery without noise for yaw in
    {0°, 90°, 179°, −135°} and both `yDown` values, checked against `MapFrame.localNedToMap` round trips; with Gaussian
    fix noise the yaw error over 500 seeds has a standard deviation within 15% of the reported `σ_yaw`; fewer than 3
    points and coincident points return `false`; the ring overwrites the oldest; no allocation in `add` / `fit`.
- [x] Task 2. `HeadingAidingSettings` and `HeadingAidingState` _(android)_ — `HeadingAidingSettings.kt`, `HeadingAidingState.kt`, tests in `HeadingAidingSettingsTest` (13 tests; 100% unit-test line and branch coverage), no new Lint issues. Adds the constant `MIN_INIT_BUFFER_CAPACITY = 3`; `lib/module.md` package section extended.
  - [x] Task 2.1. Create `main/processors/external/HeadingAidingSettings.kt`: data class validated in `init` with
    `initDistanceMeters = 8.0`, `maxInitialYawStandardDeviationRad = 0.5`, `initBufferCapacity = 32`,
    `aidingTimeoutSeconds = 30.0`, `estimateHeadingDrift = false`, `useMagneticHeading = false`,
    `magneticHeadingStandardDeviationRad = 0.35`, `alignmentKnown = false`,
    `knownYawStandardDeviationRad = 0.05`, `knownPositionStandardDeviationMeters = 1.0`; companion `DEFAULT_*` constants,
    each documented with what it stands for and as an unvalidated order of magnitude. Create
    `HeadingAidingState.kt`: `enum class HeadingAidingState { UNALIGNED, ALIGNED, LOST }` with KDoc of each state.
  - [x] Task 2.2. `test/processors/external/HeadingAidingSettingsTest.kt`: defaults, validation of every parameter (not
    finite, zero, negative, capacity below 3), `copy`.
- [x] Task 3. Fixture helpers for an unknown start yaw _(android)_ — `test/simulation/HeadingOffsets.kt`, tests in `HeadingOffsetsTest` (11 tests; test fixture, no coverage bar), no new Lint issues. Measured bound of `WalkingWifiScenario.standard` (σ = 4 m): 0.1706 rad at 30 s (11 fixes), 0.1310 rad at 60 s (20 fixes). `yawInformationBound` has a fourth parameter `upToSeconds` (inclusive, default +∞).
  - [x] Task 3.1. Create `test/simulation/HeadingOffsets.kt`: `rotateAboutDown(attitudeNed: Quaternion, yawRad: Double,
    result: Quaternion)` (left product with a rotation about the down axis, so the injected attitude reports a heading
    offset by `yawRad`) and `driftingYaw(startYawRad, driftRadPerSecond, timeSeconds)`; a function
    `yawInformationBound(fixTimes, truePositions, sigma): Double` that returns `σ / sqrt(Σ|a_k − ā|²)` for the fixes up
    to a time (the bound quoted in the Task summary).
  - [x] Task 3.2. `test/simulation/HeadingOffsetsTest.kt`: the rotated attitude has the expected heading and unchanged
    tilt; the bound of `WalkingWifiScenario.standard` at 30 s and 60 s is printed and asserted against the hand value
    (about 0.17 rad at 30 s, tolerance 20%).

### Group 2 — filter. Parallelizable: no — Task 4 and Task 5 edit `PoseErrorStateKalmanFilter.kt` and its test class

- [x] Task 4. Position update with full `R` and an optional heading gain _(android)_ — implemented in `PoseErrorStateKalmanFilter.kt` and `FilterAugmentation.kt`, tests in `PoseErrorStateKalmanFilterTest` (10 new) and `FilterAugmentationTest` (3 new); unit-test line coverage 99.3% (`PoseErrorStateKalmanFilter`) and 100% (`FilterAugmentation`), no new Lint issues (Detekt/Spotless/ktlint not wired), full `testDebugUnitTest` green (8,985 tests), no existing expectation edited.
  - [x] Task 4.1. In `PoseErrorStateKalmanFilter.kt` add
    `fun updatePosition(innovationNed: DoubleArray, size: Int, noiseCovarianceNed: Matrix, applyHeadingGain: Boolean): DoubleArray`:
    `H = −I` on the first `size` (2 or 3) position states, innovation `δz = p_fix − p̂` (the pipeline's sign, the same
    as `updateZeroPositionDisplacement`), `S = P[block] + R` inverted in closed form for 2×2 and 3×3, `K = −P[:, block] S⁻¹`,
    heading gain row zeroed unless `applyHeadingGain`, Joseph form with the full `R` (`K R Kᵀ`), `symmetrise()`. Returns the
    shared `corrections` array. `require` on sizes, finite values and a symmetric positive semi-definite `R` block
    (reuse `processors/external/CovarianceChecks`).
  - [x] Task 4.2. Keep the existing private `update(offset, noiseSd)` untouched for the zero updates (their results must
    stay bit-identical); factor only what can be shared without changing its arithmetic order. Do not add a boolean to
    it.
  - [x] Task 4.3. Augmentation: add to `FilterAugmentation` an `update` variant that takes the measurement size and the
    full `R` (terms `K_a R K_aᵀ` and `K_x R K_aᵀ`), used by `updatePosition`; the scalar variant stays as it is. Read
    `FilterAugmentation.update` (line 381) first and keep its conventions.
  - [x] Task 4.4. Tests in `test/processors/pose/PoseErrorStateKalmanFilterTest.kt` (add; do not reorder the file):
    (a) after `updateZeroVelocity` / `updateZeroPositionDisplacement` the heading element is exactly `0.0` and `P` equals
    the value before this change for a fixed sequence (golden values captured before editing); (b) with `P` propagated
    under a horizontal acceleration, `updatePosition(applyHeadingGain = true)` returns a non-zero heading correction and
    reduces `P[2,2]`, with `false` the heading element is `0.0` and `P[2,2]` does not decrease; (c) a 3-component update
    with `R = σ² I` and `applyHeadingGain = false` equals the generic Kalman update computed with `Matrix` algebra in
    the test; (d) 2-component update leaves the down position variance unchanged apart from correlations and matches
    the matrix reference; (e) `P` symmetric with non-negative diagonal after 1000 random updates; (f) with an
    augmentation the 15 states are identical with and without it; (g) invalid arguments.
- [x] Task 5. Alignment uncertainty in the covariance _(android)_ — implemented in `PoseErrorStateKalmanFilter.kt`, 5 new tests in `PoseErrorStateKalmanFilterTest`; signs verified numerically (`j[ψ_d] = 1`, `j[δp] = (−l_e, l_n)`, `j[δv] = (−v_e, v_n)`); unit-test line coverage 99.3% (new methods fully covered), no new Lint issues, full `testDebugUnitTest` green.
  - [x] Task 5.1. Add `fun addAlignmentUncertainty(yawStandardDeviation: Double, leverNorth: Double, leverEast: Double,
    velocityNorth: Double, velocityEast: Double, translationStandardDeviation: Double)` implementing the rank-one term
    of the design sketch plus the translation variance; no allocation; `augmentation` cross covariances are left as
    they are (documented: marks taken before the alignment do not see it).
  - [x] Task 5.2. Derive the signs of `j` from the error convention (`Ĉ = (I + [δψ∧]) C`, `p̂ = p + δp`): a heading error
    `δψ_d` gives `δp_n = −δψ_d·l_e`, `δp_e = δψ_d·l_n` (and the same with the velocity) — confirm with the numerical
    test below before relying on it, and write the derivation in the KDoc.
  - [x] Task 5.3. Tests: numerical check of the signs (rotate a synthetic track by a small yaw, compare the position
    and velocity errors with `j`); `P` stays symmetric positive semi-definite; after the call a position update at a
    lever of 10 m with a 1 m error perpendicular to the lever returns a heading correction of the expected sign and
    about `−0.1·K` rad; zero standard deviations leave `P` unchanged.
  - [x] Task 5.4. Update the class KDoc: replace "Heading is not corrected" by "Heading: consider state for zero
    updates, corrected by absolute position updates", with the observability argument (Groves 14.3.4, 16.3.1), the
    large-error limit (14.4.4), the new row of the measurement table and the `HEADING_INDEX` KDoc.

### Group 3 — processor and estimator. Parallelizable: no — Task 7 delegates to the API Task 6 introduces

- [x] Task 6. `LocalPoseProcessor` heading aiding _(android)_ — implemented in `LocalPoseProcessor.kt`, tests added in `LocalPoseProcessorHeadingAidingTest` (24 tests, 2 no-allocation tests skip under the JaCoCo agent like the existing one); unit-test line coverage 99.1% / branch 92.3% of `LocalPoseProcessor.kt`, no new Lint issues (Detekt/Spotless/ktlint not wired), full `testDebugUnitTest` green (9,028 tests), no existing expectation edited. Zero updates leave a second-order twist about down (about 2e-8 rad, bounded by tilt²), so the test asserts that bound instead of exact equality.
  - [x] Task 6.1. Constructor argument `val headingAidingSettings: HeadingAidingSettings? = null` (after
    `externalSettings`); `require` that `externalSettings` and `filterSettings` are not null when it is set. Read-only
    properties `headingAidingState` (`UNALIGNED` when off), `mapYawStandardDeviation` (`sqrt(P[2,2])` once aligned,
    `NaN` before), `headingCorrectionRad` (twist of `attitudeCorrection` about down, diagnostic). The initialiser, its
    result and the scratch arrays are allocated once at construction.
  - [x] Task 6.2. Built-in updater: a private `ExternalMeasurementUpdater` used by `processPendingMeasurements` when
    `headingAidingSettings != null` and the configured `externalMeasurementUpdater` does not apply the measurement
    (call the user updater first; if it is `null` or returns `false`, the built-in one runs — this keeps the
    `externalUpdaterForwarder` of the estimator working unchanged). It handles `PositionFixMeasurement` only and
    returns `false` for ranges.
    - `UNALIGNED`: add `(fix.x, fix.y, weight from the mean horizontal variance, state.position north/east)` to the
      initialiser, fit, and when the trigger of the Task summary holds write `mapAlignment` (x, y, yaw; height from a
      3D fix, unchanged for 2D), call `filter.addAlignmentUncertainty(...)` with the lever from the fit centroid to the
      current `(dn, de)`, set `ALIGNED`, record the time. Return `false` (no state change, no history shift).
    - `ALIGNED` / `LOST`: rotate the fix covariance to NED (`mapFrame.rotateCovarianceMapToNed`), call
      `filter.updatePosition(innovation, size, covariance, applyHeadingGain = state == ALIGNED)` inside the same
      `try/catch (IllegalStateException)` policy as `applyZeroUpdates` (`filter.reset()`, `filterFaultCount++`), then
      `feedBack(errors)` and `computeAcceleration()`; set `ALIGNED`, record the time; return `true`. `feedBack` already
      shifts the history, and the pipeline subtracts that shift (`shiftDuringUpdate`), so nothing is shifted twice.
    - `alignmentKnown = true`: start in `ALIGNED` with the caller's `mapAlignment` and
      `addAlignmentUncertainty(knownYaw…, lever 0, knownPosition…)` at the first sample.
    - `useMagneticHeading = true` with a `geoReference`: the yaw is `geoReference.trueNorthYawRad` with
      `magneticHeadingStandardDeviationRad`; the translation comes from the first fix (`a = fix − R p̂`), then `ALIGNED`.
  - [x] Task 6.3. Heading drift: in `removeAttitudeDrift` pass the down component
    `−(m[6] bx + m[7] by + m[8] bz)·dt` instead of `0.0` only when `estimateHeadingDrift` is set and the state is
    `ALIGNED`; otherwise the exact current code path.
  - [x] Task 6.4. Loss of aiding: in `processSample`, when `ALIGNED` and
    `timestamp − lastAcceptedFixNs > aidingTimeoutSeconds`, set `LOST`. No other change to the zero-update path.
  - [x] Task 6.5. `reset()` and `adoptExternalMeasurements`: clear the initialiser, state, times; `reset()` restores the
    alignment the caller set (identity or the known one), since the start frame changes with the reset. Update the KDoc
    of `mapAlignment`, `getMapHeading`, `getGyroscopeBias`, `getFilterAttitudeCovariance` and the class KDoc (frame
    chain, states, what the vertical gyroscope bias means for each attitude source).
  - [x] Task 6.6. Tests in `test/processors/pose/LocalPoseProcessorHeadingAidingTest.kt` (new; follows the member
    ordering and mock-release rules): `null` settings give outputs bit-identical to a processor built without the
    argument on a recorded stream with fixes; `require` on missing `externalSettings` / `filterSettings`; with a
    synthetic straight-then-turn stream, the state goes `UNALIGNED → ALIGNED` only when both trigger conditions hold
    and `mapAlignment` is within the reported sigma; a fix after alignment changes `headingCorrectionRad` and the map
    heading; ranges are ignored; user updater that returns `true` takes precedence; `ALIGNED → LOST` after the timeout
    and back on the next fix; zero-velocity updates at rest never change `headingCorrectionRad` in any state;
    `alignmentKnown` and `useMagneticHeading` paths; `reset()`; no allocation per sample and per fix.
- [x] Task 7. `LocalPoseEstimator` delegation and geo-referenced frames _(android)_ — implemented in `LocalPoseEstimator.kt`, `LocalPoseProcessor.kt` (`isGeoReferenced`, geo-referenced `getEcefFrame` / `getNedFrame`) and `MapGeoReference.trueNorthAlignment`; tests added in `LocalPoseEstimatorHeadingAidingTest` (14), `LocalPoseProcessorHeadingAidingTest` (+4, one `@Ignore`d: `MapGeoReference.trueNorthYawRad` has the wrong sign for a map whose x axis is not along true north) and `MapGeoReferenceTest` (+1); unit-test line coverage 99.8% (`LocalPoseEstimator`), 99.1% (`LocalPoseProcessor`), 96.2% (`MapGeoReference`), 100% (`MapAlignment`), no new Lint issues, KDoc complete (`dokkaGenerate` passed), full `testDebugUnitTest` green (9,028 tests), no existing expectation edited. Verified sign: true-north heading = local heading − (`mapAlignment.yawRad` − `geoReference.trueNorthYawRad`). Open: fixing `trueNorthYawRad` (`-northAngleRad` → `+northAngleRad`) needs the expectation of `MapGeoReferenceTest.constructor_storesValues` changed, a decision for the user.
  - [x] Task 7.1. Constructor argument `val headingAidingSettings: HeadingAidingSettings? = null` (after
    `externalSettings`) passed to every processor the estimator builds; synchronised `headingAidingState`,
    `getMapYawStandardDeviation()`, `getHeadingCorrection()`. The `mapAlignment` getter already copies the shared
    instance, so it returns the estimated alignment; document that setting it while `UNALIGNED` restarts the
    initialisation and that `alignmentKnown` is the way to provide a trusted one.
  - [x] Task 7.2. Processor: `getEcefFrame` / `getNedFrame` variant for a geo-referenced map. When
    `mapFrame.geoReference != null` and the state is `ALIGNED` or `LOST`: geodetic position of the map origin from the
    geo-reference, local true-north NED offset of the device = map position rotated by `northAngleRad` (use
    `MapFrame` / `MapGeoReference` conversions, add one to `MapFrame` if missing), velocity and attitude rotated about
    down by the angle between the local north of the filter and true north (`mapAlignment.yawRad −
    geoReference.trueNorthYawRad`, sign verified by test), then the same `C_n^e` path as today. Otherwise the current
    behaviour. Estimator: return this frame instead of `false` when `useMagnetometer = false` and the processor reports
    it valid; update the *Without magnetometer* and *What needs a location* KDoc sections.
  - [x] Task 7.3. Tests in `test/estimators/pose/LocalPoseEstimatorHeadingAidingTest.kt` (new): arguments reach the
    processor; getters under the lock; `getNedFrame` without magnetometer is `false` before alignment and valid after
    it with a geo-referenced map, and its heading equals the true-north heading for a known alignment; unchanged
    results with `useMagnetometer = true` and no geo-reference.

### Group 4 — simulation. Parallelizable: yes (different test files; Task 10 is conditional on Task 9's result and runs after it)

- [x] Task 8. Regression of the zero-update behaviour _(android)_ — test added to `PoseDriftScenariosTest.kt`, test `rest_headingAidingSetAndNoFixSubmitted_isIdenticalSampleBySampleToNoHeadingAiding` (exact equality at 50, 200 and 500 Hz, 7 attitude sources); the ten listed classes pass unchanged (254 tests, 0 failures, 9 skipped as before), no existing expectation edited; test-only, no new Lint issues (Detekt/Spotless/ktlint not wired), full `testDebugUnitTest` green (8,561 tests, 30 skipped).
  - [x] Task 8.1. Run unchanged, through `iru-gate-runner`: `PoseScenariosTest`, `PoseDriftScenariosTest`,
    `NoMagnetometerScenariosTest`, `DistanceScenariosTest`, `UncertaintyScenariosTest`, `KnownBugScenariosTest`,
    `ExternalMeasurementLatencyScenariosTest`, `LocalPoseProcessorTest`, `LocalPoseEstimatorTest`,
    `PoseErrorStateKalmanFilterTest`. No expected value of an existing test may be edited.
  - [x] Task 8.2. Add to `test/simulation/scenarios/PoseDriftScenariosTest.kt` one test: the rest scenario with
    `headingAidingSettings` set and no fix submitted gives the same pose, heading and covariance, sample by sample, as
    without it (same seed, 50 / 200 / 500 Hz).
- [x] Task 9. Heading aiding scenarios _(android)_ — implemented in `test/simulation/scenarios/HeadingAidingScenariosTest.kt` (20 tests, 7 of them `@Ignore`d known limits) and the KDoc of `HeadingAidingSettings.estimateHeadingDrift` (default kept `false`); class green; `HeadingAidingSettings` 100% unit-test line and branch coverage, KDoc complete (`dokkaGenerate` passed), no new Lint issues, full `testDebugUnitTest` green (8,561 tests, 30 skipped). **Decision rule of Task 9.5: FAILS** (below 45° at alignment in 0.925 of 40 seeds with the true attitude, 0.55 to 0.825 with the Kalman one; 0.95 needed), so Task 10 runs. Measured (TYPICAL_PHONE, independent fix seeds): true attitude 19.4 to 19.8° rms at 30 s and 15.5 to 15.9° at 60 s (bound 9.77° / 7.50°, sigma 26.5° / 14.8°, covered), Kalman 27.5 to 36.0° and 19.5 to 28.1° (not covered), complementary does not converge; 5° at 30 s not met. Deviations: the per-seed 3 × bound, the Kalman and complementary consistency, the exact equality of the heading correction during the stop (it moves up to 2.5e-4 rad, second-order twist) and the 9.5 rule are `@Ignore`d tests; the synthetic fixes of consecutive fixture seeds are correlated (first fix +1.3 σ east on average), so the runs use the same fixes with independent seeds and also print the fixture-seed tables; the campaign runs on up to 4 threads (about 85 s).
  - [x] Task 9.1. Create `test/simulation/scenarios/HeadingAidingScenariosTest.kt` with a runner that feeds
    `WalkingWifiScenario.standard` (50, 200, 500 Hz; seeds 1..10) to a `LocalPoseProcessor` with the injected attitude
    rotated by the start yaw (Task 3) and the `syntheticFixes` enqueued at their delivery time. Metrics: map yaw error
    (`mapAlignment.yawRad` composed with `headingCorrectionRad` against the truth), reported `mapYawStandardDeviation`,
    horizontal map position error, at 30 s and at the end (about 60 s).
  - [x] Task 9.2. Convergence: start yaw in {0°, 90°, 179°, −135°} with the true attitude and with the Kalman attitude
    (`AttitudeRunner`). Assert: the state is `ALIGNED` before 30 s; the yaw error at 30 s and at 60 s is below
    3 × the information bound of Task 3 at that time; over the seeds at least 90% of the errors are within 2 × the
    reported standard deviation (consistency); the error does not depend on the start yaw beyond the seed spread. Print
    one `HEADING` line per combination (table for the docs) and whether the issue's 5° at 30 s is met.
  - [x] Task 9.3. Drifting source: yaw drift of 0, 3 and 10 °/min added to the injected attitude; without aiding the
    heading error grows with the drift, with aiding it stays within the bound of Task 9.2. Run with
    `estimateHeadingDrift` off and on, and set the default of `HeadingAidingSettings.estimateHeadingDrift` to the value
    with the smaller error at 60 s if the difference exceeds the seed spread (keep `false` otherwise); state the result
    in the KDoc.
  - [x] Task 9.4. Zero updates and loss of aiding: during the 5 s stop of the scenario, with fixes withheld, the
    heading correction does not change at all (exact equality between the first and last sample of the stop); with fixes
    stopped at 30 s the state becomes `LOST` after the timeout, `mapYawStandardDeviation` is non-decreasing from then on
    and the heading correction no longer changes; fixes resumed return to `ALIGNED`.
  - [x] Task 9.5. Decision rule for the initialisation (record the outcome as a comment at the top of the test class
    and in the docs): the simple initialisation **passes** when, for every start yaw and rate, the yaw error at the
    moment of alignment is below 45° in at least 95% of the seeds (seeds 1..40 for this test) and Task 9.2 holds. If it
    passes, Task 10 is marked done with the note "not needed". If it fails, the failing combinations become `@Ignore`d
    tests that assert the correct behaviour, and Task 10 runs.
  - [x] Task 9.6. Complementary attitude source and geo-referenced output: the same run with the complementary attitude
    as an `@Ignore`d-if-failing known limit (its tilt error is not in the covariance); with a geo-referenced `MapFrame`,
    `getNedFrame` is valid after alignment and its heading error equals the map yaw error.
- [x] Task 10. Multiple-hypothesis evaluation (conditional on Task 9.5) _(android)_ — implemented in `test/simulation/scenarios/HeadingHypothesisBankScenariosTest.kt` (9 tests, 3 of them `@Ignore`d expectations that do not hold); the streams, sources and fix seeds of Task 9 moved unchanged to `test/simulation/scenarios/HeadingAidingFixture.kt` (`HeadingAidingScenariosTest` prints the same 227 figure lines); no production code changed; both classes green; no new Lint issues, full `testDebugUnitTest` green (8,561 tests, 30 skipped). **Outcome: the bank does not help.** Selected by the accumulated normalised innovation (`ExternalMeasurementResult.normalisedInnovationSquared` of the applied fixes; translation of each hypothesis from the first fix, sigma 4 m), the hypothesis is within 30° of the truth in 0.38 to 0.48 of 120 runs after 15 s and 0.46 to 0.65 after 30 s with the true attitude (0.30 to 0.48 with the Kalman one), and its yaw error is larger than that of the simple initialisation on the same runs: 44.0 to 45.2° rms at 30 s and 22.8 to 25.4° at 60 s against 25.6° and 13.9° (true, selected at 30 s; 3.5 to 4.8 standard errors), 56.9 to 57.0° and 44.6 to 46.4° against 37.3° and 22.5° (Kalman). Re-selecting with every fix is no different at 60 s with the true attitude and better only at 200 Hz with the Kalman one; the largest likelihood selects the same. **Recommendation: no follow-up issue for a production bank**; the limit is the heading update of the filter after the start (a hypothesis 15° off is still 14.3° off at 30 s), to be recorded in the docs by Task 11. The campaign runs 40 seeds for the start yaws 0° and −135° and 10 for 90° and 179° (about 150 s on 6 threads).
  - [x] Task 10.1. Only if Task 9.5 fails: in `test/simulation/scenarios/HeadingHypothesisBankScenariosTest.kt` run 12
    processors with `alignmentKnown = true` and yaw hypotheses every 30° (`knownYawStandardDeviationRad` ≈ 0.26), select
    the one with the smallest accumulated normalised innovation of the pipeline results after 15 s and 30 s, and report
    how often the selected hypothesis is within 30° of the truth and its yaw error at 30 s and 60 s, against the simple
    initialisation. Test code only; record the figures and the recommendation (a follow-up issue for a production bank)
    in the docs. If Task 9.5 passes, tick this task with the note "not needed: simple initialisation passed".

### Group 5 — documentation. Parallelizable: yes (single task)

- [x] Task 11. Documentation — pages `pose-error-state-filter.adoc`, `pose-estimators.adoc` (new section "Heading aiding and the map alignment"), `external-measurements.adoc`, `uncertainty.adoc`, `performance-and-limits.adoc`, `simulation-tests.adoc`, `whats-new.adoc`; `CHANGELOG.md`, `CLAUDE.md` (6DoF "Known state"), `lib/module.md`; KDoc brought up to the measured outcome in `PoseErrorStateKalmanFilter`, `LocalPoseProcessor`, `LocalPoseEstimator`, `HeadingAidingSettings`, `MapGeoReference` (open defect of `trueNorthYawRad` documented) and the class comment of `HeadingAidingScenariosTest` (Task 10 outcome). No tests added (documentation only; no behaviour changed). KDoc complete (two companion-object blocks added by the audit, `dokkaGenerate` passed without warnings), Antora build passed with 0 warnings and every new anchor present, Lint 0 issues (Detekt/Spotless/ktlint not wired), `lib` and `app` compile. License headers: not generated, no new source file.
  - [x] Task 11.1. `docs/modules/ROOT/pages/pose-error-state-filter.adoc`: heading as a consider state for zero updates
    and a corrected state for absolute position updates; observability (lever arm and `F(v, ψ)`), the position update
    equations with full `R` and 2 or 3 components, `addAlignmentUncertainty` with its derivation, the vertical gyroscope
    bias for each attitude source (rotation vector, complementary, Kalman, without magnetometer), limits (small-angle
    model, Groves 14.4.4).
  - [x] Task 11.2. `docs/modules/ROOT/pages/pose-estimators.adoc`: frame chain (a diagram), states `UNALIGNED` /
    `ALIGNED` / `LOST`, the coarse initialisation with its equations and trigger, the information bound and the measured
    table of Task 9 (30 s and 60 s, each start yaw, each attitude source), whether the 5° figure of the issue is met,
    the settings table, loss of aiding, geo-referenced NED/ECEF without magnetometer, the rotation of the published
    pose, the outcome of the decision rule (and of Task 10 if it ran), limits and "not measured on a device".
  - [x] Task 11.3. `external-measurements.adoc` (the alignment is now estimated; who writes `MapAlignment`; built-in
    updater versus a user updater), `simulation-tests.adoc` (new helpers and scenario tests), `uncertainty.adoc`
    (map yaw standard deviation), `performance-and-limits.adoc`, `whats-new.adoc`, `CHANGELOG.md`, and the 6DoF
    "Known state" bullets of `CLAUDE.md` (figures and limits found).
  - [x] Task 11.4. Complete KDoc on every new or changed public member (`/iru-android-dokka` on the changed files) and
    build the docs (`/iru-build-docs`), both through `iru-gate-runner`.

### Group 6 — tooling follow-up from the final quality check. Parallelizable: yes (single task)

- [x] Task 12. Clear the two project-wide Android Lint warnings that predate this work (chosen by the user at the
  final quality gate of `iru-code`): Gradle wrapper 9.9.3 to 9.9.4 (`./gradlew wrapper --gradle-version 9.9.4`:
  `gradle/wrapper/gradle-wrapper.properties`, `gradle-wrapper.jar`, `gradlew`, `gradlew.bat`) and dokka 2.3.0 to 2.3.1
  (`gradle/libs.versions.toml`); `README.md` build-tool line and `CHANGELOG.md` updated. Verified with
  `./gradlew build dokkaGenerate` through `iru-gate-runner`: build successful, lib 8,561 tests (0 failures, 30 skipped),
  app 497 tests (0 failures), Android Lint 0 issues in `lib` and `app`, `dokkaGenerate` without warnings.

## Verification (every code group)

Through `iru-gate-runner`, never inline: `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`; the test classes
of the group with `/iru-android-test` selectors (`*.MapYawInitializerTest`, `*.HeadingAidingSettingsTest`,
`*.HeadingOffsetsTest`, `*.PoseErrorStateKalmanFilterTest`, `*.FilterAugmentationTest`, `*.LocalPoseProcessor*`,
`*.LocalPoseEstimator*`, `*.HeadingAidingScenariosTest`); the regression list of Task 8.1 after Groups 2 and 3; once at
the end the full `:lib:testDebugUnitTest`, `:lib:lintDebug`, license headers, KDoc completeness and 80% line coverage of
the new code.
