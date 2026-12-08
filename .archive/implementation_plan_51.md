# Implementation plan: covariances and error margins for attitude and position

## Task summary

Issue #51 asks the library to estimate covariance matrices and error margins for attitude (roll/pitch/yaw, quaternion,
or axis and angle) and for position (error ellipsoid, per-axis margins in local, ECEF or NED geodetic coordinates), with
the choice of which one to estimate, offered by every estimator that has a statistical model and not by the others.
The issue body already holds the design outline written before this plan; this plan turns it into tasks.

Source: GitHub issue #51
Base branch: develop

Decisions made on the user's behalf (all are visible and can be challenged at review):

- **Which estimators.** `KalmanAbsoluteAttitudeEstimator` (attitude), `LocalPoseEstimator` (position, plus attitude
  when its source is Kalman). The complementary, leveling, geomagnetic and relative-gyroscope estimators have no
  covariance model and get nothing; the rotation-vector source of `LocalPoseEstimator` only reports Android's heading
  accuracy as given. No invented figures.
- **Core representation.** Attitude: the covariance of the small rotation error (3x3, rad²) with its frame (body or
  NED), plus the attitude quaternion; roll/pitch/yaw, quaternion and rotation-vector covariances are derived on request
  with first-order Jacobians (`J Σ Jᵀ`). Position: a 3x3 covariance (m²) with its frame (local NED, published pose
  frame, ECEF) or the geodetic frame (latitude rad, longitude rad, height m).
- **API shape.** Flags and the confidence level are setters (`var`), not constructor overloads (`CLAUDE.md`, "API
  design"). Value classes are mutable and reused (`getX(result)` returning `Boolean`), nothing allocates on the sample
  path. The ellipsoid is built only on request because the eigen-decomposition allocates.
- **Events.** `OnPoseAvailableListener` and `KalmanAbsoluteAttitudeEstimator.OnAttitudeAvailableListener` keep their
  signatures (they are SAM interfaces used by the app and the tests). `LocalPoseEstimator` gets a second, optional
  `OnUncertaintyAvailableListener`, called right after the pose listener with reused objects; the Kalman attitude
  estimator already delivers its covariance matrices in its own event, and gets getters.
- **Confidence semantics.** The per-axis margin is `k·σ` with `k = Φ⁻¹((1 + c)/2)` (`NormalDist`). The ellipse and the
  ellipsoid use the chi-square factor `k = sqrt(ChiSqDist.invcdf(c, n))` with `n` = 2 or 3 (about 2.448 and 2.795 for
  95%), set with `setStandardDeviationFactor` on `Accuracy2D` / `Accuracy3D` of irurueta-navigation. They do **not**
  use `setConfidence`, which converts with the 1D normal and gives a smaller region (irurueta-geometry#88). #66 removes
  the workaround after the upstream fix. The horizontal ellipse is built from the 2x2 north-east block, not with
  `flattenTo2D()`.
- **Which attitude uncertainty the 6DoF pose reports.** With the Kalman source, the Kalman attitude covariance
  (converted to NED small angles). With the rotation-vector source, only `headingAccuracy`. With the complementary
  source, nothing. The 3x3 attitude block of the pose filter is exposed separately as a diagnostic, because its heading
  part is a consider state that is never corrected.
- **Out of scope.** Velocity covariance (the existing per-axis standard deviations stay), covariance for the
  complementary and other attitude estimators, and device validation (no device figures exist yet).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Estimate covariance for attitude (e.g. a covariance matrix for roll, pitch yaw angles, or error margin for those angles, or likewise, covariance matrix for quaternion parameters ... or covariance matrix for axis and rotation angle ...)" | Task 3, Task 5, Task 7, Task 8 |
| 2 | "Estimate covariance for position (e.g. defining an error ellipsoid) or estimation of position error margin in x, y, z coordinates, either in local coordinates or ECEF coordinates" | Task 2, Task 4, Task 6, Task 8 |
| 3 | "An estimate of covariance for position in NED coordinates (latitude, longitude and height) or error margins for those parameters" | Task 2, Task 4, Task 6, Task 8 |
| 4 | derived: the user chooses which covariance is estimated, and estimators without a model do not offer it | Task 5, Task 7, Task 8 |
| 5 | derived: the current pose or attitude can be read together with its covariance and margins, through getters and through events | Task 7, Task 8 |
| 6 | derived: no allocation or copying on the sample path, and the extra work per sample is small | Task 1, Task 2, Task 5, Task 6, Task 8 |
| 7 | derived: the reported margins are consistent with the true error on the simulation fixture, and the limits are documented | Task 9, Task 11 |

## Current code state

Findings from the exploration (re-checked while planning):

- **Kalman attitude.** `processors/attitude/KalmanAbsoluteAttitudeProcessor.kt` keeps `x = [q_e; b_g; b_a]` with
  `q = q̂ ⊗ [1; q_e]`, so `q_e` is **half the rotation error resolved in the body frame**. `processCovariance()`
  (about line 1633) turns the 3x3 block of `kalmanErrorCovCorrected` into `internalNedQCovariance` (4x4, via the
  Jacobian `qeJacobian`) and `internalEulerCovariance` (3x3, via `Quaternion.toEulerAngles(angles, jacobian)`), gated by
  `computeCovariances` and `computeEulerAnglesCovariance` (both `var`). `kalmanErrorCovariance` (9x9) is public;
  `getAttitudeCovariance(result)` / `getEulerAnglesCovariance(result)` copy the two matrices.
- **Kalman estimator.** `estimators/attitude/KalmanAbsoluteAttitudeEstimator.kt` has `val estimateCovariances = true`,
  copies both matrices into reused fields and delivers them (and `bg`, `ba`) in its `OnAttitudeAvailableListener`.
- **Pose filter.** `processors/pose/PoseErrorStateKalmanFilter.kt`: 15x15 `P` in the order `δψ, δv, δp, b_a, b_g`
  (`ATTITUDE_INDEX 0`, `VELOCITY_INDEX 3`, `POSITION_INDEX 6`), with `getCovariance`, `getCovarianceAt` and
  `getStandardDeviations`. Here `δψ` is a full small rotation resolved in **NED**. The heading element is a consider
  state.
- **Pose processor.** `processors/pose/LocalPoseProcessor.kt` exposes `getPositionStandardDeviations`,
  `getVelocityStandardDeviations`, `positionStandardDeviation` (root sum square), the private `blockStandardDeviation`
  and `getBlockStandardDeviations`, `getEcefFrame` (uses the private `nedToEcef` 3x3 row-major and `startEcefPosition`),
  `getNedFrame`, and `updatePose()` (the published translation is `ENUtoNEDConverter.convertPoint(c·dn + s·de,
  −s·dn + c·de, dd)` with `c`, `s` the cosine and sine of the start heading; the published rotation is
  `q_h⁻¹ ⊗ q` converted to ENU axes). `initialLocation` may be absent.
- **Pose estimator.** `estimators/pose/LocalPoseEstimator.kt` builds its Kalman attitude processor with
  `computeCovariances = false, computeEulerAnglesCovariance = false` (line 598); `processFusedSample` feeds
  `kalman.bodyAttitude` to `poseProcessor`; `positionStandardDeviation` / `velocityStandardDeviation` and the per-axis
  getters read the pose processor under `synchronized(lock)`; `OnPoseAvailableListener` is a SAM interface. The
  rotation-vector path (`processRotationVector`) has `attitudeMeasurement.headingAccuracy` (`Float?`, radians as
  reported by Android).
- **Rotation conventions.** `QuaternionHelper.kt`, `ENUtoNEDConverter.kt` and `CoordinateTransformation` from
  irurueta-navigation already exist in the lib; reuse them.
- **Upstream (read at the pinned tags).**
  - irurueta-navigation 1.8.3: `com.irurueta.navigation.Accuracy2D` / `Accuracy3D` wrap geometry accuracies; they have
    `setCovarianceMatrix`, `setStandardDeviationFactor`, `toEllipse()` / `toEllipsoid()` (throw
    `InvalidRotationMatrixException`) and `getSmallest/Largest/AverageAccuracyMeters`.
  - irurueta-geometry 1.6.2: `Quaternion.toEulerAngles(angles, jacobian)`, `Quaternion.toRotationVector(result,
    jacobian)`.
  - irurueta-statistics 1.4.1: `NormalDist.invcdf`, `ChiSqDist.invcdf(p, nu)` (declared to throw
    `MaxIterationsExceededException`).
  - irurueta-navigation-inertial 1.12.1: `RadiiOfCurvatureEstimator.estimateRadiiOfCurvature(latitude, result)`.
- **Tests and docs.** Unit tests mirror the source tree under `lib/src/test/java/com/irurueta/android/navigation/inertial`
  (`estimators/pose/LocalPoseEstimatorTest.kt`, `processors/pose/LocalPoseProcessorTest.kt`, ...). The ground-truth
  fixture lives in `lib/src/test/.../simulation` (`SensorStreamSimulator`, `ImuErrorModel`, `AttitudeRunner`, `Metrics`,
  `Trajectories`) with scenarios under `simulation/scenarios` (`KalmanScenariosTest`, `PoseScenariosTest`,
  `PoseDriftScenariosTest`, `ScenarioSupport`). Docs: `docs/modules/ROOT/pages` (`kalman-attitude.adoc`,
  `pose-error-state-filter.adoc`, `pose-estimators.adoc`, `attitude-estimators.adoc`, `sample-app.adoc`,
  `simulation-tests.adoc`) and `docs/modules/ROOT/nav.adoc`.

Project type: android-library (Kotlin, Gradle Kotlin DSL; sample app in `app/`). Repository host: GitHub.

New package: `com.irurueta.android.navigation.inertial.processors.uncertainty` (pure code, no Android sensor access,
unit-testable with synthetic data). Follow `CLAUDE.md` member ordering and add the Apache license header (`LICENSE`) to
every new file.

## Implementation steps

### Group 1 — Pure building blocks (Parallelizable: yes)

- [x] **Task 1. `ConfidenceFactor`: confidence to standard-deviation factors** _(android)_
  - [x] Task 1.1. Create `processors/uncertainty/ConfidenceFactor.kt`, an `object` with
    `perAxis(confidence: Double): Double = NormalDist.invcdf((1.0 + confidence) / 2.0, 0.0, 1.0)` and
    `joint(confidence: Double, dimensions: Int): Double = sqrt(ChiSqDist.invcdf(confidence, dimensions.toDouble()))`.
    Both validate `0 < confidence < 1` (and `dimensions >= 1`) with `require` and wrap `MaxIterationsExceededException`
    into `IllegalStateException`. `const val DEFAULT_CONFIDENCE = 0.95`.
  - [x] Task 1.2. Check that `irurueta-statistics` (`NormalDist`, `ChiSqDist`) is on the `lib` compile classpath through
    the `api(libs.irurueta.navigation)` chain. If it is not, add an explicit `irurueta-statistics` entry to
    `gradle/libs.versions.toml` and `lib/build.gradle.kts` with the version that irurueta-geometry 1.6.2 declares (1.4.1).
  - [x] Task 1.3. Add `ConfidenceFactorTest`: `perAxis(0.9545...)` ≈ 2.0; `perAxis(0.95)` ≈ 1.95996; `joint(0.95, 1)` equals
    `perAxis(0.95)`; `joint(0.95, 2)` ≈ 2.4477 (= `sqrt(-2 ln 0.05)`); `joint(0.95, 3)` ≈ 2.7955; round trip
    `ChiSqDist.cdf(k², n)` returns the confidence; invalid arguments throw `IllegalArgumentException`.
    - Done: `ConfidenceFactor.kt`, `ConfidenceFactorTest` (8 tests; 80% line, 100% branch; the 2 uncovered lines are the unreachable `MaxIterationsExceededException` catch). `irurueta-statistics` is already on the classpath, no build change. No new lint issues.
- [x] **Task 2. `CovarianceTransforms`: first-order propagation helpers** _(android)_
  - [x] Task 2.1. Create `processors/uncertainty/CovarianceTransforms.kt`, an `object` of allocation-free functions on
    `DoubleArray` (row-major): `propagate(jacobian, rows, columns, covariance, scratch, result)` computing
    `result = J Σ Jᵀ` with `Σ` of size `columns x columns` and `result` of size `rows x rows` (symmetrised), and
    `symmetrize(matrix, n)`. Document that the callers own the scratch arrays.
  - [x] Task 2.2. Add `nedToPoseJacobian(cosHeading, sinHeading, result)` (3x3) for the map `(dn, de, dd)` to the
    published translation of `LocalPoseProcessor.updatePose()`: `x = −s·dn + c·de`, `y = c·dn + s·de`, `z = −dd`. Add
    a variant for small rotations (same matrix; a proper rotation of the frame, determinant +1) with a KDoc note.
  - [x] Task 2.3. Add `nedToGeodeticJacobian(latitude, height, northRadius, eastRadius, result)` (3x3):
    `diag(1/(R_N + h), 1/((R_E + h)·cos L), −1)`, Groves eq. 2.119 (radii: eqs. 2.105 and 2.106). Document that it is a
    first-order approximation evaluated at one point (the start position), valid for displacements that are small
    compared with the Earth radius, and singular at the poles.
  - [x] Task 2.4. Add `CovarianceTransformsTest`: `propagate` against a hand-computed 3x3 case and against a
    finite-difference check on a nonlinear map; symmetry of the result; the pose Jacobian reproduces the translation
    that `ENUtoNEDConverter.convertPoint` produces for random displacements and headings; the geodetic Jacobian against
    finite differences of `NEDtoECEF` / `ECEFtoNED` (irurueta-navigation) for 1 m, 10 m and 100 m displacements at
    latitudes 0°, 41° and 80°.

    - Done: `CovarianceTransforms.kt`, `CovarianceTransformsTest` (10 tests; 100% line, 98% branch). Note: `nedToPoseJacobian` already has determinant +1, so the small-rotation variant `nedToPoseSmallRotationJacobian` is the same matrix. Full unit suite 7975 tests, 0 failures; lintDebug and dokkaGenerate clean.
### Group 2 — Covariance value classes (Parallelizable: yes)

- [x] **Task 3. `AttitudeCovariance`** _(android)_
  - [x] Task 3.1. Create `processors/uncertainty/AttitudeCovariance.kt`: a mutable class holding the body-to-NED attitude
    `Quaternion` (copied, not referenced), the 3x3 covariance of the small rotation error in rad² (`DoubleArray(9)`,
    row-major) and an `AttitudeErrorFrame` enum (`BODY`, `NED`). Setters/`set(...)` copy without allocating. Document the
    two conventions side by side: the Kalman attitude filter's `q_e` is half the angle, in the body frame
    (`Σ_angle = 4 Σ_qe`), the pose filter's `δψ` is a full angle in NED.
  - [x] Task 3.2. Add the conversions, all taking a result object and returning nothing, reusing internal scratch fields
    allocated once: `toFrame(frame, result)` (`Σ_n = C Σ_b Cᵀ` with `C` the body-to-NED matrix of the quaternion),
    `getQuaternionCovariance(result: Matrix)` (4x4; the product-matrix Jacobian already used by `processCovariance()`,
    scaled by 1/2 for a full angle), `getEulerAnglesCovariance(result: Matrix)` (3x3, `Quaternion.toEulerAngles(angles,
    jacobian)`), `getRotationVectorCovariance(result: Matrix)` (3x3, `Quaternion.toRotationVector(result, jacobian)`),
    `getStandardDeviations(result: DoubleArray)` of the small angle, and `getEulerAnglesMargins(standardDeviationFactor,
    result: DoubleArray)` / `getRotationVectorMargins(...)`. Document the singularities (gimbal lock at pitch ±90°, the
    rotation vector near a half turn) and that margins are meaningless there.
  - [x] Task 3.3. Add `AttitudeCovarianceTest`: the 4x4 and 3x3 outputs equal what `KalmanAbsoluteAttitudeProcessor`
    produces today (`nedAttitudeCovariance`, `eulerAnglesCovariance`) for the same filter state (use a processor driven
    with simulated samples); a finite-difference check of the Euler and rotation-vector Jacobians; symmetry and
    non-negative diagonals; `BODY` to `NED` conversion with a known 90° attitude; copy semantics (changing the source
    quaternion afterwards does not change the object).
- [x] **Task 4. `PositionCovariance`** _(android)_
  - [x] Task 4.1. Create `processors/uncertainty/PositionCovariance.kt`: a mutable class with the 3x3 covariance
    (`DoubleArray(9)`, m² except in the geodetic frame) and a `PositionFrame` enum (`LOCAL_NED`, `POSE`, `ECEF`,
    `GEODETIC`). `GEODETIC` axes are (latitude rad, longitude rad, height m); document that ellipse and ellipsoid
    methods are not defined there because the units are mixed (`IllegalStateException`).
  - [x] Task 4.2. Add `getStandardDeviations(result)`, `getMargins(standardDeviationFactor, result)`, `getCovariance(result:
    Matrix)`, `toAccuracy3D(jointFactor3d): Accuracy3D` (covariance set, factor set with `setStandardDeviationFactor`,
    never `setConfidence`) and `toHorizontalAccuracy2D(jointFactor2d): Accuracy2D` built from the 2x2 block of axes 0 and
    1 (valid for `LOCAL_NED` and `POSE`, where those axes are the horizontal ones). Both throw
    `NonSymmetricPositiveDefiniteMatrixException` as the upstream constructors do; document that a covariance that is
    exactly singular (a state known exactly) cannot be turned into an ellipsoid and that these two methods allocate.
  - [x] Task 4.3. Add `PositionCovarianceTest`: margins and standard deviations of a diagonal covariance; the ellipsoid
    semi-axes equal `k·sqrt(eigenvalues)` of the covariance (compare with `Accuracy3D.getSmallestAccuracyMeters()` and
    `getLargestAccuracyMeters()`); a covariance rotated by a known angle gives a rotated ellipse with the same axes;
    horizontal ellipse from the 2x2 block; the Monte Carlo coverage of the ellipse and the ellipsoid built with
    `ConfidenceFactor.joint` is 95% within sampling error (100,000 samples, fixed seed); errors for the geodetic frame and
    for singular covariances. Do not write a test that asserts the upstream 1D behaviour: #66 removes the workaround
    and nothing here should depend on the bug.
    - Done (Task 3 and 4): `AttitudeCovariance.kt` (with `AttitudeErrorFrame`), `PositionCovariance.kt` (with `PositionFrame`); `AttitudeCovarianceTest` (17 tests), `PositionCovarianceTest` (15 tests). Unit coverage: AttitudeCovariance 100% line / 93.6% branch, PositionCovariance 100% / 97.1%. Lint 0 issues, dokkaGenerate passed, full lib suite green (coverage run). Detekt/ktlint not wired.

### Group 3 — Processors (Parallelizable: yes)

- [x] **Task 5. `KalmanAbsoluteAttitudeProcessor`: expose the small-angle covariance** _(android)_
  - [x] Task 5.1. Add `fun getAttitudeErrorCovariance(result: AttitudeCovariance): Boolean` in
    `processors/attitude/KalmanAbsoluteAttitudeProcessor.kt`: copies `bodyAttitude`, the 3x3 block of
    `kalmanErrorCovCorrected` multiplied by 4 (full angle), frame `BODY`. Returns `false` when `computeCovariances` is
    `false` or no attitude is available yet. No allocation.
  - [x] Task 5.2. Make `processCovariance()` derive `nedAttitudeCovariance` and `eulerAnglesCovariance` from the same
    `AttitudeCovariance` code (task 3) so there is one implementation of the Jacobians; keep their public behaviour,
    `computeCovariances` and `computeEulerAnglesCovariance` unchanged. The existing processor tests must pass without
    modification; if a tolerance has to change, stop and record why.
  - [x] Task 5.3. Extend `KalmanAbsoluteAttitudeProcessorTest` with `getAttitudeErrorCovariance`: `false` when disabled
    or before the first sample, equality with `4·P[0..2, 0..2]`, `reset()` clears it.
- [x] **Task 6. `LocalPoseProcessor`: position covariance in several frames and the attitude block** _(android)_
  - [x] Task 6.1. Add `fun getPositionCovariance(result: PositionCovariance, frame: PositionFrame): Boolean` in
    `processors/pose/LocalPoseProcessor.kt`: copies the 3x3 position block of `P` (local NED), then maps it with
    `CovarianceTransforms.propagate` — `POSE` with `nedToPoseJacobian(cosHeading, sinHeading)`, `ECEF` with the existing
    `nedToEcef` matrix (`C_n^e`), `GEODETIC` with `nedToGeodeticJacobian` evaluated at the start position (radii from
    `RadiiOfCurvatureEstimator`, computed once when `initialLocation` is set and cached, not per call). Returns `false`
    without a filter, and for `ECEF` / `GEODETIC` without `initialLocation`. Clamp tiny negative diagonals as
    `blockStandardDeviation` already does. Preallocated scratch only.
  - [x] Task 6.2. Add `fun getFilterAttitudeCovariance(result: AttitudeCovariance): Boolean`: the 3x3 `δψ` block (frame
    `NED`) with the current NED attitude. Document that its heading element is a consider state and is not a calibrated
    figure, and that the tilt elements shrink with zero-velocity updates.
  - [x] Task 6.3. Add KDoc cross-references from `getPositionStandardDeviations` to the new methods; keep
    `positionStandardDeviation` and the per-axis getters unchanged.
  - [x] Task 6.4. Extend `LocalPoseProcessorTest`: the diagonal of the `LOCAL_NED` covariance equals the squares of
    `getPositionStandardDeviations`; `POSE` has the same trace; `ECEF` covariance has the same trace and the eigenvalues
    of the local one; `GEODETIC` agrees with finite differences of `getNedFrame` for a 1-sigma displacement; `false`
    cases (no filter, no location); no allocation between two calls (reuse the same result object and compare the
    identity of its internal array).
    - Done (Task 5 and 6): `KalmanAbsoluteAttitudeProcessor` (`getAttitudeErrorCovariance`; `processCovariance()` now derives the 4x4 and Euler covariances from `AttitudeCovariance`, old Jacobian fields and `propagateUncertainty` removed; existing tests pass unmodified, no tolerance change), `LocalPoseProcessor` (`getPositionCovariance`, `getFilterAttitudeCovariance`, cached geodetic Jacobian). Tests: 5 added to `KalmanAbsoluteAttitudeProcessorTest`, 8 to `LocalPoseProcessorTest`. Unit coverage: Kalman processor 98.2% line / 83.6% branch, LocalPoseProcessor 100% / 96.2%. Lint no issues, dokkaGenerate passed, full lib suite 8019 tests, 0 failures.

### Group 4 — Estimators (Parallelizable: yes)

- [x] **Task 7. `KalmanAbsoluteAttitudeEstimator`: getters and error margins** _(android)_
  - Done: `KalmanAbsoluteAttitudeEstimator.kt` (+ private lock around `process`), tests in `KalmanAbsoluteAttitudeEstimatorTest` (26 tests); new code fully covered (class 77% line coverage, the rest is `fromCalibration`/calibration covered by other test classes); no new lint issues; full lib suite green (8043 tests).
  - [x] Task 7.1. Add `var errorMarginConfidence: Double = ConfidenceFactor.DEFAULT_CONFIDENCE` in
    `estimators/attitude/KalmanAbsoluteAttitudeEstimator.kt`; its setter validates the range and recomputes a cached
    per-axis factor (`errorMarginFactor`, public read-only) so no quantile is computed per sample.
  - [x] Task 7.2. Add, under `synchronized` like the other readers of the estimator if it already synchronises (read
    the class first and follow it), `getAttitudeCovariance(result: AttitudeCovariance): Boolean` (needs
    `estimateCovariances`), `getEulerAnglesErrorMargins(result: DoubleArray): Boolean` and
    `getRotationVectorErrorMargins(result: DoubleArray): Boolean`. They return `false` when covariances are disabled or
    there is no attitude yet. Keep `estimateCovariances` and the existing listener signature as they are; document that
    the event already carries the 4x4 and 3x3 matrices and that these getters add the frame-aware object and margins.
  - [x] Task 7.3. Extend `KalmanAbsoluteAttitudeEstimatorTest`: getters return `false` when `estimateCovariances` is
    `false`, values match the event arguments, margins are `errorMarginFactor · σ`, the confidence setter rejects 0, 1
    and NaN.
- [x] **Task 8. `LocalPoseEstimator`: flags, getters, listener and heading accuracy** _(android)_
  - Done: `LocalPoseEstimator.kt`, tests in `LocalPoseEstimatorTest` (84 tests); 99.7% line / 94.4% branch coverage; no new lint issues. Uncertainty listener reports the position in `LOCAL_NED`; `getFilterAttitudeCovariance` does not depend on the flags.
  - [x] Task 8.1. Add `var estimateAttitudeCovariance: Boolean = false` and `var estimatePositionCovariance: Boolean =
    false` to `estimators/pose/LocalPoseEstimator.kt`, plus `var errorMarginConfidence` with the cached per-axis factor
    and the 2- and 3-DOF joint factors (computed in the setter). Setting `estimateAttitudeCovariance` toggles
    `kalmanProcessor.computeCovariances` (and keeps `computeEulerAnglesCovariance` off; Euler angles are derived on
    request), so the Jacobian work is only paid when requested. Change the constructor argument that currently passes
    `computeCovariances = false` (line 598) accordingly.
  - [x] Task 8.2. Add getters under `synchronized(lock)`, each returning `false` when the feature is off or
    unavailable: `getPositionCovariance(result: PositionCovariance, frame: PositionFrame = LOCAL_NED)`,
    `getPositionErrorMargins(result: DoubleArray, frame: PositionFrame = LOCAL_NED)`,
    `getAttitudeCovariance(result: AttitudeCovariance)` (Kalman source only; frame `BODY`, from task 5),
    `getAttitudeErrorMargins(result: DoubleArray)` (roll, pitch, yaw), `getFilterAttitudeCovariance(result)` (task 6.2)
    and read-only `headingAccuracy: Float?` (last Android heading accuracy of the rotation-vector source, radians,
    `null` for the other sources). Check the Android documentation of `Sensor.TYPE_ROTATION_VECTOR` `values[4]` for the
    confidence level of the heading accuracy and state in the KDoc exactly what it promises (do not assume 1-sigma).
  - [x] Task 8.3. Add `fun interface OnUncertaintyAvailableListener { fun onUncertaintyAvailable(estimator:
    LocalPoseEstimator, timestamp: Long, attitudeCovariance: AttitudeCovariance?, positionCovariance: PositionCovariance?)
    }` and a `var uncertaintyListener: OnUncertaintyAvailableListener?`. It is called from `processPose` right after the
    pose listener with the reused objects (`null` when the corresponding flag is off), on the collector thread, with the
    same lifetime note as the pose listener. Fill the objects only when a listener is set or a getter is called.
  - [x] Task 8.4. Extend `LocalPoseEstimatorTest`: flags default to `false` and the getters return `false`; each flag
    enables only its own output; with the complementary and rotation-vector sources the attitude getters return `false`;
    the Kalman source yields a covariance whose trace is positive and shrinks as the filter converges; the listener
    receives reused instances and `null` for disabled outputs; margins scale with `errorMarginConfidence`;
    `headingAccuracy` is `null` for fused sources and follows the measurement for the rotation vector; the existing
    `positionStandardDeviation` tests are untouched.

### Group 5 — Validation and sample app (Parallelizable: yes)

- [x] **Task 9. Simulation consistency tests** _(android)_ — `simulation/scenarios/UncertaintyScenariosTest.kt` (new, license header added, KDoc complete): 12 tests, 8 pass, 4 `@Ignore`d known limits, whole class runs in about 1.5 min. 20 seeds per case, one check every 0.5 s after 10 s, 50/200/500 Hz, `TYPICAL_PHONE`; bound is a share of at least 0.80 inside the 95% region. Lib production code untouched in this group, so no new lib coverage to measure. Group validation: full `:lib:testDebugUnitTest :app:testDebugUnitTest` green.

  **Measured consistency figures (for Task 11).** Share of checked samples inside the 95% region, 50 / 200 / 500 Hz:
  - Kalman attitude, rest 30 s (820 checks per rate): roll 1.000 / 1.000 / 1.000, pitch 1.000 / 1.000 / 1.000 (asserted, pass). Yaw 0.000 in all three, NEES of the 3x3 small-angle covariance 0.000 in all three (`@Ignore`d).
  - Kalman attitude, slow rotation 2 deg/s about the body z axis, 30 s: roll 0.827 / 0.924 / 0.907 (asserted, pass, thin at 50 Hz); pitch 0.374 / 0.370 / 0.385 (`@Ignore`d); yaw 0.000 in all three and NEES 0.000 in all three (`@Ignore`d; 0.024 at most with a magnetometer without hard iron, soft iron or cross-coupling).
  - Cause of the yaw and NEES failures: the true heading error with `TYPICAL_PHONE` is about 5.9 degrees (a probe at 50 Hz, rest, gives 5.94 degrees with all errors, 4.31 with only the magnetometer bias, 0.47 accelerometer bias, 0.31 magnetometer scale factor, 0.81 magnetometer cross-coupling, 0.10 gyroscope bias, 0.41 all accelerometer errors, 0.011 magnetometer noise only) while the reported yaw standard deviation is about 0.12 degrees (margin about 0.24 degrees). The filter models only white noise on the magnetometer, so its heading covariance is over-confident by a factor of about 50 once the sensor has systematic errors. Pitch under rotation fails probably because of gyroscope scale and cross-coupling errors (not verified).
  - 6DoF position error inside the 95% ellipsoid (`ConfidenceFactor.joint(0.95, 3)`, default `PoseFilterSettings`, covariance in the local NED frame), rest 60 s (2020 checks): 1.000 at 50 / 200 / 500 Hz for the true attitude, the Kalman attitude and the complementary attitude (asserted for the first two). Move 0.5 m and stop, 30 s (820 checks): 1.000 for the true attitude and the Kalman attitude; 0.000 for the complementary attitude at the three rates (`@Ignore`d; the position error is 0.27 to 0.30 m, see #17, and the covariance does not contain it). The 1.000 shares are conservative (nothing outside), which says nothing about being tight.
  - Not tested: heading of the 6DoF pose filter block (consider state, never corrected) is not separately measured; the Kalman attitude yaw result above covers the heading uncertainty of the source.
  - [x] Task 9.1. Add `simulation/scenarios/UncertaintyScenariosTest.kt` using `SensorStreamSimulator`,
    `ImuErrorModel.TYPICAL_PHONE`, `Trajectories`, `ScenarioSupport` at 50, 200 and 500 Hz, with a fixed seed set (about
    20 runs per case, short enough for the suite to stay fast). Kalman attitude at rest and with a slow rotation:
    the share of samples whose true roll and pitch error is inside `errorMarginFactor · σ` (95%), and the normalised
    estimation error squared of the 3x3 small-angle covariance, must not be over-confident (coverage at least 0.80).
    6DoF rest for 60 s and a 0.5 m move and stop: the true position error is inside the 95% error ellipsoid
    (`ConfidenceFactor.joint(0.95, 3)`) for at least 80% of the samples after convergence.
  - [x] Task 9.2. Assert the correct behaviour. Where a case is genuinely inconsistent (for example heading, which is a
    consider state, or the complementary source in the 6DoF pipeline, whose tilt error comes from linear acceleration),
    record it as an `@Ignore`d test that asserts the correct behaviour with the measured figures in its message, as
    `CLAUDE.md` asks, and list the numbers in task 11.
  - [x] Task 9.3. Delegate running these scenario tests to the `iru-gate-runner` agent (selector
    `*UncertaintyScenariosTest`) so the output does not fill the main context.
- [x] **Task 10. Sample app** _(android)_ — `LocalPoseEstimatorActivity.kt`, `AttitudeActivity.kt`, `UncertaintyReadout.kt` (new, license header added), `activity_local_pose_estimator.xml`, `strings.xml`; tests `UncertaintyReadoutTest` (4, every branch of the helper), 2 new render tests each in `LocalPoseEstimatorActivityTest` and `AttitudeActivityTest`. App unit tests (all of `:app`) pass; the app has no unit-test coverage task wired, so the coverage figure is not available (the helper is fully exercised). `:lib:lintDebug` and `:app:lintDebug` report 0 issues; Detekt, ktlint and Spotless are not wired. Instrumented and screenshot UI tests were not run (no device); the only layout change is four hidden-by-default text views.
  - [x] Task 10.1. `app/src/main/java/com/irurueta/android/navigation/inertial/LocalPoseEstimatorActivity.kt` and its
    layout and `strings.xml`: enable `estimatePositionCovariance` and `estimateAttitudeCovariance`; show the per-axis
    95% margins (N, E, D) and the horizontal ellipse semi-axes next to the existing `position_standard_deviation`, and
    the roll/pitch/yaw margins when the Kalman source is selected, or the Android heading accuracy for the
    rotation-vector source. Add the numbers to the `UiState` data class the activity already uses. Read the activity
    and layout first and follow their existing patterns (views are looked up by id and updated from one state object).
  - [x] Task 10.2. `AttitudeActivity` (find it under `app/src/main/java/...`): when the Kalman source is selected, enable
    `estimateCovariances`, read the margins and show roll/pitch/yaw ± margin; leave the other sources unchanged.
  - [x] Task 10.3. Keep the view-model-level logic that formats these values in a small pure function with a unit test
    under `app/src/test` if the app already has such tests; otherwise cover it with the lib-level getters only. Compile
    with `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`.

### Group 6 — Documentation (Parallelizable: yes)

- [x] **Task 11. Documentation and changelog** _(android)_ — documentation only: KDoc `@see` pointers added to the 4 uncertainty classes and 3 estimator/processor classes, `lib/module.md` package section, new `uncertainty.adoc` (registered in `nav.adoc`), links in 6 pages, `CLAUDE.md` known limits, `CHANGELOG.md`. `:lib:compileDebugKotlin :lib:dokkaGenerate` pass; Antora build with no warnings, 23 Mermaid diagrams valid, nav check OK. No code behaviour changed, so no new tests or coverage; UI screenshots not touched (no device).
  - [x] Task 11.1. Complete KDoc for every new public class, property and function (equations, frames, units, the
    half-angle versus full-angle conventions, the confidence semantics, the allocation behaviour), with the `@see`
    pointer to the new docs page as the other classes do.
  - [x] Task 11.2. Add `docs/modules/ROOT/pages/uncertainty.adoc`: data flow from `P` to the outputs, the conversion
    table (small angle, quaternion, Euler, rotation vector; local NED, pose frame, ECEF, geodetic) with the Jacobians and
    the Groves references (eqs. 2.105, 2.106, 2.118, 2.119, 2.150), per-axis margin versus joint region (with the 85% and
    72% figures and irurueta-geometry#88 / #66), which estimators support what, the listener and getters, cost, the
    consistency figures measured in task 9, and the limits (tuning is unvalidated, heading is a consider state, first
    order only, gimbal lock, nothing measured on a device). Register it in `docs/modules/ROOT/nav.adoc`.
  - [x] Task 11.3. Update `kalman-attitude.adoc`, `attitude-estimators.adoc`, `pose-error-state-filter.adoc`,
    `pose-estimators.adoc`, `sample-app.adoc` and `simulation-tests.adoc` with links and the new capabilities, and the
    "Known limits" notes of `CLAUDE.md` if a limit changed (for example the consistency findings).
  - [x] Task 11.4. Add a `CHANGELOG.md` entry under the unreleased section if the file has one.
  - [x] Task 11.5. Run `/iru-update-docs` and build the site with the repository's docs build; fix broken cross-references.
