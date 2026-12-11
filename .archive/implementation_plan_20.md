# Implementation plan: sample app, fix 6DoF rendering, threading and add diagnostics

## Task summary

Issue #20: the sample app is how 3DoF and 6DoF results are judged, and today it adds its own errors on top of the
library's. The issue text predates #16, #17 and #19, so part of it is already fixed (see "Current code state"). This
plan covers what is still open: the 6DoF rendering (cube placement, camera conversion, margin, display rotation), the
remaining data race on the rotation in the attitude screens, text updates at about 10 Hz, on-screen diagnostics, a
reset button, a switch that applies the stored calibration, a reduced screen list and instrumented smoke tests.

Decisions (user answers on 2026-12-05 unless marked "plan choice"):

- **6DoF scene: both renderers, chosen on screen (user decision).** The 6DoF screen gets a selector between
  (a) a new app-local OpenGL scene (floor grid plus several reference cubes) and (b) the existing `CubeTextureView`
  with a single cube. Both are driven by the same unit-tested conversion from the library pose to the GL view
  transform. The scene is the default.
- **Screen list (user decision).** One 3DoF screen with a source selector (Android rotation vector, complementary,
  Kalman), the 6DoF screen, the sensor recorder and the calibration experiment. The Leveling, Geomagnetic,
  RelativeGyroscope and the three per-estimator attitude activities are removed from the app only; the library
  classes stay.
- **Calibration (user decision).** The 3DoF and 6DoF screens get a "use stored calibration" switch that loads the
  result stored by the calibration experiment screen (`CalibrationResultStore`) and sets it on the estimator. The
  switch is hidden when nothing is stored.
- **Smoke tests (user decision).** One launch-and-assert test per screen under `app/src/androidTest` (compiled in this
  change, run only with a device connected), plus Robolectric tests in the normal unit suite.
- **Scene frame (plan choice).** The scene is defined in the estimator's start frame (ENU-style, z up), so the floor
  grid is horizontal. Objects are anchored from the first pose `T0` (reference cube at `T0·(0, 0, -d)`, i.e. `d`
  meters in front of the screen's back). The GL view matrix is `T⁻¹`; this is the same camera as the issue's
  `T0⁻¹·T` applied to objects expressed in the first device frame.
- **Device to camera axes (plan choice, issue item 5).** Android device axes (x right, y up, z out of the screen) are
  the OpenGL eye axes (x right, y up, looking along -z) when the display is in its natural orientation, so no fixed
  axis swap is needed; only the display rotation is compensated. A known-pose test fixes this.
- **Display rotation (plan choice).** The 6DoF screen is locked to the orientation it was opened in
  (`android:screenOrientation="locked"`), so rotating the device does not recreate the activity and reset the pose,
  and the view matrix compensates the display rotation read at start.
- **Sensor recording (plan choice).** `SensorRecorderActivity` (added by #13/#19) is the sensor-recording option; it
  stays in the menu and gets a smoke test. No recording switch is added to the pose screen.
- **Upstream (plan choice).** Nothing is changed in `irurueta-android-glutils` or `irurueta-android-gl-cube`. If the
  known-pose test of Task 6 shows that `CameraToOpenGlHelper` cannot produce the expected view matrix, the task
  reports the evidence and the text of an upstream issue; filing it is left to the user.

Source: GitHub issue #20
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "With a simulated or replayed pose, the cube appears in front of the user at start and stays world-fixed when the device rotates and translates." | Task 1, Task 2, Task 5, Task 6, Task 7 |
| 2 | "No frame renders a partially updated rotation." | Task 5, Task 6, Task 7, Task 8 |
| 3 | "The 6DoF screen works indoors without a location fix." (already true since #16; kept and re-tested) | Task 7, Task 10 |
| 4 | derived: the pose and attitude screens show sample rate, position, velocity, stationarity, time since reset and the angle to the Android rotation vector, with text refreshed at about 10 Hz | Task 3, Task 4, Task 7, Task 8 |
| 5 | derived: the launcher lists only the 3DoF screen, the 6DoF screen, the recorder and the calibration experiment | Task 9 |
| 6 | derived: a stored calibration result can be applied from the 3DoF and 6DoF screens, and the 6DoF pose can be reset with a button | Task 7, Task 8 |
| 7 | derived: every remaining screen has an instrumented smoke test and the docs describe the new screens | Task 10, Task 11 |

## Current code state

Paths are relative to `app/src/main/java/com/irurueta/android/navigation/inertial` (`A`) unless stated. Project type
`android-library` with a sample app in `app/` (Views + OpenGL cube and Jetpack Compose, Robolectric tests in
`app/src/test`, `.ui-quality.yml`: accessibility `report`, directions ltr/rtl, themes light/dark).

Status of the issue's items on `develop`:

- **Items 1 and 2, still present.** `A/LocalPoseEstimatorActivity.kt` is the only 6DoF screen
  (`PoseEstimatorActivity` and `RelativePoseEstimatorActivity` no longer exist). It sets
  `cubeView.cubePosition = (0, 0, 0.5)`, and `CubeRenderer` (gl-cube, `onDrawFrame`, about line 528) translates the
  model by **minus** `cubePosition` and then writes `cubeRotation` into the 3x3 block, so the cube is at z = -0.5 of
  the start frame (below the start point). `updateCamera` calls `pose.inverse()` and then
  `pose.transform(initialCamera, camera)`; `CameraToOpenGlHelper.computeModelViewMatrix` (glutils) inverts the camera
  rotation again.
- **Item 3, still present.** Cube 0.25 m at 0.5 m, focal lengths about 2066 px, default near plane.
- **Item 4, still present** in the pose screen: no display rotation handling and no orientation lock.
- **Item 6, partly fixed.** The pose screen copies the pose (`A/EuclideanTransformation3DCopy.kt`) and coalesces
  updates (`A/UiThreadCoalescer.kt`). All six attitude activities still give the renderer one mutable `Quaternion`
  (`cubeView.cubeRotation = rotation`) that the UI thread then mutates in several steps (`toQuaternion`, `inverse`,
  `ENUtoNEDConverter.convert`, `Quaternion.product`) while the GL thread reads it.
- **Item 7, partly fixed.** `UiThreadCoalescer` keeps only the latest update, so text is set at the display rate, not
  at about 10 Hz.
- **Items 8, 9, 11, fixed.** The pose screen restarts its estimator in `onResume`, starts without a location and
  sets the position fields.
- **Item 10, moot.** `app/src/main/AndroidManifest.xml` has no `<permission>` and no `<uses-permission>`; permissions
  come from the library manifest merge.
- **Item 12.** No intent settings in the pose screen; there is no reset button.
- **Item 13.** `CalibrationExperimentScreen` + `A/CalibrationResultStore.kt` (`save`, `restore`, `clear`) exist;
  `app/src/androidTest/java` is empty.

Other facts used by the plan:

- `LocalPoseEstimator` (`lib/.../estimators/pose/LocalPoseEstimator.kt`): `OnPoseAvailableListener` runs on the
  collector thread with a reused `EuclideanTransformation3D` (rotation device to start frame, translation in meters,
  ENU-style axes); `getVelocity(DoubleArray)`, `isStationary`, `stationarityConfidence`,
  `positionStandardDeviation`, `velocityStandardDeviation`, `var calibration: CalibrationResult?`,
  `AttitudeSource { ROTATION_VECTOR, COMPLEMENTARY, KALMAN }`.
- Attitude estimators in the library: `AttitudeEstimator` (Android rotation vector), `ComplementaryAttitudeEstimator`,
  `KalmanAbsoluteAttitudeEstimator`, each with a `calibration` property (#19).
- Helpers in the library root package: `ENUtoNEDConverter`, `DisplayOrientationHelper.getDisplayRotationRadians`.
- `A/MainActivity.kt` (545 lines) has 36 launch buttons over `activity_main.xml`; the manifest declares 9 activities.
- Test helpers: `app/src/test/.../UiScreenshots.kt`, `UiAccessibility.kt`, `LocalPoseEstimatorActivityTest.kt`
  (14 tests: behaviour, screenshots, accessibility report).
- Docs: `docs/modules/ROOT/pages/sample-app.adoc`, `ui/navigation.adoc`, `ui/screens/*.adoc`, `ui/components/*.adoc`.

UI decomposition (new / changed / reused):

- 6DoF screen `LocalPoseEstimatorActivity` (changed)
  - Screen › Scene region › `PoseSceneView` (new; in: `PoseSceneState` = view matrix + anchors; out: none)
  - Screen › Scene region › `CubeTextureView` (reused; in: camera, cube position; out: surface changed)
  - Screen › Diagnostics region › text fields (changed; in: `PoseUiState` extended with sample rate, velocity, speed,
    time since reset; out: none)
  - Screen › Controls region › attitude-source selector (reused), render-mode selector (new; out: mode changed),
    reset button (new; out: reset), calibration switch (new; in: visible when a result is stored; out: toggled)
- 3DoF screen `AttitudeActivity` (new, replaces six activities)
  - Screen › `CubeTextureView` (reused; in: cube rotation)
  - Screen › Diagnostics region › text fields (new; in: `AttitudeUiState` = roll, pitch, yaw, sample rate, angle to
    rotation vector)
  - Screen › Controls region › source selector (new; out: source changed), calibration switch (new)
- Launcher `MainActivity` (changed): four buttons.
- `SensorRecorderScreen`, `CalibrationExperimentScreen` (reused, unchanged).

Visual states: 6DoF screen `relative`, `absolute`, `stationary` (existing) plus `cube-mode` and
`calibration-available`; 3DoF screen `rotation-vector`, `fused` (complementary or Kalman: the angle field is visible)
and `calibration-available`.

## Implementation steps

For every group, run the touched tests through the gate runner, not in the main conversation, e.g.
`Agent({description: "Run tests for *PoseViewTransformTest", subagent_type: "iru-gate-runner", prompt: "Invoke
Skill({skill: \"iru-android-test\", args: \"app/src/test/java/com/irurueta/android/navigation/inertial/PoseViewTransformTest.kt\"}) ..."})`.
New and edited files follow the member ordering in `CLAUDE.md`, carry the license header and complete KDoc that
explains the equations and frames, not only the call.

### Group 1 — pure helpers (Parallelizable: yes)

Independent classes with no Android dependency, each in its own new file with its own test file.

- [x] Task 1. Pose to GL view conversion `PoseViewTransform` _(android)_ — implemented in `PoseViewTransform.kt`; tests in `PoseViewTransformTest` (15 tests, pass); coverage not measured (coverage is not wired for `:app`); no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 1.1. Create `A/PoseViewTransform.kt`, an `internal object` with allocation-free functions:
    ```kotlin
    /** V = D(displayRotation) · T⁻¹, column-major 4x4 for OpenGL; world = start frame. */
    fun viewMatrix(pose: EuclideanTransformation3D, displayRotationRadians: Double, result: FloatArray)
    /** Point `distance` meters in front of the pose: T·(0, 0, -distance). */
    fun pointInFront(pose: EuclideanTransformation3D, distance: Double, result: DoubleArray)
    /** T0⁻¹·T, the pose relative to the first pose. */
    fun relativePose(first: EuclideanTransformation3D, pose: EuclideanTransformation3D,
                     result: EuclideanTransformation3D)
    ```
    With `R` the device-to-start rotation and `t` the translation: rotation block of `V` is `Rᵀ`, translation is
    `-Rᵀ·t`, then a rotation of `-displayRotation` about the eye z axis is applied on the left. Document the axes
    (device x right, y up, z out of the screen = GL eye axes) in the KDoc.
  - [x] Task 1.2. Create `app/src/test/java/com/irurueta/android/navigation/inertial/PoseViewTransformTest.kt` with
    known-pose tests: identity pose gives the identity view; a point from `pointInFront(T, d)` maps to eye
    coordinates `(0, 0, -d)` for random `T`; translating the device +x moves a world point to -x in eye
    coordinates; a yaw of the device to the left moves a point in front to the right; a world-fixed point keeps
    its world coordinates under random rotations and translations (`V⁻¹·V·p = p`, and `V·p` equals `Rᵀ(p - t)`
    computed independently with `Quaternion`); display rotations 0, 90, 180, 270 degrees; `relativePose(T0, T0)`
    is the identity.
- [x] Task 2. Scene geometry and projection `SceneGeometry` _(android)_ — implemented in `SceneGeometry.kt`; tests in `SceneGeometryTest` (22 tests, pass); coverage not measured (coverage is not wired for `:app`); no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 2.1. Create `A/SceneGeometry.kt`, an `internal object` with: `gridLines(halfExtent: Float, step: Float,
    z: Float): FloatArray` (line-segment vertices of a horizontal grid), `cubeTriangles(size: Float): FloatArray`
    (36 vertices centred at the origin), `perspective(fovYDegrees: Float, aspect: Float, near: Float, far: Float,
    result: FloatArray)` and `focalLengthPixels(fovDegrees: Double, sizePixels: Int): Double`
    (`f = (size/2) / tan(fov/2)`), plus the scene constants: `FOV_Y_DEGREES = 60f`, `NEAR = 0.05f`, `FAR = 100f`,
    `CUBE_SIZE = 0.25f`, `CUBE_DISTANCE = 2.0`, `GRID_HALF_EXTENT = 10f`, `GRID_STEP = 0.5f`,
    `FLOOR_DROP = 1.2` (assumed height of the device above the floor, meters).
  - [x] Task 2.2. Create `SceneGeometryTest.kt`: vertex counts, grid lines lie on `z`, spacing equals `step`, cube
    vertices are at `±size/2`, the perspective matrix maps a point on the near plane centre to NDC z = -1 and on
    the far plane to +1, `focalLengthPixels` round-trips with the field of view.
- [x] Task 3. Rate helpers `RateLimiter` and `SampleRateMeter` _(android)_ — implemented in `RateLimiter.kt` and `SampleRateMeter.kt`; tests in `RateLimiterTest` (14) and `SampleRateMeterTest` (17), pass; coverage not measured (coverage is not wired for `:app`); no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 3.1. Create `A/RateLimiter.kt`: `internal class RateLimiter(private val minIntervalNanos: Long)` with
    `fun tryAcquire(nowNanos: Long): Boolean` (true at most once per interval; first call true) and `fun reset()`.
    Used to refresh text at 10 Hz (`TEXT_INTERVAL_NANOS = 100_000_000`).
  - [x] Task 3.2. Create `A/SampleRateMeter.kt`: `internal class SampleRateMeter(windowNanos: Long = 1e9)` with
    `fun onSample(timestampNanos: Long)`, `val rateHz: Double` (samples per second over the last complete window,
    `NaN` before the first window) and `fun reset()`. No allocation per sample.
  - [x] Task 3.3. Create `RateLimiterTest.kt` and `SampleRateMeterTest.kt` with synthetic timestamps at 50, 200 and
    500 Hz, a rate change between windows, and non-monotonic timestamps (ignored).
- [x] Task 4. Attitude comparison `AttitudeDiagnostics` _(android)_ — implemented in `AttitudeDiagnostics.kt`; tests in `AttitudeDiagnosticsTest` (7 tests, pass); coverage not measured (coverage is not wired for `:app`); no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 4.1. Create `A/AttitudeDiagnostics.kt`: `internal object` with
    `fun angleBetweenRadians(a: Quaternion, b: Quaternion): Double` = `2·acos(min(1, |a·b|))` on the normalised
    quaternions (the rotation angle of `a⁻¹ ⊗ b`, sign-insensitive), without modifying the inputs.
  - [x] Task 4.2. Create `AttitudeDiagnosticsTest.kt`: equal attitudes give 0, `q` and `-q` give 0, a known rotation
    of 30 degrees about a random axis gives 30 degrees, symmetry, non-normalised inputs.

### Group 2 — renderers (Parallelizable: yes)

Both depend on Group 1 and touch different files.

- [x] Task 5. App-local scene `PoseSceneRenderer` and `PoseSceneView` _(android)_ — implemented (`PoseSceneState.kt`, `PoseSceneRenderer.kt`, `PoseSceneView.kt`, `strings.xml`), tests in `PoseSceneRendererTest` (14) and `PoseSceneViewTest` (2), pass; coverage not measured (coverage is not wired for `:app`); no new Lint issues (Detekt/Spotless/ktlint not wired). UI: `PoseSceneView` has no screenshot capture (a GL surface cannot be captured under Robolectric; to be captured with its host screen in Task 7), accessibility `report`: 0 violations; device stage not run.
  - [x] Task 5.1. Create `A/PoseSceneState.kt`: immutable snapshot handed to the GL thread,
    `internal class PoseSceneState(val viewMatrix: FloatArray, val cubeCenters: FloatArray, val floorZ: Float)`
    (arrays are never modified after construction).
  - [x] Task 5.2. Create `A/PoseSceneRenderer.kt`: `internal class PoseSceneRenderer : GLSurfaceView.Renderer`
    (GLES 2.0, one colour shader). It holds `private val state = AtomicReference<PoseSceneState?>()`;
    `fun setState(state: PoseSceneState?)` is the only entry from other threads; `onDrawFrame` reads the reference
    once per frame and draws the grid (lines, translated to `floorZ`) and one cube per centre with
    `MVP = projection · view · model`. `onSurfaceChanged` builds the projection with
    `SceneGeometry.perspective(FOV_Y_DEGREES, width/height, NEAR, FAR)`. With no state it only clears. Keep the
    matrix composition in an internal function `computeMvp(...)` so it is testable without GL.
  - [x] Task 5.3. Create `A/PoseSceneView.kt`: `internal class PoseSceneView(context, attrs) : GLSurfaceView` that
    sets `setEGLContextClientVersion(2)`, the renderer, `renderMode = RENDERMODE_CONTINUOUSLY`, a content
    description (`R.string.pose_scene_description`, new string) and exposes `fun setState(PoseSceneState?)`.
  - [x] Task 5.4. Create `PoseSceneRendererTest.kt` (Robolectric, no GL calls): `computeMvp` of a cube centre placed
    with `PoseViewTransform.pointInFront(T0, CUBE_DISTANCE)` and the view of `T0` projects to the NDC centre with
    depth inside (-1, 1); the same cube stays at the same world position while the view of a rotated and translated
    pose moves it on screen as expected (left/right, up/down signs); `setState` from another thread is seen as a
    whole (the reference read returns either the old or the new instance; assert identity, never a mix).
- [x] Task 6. `CubeTextureView` conversion `PoseCubeCamera` and known-pose test against glutils _(android)_ —
  implemented in `PoseCubeCamera.kt`; tests in `PoseCubeCameraTest` (15 tests, pass, none `@Ignore`d); coverage not measured (coverage is not wired for `:app`); no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 6.1. Create `A/PoseCubeCamera.kt`: `internal object` with
    `fun createCamera(pose: EuclideanTransformation3D, displayRotationRadians: Double, width: Int, height: Int):
    PinholeCamera` (a **new** camera per call, intrinsics from `SceneGeometry.focalLengthPixels(FOV_Y_DEGREES,
    height)` with square pixels and the principal point at the view centre) and
    `fun cubePosition(anchor: DoubleArray): Point3D` returning **minus** the anchor, because `CubeRenderer`
    translates the model by `-cubePosition`. Choose the camera rotation and centre so that
    `CameraToOpenGlHelper.computeModelViewMatrix(camera)` equals `PoseViewTransform.viewMatrix(pose, ...)`; read
    `CameraToOpenGlHelper.computeModelViewMatrix` (glutils, about lines 240 to 345) to derive the convention and
    document it in the KDoc.
  - [x] Task 6.2. Create `PoseCubeCameraTest.kt`: for the identity pose and for random poses and the four display
    rotations, `CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(createCamera(...))` equals
    `PoseViewTransform.viewMatrix(...)` within 1e-5, and the model translation produced from
    `cubePosition(pointInFront(T0, d))` puts the cube at `(0, 0, -d)` in eye coordinates of `T0`.
  - [x] Task 6.3. If no camera rotation and centre can satisfy Task 6.2 (the helper is wrong, not only a different
    convention), keep the failing assertion as an `@Ignore`d test that states the correct behaviour, make
    `createCamera` compensate in the app, and write the evidence and the proposed text of an issue for
    `irurueta-android-glutils` in the task's progress note. Do not file the issue.
    Progress note: not triggered. glutils 1.2.0 `computeModelViewMatrix` returns `[Rcᵀ | C]` for a camera with
    rotation `Rc` and centre `C` (a different convention, not the world-to-camera `[Rc | -Rc·C]`), so any view
    matrix `[Rv | tv]` is reachable with `Rc = Rvᵀ`, `C = tv`; `createCamera` uses `Rc = R·Rz(ρ)`, `C = -Rcᵀ·t`.
    No `@Ignore`d test, no upstream issue required (an optional documentation issue text is in the task report).

### Group 3 — screens (Parallelizable: no — Tasks 7, 8 and 9 all edit `strings.xml`, `AndroidManifest.xml` and `MainActivity.kt`, and Task 9 removes activities that Task 8 replaces)

- [x] Task 7. Rework the 6DoF screen `LocalPoseEstimatorActivity` _(android)_ — implemented (`LocalPoseEstimatorActivity.kt`, `activity_local_pose_estimator.xml`, `strings.xml`, `AndroidManifest.xml`, `CalibrationResultStore.kt`, `CalibrationExperimentActivity.kt`; `DisplayRotation.kt` added in group validation: the display rotation falls back to the window manager's default display when the context reports none, as under Robolectric), tests in `LocalPoseEstimatorActivityTest` (30, pass) and `DisplayRotationTest` (4, pass); coverage not measured (coverage is not wired for `:app`); no new Lint issues (`:app` 23 -> 19 warnings; Detekt/Spotless/ktlint not wired). Manifest `tools:ignore` for `HighSamplingRate` and `LockedOrientationActivity`/`DiscouragedApi` left in place: the task requires the permission and the locked orientation. UI: 20 captures (5 states x ltr/rtl x light/dark), accessibility `report`: 0 violations; device stage not run.
  - [x] Task 7.1. `app/src/main/res/layout/activity_local_pose_estimator.xml`: add `PoseSceneView` (`@+id/scene`)
    over the same area as the cube view (only one visible), a render-mode `RadioGroup` (`@+id/render_mode` with
    `render_mode_scene` checked and `render_mode_cube`), a reset button (`@+id/reset`), a calibration
    `SwitchCompat` (`@+id/use_calibration`, `GONE` by default) and text fields `sample_rate`, `velocity` (three
    components and the speed) and `time_since_reset`. Add the strings to `app/src/main/res/values/strings.xml`
    (formats with units: Hz, m/s, s). Touch targets at least 48dp and every control labelled.
  - [x] Task 7.2. `app/src/main/AndroidManifest.xml`: set `android:screenOrientation="locked"` on
    `LocalPoseEstimatorActivity` and declare the permissions the app uses explicitly
    (`<uses-permission>` for `ACCESS_FINE_LOCATION` and `HIGH_SAMPLING_RATE_SENSORS`) so the app does not depend on
    the library manifest merge.
  - [x] Task 7.3. `A/LocalPoseEstimatorActivity.kt`, rendering: remove `initialCamera`, `camera`, `updateCamera`,
    the focal-length constants and `createCamera`. Keep the first pose after each start (`firstPose`, set on the
    first notification of the current estimator) and compute from it, once, the anchors: the main cube at
    `PoseViewTransform.pointInFront(T0, CUBE_DISTANCE)`, two more reference cubes (e.g. 1 m to each side of it at
    the same height) and `floorZ = T0.z - FLOOR_DROP`. On each coalesced update build one new `PoseSceneState`
    (scene mode) or one new `PinholeCamera` from `PoseCubeCamera.createCamera` (cube mode, with
    `cubeView.cubeSize = CUBE_SIZE` and `cubeView.cubePosition = PoseCubeCamera.cubePosition(anchor)` set once per
    start) and hand it over by a single reference assignment. Read the display rotation once in `onResume`
    (`DisplayOrientationHelper.getDisplayRotationRadians`). The render-mode selector switches the visible view and
    calls `onPause`/`onResume` of the two GL views accordingly, without restarting the estimator.
  - [x] Task 7.4. Same file, diagnostics and controls: feed a `SampleRateMeter` with the listener timestamps on the
    collector thread; extend `PoseUiState` with `sampleRateHz`, `velocityX/Y/Z`, `speed` and
    `secondsSinceReset` (from the first timestamp of the current estimator); refresh the text fields only when a
    `RateLimiter(TEXT_INTERVAL_NANOS)` grants it, while the scene state is updated on every coalesced update. The
    reset button calls `restartEstimator()` (which also clears `firstPose`, the meter and the limiter). The
    calibration switch is visible when `CalibrationResultStore(file).restore()` is not null (read in `onResume`,
    same file location the calibration experiment screen uses; reuse its path constant, extracting it if it is
    private); toggling it restarts the estimator with `estimator.calibration = result` set before `start()`.
  - [x] Task 7.5. Update `LocalPoseEstimatorActivityTest.kt`: keep the existing behaviour tests green; add tests
    for: the scene is the default and the cube view is hidden; switching render mode swaps visibility and keeps the
    same estimator; the first pose fixes the anchors and a later pose does not move them; a replayed sequence of
    poses (rotation then translation) leaves the main cube at the same world position and produces the expected
    view matrices (compare with `PoseViewTransform`); reset creates a new estimator and clears the anchors and the
    time since reset; text is refreshed at most every 100 ms for a burst of poses at 500 Hz while every coalesced
    update still reaches the scene; the calibration switch is hidden with no stored result, visible with one, and
    sets `calibration` on the new estimator; works with no location (existing test). Add the `cube-mode` and
    `calibration-available` states to the screenshot matrix (ltr/rtl, light/dark) and to the accessibility report,
    following the coding skill's `reference/ui-contract.md`.
- [x] Task 8. Single 3DoF screen `AttitudeActivity` _(android)_ — implemented (`AttitudeActivity.kt`, `activity_attitude.xml`, `strings.xml`, `AndroidManifest.xml`), tests in `AttitudeActivityTest` (25, pass); coverage not measured (coverage is not wired for `:app`); no new Lint issues (`:app` 23 -> 19 warnings; Detekt/Spotless/ktlint not wired). Deviation: `AttitudeEstimator` (rotation vector) has no `calibration` property, so the calibration switch is disabled for that source and the reference estimator is never calibrated. UI: 12 captures (3 states x ltr/rtl x light/dark), accessibility `report`: 0 violations; device stage not run.
  - [x] Task 8.1. Create `app/src/main/res/layout/activity_attitude.xml` (cube view, roll, pitch, yaw, heading
    accuracy, `sample_rate`, `angle_to_rotation_vector`, a source `RadioGroup` with rotation vector (checked),
    complementary and Kalman, and a `use_calibration` switch) and the strings.
  - [x] Task 8.2. Create `A/AttitudeActivity.kt`: starts the estimator of the selected source in `onResume` and
    stops it in `onPause` (`AttitudeEstimator` with `AttitudeSensorType.ABSOLUTE_ATTITUDE`,
    `ComplementaryAttitudeEstimator` or `KalmanAbsoluteAttitudeEstimator`, all with `SensorDelay.GAME` and default
    settings); changing the source or the calibration switch restarts it. When the source is complementary or
    Kalman a second `AttitudeEstimator` (rotation vector) runs as the reference and the screen shows
    `AttitudeDiagnostics.angleBetweenRadians(selected, reference)` in degrees (field hidden for the rotation-vector
    source). On the collector thread copy the attitude into a new `Quaternion`; on the coalesced UI update compute
    the cube rotation in a **local, new** `Quaternion` (inverse, `ENUtoNEDConverter.convert`, display rotation
    product, as the current activities do) and assign it to `cubeView.cubeRotation` as the last step, so the
    renderer never holds an instance that is later modified. Text through `RateLimiter` at 10 Hz and the sample
    rate through `SampleRateMeter`. Expose `internal` hooks (`onAttitudeAvailable(...)`, `render(AttitudeUiState)`)
    as `LocalPoseEstimatorActivity` does, so tests do not need sensors.
  - [x] Task 8.3. Create `AttitudeActivityTest.kt` (Robolectric): the default source and the estimator type per
    source; restart on source change; pause stops and resume starts; notifications of a replaced estimator are
    ignored; the instance given to `cubeView.cubeRotation` is not modified by later updates (keep a copy of its
    values, send another attitude, compare); the angle field is hidden for the rotation vector and shows the
    expected angle for a known pair of attitudes; text rate limit; calibration switch as in Task 7.5; screenshots
    for `rotation-vector`, `fused` and `calibration-available` (ltr/rtl, light/dark) and the accessibility report.
  - [x] Task 8.4. Register `AttitudeActivity` in `app/src/main/AndroidManifest.xml`.
- [x] Task 9. Reduce the screen list in `MainActivity` and remove the replaced screens _(android)_ — implemented
  (`MainActivity.kt`, `activity_main.xml`, `strings.xml`, `AndroidManifest.xml`, `app/module.md`; six activities and
  six layouts deleted), tests in `MainActivityTest` (9, pass); coverage not measured (coverage is not wired for `:app`); no new Lint issues (`:app` 23 -> 19 warnings; Detekt/Spotless/ktlint not wired). The 4 baseline UnusedResources are gone. UI: 4 captures (default x ltr/rtl x light/dark), accessibility `report`: 0 violations; device stage not run.
  - [x] Task 9.1. `A/MainActivity.kt` and `app/src/main/res/layout/activity_main.xml`: leave four buttons (3DoF
    attitude, 6DoF pose, sensor recorder, calibration experiment) and remove the other 32 with their fields,
    listeners, strings and intent extras.
  - [x] Task 9.2. Delete `A/AttitudeEstimatorActivity.kt`, `A/ComplementaryAttitudeEstimatorActivity.kt`,
    `A/KalmanAbsoluteAttitudeActivity.kt`, `A/GeomagneticAttitudeEstimatorActivity.kt`,
    `A/LevelingEstimatorActivity.kt`, `A/RelativeGyroscopeAttitudeEstimatorActivity.kt`, their layouts
    (`activity_attitude_estimator.xml`, `activity_complementary_attitude_estimator.xml`,
    `activity_kalman_absolute_attitude_estimator.xml`, `activity_geomagnetic_attitude_estimator.xml`,
    `activity_leveling_estimator.xml`, `activity_relative_gyroscope_attitude_estimator.xml`), their manifest
    entries and the strings only they use. Check with `grep` that nothing else references them, then compile
    (`./gradlew :app:compileDebugKotlin`) and run `./gradlew :app:lintDebug` for unused resources.
  - [x] Task 9.3. Create `MainActivityTest.kt` (Robolectric): the four buttons exist, each starts the expected
    activity (`shadowOf(activity).nextStartedActivity`), screenshots (ltr/rtl, light/dark) and accessibility
    report.

### Group 4 — instrumented smoke tests (Parallelizable: yes)

- [x] Task 10. Smoke tests under `app/src/androidTest` _(android)_ — implemented (`app/build.gradle.kts`,
  `ScreensSmokeTest.kt`; `gradle/libs.versions.toml` unchanged, the Compose UI test alias already existed), tests in
  `ScreensSmokeTest` (5 instrumented tests, compiled with `:app:compileDebugAndroidTestKotlin` and **not run**:
  `adb devices` listed no device or emulator, so the device stage is unverified); unit suite green
  (`testDebugUnitTest`: `:app` 360, `:lib` 7907 with 8 skipped); coverage not measured (coverage is not wired for
  `:app`, and the change adds no main class); no new Lint issues (`:app` 19 -> 19 warnings; the default Lint report
  does not analyse `androidTest` sources; Detekt/Spotless/ktlint not wired). To check on the first device run: the
  6DoF test dismisses the location permission dialog with a back key event and its timing is unproven.
  - [x] Task 10.1. Check `app/build.gradle.kts` for `testInstrumentationRunner` and the `androidTestImplementation`
    dependencies (`androidx.test.ext:junit`, `espresso-core`, Compose UI test for the two Compose screens) and add
    what is missing through `gradle/libs.versions.toml`.
  - [x] Task 10.2. Create `app/src/androidTest/java/com/irurueta/android/navigation/inertial/ScreensSmokeTest.kt`:
    one test per screen (`MainActivity`, `AttitudeActivity`, `LocalPoseEstimatorActivity`,
    `SensorRecorderActivity`, `CalibrationExperimentActivity`) that launches it with `ActivityScenario`, asserts a
    key view or node is displayed, moves it to `RESUMED`, waits briefly and closes it without a crash. The 6DoF
    test runs without granting the location permission and asserts the scene and the relative position fields are
    shown.
  - [x] Task 10.3. Verify with `./gradlew :app:compileDebugAndroidTestKotlin`. Run
    `./gradlew :app:connectedDebugAndroidTest` only if a device or emulator is connected (`adb devices`);
    otherwise record in the progress note that the tests were compiled and not run.
    Progress note: `:app:compileDebugAndroidTestKotlin` passed; no device or emulator connected, so the tests were
    compiled and not run.

### Group 5 — documentation (Parallelizable: yes)

- [x] Task 11. Update the docs — documentation only (no code, no tests, no coverage or code-quality change). Docs:
  `sample-app.adoc` rewritten, `ui/index.adoc`, `ui/navigation.adoc`, `ui/screens/LocalPoseEstimatorActivity.adoc`
  updated, `ui/screens/AttitudeActivity.adoc` and `ui/screens/MainActivity.adoc` created, `nav.adoc`, and stale
  mentions fixed in `complementary-attitude.adoc`, `kalman-attitude.adoc` and `index.adoc`; `CLAUDE.md` and
  `CHANGELOG.md` updated. Screenshots: 24 added, 12 replaced, 29 unchanged, 0 deleted under `images/ui`;
  `.ui-screenshots/` discarded. Antora build clean, nav check and Mermaid check (10 diagrams) passed. External
  documentation systems skipped on instruction. Follow-up outside the task: `README.md` still says the sample app
  "exercises every estimator".
  - [x] Task 11.1. Run `/iru-update-docs`: refresh `docs/modules/ROOT/pages/ui` (navigation with the four entries,
    the `LocalPoseEstimatorActivity` page with the scene, render modes, reset, calibration switch and diagnostics,
    a new `AttitudeActivity` page, a `MainActivity` page), replace the screenshots of changed screens and discard
    the unused ones.
  - [x] Task 11.2. `docs/modules/ROOT/pages/sample-app.adoc`: describe the reduced screen list, the pose to view
    conversion (`V = D·T⁻¹`, the anchors from the first pose, why device axes equal GL eye axes, the minus sign of
    `cubePosition` in gl-cube and the camera convention found in Task 6), the atomic handoff to the GL thread, the
    10 Hz text rate, the diagnostics and their units, the orientation lock, and the limits (the floor height is an
    assumed 1.2 m; instrumented tests need a device).
  - [x] Task 11.3. `CLAUDE.md`: update the `app` line under "Modules" and the "Device" entry under "Known state"
    (screens that remain, what the app now measures on screen, still not validated on a device).
  - [x] Task 11.4. `CHANGELOG.md`: add the change under the unreleased section, if the file has one.
