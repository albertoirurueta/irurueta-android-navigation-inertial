# Module app

Sample Android application for the inertial navigation library. It has four screens: the 3DoF
attitude of the device rendered as a rotating cube, with the Android rotation vector, the
complementary or the Kalman attitude estimator as its source; the 6DoF pose from the local pose
estimator rendered as a cube fixed in a virtual scene; a sensor recorder that writes raw sensor
samples to files; and a calibration experiment that measures on the device whether a calibration
improves the first two.

# Package com.irurueta.android.navigation.inertial

Activities of the sample app. `MainActivity` is the launcher screen with one button per screen:
`AttitudeActivity`, `LocalPoseEstimatorActivity`, `SensorRecorderActivity` and
`CalibrationExperimentActivity`. It starts them without intent extras, because each screen offers
its own options. `AttitudeActivity` creates the attitude estimator of the selected source from `lib`
and displays its output as text and as a cube rendered with `irurueta-android-gl-cube`.
`LocalPoseEstimatorActivity` does the same for the pose and restarts its estimator
whenever the attitude source changes or a location becomes available. `SensorRecorderActivity`
writes raw sensor samples through `SensorRecordingWriter`, with file names built by `SensorRecordingFiles`.

Every screen calls `SystemBarInsets.apply` once, right after `setContentView`. It pads the content by
the system bars, the display cutout and the on-screen keyboard: the app targets SDK 37, so from
Android 15 the screens are drawn edge to edge, behind the title and navigation bars, and would be
covered without that padding.

The calibration experiment is also in this package. `CalibrationExperimentActivity` hosts
`CalibrationExperimentScreen`, whose logic is in `CalibrationExperimentViewModel`. The view model runs
a `CalibrationRunner` (`AndroidCalibrationRunner`, the accelerometer, gyroscope and magnetometer
calibrator from `lib`, with `NoiseEstimators` measuring a noise profile at rest) and stores
its `CalibrationResult` through `CalibrationResultStore`. It also runs every `ExperimentVariant` at the
same time through an `ExperimentEngine` (`AndroidExperimentEngine`, one pose estimator per variant)
and computes the `ExperimentMetrics` of each one: attitude drift, error after a rotation and position
error. `ExperimentReport` formats those metrics as text or JSON, with the device information read by
`DeviceInfoReader`, and `VariantMetricsRow` renders one variant. The metrics are measured on the
device, so they are the evidence for whether a calibration improves 3DoF and 6DoF results.

The 6DoF scene and the numbers on screen are built from pure helpers. `SceneGeometry` builds the
vertices of the floor grid and of the cube and holds the constants of the virtual camera, and `PoseViewTransform`
turns a pose into the view matrix of that world-fixed scene and into the point in front of the device.
`RateLimiter` lets text refresh at most ten times per second from sensor timestamps, `SampleRateMeter`
measures the sample rate actually delivered by the sensor, and `AttitudeDiagnostics` gives the angle
between two attitudes, such as a fused attitude and the Android rotation vector.

The rendering of the 6DoF scene is in the same package. `PoseSceneState` is a snapshot of
the pinhole camera, the cube centres and the floor height of one pose; the estimation thread publishes it
with `PoseSceneView.setState`, which hands it over to `PoseSceneRenderer` through a single atomic reference
swap so that a frame never mixes two poses. `PoseSceneRenderer` is the OpenGL ES 2.0 renderer that draws the
floor grid and the cubes with `MVP = P · V · M`, taking `P · V` from the `CameraConverter` of
irurueta-android-glutils, and `PoseSceneView` is the `GLTextureView` (same library) that hosts it.
`PoseCamera` converts the same pose into the pinhole camera and cube position that
`irurueta-android-gl-cube` needs to draw a cube fixed in the world, so the two rendering paths share one
convention.

The fused location screen, `FusedLocationActivity`, estimates the
position of a hand held phone in a floor plan (`FusedFloorPlan`, read by `FusedFloorPlanParser`) from the
inertial sensors and the Wi-Fi RTT ranges to the access points of the plan. `FusedLocationSession` wires
the ranging source (`RttRangingSource`), the Wi-Fi only solver (`WifiPositionSolver`) and the estimator
(`FusionEstimator`, adapted from `LocalPoseEstimator` by `LocalPoseFusionEstimator`), and publishes a
`FusedLocationUiState` that `FusedLocationScreen` draws with `FloorPlanCanvas`, `FusionHealthPanel`,
`CheckpointPanel` and `NearbyAccessPointsPanel` (access points found by `WifiAccessPointScanner`). Checkpoints of the plan are marked by hand and scored against both positions.
