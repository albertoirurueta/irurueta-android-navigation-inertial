# Module app

Sample Android application for the inertial navigation library. It shows each estimator of the
`lib` module on its own screen: device orientation from the leveling, relative gyroscope,
geomagnetic, Android, complementary and Kalman attitude estimators, 6DoF pose from the local pose
estimator, and a sensor recorder that writes raw sensor samples to files. The 3DoF attitude is
rendered as a rotating cube and the 6DoF pose as a cube fixed in a virtual scene.

# Package com.irurueta.android.navigation.inertial

Activities of the sample app. `MainActivity` is the launcher screen with one button per demo
screen. Each demo activity (for example `LocalPoseEstimatorActivity`, `ComplementaryAttitudeEstimatorActivity`
or `KalmanAbsoluteAttitudeActivity`) reads its configuration from the intent, creates the matching
estimator from `lib` and displays its output as text and, for orientation and pose, as a cube
rendered with `irurueta-android-gl-cube`. `LocalPoseEstimatorActivity` restarts its estimator
whenever the attitude source changes or a location becomes available. `SensorRecorderActivity`
writes raw sensor samples through `SensorRecordingWriter`, with file names built by `SensorRecordingFiles`.

The calibration experiment is also in this package. `CalibrationExperimentActivity` hosts
`CalibrationExperimentScreen`, whose logic is in `CalibrationExperimentViewModel`. The view model runs
a `CalibrationRunner` (`AndroidCalibrationRunner`, an accelerometer calibrator from `lib`) and stores
its `CalibrationResult` through `CalibrationResultStore`. It also runs every `ExperimentVariant` at the
same time through an `ExperimentEngine` (`AndroidExperimentEngine`, one pose estimator per variant)
and computes the `ExperimentMetrics` of each one: attitude drift, error after a rotation and position
error. `ExperimentReport` formats those metrics as text or JSON, with the device information read by
`DeviceInfoReader`, and `VariantMetricsRow` renders one variant. The metrics are measured on the
device, so they are the evidence for whether a calibration improves 3DoF and 6DoF results.
