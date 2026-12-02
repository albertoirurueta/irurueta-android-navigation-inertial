# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `ComplementaryAttitudeProcessor` and `ComplementaryAttitudeEstimator`: one complementary filter (gyroscope increment
  applied on the right of the body-to-NED quaternion, gains derived from the time constants `tiltTimeConstant` and
  `headingTimeConstant`, acceleration and magnetometer norm gates) with `TILT_ONLY` and `TILT_AND_HEADING` modes. It
  replaces the former fused, leveled-relative and double-fused processors and estimators. See the "Complementary attitude
  filter" documentation page, which also describes the device validation procedure.
- `StepType` (`EULER`, `RUNGE_KUTTA`) on `RelativeGyroscopeAttitudeProcessor` and `RelativeGyroscopeAttitudeEstimator`.
- `ROTATION_VECTOR` sensor in the Sensor Recorder and in the recording format, and `DeviceRecordingReplayTest`, which
  replays a device recording through the complementary filter and is skipped when no recording is present.
- Ground-truth simulation test fixture (test source set of `lib`): analytic trajectories, sensor stream simulator with
  error model, recording reader/replay, attitude runner and metrics, standard scenarios at 50/200/500 Hz and an
  `@Ignore`d known-bug scenario. Sample app `SensorRecorderActivity` records raw sensors to CSV for replay. See the
  "Ground-truth simulation tests" documentation page.
- `SyncPolicy` (`HOLD_LAST` default, `DELAY_AND_INTERPOLATE`) with `maxEmissionDelayNanoseconds` on synced sensor
  collectors, and `SyncedSensorMeasurement.sampleAgeNanoseconds(sensorType)` to expose how stale each sample is.
- `OnSensorStalledListener`, `stalledSensorListener` and `stalledSensorTimeoutNanoseconds` to report stalled sensors.
- `listenerHandler` on sensor collectors to be notified on a chosen `Handler` with copies of the measurements. Accuracy and
  stalled-sensor notifications are posted to the same handler.
- `numberOfDiscardedMeasurements` counter on synced sensor collectors.
- `sampleAgeNanoseconds` is negative when the only sample available is later than the measurement timestamp.
- Zero-velocity update (ZUPT) support in the pose estimators and processors, backed by new per-sensor measurement
  interfaces (`WithAccelerometerSensorMeasurement`, `WithAttitudeSensorMeasurement`, `WithGravitySensorMeasurement`,
  `WithGyroscopeSensorMeasurement`, `WithMagnetometerSensorMeasurement`) implemented by the synced sensor measurements.
- Pose estimators `EcefAbsolutePoseEstimator`, `LocalPoseEstimator` and `RelativePoseEstimator`, with their family of
  attitude-, accelerometer-fused and double-fused pose processors for ECEF absolute, local and relative poses.
- Common `AttitudeEstimator` base and `SensorType` enum for attitude estimation over synced sensor collectors.
- Kalman filter based `KalmanAbsoluteAttitudeEstimator` (with its processor, gyroscope predictor, accelerometer/magnetometer
  correctors, phi matrix estimators, process noise covariance integrators and external acceleration covariance
  estimators), with the new `useMagnetometer` option: `true` (default) gives absolute attitude, `false` gives relative
  attitude with the same filter (the heading is unobservable, so the accelerometer correction is restricted to roll and
  pitch). The processor and estimator listeners now also deliver the estimated gyroscope and accelerometer biases (and the
  covariances). See the "Kalman attitude filter" documentation page, which describes the algorithm and its limits.
- Kalman attitude filter settings (issue #15): `gyroscopeBiasNoisePsd` ((rad/s)^2/s, default 1e-8) and
  `accelerometerBiasNoisePsd` ((m/s^2)^2/s, default 1e-8) on `KalmanGyroscopePredictor`,
  `KalmanAbsoluteAttitudeProcessor` and `KalmanAbsoluteAttitudeEstimator`, which replace a fixed bias random walk of
  1e-6; and, on the processor, `initialGyroscopeBiasVariance` (default 1e-7), `initialAccelerometerBiasVariance`
  (default 1e-3) and `maxTimeIntervalSeconds` (default 1 s).
- Kalman attitude filter (issue #15): innovation gate on the magnetometer. When the Mahalanobis distance of the residual
  exceeds the chi-squared 99 % threshold (11.34), the magnetometer noise is inflated in proportion
  (`KalmanMagnetometerCorrector.noiseScale`), so a disturbance that keeps the norm and the dip of the field but rotates
  it horizontally is no longer fused at full gain.
- Sample app: `KalmanAbsoluteAttitudeActivity` has a magnetometer switch and shows the gyroscope and accelerometer biases
  and the attitude covariance trace. With the switch off it needs neither the location permission nor a location fix. Its
  launcher button is labelled "Kalman attitude".
- Antora documentation site under `docs/`.
- `toRawTriad()` on the accelerometer, gyroscope and magnetometer sensor measurements (and `convertRaw` on their triad
  converters) to get the reading without bias compensation. Calibration measurement generators and interval detectors use it.
- Gitflow GitHub Actions workflows: `develop` (build and tests), `main` release, `sync` and `security` scans, plus
  Dependabot configuration.

### Changed

- Sensor collectors now deliver events on their own background thread: collector and estimator listeners are no longer
  invoked on the main thread (use `listenerHandler` or marshal to the UI thread).
- Synced sensor collectors always retain the last sample of each sensor, so a slow sensor yields held samples with a
  growing age instead of dropping primary samples.
- `AttitudeSensorMeasurement.copy()` and `copyFrom()` now preserve the coordinate system, which also takes part in
  `equals` and `hashCode`.
- The bias of uncalibrated sensors is now subtracted instead of added: `toTriad()` and `toNorm()` return
  `uncalibrated - bias`, as Android defines `uncalibrated = calibrated + bias` (the magnetometer bias is the hard
  iron). Previously the bias was doubled in every attitude, pose, zero-velocity and detection consumer.
- Refactored the library: calibrators now use internal accelerometer, gyroscope and magnetometer calibrator builders,
  and measurement generators delegate to dedicated measurement generator processors.
- Reworked attitude estimators (geomagnetic, fused, double-fused, leveling, leveled relative and relative gyroscope)
  and synced sensor collectors on top of the new shared attitude estimation base.
- Updated Gradle wrapper and dependency versions; the release workflow replaces the former `publish` workflow.
- Updated the irurueta dependencies to `irurueta-navigation` 1.8.3, `irurueta-navigation-inertial` 1.12.1,
  `irurueta-navigation-inertial-extra` 1.9.1, `irurueta-android-glutils` 1.2.0, `irurueta-android-gl-cube` 1.2.0 and
  `irurueta-android-test-utils` 1.3.3. They are built for Java 21 class files, so CI now builds with JDK 21.
- The library follows the upstream defaults of the static interval detectors: the base noise level absolute
  threshold, exposed as a measurement, is now `sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD)`
  (previously the raw value), and the measurement generator processors default `thresholdFactor` to
  `TriadStaticIntervalDetector.DEFAULT_THRESHOLD_FACTOR` (4.0, previously 9.0). Unit tests reference the upstream
  constants instead of literals.
- The gyroscope and magnetometer collectors now set `sensorCoordinateSystem` on the measurements they produce.
- The gyroscope integrators multiply the increment on the right (`q = q ⊗ dq_body`, Groves eq. 5.7) and the first
  Runge-Kutta step uses the current angular speed as previous one. `RelativeGyroscopeAttitudeProcessor` replaces its
  accurate variant.
- `BaseGravityProcessor` no longer returns NaN in free fall (the sample is discarded and `process` returns `false`),
  clears its low-pass filter in `reset()`, initialises it with the first sample and uses a time constant
  (`alpha = 1 - exp(-dt / tau)`) so its output does not depend on the sampling rate. It exposes `accelerationGate` and
  `isReliable`.
- `GeomagneticAttitudeProcessor` evaluates the World Magnetic Model once per location and date bucket instead of every
  sample, low-pass filters the magnetometer with `magnetometerTimeConstant`, rejects samples outside
  `magnetometerNormTolerance` and keeps the heading when the field is parallel to gravity.
- `accelerometerAveragingFilter` of `GeomagneticAttitudeEstimator` and `LevelingEstimator` is now forwarded to the
  processor instead of being ignored, and `RelativePoseEstimator` forwards its `location` and `adjustGravityNorm`.
- The default `SensorDelay` of the fused, complementary, geomagnetic and leveling estimators is `SensorDelay.GAME`.
- The pose processors `Fused{Local,ECEFAbsolute,Relative}PoseProcessor` use a single `ComplementaryAttitudeProcessor`
  (`TILT_AND_HEADING` for local and ECEF, `TILT_ONLY` for relative) for both accelerometer and gravity input. They
  expose `tiltTimeConstant`, `headingTimeConstant`, `stepType` and `accelerationGate` instead of the removed settings.

### Fixed

- Kalman attitude filter (issue #15): the accelerometer reference is the specific force `[0, 0, -g]`; the magnetometer is
  converted from microtesla to tesla at the processor input and gated on its norm and dip angle; the process noise is
  discretised as `Qd = Qc * dt` (a power spectral density, never divided by `dt`) and
  `PreciseProcessNoiseCovarianceIntegrator` is now exact (Van Loan) instead of a numerical quadrature that was not well
  conditioned at 100 Hz to 1 kHz; the default quaternion step integrator is Runge-Kutta, because the upstream
  `SuhQuaternionStepIntegrator` fills the whole second order matrix instead of its diagonal; `reset()` clears the filter;
  the attitude is initialised by leveling (plus heading with the magnetometer); the accelerometer innovation is gated
  (0.3 g and Mahalanobis noise inflation) and the covariance is symmetrised and kept non negative; the relative mode no
  longer corrects the unobservable heading; the estimator publishes covariances and biases and honours its compute flags.
- Kalman attitude filter (issue #15): the accelerometer correction no longer depends on the sample rate. Its measurement
  covariance is scaled by `KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS / dt` (reference 0.02 s, 50 Hz),
  because the accelerometer error as a tilt reference is correlated in time; with a covariance per sample the filter
  followed the accelerometer faster at higher rates. In the slow translation scenario the maximum error without
  magnetometer is now 0.95 to 1.06 degrees at 50, 200 and 500 Hz (it was 1.7 to 7.9 degrees, growing with the rate).
- Kalman attitude filter (issue #15): without magnetometer the uncertainty of the states that gravity cannot observe
  (attitude error and gyroscope bias about the vertical) is removed from the covariance, besides projecting the gain.
  It grew without bound, leaked into roll and pitch and made the attitude and the gyroscope bias follow the accelerometer
  noise; the observable gyroscope bias now converges with noisy sensors (the simulation scenario that was `@Ignore`d is
  active). The yaw variance reported in this mode is not meaningful.
- Kalman attitude filter (issue #15): the filter is only initialised from a sample whose specific force is within
  `accelerationGate` of gravity and, when the magnetic reference is derived from the first magnetometer sample, whose
  field norm is between 10 and 100 microteslas; the derived reference is kept until `reset()`.
- Kalman attitude filter (issue #15): a sample older than the previous one, or more than `maxTimeIntervalSeconds` newer,
  resets the filter, which is initialised again from that sample, instead of being ignored or integrated over the gap; a
  sample with the same timestamp is ignored.
- Attitude measurement `copy()` lost the coordinate system (NED copies became ENU).
- In-place ENU/NED conversion (input and output being the same object) corrupted x and y.
- `numberOfProcessedMeasurements` and `mostRecentTimestamp` of synced collectors never changed.
- `start()` and `stop()` of collectors leaked registrations and buffered state after a failed start or a stop.
- Stale `headingAccuracy` was kept when an attitude event without heading accuracy reused a measurement.
- `QuaternionHelper.dotProduct` normalised its arguments in place.
- `LocationService.getCurrentLocation` no longer crashes with a `NullPointerException` when the location provider
  reports that no location can be determined (for example on an emulator without a simulated position); the listener
  is simply not called in that case.
- Instrumented tests annotated with `@RequiresRealDevice` now declare `ConditionalIgnoreRule`, so they are actually
  skipped on emulators instead of running and failing there.

### Removed

- The `createSensorMeasurement` hook of `SyncedSensorCollector`, replaced by `newSensorMeasurement` and
  `updateSensorMeasurement` (affects authors of custom subclasses only).
- The legacy `old` packages (`old.collectors`, `old.calibration`, `old.processors` and `old.estimators`), which were
  never part of the supported API.
- Features of `old` intentionally not ported: buffered collectors and syncers, direct and quadratic interpolators,
  `GravityEstimator`, `KalmanAbsoluteAttitudeProcessor3/4/6`, `KalmanRelativeAttitudeProcessor2`, the `*2` estimator
  and calibrator variants and `KalmanFilter.java`.
- `BatteryTemperatureService` and `QuaternionCoordinateSystemConverter`.
- Numerical utilities (factorial, matrix exponential, Pade approximant, quaternion step integrators and quadrature
  integrators) that are now provided by the `irurueta-numerical` and `irurueta-navigation-inertial` libraries.

**Breaking changes (attitude and pose API)**

- Removed `KalmanRelativeAttitudeProcessor`, `KalmanRelativeAttitudeEstimator`, `KalmanAbsoluteAttitudeProcessor2`, the
  `Approximated*` phi matrix and process noise integrators, `minimumUnreliableDurationSeconds` and the sample
  `KalmanRelativeAttitudeActivity`. Use `KalmanAbsoluteAttitudeEstimator(useMagnetometer = false)`. The processor and
  estimator listeners gained the `gyroscopeBias` and `accelerometerBias` parameters.
- Removed estimators `FusedGeomagneticAttitudeEstimator`, `DoubleFusedGeomagneticAttitudeEstimator`,
  `LeveledRelativeAttitudeEstimator`, `AccurateRelativeGyroscopeAttitudeEstimator` and `AccurateLevelingEstimator`. Use
  `ComplementaryAttitudeEstimator` (mode `TILT_AND_HEADING` replaces the fused ones, `TILT_ONLY` the leveled-relative one),
  `RelativeGyroscopeAttitudeEstimator` with `stepType` and `LevelingEstimator`.
- Removed processors `BaseFusedGeomagneticAttitudeProcessor`, `FusedGeomagneticAttitudeProcessor`,
  `AccelerometerFusedGeomagneticAttitudeProcessor`, `BaseLeveledRelativeAttitudeProcessor`,
  `LeveledRelativeAttitudeProcessor`, `AccelerometerLeveledRelativeAttitudeProcessor`,
  `BaseDoubleFusedGeomagneticAttitudeProcessor`, `DoubleFusedGeomagneticAttitudeProcessor`,
  `AccelerometerDoubleFusedGeomagneticAttitudeProcessor`, `AccurateRelativeGyroscopeAttitudeProcessor` and
  `AccurateLevelingProcessor`. Use `ComplementaryAttitudeProcessor`.
- Removed pose processors `BaseDoubleFusedLocalPoseProcessor`, `DoubleFusedLocalPoseProcessor`,
  `AccelerometerDoubleFusedLocalPoseProcessor`, `BaseDoubleFusedECEFAbsolutePoseProcessor`,
  `DoubleFusedECEFAbsolutePoseProcessor`, `AccelerometerDoubleFusedECEFAbsolutePoseProcessor` and the
  `AccelerometerFused{Local,ECEFAbsolute,Relative}PoseProcessor` wrappers (the `Fused*` processors accept accelerometer
  based synced measurements).
- Removed pose estimator settings (`LocalPoseEstimator`, `EcefAbsolutePoseEstimator`, `RelativePoseEstimator` and the fused
  pose processors): `useAccurateRelativeGyroscopeAttitudeProcessor`, `useAccurateLevelingProcessor` and the other
  `useAccurate*` switches, `useIndirectInterpolation`, `indirectInterpolationWeight`, `interpolationValue` (and their
  `attitude*` counterparts), `outlierThreshold`, `outlierPanicThreshold` (`outlier*`), `panicCounterThreshold`, and
  `useDoubleFusedAttitudeProcessor`. They are replaced by `tiltTimeConstant`, `headingTimeConstant`, `stepType` and
  `accelerationGate`.
- `adjustGravityNorm` and the gravity getters were removed from `LocalPoseEstimator` and `EcefAbsolutePoseEstimator`.
- The `useAccurateLevelingProcessor` and `useAccurateLevelingEstimation` options of `GeomagneticAttitudeEstimator` were
  removed.
- Removed sample activities `FusedGeomagneticAttitudeEstimatorActivity`, `DoubleFusedGeomagneticAttitudeEstimatorActivity`,
  `LeveledRelativeAttitudeEstimatorActivity`, `AccurateRelativeGyroscopeAttitudeEstimatorActivity` and
  `AccurateLevelingEstimatorActivity`; `ComplementaryAttitudeEstimatorActivity` replaces them.
