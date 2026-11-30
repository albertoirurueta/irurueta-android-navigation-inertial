# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Zero-velocity update (ZUPT) support in the pose estimators and processors, backed by new per-sensor measurement
  interfaces (`WithAccelerometerSensorMeasurement`, `WithAttitudeSensorMeasurement`, `WithGravitySensorMeasurement`,
  `WithGyroscopeSensorMeasurement`, `WithMagnetometerSensorMeasurement`) implemented by the synced sensor measurements.
- Pose estimators `EcefAbsolutePoseEstimator`, `LocalPoseEstimator` and `RelativePoseEstimator`, with their family of
  attitude-, accelerometer-fused and double-fused pose processors for ECEF absolute, local and relative poses.
- Common `AttitudeEstimator` base and `SensorType` enum for attitude estimation over synced sensor collectors.
- Kalman filter based `KalmanAbsoluteAttitudeEstimator` and `KalmanRelativeAttitudeEstimator` (with their
  processors, gyroscope predictor, accelerometer/magnetometer correctors, phi matrix estimators, process noise
  covariance integrators and external acceleration covariance estimators).
- Antora documentation site under `docs/`.
- `toRawTriad()` on the accelerometer, gyroscope and magnetometer sensor measurements (and `convertRaw` on their triad
  converters) to get the reading without bias compensation. Calibration measurement generators and interval detectors use it.
- Gitflow GitHub Actions workflows: `develop` (build and tests), `main` release, `sync` and `security` scans, plus
  Dependabot configuration.

### Changed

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

### Fixed

- `LocationService.getCurrentLocation` no longer crashes with a `NullPointerException` when the location provider
  reports that no location can be determined (for example on an emulator without a simulated position); the listener
  is simply not called in that case.
- Instrumented tests annotated with `@RequiresRealDevice` now declare `ConditionalIgnoreRule`, so they are actually
  skipped on emulators instead of running and failing there.

### Removed

- The legacy `old` packages (`old.collectors`, `old.calibration`, `old.processors` and `old.estimators`), which were
  never part of the supported API.
- Features of `old` intentionally not ported: buffered collectors and syncers, direct and quadratic interpolators,
  `GravityEstimator`, `KalmanAbsoluteAttitudeProcessor3/4/6`, `KalmanRelativeAttitudeProcessor2`, the `*2` estimator
  and calibrator variants and `KalmanFilter.java`.
- `BatteryTemperatureService` and `QuaternionCoordinateSystemConverter`.
- Numerical utilities (factorial, matrix exponential, Pade approximant, quaternion step integrators and quadrature
  integrators) that are now provided by the `irurueta-numerical` and `irurueta-navigation-inertial` libraries.
