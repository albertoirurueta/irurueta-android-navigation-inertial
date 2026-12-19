# irurueta-android-navigation-inertial
Services and views to support inertial navigation

> **Experimental and under development.** Public APIs may change between versions without notice, and some
> estimators are still being tuned. Do not rely on this library for safety-critical navigation.

[![Develop build](https://github.com/albertoirurueta/irurueta-android-navigation-inertial/actions/workflows/develop.yml/badge.svg)](https://github.com/albertoirurueta/irurueta-android-navigation-inertial/actions/workflows/develop.yml)
[![Release build](https://github.com/albertoirurueta/irurueta-android-navigation-inertial/actions/workflows/main.yml/badge.svg)](https://github.com/albertoirurueta/irurueta-android-navigation-inertial/actions/workflows/main.yml)

[![Code Smells](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=code_smells)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)
[![Coverage](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=coverage)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)

[![Duplicated lines](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=duplicated_lines_density)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)
[![Lines of code](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=ncloc)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)

[![Maintainability](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=sqale_rating)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)
[![Quality gate](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=alert_status)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)
[![Reliability](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=reliability_rating)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)

[![Security](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=security_rating)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)
[![Technical debt](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=sqale_index)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)
[![Vulnerabilities](https://sonarcloud.io/api/project_badges/measure?project=albertoirurueta_irurueta-android-navigation-inertial&metric=vulnerabilities)](https://sonarcloud.io/dashboard?id=albertoirurueta_irurueta-android-navigation-inertial)

[![Maven Central](https://img.shields.io/maven-central/v/com.irurueta/irurueta-android-navigation-inertial)](https://central.sonatype.com/artifact/com.irurueta/irurueta-android-navigation-inertial)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

Android library (Kotlin) that provides services and estimators to support inertial navigation using the IMU sensors
of an Android device: accelerometer, gyroscope, magnetometer, and the derived Android gravity and rotation-vector
sensors. It builds on the pure-Java `com.irurueta:irurueta-navigation`, `irurueta-navigation-inertial` and
`irurueta-navigation-inertial-extra` libraries and adds the Android-specific part: reading sensors through
`SensorManager`, synchronizing several sensors, converting from Android's ENU device frame to NED, and running
attitude and pose estimators on the measurements in real time. The pose can optionally be aided with external position
fixes or ranges to located access points supplied by the application.

## Project Status

| Item | Value |
| --- | --- |
| Status | Experimental, under active development |
| Language | Kotlin 2.4.21 (JVM target 17) |
| Build tool | Gradle 9.9.4 (Kotlin DSL), Android Gradle Plugin 9.5.3 |
| Current development version | `1.1.1-SNAPSHOT` |
| Latest release | `1.1.0` |
| Platform | Android (`minSdk` 26, `compileSdk` 37.1) |
| License | Apache License 2.0 |
| CI | GitHub Actions: `develop` branch builds (`develop.yml`), release builds and Maven Central publishing (`main.yml`), version sync (`sync.yml`) and security scans (`security.yml`) |
| Quality | SonarCloud, JaCoCo coverage, Android Lint |

Releases are published to Maven Central under `com.irurueta:irurueta-android-navigation-inertial`; `1.1.0` is the first one.

## Documentation

- [Documentation site (Antora)](https://albertoirurueta.github.io/irurueta-android-navigation-inertial)
- [API documentation (Dokka)](https://albertoirurueta.github.io/irurueta-android-navigation-inertial/api)
- [SonarCloud dashboard](https://sonarcloud.io/summary/new_code?id=albertoirurueta_irurueta-android-navigation-inertial)
- [Changelog](CHANGELOG.md)

Pages of the documentation site worth reading first (sources under `docs/modules/ROOT/pages`):

- [Conventions](docs/modules/ROOT/pages/conventions.adoc): frames (Android ENU to NED), quaternion direction,
  specific-force sign, units and bias compensation.
- [Measured performance and limits](docs/modules/ROOT/pages/performance-and-limits.adoc): every measured figure and
  every known limit, with the test or page that records it.
- [Migration](docs/modules/ROOT/pages/migration.adoc): classes removed while the library was simplified, and their
  replacements.

## Installation

The library is distributed through Maven Central. Make sure `mavenCentral()` is among your repositories.

Latest release
```kotlin
implementation("com.irurueta:irurueta-android-navigation-inertial:1.1.0")
```

Because the library is experimental, pin an exact version and expect API changes between versions.

### Requirements

- Android `minSdk` 26.
- Java/Kotlin JVM target 17.
- A device with the sensors required by the estimator you use (at least an accelerometer; gyroscope and
  magnetometer for most attitude and pose estimators).

### Building from source

Run Gradle with JDK 21: the pure-Java irurueta dependencies are published as Java 21 class files. The library itself
still targets JVM 17.

```bash
git clone https://github.com/albertoirurueta/irurueta-android-navigation-inertial.git
cd irurueta-android-navigation-inertial
./gradlew :lib:assembleRelease      # build the library
./gradlew :lib:testDebugUnitTest    # run unit tests
./gradlew :app:installDebug         # install the sample app on a connected device
```

## How It Works

Every high-level estimator follows the same pipeline: it owns one or more sensor collectors that receive Android
`SensorEvent`s, converts them into library measurements, feeds them to a processor implementing the actual
algorithm, and notifies results to a listener supplied by the application. Estimators are created with an Android
`Context`, started with `start()` and stopped with `stop()`. Attitudes are reported as quaternions (and optionally
Euler angles) respect to NED.

The library offers sensor collectors (single and synced), calibration and noise estimation, attitude estimators
(leveling, relative gyroscope, geomagnetic, complementary and Kalman-filter based; the Kalman estimator gives absolute
or relative attitude with `useMagnetometer`), one 6DoF pose estimator (`LocalPoseEstimator`: pose relative to the
start, with absolute NED/ECEF frames when an initial location is given), a drift filter for that pose (stationarity
detection and zero-velocity updates in an error-state Kalman filter), and helper services (location, permissions,
sensor availability).

```kotlin
val estimator = GeomagneticAttitudeEstimator(
    context,
    sensorDelay = SensorDelay.FASTEST,
    attitudeAvailableListener = { _, attitude, timestamp, roll, pitch, yaw, _ ->
        // attitude is a Quaternion respect to NED; roll, pitch and yaw are in radians
    }
)

estimator.start()
// ...
estimator.stop()
```

## Sample app

The app in `app/` has five screens behind its launcher:

| Screen | What it shows |
| --- | --- |
| 3DoF attitude (`AttitudeActivity`) | The attitude as a rotating cube, from the Android rotation vector, the complementary filter or the Kalman filter, with the sample rate and the angle to the Android rotation vector (a distance to Android, not an error). |
| 6DoF pose (`LocalPoseEstimatorActivity`) | The pose of `LocalPoseEstimator` as a world-fixed scene (floor grid and cubes) or a single cube, with position, velocity, stationarity, position standard deviation and time since reset. |
| Fused location (`FusedLocationActivity`) | The position from Wi-Fi RTT ranges alone and fused with the inertial sensors on a floor plan, with 95 % ellipses, heading, the state of the fusion and checkpoints. |
| Sensor recorder (`SensorRecorderActivity`) | Records the raw sensor streams to CSV files that the library tests replay. |
| Calibration experiment (`CalibrationExperimentActivity`) | Runs a calibrator and compares, on the same motion, Android calibrated sensors, the Android bias and the library calibration. |

The attitude and pose screens can apply the calibration stored by the experiment screen.

## Experimental status and measured limits

**All the evidence is simulation, except for a few trial walks with Wi-Fi ranges that are not an accuracy figure;
nothing has been validated on a device.** The figures below come from the
ground-truth simulation tests with consumer-grade sensor errors and default settings at 50, 200 and 500 Hz; see
[Measured performance and limits](docs/modules/ROOT/pages/performance-and-limits.adoc) for the scenarios and the
complete list.

- **3DoF attitude.** One complementary and one error-state Kalman estimator. Noise and lag against the Android
  rotation vector are not measured on a device.
- **6DoF pose.** Position from an IMU alone drifts within seconds. With the drift filter (on by default), a phone at
  rest for 60 s drifts at most 1.1 cm (51 to 2499 m without it), and after a 0.5 m move and stop the position settles
  with an error of 0.3 to 3.0 cm at 30 s (0.27 to 0.29 m with the complementary attitude source). The drift is only
  corrected while the device is detected at rest; constant velocity cannot be detected with an IMU, slow moves can be
  taken for rest, heading is not observable from zero-velocity updates, and every default is an unvalidated order of
  magnitude.
- **Aided 6DoF.** Optional position fixes or ranges to located access points bound the drift. On a simulated walk with
  fixes of 4 m every 3 s and the true attitude, the horizontal RMS is about 5.0 m fused and 2.3 m with pedestrian dead
  reckoning, against 5.7 m of the fixes alone; with a fix every 5 s the fusion is worse than the fixes (7.2 against
  6.0 m), and it is worse with an estimated attitude. Whether it improves on Wi-Fi alone on a phone is not measured.
- **Calibration.** In simulation, applying a calibration result cuts the attitude error from about 5.9 to 0.7 degrees
  and the 6DoF drift at rest to about a third. Whether it helps on a phone, whose sensors are factory calibrated, is
  not measured.

## Contributing

The repository follows gitflow: day-to-day work happens on `develop`, and `main` only receives releases. Create
feature branches off `develop` (e.g. `feature/<issue>-<short-name>`) and open pull requests back into `develop`.
Pushes to `develop` run the build and test workflow; releases are cut from `develop` and merged into `main`, which
publishes the release.

## License

Licensed under the [Apache License 2.0](LICENSE).
