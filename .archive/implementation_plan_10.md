# Implementation plan: remove the legacy `old` packages and other leftovers

## Task summary

Remove the legacy `old` package (214 main files, 147 unit tests, 73 instrumented tests under
`lib/src/androidTest/.../test/old`) after re-pointing the 6 main files and 8 unit tests outside it that still
depend on it, remove the other listed leftovers, update the docs and list the public API removals in the changelog.

Choices made (open to challenge in review):
- **Keep `ENUtoNEDConverter`, delete `QuaternionCoordinateSystemConverter`.** `ENUtoNEDConverter` is a superset
  (triads, points, transformations, rotation, Jacobian) with about 18 main users, 14 of them sample-app
  activities, plus the pose processors and tests. `QuaternionCoordinateSystemConverter` has one non-test user
  (`AttitudeSensorMeasurementCoordinateSystemConverter`) and no user in `old`, so folding it into
  `ENUtoNEDConverter` is the smaller change. Task 10 first proves the quaternion, rotation and Jacobian methods are
  numerically equivalent before deleting anything.
- **Replace the vendored `jacoco-0.8.13/` CLI by a pinned, checksum-verified download in CI.** The ticket asks to
  stop tracking it, but `develop.yml` and `main.yml` run `java -jar jacoco-0.8.13/lib/jacococli.jar`, so deleting it
  alone would break the coverage step.
- **`MagnetometerNoiseEstimator` takes its defaults from the surviving `BaseAccumulatedProcessor`** (same
  package) when the values match the old constants (`1000` samples, `20000L` ms); otherwise it defines them locally.
- **Unit tests that asserted old constants are changed to assert the new classes' own defaults.** If a default
  differs, the test follows the new class and the difference is recorded in the PR description.
- Because `old` has no `sonar`-visible purpose after deletion, the `sonar.cpd.exclusions` added for it are removed.

Source: GitHub issue #10
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`grep -r "inertial.old" lib app` returns nothing." | Task 1, Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 14, Task 18 |
| 2 | "Build, unit tests and lint pass." | Task 18 |
| 3 | "Public API removals are listed in `CHANGELOG.md`." | Task 17 |
| 4 | derived: the six main files and eight unit tests no longer reference `old` | Task 1 to Task 9 |
| 5 | derived: one ENU/NED converter remains and all its users still compile and pass | Task 10 |
| 6 | derived: the unused service, layouts and vendored jacoco jars are gone and CI coverage still works | Task 11, Task 12, Task 13 |
| 7 | derived: `architecture.adoc` and `CLAUDE.md` no longer describe `old` as present | Task 16 |

## Current code state

- Build: Gradle Kotlin DSL on JDK 21 (JVM 17 target), modules `lib` and Compose sample `app`. Project type:
  android-library. Base package `com.irurueta.android.navigation.inertial`.
- `lib/src/main/java/com/irurueta/android/navigation/inertial/old/**`: 214 files. Unit tests in
  `lib/src/test/.../old/**` (147). Instrumented tests in `lib/src/androidTest/.../test/old/**` (73). 135 class names
  exist in both the current and `old` trees.
- Main files outside `old` that import `old`:
  - `SensorAvailabilityService.kt:22` imports `old.collectors.SensorType`; the new one is
    `collectors/measurements/SensorType.kt`.
  - `collectors/GyroscopeSensorCollector.kt:25`, `collectors/MagnetometerSensorCollector.kt:25` use the old
    `*SensorMeasurementConverter`; the new ones are `collectors/converters/{Gyroscope,Magnetometer}SensorEventMeasurementConverter.kt`.
  - `calibration/noise/MagnetometerNoiseEstimator.kt:24-25` imports `DEFAULT_MAX_SAMPLES` and
    `DEFAULT_MAX_DURATION_MILLIS` from `old.calibration.noise.BaseAccumulatedEstimator` (`1000`, `20000L`).
  - `calibration/StaticIntervalGyroscopeCalibrator.kt:2380` uses the old class as a log tag.
  - `processors/attitude/kalman/PhiMatrixEstimator.kt:20,38` uses the old `ProcessNoiseCovarianceIntegrator`; the new
    one is `processors/attitude/kalman/ProcessNoiseCovarianceIntegrator.kt` in the same package.
- Unit tests outside `old` that reference `old`: `SensorAvailabilityServiceTest`,
  `StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibratorTest` (lines 903 to 1148, old
  `SingleSensorStaticIntervalMagnetometerCalibrator` constants), `AccelerometerFusedGeomagneticAttitudeProcessorTest`,
  `AccelerometerLeveledRelativeAttitudeProcessorTest`, `FusedGeomagneticAttitudeEstimatorTest`,
  `DoubleFusedGeomagneticAttitudeEstimatorTest`, `LocalPoseEstimatorTest`, `RelativePoseEstimatorTest`.
- Converters: `ENUtoNEDConverter.kt` (object with `convert`, `convertAndReturnNew`, `convertPoint*`,
  `conversionRotation`, `conversionRotationMatrix`, `quaternionConversionJacobian`; about 350 call sites) and
  `collectors/converters/QuaternionCoordinateSystemConverter.kt` (quaternion, rotation, rotation matrix, Jacobian
  only; used by `AttitudeSensorMeasurementCoordinateSystemConverter` and its test).
- Leftovers: `BatteryTemperatureService.kt` (used only by `BatteryTemperatureServiceTest` in `src/test` and
  `src/androidTest/.../test`), `app/src/main/res/layout/activity_attitude_sensor_collector.xml` and
  `activity_relative_pose_estimator.xml` (no reference in `app/src` or `lib/src`), and `jacoco-0.8.13/` (7 jars)
  used by `.github/workflows/develop.yml:83` and `main.yml:76`.
- Config tied to `old`: `lib/build.gradle.kts:87-90` and `.sonarcloud.properties` (`sonar.cpd.exclusions=**/old/**`).
- Docs: `docs/modules/ROOT/pages/architecture.adoc:99` lists `old`; `CLAUDE.md:27` describes it as scheduled for
  deletion. `CHANGELOG.md` has an `[Unreleased]` section.

## Implementation steps

### Group 1: re-point the main files that depend on `old` — Parallelizable: yes (each task edits different files)

- [x] Task 1. Re-point `SensorAvailabilityService` to the current `SensorType` _(android)_
  - [x] Task 1.1. In `SensorAvailabilityService.kt` replace `old.collectors.SensorType` with
    `collectors.measurements.SensorType`; confirm every enum entry the service uses exists in the new enum.
  - [x] Task 1.2. In `SensorAvailabilityServiceTest.kt:23` switch the import the same way and confirm the test
    still asserts the same behaviour.
- [x] Task 2. Use the current measurement converters in the gyroscope and magnetometer collectors _(android)_
  - [x] Task 2.1. In `collectors/GyroscopeSensorCollector.kt` and `collectors/MagnetometerSensorCollector.kt`
    replace `old.collectors.{Gyroscope,Magnetometer}SensorMeasurementConverter` with
    `collectors.converters.{Gyroscope,Magnetometer}SensorEventMeasurementConverter`, adapting the call so the
    measurement now carries `sensorCoordinateSystem`.
  - [x] Task 2.2. Update `GyroscopeSensorCollectorTest` and `MagnetometerSensorCollectorTest` (unit, and the
    instrumented ones under `src/androidTest/.../test/collectors` if they assert measurement contents) to expect the
    coordinate system; run them via `iru-gate-runner`.
- [x] Task 3. Remove the `old` import from `MagnetometerNoiseEstimator` _(android)_
  - [x] Task 3.1. Check `calibration/noise/BaseAccumulatedProcessor.kt` for equivalent constants; if present and
    equal to `1000` and `20000L`, import them; otherwise add `DEFAULT_MAX_SAMPLES` and
    `DEFAULT_MAX_DURATION_MILLIS` to the `MagnetometerNoiseEstimator` companion object.
  - [x] Task 3.2. Run `MagnetometerNoiseEstimatorTest` via `iru-gate-runner`.
- [x] Task 4. Replace the old class used as a log tag in `StaticIntervalGyroscopeCalibrator` _(android)_
  - [x] Task 4.1. At `calibration/StaticIntervalGyroscopeCalibrator.kt:2380` use the class's own
    `StaticIntervalGyroscopeCalibrator::class.java.simpleName` (or an existing `TAG`) instead of the `old` class.
- [x] Task 5. Use the current `ProcessNoiseCovarianceIntegrator` in `PhiMatrixEstimator` _(android)_
  - [x] Task 5.1. In `processors/attitude/kalman/PhiMatrixEstimator.kt` remove the `old` import (lines 20 and 38);
    the current class is in the same package. Compare the two integrators' method signatures and results.
  - [x] Task 5.2. Run `PhiMatrixEstimatorTest` via `iru-gate-runner`; fix the test if it referenced the old class.

  _Group 1 validation: 469 scoped tests pass; unit line coverage 100% for the collectors, MagnetometerNoiseEstimator and PhiMatrixEstimator; SensorAvailabilityService is 0% (pre-existing, its test only has 2 cases); no new Lint issues (Detekt/ktlint not wired). Task 3: BaseAccumulatedProcessor constants equal 1000/20000L, imported. Task 5: no PhiMatrixEstimatorTest exists in the new package, ran Approximated/PrecisePhiMatrixEstimatorTest instead._

### Group 2: re-point the unit tests that assert old constants — Parallelizable: yes (disjoint test files)

- [x] Task 6. `StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibratorTest` _(android)_
  - [x] Task 6.1. Replace the `old.calibration.SingleSensorStaticIntervalMagnetometerCalibrator.DEFAULT_*`, `KNOWN_*`
    and `ROBUST_*` references (lines 903 to 1148) with the current `SingleSensorStaticIntervalMagnetometerCalibrator`
    constants; where a value differs, assert the new constant.
- [x] Task 7. Attitude processor tests _(android)_
  - [x] Task 7.1. `AccelerometerFusedGeomagneticAttitudeProcessorTest`: replace
    `old.processors.attitude.BaseFusedGeomagneticAttitudeProcessor.DEFAULT_*` and the old synced measurement
    import with the current `processors.attitude` and `collectors` types.
  - [x] Task 7.2. `AccelerometerLeveledRelativeAttitudeProcessorTest`: same for
    `BaseLeveledRelativeAttitudeProcessor.DEFAULT_*` and `AccelerometerAndGyroscopeSyncedSensorMeasurement`.
- [x] Task 8. Fused geomagnetic estimator tests _(android)_
  - [x] Task 8.1. `FusedGeomagneticAttitudeEstimatorTest` and `DoubleFusedGeomagneticAttitudeEstimatorTest`: replace
    the old `*SensorCollector` and `processors.attitude.BaseFused...` references with the current ones.
- [x] Task 9. Pose estimator tests _(android)_
  - [x] Task 9.1. `LocalPoseEstimatorTest` and `RelativePoseEstimatorTest`: replace the old collectors,
    `AbsoluteAttitudeEstimator`, `GravityEstimator` and `LeveledRelativeAttitudeEstimator` references with the
    current equivalents; where none exists (`GravityEstimator` is intentionally not ported), drop that assertion or
    use the current estimator the test is really about.
  - [x] Task 9.2. Run Tasks 6 to 9 test classes via `iru-gate-runner`; list in the PR description every assertion
    whose expected value changed because the new class has a different default.

  _Group 2 validation: only fully qualified `old.` references to constants were present (no old collectors/AbsoluteAttitudeEstimator/GravityEstimator/synced-measurement references existed in these 7 test files), so each was re-pointed to the same-named class in the current package. All 25 constants have identical values in old and current classes: no assertion value changed. 899 tests pass in the 7 classes (606+35+41+53+53+37+74, 0 failures). Test-only change: no main code touched, so coverage and KDoc unchanged; no `inertial.old` reference remains outside the `old` tree in unit tests._

### Group 3: other leftovers — Parallelizable: yes (disjoint files)

- [x] Task 10. Keep one ENU/NED converter _(android)_
  - [x] Task 10.1. Prove equivalence: add a throwaway test (not committed) comparing
    `ENUtoNEDConverter.convert/conversionRotation/conversionRotationMatrix/quaternionConversionJacobian` against
    `QuaternionCoordinateSystemConverter` on random quaternions; stop and report if they differ.
  - [x] Task 10.2. Re-point `collectors/converters/AttitudeSensorMeasurementCoordinateSystemConverter.kt` to
    `ENUtoNEDConverter`, delete `QuaternionCoordinateSystemConverter.kt` and move any of its test cases that
    `ENUtoNEDConverterTest` does not already cover into `ENUtoNEDConverterTest`.
  - [x] Task 10.3. Run `ENUtoNEDConverterTest` and `AttitudeSensorMeasurementCoordinateSystemConverterTest` via
    `iru-gate-runner`.
- [x] Task 11. Delete `BatteryTemperatureService` _(android)_
  - [x] Task 11.1. Delete `BatteryTemperatureService.kt`, `src/test/.../BatteryTemperatureServiceTest.kt` and
    `src/androidTest/.../test/BatteryTemperatureServiceTest.kt`; grep manifests, docs and ProGuard rules for the
    name and for any permission only it needed.
- [x] Task 12. Delete the unused layouts _(android)_
  - [x] Task 12.1. Delete `app/src/main/res/layout/activity_attitude_sensor_collector.xml` and
    `activity_relative_pose_estimator.xml`; confirm `./gradlew :app:compileDebugKotlin` still passes (no
    generated binding references).
- [x] Task 13. Stop tracking the vendored JaCoCo jars without breaking CI coverage (untagged)
  - [x] Task 13.1. Compute the SHA-256 of `org.jacoco.cli-0.8.13-nodeps.jar` from Maven Central. In
    `.github/workflows/develop.yml` and `main.yml` replace the `jacoco-0.8.13/lib/jacococli.jar` path by a step that
    downloads that jar to `$RUNNER_TEMP`, verifies the checksum and runs it with the same arguments; update the
    comment above the step.
  - [x] Task 13.2. `git rm -r jacoco-0.8.13`, remove any `.gitignore` or `lib/build.gradle.kts` mention, and grep the
    repository for `jacoco-0.8.13`. Note in the PR description that the CI change can only be proven by the PR's
    own run.
  _Group 3 validation: Task 10.1 throwaway test (1000 random quaternions, bit-exact, plus conversionRotation/Matrix/Jacobian) proved ENUtoNEDConverter == QuaternionCoordinateSystemConverter and was deleted; all 11 test cases of the deleted QuaternionCoordinateSystemConverterTest already existed in ENUtoNEDConverterTest, so none moved. Docs (sensor-collectors, architecture, index) updated. Tasks 10-12: lib+app compile OK, ENUtoNEDConverterTest (30) and AttitudeSensorMeasurementCoordinateSystemConverterTest (10) pass, full :lib:testDebugUnitTest 16417 tests 0 failures. Task 13: jacoco CLI SHA-256 8f748683...e0a3 (matches Maven Central SHA-1 and the vendored jar); develop.yml/main.yml download to $RUNNER_TEMP, verify and run; jacoco-0.8.13 git rm'd; CI change only provable by the PR's own run._

### Group 4: delete `old` — Parallelizable: no — must follow Groups 1 to 3 so nothing outside `old` still imports it

- [x] Task 14. Delete `old/**` from all three source sets _(android)_ — deleted 214 main, 147 test, 73 androidTest files; no remaining references; all four compile tasks pass.
  - [x] Task 14.1. `git rm -r lib/src/main/java/com/irurueta/android/navigation/inertial/old`,
    `lib/src/test/java/com/irurueta/android/navigation/inertial/old` and
    `lib/src/androidTest/java/com/irurueta/android/navigation/inertial/test/old`.
  - [x] Task 14.2. Run `grep -rn "inertial\.old\|inertial\.test\.old" lib app` (excluding `build/`) and fix every
    remaining hit; run `./gradlew :lib:compileDebugKotlin :lib:compileDebugUnitTestKotlin
    :lib:compileDebugAndroidTestKotlin :app:compileDebugKotlin`.

### Group 5: configuration, docs and changelog — Parallelizable: yes (disjoint files)

- [x] Task 15. Remove the `old`-specific Sonar exclusions (untagged)
  - [x] Task 15.1. Delete the `sonar.cpd.exclusions` property and its comment from `lib/build.gradle.kts`, and
    delete `.sonarcloud.properties` if it then holds nothing else.
- [x] Task 16. Update documentation (untagged)
  - [x] Task 16.1. Remove the `old` row from `docs/modules/ROOT/pages/architecture.adoc` and any other page that
    mentions it or the removed classes (grep `docs/`, `README.md`).
  - [x] Task 16.2. In `CLAUDE.md` remove the `old` module bullet and the "do not add dependencies on it" line, and
    update the "Known state" text that refers to it.
- [x] Task 17. Record the public API removals in `CHANGELOG.md` (untagged)
  - [x] Task 17.1. Under `[Unreleased]` add a `### Removed` entry listing the removed `old.*` packages
    (`collectors`, `calibration`, `processors`, `estimators`), the intentionally not ported features (buffered
    collectors and syncers, direct and quadratic interpolators, `GravityEstimator`,
    `KalmanAbsoluteAttitudeProcessor3/4/6`, `KalmanRelativeAttitudeProcessor2`, the `*2` estimator and calibrator
    variants, `KalmanFilter.java`), `BatteryTemperatureService` and `QuaternionCoordinateSystemConverter`, plus a
    `### Changed` line for the gyroscope and magnetometer collectors now setting `sensorCoordinateSystem`.

### Group 6: final validation — Parallelizable: no — needs every earlier group

- [x] Task 18. Full validation _(android)_
  - [x] Task 18.1. `grep -rn "inertial\.old" lib app --include='*.kt' --include='*.java' --include='*.xml'
    --include='*.kts'` must return nothing.
  - [x] Task 18.2. Run `./gradlew build :lib:testDebugUnitTest :app:testDebugUnitTest` on JDK 21 via
    `iru-gate-runner`; must pass.
  - [x] Task 18.3. Run `./gradlew :lib:lintDebug :app:lintDebug :lib:dokkaGenerate`; no new issues versus the
    baseline recorded at the start of the run.
- [x] Task 19. Refresh the docs site (untagged)
  - [x] Task 19.1. Run `/iru-update-docs` so the Antora site reflects the removals.
