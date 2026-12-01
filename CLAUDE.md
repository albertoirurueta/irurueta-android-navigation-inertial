# irurueta-android-navigation-inertial

Android library (Kotlin) for inertial navigation using only the phone's IMU sensors
(accelerometer, gyroscope, magnetometer), with no camera.

## Goal

1. **3DoF**: estimate device orientation.
2. **6DoF**: estimate orientation + position, like a camera-less ARCore. Position from an IMU
   alone drifts within seconds; the aim is the best short-term result, not drift-free tracking.
3. **Calibration**: only where it measurably improves 1 and 2. Phone sensors are already
   factory-calibrated and Android removes most bias itself, so the benefit must be shown by a
   device experiment, not assumed.

Anything that does not serve these three goals (experiments, duplicate variants, legacy
packages) should be removed rather than maintained.

## Modules

- `lib`: the library. Base package `com.irurueta.android.navigation.inertial`
  (`lib/src/main/java/com/irurueta/android/navigation/inertial`).
  - `collectors`: sensor sampling, multi-sensor sync, measurements, interpolators, converters.
  - `processors`: pure algorithms (attitude, pose, zero-velocity detection, filters). No Android
    sensor access, so they are unit-testable with synthetic data.
  - `estimators`: wire a collector to a processor and expose listeners.
  - `calibration`: noise estimation, static-interval detection, sensor calibrators.
- `app`: sample app. Shows 3DoF as a rotating cube and 6DoF as a cube fixed in a virtual scene,
  using `irurueta-android-gl-cube` and `irurueta-android-glutils`.
- `docs`: Antora documentation site.

## Dependencies owned by the same author

`irurueta-navigation`, `irurueta-navigation-inertial`, `irurueta-navigation-inertial-extra`
(pure Java algorithms), `irurueta-android-glutils`, `irurueta-android-gl-cube`,
`irurueta-android-test-utils`. Sources are on GitHub under `albertoirurueta`; several are
checked out next to this repository (`~/repositories/android`, `~/repositories/common`).
When an upstream default or API changes, tests here that assert default values break.

## Commands

```bash
./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin
./gradlew :lib:testDebugUnitTest
./gradlew :lib:testDebugUnitTest --tests '*.SomeClassTest'
./gradlew :lib:lintDebug
```

The unit suite has about 16,000 tests; run a selector while iterating.

Gradle must run on JDK 21 (the pure-Java irurueta dependencies are Java 21 class files); the
library still targets JVM 17.

## Conventions that are easy to get wrong

- **Frames.** Android reports sensors in the device frame with an ENU world frame. The library
  converts to NED (swap x and y, negate z) for the navigation algorithms.
- **Attitude.** Quaternions are body-to-navigation (Hamilton). A gyroscope increment is a
  body-frame rotation, so it multiplies on the **right**: `q_new = q ⊗ dq_body`
  (Groves eq. 5.7).
- **Accelerometer.** Measures specific force: at rest it reads the reaction to gravity, i.e.
  `-g` on the NED down axis (Groves eq. 5.100). Some papers (e.g. Suh) model it as `+g`;
  check the sign when porting formulas.
- **Uncalibrated sensors.** Android defines `uncalibrated = calibrated + bias`, so
  compensation is `uncalibrated - bias`.
- **Units.** Timestamps are nanoseconds; acceleration m/s²; angular speed rad/s; Android
  magnetometer values are microtesla while the world magnetic model returns tesla.
- **Rates.** Sensor rates vary by device and delay setting (50–500 Hz). Filter gains must be
  expressed as time constants and derived from `dt`, never as a fixed per-sample factor.

## Known state (November 2026)

The library is experimental and partly broken: attitude fusion is noisy or laggy for some
sensor combinations and 6DoF does not work. The audit findings and the fix plan are tracked in
the GitHub milestone "Fix and simplify inertial navigation". Read the relevant issue before
changing an area.

Unit tests currently verify getters, defaults and wiring, and in places assert the buggy
behaviour. A passing test is not evidence that an algorithm is right; prefer tests that
simulate a known trajectory and compare against ground truth.

**Testing.** A ground-truth fixture lives in `lib/src/test/.../simulation`: analytic trajectories,
`SensorStreamSimulator` + `ImuErrorModel`, recording replay, `AttitudeRunner` and `Metrics`, with
scenarios at 50/200/500 Hz under `simulation/scenarios` (known bugs are `@Ignore`d tests that
assert the correct behaviour). Use it for new algorithm tests; see
`docs/modules/ROOT/pages/simulation-tests.adoc`.

## Documentation

Every algorithm and public class that remains in the library must be documented with an
explanation of how it works, not only how to call it: equations, data flow, parameters and
their effect, assumptions and limits, and references. This means complete KDoc plus an Antora
page per algorithm under `docs/modules/ROOT/pages`. Update both in the same change as the code.

## Reference

P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*,
2nd ed. (local PDF under `~/libros`). Useful sections: 4.4 sensor errors, 5.2–5.4 navigation
equations, 5.6 leveling and alignment, 14 INS/GNSS error-state Kalman filter, 15.3
zero-velocity and zero-angular-rate updates.
