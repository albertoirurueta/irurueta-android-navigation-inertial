# irurueta-android-navigation-inertial

Android library (Kotlin) for inertial navigation using the phone's IMU sensors
(accelerometer, gyroscope, magnetometer), with no camera, optionally aided by external position
or range measurements supplied by the application.

## Goal

1. **3DoF**: estimate device orientation.
2. **6DoF**: estimate orientation + position, like a camera-less ARCore. Position from an IMU
   alone drifts within seconds; the aim is the best short-term result, not drift-free tracking.
3. **Aided 6DoF**: fuse the 6DoF pose with external measurements (position fixes or ranges to
   located access points, for example from Wi-Fi RTT) to bound that drift, with a position and its
   uncertainty at the IMU rate and a lower error than the external measurements alone. It is an
   option of the same pipeline, not another estimator, and the library depends on no Wi-Fi or
   indoor positioning library: the application converts the measurements. The benefit must be shown by a device
   experiment, not assumed.
4. **Calibration**: only where it measurably improves 1 to 3. Phone sensors are already
   factory-calibrated and Android removes most bias itself, so the benefit must be shown by a
   device experiment, not assumed.

Anything that does not serve these four goals (experiments, duplicate variants, legacy
packages) should be removed rather than maintained.

## Direction: a separate fusion library

A future Android library, not this one, will combine this library with `irurueta-navigation-indoor`
to give one fused position. It will use Wi-Fi ranges (RTT) and received power (RSSI), and possibly
Bluetooth, and will also estimate the positions of the access points from measurements at known
places. What this means here:

- **Never add `irurueta-navigation-indoor` as a dependency**, of `lib` or of `app`. Accept primitives
  and the irurueta types already in use; the fusion library converts.
- Scanning, floor plans, access point surveying, persistence and radio-only position estimation
  belong to the fusion library. The Wi-Fi code of `app` is only a measurement tool.
- Keep the external measurement API independent of the technology: do not assume Wi-Fi RTT in names,
  in settings or in the meaning of `sourceId`. One access point can give both ranges and power.
- Readings of `irurueta-navigation-indoor` carry no timestamp; the caller supplies it, on the clock
  of the inertial sensors.
- Public API needed by that library is in scope even when the sample app does not use it.

An old radio-only demo, `~/repositories/android/irurueta-android-navigation`, shows the likely shape
of that library (maps, fingerprints, radio sources, position estimation). It is a reference for the
workflow, not code to copy.

## Modules

- `lib`: the library. Base package `com.irurueta.android.navigation.inertial`
  (`lib/src/main/java/com/irurueta/android/navigation/inertial`).
  - `collectors`: sensor sampling, multi-sensor sync, measurements, interpolators, converters.
  - `processors`: pure algorithms (attitude, pose, zero-velocity detection, filters). No Android
    sensor access, so they are unit-testable with synthetic data.
  - `estimators`: wire a collector to a processor and expose listeners.
  - `calibration`: noise estimation, static-interval detection, sensor calibrators.
- `app`: sample app with five screens behind `MainActivity`: `AttitudeActivity` (3DoF as a rotating
  cube; source rotation vector, complementary or Kalman), `LocalPoseEstimatorActivity` (6DoF as a
  world-fixed scene: a floor grid with cubes drawn on a `GLTextureView` of
  `irurueta-android-glutils`, or the single cube of `irurueta-android-gl-cube`; both take the
  same pinhole camera), the fused location screen (`FusedLocationActivity`, Wi-Fi RTT ranges fused
  with the inertial sensors), the sensor recorder and the calibration experiment. The pose to
  view conversion is `PoseViewTransform` (`V = D(displayRotation)·T⁻¹`); see
  `docs/modules/ROOT/pages/sample-app.adoc`.
- `docs`: Antora documentation site.

## Dependencies owned by the same author

`irurueta-navigation`, `irurueta-navigation-inertial`, `irurueta-navigation-inertial-extra`
(pure Java algorithms), `irurueta-android-glutils`, `irurueta-android-gl-cube`,
`irurueta-android-test-utils`. Sources are on GitHub under `albertoirurueta`; several are
checked out next to this repository (`~/repositories/android`, `~/repositories/common`).
When an upstream default or API changes, tests here that assert default values break.

**Read the irurueta sources before coding against them.** A code change that touches, or could
reuse, one of these dependencies must take its actual source into account: what the class does,
its conventions (frames, signs, units, matrix layout), its threading and what it already offers,
so that the change builds on the library and does not re-implement or contradict it. Read the
source of the version this project depends on (`gradle/libs.versions.toml`): the public GitHub
repository at that tag, the sources jar on Maven Central, or the local checkout at that tag
(`git show <tag>:<path>`; a checkout may be ahead of the released version). Do not rely on
memory or on the API surface alone, and prefer an irurueta class (for example `GLTextureView`
and `CameraConverter` for OpenGL views) over a platform or hand-written equivalent.

## Commands

```bash
./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin
./gradlew :lib:testDebugUnitTest
./gradlew :lib:testDebugUnitTest --tests '*.SomeClassTest'
./gradlew :lib:lintDebug
```

The unit suite has about 7,700 tests; run a selector while iterating.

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

## API design

The irurueta libraries aim to let callers use them in the way they prefer (primitives, unit
types, arrays or matrices; NED or ECEF; with or without a listener) and always with performance
in mind: no allocation or copying on per-sample paths, and reusable instances and result objects.

Offer that flexibility through **setters and builders, not constructor overloads**. Every
optional parameter and representation added to the constructors multiplies their number
(upstream calibrators reach 234 constructors each, and constructor tests are about 75% of that
test suite). For a new or edited class:

- keep a no-argument constructor and at most one constructor with the inputs the class cannot
  work without, each optionally with the listener; in Kotlin prefer default arguments;
- put everything else in setters, and add a builder when a class has more than a few optional
  settings; the builder accepts the alternative representations;
- builders are for configuration time only: never require one per sample, and do not add one to
  small value classes created in sensor loops.

## Member ordering

Order the members of a class, in main and test code, so that a reader meets the public surface
first. Within each group, order by accessibility: `public`, then `protected`, then `internal`
(Kotlin) or package-private (Java), then `private`.

**Kotlin** (follows the Kotlin coding conventions):

1. Property declarations and initializer blocks. Properties are initialised in textual order, so
   a property that another initializer reads must stay above it even if it is less visible.
2. Secondary constructors.
3. Methods: public first, private last. Keep overloads together, and keep a private helper that
   serves a single public method below the public methods, not between them.
4. Companion object.
5. Nested classes and interfaces meant for callers (for example listener interfaces), after the
   companion object. A nested class used only inside the class goes next to the code that uses it.

**Java** (follows the Oracle/Google conventions):

1. Constants (`static final`), then other static fields.
2. Instance fields.
3. Constructors.
4. Methods: public first, private last; static factory methods go with the constructors.
5. Nested classes, interfaces and enums.

**Tests.** The `@Test` methods are the public surface of a test class: put them first, in an order
that follows the class under test, then the private helper methods, then the companion object
(Kotlin) with constants. `@Before`/`@After` methods go before the tests.

Do not reorder a file only to apply this in an unrelated change; apply it to files the change
creates or already edits.

## Known state (December 2026)

The library is experimental and only partly fixed. The audit findings and the fix plan are
tracked in the GitHub milestone "Fix and simplify inertial navigation". Read the relevant issue
before changing an area.

- **3DoF.** Attitude fusion was fixed and reduced to one complementary and one error-state
  Kalman estimator (#14, #15). The Kalman filter was cross-checked against Suh (2010) through
  Bisogni's implementation, not against the paper itself (#32); the yaw-only magnetometer update
  keeps the restricted-H_m form as a documented deliberate difference.
- **6DoF.** One local pipeline remains: `LocalPoseProcessor` and `LocalPoseEstimator` (#16).
  Given the true attitude it integrates a simulated trajectory to under 1 mm after 10 s. Since
  #17 it is the nominal state of a local 15-state error-state Kalman filter
  (`PoseErrorStateKalmanFilter`, `PoseFilterSettings`), corrected with zero-velocity updates
  while one `StationarityDetector` reports rest; the estimator enables it by default and the old
  `Zupt*` family is gone. In simulation with consumer-grade errors and default settings, rest for
  60 s drifts at most 1.1 cm (51 to 2499 m unfiltered) and a 0.5 m move and stop settles within
  3 mm with an error of 0.3 to 3.0 cm at 30 s. Known limits, recorded as `@Ignore`d tests or in the
  docs:
  - with the complementary attitude source the error after the move is 0.27 to 0.29 m, because
    the attitude filter reads linear acceleration as tilt, and zero updates cannot recover it;
  - the drift is only corrected at rest; constant velocity is undetectable with an IMU, a slow
    3 to 4 s move is reported stationary mid-motion and a noise-free constant acceleration at a
    fixed attitude is detected as rest;
  - hand tremor is accepted only up to about 0.2° at 5 Hz, with thin margins, and the simulated
    tremor does not translate as a real hand does;
  - heading is not observable from zero-velocity updates, so for them it is a consider state the filter
    never corrects (a free gain made the published heading drift up to 28° per minute at rest);
    the yaw gyroscope bias estimate is meaningless and a heading drift of the attitude source
    stays; a horizontal accelerometer bias is not separable from tilt at constant attitude;
  - with fused attitude sources the gyroscope-bias state is the drift of the injected attitude,
    not the gyroscope bias, so there is no zero-angular-rate update (evaluated and removed);
  - every default is an unvalidated order of magnitude.
  - the reported covariances and margins (#51, `processors.uncertainty`) are consistent in simulation for roll, pitch
    and the 6DoF position ellipsoid with the true and Kalman attitude (shares inside the 95% region of 0.83 to 1.000),
    but not for the Kalman heading (0.000: error about 5.9 degrees against a reported sigma of about 0.12 degrees, the
    filter models only white magnetometer noise), not for pitch under rotation, and not for the position with the
    complementary attitude (the 0.27 to 0.30 m error is not in the covariance); a share of 1.000 shows only that the
    region is not over-confident. The confidence level of Android's heading accuracy is undocumented.
  - the distance and the path length between two marked points (#53, `processors.distance`, optional `DistanceSettings`
    of `LocalPoseProcessor` and `LocalPoseEstimator`, off by default) come from the same filter augmented with clones of
    the position at the marks and a path-length state (`FilterAugmentation`, up to 10 columns). In simulation with the true
    or the Kalman attitude, a 0.5 m move has an error of 1 to 5 mm with covering margins that are 3 to 4 times tighter than
    two independent position variances, and no drift in 60 s of rest after the end mark; it costs 4 to 24% of a processor
    step (none when off). Known limits: the complementary source (0.24 to 0.42 m, not in the covariance) and the Kalman source
    on a 3 s arc (2.5 to 6 cm short: it takes acceleration as tilt), fixed in simulation by the opt-in
    `LocalPoseEstimator.maxTiltCorrectionPauseSeconds` (about 1 cm, inside of the margin). The default `minimumSpeed` is 0.01 m/s. Not measured on a device (the sample app has a Measure region for it).
  - external measurements (#57, `processors.external`, optional `ExternalMeasurementSettings`): position fixes and ranges
    in a map frame (`MapFrame`, `MapAlignment`, `MapGeoReference`) are queued from any thread and compared with the state
    at their own timestamp. Alone they do not correct the filter; the complete updates are #59 (position, gating, below), #60
    (range) and #61 (floor).
  - map alignment and heading from position fixes (#58, optional `HeadingAidingSettings`, off by default, states
    `UNALIGNED` / `ALIGNED` / `LOST`): a closed-form rigid fit (`MapYawInitializer`) writes `MapAlignment` once, then a
    built-in updater applies each fix with `PoseErrorStateKalmanFilter.updatePosition` (full `R`, heading gain active only
    while `ALIGNED`) and the heading correction goes to the attitude correction, never to the attitude source; zero updates
    still apply no heading gain. In simulation (`WalkingWifiScenario.standard`, fixes of 4 m every 3 s, any start yaw) the
    yaw information bound is 9.77 degrees at 30 s and 7.50 at 60 s, and the yaw error with the true attitude is 19.4 to
    19.8 degrees rms at 30 s and 15.9 to 16.3 at 60 s (covered by the reported sigma; single seeds reach 48.5 and 34.6 degrees; over 40 seeds 25.6 to 25.7 and 12.3 to 12.5 degrees rms, largest 78 and 35); the issue's 5 degrees at 30 s is
    below the bound and withdrawn (#80): the target is every seed below 3 times the bound (29.3 and 22.5 degrees), not met. Known limits (6 `@Ignore`d tests): Kalman attitude 27.4 to 35.8 and 17.7 to 38.4 degrees, biased and not
    covered; with `PedestrianSettings` (#62, default step length) it is 13.3 to 16.7 and 16.0 to 16.4 degrees, covered, as with
    the true attitude (13.5 to 13.7 and 14.3 to 14.8), also with the default gate of #59 (12.6 to 16.3 and 9.7 to 16.7), but single
    seeds reach 36 to 38 degrees at 60 s, the error does not decrease from 30 s to 60 s and at 50 Hz the position
    at 60 s is worse (47.15 m against 33.79 m, max 106.23 m, 77 step updates applied and 17 rejected; the cause is the tilt of the Kalman attitude at 50 Hz, #99; use 200 Hz or more), tests and documentation only (#81); neither the tilt pause of #53 (`maxTiltCorrectionPauseSeconds`: the walk moves from the first sample, so the
    pause never arms before the first stop, and armed after 2 s of convergence it is no better, 31 to 53 degrees at 30 s; pausing from the
    very first sample is not valid, the magnetometer update then corrupts the tilt by tens of degrees) nor shorter windows
    (`initDistanceMeters` 8 / 6 / 4 identical) fix it (#81, production unchanged); the complementary attitude does not converge
    (131 to 157 degrees; 22 to 26 at 30 s and 25 to 32 at 60 s only with a pause armed from the start) and `LocalPoseEstimator`
    rejects it with heading aiding unless `alignmentKnown` (`IllegalArgumentException` at construction; the processor accepts any attitude); ideal sensors give the same error (22.1 and 18.4 degrees), so the limit is not the sensors (see #80 below); the coarse initialisation fails its decision rule (below 45 degrees at alignment in
    0.925 of the runs, 0.95 required) and a test-only bank of 12 yaw hypotheses is worse or no better (no production
    bank); #80 measured three candidates with the true attitude and 40 seeds and adopted none (no default changed, no new setting):
    `maxInitialYawStandardDeviationRad` 0.35 gives 13.5 to 13.7 degrees at 30 s and 11.2 to 11.3 at 60 s, aligned at 18.5 s and below
    45 degrees in 1.000, but one seed is still above 3 times the bound (3.04 to 3.09 and 4.3 to 4.4 times), the improvement (12 and
    1.1 degrees) is below the standard deviation over the seeds (25 and 12 degrees) and the Kalman attitude without the step model is
    worse (36.3 to 41.7 degrees at 30 s at 50 Hz), so a caller may set it but it is not the default; 0.25 aligns at 27.5 s, 0.17 at
    48.5 s and 0.10 never; scaling the gyroscope noise or gyroscope-bias PSD changes nothing, and a tenth of the initial
    gyroscope-bias standard deviation breaks the Kalman coverage (0.850 to 0.350 at 200 Hz); a re-fit of the alignment with every
    fix until its sigma is 0.26 rad (an opt-in, implemented, measured and removed) gives 16.4 to 17.4 and 11.9 degrees with a
    position error at 30 s of 5.2 to 5.9 m against 3.5 m, and with 0.17 rad or less the sigma does not cover at 30 s (0.850); the
    two `@Ignore`d tests of the true attitude (every seed below 3 times the bound, the decision rule) were removed because they
    cannot pass: a batch fit over an exact track reaches 1.04 times the bound with a largest error of 2.2 to 2.5 times, the filter
    given the true alignment has 0.80 times the bound at 30 s but 1.35 at 60 s (it loses accuracy after the alignment, the heading
    is corrected mostly at the turns), and 45 degrees is 1.9 sigma of the accepted fit (figures in the class KDoc of
    `HeadingAidingScenariosTest` and in `external-measurements.adoc`); `estimateHeadingDrift` does not help (default `false`); the heading correction moves up to 2.45e-4 rad in a
    stop (second-order twist of tilt corrections); the gate is described in #59 below; since #82 the marks of a distance in progress share the
    uncertainty of the alignment (`FilterAugmentation.addAlignmentUncertainty`) and, for position fixes that correct the heading, the
    part of the correction of the velocity and of the chord between the marks that the heading explains is applied as a turn, with
    the covariance rotated (`rotateHorizontalErrors`): with exact sensors the fixes change the distance by less than 0.1 mm (before
    9 mm / 10.3 cm / 72.7 cm for fixes of 0.05 / 0.5 / 2 m), and with `TYPICAL_PHONE` the error is 0.195 / 0.44 / 1.25 m (before
    0.196 / 0.46 / 1.31) with a share inside 1.96 sigma of 0.40 / 1.00 / 1.00 (unchanged; not covered with 0.05 m fixes, 1 `@Ignore`d test
    in `DistanceHeadingAidingScenariosTest`); the path length does not change either, and the clones exist with heading aiding even
    without `uncertaintyEnabled`; rejected:
    turning the whole track about the pivot (breaks the heading at a turn), every correction across the chord as a turn
    (`TYPICAL_PHONE` 2.0 m), and the same for range updates (a bound of `RangeScenariosTest` passed by centimetres), so ranges that
    correct the heading still change a distance in progress. With a geo-referenced map `getNedFrame` /
    `getEcefFrame` work without magnetometer once aligned (`MapGeoReference.trueNorthYawRad` is `+northAngleRad`; a map
    x axis off true north is covered by one unit test only). Fix seeds of consecutive fixture seeds are
    correlated: use `HeadingAidingFixture.INDEPENDENT_FIX_SEEDS`. Not measured on a device.
  - robust absolute position updates (#59, `PoseFilterSettings`, applies to the built-in updater only): each fix is skipped
    if closer (before or after) than `minPositionFixIntervalSeconds` (2.5 s) to the last applied one of its `sourceId`, has `R` multiplied by
    `positionFixNoiseInflation` (1.5), and is gated with `d² = δzᵀ (P + R)⁻¹ δz` against `ConfidenceFactor.joint(0.99, n)²`
    (`REJECT` default or `INFLATE`, Groves 17.3.1); `positionFixReinitialisationCount` (5) consecutive rejections of one `sourceId` (each
    source counts its own since #115 and an applied fix of any source ends every run; fixes applied with `INFLATE` do not count) replace the position by the fix and widen the velocity variance by the growth of the innovation
    during the run (`reinitialisePosition`; velocity estimate, tilt and biases kept). Counters on processor and estimator.
    A fix applied by the caller's updater, or while `UNALIGNED`, is not gated. In simulation (`WalkingWifiScenario.standard`,
    fixes of 4 m) the horizontal RMS of the fixes alone against the fused is 5.812 vs about 5.28 m every 1 s, 5.745 vs about
    5.0 every 3 s and 6.021 vs about 7.2 every 5 s (worse); NEES 1.05 to 1.26, below the 95% bounds (conservative); latency
    0 / 0.5 / 1.0 s gives fused RMS 4.66 / 5.0 / 5.75 m. Known limits (13 `@Ignore`d tests, 11 in `PositionFixScenariosTest`,
    1 in the interaction test and 1 in `HeadingAidingScenariosTest`): a 20 m outlier is only about 2 sigma against the innovation covariance and is rejected in
    1 of 10 runs (the issue's criterion is not met); a burst of 5 outliers at 20 m does not re-initialise; a start 30 m away
    is not recovered reliably with count 5 (count 2 works; a far fix passes the widened gate first and corrupts velocity, tilt
    and biases: 2 to 32 m at the end from 30 m, 7 to 189 m from 80 m); the #58 heading scenarios run with the gate open, and
    with the default gate the true attitude keeps its figures but the Kalman one is worse (16.3 to 40.4 degrees at 60 s); the fused error at the stop of a walk is worse than without
    fixes (0.45 to 3.1 m against 0.08 to 0.93 m). Defaults chosen by a sweep over a persistent non-line-of-sight bias;
    unvalidated, not measured on a device.
  - range updates to located access points (#60, `PoseFilterSettings`, `RangeOffsetStates`, applies to the built-in updater only):
    a range is a scalar update (`PoseErrorStateKalmanFilter.updateRange`, `H = (0 0 -uᵀ 0 0)` with `δp = p̂ − p`, `R = σ² + uᵀ Σ_ap u`),
    applied only while the aiding is `ALIGNED` and only with `rangeUpdateMode` `RANGES` or `BOTH` (default `FIXES`, so nothing
    changes; `BOTH` counts the information twice when the fixes come from the same ranges). `R` is multiplied by `rangeNoiseInflation`
    (2.5) and, for a positive innovation (without the estimated offset), by `positiveRangeInnovationInflation` (3); gate `d² = δz²/S` against `rangeGateConfidence`
    (0.999, one degree of freedom, `REJECT` default or `INFLATE`). Lock-outs (the attitude filter takes acceleration as tilt, the
    velocity drifts and good ranges are dropped) are avoided with `rangeAccelerationNoisePsd` (0.4 m²/s³, added while ranges are
    used and the device moves) and recovered with `rangeReinitialisationCount` (4 net rejections of at least two access points make
    the horizontal position, velocity and tilt covariance large again). Optional offset
    states per access point (`rangeOffsetModel` `NONE` default, `RANDOM_CONSTANT` or `GAUSS_MARKOV`, up to 8 slots recycled by
    `sourceId`, joint covariance with the 15 states, priors with `setRangeOffsetPrior`, estimate with `getRangeOffsetEstimate`);
    with them the sweep prefers inflations of 2 and 2. No dependency on `irurueta-navigation-indoor` (the docs show the adapter).
    In simulation (`RangeScenariosTest`, `WalkingWifiScenario.standard`, seeds 1 to 10, true attitude and known alignment unless stated,
    horizontal RMS) with 3 / 5 / 8 access
    points ranges give 1.056 / 0.684 / 0.600 m (NEES 0.4, conservative) against 1.894 / 1.279 / 1.105 m fused with
    the fixes of the same ranges, and with drawn offsets of 0.5 to 2 m 1.492 / 1.064 / 0.980 m against 34.5 / 2.88 / 12.2 m; with the
    Kalman attitude 1.340 / 0.707 / 0.714 m at 50 / 200 / 500 Hz (fixes 20.1 / 1.740 / 4.129) and with the complementary one 0.92 m; an
    estimated alignment gives 0.87 to 1.78 m; with only one or two access points visible from 20 to 40 s the largest error is 3.9 and
    2.7 m (11.2 m with the inertial sensors alone); a start 15 m away gives 2.6 to 2.9 m (6.9 to 11.0 without re-initialisation); 1.5 m
    of offset on one access point is estimated with 0.22 m rms after 60 s (9 of 10 runs within 0.3 m, largest 0.47 m). Known limits
    (3 `@Ignore`d tests in `RangeScenariosTest`): the NEES of ranges is below the lower bound (conservative); the offset is not within
    0.3 m in every run; with one access point visible and the true attitude the error is not half of that of the fixes (the added
    noise costs 1.8 to 3.9 m there, and 0.54 to 0.68 m with clean ranges). Also: a lock-out with a single access point is not
    re-initialised; position fixes do not have these mechanisms and still lock out with an estimated attitude; the offset of an
    access point is unobservable at rest with a single one; the distance clones keep no correlation with the offsets. Defaults chosen
    by sweeps of 96 and 48 cells that include the estimated attitudes; unvalidated, not measured on a device.
  - floor (constant height) constraint (#61, `PoseFilterSettings.floorConstraintEnabled`, off by default, built-in logic of
    `LocalPoseProcessor`; `FloorConstraintState`): a scalar vertical position update (`PoseErrorStateKalmanFilter.updateVerticalPosition`,
    `H = -1` on the down position, Groves 15.4.2, 15.2.2) applied only while the device is not stationary, with an optional zero
    vertical velocity update (15.4.3), `R = (σk)²` with `σ = floorHeightNoiseStandardDeviation` (0.2 m) and a gate
    `floorGateConfidence` (0.99). The gain is restricted to the down position and down velocity (consider states): the unrestricted
    gain made the flat horizontal RMS 4 to 4.6 times worse by reading the bounce of the hand as tilt and bias error. The reference is
    `setFloorReferenceHeight` (a height above the map floor, `d_ref = mapAlignment.height - h`) or the filter's `dd` at the first
    sample; a floor change is detected (filtered down velocity above 0.3 m/s with window 2 s, or a departure above 0.5 m; resumes after
    1 s of quiet) or reported with `notifyFloorChange`. The detector watches the vertical motion integrated from the accelerometer
    alone since a checkpoint 2 to 4 s old (the constraint hides the motion from `vd`), and on suspension and on resuming the height and
    velocity are replaced by that integration (`reinitialiseVertical`); a height given by the caller always replaces the estimate. In simulation (`WalkingWifiScenario.standard`, seeds 1 to 10, 50 / 200 / 500 Hz,
    true attitude) the vertical RMS of the flat walk goes from 2.66 to 0.018 m inertial only (1.28 to 0.018 with fixes, 2.34 to 0.022
    with ranges); the horizontal RMS is unchanged inertial only (3.998 / 3.912 / 3.906 m off, 3.999 / 3.912 / 3.907 on) and with fixes
    (5.02 to 5.00), but 16 to 29% worse with ranges (1.06 to 1.37 m). Stairs of 3 m: 9.1 m of error without it, at most 0.22 m with automatic
    suspension (0.39 m with fixes); a 1 m ramp 0.23 m. A caller height is only valid once the device is on that floor, moves the
    height as a correction (distance marks move too) and follows `mapAlignment.height`. Known limits (5 `@Ignore`d tests in `FloorConstraintScenariosTest`): the
    horizontal error with ranges; the height NEES is 1.18 to 1.22 with the true attitude against a bound of 1.18 and up to 4.69 with
    the Kalman one at 50 Hz; a diverging attitude looks like a climb (Kalman at 50 Hz: vertical RMS 0.25 to 0.57 m, 0.57 with ranges);
    a lift is 3.1 m off (the zero updates hold the height at constant speed) unless the caller reports the new height (0.024 m). In a
    sweep of 100 cells the defaults have the best score. A test-only barometer detector (`PressureSimulator`,
    5 Hz) detects stairs in 1.0 s, a lift in 1.1 s and a ramp in 2.8 s, but a drift of 5 hPa/h gives false suspensions in 10 of 10 flat
    runs and a 0.1 hPa door step 2 per run; no production barometer was added, follow-up decision pending. Not measured on a device.
  - pedestrian dead reckoning (#62, `processors.pose.pdr`, optional `PedestrianSettings` of `LocalPoseProcessor` and
    `LocalPoseEstimator`, off by default and bit-identical when `null`): `StepDetector`, `ActivityClassifier` (`AT_REST`,
    `WALKING`, `HANDHELD_MOTION`), `StepLengthModel` (`Δr = c0 + c1/τ + c2σf² + c3θ`, Groves 6.4), and
    `PedestrianCalibrator` (opt-in `c0` and boresight `ψ_bh` by linear regression of the fixes on the path of the steps; readable to keep
    them), applied per step as a
    horizontal velocity pseudo-measurement (`PoseErrorStateKalmanFilter.updateHorizontalVelocity`, along and across the walking
    direction `ψ_nav + ψ_bh`, gain restricted to velocity and position, gate 0.99, only while `WALKING` and not stationary;
    with heading aiding `H` also has the term `v δψ_d` across, without which the fixes turned the heading by more than 100 degrees
    in a 5 minute walk).
    A position increment per step (option 2) and a constant-heading constraint were implemented, compared and removed. In
    simulation (`WalkingWifiScenario.standard`, seeds 1 to 10, 50 / 200 / 500 Hz, true attitude): step count error 0 (processor
    recognises 94 of 100), drift without fixes 2.84 / 2.87 / 2.87 % with the default `c0`, 0.63 / 0.65 / 0.66 % with 0.64 m,
    2.4 % with `c0` estimated in 60 s and 1.9 % in 5 minutes (PDR off 3.13 / 1.81 / 1.84 %, worse RMS but better final drift than
    the last ones at 200 and 500 Hz; acceptance 1, below 5 %, met); fused RMS with fixes of 4 m every 3 s 2.296 / 2.360 / 2.372 m with `c0`
    estimated online, 2.285 / 2.351 / 2.364 m with the default and 1.318 / 1.322 / 1.323 m with 0.64 m, against 5.0 m off and
    5.745 m of the fixes alone (ratio 0.41 / 0.41 / 0.23, target 0.7 met; every 5 s 2.53 to 2.65, 2.57 to 2.69 and 1.38 to 1.39
    against 7.2 m); `c0` after 437 m of laps with fixes is 0.56 m (the target is 0.60 m, rms error 0.046, sigma 0.052); boresight of 35
    degrees 11.9 degrees off at 59 s (sigma 12.0), fused RMS 4.3 m against 4.8 ignoring it; handheld swing, rotation and tremor give 0 steps and an identical position
    (acceptance 3 met). Known limits (1 `@Ignore`d test in `PedestrianScenariosTest`, 2 `Assume`d device replays): with the Kalman
    attitude, `c0` 0.64 m and no fixes the drift is 81.89 % at 50 Hz (worst run 181 %), 4.22 % at 200 Hz and 5.14 % at 500 Hz (cause measured in #99: the tilt of the Kalman attitude is
    3.93 degrees on average at 50 Hz against 0.81 and 1.10 at 200 and 500 Hz, an error that exists with ideal sensors and
    grows with the sample interval below 200 Hz, probably a discretisation error (mechanism not isolated), not the heading at 50 Hz; recommended minimum rate 200 Hz, no production change; with fixes every 3 s 16.6 / 2.01 / 2.79 m at 50 / 200 / 500 Hz); with `estimateBoresight` and no fixes PDR does nothing; the position increment was
    better than the velocity update with fixes every 3 s (0.71 to 0.76 against 1.32 m) but 2 to 3 times worse without them;
    the default `c0` leaves the distance 13 % short; pocket, running and stairs are not modelled; defaults are unvalidated and
    nothing is measured on a device (the 20 m line and loop replays are skipped without recordings).
  - received power (RSSI, #93, `RangeProfileSettings`, `RangeMeasurement.profile`, `PoseFilterSettings.rangeProfiles`): the caller
    converts a power to a range (`PowerToRangeAdapter` in the test fixture; the standard deviation evaluated at a fixed reference
    distance, not at the measured one: 27 % short otherwise) and submits it as a range; a power measurement of the filter
    (option 2) was implemented, measured and removed (lower RMS in 9 of 18 comparisons, so not clearly better). `sourceId` is the
    located point and the profile tells the kinds apart (offset states per (`sourceId`, profile), rejection score per point);
    the default profile changes nothing. In simulation power only is 15.1 m with the defaults and 6.3 m (true attitude) / 7.1 m
    (Kalman) with a profile of noise inflation 10 and positive inflation 6, power with RTT stays within 0.3 % of RTT alone; old
    scan results and bursts were measured with no default changed. Known limits: power alone is over-confident with the defaults and
    a `Pt` or `n` error not reported to the filter gives 10 to 72 m; the figures come from the log-distance model, not from a
    device; `irurueta-navigation-indoor` is not a dependency.
  - map position at a past timestamp (#94, `processors.external.HistoricMapPosition`, `HistoricPositionStatus`,
    `getMapPositionAt(timestampNs, result)` of `LocalPoseProcessor` and `LocalPoseEstimator`; needs `externalSettings`): the
    history of the external measurements is interpolated at the timestamp (clock of the inertial samples, supplied by the caller)
    and converted with the current `mapAlignment`, into a reusable result with a status (`AVAILABLE`, `TOO_OLD`, `IN_FUTURE`,
    `NOT_ALIGNED`, `NOT_AVAILABLE`); it is meant to locate readings that arrive late. The covariance is the current position block
    rotated to the map (`covarianceSource` `CURRENT`, `NONE` without filter); storing the block per history entry
    (`historyStoresCovariance`) was implemented, measured and removed (pooled share inside the 95 % region closer to 0.95 than the
    current one at 2 of 3 rates, 3 required: 0.8099 / 0.8664 / 0.8935 against 0.8070 / 0.8654 / 0.8956 at 50 / 200 / 500 Hz; about
    48 kB, 55 % more). In simulation (`HistoricMapPosition*ScenariosTest`, `WalkingWifiScenario.standard`, seeds 1 to 10, delays of
    0.5 / 1.0 / 1.9 s) the queried position minus the reported one is exactly 0 for pairs with no correction in between and at
    most 1.8e-13 m after removing the external corrections; later corrections move a position already read (the history is
    shifted, a new alignment re-expresses it): 1.159 to 2.464 m rms (3D) without measurements (the stop), 2.297 to 4.520 m
    with fixes and 0.855 to 1.519 m with ranges, true attitude. A query costs 84 to 98 ns with a filter, 51 to 59 ns without one and about 2.5 ns without
    `externalSettings`; nothing is added to the sample path and the history is 1002 entries of 88 bytes (about 88 kB) with the
    defaults. Known limits (3 `@Ignore`d tests): the covariance is consistent only where the current one is (true attitude, and
    Kalman with ranges, shares 0.966 to 1.000) and over-confident with the Kalman attitude without measurements (0.355 to 0.597)
    or with fixes (0.497 to 0.854); 24 bytes are allocated once at the first stationary sample, also without `externalSettings`
    (origin not identified); the allocation tests are skipped under the JaCoCo agent, so CI does not run them; not smoothed; using
    the positions to estimate an access point that already corrects the filter counts information twice. Not measured on a device.
  - geodetic, ECEF and map coordinates (#111, `processors.external.GeodeticMapConverter`, `MapGeoReference.eastNorth`): a
    pure class that converts positions, velocities and 3x3 covariances between geodetic coordinates, ECEF, true-north NED at
    the map origin and a geo-referenced `MapFrame`, into caller objects and without allocating (0 bytes over every method;
    the constructor allocates; not thread safe). The geodetic formulas are those of `irurueta-navigation` 1.9.0
    (`NEDtoECEFPositionConverter`, `ECEFtoNEDPositionConverter`; `1.9.0-SNAPSHOT` until it is released; its frame converters
    still allocate), none is written here. `LocalPoseProcessor.getEcefFrame` uses it with unchanged results; inputs of the
    processor and estimator in geodetic or ECEF coordinates are those of #114, below. Round trips are within 1 mm for points within 1 km at
    latitudes 0 / 45 / 80. The map is the plane tangent to the ellipsoid at its origin: computed with the converter (WGS84)
    at 10 m / 100 m / 500 m / 1 km / 5 km / 10 km, a floor point to the north is 0.0079 mm / 0.789 mm / 1.97 cm / 7.89 cm /
    1.97 m / 7.89 m above the surface with the origin at latitude 0 (7.85 cm and 7.82 cm at 1 km at 45 and 80; a point to the
    east is up to 0.7 % lower), and north at a point to the east is turned from the map north by 0.0000897 / 0.000897 /
    0.00448 / 0.00897 / 0.0448 / 0.0897 degrees at 45 and 0.000508 / 0.00508 / 0.0254 / 0.0508 / 0.254 / 0.508 degrees at 80
    (0 at the equator and for a point to the north); both within 1 % of `d² / 2R` and `d tan φ / R`, asserted by
    `GeodeticMapConverterTest`. Known limits: one map is for a building or a campus; NED vectors and covariances are along
    the axes at the origin and a covariance is rotated, not propagated through the curvature; the map north is not defined at
    a pole, within about 1 m of the polar axis the horizontal error can reach about 15 cm and within about 43 km of the centre
    of the Earth the result can be NaN; heights are above the WGS84 ellipsoid; the allocation tests are skipped under the
    JaCoCo agent. Computed figures, not measured on a device.
  - indoor and outdoor baseline (#112, test code and docs only; `IndoorOutdoorScenario`,
    `IndoorOutdoorBaselineScenariosTest`): ranges only indoors, fixes only outdoors (every 1 s, correlated 3 m over 30 s
    plus 1 m white, degraded within 10 m of the door), a 60 s gap without any measurement and offsets of 0 to 5 m; every
    default is a guess of #112. The runs with ranges use `rangeUpdateMode` `BOTH`, not the `RANGES` of the issue, because `RANGES`
    also ignores the fixes outdoors (`BOTH` adds `rangeAccelerationNoisePsd` while moving, also outdoors and in the gap);
    the outdoor walk has no ranges and uses the default `FIXES`. Horizontal RMS, seeds 1 to 10, 200 Hz, true / Kalman attitude: indoors 2.33 / 2.72 m
    (source alone 1.71), outdoors 37.5 / 38.1 m (7.95), after exit 14.5 / 14.7 m (12.4), after entry 5.3 / 6.3 m (1.3), gap
    127 / 128 m, after gap 89 / 90 m (5.1); without gap outdoors 7.2 / 7.3 m (6.5); outdoor walk 5.33 / 5.73 m (4.51; 5.18 / 5.47 with `BOTH`). Known
    limits: the fused position is worse than the source alone in every comparable figure (the sources alone pay no
    latency); the Kalman attitude diverges at 50 Hz (1991 m outdoors, #99) and its gap error is larger at 500 Hz (343 m)
    than at 200 Hz (not investigated). The figures are the reference for #115 and #117; reproducing them on x86 is
    unverified, so the diverging figures are asserted only as not below half of the recorded ones. The tests add about 70 s (136 s with 4 processors, measured on arm64) plus about 29 s of the scenario test.
    Computed figures, not measured on a device.
  - global position fixes and outputs (#114, `processors.external.GlobalPositionFixMeasurement`, `GlobalPosition`,
    `GlobalPositionStatus`; `enqueue` / `submitGeodeticPositionFix` / `submitEcefPositionFix`, `getGlobalPosition`,
    `getGlobalPositionAt`): a geodetic or ECEF fix is queued as submitted and converted on the sample thread into a map fix
    with the geo-reference of `mapFrame`, then handled as any map fix; without geo-reference it is
    `REJECTED_NO_GEO_REFERENCE`, unless `ExternalMeasurementSettings.createGeoReferenceFromFirstFix` (off by default, needs
    `headingAidingSettings`) creates an east-north map with its origin at the first fix (kept over `start` / `reset`).
    Outputs carry the current covariance in NED axes at the map origin and ECEF, and follow the availability rule of
    `getMapPositionAt`. In simulation (`GlobalPositionFixScenariosTest`, `WalkingWifiScenario.standard`, seeds 1 to 10, 50 /
    200 / 500 Hz, true attitude) the positions differ from the same fixes in map coordinates by at most 8.6e-9 m (3.7e-5 m
    for horizontal-only ECEF fixes given at another height); read back, under 6.9e-9 m and covariance difference 0 (same
    converter, not an independent check of the rotation); a map created from the first fix (0.5 s) is available at 0.5 s with
    `useMagneticHeading` (RMS 5.68 to 5.69 m) and at 9.5 s without absolute heading (5.25 to 5.28 m, other interval).
    Processed fixes and queries allocate 0 bytes (processor level only; skipped under the JaCoCo agent). Known limits:
    creating the map discards the fixes stored for the coarse alignment; the map is only created while the heading aiding is
    `UNALIGNED` (once aligned by map-frame fixes, or with `alignmentKnown`, a global fix is rejected with
    `REJECTED_NO_GEO_REFERENCE`); a horizontal-only first fix
    gives origin height 0; with ECEF axes a zero variance can pass `isValid` and then be `REJECTED_INVALID`. Not measured
    on a device.
  - profiles and counters of position fixes and time-correlated errors (#115, `PositionFixProfileSettings`,
    `PoseFilterSettings.positionFixProfiles`, `PositionFixCounts`; built-in updater only): a fix carries a caller-chosen
    `profile` (default 0) that overrides the gate confidence and action, the re-initialisation count, the noise inflation and
    the minimum interval; `appliedFixCount` and `getPositionFixCounts(profile, result)` count them without allocating (a
    profile without element counts as 0). No default changed. **One change of behaviour**: the rejected fixes of a run are counted per
    `sourceId` (up to 8), not once for all sources, and an applied fix of any source ends every run (ending only that of its source let a persistently wrong source re-initialise the position while another one tracked); with one source nothing changes. In simulation
    (`CorrelatedFixScenariosTest`, outdoor walk of #112, one fix per second, 3 m correlated over 30 s plus 1 m white, seeds 1
    to 10, horizontal RMS true / Kalman, 200 Hz) the fixes alone have 4.51 m, the defaults 5.33 / 5.73 m (share inside 95%
    0.96 / 0.96), the proposed example profile (inflation 3, interval 0) 4.90 / 5.16 m (0.93 / 0.91) and interval 5 s with
    inflation 1 6.14 / 6.76 m (0.97 / 0.96); at 500 Hz 5.34 / 5.84, 4.90 / 5.17 and 6.14 / 6.84 m. An offset state per source
    was prototyped, measured and removed: its rule (10% lower RMS or share 0.05 closer to 0.95 at every rate; requiring it with both
    attitudes was a choice of this change, the issue names none) failed closely with the true attitude (4.412 m against 4.406
    needed) and is met with the Kalman attitude alone at the three rates (12.89 against 19.19 m at 50 Hz, 4.54 against 5.16 at
    200 Hz and 4.52 against 5.17 at 500 Hz, 33 / 12 / 13 % lower), so the decision is open to revision. Known limits (2 `@Ignore`d tests): no setting makes the fused error lower than that of the fixes
    alone (lowest 4.88 m); the Kalman attitude at 50 Hz diverges with every setting (26.8 m defaults, 19.2 m proposed,
    shares 0.56 and 0.54, #99). Not measured on a device.
  - best satellite position accuracy of a device (#113, documentation only, `docs/modules/ROOT/pages/gnss-accuracy.adoc`):
    decision (a), nothing is added. The accuracy reported with each location is what reaches the filter; no public Android
    interface was found that gives a better position without a correction service (`injectGnssMeasurementCorrections` is a
    system interface, the fused provider takes no corrections), and real-time kinematic positioning with a phone antenna is
    not reliable in the published studies and has no maintained Android library, so it belongs neither here nor, for now, in
    the fusion library. Measured on a Pixel 7a (Android 17, Broadcom BCM4776) on 31 December 2026, at rest, in its case, sky
    partly blocked, 600 locations per provider at 1 Hz, no reference point (spread about the mean, not an error):
    `GPS_PROVIDER` 2.32 m horizontal RMS (68% within 2.20 m) against a reported radius of 4.15 m, 0.93 of the locations within
    it; `FUSED_PROVIDER` of `LocationManager` 4.27 m against 3.00 m, 0.60 within, and its mean 8.54 m from the other one; the
    error is correlated in time (0.81 to 0.87 after 30 s, 0.66 to 0.70 after 60 s), as #112 and #115 assume. Known limits: the
    phone declares signals at 1176.45 MHz but tracked none and saw no augmentation satellite, so whether the position and its
    accuracy use dual frequency or augmentation is not measured; carrier phase was valid in 0.4% of the raw measurements
    (duty cycling); open sky is not measured; one phone, one place, one run.
  - Android locations as position fixes (#116, `collectors.converters.LocationPositionFixConverter`, `LocationFixStatus`,
    `submitLocationFix(location, sourceId, profile)` of `LocalPoseEstimator`; no new setting, so nothing changes unless it
    is called): a `Location` of any provider becomes a geodetic fix without allocating, on the clock of
    `getElapsedRealtimeNanos`. The horizontal accuracy is read as a 68% radius of a circular normal error
    (`σh = accuracy / sqrt(-2 ln 0.32)`, about 1.5096) and the vertical accuracy as one standard deviation; the fix has a
    height only with an altitude and a vertical accuracy above zero, and mock, incomplete or invalid locations are not
    used. In simulation (`LocationFixScenariosTest`, outdoor walk of #112, 200 Hz, seeds 1 to 3, Kalman attitude, known
    alignment) position, velocity and position covariance are exactly those of the same values submitted in geodetic
    coordinates. Checked on a Pixel 7a (Android 17) on 1 January 2027: fused `LocationManager` locations and accelerometer
    timestamps are both on the elapsed realtime clock, so no correction is needed (delays at delivery 6 to 14 ms and 21 to
    173 ms). Known limits: the circular normal error is an assumption (#113 found 0.93 of the satellite and 0.60 of the
    fused locations of one phone within their radius of the mean of the locations, not of a true position); the time
    correlation of consecutive locations is not modelled (#115 profiles); the clock check is one phone, one run, one
    provider, with a background location request (locations 30 s apart); the allocation test is skipped under the JaCoCo
    agent. Apart from the clock check, not measured on a device.
  - smooth handover between sources (#117, `OnReinitialisationListener`, `reinitialisationListener` of `LocalPoseProcessor`
    and `LocalPoseEstimator`, `null` by default; test fixture `HandoverSmoothnessMetric`): "smooth" is an error over
    consecutive samples below `3 s` (C1), over 1 s windows below `3 sqrt(s1² + s2²)` (C2) and a fused 10 s horizontal RMS
    not above the best single source after each transition, with `s = sqrt(σN² + σE²)`. The listener is told once per
    re-initialisation of the position or of the range covariance, on the sample thread and with primitives only; its
    timestamp is that of the last processed sample, whose delivered pose still holds the old position. No default or
    behaviour changed apart from it. In simulation (indoor and outdoor walk of #112, offsets of 0 / 1 / 3 / 5 m and no gap,
    50 / 200 / 500 Hz, true and Kalman attitude, seeds 1 to 10) 22 of 90 cells pass (C1 0 of 30, C2 22 of 30, RMS 0 of 30),
    before and after: no remedy was kept. No criterion fails only because of the offset. C2 fails only with the Kalman
    attitude (every case at 50 Hz; at 200 Hz offsets 0 and 1 m and no gap), and at 500 Hz it passes partly because the
    diverging filter reports a large sigma. Rejected with the rule fixed before measuring: other settings of the outdoor
    fixes (no more than 22), an offset state between groups of sources (13 against 22; with an added overlap outdoors 29
    against 25 but RMS windows risen up to 7.7 m; the offset is not observable when the sources never overlap, as in the
    walk of #112) and publishing the jump of a re-initialisation over 1 to 60 s (0 of the 15 cells it can change). Known
    limits: the position can still jump and most C1 violations are not re-initialisations; the fused position after a
    transition is worse than the source alone; the Kalman attitude at 50 Hz diverges (#99); 15 `@Ignore`d tests in
    `HandoverSmoothnessScenariosTest`, and the sweep of `HandoverCandidatesScenariosTest` is skipped by `Assume` unless
    `HANDOVER_SWEEP_OUTPUT` is set. The tests add about 59 s (smoothness), 38 s (candidates) and under 1 s (others),
    measured on arm64; reproduction on x86 is unverified. Not measured on a device.
  - positions far from the origin (#118, `ExternalMeasurementSettings.reanchoringDistanceMeters` (`null` by default, needs
    `createGeoReferenceFromFirstFix`), `DEFAULT_REANCHORING_DISTANCE_METERS` 1120 m, `OnReanchoringListener`,
    `reanchoringCount`, `MapPlaneStatus`, internal `Reanchoring`): while aligned or lost, the origin of a **library-created**
    map moves to the latitude and longitude of the device (height of the old origin) beyond that distance; position, velocity,
    covariance, marks, history, queued map-frame measurements, floor reference and step calibration are transformed by a
    rigid transform, the attitude is not tilted (the globally read tilt changes by `d/R`). Global coordinates are continuous;
    the local pose and local and map coordinates jump, later map-frame measurements are read in the new map, and
    `covarianceNed` is in axes at the map origin, which move. A caller map never moves; `mapPlaneStatus` reports it beyond
    1120 m. The errors of the plane are, analytically, `d³/(3R²)` in position, `d²/(2R)` in height (1.97 m at 5 km) and
    `d tan φ / R` in heading towards east (0.254 degrees at 5 km at latitude 80), and a simulated dead-reckoned walk is off
    horizontally by `d² sin A tan φ / (2R)` (azimuth `A`; 1.38 m at 5 km, 45 / 45). In simulation (`ReanchoringScenariosTest`,
    5 km walk, distance 900 m, 5 moves) the global position steps by at most 2.64e-9 m, the ECEF covariance by 1.1e-15
    relative and the 3D distance in progress by 9.1e-13 m (the horizontal one, horizontal in the map level, by 1.1 to 1.7 mm);
    within the distance the results are bit-identical. Known limits: the horizontal RMS of the walk against that of its first
    500 m is 1.0038 pooled over seeds 1 to 10 but 1.29 for seed 3 (1 `@Ignore`d test; the same with the origin kept, fix
    errors correlated over 30 s); the height error is kept at each move without a vertical measurement; a library frame read
    from `mapFrame` is overwritten by the second move after it; `getPositionCovariance` in ECEF or GEODETIC still uses the
    rotation at `initialLocation` (about 1e-4 relative, read from the code, not tested); after a calibration change the
    stored caller alignment is not converted; vehicle speeds are out of scope; the truth is a rhumb line without transport
    rate, `v²/R`, Earth rotation or gravity and magnetic variation. Computed in simulation, not measured on a device.
  The filter is to be replaced by the upstream one (#35). The device figures of #17 are still
  to be measured (slot in `docs/modules/ROOT/pages/stationarity-zero-updates.adoc`).
- **Calibration.** Calibrators were fixed (#18): atomic `start()`, `calibrate()` valid when ready, the solve runs on
  a background executor, initial bias seeded from the Android-reported bias, gyroscope accelerometer-bias input. They
  are measured in simulation only: accelerometer and combined calibrators recover `TYPICAL_PHONE` errors at 50 to
  500 Hz, but the single-sensor accelerometer covariance is not consistent with its real error (`@Ignore`d test),
  magnetometer soft iron is recovered only up to a global scale (true / reference field norm) with an oversized
  reported covariance, the gyroscope-only calibrator needs the accelerometer bias and Ma, and the antisymmetric
  cross-coupling is unobservable. Since #19 a `CalibrationResult` (saveable, optional noise profile) is applied through
  `calibration` on the attitude estimators and `LocalPoseEstimator` (`MeasurementCorrector` replaces the Android bias;
  `SensorNoiseProfile` derives filter settings that were left at their defaults). In simulation (`TYPICAL_PHONE`, 50 to
  500 Hz) it cuts the attitude error from about 5.9 to 0.7 degrees and the 6DoF rest drift to about a third; it does not
  reach the oracle (0.7 to 0.8 degrees remain, an `@Ignore`d test). The benefit on a device is not measured, so the
  removal of calibrators that do not help is deferred to a follow-up issue (rule in
  `docs/modules/ROOT/pages/calibration-experiment.adoc`). Since #70 `LocalPoseEstimator` with the Kalman attitude source
  also takes the attitude filter noise from the profile (setting `calibration` discards the last Kalman attitude), and
  the sample app calibrates accelerometer, gyroscope and magnetometer together (`Gg` is not estimated with the
  defaults; the magnetometer block is kept only when the location is known, because without it the soft iron scale is
  arbitrary and the Kalman norm gate can reject every sample; 14 still positions are needed, the first is not counted)
  and measures a noise profile at rest, starting 1.5 s after the Start tap; it does not run the single-sensor calibrators, so the follow-up has
  to measure or remove them. #70 stays open until the device runs are recorded.
- **Device.** None of the above has been validated on a device; the evidence is simulation, except for a
  few trial walks with Wi-Fi ranges on one phone (#63, "Limits" of `docs/modules/ROOT/pages/wifi-fusion.adoc`) that are
  not an accuracy figure, and for six walks of #105 on a Pixel 7a at home on 27 December 2026 ("Results" of the same page;
  recordings `*-wifi6.csv.gz`), with access point and checkpoint positions good to about 1 m and one walk per experiment:
  horizontal RMS at six checkpoints of Wi-Fi alone against fused on the phone 2.67 / 5.35 m (loop, default switches),
  5.73 / 2.44 m (stops of 5 s), 2.99 (four checkpoints) / 17.24 m (about 75 s without any access point, not recovered 40 s
  later), 2.70 / 3.57 m (magnetometer off), 4.24 / 4.88 m (floor constraint on) and 3.28 / 6.99 m (pedestrian dead reckoning
  off). Fusion was better than Wi-Fi alone only with stops; the differences between switches are within the difference between
  two walks. The corridor experiment and a Wi-Fi 7 phone are not measured, so #105 stays open. Also on a device: the spread of
  the satellite and fused positions of a Pixel 7a at rest for 10 minutes on 31 December 2026 (#113, `gnss-accuracy.adoc`), under a
  partly blocked sky and without a reference point, so it is not an accuracy figure either. The replay
  (`WifiDeviceRecordingReplayTest`) reproduces the phone only when it feeds the filter what the screen does (rotation vector of
  Android, covariance of the access points, horizontal fixes): within about 0.3 m in four of these walks, 1.2 to 1.3 m above in the
  loop and without the magnetometer (the game rotation vector is not recorded). The access points stopped answering ranging
  some time after 17 December and answered again after a restart. The sample app has five screens (3DoF attitude, 6DoF pose, fused location, sensor recorder,
  calibration experiment) and shows on screen what is
  needed to judge a device run: sample rate, velocity and speed, stationarity, position standard deviation and time
  since reset on the pose screen, and the angle to the Android rotation vector on the attitude screen (a distance to
  Android, not an error); both screens can apply the stored calibration. Its rendering (cube in front at start,
  world-fixed, atomic handoff to the GL thread) is checked by unit tests on the matrices only, and the instrumented smoke
  tests (`app/src/androidTest`) run in CI on an emulator only. The calibration experiment screen
  (`CalibrationExperimentScreen`) measures the variants on a phone (rest, move, 90 degree rotation and half turn, with
  the complementary or the Kalman attitude filter, and with and without the noise profile); nothing has been run on a
  phone and its device columns in the docs are still "not measured".

Unit tests currently verify getters, defaults and wiring, and in places assert the buggy
behaviour. A passing test is not evidence that an algorithm is right; prefer tests that
simulate a known trajectory and compare against ground truth.

**Testing.** A ground-truth fixture lives in `lib/src/test/.../simulation`: analytic trajectories,
`SensorStreamSimulator` + `ImuErrorModel`, recording replay, `AttitudeRunner` and `Metrics`, with
scenarios at 50/200/500 Hz under `simulation/scenarios` (record a known bug as an `@Ignore`d
test that asserts the correct behaviour). For Wi-Fi fusion it also has a walking trajectory
(`WalkingTrajectory`) and Wi-Fi RTT range and position-fix simulators (`RttRangeSimulator`,
`PositionFixSimulator`), combined in `WalkingWifiScenario.standard`. For positioning that changes between indoors and
outdoors (#112) the synthetic fixes also have a white part, a wrong reported accuracy, availability (`FixAvailability`)
and an offset from the map (`MapOffset`), and `IndoorOutdoorScenario` gives a walk that leaves a building and enters it
again and an outdoor-only one. Use it for new algorithm tests; see
`docs/modules/ROOT/pages/simulation-tests.adoc`.

**Mocks.** A test class that creates a MockK mock or spy, directly or through a helper, must release them once, in an
`@AfterClass` method of its companion object (`@JvmStatic`) that calls `releaseMocks()` (`lib/src/test/.../MockRelease.kt`,
and its copy for `androidTest`). `MockKRule` and `unmockkAll()` only cancel static, object and constructor mocks; regular
mocks and spies stay registered, use memory and keep classes instrumented for every later test of the same virtual
machine (a spy that records a call returning a `Quaternion` left `Quaternion` instrumented and broke an unrelated
allocation test). Release per class, not per test: removing and restoring the instrumentation after every test makes the
virtual machine retransform classes all the time and multiplies the duration of the suite.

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
