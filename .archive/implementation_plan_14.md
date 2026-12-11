# Implementation plan: fix and consolidate complementary attitude fusion (3DoF)

## Task summary

The non-Kalman orientation estimators are noisy or laggy: the gyroscope increment is applied on the wrong side of the
fused quaternion, gains are per-sample constants (so the time constant changes 10x between 50 and 500 Hz), the gravity
low-pass starts from zero, degenerate inputs are unguarded, several constructor settings are silently ignored and
the family has many near-duplicates (plain/accurate, Accelerometer*, double-fused). This plan fixes the correctness bugs
(items 1-7 of the issue), re-expresses all gains as time constants, replaces the three left-multiplying fused
processors with one right-multiplying complementary filter with two modes (tilt-only, tilt + heading), wires or deletes
every ignored setting, and deletes the removed variants with their tests, their pose-layer dependents and their sample
activities.

Choices made (open to challenge in review):
- **Replace, do not patch, the three fused processors.** `BaseFusedGeomagneticAttitudeProcessor`,
  `BaseLeveledRelativeAttitudeProcessor` and `BaseDoubleFusedGeomagneticAttitudeProcessor` are deleted, so items 1, 3, 4
  and 9 are fixed once, in a new `ComplementaryAttitudeProcessor`, instead of three times in code that is removed.
  Items 1-7 are still proved by simulation tests (written first against the new class and, for items 2, 5-7, against
  the surviving classes).
- **Filter design.** State is the body-to-NED quaternion `q`. Prediction: `q <- q ⊗ dq(ω·dt)` (Groves eq. 5.7), with the
  selectable Euler or Runge-Kutta step. Tilt correction: with `ĝ` = predicted specific-force direction in the body frame
  (`Cᵀ·[0,0,-1]`) and `m` the measured one, apply the minimal body-frame rotation `dq_tilt = rot(ĝ × m, α_tilt·∠(ĝ,m))`
  on the right, so no Euler angles are involved. Heading correction: tilt-compensated magnetometer heading error about
  the down axis scaled by `α_heading`. Gains: `α = 1 - exp(-dt/τ)` for `τ_tilt` and `τ_heading`, never a per-sample value.
  Tilt correction is skipped when `| |a| - g | > accelerationGate`; heading is skipped when the magnetometer norm is
  outside `magnetometerNormGate` of its expected value or too close to the gravity direction. Gain scheduling by angular
  speed is dropped (item 9 is unverified against the Mahony/Madgwick papers; the gate covers the unreliable case).
  The outlier/panic counter is dropped because the gate plus time constants replace it (removes the 63-99 degree dead zone,
  item 4, and the 60-sample window, which was rate dependent).
- **What stays, per the issue:** `LevelingProcessor`/`LevelingEstimator` (the non-accurate leveling; `Accurate*Leveling*`
  is deleted as a duplicate), `RelativeGyroscopeAttitudeProcessor`/`Estimator` with a `StepType` option
  (`EULER`, `RUNGE_KUTTA`) that absorbs `Accurate*RelativeGyroscope*`, `GeomagneticAttitudeProcessor`/`Estimator`
  (accelerometer/gravity + magnetometer, no gyro; it is the absolute measurement the complementary filter uses and is
  fixed, not deleted), `AttitudeEstimator`/`AttitudeProcessor` (Android rotation vector baseline) and the Kalman files
  (out of scope, issue #15).
- **Accelerometer* wrappers**: deleted. The synced-measurement type already distinguishes accelerometer from gravity, so
  one generic class plus the existing `useAccelerometer` estimator option covers both.
- **Pose layer** (decided with the user): rewire the surviving `Fused*` pose processors/estimators to
  `ComplementaryAttitudeProcessor`, delete the `DoubleFused*` pose family and the `Accelerometer*` pose wrappers. Issue
  #16 rebuilds the pose layer afterwards; this plan only keeps it compiling and correct. Pose public API loses the
  `useAccurate*`, `useIndirectInterpolation`, `indirectInterpolationWeight`, `outlier*` and `panicCounterThreshold`
  members; this is a breaking API change to be noted in the CHANGELOG.
- **Defaults**: one `SensorDelay.GAME` default for all fused/complementary estimators, one default for the integrator step
  type (`RUNGE_KUTTA`), the same `τ_tilt`/`τ_heading` everywhere.
- **Acceptance criterion on device noise/lag versus the Android rotation vector cannot be a unit test.** It is covered by
  a documented manual procedure plus an optional `SensorRecorderActivity` recording replay (Task 12).

Source: GitHub issue #14
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "In simulation, attitude error stays below 2° for all scenarios (including upright and yaw 90° starts) at 50, 200 and 500 Hz, with the same tuning." | Task 4, Task 5 |
| 2 | "At rest, output noise is no worse than the Android rotation vector on the same device, and response lag to a step rotation is comparable." | Task 5 (simulated at-rest noise and step lag metrics), Task 12 (device procedure) |
| 3 | "No public setting is silently ignored." | Task 2, Task 6 |
| 4 | derived: items 1-7 of the issue each have a simulation test that fails before and passes after | Task 1, Task 2, Task 3, Task 4 |
| 5 | derived: the removed variants, their tests, pose dependents and sample activities are gone and the project compiles | Task 7, Task 8, Task 9 |
| 6 | derived: Antora pages and KDoc describe every remaining attitude algorithm with equations, parameters and references | Task 10, Task 11 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`P` = `processors/attitude`,
`E` = `estimators/attitude`). Language/framework key: `android` (Kotlin Android library, Gradle KTS, JUnit 4 + Robolectric
+ MockK; plain-JVM simulation fixture).

- **Fused processors (to be replaced):**
  - `P/BaseFusedGeomagneticAttitudeProcessor.kt` (531 lines): `computeDeltaRelativeAttitude` (about line 375) builds
    `Q1·Q0⁻¹` and `processRelativeAttitude` left-multiplies it (about line 417), then does slerp with
    `DEFAULT_INTERPOLATION_VALUE = 0.005`, `DEFAULT_INDIRECT_INTERPOLATION_WEIGHT = 0.01`,
    `DEFAULT_OUTLIER_THRESHOLD = 0.85`, `DEFAULT_OUTLIER_PANIC_THRESHOLD = 0.65`, `DEFAULT_PANIC_COUNTER_THRESHOLD = 60`.
    Concrete: `FusedGeomagneticAttitudeProcessor`, `AccelerometerFusedGeomagneticAttitudeProcessor`.
  - `P/BaseLeveledRelativeAttitudeProcessor.kt` (574 lines): same bug; takes yaw from the raw gyro attitude and recombines
    Euler angles. Concrete: `LeveledRelativeAttitudeProcessor`, `AccelerometerLeveledRelativeAttitudeProcessor`.
  - `P/BaseDoubleFusedGeomagneticAttitudeProcessor.kt` (524 lines) and its two concrete classes: deleted.
- **Surviving inputs:** `P/BaseGravityProcessor.kt` (`GravityProcessor`, `AccelerometerGravityProcessor`): divides by the
  norm in `adjustNorm()` (NaN in free fall), `reset()` (line about 171) does not reset the low-pass filter, gravity norm is
  recomputed each sample, low-pass constant is 0.1 s. `P/BaseGeomagneticAttitudeProcessor.kt` evaluates the world
  magnetic model and allocates a `Date` every sample (about lines 302-309). `P/RelativeGyroscopeAttitudeProcessor.kt:62`
  multiplies `delta⊗q`; `P/AccurateRelativeGyroscopeAttitudeProcessor.kt:77` multiplies `q⊗delta` and its first
  Runge-Kutta step uses a zero previous rate (lines about 97-99). `P/AccurateLevelingProcessor.kt` (lines about 96-134)
  allocates per sample.
- **Estimators:** `E/FusedGeomagneticAttitudeEstimator.kt`, `E/DoubleFusedGeomagneticAttitudeEstimator.kt`,
  `E/LeveledRelativeAttitudeEstimator.kt` take `accelerometerAveragingFilter` (and, for leveled-relative, `location`
  forwarding is partial: lines about 412-414) but never pass it to the processors. Defaults differ: `SensorDelay.GAME`
  versus `FASTEST`, accurate integrator `true`/`false`.
- **Pose layer coupled to the removed classes:** `processors/pose/BaseFusedLocalPoseProcessor.kt`,
  `BaseFusedECEFAbsolutePoseProcessor.kt` (hold a `BaseFusedGeomagneticAttitudeProcessor` and forward its settings),
  `BaseFusedRelativePoseProcessor.kt` (holds a `BaseLeveledRelativeAttitudeProcessor`), the `BaseDoubleFused*` classes,
  and `estimators/pose/{RelativePoseEstimator,LocalPoseEstimator,EcefAbsolutePoseEstimator}.kt`.
- **Sample app** (`app/src/main/java/com/irurueta/android/navigation/inertial`): `MainActivity.kt` and
  `AndroidManifest.xml` list one activity per estimator, among them
  `DoubleFusedGeomagneticAttitudeEstimatorActivity`, `AccurateRelativeGyroscopeAttitudeEstimatorActivity`,
  `AccurateLevelingEstimatorActivity`, `LeveledRelativeAttitudeEstimatorActivity`.
- **Simulation fixture** (`lib/src/test/java/com/irurueta/android/navigation/inertial/simulation`): `AttitudeRunner`
  (adapters `fusedGeomagnetic`, `doubleFusedGeomagnetic`, `relativeGyroscope`, `kalmanRelative`,
  `accelerometerFusedGeomagnetic`), `ScenarioSupport`, `Trajectories`, `Metrics`, `scenarios/AttitudeScenariosTest.kt`
  and `scenarios/KnownBugScenariosTest.kt` (two `@Ignore("fails until #14")` tests that #14 must un-ignore).
- Docs: `docs/modules/ROOT/pages/attitude-estimators.adoc`, `reference.adoc`, `pose-estimators.adoc`,
  `sample-app.adoc`, `simulation-tests.adoc`. Precedent plan: `.archive/implementation_plan_13.md`.
- UI: `.ui-quality.yml` has `accessibility: report`; the only UI change is deleting activities and list entries in
  `MainActivity.kt`, so no new components or screenshots are planned.

## Implementation steps

### Group 1 - Fix the surviving building blocks (Parallelizable: yes)

Tasks touch disjoint source files and disjoint test files.

- [x] Task 1. Gyroscope integrator: one class, right multiplication, selectable step _(android)_ — tests in RelativeGyroscopeAttitudeProcessorTest, RelativeGyroscopeAttitudeEstimatorTest, AttitudeScenariosTest, KnownBugScenariosTest (100% unit line coverage on the touched classes), no new Lint issues (Detekt/Spotless/ktlint not wired). Note: stepType exposed on RelativeGyroscopeAttitudeEstimator only, not on the shared base estimator (the Accurate* estimator also uses the base).
  - [x] Task 1.1. Write failing simulation tests first (`RelativeGyroscopeScenariosTest` or extend `AttitudeScenariosTest`):
    multi-axis hand-tremor at 50/200/500 Hz must stay within 1.2x the right-multiplied reference integrator
    (`ScenarioSupport.referenceGyroscopeIntegrator()`); remove `@Ignore` from
    `KnownBugScenariosTest.relativeGyroscope_handHeldTremorAt500Hz_tracksTruth`.
  - [x] Task 1.2. In `P/RelativeGyroscopeAttitudeProcessor.kt` / `BaseRelativeGyroscopeAttitudeProcessor.kt` compute
    `q_new = q ⊗ dq_body`; add `enum class StepType { EULER, RUNGE_KUTTA }` and a `stepType` property (default
    `RUNGE_KUTTA`); the Runge-Kutta branch initialises the previous rate with the current rate on the first sample.
  - [x] Task 1.3. Fold `AccurateRelativeGyroscopeAttitudeProcessor` logic into it; update `E/RelativeGyroscopeAttitudeEstimator.kt`
    and `BaseRelativeGyroscopeAttitudeEstimator.kt` to expose `stepType`; keep `reset()` clearing the previous rate.
  - [x] Task 1.4. Adapt `RelativeGyroscopeAttitudeProcessorTest` and `RelativeGyroscopeAttitudeEstimatorTest`; do not delete the
    `Accurate*` classes yet (Task 8).
- [x] Task 2. Gravity processor: degenerate cases, reset, time-constant low-pass, cost _(android)_ - tests in GravityProcessorTest, AccelerometerGravityProcessorTest, KalmanRelativeAttitudeProcessorTest (line coverage: BaseGravityProcessor 98.7%, GravityProcessor 100%, AccelerometerGravityProcessor 96.4%), no new Lint issues. Note: the time-constant low-pass applies only when the averaging filter is a LowPassAveragingFilter; Mean/Median filters are used as before.
  - [x] Task 2.1. Write failing tests first in `GravityProcessorTest` / `AccelerometerGravityProcessorTest`: zero or
    near-zero norm (free fall) yields no NaN and `process` returns `false`; `reset()` clears the low-pass state; the
    low-pass starts from the first sample, not from zero; output is rate independent for a fixed time constant at 50 and 500 Hz.
  - [x] Task 2.2. In `P/BaseGravityProcessor.kt` guard `adjustNorm()` against `gravityNorm < ε`; reset the filter in
    `reset()`; cache `expectedGravityNorm` per location; add `accelerationGate` (default 10 % of `g`, meaning samples with
    `| |a| - g | > gate` set an `isReliable` flag false); expose the gate flag for the complementary filter.
  - [x] Task 2.3. Make the low-pass a time-constant filter (`α = 1 - exp(-dt/τ)`, `τ` property, default 0.5 s) instead of a
    fixed averaging coefficient, initialised with the first measurement; keep the `AveragingFilter` constructor argument
    working (this is the "ignored setting" fix, used in Task 6).

### Group 2 - Geomagnetic measurement (Parallelizable: no - Task 3 builds on the gravity processor changed in Task 2)

- [x] Task 3. Geomagnetic attitude processor: cache declination, filter and gate the magnetometer _(android)_ - tests in GeomagneticAttitudeProcessorTest, GeomagneticAttitudeProcessorFilteringTest (new), GeomagneticScenariosTest (new scenario, `AttitudeRunner.geomagnetic` adapter); BaseGeomagneticAttitudeProcessor 100% line / 89% branch coverage, GeomagneticAttitudeProcessor and AccelerometerGeomagneticAttitudeProcessor 100%; no new Lint issues (Detekt/Spotless/ktlint not wired). Note: the legacy Fused/DoubleFused processors (deleted in Task 8, together with their magnetometerTimeConstant workaround) are gone. The expected-norm gate from the World Magnetic Model is only used when `useWorldMagneticModel` is true and a location exists; otherwise the running average is used.
  - [x] Task 3.1. Tests first in `GeomagneticAttitudeProcessorTest` plus a scenario: constant magnetic field at yaw 0/90/180
    gives absolute yaw within 2°; a magnetometer spike (norm outside the gate) does not move the output; processing
    1,000 samples with a fixed location/date evaluates the world magnetic model once.
  - [x] Task 3.2. In `P/BaseGeomagneticAttitudeProcessor.kt` (lines about 302-309) compute the declination once per
    `(location, date-bucket)` and cache it (invalidate when `location`, `useWorldMagneticModel` or `worldMagneticModel`
    change, or when the date moves more than a configurable interval, default 1 day); stop allocating a `Date` per sample.
  - [x] Task 3.3. Add a magnetometer low-pass with its own time constant `magnetometerTimeConstant` (default 0.2 s, separate
    from tilt) and a norm gate `magnetometerNormTolerance` (default 30 % of the field norm at the location, or of the
    running average when no location is known).
  - [x] Task 3.4. Guard the cross products against `|g × m|` near zero (magnetic field parallel to gravity).

### Group 3 - The complementary filter (Parallelizable: no - Task 5 uses the class Task 4 introduces and both edit `AttitudeRunner`)

- [x] Task 4. `ComplementaryAttitudeProcessor` (new) _(android)_ - ComplementaryAttitudeProcessor (96.7% line / 90% branch unit coverage incl. companion; 38/38 companion lines), tests in ComplementaryAttitudeProcessorTest, ComplementaryScenariosTest (new), AttitudeScenariosTest, KnownBugScenariosTest (@Ignore removed); no new Lint issues (Detekt/Spotless/ktlint not wired). Note: one class with four process(synced) overloads instead of a generic base; added start-up gain (time constants limited to elapsed time).
  - [x] Task 4.1. Create `P/ComplementaryAttitudeProcessor.kt` generic over accelerometer/gravity measurement like the
    existing bases. Public API: `mode: Mode { TILT_ONLY, TILT_AND_HEADING }`, `tiltTimeConstant` (default 1.0 s),
    `headingTimeConstant` (default 4.0 s), `stepType`, `accelerationGate`, `magnetometerNormTolerance`, `location`,
    `useWorldMagneticModel`, `worldMagneticModel`, `reset()`, `process(syncedMeasurement): Boolean`, `fusedAttitude`
    (body-to-NED, Hamilton), `OnProcessedListener`. Validate every setter (`> 0`).
  - [x] Task 4.2. Implement initialisation from the first accelerometer (+ magnetometer in heading mode) sample, then the
    prediction/tilt/heading steps described in the Task summary. Use preallocated work quaternions/vectors only; derive
    `dt` from timestamps in nanoseconds and clamp `dt` to a sane range (ignore `dt <= 0`, treat gaps over 0.5 s as a re-init).
  - [x] Task 4.3. Sketch for the tilt step:
    ```kotlin
    // g_pred: predicted gravity direction in body frame, a_meas: measured specific-force direction
    val axis = cross(g_pred, a_meas); val angle = atan2(norm(axis), dot(g_pred, a_meas))
    val corr = alpha(dt, tiltTimeConstant) * angle   // alpha = 1 - exp(-dt/τ)
    q = q ⊗ Quaternion(axis.normalized, corr)         // body-frame rotation: right multiplication
    ```
  - [x] Task 4.4. Add `ComplementaryAttitudeProcessorTest` (unit: validation, reset, gating, NaN safety, listener) and one
    simulation test per issue item: item 1 (yaw 90° and upright starts, 30° body-x turn, error < 2°), item 3 (phone
    upright, no Euler singularity), item 4 (disagreement between 63° and 99° is corrected, not ignored), item 6 (free
    fall and magnetometer spike), item 7 (`reset()` then re-converge).
  - [x] Task 4.5. Add `AttitudeRunner.complementary(mode, processor)` adapter and retarget
    `KnownBugScenariosTest.fusedAttitude_rotationFromYaw90Start_tracksTruth` to it; remove its `@Ignore`.
- [x] Task 5. Acceptance scenarios and tuning at 50/200/500 Hz _(android)_ - defaults unchanged (tilt 1.0 s, heading 4.0 s, gate 10% g, mag tolerance 30%); all scenarios below 2 deg (worst: tremor 50 Hz 0.18 deg); error table in ComplementaryAttitudeProcessor KDoc. Noise-at-rest test allows 10% slack vs the measurement-only reference (both at the bias random-walk floor).
  - [x] Task 5.1. In `scenarios/AttitudeScenariosTest.kt` run the complementary processor in both modes over every
    existing scenario (static flat/upright/yaw 90°, rotation about each axis from a non-identity start, tremor) at 50, 200
    and 500 Hz with one default tuning; assert final and maximum attitude error below 2°.
  - [x] Task 5.2. Add metrics tests: at-rest output noise (`Metrics.noiseAtRest`) no worse than a simulated rotation-vector
    reference built from the same stream, and step-rotation lag (time to reach 90 % of a 30° step) within 1.5x the reference.
  - [x] Task 5.3. Tune the default time constants and gates until all pass; record the final values and the evidence
    (error table per rate) in the KDoc and in the Antora page (Task 11). If 2° cannot be met for tremor at 50 Hz, do not
    relax the threshold silently: stop and report which scenario fails and why.

### Group 4 - Estimators (Parallelizable: no - one estimator class, one set of defaults shared with Group 3)

- [x] Task 6. `ComplementaryAttitudeEstimator` and ignored-settings fix _(android)_ - tests in ComplementaryAttitudeEstimatorTest (new), GeomagneticAttitudeEstimatorTest, LevelingEstimatorTest (unit line coverage: ComplementaryAttitudeEstimator 100%, GeomagneticAttitudeEstimator 100%, LevelingEstimator 100%, AccelerometerGeomagneticAttitudeProcessor 100%; full lib suite 8884/8884 pass), no new Lint issues (Detekt/Spotless/ktlint not wired). Note: ComplementaryAttitudeEstimator takes no accelerometerAveragingFilter or adjustGravityNorm because ComplementaryAttitudeProcessor has no such settings (the tilt time constant is the low-pass); GeomagneticAttitudeEstimator now forwards its filter via a new AccelerometerGeomagneticAttitudeProcessor constructor argument; LevelingEstimator already forwarded it through BaseLevelingEstimator; both default to SensorDelay.GAME.
  - [x] Task 6.1. Create `E/ComplementaryAttitudeEstimator.kt` (collector wiring modelled on `FusedGeomagneticAttitudeEstimator`):
    accelerometer or gravity (`useAccelerometer`), gyroscope, optional magnetometer depending on `mode`, `sensorDelay = GAME`,
    sensor types (uncalibrated by default, bias compensation as `uncalibrated - bias`), location, `OnAttitudeAvailableListener`.
  - [x] Task 6.2. Forward `accelerometerAveragingFilter`, `location`, `useWorldMagneticModel`, `worldMagneticModel`, all time
    constants and gates to the processor (items 13-14); no constructor argument may be stored and unused.
  - [x] Task 6.3. Update `GeomagneticAttitudeEstimator.kt` (line about 86) and `LevelingEstimator.kt` so
    `accelerometerAveragingFilter` reaches their gravity processor; unify the defaults documented in the Task summary (item 15).
  - [x] Task 6.4. Add `ComplementaryAttitudeEstimatorTest` (mocked collectors, start/stop, listener data, setting forwarding
    via reflection-free assertions on the processor) and tests proving each constructor argument changes behaviour.

### Group 5 - Pose layer rewiring (Parallelizable: no - the Local, ECEF and Relative pose estimators share `BaseRelativePoseProcessor` tests and one fixture)

- [x] Task 7. Rewire `Fused*` pose processors to `ComplementaryAttitudeProcessor` _(android)_ - tests in Fused/AccelerometerFused{Local,ECEFAbsolute,Relative}PoseProcessorTest and {Local,EcefAbsolute,Relative}PoseEstimatorTest (unit line coverage 100% on all 12 touched classes, branch 78-100%; full lib suite 8779/8779 pass), no new Lint issues (Detekt/Spotless/ktlint not wired). Notes: base classes are now non-generic and hold a ComplementaryAttitudeProcessor; the Accelerometer* Fused pose wrappers were kept (estimators still use them) so Task 8.3 must merge or remove them together with the estimators' accelerometer path; the double-fused option, adjustGravityNorm (Local/ECEF) and all removed interpolation/outlier/panic/useAccurate* members were dropped from the pose estimators; app activities no longer pass removed args; RelativePoseEstimator now forwards its location/adjustGravityNorm constructor args (previously stored but unused); relative gravity is derived from the fused attitude. PoseScenariosTest before/after: attitude max 0.0000 deg unchanged; translation 50/200/500 Hz position error max 0.3192/0.2186/0.2119 m -> 0.2166/0.2112/0.2109 m, static 0.3238/0.3277/0.3285 m -> 0.3291 m at all rates (sample counts 198/798/1998 -> 200/800/2000 and 248/998/2498 -> 250/1000/2500, first sample now accepted).
  - [x] Task 7.1. `BaseFusedLocalPoseProcessor` and `BaseFusedECEFAbsolutePoseProcessor`: hold a
    `ComplementaryAttitudeProcessor` in `TILT_AND_HEADING` mode; replace the forwarded `interpolationValue`,
    `useIndirectInterpolation`, `indirectInterpolationWeight`, `outlier*`, `panicCounterThreshold`,
    `useAccurateRelativeGyroscopeAttitudeProcessor`, `useAccurateLevelingProcessor` properties by `tiltTimeConstant`,
    `headingTimeConstant`, `stepType`, `accelerationGate`.
  - [x] Task 7.2. `BaseFusedRelativePoseProcessor`: use `TILT_ONLY` mode (replaces leveled-relative).
  - [x] Task 7.3. Update `RelativePoseEstimator`, `LocalPoseEstimator`, `EcefAbsolutePoseEstimator` and their tests; the existing
    `*PoseProcessorTest` single-step tests must still pass.
  - [x] Task 7.4. Run `PoseScenariosTest`; if a pose scenario changes result, record before/after in the PR (pose accuracy is #16's goal).

### Group 6 - Deletions and sample app (Parallelizable: no - deletes files that Group 5 and the app still reference until rewired)

- [x] Task 8. Delete removed variants with their tests _(android)_ - deleted 11 processors, 5 estimators, 9 pose processors with their unit and androidTest tests; Fused{Local,ECEFAbsolute,Relative}PoseProcessor now accept accelerometer-based synced measurements (second process overload) and the pose estimators use a single processor for both paths; AttitudeRunner adapters removed and scenario tests retargeted to the complementary adapter; unit line coverage 100% on all touched classes (branch 89-100%), full lib + app unit suites pass, no new Lint issues (Detekt/Spotless/ktlint not wired). Deviation: AccelerometerGeomagneticAttitudeProcessor was NOT deleted (listed in 8.1) because the surviving GeomagneticAttitudeEstimator needs it for useAccelerometer; its accelerometerAveragingFilter argument was kept and the dead useAccurateLevelingProcessor/useAccurateLevelingEstimation options were removed. Docs references to removed classes were fixed in place (full rewrite is Task 11).
  - [x] Task 8.1. Delete processors: `BaseFusedGeomagneticAttitudeProcessor`, `FusedGeomagneticAttitudeProcessor`,
    `AccelerometerFusedGeomagneticAttitudeProcessor`, `BaseLeveledRelativeAttitudeProcessor`, `LeveledRelativeAttitudeProcessor`,
    `AccelerometerLeveledRelativeAttitudeProcessor`, `BaseDoubleFusedGeomagneticAttitudeProcessor`,
    `DoubleFusedGeomagneticAttitudeProcessor`, `AccelerometerDoubleFusedGeomagneticAttitudeProcessor`,
    `AccurateRelativeGyroscopeAttitudeProcessor`, `AccurateLevelingProcessor`, `AccelerometerGeomagneticAttitudeProcessor`.
  - [x] Task 8.2. Delete estimators: `FusedGeomagneticAttitudeEstimator`, `DoubleFusedGeomagneticAttitudeEstimator`,
    `LeveledRelativeAttitudeEstimator`, `AccurateRelativeGyroscopeAttitudeEstimator`, `AccurateLevelingEstimator`.
  - [x] Task 8.3. Delete the `DoubleFused*` and `Accelerometer*` pose processors and tests; remove `AttitudeRunner` adapters that
    referenced deleted classes (`fusedGeomagnetic`, `doubleFusedGeomagnetic`, `accelerometerFusedGeomagnetic`).
  - [x] Task 8.4. Grep for leftovers (`grep -rn "DoubleFused\|LeveledRelative\|AccurateRelative\|AccurateLeveling\|FusedGeomagnetic"
    lib app docs`) and fix remaining references, including KDoc `@see` links and collector comments.
- [x] Task 9. Update the sample app _(android)_ - five activities and their layouts/manifest entries/strings/MainActivity buttons removed, ComplementaryAttitudeEstimatorActivity added (mode, accelerometer/gravity and WMM selectable via 5 buttons); dead useAccurate* extras removed from the pose activities; :app:compileDebugKotlin, androidTest compile and app unit tests pass.
  - [x] Task 9.1. Delete the five activities of deleted estimators, their manifest entries and `MainActivity` list items; add
    `ComplementaryAttitudeEstimatorActivity` (cube, mode selectable) replacing the Fused and Leveled ones.
  - [x] Task 9.2. Run `./gradlew :app:compileDebugKotlin` and the app unit tests.

### Group 7 - Documentation (Parallelizable: yes)

- [x] Task 10. KDoc for every changed or new public class _(android)_ - run `/iru-android-dokka` over the touched files;
  explain the filter, parameters and their effect, assumptions and limits, and cite Groves 5.2-5.6 and the complementary-filter
  references used (Mahony et al. 2008, Madgwick 2010). Note: ComplementaryAttitudeProcessor/Estimator already had full KDoc; added equations context and Groves/Mahony/Madgwick references to the estimator, BaseGravityProcessor, BaseGeomagneticAttitudeProcessor and the three BaseFused pose processors; `:lib:dokkaGenerate` passes with no warnings.
- [x] Task 11. Antora: new page `docs/modules/ROOT/pages/complementary-attitude.adoc` (equations in `stem:`, data flow diagram,
  parameter table, tuning evidence, the device validation procedure of Task 12), update `attitude-estimators.adoc`,
  `pose-estimators.adoc`, `sample-app.adoc`, `reference.adoc`, `nav.adoc`, `simulation-tests.adoc` and CHANGELOG (breaking
  removals). Run `/iru-update-docs` then `/iru-build-docs`.
- [x] Task 12. Document the device check _(untagged)_: write the manual procedure (record 60 s at rest and a step rotation with
  `SensorRecorderActivity`, replay through the processor, compare against the recorded rotation vector) in
  `complementary-attitude.adoc`; implement a recording-replay test in `scenarios/` that is skipped when no recording file is present.
  Note (Tasks 11-12): new complementary-attitude.adoc (equations, data flow, parameters, tuning evidence, device procedure); updated attitude-estimators, pose-estimators, sample-app, reference, nav, simulation-tests (stale tables/charts regenerated, chart script updated), SensorRecorderScreen and CHANGELOG (breaking removals); `iru-build-docs` build, Pagefind, nav and Mermaid checks pass. Task 12 added a `ROTATION_VECTOR` recorded sensor (reader, replay `SensorFrame.rotationVector`, app recorder) and `DeviceRecordingReplayTest` (skipped without a recording; a simulated-recording test exercises the logic).

### Group 8 - Final verification (Parallelizable: yes)

- [x] Task 13. Full gates _(android)_ - delegate each to the `iru-gate-runner` agent: `./gradlew :lib:compileDebugKotlin
  :app:compileDebugKotlin`, `./gradlew :lib:testDebugUnitTest` (whole suite), `./gradlew :lib:lintDebug`, license headers
  (`/iru-check-license`), coverage of new and changed classes at least 80 % (`/iru-android-coverage`), and secret scan
  (`/iru-check-security`). Confirm that no `@Ignore("fails until #14")` remains and that no public property of the new
  estimator is unused (grep each constructor parameter).
