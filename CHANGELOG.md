# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Map position at a past timestamp (issue #94): `LocalPoseProcessor.getMapPositionAt(timestampNs, result)` and
  `LocalPoseEstimator.getMapPositionAt(timestampNs, result)` fill a reusable `HistoricMapPosition` (`timestampNs`, `position`,
  `covariance` in the map frame, `covarianceSource` `NONE` or `CURRENT`, `hasCovariance`, `copyFrom`, `reset`) and return a
  `HistoricPositionStatus` (`AVAILABLE`, `TOO_OLD`, `IN_FUTURE`, `NOT_ALIGNED`, `NOT_AVAILABLE`). The query interpolates the
  history of the external measurements (`externalSettings`, `historyWindowSeconds`) and converts it with the current
  `mapAlignment`, to locate readings that arrive late; it allocates nothing and adds nothing to the sample path. The position is
  the current best estimate of that time, so later corrections change it, and the covariance is the current one of the
  position: storing the covariance of every history entry was implemented, measured in simulation and removed. Simulation only;
  documented in `external-measurements.adoc`.

- Range profiles for received power (issue #93): `RangeMeasurement.profile`, `RangeProfileSettings`,
  `PoseFilterSettings.rangeProfiles` and offset states per (`sourceId`, profile) (also in `RangeOffsetPrior`,
  `RangeOffsetEstimate` and `getRangeOffsetEstimate`). A power converted to a range by the caller can have its own noise
  inflation, gate and offset model; with the defaults nothing changes. A power measurement of the filter was implemented,
  measured in simulation and removed. Simulation only; documented in `external-measurements.adoc`. A profile can keep its
  rejections out of the re-initialisation score (`countsForReinitialisation`), `ExternalMeasurementResult.profile` reports
  the profile of a processed range, and a range without offset state now also updates the offsets it is correlated with.

- Fused location screen in the sample app (issue #63): Wi-Fi RTT ranging (`AndroidRttRangingSource`, `RttPermissions`), a
  weighted Gauss-Newton Wi-Fi only position (`WifiPositionSolver`), a floor plan file format (`FusedFloorPlanParser`), a
  `FusedLocationSession` that feeds ranges or fixes to `LocalPoseEstimator`, a Compose floor plan with 95 % ellipses, heading
  and fusion health, checkpoint scoring (`CheckpointErrors`) and a recorder that writes access points, ranges, fixes and
  `CHECKPOINT` lines (format 1). The screen lists the nearby access points that support Wi-Fi RTT (`NearbyAccessPointsPanel`,
  `WifiAccessPointScanner`) and explains why no position appears. Pedestrian dead reckoning is on by default on that screen. The test fixture reads and writes the `CHECKPOINT` line and has a replay harness
  (`WifiDeviceRecordingReplayTest`) with one entry per experiment. Documented in `wifi-fusion.adoc`; nothing is measured on a
  device (every figure is `not measured`) apart from a first trial at rest and a few trial walks on one phone, which are not an accuracy figure. `lib` production code
  does not change.
- Pedestrian dead reckoning for handheld walking in the 6DoF pipeline (issue #62, off by default): `LocalPoseProcessor` and
  `LocalPoseEstimator` accept a `PedestrianSettings` (immutable, with `toBuilder()` and `PedestrianSettings.Builder`) that
  enables, in the new package `processors.pose.pdr`, a `StepDetector` (band-passed specific force norm, adaptive peak
  threshold), an `ActivityClassifier` (`AT_REST`, `WALKING`, `HANDHELD_MOTION`, `UNKNOWN`), a `StepLengthModel`
  (`Δr = c0 + c1/τ + c2σf² + c3θ`, Groves 6.4) and an optional
  `PedestrianCalibrator` that estimates `c0` and the boresight angle (from the device heading to the walking direction) from the
  position fixes by linear regression. Each
  step is applied with the new `PoseErrorStateKalmanFilter.updateHorizontalVelocity` (along and across the walking direction,
  gain restricted to velocity and position, gated, with the dependence of the direction on the heading error) only while
  walking and not stationary. Read-only `stepCount`, `activityState`, `pedestrianUpdateCount`, `rejectedPedestrianUpdateCount`, and
  `stepLengthOffset`, `stepLengthOffsetVariance`, `boresightAngle` and `boresightStandardDeviation` to keep a calibration. Measured in simulation only (walking scenario,
  seeds 1 to 10, 50, 200 and 500 Hz, true attitude): the step count error of the detector is 0 (the
  processor counts 94 of 100, the first ones recognise the gait), the drift without fixes is 2.4 % of the
  distance with `c0` estimated in a walk of 60 s, 1.9 % in one of 5 minutes and 2.84 to 2.87 % with the default `c0` (3.13 / 1.81 /
  1.84 % without PDR at 50 / 200 / 500 Hz) and the fused RMS with fixes of 4 m every 3 s is 2.29 to 2.37 m with `c0` estimated online or the
  default, against 5.0 m without PDR; a boresight of 35 degrees is estimated with 11.9 degrees of error after 59 s (reported 12.0) and
  the fused RMS is 4.3 m against 4.8 m ignoring it; handheld non-walking motion gives no steps. Known limit, recorded as an
  `@Ignore`d test: with the Kalman attitude and no fixes the drift is 81.89 % at 50 Hz (4.22 and 5.14 % at 200 and 500 Hz). A
  position increment per step was about 30 % better with fixes but worse without them and was removed, as was a constant-heading
  constraint that did not help. Not measured on a device (the replay of a 20 m line and a loop is skipped without recordings).
  See `docs/modules/ROOT/pages/pedestrian-dead-reckoning.adoc`.
- Range updates to located access points in the aided 6DoF pipeline (issue #60): the built-in updater of
  `LocalPoseProcessor` can apply Wi-Fi RTT (or any) ranges to points of known map position as scalar updates of the pose
  error-state filter (`PoseErrorStateKalmanFilter.updateRange`, `H = (0 0 -uᵀ 0 0)` with `δp = p̂ − p`, `R = σ² + uᵀ Σ_ap u`,
  Joseph form, no matrix inversion and no allocation; `rangeInnovationStatistic` for the gate; `FilterAugmentation.updateRange`
  keeps the distance clones consistent). `PoseFilterSettings` gets `rangeUpdateMode` (`FIXES` by default, `RANGES`, `BOTH`),
  `rangeGateConfidence` (0.999), `rangeGateAction` (`REJECT`), `positiveRangeInnovationInflation` (3), `rangeNoiseInflation` (2.5),
  `minRangeDistanceMeters` (0.05), and the optional per-access-point range offset states (`maxRangeOffsetSlots` 8,
  `rangeOffsetModel` `NONE` by default, `RANDOM_CONSTANT` or `GAUSS_MARKOV`, `rangeOffsetInitialSd` 3 m,
  `rangeOffsetProcessNoise` 0.01 m²/s, `rangeOffsetTimeConstantSeconds` 300 s; `RangeOffsetStates` keeps them with the
  cross covariance of the 15 states, recycles slots by `sourceId`). `RangeMeasurement` gets optional quality fields
  (`setQuality`), and `RangeOffsetPrior` / `RangeOffsetEstimate` are the data models to give an offset calibration and to read
  the estimate (`LocalPoseProcessor` and `LocalPoseEstimator`: `setRangeOffsetPrior`, `getRangeOffsetEstimate`,
  `rejectedRangeCount`, `inflatedRangeCount`, `ignoredRangeCount`). Ranges are applied only while the heading aiding is
  `ALIGNED`; a range applied by the caller's updater is not gated. There is no dependency on `irurueta-navigation-indoor`:
  the docs show the adapter for `RadioSourceLocated`.
  Two mechanisms keep the gate from dropping good ranges for good (a lock-out): `rangeAccelerationNoisePsd` (0.4 m²/s³) adds
  process noise to the velocity while ranges are used and the device moves, for the acceleration an attitude filter takes as
  tilt, and `rangeReinitialisationCount` (4; 0 disables) makes the covariance of the horizontal position and velocity and of the
  tilt large again after a run of dropped ranges of at least two access points (counter `rangeReinitialisationCount` of
  `LocalPoseProcessor` and `LocalPoseEstimator`).
  Measured in simulation only (walking scenario, `RangeScenariosTest`, seeds 1 to 10, true attitude and known map alignment
  unless stated, horizontal RMS): with 3, 5 and 8 access points ranges give 1.056, 0.684 and 0.600 m against 1.894, 1.279 and
  1.105 m fused with the fixes of the same ranges, and with drawn offsets of 0.5 to 2 m 1.492, 1.064 and 0.980 m against 34.5, 2.88
  and 12.2 m; with the Kalman attitude 1.340, 0.707 and 0.714 m at 50, 200 and 500 Hz (20.1, 1.740 and 4.129 m with the fixes) and
  with the complementary one 0.92 m; with only one or two access points visible for 20 s the largest error is 3.9 and 2.7 m
  (11.2 m with the inertial sensors alone); after a start 15 m away the RMS is 2.6 to 2.9 m; 1.5 m of offset on one access point is
  estimated with 0.22 m rms after 60 s, within 0.3 m in 9 of 10 runs. Known limits, recorded as 3 `@Ignore`d tests of
  `RangeScenariosTest`: the NEES of ranges is conservative (below the lower bound), the offset estimate is not within 0.3 m in
  every run, and with one access point visible and the true attitude the error is not half of the one of the fixes (the price of
  the added noise; 1.8 m without it). With a single access point visible a lock-out is not re-initialised, the offset of an
  access point is unobservable at rest with one access point, and the distance clones keep no correlation with the offsets. The
  defaults were chosen by sweeps and are not measured on a device.
- Floor (constant height) constraint in the aided 6DoF pipeline (issue #61, off by default): with
  `PoseFilterSettings.floorConstraintEnabled` the built-in logic of `LocalPoseProcessor` applies, on the samples where the device
  is not stationary, a scalar vertical position update towards a reference height (Groves 15.4.2, 15.2.2) and optionally a zero
  vertical velocity update (15.4.3). `PoseErrorStateKalmanFilter` gets `updateVerticalPosition`, `updateVerticalVelocity` and
  `verticalPositionInnovationStatistic` (Joseph form, no allocation); their gain is restricted to the down position and the down
  velocity (the other states are consider states). `PoseFilterSettings` gets `floorHeightNoiseStandardDeviation` (0.2 m),
  `floorVerticalVelocityUpdateEnabled` (`false`), `floorVerticalVelocityNoiseStandardDeviation` (0.05 m/s),
  `floorGateConfidence` (0.99), `floorChangeVelocityThresholdMetersPerSecond` (0.3), `floorChangeHeightThresholdMeters` (0.5),
  `floorChangeWindowSeconds` (2) and `floorChangeSettleSeconds` (1). `LocalPoseProcessor` and `LocalPoseEstimator` get
  `setFloorReferenceHeight` (height above the map floor, `d_ref = mapAlignment.height - h`; without it the height of the first
  sample), `notifyFloorChange`, `getFloorReferenceHeight`, `floorConstraintState` (new `FloorConstraintState`: `INACTIVE`,
  `ACTIVE`, `SUSPENDED`), `floorUpdateCount`, `rejectedFloorUpdateCount` and `suspendedSeconds`. A floor change is detected from
  the low-pass filtered vertical velocity or the departure of the height, or reported by the caller. The test fixture gets
  `WalkSegment.Climb` in `WalkingTrajectory`, `PressureSimulator` and `FloorConstraintScenariosTest`; documented in the
  "Floor constraint" section of the filter page.
  Measured in simulation only (`WalkingWifiScenario.standard`, seeds 1 to 10, 50, 200 and 500 Hz, true attitude): the vertical RMS of
  a flat walk goes from 2.66 to 0.018 m inertial only (1.28 to 0.018 m with fixes, 2.34 to 0.022 m with ranges); the horizontal RMS
  is unchanged inertial only (3.998, 3.912, 3.906 m off; 3.999, 3.912, 3.907 m on) and with fixes (5.02 to 5.00 m), but 16 to 29%
  worse with ranges (1.06 to 1.37 m). The unrestricted gain made the flat horizontal RMS 4 to 4.6 times worse, hence the restriction.
  The detector watches the vertical motion integrated without the corrections of the constraint, and gives them back when it
  suspends (`PoseErrorStateKalmanFilter.reinitialiseVertical`). Stairs of 3 m: 9.1 m of error without the constraint, at most 0.22 m
  with automatic suspension (0.39 m with fixes); a 1 m ramp leaves at most 0.23 m; a lift 3.1 m, or 0.024 m when the caller reports
  the new height. The defaults have the best score in a sweep of 100 cells. Known limits, recorded as 5 `@Ignore`d tests of
  `FloorConstraintScenariosTest`: the horizontal error with ranges, the height NEES (1.18 to 1.22 with the true attitude against a
  bound of 1.18, up to 4.69 with the Kalman one), the vertical RMS with ranges and the Kalman attitude at 50 Hz (0.57 m, the
  attitude diverges), and the lift without a reported height.
  A test-only barometer detector (`PressureSimulator`, 5 Hz) detects stairs after 1.0 s, a lift after 1.1 s and a ramp after 2.8 s, but
  a drift of 5 hPa/h and a 0.1 hPa door step cause false suspensions; no barometer input was added to the library and the decision is
  pending a follow-up issue. Not measured on a device.
- Robust absolute position updates in the aided 6DoF pipeline (issue #59): the built-in updater of `LocalPoseProcessor`
  gates each position fix with the normalised innovation squared `d² = δzᵀ (P + R)⁻¹ δz` against the chi-square threshold
  of `ConfidenceFactor.joint`, skips fixes closer than `minPositionFixIntervalSeconds` to the last applied one of the same source (before or after it),
  inflates `R` by `positionFixNoiseInflation`, rejects or inflates (`PositionFixGateAction`) the fixes outside the gate
  and re-initialises the position after `positionFixReinitialisationCount` consecutive rejections, widening the velocity
  variance by the growth of the innovation during the run of rejections. `PoseFilterSettings`
  gets `positionFixGateConfidence` (0.99), `positionFixGateAction` (`REJECT`), `positionFixReinitialisationCount` (5; 0
  disables), `positionFixNoiseInflation` (1.5) and `minPositionFixIntervalSeconds` (2.5 s);
  `PoseErrorStateKalmanFilter` gets `positionInnovationStatistic` and `reinitialisePosition`; `LocalPoseProcessor` and
  `LocalPoseEstimator` get `rejectedFixCount`, `inflatedFixCount`, `skippedFixCount` and `reinitialisationCount`. The gate
  applies only to the built-in updater: a fix applied by the `externalMeasurementUpdater` of the caller, and fixes while
  the aiding is `UNALIGNED`, are not gated. The simulation fixture gets fix corruptions (`FixCorruptions`: outlier,
  burst, non-line-of-sight bias, latency).
  Measured in simulation only (walking scenario, fixes of 4 m): the horizontal RMS of the fixes alone against the fused
  one is 5.812 against about 5.28 m every 1 s, 5.745 against about 5.0 m every 3 s and 6.021 against about 7.2 m every 5 s
  (worse); the NEES is 1.05 to 1.26, below the 95% bounds (conservative); with an extra latency of 0, 0.5 and 1.0 s the
  fused RMS is 4.66, 5.0 and 5.75 m. The defaults of the inflation and the interval come from a sweep over a persistent
  non-line-of-sight bias. Known limits, recorded as 13 `@Ignore`d tests (11 in `PositionFixScenariosTest`, 1 in
  `LocalPoseProcessorPositionFixInteractionTest`, 1 in `HeadingAidingScenariosTest`): a 20 m outlier is only about 2 sigma against the innovation covariance
  and is rejected in 1 of 10 runs (the acceptance criterion is not met), a burst of 5 outliers at 20 m does not
  re-initialise, a start 30 m away is not recovered reliably with the default count of 5 (a count of 2 works; a far fix
  passes the widened gate before the count is reached and corrupts velocity, tilt and biases, of which the
  re-initialisation only recovers the velocity: 2 to 32 m at the end from 30 m, 7 to 189 m from 80 m), the heading aiding
  scenarios of #58 with the default gate keep their figures with the true attitude but are worse with the Kalman attitude
  (18.2 to 33.9 degrees at 60 s against 19.0 to 29.0), and the fused error at the stop of a walk is worse than
  without fixes (0.45 to 3.1 m against 0.08 to 0.93 m). Not measured on a device. The range update (#60) and the floor
  constraint (#61) remain.
- Map-frame alignment and an observable heading for the aided 6DoF pipeline (issue #58): `LocalPoseEstimator` and
  `LocalPoseProcessor` get an optional `headingAidingSettings: HeadingAidingSettings?` (off by default; it needs
  `externalSettings` and the filter), `headingAidingState` (`UNALIGNED`, `ALIGNED`, `LOST`), the map yaw standard
  deviation (`getMapYawStandardDeviation()` / `mapYawStandardDeviation`) and the accumulated heading correction
  (`getHeadingCorrection()` / `headingCorrectionRad`). A closed-form weighted rigid fit between the position fixes and
  the inertial track (`MapYawInitializer`, internal) writes `mapAlignment` once, for any start yaw, when the walked
  distance and the predicted yaw standard deviation allow it; from then on a built-in updater applies each position
  fix as a position update of the filter that also corrects the heading, through the accumulated attitude correction
  (the attitude source is not changed). `PoseErrorStateKalmanFilter` gets `updatePosition` (2 or 3 components, full `R`,
  optional heading gain) and `addAlignmentUncertainty`; `FilterAugmentation` an update with a full `R`;
  `MapGeoReference` gets `trueNorthAlignment`; `LocalPoseProcessor` gets `isGeoReferenced`. With a geo-referenced map,
  `getNedFrame` and `getEcefFrame` are valid without the magnetometer once aligned. Zero-velocity updates still apply
  no heading gain.
  Measured in simulation only (walking scenario, fixes of 4 m every 3 s): the yaw information bound is 9.77° at 30 s
  and 7.50° at 60 s; with the true attitude the yaw error is 19.4 to 19.8° rms at 30 s and 15.5 to 15.9° at 60 s,
  covered by the reported standard deviation, for any start yaw; with the Kalman attitude 27.4 to 35.8° and 19.0 to
  29.0°, not covered; with the complementary attitude it does not converge. The "within 5° after 30 s" of the issue is
  not met. Known limits, recorded in the docs and, where the library should behave otherwise, as 6 `@Ignore`d tests: the coarse initialisation fails its decision rule (below 45°
  at alignment in 0.925 of the runs, 0.95 required), a test-only bank of 12 yaw hypotheses is worse or no better (no
  production bank was added), `estimateHeadingDrift` does not help (default `false`), the heading correction moves by
  up to 2.45e-4 rad during a stop (second-order twist of the tilt corrections), the position update has no gating
  (#59), and the fixes change a distance in progress between marks (8.7 cm in 44.7 m with fixes of 0.5 m and ideal
  sensors). After a filter fault the uncertainty of the alignment is added again to the restored covariance. The
  timeout of the aiding counts from the newest fix applied, by the built-in updater or by the one of the caller, and a
  fix whose covariance is not valid once rotated is not applied. The
  geo-referenced frames with a map whose x axis is not along true north are covered by one unit test only.
  The "Pose estimators" page explains it.
- External measurements in the 6DoF pipeline (issue #57): `LocalPoseEstimator` and `LocalPoseProcessor` get an optional
  `externalSettings: ExternalMeasurementSettings?` (off by default), `submitPositionFix` and `submitRange` (any thread,
  without the estimator lock), `mapFrame`, `mapAlignment`, `externalMeasurementListener`, `externalMeasurementUpdater`,
  `getMapPosition`, `getMapVelocity`, `getMapHeading`, counters, and `PositionFrame.MAP`. New package
  `processors.external` (`MapFrame`, `MapAlignment`, `MapGeoReference`, measurements, `MeasurementQueue`, `StateHistory`).
  Covariances of the measurements are `Matrix` instances of `irurueta-algebra` (3x3, or the 2x2 horizontal matrix of a
  two-dimensional estimator), copied into preallocated storage; no array form is offered.
  Each measurement is compared with the state interpolated at its own timestamp: with a latency of 0.5 s the mean fix
  innovation is -0.004 to -0.021 m against -0.616 to -0.633 m for the current state, in simulation. The Kalman updates
  are not included (#59, #60, #61). Known limit: below 500 Hz the history window is bounded by the ring capacity, not by
  the timestamp. The "External measurements" page explains it.

### Changed

- `irurueta-algebra` 1.8.0-SNAPSHOT is now a direct `api` dependency (it arrived transitively as 1.4.1). Release 1.7.0
  cannot be used in an Android application: it ships a `com.irurueta.statistics.package-info` class that
  `irurueta-statistics` also ships, so the duplicate class check of the build fails. The snapshot brings
  `irurueta-statistics` 1.5.0-SNAPSHOT, and both are resolved from the snapshot repository of Maven Central
  (`settings.gradle.kts`, which replaces the retired `oss.sonatype.org` one). A release of this library needs a release of
  `irurueta-algebra` first: the release workflow (`main.yml`) now fails when the version catalog has a `-SNAPSHOT` version.
- The covariance of external measurements is validated with `Utils.isValidCovariance` of `irurueta-algebra` instead of a
  local check (issue #78). This applies to `PositionFixMeasurement.isValid()`, `RangeMeasurement.isValid()`, the submission
  of measurements, the built-in position fix updater and `PoseErrorStateKalmanFilter.updatePosition` /
  `reinitialisePosition`. The rules of a 3x3 matrix and of a strictly positive diagonal for position fixes are unchanged.
  Symmetry and definiteness are now relative to the variances of each pair of components instead of the largest variance, so
  the following, accepted before, are rejected (nothing rejected before was found to be accepted now):
  - an asymmetry that is small against the largest variance but large against the variances of its own pair;
  - any non-zero correlation of a component with zero variance;
  - an indefinite matrix that one large variance hid;
  - an indefinite matrix with huge or tiny elements (for example 1e200 or 1e-200), whose products overflowed or underflowed;
  - other matrices close to the threshold, because 3x3 definiteness is now judged on the correlation matrix.

  The covariance of a fix is checked again once rotated to the local NED frame. The rounding residue of the rotation is
  removed first (pairs made equal, and the row and column of a variance of at most 1e-12 times the largest one set to zero),
  so a singular fix covariance whose null direction the map yaw aligns with north or east is still applied. `updatePosition`
  and `reinitialisePosition` throw `IllegalArgumentException` for a matrix of a caller that has such a residue, and a range
  whose point covariance has one is rejected at submission. The temporary storage of the check is one array per thread, so
  `isValid()` of both measurements still only reads the instance and can be called from any thread.
- Heading aiding with the attitude sources (issue #81): `LocalPoseEstimator` throws `IllegalArgumentException` at construction
  when `headingAidingSettings` without `alignmentKnown` is given with `AttitudeSource.COMPLEMENTARY` (the map yaw does not converge, 131 to 157 degrees rms
  in simulation). With the Kalman source the tilt pause and shorter initialisation windows were measured and do not fix the
  biased yaw (27 to 36 degrees at 30 s), so its two scenario tests stay `@Ignore`d with the new figures.
- Heading aiding with the Kalman attitude source and pedestrian dead reckoning (issue #81, tests and documentation only):
  with `PedestrianSettings` (issue #62) the yaw error in simulation goes from 27 to 36 degrees rms at 30 s and 19 to 29 at
  60 s to 13.4 to 16.5 and 14.1 to 16.1 degrees, the same as with the true attitude, covered by the reported sigma and below
  3 times the information bound, also with the default gate of the position fixes (new asserting scenario tests). Three
  limits are `@Ignore`d tests: single seeds reach 31 to 38 degrees at 60 s, the error is not smaller at 60 s than at 30 s,
  and at 50 Hz the position at 60 s is worse with the step model (47.4 m against 34.6 m).
- Build tooling: Gradle wrapper 9.9.4 (from 9.9.3) and dokka 2.3.1 (from 2.3.0), which clears the two remaining
  Android Lint version notices.

### Fixed

- Kalman attitude filter: the magnetometer correction got stronger as the sample rate rose (issue #65). Its measurement
  covariance is now scaled with the interval between magnetometer measurements (reference 50 Hz), like the accelerometer one.
  `magnetometerNoiseStandardDeviation` is now the noise of one sample at 50 Hz, and
  `SensorNoiseProfile.toKalmanNoiseParameters()` derives it from the magnetometer PSD. Above 50 Hz a heading error is
  corrected more slowly than before. Simulation only, not measured on a device.
- `MapGeoReference.trueNorthYawRad` (issue #57) returned `-northAngleRad`; the yaw of true north with the equations of
  `MapFrame` is `+northAngleRad`, the bearing of the map x axis. With a map whose x axis is not along true north the
  geo-referenced NED and ECEF frames and `HeadingAidingSettings.useMagneticHeading` were mirrored. Both values agree for
  `northAngleRad = 0`.

## [1.1.0] - 2026-12-10

First published version, so this section accumulates every change since the start of the project, in the
order it was made. Some entries describe classes that a later entry of the same section removed; they are kept as
history and marked "removed in #N". The "Migration" page of the documentation site (`docs/modules/ROOT/pages/migration.adoc`)
lists every removed class with its replacement.

### Added

- Distance and path length between two points (issue #53): `LocalPoseEstimator` and `LocalPoseProcessor` get an optional
  `distanceSettings: DistanceSettings?` (off by default), `markDistanceStart()`, `markDistanceEnd()`, `clearDistance()`,
  `getDistance(DistanceEstimate)` and an `OnDistanceAvailableListener`. The estimate has the straight-line distance and the
  path length, in 3D and horizontal, with variance, standard deviation, margin for a confidence
  level (`getConfidenceMargin`) and a resolved flag. The variances come from
  augmenting the pose error-state filter with clones of the position at the marks (stochastic cloning) and a path-length
  state, which is 3 to 4 times tighter than two independent position variances with the same coverage in simulation.
  `ConfidenceFactor` gets `perAxisConfidence` and `jointConfidence` (factor to confidence).
  New package `processors.distance` (`DistanceSettings`, `DistanceEstimate`, `DistanceKind`, `DistanceMath`); the sample
  app gets a *Measure* region on the pose screen; `DistanceScenariosTest` and `DistanceCostBenchmarkTest` document the
  consistency and the cost (4 to 24% of a processor step when on, none when off); the "Distance and path length" page
  explains it. The default `minimumSpeed` is 0.01 m/s. Not measured on a device; the complementary attitude source is a
  known limit, and so is the Kalman source on curved paths unless the new `LocalPoseEstimator.maxTiltCorrectionPauseSeconds`
  (off by default) makes it ignore the accelerometer while moving
  (`KalmanAbsoluteAttitudeProcessor.isAccelerometerCorrectionEnabled`).
- Covariances and error margins (issue #51): `AttitudeCovariance`, `PositionCovariance`, `ConfidenceFactor` and
  `CovarianceTransforms` (package `processors.uncertainty`); `KalmanAbsoluteAttitudeEstimator` gets
  `errorMarginConfidence`, `getAttitudeCovariance`, `getEulerAnglesErrorMargins` and `getRotationVectorErrorMargins`;
  `LocalPoseEstimator` gets `estimatePositionCovariance`, `estimateAttitudeCovariance`, `errorMarginConfidence`, position
  covariance and margins in local NED, pose, ECEF and geodetic frames, the attitude covariance of the Kalman source,
  `headingAccuracy` and an optional `uncertaintyListener`; the sample app shows the margins and the horizontal ellipse;
  `UncertaintyScenariosTest` and the "Uncertainty of attitude and position" page document the measured consistency (the
  Kalman heading covariance is over-confident by about 50 times in simulation). Nothing is measured on a device.
- `useMagnetometer` option of `LocalPoseEstimator` (issue #50): a pose estimator that never requests the magnetometer
  (game rotation vector, complementary `TILT_ONLY`, Kalman without magnetometer), a *Use magnetometer* switch on the
  pose and attitude screens of the sample app, simulation scenarios of the heading drift (about 5 degrees in 60 s) and of
  a magnetic disturbance, and a device experiment slot (not measured). Simulated translations have the same position
  error with and without the magnetometer.
- Documentation (issue #21): an explanation page for every algorithm that remains ("Conventions", "Leveling and
  geomagnetic attitude", "Gyroscope integration", "Noise estimation", "Static interval detection", "Calibrators" and
  "Pose mechanisation", besides the existing complementary, Kalman, pose filter and stationarity pages), each with
  equations, a data-flow diagram, a parameter table with defaults, assumptions and limits, and references; a
  "Measured performance and limits" page that gathers the simulation figures and states what is not measured on a
  device; a "Migration" page with the removed classes and their replacements; complete KDoc for every public
  class, property and method of the library, linked to its page; and Dokka descriptions for every package
  (`lib/module.md`). No behaviour changes.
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
- Zero-velocity update support in the pose estimator and processor (its first form, the `Zupt*` processors, was
  _removed in #17_; see the issue #17 entries below for its current form), backed by new per-sensor measurement
  interfaces (`WithAccelerometerSensorMeasurement`, `WithAttitudeSensorMeasurement`, `WithGravitySensorMeasurement`,
  `WithGyroscopeSensorMeasurement`, `WithMagnetometerSensorMeasurement`) implemented by the synced sensor measurements.
- Pose estimators `EcefAbsolutePoseEstimator`, `LocalPoseEstimator` and `RelativePoseEstimator`, with their family of
  attitude-, accelerometer-fused and double-fused pose processors for ECEF absolute, local and relative poses.
  _Removed in #16, except `LocalPoseEstimator`, which was rebuilt on `LocalPoseProcessor` (see the issue #16 entries)._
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
  launcher button is labelled "Kalman attitude". _Removed in #20: `AttitudeActivity` replaces it._
- Antora documentation site under `docs/`.
- `toRawTriad()` on the accelerometer, gyroscope and magnetometer sensor measurements (and `convertRaw` on their triad
  converters) to get the reading without bias compensation. Calibration measurement generators and interval detectors use it.
- Gitflow GitHub Actions workflows: `develop` (build and tests), `main` release, `sync` and `security` scans, plus
  Dependabot configuration.
- `LocalPoseProcessor` (issue #16): the single 6DoF pose processor. It is a pure strapdown mechanisation in a local
  tangent plane (`a_n = C_b^n f_b + [0, 0, g]`, trapezoidal integration of acceleration and velocity) with the attitude
  injected per sample: `process(attitude, accelerometerMeasurement, timestamp)`. It publishes the pose relative
  to the start in a gravity-aligned start frame (`poseTransformation`, ENU-style axes), the velocity (`getVelocity`), the
  displacement in local NED (`getNedDisplacement`) and, when an initial location is given, the absolute `getNedFrame` and
  `getEcefFrame` (`false` otherwise), meant for fusion with external position sources. Gravity is the WGS84 value at the
  initial location or the standard gravity 9.80665 m/s². See the "Pose estimators" documentation page.
- `LocalPoseEstimator.AttitudeSource` (`ROTATION_VECTOR`, `COMPLEMENTARY`, `KALMAN`) to choose the attitude that
  `LocalPoseEstimator` integrates the accelerometer with, and `getVelocity`, `getNedFrame`, `getEcefFrame` and
  `timeIntervalSeconds` on the estimator.
- Simulation fixture: `Trajectories.translationWithRotation` and a start attitude on
  `Trajectories.slowTranslationAndReturn`; `PoseScenariosTest` now asserts position and velocity against the truth (below
  1 cm in 10 s with the true attitude, at 50, 200 and 500 Hz and from five start attitudes) and a restart after drift,
  with the complementary and the Kalman attitude sources included.
- `LocalPoseEstimator` guards sample processing, the reset done by `start()` and its getters (`getVelocity`,
  `getNedFrame`, `getEcefFrame`, `timeIntervalSeconds`) with one lock, so the getters can be called from any thread.
- `LocalPoseEstimator.useWorldMagneticModel` defaults to `true` and applies to every attitude source, so with an initial
  location the absolute NED and ECEF frames refer to true north: the rotation vector attitude is rotated by the magnetic
  declination of the World Magnetic Model at the initial location.
- `LocalPoseProcessor` ignores a sample whose attitude or specific force is not finite (or whose attitude has zero norm)
  instead of turning its state into NaN and copies `initialVelocity` at construction.
- Sample app: the pose screen (`LocalPoseEstimatorActivity`) has an attitude-source selector, shows latitude, longitude
  and height when a location is available and works without the location permission.

- 6DoF drift bounding (issue #17): `PoseErrorStateKalmanFilter`, a 15-state closed-loop error-state Kalman filter
  (attitude, velocity and position errors, accelerometer and gyroscope biases; Groves eq. 14.72, 14.73 and 14.82) with
  zero-velocity (eq. 15.31, 15.33) and zero position-displacement (eq. 15.26, 15.30) updates in Joseph form, and
  `PoseFilterSettings`, its tuning (noise power spectral densities, initial standard deviations, zero-update noise),
  with factories from the noise estimators (`fromNoiseEstimators`, `fromAccelerometerNoiseEstimator`,
  `fromGyroscopeNoiseEstimator`, `fromNoiseStandardDeviations`, `noisePsd`). The zero position-displacement update is
  off by default (`zeroPositionDisplacementUpdateEnabled`). The filter is local to this library and is to be replaced
  by the one of `irurueta-navigation-inertial` (issue #35). See the "Pose error-state Kalman filter" documentation page.
- `StationarityDetector` and `StationarityDetectorSettings` (issue #17): one detector of rest over a moving time window
  (0.5 s) with four tests (specific force magnitude, accelerometer variance, gyroscope mean and gyroscope variance),
  thresholds derived from the sensor noise, hysteresis, a dwell time and a confidence between 0 and 1. The gyroscope
  mean test rejects a steady rotation, `gyroscopeBiasTolerance` (0.02 rad/s) allows for an uncompensated gyroscope bias
  and `gyroscopeTremorTolerance` (0.1 rad/s) for the tremor of a hand. Factories `fromEstimators` and `fromNoise` take
  measured noise. See the "Stationarity detection and zero updates" documentation page.
- `LocalPoseProcessor` (issue #17): optional `filterSettings` and `stationarityDetectorSettings` constructor parameters,
  a `process(attitude, accelerometerMeasurement, gyroscopeMeasurement, timestamp)` overload, and `isFilterEnabled`,
  `isStationary`, `stationarityConfidence`, `positionStandardDeviation`, `velocityStandardDeviation`,
  `getPositionStandardDeviations`, `getVelocityStandardDeviations`, `getAccelerometerBias` and `getGyroscopeBias`.
  With filter settings it subtracts the estimated accelerometer bias, propagates the filter on every sample and, while
  the device is detected at rest, applies zero-velocity updates and feeds the corrections back into velocity,
  position, attitude and biases. Without them (the default) it is the pure mechanisation of issue #16.
- `LocalPoseEstimator` (issue #17): `poseFilterSettings` and `stationarityDetectorSettings` constructor parameters and
  the same read-only outputs as the processor, guarded by the estimator lock.
- 6DoF drift in simulation with consumer-grade sensor errors and default settings (issue #17; no device figure exists
  yet): a phone at rest for 60 s drifts at most 1.1 cm with every attitude source at 50, 200 and 500 Hz (51 to 2499 m
  without the filter); after a 0.5 m move and stop the position settles within 1.9 mm and the error at 30 s is 0.3 to
  3.3 cm, except with the complementary attitude source (0.27 to 0.30 m, recorded as an `@Ignore`d test).
- Pose filter (issue #17): the heading error is a consider state that the zero updates never correct, and the estimated
  attitude drift about the vertical is not removed, so the published heading is the one of the attitude source. With a
  free gain it drifted by up to 28° per minute at rest. `PoseErrorStateKalmanFilter.HEADING_INDEX`.
- `StationarityDetectorSettings.DEFAULT_GRAVITY_TOLERANCE` is 0.5 m/s² so that a device with an accelerometer bias of a
  few tenths of m/s² along gravity is still detected at rest.
- `LocalPoseProcessor.filterFaultCount` and `LocalPoseEstimator.filterFaultCount`: a zero update refused by the filter
  (covariance no longer positive definite) restarts the covariance and is counted, instead of throwing into the thread
  that delivers the sensor samples.
- `PoseFilterSettings.zeroUpdateReferenceInterval` and `zeroUpdateNoiseScale` (issue #17): the noise of the zero
  updates is scaled with the sample interval (`R = σ² τ_ref / τ`), so the correction per second does not depend on the
  sensor rate.
- `PoseErrorStateKalmanFilter.predict` rejects a quaternion with a zero or non-finite norm, and a sample without
  gyroscope during a rest keeps the detected rest while the detector saw a sample within its window.
- Simulation fixture (issue #17): `Trajectories.moveAndStop`, `PoseDriftScenariosTest` (drift with and without the
  filter, per rate and attitude source) and pose replays in `DeviceRecordingReplayTest` for the device recordings
  `recordings/device_pose_rest.csv` and `recordings/device_pose_move_and_stop.csv` (or `POSE_REST_RECORDING` and
  `POSE_MOVE_AND_STOP_RECORDING`), skipped while no recording exists.
- Sample app: the pose screen shows whether the device is detected at rest and the position standard deviation
  estimated by the filter.
- Sample app (issue #20): the pose screen (`LocalPoseEstimatorActivity`) has a renderer selector between a new
  world-fixed scene (floor grid and three reference cubes, `PoseSceneView`, a `GLTextureView` of
  `irurueta-android-glutils` that shares the pinhole camera of the cube view) and the single cube, a reset button, and
  shows the sample rate (Hz), the velocity and speed (m/s) and the time since reset (s).
- Sample app (issue #20): `AttitudeActivity`, a single 3DoF screen with a source selector (Android rotation vector,
  complementary, Kalman) that shows the sample rate and, for the fused sources, the angle to the Android rotation vector.
- Sample app (issue #20): a "Use stored calibration" switch on the attitude and pose screens applies the result saved by
  the calibration experiment screen. It is hidden when nothing is stored and disabled for the rotation-vector source of
  the attitude screen.
- Sample app (issue #20): instrumented smoke tests, one per screen, under `app/src/androidTest` (they need a device).

### Changed

- Build and lint clean-up (issue #33): `compileSdk` 37.1 and `targetSdk` 37, Kotlin 2.4.21 (held below 2.4.30 for CodeQL), Android Gradle Plugin 9.5.3,
  Gradle 9.9.3 and the latest compatible dependency versions, using the AGP built-in Kotlin support. Android Lint
  now reports no issues in `lib` and `app`: redundant SDK checks and resource folders removed, adaptive launcher icons
  with a monochrome layer. No behaviour changes.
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
  and synced sensor collectors on top of the new shared attitude estimation base. _The fused, double-fused and leveled
  relative estimators were removed in #14: `ComplementaryAttitudeEstimator` replaces them._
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
  processor instead of being ignored, and `RelativePoseEstimator` forwards its `location` and `adjustGravityNorm`
  (_`RelativePoseEstimator` was removed in #16_).
- The default `SensorDelay` of the fused, complementary, geomagnetic and leveling estimators is `SensorDelay.GAME`.
- The pose processors `Fused{Local,ECEFAbsolute,Relative}PoseProcessor` use a single `ComplementaryAttitudeProcessor`
  (`TILT_AND_HEADING` for local and ECEF, `TILT_ONLY` for relative) for both accelerometer and gravity input. They
  expose `tiltTimeConstant`, `headingTimeConstant`, `stepType` and `accelerationGate` instead of the removed settings.
  _These processors were removed in #16: `LocalPoseProcessor` replaces them._
- **Breaking** (issue #16): `LocalPoseEstimator` is rebuilt on `LocalPoseProcessor`. `initialLocation` is now optional
  (`null` gives the pose relative to the start only) and is copied instead of shared; the attitude is selected with
  `attitudeSource` instead of `useAttitudeSensor`; the fused sources always use the accelerometer, gyroscope and
  magnetometer collector; `OnPoseAvailableListener.onPoseAvailable` is now `(estimator, timestamp, poseTransformation)`,
  without the current, previous and initial `ECEFFrame` arguments (use `getEcefFrame` or `getNedFrame`), and the pose is
  always computed; `start()` resets the pose, the attitude filter and the rest detection, so a restart begins again
  from the configured initial location. The published pose is relative to the start in a gravity-aligned frame whose
  heading is the initial heading of the device.
- `docs/scripts/simulation-benchmark/make-charts.mjs` reads the new `POSE` lines of `PoseScenariosTest` and draws the
  position chart from the worst start attitude per scenario.
- **Breaking** (issue #17): `LocalPoseEstimator` runs the error-state Kalman filter with zero-velocity updates by
  default (`poseFilterSettings = PoseFilterSettings()`), so its pose and velocity change while the device is detected
  at rest. Pass `poseFilterSettings = null` for the former behaviour. Its `zuptSettings` parameter is replaced by
  `poseFilterSettings` and `stationarityDetectorSettings`.
- **Breaking** (issue #17): the `zuptScore` argument of `LocalPoseProcessor.process` is removed, and the velocity is no
  longer multiplied by `1 - zuptScore` on every sample. Rest is detected inside the processor: pass the gyroscope
  measurement to the new four-argument `process` and construct the processor with `filterSettings`.
- Sample app (issue #20): the launcher lists four screens (3DoF attitude, 6DoF pose, sensor recorder, calibration
  experiment) instead of one button per estimator configuration; text fields are refreshed about 10 times per second;
  the pose screen is locked to the orientation it was opened in; the app manifest declares the location and
  high-sampling-rate permissions itself.

### Fixed

- Sample app (issue #20): the 6DoF screen draws the cube 2 m in front of the user at the start and keeps it fixed in
  the world. The view matrix is now the inverse of the pose with the display rotation compensated
  (`V = D·T⁻¹`); before, the pose was inverted twice, the cube was placed with the wrong sign (below the start
  point), 0.5 m away with a narrow field of view, and the display rotation was ignored.
- Sample app (issue #20): the renderers receive a new immutable object per update (scene state, camera or cube
  rotation), so no frame is drawn with a partially updated rotation; the attitude screens used to modify the
  quaternion held by the renderer.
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
- 6DoF pose (issue #16): translation and rotation are now expressed in the same frame. The displacement is integrated in
  a local NED frame at the start position and the initial heading is applied once to both; previously the translation was
  in the initial body frame and the rotation in a levelled frame, which only agreed when the phone started flat.
- 6DoF pose (issue #16): the initial heading is removed with a quaternion swing-twist decomposition about the vertical
  instead of Euler angles, so it is well defined with the phone upright. It is only singular with the device exactly
  face down, where the heading falls back to zero.
- 6DoF pose (issue #16): the initial `Location` is copied and never written. The drifted position was stored into the
  instance shared by the pose and attitude processors, so a restart began from the drifted position and the drift fed
  the gravity and magnetic models.
- 6DoF pose (issue #16): gravity is the vector `[0, 0, g]` rotated by the attitude of the sample instead of the output
  of a low-pass filter that lagged behind the motion.
- 6DoF pose (issue #16): the pose is relative to the start pose: at the first sample the rotation is the tilt only and
  the translation is zero. The initial attitude was stored but never used.
- 6DoF pose (issue #16): the gravity norm is evaluated once at the initial location (or is the standard gravity) instead
  of on a frame that was at latitude 0 for the first sample.
- 6DoF pose (issue #16): acceleration and velocity are integrated with the trapezoidal rule instead of the rectangular
  one.
- 6DoF pose (issue #17): rest detection no longer takes a steady rotation for rest (the gyroscope test used only the
  variance, which a constant rate does not have), and a change of the window length applies to both sensors instead
  of only to the accelerometer.
- 6DoF pose (issue #17): a detected rest is applied as a Kalman measurement that also corrects position, tilt and
  biases, instead of scaling the velocity by a per-sample factor that ignored the sampling interval and left the
  position where the drift had taken it.

### Removed

Every class below is listed with its replacement in the "Migration" page of the documentation site.

- Sample app (issue #20): `LevelingEstimatorActivity`, `RelativeGyroscopeAttitudeEstimatorActivity`,
  `GeomagneticAttitudeEstimatorActivity`, `ComplementaryAttitudeEstimatorActivity`, `AttitudeEstimatorActivity` and
  `KalmanAbsoluteAttitudeActivity`, replaced by `AttitudeActivity`. The library estimators are not affected. The
  magnetometer switch and the bias and covariance fields of the Kalman screen are gone with it.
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
  `AccurateLevelingEstimatorActivity`; `ComplementaryAttitudeEstimatorActivity` replaces them (_itself removed in #20_).
- **Breaking** (issue #16): removed pose estimators `EcefAbsolutePoseEstimator` and `RelativePoseEstimator`. Use
  `LocalPoseEstimator`: its pose is relative to the start, and `getEcefFrame`/`getNedFrame` give the absolute frame when an
  initial location is configured.
- **Breaking** (issue #16): removed all former pose processors: `BaseLocalPoseProcessor`, `BaseECEFAbsolutePoseProcessor`,
  `BaseRelativePoseProcessor`, `BaseFusedLocalPoseProcessor`, `BaseFusedECEFAbsolutePoseProcessor`,
  `BaseFusedRelativePoseProcessor`, `AttitudeLocalPoseProcessor`, `AttitudeECEFAbsolutePoseProcessor`,
  `AttitudeRelativePoseProcessor`, `FusedLocalPoseProcessor`, `FusedECEFAbsolutePoseProcessor` and
  `FusedRelativePoseProcessor`. Use `LocalPoseProcessor`.
- **Breaking** (issue #16): removed from `LocalPoseEstimator`: `useAttitudeSensor` (use `attitudeSource`),
  `useAccelerometerForAttitudeEstimation` (the gravity-sensor variant no longer exists), `estimatePoseTransformation`
  (always computed), `accelerometerAveragingFilter` and `useLeveledRelativeAttitudeRespectStart`.
- **Breaking** (issue #16): removed the synced collectors that only the removed pose classes used,
  `AccelerometerGravityAndGyroscopeSyncedSensorCollector`, `AttitudeAndAccelerometerSyncedSensorCollector` and
  `AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector`, and their measurement types
  `AccelerometerGravityAndGyroscopeSyncedSensorMeasurement`, `AttitudeAndAccelerometerSyncedSensorMeasurement` and
  `AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement`.
- Removed sample activities `PoseEstimatorActivity` (ECEF) and `RelativePoseEstimatorActivity`;
  `LocalPoseEstimatorActivity` is the only pose screen.
- **Breaking** (issue #17): removed the zero-velocity processors of `processors.pose.zupt`: `ZuptProcessor`,
  `NoneZuptProcessor`, `ThresholdZuptProcessor`, `NonAdaptiveZuptProcessor`, `AdaptiveZuptProcessor`,
  `SoftZuptProcessor`, `ZuptProcessorBuilder`, `ZuptProcessorType`, `ZuptSettings` and
  `AverageAndVarianceSensorMeasurementProcessor`. Replacements: `StationarityDetector` with
  `StationarityDetectorSettings` for the detection (window, noise based thresholds; there are no processor types any
  more), and `PoseFilterSettings` for what a detected rest does. The `ZuptSettings` values map as follows:
  `windowNanoseconds` and `location` exist under the same names in `StationarityDetectorSettings`; `gravityThreshold`
  is `gravityTolerance`; `accelerometerNoiseVariance` and `gyroscopeNoiseVariance` are the standard deviations
  `accelerometerNoiseStandardDeviation` and `gyroscopeNoiseStandardDeviation`; `accelerometerFactor` and
  `gyroscopeFactor` are `accelerometerVarianceFactor` and `gyroscopeVarianceFactor`; the fixed variance thresholds, the
  weights and normalization factors of the soft score and `processorType` have no replacement.
- **Breaking** (issue #17): removed `LocalPoseEstimator.zuptSettings` (use `poseFilterSettings` and
  `stationarityDetectorSettings`) and the `zuptScore` parameter of `LocalPoseProcessor.process`.

[Unreleased]: https://github.com/albertoirurueta/irurueta-android-navigation-inertial/compare/1.1.0...HEAD
[1.1.0]: https://github.com/albertoirurueta/irurueta-android-navigation-inertial/releases/tag/1.1.0
