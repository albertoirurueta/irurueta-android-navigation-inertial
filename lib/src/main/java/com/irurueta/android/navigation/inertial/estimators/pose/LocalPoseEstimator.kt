/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package com.irurueta.android.navigation.inertial.estimators.pose

import android.content.Context
import android.location.Location
import android.os.SystemClock
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.converters.LocationFixStatus
import com.irurueta.android.navigation.inertial.collectors.converters.LocationPositionFixConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.AttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.GlobalCovarianceAxes
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapPlaneStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetPrior
import com.irurueta.android.navigation.inertial.processors.pose.FloorConstraintState
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.OnReanchoringListener
import com.irurueta.android.navigation.inertial.processors.pose.OnReinitialisationListener
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixCounts
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixGateAction
import com.irurueta.android.navigation.inertial.processors.pose.RangeOffsetModel
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.processors.pose.TiltCorrectionPause
import com.irurueta.android.navigation.inertial.processors.pose.pdr.ActivityState
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetector
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import java.util.Date
import kotlin.math.cos
import kotlin.math.sin

/**
 * Default drift filter settings of [LocalPoseEstimator]. A single instance, so that the estimator
 * can tell settings the caller did not give from settings the caller gave with default values.
 */
private val DEFAULT_POSE_FILTER_SETTINGS = PoseFilterSettings()

/** Conversion factor from nanoseconds to seconds. */
private const val NANOS_TO_SECONDS = 1e-9

/**
 * Default stationarity detector settings of [LocalPoseEstimator]. A single instance, for the same
 * reason as [DEFAULT_POSE_FILTER_SETTINGS].
 */
private val DEFAULT_STATIONARITY_DETECTOR_SETTINGS = StationarityDetectorSettings()

/**
 * Estimates the 6DoF pose (attitude and position) of the device relative to where it started,
 * using only the sensors of the phone.
 *
 * ## Data flow
 *
 * ```
 * synced sensor collector ──> attitude source ──> q (body to NED) ──┐
 *            │                                                      │
 *            ├──────────────> accelerometer measurement ────────────┤
 *            │                                                      v
 *            └──────────────> gyroscope measurement ──────> LocalPoseProcessor ──> listener
 *                                                            │ strapdown mechanisation
 *                                                            │ error-state Kalman filter
 *                                                            │ stationarity detector
 *                                                            └ zero-velocity updates
 * ```
 *
 * For every synchronised sample delivered by the collector:
 *
 * 1. the attitude source selected with [attitudeSource] produces the body-to-navigation (NED)
 *    attitude of the sample,
 * 2. [LocalPoseProcessor] integrates the accelerometer measurement with that attitude
 *    (strapdown mechanisation in a local tangent plane, see its documentation for the equations,
 *    the frames and the limits),
 * 3. when the drift filter is enabled (see *Drift bounding*), the same processor propagates its
 *    error-state Kalman filter, gives the accelerometer and gyroscope measurements of the sample
 *    to its stationarity detector and, while the device is detected at rest, applies
 *    zero-velocity updates and feeds their corrections back into the pose, and
 * 4. the resulting pose is notified to [poseAvailableListener].
 *
 * The first sample after [start] only initialises the pose (start position and initial heading)
 * and is not notified. Samples for which the attitude source has no attitude yet are skipped.
 *
 * ## Drift bounding
 *
 * Position comes from a double integration of the accelerometer, so it drifts by metres within
 * seconds. With [poseFilterSettings] (given by default) the pose processor runs a 15-state
 * closed-loop error-state Kalman filter (attitude, velocity and position errors, accelerometer
 * and gyroscope biases; Groves section 14.2) around the mechanisation, and a
 * [StationarityDetector] configured with [stationarityDetectorSettings] that decides, from the
 * accelerometer and gyroscope statistics over a moving window, when the device is at rest. While
 * it is, a zero-velocity update (Groves section 15.3) is applied on every sample: it pulls the
 * velocity to zero and, through the correlations the filter has built, also corrects position,
 * tilt and accelerometer bias. See [LocalPoseProcessor] for the equations.
 *
 * - **What it bounds.** The drift is only corrected while the device is detected at rest.
 *   Between rests it grows as in the plain integration, and [positionStandardDeviation] is the
 *   filter's own estimate of how much.
 * - **Outputs.** [isStationary] and [stationarityConfidence] report the detector,
 *   [positionStandardDeviation], [velocityStandardDeviation], [getPositionStandardDeviations] and
 *   [getVelocityStandardDeviations] the uncertainty estimated by the filter, and
 *   [getAccelerometerBias] and [getGyroscopeBias] the estimated biases. Like [getVelocity], read
 *   them from within [OnPoseAvailableListener.onPoseAvailable] to obtain the values of the
 *   notified pose.
 * - **Detector gravity.** The detector compares the measured specific force with the expected
 *   gravity. When [stationarityDetectorSettings] carries neither a gravity norm nor a location,
 *   it receives a copy of [initialLocation] (WGS84 gravity model), or the standard gravity when
 *   there is no initial location: the same gravity the mechanisation removes.
 * - **Noise.** Both settings have consumer-grade defaults. Build them from a noise measurement
 *   made with the device at rest ([PoseFilterSettings.fromNoiseEstimators],
 *   [StationarityDetectorSettings.fromEstimators]) for thresholds matched to the device.
 * - **Floor constraint.** With [PoseFilterSettings.floorConstraintEnabled] (off by default) the
 *   height is held on one floor with a vertical position update (and optionally a zero vertical
 *   velocity update) while the device is not stationary, with the gain restricted to the down
 *   position and velocity (Groves 15.4.2, 15.2.2, 15.4.3). Use [setFloorReferenceHeight] for the
 *   height above the map floor (else the height at the first sample is held), [notifyFloorChange]
 *   when the caller knows of a floor change (stairs and ramps are detected, but the height after a
 *   lift is only right if the caller reports it), and [floorConstraintState], [floorUpdateCount],
 *   [rejectedFloorUpdateCount] and [suspendedSeconds] to observe it. See [LocalPoseProcessor] for the
 *   equations and the figures. Simulation only; with ranges the horizontal error was 16 to 29% worse.
 * - **Gyroscope bias.** The gyroscope-bias state of the filter models the drift rate of the
 *   attitude injected into [LocalPoseProcessor]. Every attitude source of this estimator is fused
 *   (Android rotation vector, complementary filter, Kalman filter): its tilt is already corrected
 *   with gravity and does not drift at the gyroscope bias rate, so [getGyroscopeBias] is not the
 *   bias of the gyroscope here.
 * - **Limits.** Uniform motion and slow, smooth movements cannot be told apart from rest with an
 *   IMU, and a zero-velocity update applied then is wrong. Heading is not corrected by
 *   zero-velocity updates (Groves section 15.3.2).
 * - **Evidence.** The drift bounds were measured on simulated sensor streams only (rest for
 *   60 s under 5 cm; a 0.5 m move and stop settling within millimetres, with an error of
 *   0.27 to 0.30 m for [AttitudeSource.COMPLEMENTARY]). Nothing has been validated on a device
 *   and the default settings are orders of magnitude, not tuned values.
 * - **Disabling.** Pass `poseFilterSettings = null` to run the plain mechanisation: no filter,
 *   no stationarity detection, no corrections.
 *
 * ## Attitude sources
 *
 * - [AttitudeSource.ROTATION_VECTOR]: the attitude fused by Android (rotation vector sensor,
 *   [AttitudeSensorType.ABSOLUTE_ATTITUDE]), converted to NED by [AttitudeProcessor]. Sensors:
 *   rotation vector, accelerometer and gyroscope
 *   ([AttitudeAccelerometerAndGyroscopeSyncedSensorCollector]).
 * - [AttitudeSource.COMPLEMENTARY]: [ComplementaryAttitudeProcessor] in
 *   [ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING] mode. Sensors: accelerometer, gyroscope
 *   and magnetometer ([AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector]).
 * - [AttitudeSource.KALMAN]: [KalmanAbsoluteAttitudeProcessor] using the magnetometer, with its
 *   default noise parameters. Sensors: the same as the complementary source.
 *
 * Only the collector and the attitude processor of the selected source are created, so only the
 * sensors that source needs are requested from the system.
 *
 * ## Without magnetometer
 *
 * With `useMagnetometer = false` the magnetometer is never requested, for any source. The pose is
 * relative to the start, so the magnetometer only steers the heading: tilt stays absolute
 * (gravity) while the heading is no longer corrected and drifts with the residual yaw gyroscope
 * bias (Android's own bias handling for the game rotation vector):
 *
 * - [AttitudeSource.ROTATION_VECTOR]: the game rotation vector ([AttitudeSensorType.RELATIVE_ATTITUDE]),
 *   which does not use the magnetometer, with the accelerometer and the gyroscope.
 * - [AttitudeSource.COMPLEMENTARY]: [ComplementaryAttitudeProcessor.Mode.TILT_ONLY], fed by an
 *   [AccelerometerAndGyroscopeSyncedSensorCollector].
 * - [AttitudeSource.KALMAN]: [KalmanAbsoluteAttitudeProcessor] with `useMagnetometer = false`, fed
 *   by the same collector.
 *
 * The heading error of each source grows as the residual yaw gyroscope bias times the elapsed
 * time, once the bias already removed by the source is subtracted:
 *
 * - [AttitudeSource.COMPLEMENTARY] and [AttitudeSource.KALMAN] integrate the gyroscope with the
 *   Android bias of the uncalibrated type (or the calibration, see [calibration]) and nothing else
 *   corrects the heading, so the residual yaw bias drifts it. In simulation with typical phone
 *   errors a static flat device drifts about 5 degrees in 60 s (0.09 degrees per second).
 * - [AttitudeSource.ROTATION_VECTOR] uses the game rotation vector, in which Android applies its
 *   own gyroscope bias estimation; its drift is whatever remains after that and is not modelled
 *   here.
 *
 * The tilt does not drift (gravity corrects it), and the position error is driven by the tilt,
 * not by the heading, when the device is at rest. [getGyroscopeBias] still is not the gyroscope
 * bias for the fused sources: it is the drift of the injected attitude (see the *Gyroscope bias* note of the drift filter).
 *
 * In simulated translations (ideal sensors, 10 s) the position error without magnetometer is the
 * same as with it (1.97 to 1.99 m for the complementary filter, 1.28 to 1.29 m for the Kalman
 * filter): both filters apply the magnetometer to the heading only, and the translation error comes
 * from the tilt, which is estimated in the same way. Static, rest and move-and-stop scenarios keep
 * the same bounds too.
 *
 * Without magnetometer there is no north reference: [magnetometerSensorType],
 * [magnetometerNormTolerance], [worldMagneticModel], [useWorldMagneticModel], [timestamp] and
 * [headingTimeConstant] are ignored, the location is not used to refer the heading to true north
 * (it still gives gravity), and [getNedFrame] and [getEcefFrame] return `false`.
 *
 * The exception is a map whose place on Earth is known. With [headingAidingSettings] and a
 * [mapFrame] that has a geo-reference ([MapFrame.geoReference]), once the pose of the start frame
 * in the map is known ([headingAidingState] is [HeadingAidingState.ALIGNED] or
 * [HeadingAidingState.LOST]) both methods return the frame obtained from the position in the map
 * and the geo-reference, with the heading referred to true north through [mapAlignment]. Before
 * that they return `false`. See *Heading aiding* and [LocalPoseProcessor.getEcefFrame].
 *
 * ## Heading aiding
 *
 * With [headingAidingSettings] (which needs [externalSettings] and the drift filter) the pose
 * processor estimates the pose of the start frame in the map, [mapAlignment], from the position
 * fixes given to [submitPositionFix] while the device walks, and from then on corrects the
 * heading with them; see *Heading aiding* of [LocalPoseProcessor] for the algorithm.
 * [headingAidingState] tells how far it is, [getMapYawStandardDeviation] how well the heading in
 * the map is known and [getHeadingCorrection] what has been added to the heading of the attitude
 * source. The attitude source itself is never changed, and zero-velocity updates never apply a
 * heading gain. Without the settings nothing of this runs. In simulation the heading in the map
 * is known to 19 to 20° rms after 30 s and about 16° after 60 s of walking with position fixes
 * of 4 m every 3 s and the true attitude, and worse with the attitude sources of this estimator
 * (see the measured figures in [LocalPoseProcessor]); nothing is measured on a device.
 *
 * ## Output
 *
 * The pose is relative to the start: origin at the position of the first sample, z axis up, and
 * heading equal to the heading of the device at the first sample (ENU-style axes, which is what a
 * renderer expects). The velocity ([getVelocity]) is expressed in the same frame. The position
 * comes from a double integration, so it drifts within seconds between rests; see *Drift
 * bounding* and [LocalPoseProcessor].
 *
 * ## What needs a location
 *
 * No location is required to estimate the relative pose. When [initialLocation] is provided:
 *
 * - gravity is evaluated with the WGS84 model at that location instead of the standard gravity
 *   (9.80665 m/s²),
 * - [getNedFrame] and [getEcefFrame] return the absolute position, velocity and attitude (they
 *   return `false` otherwise, unless they come from a geo-referenced map, see below), and
 * - the World Magnetic Model ([useWorldMagneticModel], on by default) refers the heading of
 *   every attitude source to true north instead of magnetic north.
 *
 * A geo-referenced map replaces the location for the absolute frames: with
 * [headingAidingSettings], a [mapFrame] with a geo-reference and a known alignment
 * ([headingAidingState] not [HeadingAidingState.UNALIGNED]), [getNedFrame] and [getEcefFrame] are
 * computed from the map and need no [initialLocation] (they take precedence over it when both
 * exist). Gravity still comes from the location, or is the standard one.
 *
 * The provided location is copied: the pose processor and the attitude processor each receive
 * their own copy, the instance given by the caller is never modified, and the estimated (drifted)
 * position is never written back into any of them. Every [start] therefore begins again at the
 * configured initial location.
 *
 * ## Calibration
 *
 * [calibration] applies a [CalibrationResult] (see [CalibrationResult.toMeasurementCorrector]):
 * the measurements given to [LocalPoseProcessor] and to the attitude processors of this
 * estimator are corrected with its bias and misalignment, scale and cross-coupling matrices
 * instead of only subtracting the bias reported by Android. When the result carries a
 * [SensorNoiseProfile] and the settings were left at their defaults, the noise of the drift
 * filter and of the stationarity detector is taken from it
 * ([SensorNoiseProfile.toPoseFilterSettings], [SensorNoiseProfile.toStationarityDetectorSettings]);
 * settings given explicitly at construction are never replaced. It can only be changed while the
 * estimator is not running.
 *
 * With [AttitudeSource.KALMAN] the noise profile also gives the noise of the attitude filter
 * ([SensorNoiseProfile.toKalmanNoiseParameters]), which has no setting of this estimator: the
 * gyroscope noise PSD and the accelerometer and magnetometer standard deviations, the default of
 * the processor being kept for any value the profile does not have. When the accelerometer or
 * magnetometer noise comes from a PSD, the innovation gate of that sensor uses the white noise of
 * one sample at the actual sample rate
 * ([KalmanAbsoluteAttitudeProcessor.isAccelerometerNoiseMeasured] and
 * [KalmanAbsoluteAttitudeProcessor.isMagnetometerNoiseMeasured]), as
 * [com.irurueta.android.navigation.inertial.estimators.attitude.KalmanAbsoluteAttitudeEstimator.fromCalibration]
 * does. A calibration without noise profile, or `null`, gives the defaults of the processor. The
 * bias random walk PSDs are always the default ones.
 *
 * ## Pedestrian dead reckoning
 *
 * With [pedestrianSettings] (off by default, which leaves every result unchanged; it needs
 * [poseFilterSettings]) a step detector, an activity classifier and a step length model turn every
 * step of a walking person into a horizontal velocity pseudo-measurement along the walking
 * direction (Groves 6.4, 16.2.4, 15.4.2). It is applied only while [activityState] is
 * [ActivityState.WALKING] and the device is not stationary, so it does not interfere with the zero
 * updates at rest nor with handheld non-walking motion (an augmented reality session), where no step
 * is counted. [stepCount], [activityState], [pedestrianUpdateCount] and
 * [rejectedPedestrianUpdateCount] report what it did. In simulation the horizontal drift without
 * position fixes is 1.9 to 2.4 % of the distance walked with the true attitude and a step length
 * calibrated with fixes (2.84 to 2.87 % with the default one; 3.1, 1.8 and 1.8 % without the model at 50,
 * 200 and 500 Hz), and with fixes of 4 m every 3 s the fused RMS is 0.41 of the RMS of the fixes alone;
 * with the Kalman attitude it diverges at 50 Hz. [stepLengthOffset] and [boresightAngle], with their
 * uncertainty, give the calibration to use in a later walk. Not measured on a
 * device. See [LocalPoseProcessor] and the *Pedestrian dead reckoning* page
 * (pedestrian-dead-reckoning.adoc) of the documentation site.
 *
 * ## Map position at a past time
 *
 * A reading of another sensor or radio often reaches the application late: it was taken some
 * tenths of a second, or more, before it is delivered. To locate such a reading,
 * [getMapPositionAt] tells where the device was in [mapFrame] at the timestamp of the reading,
 * and how uncertain that is. The timestamp must be on the clock of the inertial sensor samples
 * (the sensor event timestamps, in nanoseconds); the caller converts it when the reading has
 * another clock.
 *
 * With [externalSettings] the pose processor keeps a short history of its states, the same one
 * used to compare external measurements with the state at their own time. The query interpolates
 * that history at the requested time and converts the result with the current [mapAlignment]. It
 * reaches back [ExternalMeasurementSettings.historyWindowSeconds] at most: raise that value when
 * the readings arrive later than the default window, at the cost of a longer history. The
 * returned [HistoricPositionStatus] tells why there is no answer: no [externalSettings] or no
 * sample yet ([HistoricPositionStatus.NOT_AVAILABLE]), a heading aiding that has not aligned the
 * map yet ([HistoricPositionStatus.NOT_ALIGNED]), or a time before the window
 * ([HistoricPositionStatus.TOO_OLD]) or after the last sample
 * ([HistoricPositionStatus.IN_FUTURE]). The [HistoricMapPosition] given by the caller is reused
 * between queries and is only written when the status is [HistoricPositionStatus.AVAILABLE].
 *
 * The answer is a snapshot of the current best estimate of that past position, not a replay of
 * what was reported then: the stored states are shifted by every later correction of the filter
 * and are expressed with the alignment of now, so two queries of the same time can differ. The
 * covariance is the current one of the position, not the one the filter had at that time, and
 * it is not smoothed; without the drift filter there is none. Without [externalSettings] nothing
 * of this runs and there is no cost per sample. See [LocalPoseProcessor.getMapPositionAt].
 *
 * ## Global coordinates
 *
 * With [externalSettings], position fixes can be submitted in geodetic
 * ([submitGeodeticPositionFix]) or ECEF ([submitEcefPositionFix]) coordinates, as an Android
 * [Location] ([submitLocationFix]), or as a
 * [GlobalPositionFixMeasurement]; and [getGlobalPosition] and [getGlobalPositionAt] give the
 * current and a past position in both, with its covariance. They need a [mapFrame] with a
 * geo-reference. Without one a global fix is rejected, unless
 * [ExternalMeasurementSettings.createGeoReferenceFromFirstFix] (which needs
 * [headingAidingSettings]) lets the first one create it; [mapFrame] then returns the created
 * map, which [start] keeps. See *Global coordinates* of [LocalPoseProcessor].
 *
 * ## Threading
 *
 * The estimator is driven by a sensor collector, which delivers events on its own background
 * thread, so listeners are notified on that thread and not on the main thread. Marshal to the UI
 * thread when updating views. The notified [EuclideanTransformation3D] is reused between
 * notifications: copy it if it must outlive the call. Sample processing, the reset done by
 * [start] and every getter of the estimated state ([getVelocity], [getNedFrame], [getEcefFrame],
 * [timeIntervalSeconds], [isStationary], [stationarityConfidence], the standard deviations and
 * the biases) are guarded by one lock, so the getters can be called from any thread and always
 * see the state of a complete sample. Call them from within
 * [OnPoseAvailableListener.onPoseAvailable] to obtain values that belong to the notified pose.
 * The listener is invoked while that lock is held:
 * it must return quickly and must not wait for another thread that calls this estimator.
 * A measurement that was already being delivered when [stop] was called may still be processed
 * and notified; after a later [start] such a late sample can only become the first sample of
 * the new run. Listeners and the running flag are safe to replace or read from other threads.
 *
 * @property context Android context used to access the system sensor services.
 * @param initialLocation location of the device when the estimator starts, or `null` when
 * unknown. It is copied and never modified.
 * @param initialVelocity velocity of the device when the estimator starts, in the local
 * navigation frame (NED) and m/s. Defaults to zero (device at rest).
 * @property sensorDelay delay between samples requested for every sensor.
 * @property attitudeSource source of the attitude used to integrate the accelerometer.
 * @property accelerometerSensorType accelerometer variant to sample. Uncalibrated types also
 * provide the estimated bias, which is subtracted from every measurement.
 * @property gyroscopeSensorType gyroscope variant to sample. Uncalibrated types also provide the
 * estimated bias, which is subtracted from every measurement.
 * @property magnetometerSensorType magnetometer variant to sample. Uncalibrated types also provide
 * the estimated hard iron offset, which is subtracted from every measurement. Ignored when
 * [attitudeSource] is [AttitudeSource.ROTATION_VECTOR] or [useMagnetometer] is `false`.
 * @property useMagnetometer `true` (default) to steer the heading with the magnetometer (the
 * rotation vector of Android for [AttitudeSource.ROTATION_VECTOR]); `false` to never request the
 * magnetometer (see *Without magnetometer*). When `false`, [magnetometerSensorType],
 * [magnetometerNormTolerance], [worldMagneticModel], [useWorldMagneticModel], [timestamp],
 * [headingTimeConstant] and the declination use of [initialLocation] are irrelevant, and
 * [getNedFrame] and [getEcefFrame] return `false` because the heading has no north reference,
 * except with a geo-referenced map and a known alignment (see *Without magnetometer*).
 * @property tiltTimeConstant time constant in seconds of the gravity (tilt) correction. Only used
 * when [attitudeSource] is [AttitudeSource.COMPLEMENTARY].
 * @property headingTimeConstant time constant in seconds of the magnetic heading correction. Only
 * used when [attitudeSource] is [AttitudeSource.COMPLEMENTARY] and [useMagnetometer] is `true`.
 * @property stepType gyroscope integration scheme. Only used when [attitudeSource] is
 * [AttitudeSource.COMPLEMENTARY].
 * @property accelerationGate maximum difference in m/s² between the measured specific force norm
 * and the expected gravity for the tilt correction to be applied. Only used when [attitudeSource]
 * is [AttitudeSource.COMPLEMENTARY].
 * @property magnetometerNormTolerance relative tolerance of the magnetometer norm gate. Only used
 * when [attitudeSource] is [AttitudeSource.COMPLEMENTARY].
 * @property useWorldMagneticModel `true` (default) to use the World Magnetic Model at
 * [initialLocation] so that the heading, and therefore the absolute NED and ECEF frames, refer to
 * true north; `false` to refer them to magnetic north. It applies to every attitude source: the
 * fused sources apply the magnetic declination themselves, and for
 * [AttitudeSource.ROTATION_VECTOR], which Android refers to magnetic north, the estimator
 * rotates the attitude about the vertical by the declination evaluated once at construction.
 * Ignored when there is no initial location. The pose relative to the start is not affected.
 * @property worldMagneticModel Earth's magnetic model, or `null` to use the default model. Only
 * used when [useWorldMagneticModel] is `true`.
 * @property timestamp date at which the World Magnetic Model is evaluated, or `null` to use the
 * current date. Only used when [useWorldMagneticModel] is `true`.
 * @param poseFilterSettings tuning of the error-state Kalman filter and of its zero-velocity
 * updates (noise densities in SI units, initial uncertainties, measurement noise), or `null` to
 * run the plain mechanisation with no filter and no stationarity detection. Enabled with
 * consumer-grade defaults when omitted.
 * @param stationarityDetectorSettings settings of the detector that decides when the device is
 * at rest (window length, thresholds as multiples of the sensor noise, hysteresis). Only used
 * when [poseFilterSettings] is not `null`. When they carry neither a gravity norm nor a location
 * and [initialLocation] is given, a copy of that location is added to them.
 * @property distanceSettings settings of the estimation of the straight-line distance and the
 * path length between two marks (see [markDistanceStart], [markDistanceEnd] and [getDistance]),
 * or `null` (default) to not estimate them, with no cost per sample. It is passed to the pose
 * processor, which needs the drift filter ([poseFilterSettings]) for the variances.
 * @property externalSettings settings of the queue and the history for measurements that do not come
 * from the sensors (position fixes and ranges in a map frame, see [submitPositionFix] and
 * [submitRange]), or `null` (default) for none, with no cost per sample. They are passed to the pose
 * processor. A measurement is applied on the sensor thread at its own timestamp; see
 * `external-measurements.adoc` of the documentation site.
 * @property headingAidingSettings settings of the heading aiding (see *Heading aiding*): the
 * estimation of [mapAlignment] from position fixes and the correction of the heading with them, or
 * `null` (default) for none, which leaves every result unchanged. They are passed to every pose
 * processor this estimator builds. They need [externalSettings] and [poseFilterSettings], and they
 * are not accepted with [AttitudeSource.COMPLEMENTARY] unless the caller gives the alignment
 * ([HeadingAidingSettings.alignmentKnown]): its tilt error under linear acceleration leaves the
 * estimated map yaw without convergence (131 to 157 degrees rms in simulation), so the
 * constructor throws [IllegalArgumentException]. Use [AttitudeSource.KALMAN] (or
 * [AttitudeSource.ROTATION_VECTOR]) to estimate the alignment.
 * @property pedestrianSettings settings of the pedestrian dead reckoning (see *Pedestrian dead
 * reckoning*): step detection, activity state, step length and a velocity pseudo-measurement per
 * step, or `null` (default) for none, which leaves every result unchanged. They are passed to every
 * pose processor this estimator builds. They need [poseFilterSettings].
 * @property poseAvailableListener listener notified when a new pose is available.
 * @property accuracyChangedListener listener notified when the accuracy of a sensor changes.
 * @throws IllegalArgumentException if [attitudeSource] is [AttitudeSource.COMPLEMENTARY] and
 * [headingAidingSettings] is given without [HeadingAidingSettings.alignmentKnown], or if
 * [attitudeSource] is [AttitudeSource.COMPLEMENTARY] and [tiltTimeConstant], [accelerationGate],
 * or (when [useMagnetometer] is `true`) [headingTimeConstant] or [magnetometerNormTolerance] is not valid (zero, negative or not
 * finite), or if [headingAidingSettings] is given and [externalSettings] or [poseFilterSettings]
 * is `null`, or if [pedestrianSettings] is given and [poseFilterSettings] is `null`.
 * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
 * @see "Pose mechanisation" page (pose-mechanisation.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 * @see "Locating readings with the fused position" section (external-measurements.adoc#locating-readings)
 * of the documentation site.
 */
class LocalPoseEstimator(
    val context: Context,
    initialLocation: Location? = null,
    initialVelocity: NEDVelocity = NEDVelocity(),
    val sensorDelay: SensorDelay = SensorDelay.FASTEST,
    val attitudeSource: AttitudeSource = AttitudeSource.ROTATION_VECTOR,
    val accelerometerSensorType: AccelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    val magnetometerSensorType: MagnetometerSensorType =
        MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
    val useMagnetometer: Boolean = true,
    val tiltTimeConstant: Double = ComplementaryAttitudeProcessor.DEFAULT_TILT_TIME_CONSTANT,
    val headingTimeConstant: Double = ComplementaryAttitudeProcessor.DEFAULT_HEADING_TIME_CONSTANT,
    val stepType: ComplementaryAttitudeProcessor.StepType =
        ComplementaryAttitudeProcessor.StepType.RUNGE_KUTTA,
    val accelerationGate: Double = ComplementaryAttitudeProcessor.DEFAULT_ACCELERATION_GATE,
    val magnetometerNormTolerance: Double =
        ComplementaryAttitudeProcessor.DEFAULT_MAGNETOMETER_NORM_TOLERANCE,
    val useWorldMagneticModel: Boolean = true,
    val worldMagneticModel: WorldMagneticModel? = null,
    val timestamp: Date? = null,
    poseFilterSettings: PoseFilterSettings? = DEFAULT_POSE_FILTER_SETTINGS,
    stationarityDetectorSettings: StationarityDetectorSettings =
        DEFAULT_STATIONARITY_DETECTOR_SETTINGS,
    @Volatile var poseAvailableListener: OnPoseAvailableListener? = null,
    @Volatile var accuracyChangedListener: OnAccuracyChangedListener? = null,
    val distanceSettings: DistanceSettings? = null,
    val externalSettings: ExternalMeasurementSettings? = null,
    val headingAidingSettings: HeadingAidingSettings? = null,
    val pedestrianSettings: PedestrianSettings? = null
) {
    init {
        require(
            headingAidingSettings == null || headingAidingSettings.alignmentKnown ||
                    attitudeSource != AttitudeSource.COMPLEMENTARY
        ) {
            "heading aiding (headingAidingSettings) without a known alignment is not supported with " +
                    "the AttitudeSource.COMPLEMENTARY attitude source: its tilt error under linear " +
                    "acceleration (the filter reads acceleration as tilt) leaves the map yaw " +
                    "without convergence (131 to 157 degrees rms in simulation); use " +
                    "AttitudeSource.KALMAN or AttitudeSource.ROTATION_VECTOR, or give the alignment " +
                    "(alignmentKnown)"
        }
    }

    /**
     * Velocity of the device when the estimator starts, in the local navigation frame (NED) and
     * m/s.
     */
    val initialVelocity: NEDVelocity
        get() = poseProcessor.initialVelocity

    /**
     * Copy of the location given at construction, or `null` when none was given. A new copy is
     * returned on every call, so modifying it has no effect on this estimator.
     */
    val initialLocation: Location?
        get() = poseProcessor.initialLocation?.let { Location(it) }

    /**
     * Settings of the drift filter the pose processor runs with, or `null` when
     * [isFilterEnabled] is `false`. They are the ones given at construction, unless they were left
     * at their defaults and [calibration] carries a noise profile, in which case they are derived
     * from it.
     */
    val poseFilterSettings: PoseFilterSettings?
        get() = poseProcessor.filterSettings

    /**
     * Time elapsed between the last two processed samples, in seconds. It is zero until two
     * samples have been processed after [start].
     */
    val timeIntervalSeconds: Double
        get() = synchronized(lock) { poseProcessor.timeIntervalSeconds }

    /**
     * Settings the stationarity detector runs with. They are the ones given at construction,
     * except for the gravity the detector expects when they carry neither a gravity norm nor a
     * location: a copy of [initialLocation] is then set as their location (WGS84 gravity model)
     * or, without an initial location, the standard gravity (9.80665 m/s²) as their gravity
     * norm. Not used when [isFilterEnabled] is `false`.
     */
    val stationarityDetectorSettings: StationarityDetectorSettings
        get() = poseProcessor.stationarityDetectorSettings

    /**
     * Whether the pose processor runs the error-state Kalman filter with zero-velocity updates
     * (`true` when [poseFilterSettings] is not `null`) or the plain mechanisation.
     */
    val isFilterEnabled: Boolean
        get() = poseProcessor.isFilterEnabled

    /**
     * Whether the device was detected at rest at the last processed sample, which is when
     * zero-velocity updates are applied. It is `false` when [isFilterEnabled] is `false`, after
     * [start] until the detector window (0.5 s by default) is filled, and for samples delivered
     * without a gyroscope measurement.
     */
    val isStationary: Boolean
        get() = synchronized(lock) { poseProcessor.isStationary }

    /**
     * Confidence of the stationarity detector at the last processed sample, between 0 (not
     * stationary, or barely within the thresholds) and 1 (every statistic far below its
     * threshold). It is 0 whenever [isStationary] is `false`. The closer to 1, the smaller the
     * measurement noise assumed by the zero-velocity update, so the harder the velocity is
     * pulled to zero.
     */
    val stationarityConfidence: Double
        get() = synchronized(lock) { poseProcessor.stationarityConfidence }

    /**
     * Standard deviation of the position error estimated by the filter at the last processed
     * sample, in meters: the root sum square of the three axes, `sqrt(P_nn + P_ee + P_dd)` of the
     * position block of the error covariance, which does not depend on the frame. It grows while
     * the device moves and shrinks with every zero-velocity update. It is the filter's own
     * estimate of the drift, as good as its tuning, not a measured error. `NaN` when
     * [isFilterEnabled] is `false`.
     */
    val positionStandardDeviation: Double
        get() = synchronized(lock) { poseProcessor.positionStandardDeviation }

    /**
     * Standard deviation of the velocity error estimated by the filter at the last processed
     * sample, in m/s: the root sum square of the three axes of the velocity block of the error
     * covariance, which does not depend on the frame. `NaN` when [isFilterEnabled] is `false`.
     */
    val velocityStandardDeviation: Double
        get() = synchronized(lock) { poseProcessor.velocityStandardDeviation }

    /**
     * Number of zero updates the filter has refused since the estimator was started, because its
     * covariance was no longer positive definite ([LocalPoseProcessor.filterFaultCount]). Each
     * time the covariance is restarted and the pose is kept. It stays 0 in normal operation.
     */
    val filterFaultCount: Int
        get() = synchronized(lock) { poseProcessor.filterFaultCount }

    /**
     * Listener notified right after [poseAvailableListener] with the attitude and position
     * covariances of the new pose, or `null` (default) to not be notified. The covariances are only
     * computed when the corresponding flag ([estimateAttitudeCovariance],
     * [estimatePositionCovariance]) is enabled and a listener is set or a getter is called.
     */
    @Volatile
    var uncertaintyListener: OnUncertaintyAvailableListener? = null

    /**
     * Listener notified right after [uncertaintyListener] with the distance and the path length of
     * the current segment (see [markDistanceStart]), or `null` (default) to not be notified. It
     * is notified at most every [DistanceSettings.updateInterval] seconds, only while a segment is
     * started and until [clearDistance] or a restart.
     */
    @Volatile
    var distanceListener: OnDistanceAvailableListener? = null

    /**
     * Indicates whether the covariance of the attitude must be estimated (default `false`). It
     * is only available with [AttitudeSource.KALMAN], the other sources have no statistical model
     * for the attitude (the rotation vector one only reports [headingAccuracy]). It adds no work
     * per sample: the Kalman filter keeps its error covariance anyway, and the covariance is only
     * copied when [uncertaintyListener] is set or a getter is called. Euler angles are derived
     * from it on request.
     */
    @Volatile
    var estimateAttitudeCovariance: Boolean = false

    /**
     * Indicates whether the covariance of the position must be estimated (default `false`). It
     * is only available when the drift filter is enabled ([isFilterEnabled]).
     */
    @Volatile
    var estimatePositionCovariance: Boolean = false

    /**
     * Confidence level (probability, in the open range (0, 1)) of the error margins returned by
     * [getPositionErrorMargins] and [getAttitudeErrorMargins]. Default is
     * [ConfidenceFactor.DEFAULT_CONFIDENCE] (95%). The factors derived from it
     * ([errorMarginFactor], [errorMarginFactor2d] and [errorMarginFactor3d]) are computed when the
     * value is set, never per sample.
     *
     * @throws IllegalArgumentException if the value is not in the open range (0, 1) (NaN
     * included).
     */
    var errorMarginConfidence: Double = ConfidenceFactor.DEFAULT_CONFIDENCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            val perAxis = ConfidenceFactor.perAxis(value)
            val joint2d = ConfidenceFactor.joint(value, 2)
            val joint3d = ConfidenceFactor.joint(value, 3)
            synchronized(lock) {
                cachedErrorMarginFactor = perAxis
                cachedErrorMarginFactor2d = joint2d
                cachedErrorMarginFactor3d = joint3d
                field = value
            }
        }

    /**
     * Longest time, in seconds, during which the Kalman attitude filter stops correcting the tilt
     * with the accelerometer while the device moves after a rest. Zero (default) never stops it.
     *
     * The filter takes part of the acceleration of a move as tilt, and gravity then leaks into the
     * position. With a value of about 5 s the tilt of a short move is given by the gyroscope and
     * its estimated bias instead. In simulation, an arc of 0.8 m in 3 s goes from a distance error
     * of 2.5 to 6 cm, outside of its margin, to about 1 cm, inside. If the device does not rest
     * again within this time the correction is resumed, because the gyroscope drifts.
     *
     * It only has effect with [AttitudeSource.KALMAN] and when [isFilterEnabled] is `true` (the
     * rest is detected by the drift filter). It has not been validated on a device. It can be
     * changed at any time.
     *
     * It does not help the heading aiding (#81): the pause only starts after a first rest, and a
     * walk that moves from the first sample does not rest before the map alignment, so it changes
     * nothing there; a pause armed after 2 s of convergence did not improve the map yaw in
     * simulation (31 to 53° rms at 30 s against 27 to 36° without it).
     *
     * @throws IllegalArgumentException if the value is negative or not finite.
     */
    @Volatile
    var maxTiltCorrectionPauseSeconds: Double = 0.0
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0 && value.isFinite())
            field = value
        }

    /**
     * Factor `Φ⁻¹((1 + c) / 2)` that multiplies a standard deviation to obtain the margin of a
     * single axis or angle at the confidence [errorMarginConfidence] (about 1.96 for 95%).
     */
    val errorMarginFactor: Double
        get() = cachedErrorMarginFactor

    /**
     * Factor `sqrt(χ²₂⁻¹(c))` of the joint confidence ellipse (2 degrees of freedom) at the
     * confidence [errorMarginConfidence] (about 2.448 for 95%), to be used with
     * [PositionCovariance.toHorizontalAccuracy2D].
     */
    val errorMarginFactor2d: Double
        get() = cachedErrorMarginFactor2d

    /**
     * Factor `sqrt(χ²₃⁻¹(c))` of the joint confidence ellipsoid (3 degrees of freedom) at the
     * confidence [errorMarginConfidence] (about 2.795 for 95%), to be used with
     * [PositionCovariance.toAccuracy3D].
     */
    val errorMarginFactor3d: Double
        get() = cachedErrorMarginFactor3d

    /**
     * Estimated heading accuracy in radians of the last sample of the Android rotation vector
     * (`values[4]` of `Sensor.TYPE_ROTATION_VECTOR`), or `null` when the attitude source is not
     * [AttitudeSource.ROTATION_VECTOR], no sample has been received, or the sensor reports none
     * (the game rotation vector, used when [useMagnetometer] is `false`, has no heading accuracy).
     *
     * The value is given as reported by Android: its documentation only states "estimated heading
     * Accuracy (in radians) (-1 if unavailable)" and does not state which confidence level it
     * represents (it is not documented as one standard deviation, unlike `Sensor.TYPE_HEADING`,
     * which is documented at 68%), so it must not be mixed with the margins of this estimator.
     * It is `-1` when Android reports it as unavailable.
     */
    @Volatile
    var headingAccuracy: Float? = null
        private set

    /**
     * Indicates whether this estimator is running or not.
     */
    @Volatile
    var running: Boolean = false
        private set

    /**
     * Calibration applied to the measurements, or `null` (default) to use them as reported by
     * Android. Setting it corrects the measurements of the pose processor and of the attitude
     * processors with [CalibrationResult.toMeasurementCorrector] and, when the result carries a
     * noise profile, derives the drift filter and stationarity detector settings from it unless
     * they were given explicitly at construction (settings passed by the caller are kept even
     * when they equal the defaults). Setting `null` restores the settings given at construction.
     *
     * The noise profile also gives the noise of the Kalman attitude filter of
     * [AttitudeSource.KALMAN] (see *Calibration* in the class documentation); without one, or with
     * `null`, the filter has its default noise values.
     *
     * The pose processor and the Kalman attitude filter are rebuilt, so the pose and attitude
     * estimated so far are discarded; they are reset by [start] anyway.
     *
     * Each sensor is corrected only when the result has a block for it; the others keep the
     * compensation Android reports. The result must have been solved with the sensor types this
     * estimator uses (see [CalibrationResult.requireSensorTypes]); the magnetometer is not checked
     * with [AttitudeSource.ROTATION_VECTOR] or when [useMagnetometer] is `false`, which do not
     * use it, and its block, if any, is never applied to the attitude processors then.
     *
     * @throws IllegalStateException if set while the estimator is [running].
     * @throws IllegalArgumentException if a calibrated sensor was solved with another sensor type.
     */
    var calibration: CalibrationResult? = null
        @Throws(IllegalStateException::class, IllegalArgumentException::class)
        set(value) {
            check(!running) { "calibration cannot be changed while the estimator is running" }
            value?.requireSensorTypes(
                accelerometerSensorType,
                gyroscopeSensorType,
                if (!useMagnetometer || attitudeSource == AttitudeSource.ROTATION_VECTOR) {
                    null
                } else {
                    magnetometerSensorType
                }
            )
            synchronized(lock) {
                field = value
                applyCalibration(value)
            }
        }

    /** Drift filter settings given at construction. */
    private val configuredFilterSettings: PoseFilterSettings? = poseFilterSettings

    /** Stationarity detector settings given at construction. */
    private val configuredDetectorSettings: StationarityDetectorSettings =
        stationarityDetectorSettings

    /** Value of [mapFrame], also written when the pose processor creates a geo-reference. */
    @Volatile
    private var currentMapFrame: MapFrame = MapFrame()

    /**
     * Map frame of the external measurements and of the map outputs ([getMapPosition],
     * [getMapVelocity], [getMapHeading], [PositionFrame.MAP]) and of the global outputs
     * ([getGlobalPosition]). It is applied under the lock that guards the samples, so a change
     * never interleaves with one.
     *
     * With [ExternalMeasurementSettings.createGeoReferenceFromFirstFix] and a frame without
     * geo-reference, the first global position fix that can be used replaces it with a
     * geo-referenced frame, on the sensor thread. Reading the property then returns the created
     * frame, already from [externalMeasurementListener] when it is notified of that fix. The frame
     * is kept by [start] and by a change of [calibration], so the following runs use the same
     * map. To keep the map across instances of the estimator, store the four values of its
     * [MapFrame.geoReference] ([com.irurueta.android.navigation.inertial.processors.external.MapGeoReference]),
     * together with [MapFrame.yDown] and [MapFrame.floorHeightMeters], and set the property with
     * them. Setting a frame without geo-reference lets a global fix create another one, but only
     * while [headingAidingState] is [HeadingAidingState.UNALIGNED], that is, after the next
     * [start]: while the aiding is aligned, global fixes are rejected with
     * `MeasurementStatus.REJECTED_NO_GEO_REFERENCE`.
     *
     * With [ExternalMeasurementSettings.reanchoringDistanceMeters] the origin of a created map
     * moves with the device (see [reanchoringListener]) and this property returns the moved
     * map. **The library owns and reuses those instances**: a frame read from here, and its
     * geo-reference, keep their values until the next move and are overwritten by the one after
     * it, on the sensor thread. Do not hold them; copy the values, or take the ones given to the
     * listener.
     */
    var mapFrame: MapFrame
        get() = currentMapFrame
        set(value) {
            synchronized(lock) {
                currentMapFrame = value
                poseProcessor.mapFrame = value
            }
        }

    /**
     * Pose of the start frame of the estimator in the map (see [MapAlignment]). Reading returns a
     * copy; writing copies the given instance under the lock that guards the samples.
     *
     * Without [headingAidingSettings] it is only an input. With them it is also an output: once
     * [headingAidingState] is not [HeadingAidingState.UNALIGNED], reading returns the alignment
     * estimated by the pose processor. Writing gives a new alignment of the caller, the one that
     * is restored by every [start] (the start frame changes with it, so an estimated alignment
     * is discarded then) and when the pose processor is rebuilt ([calibration]). Writing while
     * the state is [HeadingAidingState.UNALIGNED] also restarts the coarse initialisation without
     * the fixes stored so far, and the written values are later replaced by the estimated ones;
     * writing once aligned replaces the estimated alignment and keeps the state. An alignment
     * known beforehand is only trusted, and never estimated, with
     * [HeadingAidingSettings.alignmentKnown]: set it here before [start].
     */
    var mapAlignment: MapAlignment
        get() = synchronized(lock) { MapAlignment().copyFrom(alignment) }
        set(value) {
            synchronized(lock) {
                callerAlignment.copyFrom(value)
                alignment.copyFrom(value)
                // assigning tells the processor that the values are those of the caller
                poseProcessor.mapAlignment = alignment
            }
        }

    /**
     * State of the heading aiding (see *Heading aiding* in the class documentation), read under
     * the lock that guards the samples. Always [HeadingAidingState.UNALIGNED] without
     * [headingAidingSettings].
     */
    val headingAidingState: HeadingAidingState
        get() = synchronized(lock) { poseProcessor.headingAidingState }

    /**
     * Number of external measurements dropped because the queue was full.
     */
    val externalDroppedCount: Long
        get() = synchronized(lock) { poseProcessor.externalDroppedCount }

    /**
     * Number of external measurements older than the history window.
     */
    val externalStaleCount: Long
        get() = synchronized(lock) { poseProcessor.externalStaleCount }

    /**
     * Number of external measurements rejected as not valid or not ready.
     */
    val externalInvalidCount: Long
        get() = synchronized(lock) { poseProcessor.externalInvalidCount }

    /**
     * Number of external measurements accepted and offered to the updater.
     */
    val externalProcessedCount: Long
        get() = synchronized(lock) { poseProcessor.externalProcessedCount }

    /**
     * Number of position fixes, since the last reset, applied to the filter by the built-in
     * updater, those applied with an inflated noise included and re-initialisations
     * ([reinitialisationCount]) excluded. Fixes handled by a caller-supplied updater are not
     * counted.
     */
    val appliedFixCount: Int
        get() = synchronized(lock) { poseProcessor.appliedFixCount }

    /**
     * Number of position fixes, since the last reset, dropped by the gate
     * ([PositionFixGateAction.REJECT]). The gate applies only to fixes handled by the built-in
     * updater, not to a caller-supplied updater.
     */
    val rejectedFixCount: Int
        get() = synchronized(lock) { poseProcessor.rejectedFixCount }

    /**
     * Number of position fixes, since the last reset, that failed the gate and were applied with
     * an inflated noise ([PositionFixGateAction.INFLATE]). Only fixes handled by the built-in
     * updater are gated, not those of a caller-supplied updater.
     */
    val inflatedFixCount: Int
        get() = synchronized(lock) { poseProcessor.inflatedFixCount }

    /**
     * Number of ranges, since the last reset, dropped by the gate
     * ([PoseFilterSettings.rangeGateAction] equal to [PositionFixGateAction.REJECT]). The gate
     * applies only to ranges handled by the built-in updater, not to a caller-supplied updater.
     */
    val rejectedRangeCount: Int
        get() = synchronized(lock) { poseProcessor.rejectedRangeCount }

    /**
     * Number of ranges, since the last reset, that failed the gate and were applied with an
     * inflated noise ([PositionFixGateAction.INFLATE]).
     */
    val inflatedRangeCount: Int
        get() = synchronized(lock) { poseProcessor.inflatedRangeCount }

    /**
     * Number of ranges, since the last reset, that the built-in updater did not use: received
     * while the heading aiding is [HeadingAidingState.UNALIGNED] (always without heading aiding),
     * with [PoseFilterSettings.rangeUpdateMode] equal to [RangeUpdateMode.FIXES], too close to
     * the located point or with an unusable innovation or variance.
     */
    val ignoredRangeCount: Int
        get() = synchronized(lock) { poseProcessor.ignoredRangeCount }

    /**
     * Number of times, since the last reset, that the covariance of the filter was made large
     * again because the gate dropped ranges of several access points
     * ([PoseFilterSettings.rangeReinitialisationCount]).
     */
    val rangeReinitialisationCount: Int
        get() = synchronized(lock) { poseProcessor.rangeReinitialisationCount }

    /**
     * Number of position fixes, since the last reset, skipped because their timestamp is closer
     * than [PoseFilterSettings.minPositionFixIntervalSeconds] to that of the last applied fix of
     * the same source.
     * Only fixes handled by the built-in updater are counted, not those of a caller-supplied
     * updater.
     */
    val skippedFixCount: Int
        get() = synchronized(lock) { poseProcessor.skippedFixCount }

    /**
     * Number of times, since the last reset, the position was replaced by a fix after
     * [PoseFilterSettings.positionFixReinitialisationCount] consecutive rejections of the gate.
     * Only fixes handled by the built-in updater are gated, not those of a caller-supplied
     * updater.
     */
    val reinitialisationCount: Int
        get() = synchronized(lock) { poseProcessor.reinitialisationCount }

    /**
     * State of the floor (constant height) constraint, see
     * [PoseFilterSettings.floorConstraintEnabled] and [LocalPoseProcessor.floorConstraintState].
     */
    val floorConstraintState: FloorConstraintState
        get() = synchronized(lock) { poseProcessor.floorConstraintState }

    /**
     * Number of vertical position updates of the floor constraint applied since the last reset.
     */
    val floorUpdateCount: Int
        get() = synchronized(lock) { poseProcessor.floorUpdateCount }

    /**
     * Number of vertical position updates of the floor constraint dropped by the gate since the
     * last reset.
     */
    val rejectedFloorUpdateCount: Int
        get() = synchronized(lock) { poseProcessor.rejectedFloorUpdateCount }

    /**
     * Time, in seconds and since the last reset, that the floor constraint has been suspended.
     */
    val suspendedSeconds: Double
        get() = synchronized(lock) { poseProcessor.suspendedSeconds }

    /**
     * Number of steps counted as walking since the last reset, or 0 without [pedestrianSettings].
     * Read under the lock that guards the samples.
     */
    val stepCount: Int
        get() = synchronized(lock) { poseProcessor.stepCount }

    /**
     * Activity recognised by the pedestrian dead reckoning, or [ActivityState.UNKNOWN] without
     * [pedestrianSettings]. Read under the lock that guards the samples.
     */
    val activityState: ActivityState
        get() = synchronized(lock) { poseProcessor.activityState }

    /**
     * Number of pedestrian updates applied to the filter since the last reset. Read under the lock
     * that guards the samples.
     */
    val pedestrianUpdateCount: Int
        get() = synchronized(lock) { poseProcessor.pedestrianUpdateCount }

    /**
     * Number of pedestrian updates dropped by the gate since the last reset. Read under the lock
     * that guards the samples.
     */
    val rejectedPedestrianUpdateCount: Int
        get() = synchronized(lock) { poseProcessor.rejectedPedestrianUpdateCount }

    /**
     * Current constant term `c0` of the step length, in meters, or `NaN` without
     * [pedestrianSettings]. With [PedestrianSettings.estimateStepLength] it is calibrated with the
     * position fixes. A reset or a new start returns it to its initial value: to use a calibration
     * in a later walk, save it with [stepLengthOffsetVariance] and give both to
     * [com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings]. Read under
     * the lock that guards the samples.
     */
    val stepLengthOffset: Double
        get() = synchronized(lock) { poseProcessor.stepLengthOffset }

    /**
     * Current variance of [stepLengthOffset], in m², or `NaN` without [pedestrianSettings]. Read
     * under the lock that guards the samples.
     */
    val stepLengthOffsetVariance: Double
        get() = synchronized(lock) { poseProcessor.stepLengthOffsetVariance }

    /**
     * Current boresight angle (from the device heading to the walking direction), in radians, or
     * `NaN` without [pedestrianSettings]. It can be given to a later walk with
     * [com.irurueta.android.navigation.inertial.processors.pose.pdr.BoresightSettings]. Read under
     * the lock that guards the samples.
     */
    val boresightAngle: Double
        get() = synchronized(lock) { poseProcessor.boresightAngle }

    /**
     * Current standard deviation of [boresightAngle], in radians, or `NaN` without
     * [pedestrianSettings]. Read under the lock that guards the samples.
     */
    val boresightStandardDeviation: Double
        get() = synchronized(lock) { poseProcessor.boresightStandardDeviation }

    /**
     * Listener notified of every processed external measurement, accepted or rejected. It is
     * called on the sensor thread, with a reused result, while samples are being processed.
     */
    @Volatile
    var externalMeasurementListener: OnExternalMeasurementProcessedListener? = null

    /**
     * Listener notified once per re-initialisation of the position by a fix and of the covariance
     * by rejected ranges (see [OnReinitialisationListener]), or `null` (default).
     *
     * It is called on the sensor thread, while a sample is being processed and holding the lock
     * of this estimator. The getters of this estimator can be called from inside it without
     * deadlock and return current values (new displacement, map and global positions and
     * covariance); do not block there waiting for another thread that uses this estimator. It is
     * called before [externalMeasurementListener] receives the measurement that caused it and
     * before [poseAvailableListener] receives the pose of the sample, which still has the old
     * position: a jump of the position reaches the published pose with the next sample.
     */
    @Volatile
    var reinitialisationListener: OnReinitialisationListener? = null

    /**
     * Listener notified once per re-anchoring, that is, per move of the origin of a map created
     * by the library (see [LocalPoseProcessor.reanchoringListener] and
     * [ExternalMeasurementSettings.reanchoringDistanceMeters]), or `null` (default). Global
     * positions are continuous across a move; the pose, the local displacements and the map
     * coordinates jump, [mapFrame] and [mapAlignment] change and measurements submitted
     * afterwards in map coordinates are read in the new map.
     *
     * It is called on the sensor thread, while a sample is being processed and holding the lock
     * of this estimator, after the move: the getters of this estimator can be called from inside
     * it and already refer to the new map. The processor it is given is the internal one of this
     * estimator, use the getters of the estimator instead. [poseAvailableListener] receives the
     * pose of that sample afterwards, already in the new frame, so the jump of the published pose
     * is reported here before it is delivered. Do not block in this listener waiting for another
     * thread that uses this estimator.
     */
    @Volatile
    var reanchoringListener: OnReanchoringListener? = null

    /**
     * Number of re-anchorings since the last [start]. It is zero again after a change of
     * [calibration], which keeps the moved map. Read under the lock that guards the samples.
     */
    val reanchoringCount: Int
        get() = synchronized(lock) { poseProcessor.reanchoringCount }

    /**
     * Whether the device is within the range of the plane of [mapFrame] (see
     * [LocalPoseProcessor.mapPlaneStatus]). Read under the lock that guards the samples.
     */
    val mapPlaneStatus: MapPlaneStatus
        get() = synchronized(lock) { poseProcessor.mapPlaneStatus }

    /**
     * Updater offered every accepted external measurement with its aligned innovation. It is
     * called on the sensor thread.
     */
    @Volatile
    var externalMeasurementUpdater: ExternalMeasurementUpdater? = null

    /**
     * Alignment shared with the pose processor, guarded by [lock]. With heading aiding the
     * processor writes the estimated alignment into it.
     */
    private val alignment = MapAlignment()

    /**
     * Alignment last given by the caller through [mapAlignment] (the identity when none), in the
     * current map (a re-anchoring converts it), guarded by [lock]. A new pose processor starts from it, because [alignment] may hold the
     * estimate of the processor it replaces.
     */
    private val callerAlignment = MapAlignment()

    /** Forwards to [externalMeasurementListener], so that it can change after construction. */
    private val externalListenerForwarder =
        OnExternalMeasurementProcessedListener { externalMeasurementListener?.onProcessed(it) }

    /** Forwards to [reinitialisationListener], so that it can change after construction. */
    private val reinitialisationListenerForwarder = object : OnReinitialisationListener {
        override fun onPositionReinitialised(
            timestampNs: Long,
            sourceId: Int,
            profile: Int,
            deltaNorthMeters: Double,
            deltaEastMeters: Double,
            deltaDownMeters: Double
        ) {
            reinitialisationListener?.onPositionReinitialised(
                timestampNs,
                sourceId,
                profile,
                deltaNorthMeters,
                deltaEastMeters,
                deltaDownMeters
            )
        }

        override fun onRangeCovarianceReinitialised(
            timestampNs: Long,
            sourceId: Int,
            positionStandardDeviationMeters: Double
        ) {
            reinitialisationListener?.onRangeCovarianceReinitialised(
                timestampNs,
                sourceId,
                positionStandardDeviationMeters
            )
        }
    }

    /**
     * Keeps [mapFrame] and [callerAlignment] on the map of a re-anchoring and then forwards to [reanchoringListener],
     * so that it can change after construction.
     */
    private val reanchoringListenerForwarder = object : OnReanchoringListener {
        override fun onReanchored(
            processor: LocalPoseProcessor,
            timestampNs: Long,
            latitudeRadians: Double,
            longitudeRadians: Double,
            heightMeters: Double,
            previousLatitudeRadians: Double,
            previousLongitudeRadians: Double,
            previousHeightMeters: Double
        ) {
            currentMapFrame = processor.mapFrame
            processor.getCallerAlignment(callerAlignment)
            reanchoringListener?.onReanchored(
                processor,
                timestampNs,
                latitudeRadians,
                longitudeRadians,
                heightMeters,
                previousLatitudeRadians,
                previousLongitudeRadians,
                previousHeightMeters
            )
        }
    }

    /** Forwards to [externalMeasurementUpdater], so that it can change after construction. */
    private val externalUpdaterForwarder = ExternalMeasurementUpdater { innovation, m, state, t ->
        externalMeasurementUpdater?.update(innovation, m, state, t) ?: false
    }

    /** Measurement reused by [submitPositionFix] on each submitting thread. */
    private val fixScratch = ThreadLocal.withInitial { PositionFixMeasurement() }

    /**
     * Measurement reused by [submitGeodeticPositionFix], [submitEcefPositionFix] and
     * [submitLocationFix] on each submitting thread.
     */
    private val globalFixScratch = ThreadLocal.withInitial { GlobalPositionFixMeasurement() }

    /**
     * Converter reused by [submitLocationFix] on each submitting thread, since it is not thread
     * safe.
     */
    private val locationConverterScratch =
        ThreadLocal.withInitial { LocationPositionFixConverter() }

    /** Measurement reused by [submitRange] on each submitting thread. */
    private val rangeScratch = ThreadLocal.withInitial { RangeMeasurement() }

    /**
     * Processor integrating the accelerometer with the attitude of the selected source and, when
     * [poseFilterSettings] is given, bounding the drift with its error-state Kalman filter and
     * stationarity detector. It holds its own copy of the initial location, and the detector
     * settings carry another one when they bring no gravity of their own.
     */
    @Volatile
    private var poseProcessor: LocalPoseProcessor = createPoseProcessor(
        initialLocation,
        initialVelocity,
        poseFilterSettings,
        stationarityDetectorSettings
    )

    /**
     * Guards the state of the processors, which is written on the collector thread by every
     * sample and may be reset or read from other threads.
     */
    private val lock = Any()

    /**
     * Cached factor of the margin of a single axis, see [errorMarginFactor].
     */
    @Volatile
    private var cachedErrorMarginFactor = ConfidenceFactor.perAxis(ConfidenceFactor.DEFAULT_CONFIDENCE)

    /**
     * Cached factor of the confidence ellipse, see [errorMarginFactor2d].
     */
    @Volatile
    private var cachedErrorMarginFactor2d = ConfidenceFactor.joint(ConfidenceFactor.DEFAULT_CONFIDENCE, 2)

    /**
     * Cached factor of the confidence ellipsoid, see [errorMarginFactor3d].
     */
    @Volatile
    private var cachedErrorMarginFactor3d = ConfidenceFactor.joint(ConfidenceFactor.DEFAULT_CONFIDENCE, 3)

    /**
     * Instance reused to deliver the attitude covariance to [uncertaintyListener] and to derive
     * attitude margins.
     */
    private val attitudeCovariance = AttitudeCovariance()

    /**
     * Instance reused to deliver the distance to [distanceListener].
     */
    private val distanceEstimate = DistanceEstimate()

    /**
     * Timestamp of the last notification to [distanceListener], or [Long.MIN_VALUE] when none was
     * made for the current segment. Guarded by [lock].
     */
    private var lastDistanceNotification = Long.MIN_VALUE

    /**
     * Instance reused to deliver the position covariance to [uncertaintyListener] and to derive
     * position margins.
     */
    private val positionCovariance = PositionCovariance()

    /**
     * Converts the Android rotation vector to NED. Only created for
     * [AttitudeSource.ROTATION_VECTOR].
     */
    private val rotationVectorProcessor: AttitudeProcessor? =
        if (attitudeSource == AttitudeSource.ROTATION_VECTOR) AttitudeProcessor() else null

    /**
     * Magnetic declination applied to the attitude of the rotation vector, in radians (positive
     * when magnetic north is east of true north). It is evaluated once with the World Magnetic
     * Model at the initial location, and it is zero for the other attitude sources, without an
     * initial location, when [useWorldMagneticModel] is `false` or when [useMagnetometer] is `false`.
     */
    internal val rotationVectorDeclination: Double =
        if (useMagnetometer && attitudeSource == AttitudeSource.ROTATION_VECTOR &&
            useWorldMagneticModel && initialLocation != null
        ) {
            val position = initialLocation.toNEDPosition()
            val estimator = worldMagneticModel?.let { WMMEarthMagneticFluxDensityEstimator(it) }
                ?: WMMEarthMagneticFluxDensityEstimator()
            estimator.getDeclination(
                position.latitude, position.longitude, position.height, timestamp ?: Date()
            )
        } else {
            0.0
        }

    /**
     * Rotation about the down axis of the navigation frame by [rotationVectorDeclination], or
     * `null` when there is no declination to apply.
     */
    private val declinationRotation: Quaternion? =
        if (rotationVectorDeclination != 0.0) {
            Quaternion(
                cos(0.5 * rotationVectorDeclination),
                0.0,
                0.0,
                sin(0.5 * rotationVectorDeclination)
            )
        } else {
            null
        }

    /**
     * Rotation vector attitude referred to true north, reused between samples.
     */
    private val trueNorthAttitude = Quaternion()

    /**
     * Complementary attitude filter with its own copy of the initial location. Only created for
     * [AttitudeSource.COMPLEMENTARY].
     */
    private val complementaryProcessor: ComplementaryAttitudeProcessor? =
        if (attitudeSource == AttitudeSource.COMPLEMENTARY) {
            val processor = ComplementaryAttitudeProcessor(
                if (useMagnetometer) {
                    ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
                } else {
                    ComplementaryAttitudeProcessor.Mode.TILT_ONLY
                }
            )
            processor.tiltTimeConstant = tiltTimeConstant
            processor.stepType = stepType
            processor.accelerationGate = accelerationGate
            processor.location = initialLocation?.let { Location(it) }
            if (useMagnetometer) {
                processor.headingTimeConstant = headingTimeConstant
                processor.magnetometerNormTolerance = magnetometerNormTolerance
                processor.currentDate = timestamp
                processor.worldMagneticModel = worldMagneticModel
                processor.useWorldMagneticModel = useWorldMagneticModel && initialLocation != null
            }
            processor
        } else {
            null
        }

    /**
     * Kalman attitude filter with its own copy of the initial location. Only created for
     * [AttitudeSource.KALMAN]. Its noise values are constructor values of the processor, so it is
     * built again when [calibration] changes. Guarded by [lock].
     */
    private var kalmanProcessor: KalmanAbsoluteAttitudeProcessor? = createKalmanProcessor(null)

    /**
     * Decides when the tilt correction of [kalmanProcessor] is paused, see
     * [maxTiltCorrectionPauseSeconds]. Guarded by [lock].
     */
    private val tiltCorrectionPause = TiltCorrectionPause()

    /**
     * Collector of the Android rotation vector (the game rotation vector when [useMagnetometer] is
     * `false`), the accelerometer and the gyroscope. Only created for
     * [AttitudeSource.ROTATION_VECTOR].
     */
    private val rotationVectorCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
        if (attitudeSource == AttitudeSource.ROTATION_VECTOR) {
            AttitudeAccelerometerAndGyroscopeSyncedSensorCollector(
                context,
                attitudeSensorType = if (useMagnetometer) {
                    AttitudeSensorType.ABSOLUTE_ATTITUDE
                } else {
                    AttitudeSensorType.RELATIVE_ATTITUDE
                },
                accelerometerSensorType = accelerometerSensorType,
                gyroscopeSensorType = gyroscopeSensorType,
                attitudeSensorDelay = sensorDelay,
                accelerometerSensorDelay = sensorDelay,
                gyroscopeSensorDelay = sensorDelay,
                accuracyChangedListener = { _, type, accuracy -> notifyAccuracy(type, accuracy) },
                measurementListener = { _, measurement -> processRotationVector(measurement) }
            )
        } else {
            null
        }

    /**
     * Collector of the accelerometer, the gyroscope and the magnetometer. Only created for the
     * fused sources ([AttitudeSource.COMPLEMENTARY] and [AttitudeSource.KALMAN]) when
     * [useMagnetometer] is `true`.
     */
    private val fusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
        if (useMagnetometer && attitudeSource != AttitudeSource.ROTATION_VECTOR) {
            AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector(
                context,
                accelerometerSensorType = accelerometerSensorType,
                gyroscopeSensorType = gyroscopeSensorType,
                magnetometerSensorType = magnetometerSensorType,
                accelerometerSensorDelay = sensorDelay,
                gyroscopeSensorDelay = sensorDelay,
                magnetometerSensorDelay = sensorDelay,
                accuracyChangedListener = { _, type, accuracy -> notifyAccuracy(type, accuracy) },
                measurementListener = { _, measurement -> processFused(measurement) }
            )
        } else {
            null
        }

    /**
     * Collector of the accelerometer and the gyroscope, which never requests the magnetometer.
     * Only created for the fused sources ([AttitudeSource.COMPLEMENTARY] and
     * [AttitudeSource.KALMAN]) when [useMagnetometer] is `false`.
     */
    private val fusedWithoutMagnetometerCollector: AccelerometerAndGyroscopeSyncedSensorCollector? =
        if (!useMagnetometer && attitudeSource != AttitudeSource.ROTATION_VECTOR) {
            AccelerometerAndGyroscopeSyncedSensorCollector(
                context,
                accelerometerSensorType = accelerometerSensorType,
                gyroscopeSensorType = gyroscopeSensorType,
                accelerometerSensorDelay = sensorDelay,
                gyroscopeSensorDelay = sensorDelay,
                accuracyChangedListener = { _, type, accuracy -> notifyAccuracy(type, accuracy) },
                measurementListener = { _, measurement ->
                    processFusedWithoutMagnetometer(measurement)
                }
            )
        } else {
            null
        }

    /**
     * Starts this estimator.
     *
     * The pose, the attitude filter, the drift filter (covariance, bias estimates and attitude
     * correction) and the window of the stationarity detector are reset before the sensors are
     * started, so the estimation begins again at the configured initial location and velocity,
     * whatever a previous run estimated.
     *
     * @param startTimestamp monotonically increasing timestamp when the collector starts. If not
     * provided the system clock is used, otherwise the value can be provided to sync multiple
     * sensor collector instances.
     * @return `true` if the estimator successfully started, `false` otherwise (for example when a
     * required sensor is not available).
     * @throws IllegalStateException if the estimator is already running.
     */
    @Throws(IllegalStateException::class)
    fun start(startTimestamp: Long = SystemClock.elapsedRealtimeNanos()): Boolean {
        check(!running) { "estimator is already running" }

        reset()
        running = rotationVectorCollector?.start(startTimestamp)
            ?: fusedCollector?.start(startTimestamp)
            ?: fusedWithoutMagnetometerCollector?.start(startTimestamp) ?: false
        return running
    }

    /**
     * Marks the last processed sample as the start of a segment whose distance and path length are
     * estimated (see [getDistance]). A segment that is already open is restarted. Does nothing
     * (returns `false`) without [distanceSettings] or before the first sample.
     *
     * @return `true` when the start was marked, `false` otherwise.
     */
    fun markDistanceStart(): Boolean {
        return synchronized(lock) {
            lastDistanceNotification = Long.MIN_VALUE
            poseProcessor.markDistanceStart()
        }
    }

    /**
     * Marks the last processed sample as the end of the segment. The values stay available through
     * [getDistance] until [clearDistance] or a restart.
     *
     * @return `true` when the end was marked, `false` when there is no distance estimation, the
     * start was not marked or the end is already marked.
     */
    fun markDistanceEnd(): Boolean {
        return synchronized(lock) { poseProcessor.markDistanceEnd() }
    }

    /**
     * Discards the segment (marks, path length and cloned states). Does nothing when there is no
     * segment.
     */
    fun clearDistance() {
        synchronized(lock) { poseProcessor.clearDistance() }
    }

    /**
     * Gets the distance and the path length of the segment between the marks (or up to the current
     * position while the end is not marked), with their variances. It can be called from any
     * thread and sees the state of a complete sample.
     *
     * @param result instance where the estimate is stored.
     * @return `true` when [result] was filled, `false` when there is no distance estimation or no
     * start mark ([result] is untouched).
     * @see LocalPoseProcessor.getDistance
     */
    fun getDistance(result: DistanceEstimate): Boolean {
        return synchronized(lock) { poseProcessor.getDistance(result) }
    }

    /**
     * Submits a position fix expressed in the map frame ([mapFrame], [mapAlignment]). It can be
     * called from any thread: the fix is copied into a queue without taking the lock of the
     * estimator, so it never waits for sample processing, and it is applied on the sensor thread
     * right after the first sample not older than [timestampNs], compared with the state the
     * device had at [timestampNs] (a result that arrives late does not bias the innovation).
     *
     * [timestampNs] must be in the clock of the samples, `SystemClock.elapsedRealtimeNanos` (also
     * the base of Wi-Fi RTT ranging results: use their `rangingTimestampMillis` only after
     * converting it to that base, for example by adding the offset between
     * `SystemClock.elapsedRealtime()` and the timestamp base of the library that produced it, times
     * 1,000,000). Replacing the pose processor (see [calibration]) keeps queued measurements.
     *
     * @param timestampNs time of the fix in nanoseconds.
     * @param x map x coordinate in meters.
     * @param y map y coordinate in meters.
     * @param covariance covariance in the map axes (m²) with positive diagonal, as a 3x3 matrix or
     * as the 2x2 horizontal matrix that a two-dimensional position estimator gives; a 2D fix uses
     * the upper-left 2x2 block. It is copied.
     * @param height height above the floor in meters, or `NaN` (default) for a 2D fix.
     * @param sourceId caller defined identifier of the source of the fix.
     * @param profile number chosen by the caller to tell apart kinds of fix, 0 (default) or
     * positive, with no meaning about the technology (see [PositionFixMeasurement.profile]).
     * @return `true` if queued, `false` when there is no [externalSettings], no sample has been
     * processed, the fix is not valid or its timestamp is too far in the future.
     * @throws IllegalArgumentException if [covariance] is neither 2x2 nor 3x3, or if [profile]
     * is negative.
     */
    @JvmOverloads
    fun submitPositionFix(
        timestampNs: Long,
        x: Double,
        y: Double,
        covariance: Matrix,
        height: Double = Double.NaN,
        sourceId: Int = 0,
        profile: Int = 0
    ): Boolean {
        if (externalSettings == null) {
            return false
        }
        val fix = fixScratch.get() ?: return false
        fix.set(timestampNs, sourceId, x, y, height, covariance)
        fix.setProfile(profile)
        return poseProcessor.enqueue(fix)
    }

    /**
     * Submits a position fix object. See the primitive overload.
     *
     * @param measurement fix to copy.
     * @return `true` if queued.
     */
    fun submitPositionFix(measurement: PositionFixMeasurement): Boolean =
        poseProcessor.enqueue(measurement)

    /**
     * Submits a position fix object in global coordinates, geodetic or ECEF, as given by a GNSS
     * receiver for example. It is converted to a fix of [mapFrame] on the sensor thread, so the
     * map needs a geo-reference, or [ExternalMeasurementSettings.createGeoReferenceFromFirstFix]
     * (see [LocalPoseProcessor.enqueue]). Thread safety, clock and handling are those of the map
     * fix overload.
     *
     * @param measurement fix to copy.
     * @return `true` if queued, `false` when there is no [externalSettings], no sample has been
     * processed, the fix is not valid or its timestamp is too far in the future.
     */
    fun submitPositionFix(measurement: GlobalPositionFixMeasurement): Boolean =
        poseProcessor.enqueue(measurement)

    /**
     * Submits a position fix in geodetic coordinates. See the object overload of
     * [submitPositionFix] for global fixes.
     *
     * @param timestampNs time of the fix in nanoseconds, on the clock of the samples.
     * @param latitudeRadians latitude, in radians.
     * @param longitudeRadians longitude, in radians.
     * @param covariance covariance along [covarianceAxes] in m², as a 3x3 matrix, or as the 2x2
     * (north, east) matrix of a fix without height with NED axes. It is copied.
     * @param heightMeters height above the WGS84 ellipsoid in meters, or `NaN` (default) for a
     * horizontal-only fix.
     * @param sourceId caller defined identifier of the source of the fix.
     * @param covarianceAxes axes of [covariance], NED (at the map origin) by default.
     * @param profile number chosen by the caller to tell apart kinds of fix, 0 (default) or
     * positive, with no meaning about the technology.
     * @return `true` if queued.
     * @throws IllegalArgumentException if [covariance] has a size that is not accepted,
     * or if [profile] is negative.
     */
    @JvmOverloads
    @Throws(IllegalArgumentException::class)
    fun submitGeodeticPositionFix(
        timestampNs: Long,
        latitudeRadians: Double,
        longitudeRadians: Double,
        covariance: Matrix,
        heightMeters: Double = Double.NaN,
        sourceId: Int = 0,
        covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.NED,
        profile: Int = 0
    ): Boolean {
        if (externalSettings == null) {
            return false
        }
        val fix = globalFixScratch.get() ?: return false
        fix.setGeodetic(
            timestampNs,
            sourceId,
            latitudeRadians,
            longitudeRadians,
            covariance,
            heightMeters,
            covarianceAxes
        )
        fix.setProfile(profile)
        return poseProcessor.enqueue(fix)
    }

    /**
     * Submits a position fix in ECEF coordinates. See the object overload of [submitPositionFix]
     * for global fixes.
     *
     * @param timestampNs time of the fix in nanoseconds, on the clock of the samples.
     * @param x ECEF x coordinate, in meters.
     * @param y ECEF y coordinate, in meters.
     * @param z ECEF z coordinate, in meters.
     * @param covariance covariance along [covarianceAxes] in m², as a 3x3 matrix, or as the 2x2
     * (north, east) matrix of a horizontal-only fix with NED axes. It is copied.
     * @param sourceId caller defined identifier of the source of the fix.
     * @param horizontalOnly `true` when the height of the position carries no information.
     * @param covarianceAxes axes of [covariance], ECEF by default.
     * @param profile number chosen by the caller to tell apart kinds of fix, 0 (default) or
     * positive, with no meaning about the technology.
     * @return `true` if queued.
     * @throws IllegalArgumentException if [covariance] has a size that is not accepted,
     * or if [profile] is negative.
     */
    @JvmOverloads
    @Throws(IllegalArgumentException::class)
    fun submitEcefPositionFix(
        timestampNs: Long,
        x: Double,
        y: Double,
        z: Double,
        covariance: Matrix,
        sourceId: Int = 0,
        horizontalOnly: Boolean = false,
        covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.ECEF,
        profile: Int = 0
    ): Boolean {
        if (externalSettings == null) {
            return false
        }
        val fix = globalFixScratch.get() ?: return false
        fix.setEcef(
            timestampNs,
            sourceId,
            x,
            y,
            z,
            covariance,
            covarianceAxes,
            horizontalOnly
        )
        fix.setProfile(profile)
        return poseProcessor.enqueue(fix)
    }

    /**
     * Submits an Android [Location] as a geodetic position fix.
     *
     * The location can come from any provider (GNSS, network, fused or the application itself)
     * and this method can be called from any thread, with the same non-blocking queue as the
     * object overload of [submitPositionFix] for global fixes. It is turned into a fix by a
     * [LocationPositionFixConverter], which documents how the position and its covariance are
     * obtained: the horizontal accuracy is read as the radius holding the true position with a
     * probability of 0.68, and the fix has a height only when the location has an altitude and a
     * positive vertical accuracy.
     *
     * The time of the fix is [Location.getElapsedRealtimeNanos], not the wall clock of
     * [Location.getTime]. The samples must be on that clock, `SystemClock.elapsedRealtimeNanos`.
     * This was checked on one device (a Pixel 7a with Android 17, one run): the locations and the
     * `SensorEvent.timestamp` values were both on the elapsed realtime clock, so no correction was
     * needed there. Other devices have not been checked.
     *
     * Why a location cannot be used is returned also without [externalSettings].
     *
     * @param location location to submit. It is not modified or kept.
     * @param sourceId caller defined identifier of the source of the fix.
     * @param profile number chosen by the caller to tell apart kinds of fix, 0 (default) or
     * positive, with no meaning about the technology.
     * @return [LocationFixStatus.USABLE] if the fix was queued. Otherwise, the first problem found
     * with the location, and nothing is queued. A usable location gives
     * [LocationFixStatus.NOT_QUEUED] when there is no [externalSettings], no sample has been
     * processed, the fix is not valid or its timestamp is too far in the future. A queued fix can
     * still be rejected when it is processed (see [externalMeasurementListener]).
     * @throws IllegalArgumentException if [profile] is negative.
     */
    @JvmOverloads
    @Throws(IllegalArgumentException::class)
    fun submitLocationFix(
        location: Location,
        sourceId: Int = 0,
        profile: Int = 0
    ): LocationFixStatus {
        val converter = locationConverterScratch.get() ?: return LocationFixStatus.NOT_QUEUED
        val fix = globalFixScratch.get() ?: return LocationFixStatus.NOT_QUEUED
        val status = converter.convert(location, fix, sourceId, profile)
        if (status != LocationFixStatus.USABLE) {
            return status
        }
        return if (externalSettings != null && poseProcessor.enqueue(fix)) {
            LocationFixStatus.USABLE
        } else {
            LocationFixStatus.NOT_QUEUED
        }
    }

    /**
     * Submits a range to a located point expressed in the map frame. Thread safety, clock and
     * handling are those of [submitPositionFix].
     *
     * @param timestampNs time of the range in nanoseconds.
     * @param rangeMeters measured distance in meters.
     * @param rangeStandardDeviation standard deviation of the range in meters.
     * @param x map x coordinate of the located point in meters.
     * @param y map y coordinate of the located point in meters.
     * @param height height above the floor of the located point, or `NaN` when unknown.
     * @param locatedPointCovariance optional covariance of the located point in the map axes (m²),
     * as a 3x3 or a 2x2 (horizontal) matrix; zeros (exact point) when `null`. It is copied.
     * @param sourceId caller defined identifier of the located point.
     * @return `true` if queued.
     * @throws IllegalArgumentException if [locatedPointCovariance] is not `null` and is neither
     * 2x2 nor 3x3.
     */
    @JvmOverloads
    fun submitRange(
        timestampNs: Long,
        rangeMeters: Double,
        rangeStandardDeviation: Double,
        x: Double,
        y: Double,
        height: Double = Double.NaN,
        locatedPointCovariance: Matrix? = null,
        sourceId: Int = 0
    ): Boolean {
        if (externalSettings == null) {
            return false
        }
        val range = rangeScratch.get() ?: return false
        range.set(
            timestampNs, sourceId, rangeMeters, rangeStandardDeviation, x, y, height,
            locatedPointCovariance
        )
        return poseProcessor.enqueue(range)
    }

    /**
     * Submits a range object. See the primitive overload.
     *
     * @param measurement range to copy.
     * @return `true` if queued.
     */
    fun submitRange(measurement: RangeMeasurement): Boolean = poseProcessor.enqueue(measurement)

    /**
     * Sets the reference height of the floor constraint, see
     * [LocalPoseProcessor.setFloorReferenceHeight]. It is kept when the pose processor is rebuilt
     * (for example by a calibration) and by a reset, until the device leaves the floor. It has effect only when
     * [PoseFilterSettings.floorConstraintEnabled].
     *
     * @param heightMeters height above the map floor, in meters, or `null` to capture the current
     * height.
     * @return `true` if stored; `false` when [heightMeters] is not finite.
     */
    fun setFloorReferenceHeight(heightMeters: Double?): Boolean {
        if (heightMeters != null && !heightMeters.isFinite()) {
            return false
        }
        return synchronized(lock) {
            poseProcessor.setFloorReferenceHeight(heightMeters)
        }
    }

    /**
     * Reports a floor change to the floor constraint, see [LocalPoseProcessor.notifyFloorChange].
     * It can be called from any thread. Give a height only once the device is on the new floor.
     *
     * @param newReferenceHeightMeters height above the floor of the new floor, in meters, or
     * `null` to re-anchor to the height where the device settles.
     * @return `true` if queued; `false` when [newReferenceHeightMeters] is not finite.
     */
    fun notifyFloorChange(newReferenceHeightMeters: Double? = null): Boolean =
        synchronized(lock) { poseProcessor.notifyFloorChange(newReferenceHeightMeters) }

    /**
     * Gets the reference height of the floor constraint, see
     * [LocalPoseProcessor.getFloorReferenceHeight].
     *
     * @return height above the map floor in meters, or `NaN` while there is no reference.
     */
    fun getFloorReferenceHeight(): Double =
        synchronized(lock) { poseProcessor.getFloorReferenceHeight() }

    /**
     * Sets the prior of the range offset of an access point, see
     * [LocalPoseProcessor.setRangeOffsetPrior]. It has effect only when
     * [PoseFilterSettings.rangeOffsetModel] is not [RangeOffsetModel.NONE].
     *
     * @param prior prior to store (copied).
     * @return `true` if stored.
     */
    fun setRangeOffsetPrior(prior: RangeOffsetPrior): Boolean =
        synchronized(lock) { poseProcessor.setRangeOffsetPrior(prior) }

    /**
     * Fills the counts of the position fixes of one profile, see
     * [LocalPoseProcessor.getPositionFixCounts]. The counts are read at once, so they are
     * consistent with each other. Nothing is allocated.
     *
     * @param profile profile whose fixes are counted, 0 for the default one.
     * @param result receives the counts; it is not modified when `false` is returned.
     * @return `true` if the profile has counters, `false` if it is negative or beyond
     * [PoseFilterSettings.positionFixProfiles].
     */
    fun getPositionFixCounts(profile: Int, result: PositionFixCounts): Boolean =
        synchronized(lock) { poseProcessor.getPositionFixCounts(profile, result) }

    /**
     * Fills the current estimate of the range offset of an access point, see
     * [LocalPoseProcessor.getRangeOffsetEstimate].
     *
     * @param sourceId identifier of the access point.
     * @param result receives the estimate; `active = false` when the access point has no slot.
     * @param profile profile of the ranges of the offset, 0 by default.
     * @return `true` if the access point holds a slot for that profile.
     */
    fun getRangeOffsetEstimate(sourceId: Int, result: RangeOffsetEstimate, profile: Int = 0): Boolean =
        synchronized(lock) { poseProcessor.getRangeOffsetEstimate(sourceId, result, profile) }

    /**
     * Gets the current position of the device in the map frame `(x, y, height above the floor)`.
     *
     * @param result array of length 3.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getMapPosition(result: DoubleArray) {
        synchronized(lock) { poseProcessor.getMapPosition(result) }
    }

    /**
     * Gets the position the device had in the map frame at a past time, `(x, y, height above the
     * floor)`, with its covariance (see [LocalPoseProcessor.getMapPositionAt]).
     *
     * [timestampNs] is on the clock of the inertial samples, that is, the timestamps of the sensor
     * events (`SystemClock.elapsedRealtimeNanos()`), not wall-clock time. Only times within
     * [ExternalMeasurementSettings.historyWindowSeconds] of [externalSettings] before the last
     * processed sample are kept.
     *
     * The answer is a snapshot of the current best estimate of that past position, not a replay
     * of what was reported then: the stored history is shifted by every later correction of the
     * filter and is expressed with the current [mapAlignment], so two queries of the same time
     * can differ.
     *
     * Can be called from any thread: the query runs under the lock that protects the processing
     * of the samples. Nothing is allocated.
     *
     * @param timestampNs time of the requested position, in nanoseconds, on the clock of the
     * inertial samples.
     * @param result instance where the time, the position and the covariance are stored when the
     * returned status is [HistoricPositionStatus.AVAILABLE]. It is left untouched otherwise.
     * @return [HistoricPositionStatus.NOT_AVAILABLE] without [externalSettings] or when no sample
     * has been processed since construction, since the last [start] or since a change of settings
     * that rebuilds the processor (for example [calibration]);
     * [HistoricPositionStatus.NOT_ALIGNED] when there is heading aiding and its state is
     * [HeadingAidingState.UNALIGNED]; [HistoricPositionStatus.TOO_OLD] when [timestampNs] is
     * before the history window or the oldest stored state; [HistoricPositionStatus.IN_FUTURE]
     * when it is after the last processed sample; [HistoricPositionStatus.AVAILABLE] otherwise.
     * @see getMapPosition
     */
    fun getMapPositionAt(timestampNs: Long, result: HistoricMapPosition): HistoricPositionStatus =
        synchronized(lock) { poseProcessor.getMapPositionAt(timestampNs, result) }

    /**
     * Gets the current position of the device in global coordinates, geodetic (WGS84) and ECEF,
     * with its covariance in NED and ECEF axes (see [LocalPoseProcessor.getGlobalPosition]). It
     * needs a [mapFrame] with a geo-reference.
     *
     * Can be called from any thread: the query runs under the lock that protects the processing
     * of the samples. Nothing is allocated after the first call for a map frame.
     *
     * @param result instance where the position is stored when the returned status is
     * [GlobalPositionStatus.AVAILABLE]. It is left untouched otherwise.
     * @return [GlobalPositionStatus.NOT_AVAILABLE] when no sample has been processed since
     * construction, since the last [start] or since a change of settings that rebuilds the
     * processor (for example [calibration]); [GlobalPositionStatus.NO_GEO_REFERENCE] when
     * [mapFrame] has no geo-reference; [GlobalPositionStatus.NOT_ALIGNED] when there is heading
     * aiding and its state is [HeadingAidingState.UNALIGNED];
     * [GlobalPositionStatus.AVAILABLE] otherwise.
     * @see getGlobalPositionAt
     */
    fun getGlobalPosition(result: GlobalPosition): GlobalPositionStatus =
        synchronized(lock) { poseProcessor.getGlobalPosition(result) }

    /**
     * Gets the position the device had at a past time in global coordinates (see
     * [LocalPoseProcessor.getGlobalPositionAt]). The timestamp, the history window and the
     * meaning of the answer are those of [getMapPositionAt].
     *
     * Can be called from any thread: the query runs under the lock that protects the processing
     * of the samples. Nothing is allocated after the first call for a map frame.
     *
     * @param timestampNs time of the requested position, in nanoseconds, on the clock of the
     * inertial samples.
     * @param result instance where the time, the position and the covariance are stored when the
     * returned status is [GlobalPositionStatus.AVAILABLE]. It is left untouched otherwise.
     * @return the statuses of [getGlobalPosition], plus [GlobalPositionStatus.TOO_OLD] and
     * [GlobalPositionStatus.IN_FUTURE] outside the history; [GlobalPositionStatus.NOT_AVAILABLE]
     * also without [externalSettings].
     * @see getGlobalPosition
     */
    fun getGlobalPositionAt(timestampNs: Long, result: GlobalPosition): GlobalPositionStatus =
        synchronized(lock) { poseProcessor.getGlobalPositionAt(timestampNs, result) }

    /**
     * Gets the current velocity of the device in the map frame, in m/s.
     *
     * @param result array of length 3.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getMapVelocity(result: DoubleArray) {
        synchronized(lock) { poseProcessor.getMapVelocity(result) }
    }

    /**
     * Gets the heading of the device in the map frame, in radians.
     *
     * @return heading from the map x axis towards the map y axis.
     * @see LocalPoseProcessor.getMapHeading
     */
    fun getMapHeading(): Double = synchronized(lock) { poseProcessor.getMapHeading() }

    /**
     * Gets the standard deviation of the yaw of the map alignment, which is that of
     * [getMapHeading] as the drift filter estimates it, in radians. Read under the lock that
     * guards the samples.
     *
     * @return standard deviation in radians, or `NaN` while [headingAidingState] is
     * [HeadingAidingState.UNALIGNED], which includes an estimator without
     * [headingAidingSettings].
     * @see LocalPoseProcessor.mapYawStandardDeviation
     */
    fun getMapYawStandardDeviation(): Double =
        synchronized(lock) { poseProcessor.mapYawStandardDeviation }

    /**
     * Gets the accumulated heading correction: what the heading aiding has added to the heading
     * of the attitude source, in radians, positive clockwise seen from above. A diagnostic; the
     * attitude source itself is not changed. Read under the lock that guards the samples.
     *
     * @return correction in radians, within `(-π, π]`; zero without [headingAidingSettings] up
     * to the second-order twist left by the tilt corrections.
     * @see LocalPoseProcessor.headingCorrectionRad
     */
    fun getHeadingCorrection(): Double =
        synchronized(lock) { poseProcessor.headingCorrectionRad }

    /**
     * Stops this estimator. The last estimated pose remains available until the next [start].
     */
    fun stop() {
        rotationVectorCollector?.stop()
        fusedCollector?.stop()
        fusedWithoutMagnetometerCollector?.stop()
        running = false
    }

    /**
     * Gets the current velocity of the device expressed in the frame of the notified pose (start
     * frame with ENU-style axes), in m/s.
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getVelocity(result: DoubleArray) {
        synchronized(lock) { poseProcessor.getVelocity(result) }
    }

    /**
     * Gets the absolute position (latitude, longitude, height), velocity and attitude of the
     * device as a geodetic NED frame. It requires either an initial location and
     * [useMagnetometer], or a geo-referenced map with a known alignment.
     *
     * Without magnetometer the heading has no north reference (it is relative to the heading of
     * the device at start), so no absolute attitude exists and this method returns `false`,
     * unless the frame comes from the map: with [headingAidingSettings], a [mapFrame] that has a
     * geo-reference and [headingAidingState] [HeadingAidingState.ALIGNED] or
     * [HeadingAidingState.LOST], the position is that of the device in the map and the heading
     * is referred to true north through [mapAlignment]
     * (see [LocalPoseProcessor.getEcefFrame]). That frame is also the one returned with
     * [useMagnetometer], in place of the one of the initial location, when those conditions
     * hold.
     *
     * @param result instance where the frame will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the frame was computed; `false` when the frame cannot come from a
     * geo-referenced map and there is no initial location or [useMagnetometer] is `false`.
     */
    fun getNedFrame(result: NEDFrame): Boolean {
        return synchronized(lock) {
            val processor = poseProcessor
            (useMagnetometer || processor.isGeoReferenced) && processor.getNedFrame(result)
        }
    }

    /**
     * Gets the absolute position, velocity and attitude of the device as an ECEF frame. It
     * requires either an initial location and [useMagnetometer], or a geo-referenced map with a
     * known alignment.
     *
     * Without magnetometer the heading has no north reference (it is relative to the heading of
     * the device at start), so no absolute attitude exists and this method returns `false`,
     * unless the frame comes from the map: with [headingAidingSettings], a [mapFrame] that has a
     * geo-reference and [headingAidingState] [HeadingAidingState.ALIGNED] or
     * [HeadingAidingState.LOST], the position is that of the device in the map and the heading
     * is referred to true north through [mapAlignment]
     * (see [LocalPoseProcessor.getEcefFrame]). That frame is also the one returned with
     * [useMagnetometer], in place of the one of the initial location, when those conditions
     * hold.
     *
     * @param result instance where the frame will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the frame was computed; `false` when the frame cannot come from a
     * geo-referenced map and there is no initial location or [useMagnetometer] is `false`.
     */
    fun getEcefFrame(result: ECEFFrame): Boolean {
        return synchronized(lock) {
            val processor = poseProcessor
            (useMagnetometer || processor.isGeoReferenced) && processor.getEcefFrame(result)
        }
    }

    /**
     * Gets the standard deviation of the position error estimated by the filter on each axis of
     * the local navigation frame (north, east, down), in meters: the square roots of the
     * diagonal of the position block of the error covariance. They are **not** expressed in the
     * start frame of the notified pose; use [positionStandardDeviation] for a value that does
     * not depend on the frame.
     *
     * @param result array of length 3 where the north, east and down standard deviations will be
     * stored. It is left untouched when this method returns `false`.
     * @return `true` if the values were stored, `false` when [isFilterEnabled] is `false`.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getPositionStandardDeviations(result: DoubleArray): Boolean {
        return synchronized(lock) { poseProcessor.getPositionStandardDeviations(result) }
    }

    /**
     * Gets the standard deviation of the velocity error estimated by the filter on each axis of
     * the local navigation frame (north, east, down), in m/s: the square roots of the diagonal
     * of the velocity block of the error covariance. They are **not** expressed in the start
     * frame of [getVelocity]; use [velocityStandardDeviation] for a value that does not depend
     * on the frame.
     *
     * @param result array of length 3 where the north, east and down standard deviations will be
     * stored. It is left untouched when this method returns `false`.
     * @return `true` if the values were stored, `false` when [isFilterEnabled] is `false`.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getVelocityStandardDeviations(result: DoubleArray): Boolean {
        return synchronized(lock) { poseProcessor.getVelocityStandardDeviations(result) }
    }

    /**
     * Gets the accelerometer bias estimated by the filter, in m/s². It is the bias left in the
     * measurements after the one an uncalibrated sensor reports itself has been subtracted, and
     * it is what the pose processor subtracts from the specific force before integrating. It is
     * estimated from the zero-velocity updates, so it only changes while the device is at rest;
     * with a constant attitude its horizontal components cannot be told apart from a tilt error.
     *
     * The bias is resolved in the body frame with NED-style axes; in Android device axes it is
     * `(y, x, −z)` of the stored values. It is zero when [isFilterEnabled] is `false` and after
     * [start].
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getAccelerometerBias(result: DoubleArray) {
        synchronized(lock) { poseProcessor.getAccelerometerBias(result) }
    }

    /**
     * Gets the gyroscope-bias state of the filter, in rad/s. In this estimator it is **not** the
     * bias of the gyroscope: it is the drift rate of the attitude delivered by the selected
     * attitude source, which is fused and whose tilt does not drift, so the value stays near
     * zero on the horizontal axes. The component about the vertical is weakly observable from
     * zero-velocity updates and is not expected to converge. It is exposed for diagnosis.
     *
     * The value is resolved in the body frame with NED-style axes; in Android device axes it is
     * `(y, x, −z)` of the stored values. It is zero when [isFilterEnabled] is `false` and after
     * [start].
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getGyroscopeBias(result: DoubleArray) {
        synchronized(lock) { poseProcessor.getGyroscopeBias(result) }
    }

    /**
     * Gets the covariance of the position of the current pose (m², or rad² and m² for
     * [PositionFrame.GEODETIC]) in the given frame. Nothing is allocated.
     *
     * @param result instance where the covariance and its frame will be stored. It is left
     * untouched when this method returns `false`.
     * @param frame frame of the covariance.
     * @return `true` if the covariance was stored, `false` if [estimatePositionCovariance] is
     * `false`, the drift filter is disabled, or the frame needs an initial location that is
     * missing.
     * @see LocalPoseProcessor.getPositionCovariance
     */
    fun getPositionCovariance(
        result: PositionCovariance,
        frame: PositionFrame = PositionFrame.LOCAL_NED
    ): Boolean {
        if (!estimatePositionCovariance) {
            return false
        }
        return synchronized(lock) { poseProcessor.getPositionCovariance(result, frame) }
    }

    /**
     * Gets the error margins of the position of the current pose along the 3 axes of the given
     * frame, computed as [errorMarginFactor] times the standard deviation of each axis (meters,
     * or radians, radians and meters for [PositionFrame.GEODETIC]). For the joint ellipse or
     * ellipsoid use [getPositionCovariance] with [errorMarginFactor2d] and [errorMarginFactor3d].
     *
     * @param result array of at least 3 elements where the margins will be stored. It is left
     * untouched when this method returns `false`.
     * @param frame frame of the margins.
     * @return `true` if the margins were stored, `false` in the cases of [getPositionCovariance].
     * @throws IllegalArgumentException if result has less than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getPositionErrorMargins(
        result: DoubleArray,
        frame: PositionFrame = PositionFrame.LOCAL_NED
    ): Boolean {
        require(result.size >= 3)
        if (!estimatePositionCovariance) {
            return false
        }
        return synchronized(lock) {
            if (poseProcessor.getPositionCovariance(positionCovariance, frame)) {
                positionCovariance.getMargins(cachedErrorMarginFactor, result)
                true
            } else {
                false
            }
        }
    }

    /**
     * Gets the covariance of the small rotation error of the attitude estimated by the Kalman
     * filter (full angle in rad², resolved in the body frame,
     * [com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame.BODY])
     * together with that attitude.
     *
     * The body frame is the one in which the Kalman filter estimates its error, so no conversion
     * is paid when the caller does not need one; convert it to NED once with
     * [AttitudeCovariance.toFrame] (`Σ_n = C Σ_b Cᵀ`). The roll, pitch and yaw margins of
     * [getAttitudeErrorMargins] do not depend on the frame.
     *
     * @param result instance where the covariance will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the covariance was stored, `false` if [estimateAttitudeCovariance] is
     * `false`, the attitude source is not [AttitudeSource.KALMAN], or there is no attitude yet.
     */
    fun getAttitudeCovariance(result: AttitudeCovariance): Boolean {
        if (!estimateAttitudeCovariance) {
            return false
        }
        return synchronized(lock) { kalmanProcessor?.getAttitudeErrorCovariance(result) ?: false }
    }

    /**
     * Gets the error margins of the roll, pitch and yaw angles in radians of the attitude
     * estimated by the Kalman filter, computed as [errorMarginFactor] times the standard
     * deviation of each angle.
     *
     * @param result array of at least 3 elements where roll, pitch and yaw margins will be
     * stored. It is left untouched when this method returns `false`.
     * @return `true` if the margins were stored, `false` in the cases of
     * [getAttitudeCovariance].
     * @throws IllegalArgumentException if result has less than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getAttitudeErrorMargins(result: DoubleArray): Boolean {
        require(result.size >= 3)
        if (!estimateAttitudeCovariance) {
            return false
        }
        return synchronized(lock) {
            if (kalmanProcessor?.getAttitudeErrorCovariance(attitudeCovariance) == true) {
                attitudeCovariance.getEulerAnglesMargins(cachedErrorMarginFactor, result)
                true
            } else {
                false
            }
        }
    }

    /**
     * Gets the covariance of the attitude block of the drift filter (full small rotation in rad²,
     * resolved in NED), a diagnostic: its heading element is a consider state that is never
     * corrected, so it is not a calibrated figure of the published attitude. It does not depend
     * on [estimateAttitudeCovariance].
     *
     * @param result instance where the covariance will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the covariance was stored, `false` when the drift filter is disabled.
     * @see LocalPoseProcessor.getFilterAttitudeCovariance
     */
    fun getFilterAttitudeCovariance(result: AttitudeCovariance): Boolean {
        return synchronized(lock) { poseProcessor.getFilterAttitudeCovariance(result) }
    }

    /**
     * Creates a pose processor for the given initial state and settings. The stationarity
     * detector receives a copy of the initial location when its settings carry neither a gravity
     * norm nor a location, so that it evaluates gravity with the same model as the mechanisation.
     *
     * @param location location of the device when the estimator starts, or `null` when unknown.
     * @param velocity velocity of the device when the estimator starts, in NED and m/s.
     * @param filterSettings settings of the drift filter, or `null` to disable it.
     * @param detectorSettings settings of the stationarity detector.
     * @return a new pose processor, with [distanceSettings], [externalSettings] and
     * [headingAidingSettings] and [pedestrianSettings], that starts from the alignment the caller
     * gave.
     * @throws IllegalArgumentException if [headingAidingSettings] is given and [externalSettings]
     * or the filter settings are `null`, or if [pedestrianSettings] is given without them.
     */
    private fun createPoseProcessor(
        location: Location?,
        velocity: NEDVelocity,
        filterSettings: PoseFilterSettings?,
        detectorSettings: StationarityDetectorSettings
    ): LocalPoseProcessor {
        val settings =
            if (location != null && detectorSettings.gravityNorm == null &&
                detectorSettings.location == null
            ) {
                detectorSettings.copy(location = Location(location))
            } else {
                detectorSettings
            }
        return LocalPoseProcessor(
            location,
            velocity,
            filterSettings = filterSettings,
            stationarityDetectorSettings = settings,
            distanceSettings = distanceSettings,
            externalSettings = externalSettings,
            headingAidingSettings = headingAidingSettings,
            pedestrianSettings = pedestrianSettings
        ).also {
            it.mapFrame = mapFrame
            // the shared instance may hold the estimate of the processor being replaced
            alignment.copyFrom(callerAlignment)
            it.mapAlignment = alignment
            it.externalMeasurementListener = externalListenerForwarder
            it.reinitialisationListener = reinitialisationListenerForwarder
            it.reanchoringListener = reanchoringListenerForwarder
            it.externalMeasurementUpdater = externalUpdaterForwarder
            // called on the sensor thread, under the lock: keeps the frame for a new processor
            it.onMapFrameCreated = { frame -> currentMapFrame = frame }
        }
    }

    /**
     * Builds the Kalman attitude filter from the settings given at construction, without a
     * measurement corrector.
     *
     * @param noise noise profile of the calibration, or `null` to keep the default noise values
     * of the processor. A value missing from the profile also keeps the default one.
     * @return the filter, or `null` when the attitude source is not [AttitudeSource.KALMAN].
     */
    private fun createKalmanProcessor(
        noise: SensorNoiseProfile?
    ): KalmanAbsoluteAttitudeProcessor? {
        if (attitudeSource != AttitudeSource.KALMAN) {
            return null
        }
        // an empty profile gives the default noise values of the processor
        val parameters = (noise ?: SensorNoiseProfile()).toKalmanNoiseParameters()
        val processor = KalmanAbsoluteAttitudeProcessor(
            location = initialLocation?.let { Location(it) },
            currentDate = if (useMagnetometer) timestamp else null,
            useMagnetometer = useMagnetometer,
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false,
            gyroscopeNoisePsd = parameters.gyroscopeNoisePsd,
            accelerometerNoiseStandardDeviation = parameters.accelerometerNoiseStandardDeviation,
            magnetometerNoiseStandardDeviation = parameters.magnetometerNoiseStandardDeviation
        )
        // the noise of the filter is the measured white noise only if it comes from a PSD
        processor.isAccelerometerNoiseMeasured =
            SensorNoiseProfile.isValidPsd(noise?.accelerometerPsd)
        processor.isMagnetometerNoiseMeasured =
            SensorNoiseProfile.isValidPsd(noise?.magnetometerPsd)
        if (useMagnetometer) {
            processor.worldMagneticModel = worldMagneticModel
            processor.useWorldMagneticModel = useWorldMagneticModel && initialLocation != null
        } else {
            // no north reference: the declination is not needed (its default is on)
            processor.useWorldMagneticModel = false
        }
        return processor
    }

    /**
     * Applies a calibration to the pose processor and to the attitude processors. The pose
     * processor is rebuilt with the filter and detector settings derived from the calibration
     * noise profile when those settings were left at their defaults, the Kalman attitude filter
     * ([AttitudeSource.KALMAN]) is rebuilt with the noise values of the profile (its defaults
     * without one), and the measurement corrector of every processor is set. When
     * [useMagnetometer] is `false` the magnetometer block of the calibration is not applied: the
     * corrector keeps accelerometer and gyroscope only.
     *
     * Must be called while holding [lock].
     *
     * @param calibration calibration to apply, or `null` to restore the settings given at
     * construction without any correction.
     */
    private fun applyCalibration(calibration: CalibrationResult?) {
        val noise = calibration?.noise
        val configuredFilter = configuredFilterSettings
        val filterSettings =
            if (noise != null && configuredFilter === DEFAULT_POSE_FILTER_SETTINGS) {
                noise.toPoseFilterSettings(configuredFilter)
            } else {
                configuredFilter
            }
        val detectorSettings =
            if (noise != null &&
                configuredDetectorSettings === DEFAULT_STATIONARITY_DETECTOR_SETTINGS
            ) {
                noise.toStationarityDetectorSettings(configuredDetectorSettings)
            } else {
                configuredDetectorSettings
            }
        val corrector = calibration?.toMeasurementCorrector()
        if (!useMagnetometer) {
            corrector?.resetMagnetometer()
        }
        val current = poseProcessor
        val processor = createPoseProcessor(
            current.initialLocation,
            current.initialVelocity,
            filterSettings,
            detectorSettings
        )
        processor.measurementCorrector = corrector
        // same queue and counters: measurements submitted during the change are not lost
        processor.adoptExternalMeasurements(current)
        processor.adoptFloorReference(current)
        poseProcessor = processor
        complementaryProcessor?.measurementCorrector = corrector
        // the noise values are constructor values of the filter, so it is built again
        kalmanProcessor = createKalmanProcessor(noise)?.also {
            it.measurementCorrector = corrector
        }
    }

    /**
     * Resets the pose processor (pose, drift filter and stationarity detector) and the attitude
     * filter of the selected source. The rotation vector source keeps no state, so it needs no
     * reset.
     */
    private fun reset() {
        synchronized(lock) {
            poseProcessor.reset()
            lastDistanceNotification = Long.MIN_VALUE
            headingAccuracy = null
            complementaryProcessor?.reset()
            kalmanProcessor?.reset()
            tiltCorrectionPause.reset()
        }
    }

    /**
     * Processes a measurement of the rotation vector collector: converts the Android attitude to
     * NED and integrates the accelerometer with it. The gyroscope of the measurement goes to the
     * stationarity detector of the pose processor.
     *
     * @param measurement synchronised measurement delivered by the collector.
     */
    private fun processRotationVector(
        measurement: AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
    ) {
        val attitudeMeasurement = measurement.attitudeMeasurement ?: return
        val accelerometerMeasurement = measurement.accelerometerMeasurement ?: return
        val processor = rotationVectorProcessor ?: return

        synchronized(lock) {
            headingAccuracy = attitudeMeasurement.headingAccuracy
            val magneticAttitude = processor.process(attitudeMeasurement)
            val declination = declinationRotation
            val attitude = if (declination != null) {
                // heading referred to true north: q_true = R_down(declination) ⊗ q_magnetic
                Quaternion.product(declination, magneticAttitude, trueNorthAttitude)
                trueNorthAttitude
            } else {
                magneticAttitude
            }
            processPose(
                attitude,
                accelerometerMeasurement,
                measurement.gyroscopeMeasurement,
                measurement.timestamp
            )
        }
    }

    /**
     * Processes a measurement of the fused collector: updates the complementary or Kalman
     * attitude filter and, when it has an attitude, integrates the accelerometer with it. The
     * gyroscope of the measurement goes to the stationarity detector of the pose processor.
     * Samples skipped while the attitude filter converges do not reach the pose processor, so
     * the detector window starts with the first sample that has an attitude.
     *
     * @param measurement synchronised measurement delivered by the collector.
     */
    private fun processFused(
        measurement: AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
    ) {
        val accelerometerMeasurement = measurement.accelerometerMeasurement ?: return
        processFusedSample(
            accelerometerMeasurement,
            measurement.gyroscopeMeasurement,
            measurement.timestamp,
            { it.process(measurement) },
            { it.process(measurement) }
        )
    }

    /**
     * Processes a measurement of the collector that does not use the magnetometer: updates the
     * complementary (tilt only) or Kalman (without magnetometer) attitude filter and, when it has
     * an attitude, integrates the accelerometer with it. Like [processFused] otherwise.
     *
     * @param measurement synchronised accelerometer and gyroscope measurement delivered by the
     * collector.
     */
    private fun processFusedWithoutMagnetometer(
        measurement: AccelerometerAndGyroscopeSyncedSensorMeasurement
    ) {
        val accelerometerMeasurement = measurement.accelerometerMeasurement ?: return
        processFusedSample(
            accelerometerMeasurement,
            measurement.gyroscopeMeasurement,
            measurement.timestamp,
            { it.process(measurement) },
            { it.process(measurement) }
        )
    }

    /**
     * Updates the attitude filter of the selected fused source with a sample and, when it has an
     * attitude, integrates the accelerometer with it. Shared by [processFused] and
     * [processFusedWithoutMagnetometer], which only differ in the measurement type given to the
     * attitude filters.
     *
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param gyroscopeMeasurement gyroscope measurement of the sample, or `null`.
     * @param timestamp time of the sample in nanoseconds.
     * @param updateComplementary updates the complementary filter, returning `true` when it has a
     * new attitude.
     * @param updateKalman updates the Kalman filter, returning `true` when it has a new attitude.
     */
    private inline fun processFusedSample(
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement?,
        timestamp: Long,
        updateComplementary: (ComplementaryAttitudeProcessor) -> Boolean,
        updateKalman: (KalmanAbsoluteAttitudeProcessor) -> Boolean
    ) {
        synchronized(lock) {
            val complementary = complementaryProcessor
            val kalman = kalmanProcessor
            if (kalman != null) {
                // isStationary is that of the previous sample
                kalman.isAccelerometerCorrectionEnabled = !tiltCorrectionPause.update(
                    poseProcessor.isStationary,
                    timestamp,
                    maxTiltCorrectionPauseSeconds
                )
            }
            val attitude = when {
                complementary != null && updateComplementary(complementary) ->
                    complementary.fusedAttitude

                // bodyAttitude is body-to-NED; nedAttitude is its inverse
                kalman != null && updateKalman(kalman) -> kalman.bodyAttitude
                else -> return@synchronized
            }
            processPose(attitude, accelerometerMeasurement, gyroscopeMeasurement, timestamp)
        }
    }

    /**
     * Integrates one sample and notifies the pose when a new one is available.
     *
     * @param attitude body-to-navigation (NED) attitude of the sample.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param gyroscopeMeasurement gyroscope measurement of the sample, used by the stationarity
     * detector, or `null` when the sample has none: it is then integrated and the filter
     * propagated, but it is taken as not stationary and no zero-velocity update is applied.
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun processPose(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement?,
        timestamp: Long
    ) {
        val processed = if (gyroscopeMeasurement != null) {
            poseProcessor.process(
                attitude,
                accelerometerMeasurement,
                gyroscopeMeasurement,
                timestamp
            )
        } else {
            poseProcessor.process(attitude, accelerometerMeasurement, timestamp)
        }
        if (processed) {
            poseAvailableListener?.onPoseAvailable(
                this,
                timestamp,
                poseProcessor.poseTransformation
            )
            notifyUncertainty(timestamp)
            notifyDistance(timestamp)
        }
    }

    /**
     * Notifies the distance of the current segment, when a listener is set, a segment is started
     * and at least [DistanceSettings.updateInterval] seconds have passed since the last
     * notification.
     *
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun notifyDistance(timestamp: Long) {
        val listener = distanceListener ?: return
        val settings = distanceSettings ?: return
        val last = lastDistanceNotification
        if (last != Long.MIN_VALUE &&
            (timestamp - last) * NANOS_TO_SECONDS < settings.updateInterval
        ) {
            return
        }
        if (poseProcessor.getDistance(distanceEstimate)) {
            lastDistanceNotification = timestamp
            listener.onDistanceAvailable(this, timestamp, distanceEstimate)
        }
    }

    /**
     * Notifies the covariances of the pose just processed, when a listener is set. Disabled or
     * unavailable outputs are notified as `null`.
     *
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun notifyUncertainty(timestamp: Long) {
        val listener = uncertaintyListener ?: return
        val attitude = if (estimateAttitudeCovariance &&
            kalmanProcessor?.getAttitudeErrorCovariance(attitudeCovariance) == true
        ) {
            attitudeCovariance
        } else {
            null
        }
        val position = if (estimatePositionCovariance &&
            poseProcessor.getPositionCovariance(positionCovariance, PositionFrame.LOCAL_NED)
        ) {
            positionCovariance
        } else {
            null
        }
        listener.onUncertaintyAvailable(this, timestamp, attitude, position)
    }

    /**
     * Notifies the accuracy reported by the collector.
     *
     * @param type sensor that has changed its accuracy.
     * @param accuracy new accuracy.
     */
    private fun notifyAccuracy(type: SensorType, accuracy: SensorAccuracy?) {
        accuracyChangedListener?.onAccuracyChanged(this, type, accuracy)
    }

    /**
     * Source of the attitude used by [LocalPoseEstimator] to integrate the accelerometer.
     *
     * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
     */
    enum class AttitudeSource {
        /**
         * Attitude fused by Android (rotation vector sensor). Uses the rotation vector, the
         * accelerometer and the gyroscope.
         */
        ROTATION_VECTOR,

        /**
         * Attitude estimated by [ComplementaryAttitudeProcessor] with tilt and heading
         * corrections. Uses the accelerometer, the gyroscope and the magnetometer.
         */
        COMPLEMENTARY,

        /**
         * Attitude estimated by [KalmanAbsoluteAttitudeProcessor] with the magnetometer. Uses the
         * accelerometer, the gyroscope and the magnetometer.
         */
        KALMAN
    }

    /**
     * Listener notified when a new pose is available.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
     */
    fun interface OnPoseAvailableListener {
        /**
         * Called on the thread of the sensor collector every time a new pose is available.
         *
         * @param estimator pose estimator that raised this event.
         * @param timestamp time in nanoseconds at which the measurement was made, monotonically
         * increasing and using the same time base as [SystemClock.elapsedRealtimeNanos].
         * @param poseTransformation pose of the device relative to the start, in the start frame
         * with ENU-style axes: the rotation converts device coordinates into start-frame
         * coordinates and the translation is the displacement from the start position in meters.
         * The instance is reused: copy it if it must outlive the call.
         */
        fun onPoseAvailable(
            estimator: LocalPoseEstimator,
            timestamp: Long,
            poseTransformation: EuclideanTransformation3D
        )
    }

    /**
     * Listener notified right after [OnPoseAvailableListener] with the covariances of the pose.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
     */
    fun interface OnUncertaintyAvailableListener {
        /**
         * Called on the thread of the sensor collector every time a new pose is available and
         * [uncertaintyListener] is set.
         *
         * @param estimator pose estimator that raised this event.
         * @param timestamp time in nanoseconds of the pose, as in
         * [OnPoseAvailableListener.onPoseAvailable].
         * @param attitudeCovariance covariance of the attitude of the Kalman source, in the body
         * frame (convert it with [AttitudeCovariance.toFrame] for NED), or `null` when
         * [estimateAttitudeCovariance] is `false` or the source is not [AttitudeSource.KALMAN]. The instance is reused: copy it if it must outlive the call.
         * @param positionCovariance covariance of the position in the local NED frame
         * ([PositionFrame.LOCAL_NED]), or `null` when [estimatePositionCovariance] is `false` or
         * the drift filter is disabled. The instance is reused: copy it if it must outlive the
         * call. Other frames are available with [getPositionCovariance].
         */
        fun onUncertaintyAvailable(
            estimator: LocalPoseEstimator,
            timestamp: Long,
            attitudeCovariance: AttitudeCovariance?,
            positionCovariance: PositionCovariance?
        )
    }

    /**
     * Listener notified right after [OnUncertaintyAvailableListener] with the distance and path
     * length of the current segment. It is called on the background thread of the sensor collector
     * that drives the estimator, not on the main thread, with the estimator lock held.
     *
     * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
     */
    fun interface OnDistanceAvailableListener {
        /**
         * Called on the thread of the sensor collector, at most every
         * [DistanceSettings.updateInterval] seconds, while a segment is started and
         * [distanceListener] is set.
         *
         * @param estimator pose estimator that raised this event.
         * @param timestamp time in nanoseconds of the sample, as in
         * [OnPoseAvailableListener.onPoseAvailable].
         * @param distance distance and path length of the segment. The instance is reused: copy it
         * (see [DistanceEstimate.copyTo]) if it must outlive the call.
         */
        fun onDistanceAvailable(
            estimator: LocalPoseEstimator,
            timestamp: Long,
            distance: DistanceEstimate
        )
    }

    /**
     * Listener notified when the accuracy of a sensor (rotation vector, accelerometer, gyroscope
     * or magnetometer) changes.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
     */
    fun interface OnAccuracyChangedListener {
        /**
         * Called when accuracy changes.
         *
         * @param estimator pose estimator that raised this event.
         * @param sensorType sensor that has changed its accuracy.
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: LocalPoseEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }
}
