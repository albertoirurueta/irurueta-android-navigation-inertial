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

package com.irurueta.android.navigation.inertial.processors.pose

import android.location.Location
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceMath
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.external.CovarianceChecks
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementPipeline
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalHistoricState
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurement
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GeoReferenceSupport
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalFixResolver
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.external.MapMeasurementConverter
import com.irurueta.android.navigation.inertial.processors.external.MapPlaneStatus
import com.irurueta.android.navigation.inertial.processors.external.MapYawFit
import com.irurueta.android.navigation.inertial.processors.external.MapYawInitializer
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.NominalStateSource
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionCovarianceSource
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetPrior
import com.irurueta.android.navigation.inertial.processors.external.Reanchoring
import com.irurueta.android.navigation.inertial.processors.external.StateHistory
import com.irurueta.android.navigation.inertial.processors.pose.pdr.ActivityClassifier
import com.irurueta.android.navigation.inertial.processors.pose.pdr.ActivityState
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianCalibrator
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepDetector
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthModel
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetector
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.CovarianceTransforms
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.ECEFtoNEDFrameConverter
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionVelocityConverter
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.RadiiOfCurvature
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import com.irurueta.navigation.inertial.estimators.RadiiOfCurvatureEstimator
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Estimates the 6DoF pose (attitude and position) of the device relative to where it started,
 * by integrating accelerometer measurements with an attitude supplied by the caller and,
 * optionally, bounding the drift of that integration with an error-state Kalman filter and
 * zero-velocity updates.
 *
 * The processor contains no attitude filter and no sensor access. The attitude of every sample is
 * injected (for example from an attitude processor of this library or from the Android rotation
 * vector), which keeps the processor testable with a known attitude.
 *
 * It works in one of two modes, chosen at construction:
 *
 * - **Pure mechanisation** ([filterSettings] is `null`, the default): the strapdown integration
 *   described under *Equations*, with no covariance, no bias estimate and no correction. Any
 *   attitude or accelerometer error grows without bound.
 * - **Filtered** ([filterSettings] is given): the same mechanisation is the *nominal state* of a
 *   closed-loop error-state Kalman filter ([PoseErrorStateKalmanFilter]). A
 *   [StationarityDetector] decides when the device is at rest and, while it is, zero updates
 *   correct the velocity, the position, the attitude and the sensor biases. See *Drift bounding*.
 *
 * ## Frames
 *
 * - **Body frame** `b`: the device frame converted to NED-style axes (Android device x and y
 *   swapped, z negated), as produced by [AccelerometerSensorMeasurement.toNed].
 * - **Local navigation frame** `n`: North-East-Down axes whose origin is fixed at the position of
 *   the first processed sample (Groves section 2.1.3). It does not move with the device.
 * - **Start frame** `s`: origin at the start position, gravity aligned, with its heading equal to
 *   the heading of the device at the first sample. The public pose and velocity are expressed in
 *   this frame using ENU-style axes (z up), which is what a renderer expects.
 * - **ECEF** and **geodetic NED**: derived on request when an initial location is configured.
 *
 * ## Equations
 *
 * With `q` the body-to-navigation attitude (Hamilton quaternion, `C_b^n` as a matrix), `f_b` the
 * specific force measured by the accelerometer, `b_a` the estimated accelerometer bias (zero in
 * the pure mechanisation) and `g` the gravity norm, the acceleration in the navigation frame is
 * (Groves eq. 5.53 without the Earth-rotation and transport-rate terms)
 *
 * ```
 * a_n = C_b^n (f_b − b_a) + [0, 0, g]
 * ```
 *
 * The accelerometer measures specific force, so at rest `C_b^n f_b = [0, 0, -g]` and `a_n` is
 * zero. Velocity `v` and displacement `d` are integrated with the trapezoidal rule over the time
 * `dt` between consecutive samples:
 *
 * ```
 * v_k = v_{k-1} + 0.5 (a_{k-1} + a_k) dt
 * d_k = d_{k-1} + 0.5 (v_{k-1} + v_k) dt
 * ```
 *
 * The velocity is never scaled or clamped: the only thing that changes it besides the
 * integration is the feedback of a Kalman update.
 *
 * The first sample only initialises the state (there is no `dt` yet): the velocity is set to
 * [initialVelocity], the displacement to zero and the initial heading is extracted.
 *
 * ## Drift bounding
 *
 * Everything in this section only happens in the filtered mode.
 *
 * **Data flow of one sample**, after the first one:
 *
 * 1. The injected attitude `q_inj` is corrected: `q = q_c ⊗ q_inj` (see *Attitude correction*).
 * 2. The estimated accelerometer bias is subtracted and the mechanisation above advances `v` and
 *    `d`.
 * 3. The filter covariance is propagated over `dt` with `C_b^n` and `f_b − b_a`
 *    ([PoseErrorStateKalmanFilter.predict], Groves eq. 14.72, 14.82 and 3.46). The model is
 *    valid for `dt ≤ 0.2 s`, so a longer gap is propagated in equal steps no longer than that.
 * 4. The accelerometer and gyroscope measurements (compensated only by the bias Android reports,
 *    not by the estimated one, so that a bias correction is not mistaken for motion) go to the
 *    stationarity detector.
 * 5. While the detector reports the device as stationary ([isStationary]), on **every** sample
 *    (Groves §15.3.1: repeated updates keep the calibration current and average out the residual
 *    motion):
 *    - a zero-velocity update (Groves eq. 15.31, 15.33) with innovation `δz = −v` and noise
 *      `σ_zv(c)` taken from the detector confidence `c`
 *      ([PoseFilterSettings.zeroVelocityNoiseStandardDeviation], §15.3.2);
 *    - if [PoseFilterSettings.zeroPositionDisplacementUpdateEnabled], a zero
 *      position-displacement update (eq. 15.26, 15.30) with innovation `δz = d_held − d`, where
 *      `d_held` is the displacement at the first sample of the current rest.
 * 6. Each update returns the estimated errors `[δψ, δv, δp, δb_a, δb_g]` (error = estimate −
 *    truth), which are fed back at once, so that the error state of the filter is zero again:
 *
 * ```
 * q_c ← q(−δψ) ⊗ q_c        equivalent to C_b^n ← (I − [δψ∧]) C_b^n
 * v   ← v − δv
 * d   ← d − δp
 * b_a ← b_a + δb_a
 * b_g ← b_g + δb_g
 * ```
 *
 * A zero-velocity update also corrects position, attitude and biases, through the correlations
 * that the propagation builds between them and the velocity error (Groves §15.3.2): this is what
 * removes most of the position drift accumulated since the previous update.
 *
 * ### Attitude correction
 *
 * The attitude is not a state of this processor: a new one is injected with every sample, so a
 * correction applied to one sample would be lost with the next. The processor therefore keeps
 * the **accumulated attitude correction** `q_c`, a rotation of the navigation frame that starts
 * as the identity and is applied on the left of every injected attitude:
 *
 * ```
 * q = q_c ⊗ q_inj            C_b^n = C_c C_inj
 * ```
 *
 * `δψ` is a small rotation vector resolved in the navigation frame, so each feedback multiplies
 * `q_c` on the left by `q(−δψ) = normalise([1, −δψ/2])`. This is the quaternion form of
 * `(I − [δψ∧])`, and normalising the quaternion is the re-orthonormalisation.
 *
 * The filter also models an attitude error that keeps growing, `δψ' = C_b^n b_g` (Groves
 * eq. 14.73). The processor does not integrate the gyroscope, so it cannot subtract `b_g` from
 * it. Instead it removes the same drift from the correction, on every sample:
 *
 * ```
 * q_c ← q(−C_b^n b_g dt) ⊗ q_c
 * ```
 *
 * This closes the loop on `b_g` exactly as subtracting it from the gyroscope would: the attitude
 * error left grows with the *residual* bias only, which is what the filter assumes after a
 * feedback. It also defines what [getGyroscopeBias] means here: **the drift rate of the injected
 * attitude**, resolved in the body frame. It equals the gyroscope bias when the injected attitude
 * is the plain integration of that gyroscope. For a fused attitude (complementary or Kalman
 * filter, Android rotation vector) the tilt does not drift, and the estimate stays near zero on
 * the observable axes.
 *
 * ## Heading aiding
 *
 * Everything in this section only happens when [headingAidingSettings] is given, which needs
 * the filtered mode and [externalSettings]. Without it nothing below runs and the results are
 * bit-identical to those of a processor built without the argument.
 *
 * **Frame chain.**
 *
 * ```
 * body ──q_inj──► frame of the attitude source ──q_c──► local NED of the start ──MapAlignment──► map
 * ```
 *
 * `q_inj` is the injected attitude, which is never changed. `q_c` is the accumulated correction
 * of *Attitude correction*: its tilt part comes from the zero updates and its part about the
 * down axis ([headingCorrectionRad]) only from position fixes. [mapAlignment] (a translation and
 * a yaw, see [MapFrame]) is written **once**, by the coarse initialisation, and then stays
 * fixed. A constant error of its yaw and a constant heading error of the injected attitude
 * rotate the estimated track in the same way, so they are one quantity for the filter: after
 * the alignment its heading state ([PoseErrorStateKalmanFilter.HEADING_INDEX]) holds the
 * remaining error of the alignment plus the heading drift of the attitude source, and its
 * corrections go to `q_c`.
 *
 * **States** ([headingAidingState], see [HeadingAidingState]). The position fixes accepted by
 * the pipeline of external measurements ([enqueue]) are first offered to
 * [externalMeasurementUpdater]; those it does not apply go to a built-in updater. Ranges are
 * scalar updates of the filter (see "Range updates" below).
 *
 * - `UNALIGNED`: each fix is stored with the horizontal position the processor had at its time
 *   and with the weight `1/σ²`, `σ²` the mean of its two horizontal variances. A closed-form
 *   weighted rigid fit over the stored points ([HeadingAidingSettings], coarse initialisation)
 *   gives the alignment for any initial yaw. It is accepted when the distance walked over the
 *   stored points is at least [HeadingAidingSettings.initDistanceMeters] **and** its predicted
 *   yaw standard deviation `σ_yaw` is at most
 *   [HeadingAidingSettings.maxInitialYawStandardDeviationRad]. Then [mapAlignment] is written
 *   (x, y and yaw; the height too when the fix is 3D), and its remaining error is added to the
 *   covariance ([PoseErrorStateKalmanFilter.addAlignmentUncertainty]): `σ_yaw` on the heading,
 *   fully correlated with the horizontal position and velocity through the lever arm from the
 *   centroid of the fit to the current position, plus the variance of the translation. No fix
 *   changes the nominal state in this state.
 * - `ALIGNED`: each fix is a position update of the filter
 *   ([PoseErrorStateKalmanFilter.updatePosition]) with the innovation of the pipeline (fix minus
 *   the position at the time of the fix, 2 or 3 components), the covariance of the fix rotated
 *   to NED and **the heading gain active**; the errors are fed back as in *Drift bounding*, so
 *   `q_c` turns about the down axis by `−δψ_d`. The heading is observable only while the device
 *   moves: a heading error shows as a position error proportional to the distance walked.
 * - `LOST`: no fix was applied for [HeadingAidingSettings.aidingTimeoutSeconds]. Fixes still
 *   update position and velocity, but the first one is applied with the heading gain zeroed,
 *   after which the state is `ALIGNED` again. Meanwhile the heading is a consider state and its
 *   variance grows with the propagation.
 *
 * With [HeadingAidingSettings.alignmentKnown] the state starts as `ALIGNED` with the
 * [mapAlignment] the caller set, and its uncertainty
 * ([HeadingAidingSettings.knownYawStandardDeviationRad],
 * [HeadingAidingSettings.knownPositionStandardDeviationMeters]) is added to the covariance at
 * the first sample. With [HeadingAidingSettings.useMagneticHeading] and a [mapFrame] that has a
 * geo-reference, the yaw is the one of the true north (`MapGeoReference.trueNorthYawRad`) with
 * [HeadingAidingSettings.magneticHeadingStandardDeviationRad] and the translation is the
 * one that puts the position at the time of the first fix on that fix (`a = fix − R p̂`, standard
 * deviation that of the fix); without a geo-reference the coarse initialisation is used.
 * `alignmentKnown` takes precedence over `useMagneticHeading`.
 *
 * **Absolute frames.** When [mapFrame] has a geo-reference and the state is `ALIGNED` or `LOST`
 * ([isGeoReferenced]), [getNedFrame] and [getEcefFrame] are obtained from the position in the map
 * and the geo-reference, with the heading referred to true north through the alignment. They
 * then need neither an initial location nor an attitude source with a north reference; see
 * [getEcefFrame].
 *
 * **Zero updates never apply a heading gain.** They keep the zeroed heading gain in every state.
 * At rest [headingCorrectionRad] is still not bit-exactly constant: tilt corrections about
 * different axes do not commute and leave a twist of second order, bounded by the product of
 * the accumulated tilt and the tilt applied (at most 2.45e-4 rad, 0.014°, in a 5 s stop of the
 * simulated walk). With [HeadingAidingSettings.estimateHeadingDrift] a zero update can also turn
 * the heading through the vertical gyroscope-bias state (1.3° in that stop).
 *
 * **Gyroscope bias about the vertical.** With the heading observable, the component of `b_g`
 * about the down axis is the heading drift rate of the injected attitude. It is removed from
 * `q_c` (the down component of `−C_b^n b_g dt`) only with
 * [HeadingAidingSettings.estimateHeadingDrift] and only while `ALIGNED`; otherwise the drift
 * about the down axis is left in, as without heading aiding. What it stands for depends on the
 * attitude source:
 *
 * - plain integration of the gyroscope: the gyroscope bias about the vertical;
 * - a fused attitude without magnetometer (complementary or Kalman filter without it, Android
 *   game rotation vector): its heading is still the integral of the gyroscope, so it is the
 *   part of that bias the source does not remove itself;
 * - a fused attitude with magnetometer (Android rotation vector): the heading does not drift
 *   steadily, the state stays near zero and what it picks up is the slow change of the magnetic
 *   disturbance along the path, which is not a bias.
 *
 * **Limits.** The filter is linear in the heading error, so the alignment handed to it must be
 * within a few tens of degrees (see [PoseErrorStateKalmanFilter]). The published pose keeps the
 * start heading of the first sample, so a heading correction rotates the published attitude by
 * the same small angle, and it reaches [poseTransformation] with the next sample. A filter
 * fault ([filterFaultCount]) restores the initial covariance and adds again the uncertainty the
 * alignment had when it was written, so what the fixes had learnt since then is lost. The
 * position
 * update is gated (see "Position fix gating" below), but only for the fixes the built-in updater
 * applies: a fix applied by [externalMeasurementUpdater] is not gated, the caller owns that
 * policy.
 *
 * **Distance in progress.** A distance between marks ([markDistanceStart]) must not change
 * because the map is aligned better: the fixes turn and move the track, not its length. Two
 * things are done for it (issue #82). The position clones of an open segment receive the
 * uncertainty of the alignment when it is added to the filter (the yaw through the lever arm from
 * the pivot to each mark, and the translation), so the fixes correct the marks and the current
 * position together. And when a position fix corrects the heading by `ε`, the part of the
 * correction of the horizontal velocity, and of the chord between the marks, that the heading
 * explains is applied as a rotation instead of a sum (a sum lengthens them by `ε²/2` at every
 * fix), and the horizontal errors of the covariance are rotated with their states: the tilt
 * and the position errors by the whole heading correction, the velocity errors by the angle the
 * velocity was turned ([PoseErrorStateKalmanFilter.rotateHorizontalErrors]). With exact sensors the fixes then change
 * the distance by less than 0.1 mm (before: 9 mm, 10.3 cm and 72.7 cm for fixes of 0.05, 0.5 and
 * 2 m in a walk of 44.7 m); with `TYPICAL_PHONE` errors the error is the same or slightly lower
 * (0.195, 0.44 and 1.26 m) and the reported standard deviation covers it as before (not with
 * fixes of 0.05 m: 0.40 of the runs). It applies to position fixes only: range updates that
 * correct the heading keep the linear correction and still change a distance in progress. See
 * "Distance and position fixes" in the distance estimation documentation.
 *
 * **Range updates.** With [PoseFilterSettings.rangeUpdateMode] other than [RangeUpdateMode.FIXES]
 * the built-in updater applies each range (enqueued with [enqueue]) with
 * [PoseErrorStateKalmanFilter.updateRange]: `δz = r − ‖p̂(t) − a‖`, `H = (0 0 −uᵀ 0 0)` and
 * `R = σ² + uᵀ Σ_ap u` (computed by the pipeline), multiplied by
 * [PoseFilterSettings.rangeNoiseInflation] and, when the innovation without the estimated offset of
 * the access point is positive (the measured range is longer than predicted, as in non-line-of-sight), by [PoseFilterSettings.positiveRangeInnovationInflation].
 * A range needs the map alignment, so it is used only while [headingAidingState] is not
 * [HeadingAidingState.UNALIGNED]; without heading aiding it is always ignored
 * ([ignoredRangeCount]). Per-range gate: `d² = δz² / S ≤ ConfidenceFactor.joint(rangeGateConfidence, 1)²`,
 * otherwise dropped ([rejectedRangeCount]) or applied with `R` multiplied by `d² / k²`
 * ([inflatedRangeCount]) depending on [PoseFilterSettings.rangeGateAction]; ranges are not
 * rate-limited. When ranges of several access points are dropped the covariance is made large
 * again ([PoseFilterSettings.rangeReinitialisationCount], [rangeReinitialisationCount]), and while
 * ranges are used and the device moves the propagation adds
 * [PoseFilterSettings.rangeAccelerationNoisePsd] for the error of the attitude source. A range applied counts for the timeout of the
 * aiding, like a fix. A range applied by [externalMeasurementUpdater] is not gated.
 *
 * Mixed use: with [RangeUpdateMode.RANGES] the built-in updater ignores the position fixes for the
 * filter update, but while [HeadingAidingState.UNALIGNED] they still feed the estimation of the
 * alignment; with [RangeUpdateMode.BOTH] both are applied, which counts the same information
 * twice if the fixes are computed from the same ranges (the filter then becomes over-confident).
 *
 * **Floor constraint.** With [PoseFilterSettings.floorConstraintEnabled] (off by default) the
 * height is held on one floor of the map (Groves 15.4.2, constant height / zero position
 * displacement in one axis; 15.2.2 for the use of a pseudo-measurement with a noise that covers the
 * unmodelled motion; 15.4.3 for the zero vertical velocity). After the zero updates of every
 * sample, while the device is not stationary (when stationary the zero updates already hold the
 * position), the constraint is a scalar vertical position update
 * (`δz = d_ref − d̂`, `R = (σ k)²`, `σ = floorHeightNoiseStandardDeviation`,
 * `k = sqrt(τ_ref / dt)` as in the zero updates; [PoseErrorStateKalmanFilter.updateVerticalPosition])
 * gated with `δz² / S ≤ ConfidenceFactor.joint(floorGateConfidence, 1)²` (a rejected update is only
 * counted, [rejectedFloorUpdateCount]) and, when
 * [PoseFilterSettings.floorVerticalVelocityUpdateEnabled], a zero vertical velocity update
 * ([PoseErrorStateKalmanFilter.updateVerticalVelocity]). The gain is restricted to the down
 * position and the down velocity (consider states): the optimal gain read the bounce of a hand as
 * tilt and bias error and made a flat walk 4 to 4.6 times worse horizontally in simulation.
 *
 * The reference `d_ref` (down displacement in the start frame) is the explicit height given with
 * [setFloorReferenceHeight] (`d_ref = mapAlignment.height − h`, `h` a height above the map floor)
 * or, if none, the filter's `dd` at the first sample after a [reset]. A floor change is detected
 * automatically (the down velocity low-pass filtered with time constant
 * [PoseFilterSettings.floorChangeWindowSeconds] above
 * [PoseFilterSettings.floorChangeVelocityThresholdMetersPerSecond], or a departure of the height from
 * `d_ref` above [PoseFilterSettings.floorChangeHeightThresholdMeters]) or reported with
 * [notifyFloorChange]; the constraint is then [FloorConstraintState.SUSPENDED] until the filtered
 * velocity has been quiet for [PoseFilterSettings.floorChangeSettleSeconds] and resumes with the
 * reference re-anchored. The constraint holds the very motion the detector looks for, so the
 * detector watches the vertical state without the corrections of the last one to two windows, and
 * when the constraint is suspended those corrections are given back to the height and the velocity
 * ([restoreInertialHeight]): the start of a climb is not lost. [floorConstraintState], [floorUpdateCount], [rejectedFloorUpdateCount] and
 * [suspendedSeconds] expose it.
 *
 * Limits (simulation only, not measured on a device; see the "Floor constraint" section of
 * pose-error-state-filter.adoc): after 3 m of stairs the error is at most 0.22 m, 0.39 m with
 * position fixes (about 9.1 m without the constraint), and after a 1 m ramp 0.23 m. A slope whose vertical speed is below
 * [PoseFilterSettings.floorChangeVelocityThresholdMetersPerSecond] is held as if it had ended once
 * it has been detected. In a lift the walker is at rest, so the zero updates hold the height: report
 * the new height with [notifyFloorChange]. An attitude source that diverges looks like a climb. With
 * ranges the horizontal error is 24 to 29% worse (16% with the Kalman attitude at 50 Hz). The
 * defaults are unvalidated orders of magnitude.
 *
 * **Position fix gating.** While the aiding is not [HeadingAidingState.UNALIGNED] (before the
 * alignment exists the fixes only feed its estimation and are never gated), each fix is checked
 * before it is applied, with the settings of [PoseFilterSettings]. The minimum interval, the
 * inflation, the gate confidence and action and the re-initialisation count are those of the
 * profile of the fix ([PositionFixMeasurement.profile]): the value the element of
 * [PoseFilterSettings.positionFixProfiles] overrides, or that of the class. The fixes handled by
 * each step are counted for all profiles ([appliedFixCount], [skippedFixCount],
 * [rejectedFixCount], [inflatedFixCount], [reinitialisationCount]) and per profile
 * ([getPositionFixCounts]).
 *
 * 1. A fix closer in time than [PoseFilterSettings.minPositionFixIntervalSeconds] to the last
 *    applied fix of the same source ([PositionFixMeasurement.sourceId]) is skipped
 *    ([skippedFixCount]): fixes of the same source are correlated, those of another source are
 *    not, so sources that interleave do not skip each other. The distance in time is absolute:
 *    a fix delivered late, older than the last applied one of its source, is skipped only if it
 *    is closer than the interval to it, and with an interval of 0 every fix is applied. The last
 *    applied time is kept for up to 8 sources; a further source takes the place of the one that
 *    was applied longest ago.
 * 2. The rotated covariance `R` is multiplied by [PoseFilterSettings.positionFixNoiseInflation].
 * 3. The normalised innovation squared `d² = δzᵀ (P + R)⁻¹ δz` of the filter is compared with
 *    `k²`, where `k = ConfidenceFactor.joint(positionFixGateConfidence, n)` for a fix of `n`
 *    components (2 or 3). `d² ≤ k²` applies the fix. Otherwise, with
 *    [PositionFixGateAction.REJECT] the fix is dropped ([rejectedFixCount]) and with
 *    [PositionFixGateAction.INFLATE] `R` is multiplied by `d² / k²` and the fix is applied
 *    ([inflatedFixCount], counted once the update has been applied; Groves 17.3.1). A `NaN`
 *    statistic is a rejection with either action.
 * 4. After [PoseFilterSettings.positionFixReinitialisationCount] consecutive rejections of the
 *    same source ([PositionFixMeasurement.sourceId]; 0 disables it) the position is replaced by
 *    the fix and its block of `P` by `R`
 *    ([PoseErrorStateKalmanFilter.reinitialisePosition]), so a source that is right after a
 *    large drift is not locked out ([reinitialisationCount]). Each source counts its own
 *    rejections, so the dropped fixes of two sources do not add up. Only dropped fixes count,
 *    and an applied fix of **any** source, also one applied with an inflated noise, ends the
 *    runs of every source: while the fixes of a source are applied the position is tracked,
 *    so a source that disagrees with it must not replace it. A re-initialisation and a filter
 *    fault end the runs of every source too, and so does [reset]. Runs are tracked for up to 8
 *    sources at once; a further source takes the place of the one that was rejected longest
 *    ago. The velocity is not measured by a position fix, so it is kept, but the variance of
 *    its replaced axes grows by `(|δz_last − δz_first| / (t_last − t_first))²`, with `δz` the
 *    innovations and `t` the times of the first and the last fix of the run of the source:
 *    the velocity error that explains how the disagreement with the fixes grew during the
 *    run. An offset that stays the same (a wrong
 *    start, a source that jumps) adds little, a velocity that diverged adds its error, which
 *    lets the next fixes correct it. With a count of 1 there is no run and nothing is added.
 *    Heading, tilt and the biases are not corrected by that fix. The fix that triggers it is
 *    counted as a re-initialisation and not as a rejection.
 * The geo-referenced frames with a map whose x axis is not along true north
 * ([MapGeoReference.trueNorthYawRad] other than zero) are covered by unit tests only, not by the
 * scenario tests.
 *
 * **Measured, in simulation only** (`HeadingAidingScenariosTest`: a simulated walk of 60 s,
 * consumer-grade sensor errors, position fixes of 4 m per axis every 3 s, 50 to 500 Hz, any
 * start yaw). The information bound of the yaw is 9.77° at 30 s and 7.50° at 60 s. With the
 * true attitude the alignment is taken at 12.5 s with an error of 24.2° rms, and the yaw error
 * is 19.4 to 19.8° rms at 30 s and 15.5 to 15.9° at 60 s, covered by
 * [mapYawStandardDeviation]; one run reaches 48.6°. With the Kalman attitude it is 27.4 to 35.8°
 * and 19.0 to 29.0°, biased and not covered; with the complementary attitude the yaw does not
 * converge. "Within 5° after 30 s" (issue #58) is not met. The error does not grow with a
 * heading drift of the source of up to 10 °/min. The initialisation is above 45° in 3 of 40
 * runs, and a bank of 12 yaw hypotheses, evaluated in test code, does not improve it. Every
 * default is an unvalidated order of magnitude, and nothing has been measured on a device.
 *
 * ## Sensor calibration
 *
 * When [measurementCorrector] is set, the accelerometer is corrected with it instead of with the
 * bias Android reports: `f = Ma⁻¹ (f_raw − b_a)`, applied to the raw NED sample (the bias Android
 * reports is not subtracted again, the corrector replaces it). The same corrected specific force
 * feeds the mechanisation, the covariance propagation and the stationarity detector. The detector
 * also receives the corrected angular speed `ω = Mg⁻¹ (ω_raw − b_g − Gg f)`, computed with the
 * corrected specific force of the same sample. A sensor the corrector has no parameters for keeps
 * the bias Android reports. Without a corrector nothing changes: the measurements are compensated
 * by the bias Android reports only.
 *
 * **Interaction with the filter.** The accelerometer-bias state of the Kalman filter (see
 * [getAccelerometerBias]) is estimated on top of the corrected specific force, so with a
 * calibration it is the *residual* bias left after it (the bias that changed since the
 * calibration, plus its error), expected to be smaller than without one. The corrector is not
 * thread safe: do not change its parameters while samples are being processed.
 *
 * ## Assumptions and limits
 *
 * - **Flat earth.** The navigation frame is a tangent plane fixed at the start: Earth rotation
 *   (Coriolis) and transport rate are ignored. They amount to about 1e-4 m/s², two orders of
 *   magnitude below the accelerometer bias of a phone.
 * - **Gravity** is constant: its norm is evaluated once, with the WGS84 model at the initial
 *   location when one is given, otherwise the standard gravity 9.80665 m/s². It always points
 *   along the down axis of the navigation frame.
 * - **Drift.** Position comes from a double integration, so any attitude or accelerometer error
 *   grows quadratically with time: 0.1 degrees of tilt error is about 0.85 m after 10 s. In the
 *   pure mechanisation the result is only useful for a few seconds. The filter bounds the drift
 *   only while the device is detected at rest; between rests the error grows as before and
 *   [positionStandardDeviation] says by how much.
 * - **Constant velocity looks like rest.** An IMU cannot tell uniform motion from rest, and a
 *   slow, smooth movement can be detected as stationary (see [StationarityDetector]); a
 *   zero-velocity update applied then is wrong. Conversely, a device held in a hand that
 *   wobbles more than the detector tolerates (about 0.2° at 5 Hz with the default settings) is
 *   never detected as stationary, and its position then drifts as in the pure mechanisation.
 * - **Observability.** Heading error and the gyroscope bias about the vertical are not
 *   observable from zero-velocity updates at rest (Groves §15.3.2). Without heading aiding the
 *   filter therefore never corrects the heading and the processor does not remove the estimated
 *   drift about the down axis: the heading of the pose is the heading of the injected attitude,
 *   a heading drift of the attitude source is not corrected and the component of
 *   [getGyroscopeBias] about the vertical is not meaningful. With heading aiding (see *Heading
 *   aiding*) position fixes correct the heading while the device moves.
 *   With a constant attitude a horizontal accelerometer bias cannot be told apart from a tilt
 *   error: the filter corrects their sum, which is what drives the position, and splits it
 *   between both according to their variances.
 * - **No zero-angular-rate update.** It would observe the bias of the gyroscope given to
 *   [process], while `b_g` is the drift rate of the injected attitude (see *Attitude
 *   correction*). The gyroscope is only used by the stationarity detector.
 * - **Small errors.** The filter is linear: the attitude error must stay within a few degrees.
 * - **Attitude source.** The zero updates cannot recover position lost while the device moves.
 *   An injected attitude that takes linear acceleration for tilt (the complementary filter does)
 *   leaves an error of 0.27 to 0.30 m after a simulated 0.5 m move, whatever the filter does
 *   afterwards.
 * - **Not validated on a device.** Every figure comes from simulated sensor streams, and the
 *   default settings are orders of magnitude, not values tuned on a phone. The filter is local
 *   to this library and is meant to be replaced by the one of `irurueta-navigation-inertial`
 *   (issue #35).
 * - **Threading.** Instances are not thread-safe; call every method from the same thread.
 *   No memory is allocated per processed sample.
 *
 * ## Units
 *
 * Timestamps are nanoseconds, accelerations m/s², angular rates rad/s, velocities m/s, distances
 * meters. Latitude and longitude of the derived NED frame are radians.
 *
 * ## References
 *
 * P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*,
 * 2nd ed.: section 2.5 (frame transformations, eq. 2.150 for `C_n^e`), sections 5.3 and 5.4
 * (navigation equations in the Earth and local navigation frames), section 14.2 (error-state
 * system model, eq. 14.63 to 14.84) and section 15.3 (zero updates, eq. 15.26 to 15.33).
 *
 * ## Pedestrian dead reckoning
 *
 * Everything in this section only happens when [pedestrianSettings] is given (it needs
 * [filterSettings]); without them every result is bit-identical. While a person walks with the
 * phone in the hand the zero updates never fire and the inertial position drifts as `t²`. The
 * step detector, the activity classifier and the step length model of the `pdr` package
 * ([PedestrianSettings]) turn every step into a speed `Δr/τ` along the walking direction
 * `ψ_nav + ψ_bh` and [applyPedestrianUpdate] applies it to the filter, only while the activity
 * is [ActivityState.WALKING] and the device is not stationary. It is a horizontal velocity
 * pseudo-measurement (gain restricted to velocity and position, heading is a consider state).
 * [stepCount], [activityState], [pedestrianUpdateCount] and [rejectedPedestrianUpdateCount]
 * report what happened. The error of the position is then bounded by the error of the step
 * length (a fraction of the distance walked) instead of growing as `t²`. Limits: the phone must
 * be held in a way that the first body axis is not vertical, the step length model is a
 * consumer default unless `c0` is calibrated with position fixes ([stepLengthOffset] and
 * [stepLengthOffsetVariance] give the calibration, to be used in a later walk), and nothing has been
 * measured on a device. See the *Pedestrian dead reckoning* page (pedestrian-dead-reckoning.adoc).
 *
 * ## Map position at a past time
 *
 * With [externalSettings] the state of every sample is kept in a short history
 * ([ExternalMeasurementSettings.historyWindowSeconds], 2 s by default), which is what lets a
 * delayed measurement be compared with the state of its own time. [getMapPositionAt] reads that
 * history: it gives the map position `(x, y, height)` the device had at a timestamp of the clock
 * of the samples, interpolated linearly between the two stored states around it and converted
 * with [mapFrame] and [mapAlignment], into a reusable [HistoricMapPosition] and with a
 * [HistoricPositionStatus]. It is meant to give a place to a reading that carries a timestamp but
 * no position (a radio scan, for example). Nothing is allocated by a query.
 *
 * **A past position is a snapshot of today's best estimate, not a replay.** Every correction fed
 * back to the nominal state (a zero update, a position fix, a range, the floor constraint)
 * shifts the whole history by the same amount, and the conversion to the map uses the
 * **current** [mapAlignment]. So the position of one past time changes between two queries when
 * a correction is applied or the alignment changes in between: it is where the processor now
 * thinks the device was, not what [getMapPosition] returned then. The shift is one translation
 * for the whole window (the error is assumed to have changed little in it) and the history is
 * not smoothed: a correction of the heading does not turn the stored track.
 *
 * **Covariance.** With a filter the result also carries a covariance in the map axes: the
 * *current* position block of the filter, as [getPositionCovariance] gives it
 * ([HistoricMapPosition.HistoricCovarianceSource.CURRENT]). It is an approximation valid while
 * the requested time is recent, it costs nothing per sample and it is not smoothed (it does not
 * shrink with what later measurements taught about that time). Storing the position block the
 * filter had at every sample and reporting the one of the requested time was implemented,
 * measured and removed (#94): in simulation its share of errors inside the 95 % region was not
 * closer to 0.95 than that of the current block at the three rates (0.810 against 0.807 at
 * 50 Hz, 0.866 against 0.865 at 200 Hz and 0.894 against 0.896 at 500 Hz), because a later
 * correction moves the stored position and not a stored matrix (figures in
 * `HistoricMapPositionCovarianceScenariosTest`).
 *
 * **Availability.** The query answers [HistoricPositionStatus.NOT_AVAILABLE] without
 * [externalSettings] and until a sample is processed after construction, after [reset] or after
 * this processor has replaced another one; [HistoricPositionStatus.NOT_ALIGNED] while the
 * heading aiding is [HeadingAidingState.UNALIGNED]; [HistoricPositionStatus.TOO_OLD] and
 * [HistoricPositionStatus.IN_FUTURE] outside the window, with the rule of the measurements (a
 * time older than the window is too old whatever the ring still holds).
 *
 * ## Global coordinates
 *
 * Position fixes can also be given in geodetic or ECEF coordinates
 * ([enqueue] of a [GlobalPositionFixMeasurement]), and the current and past position can be read
 * in them ([getGlobalPosition], [getGlobalPositionAt]), with its covariance in the NED axes at
 * the map origin and in ECEF axes. A global fix is converted on the thread that processes the
 * samples into a map fix, with the geo-reference of [mapFrame], and then handled as any map fix.
 * Without a geo-reference it is rejected with [MeasurementStatus.REJECTED_NO_GEO_REFERENCE],
 * unless [ExternalMeasurementSettings.createGeoReferenceFromFirstFix] (which needs
 * [headingAidingSettings]) lets the first one create a map with its origin at the fix, x east
 * and y north. Outputs need a geo-reference and, with heading aiding, a state other than
 * [HeadingAidingState.UNALIGNED]; [GlobalPositionStatus] tells why there is no answer. In
 * simulation the positions equal those of the same fixes given in map coordinates to under
 * 0.1 mm. A horizontal-only first fix gives an origin of height 0, and nothing is measured on a
 * device. See *Global inputs and outputs* of external-measurements.adoc.
 *
 * @param initialLocation location of the device at the first sample, or `null` when unknown. It
 * is only used to evaluate gravity and to derive absolute frames. The instance is copied: it is
 * never modified, and later changes made to it by the caller have no effect on this processor.
 * @param initialVelocity velocity of the device at the first sample, in the local navigation
 * frame (NED) and m/s. Defaults to zero (device at rest). The instance is copied, like the
 * location: later changes made to it by the caller have no effect on this processor.
 * @param stationarityDetectorSettings settings of the stationarity detector that triggers the
 * zero updates. Only used in the filtered mode. When they carry neither a gravity norm nor a
 * location, [gravityNorm] is used, so the detector and the mechanisation agree on gravity; see
 * the property of the same name.
 * @property processorListener listener notified every time a new pose is available, or `null`.
 * @property filterSettings tuning of the error-state Kalman filter and of its zero updates, or
 * `null` (the default) to run the pure mechanisation with no filter, no stationarity detection
 * and no corrections.
 * @property distanceSettings settings of the distance and path length between two marked points
 * (see [markDistanceStart], [markDistanceEnd] and [getDistance]), or `null` (the default) for no
 * distance estimation, which adds no work to the processing of a sample. The augmented states
 * that give the variances are only allocated when there is a filter ([filterSettings]) and
 * [DistanceSettings.needsAugmentation] holds, or when there is heading aiding
 * ([headingAidingSettings]): the position clones are also what lets a position fix correct the
 * marks together with the current position, so they exist then even if the uncertainty is not
 * requested (it is not reported). Otherwise the values are plain integrals of the nominal state.
 * Without the uncertainty the deviations are `NaN`.
 * @property externalSettings settings of the queue and the history used to process measurements
 * that do not come from the sensors (position fixes and ranges in a map frame, see [enqueue],
 * [mapFrame], [mapAlignment] and [processPendingMeasurements]), or `null` (the default) for none,
 * which adds a single null check per sample.
 * @property headingAidingSettings settings of the heading aiding (see *Heading aiding* in the
 * class documentation): the estimation of [mapAlignment] from position fixes and the correction
 * of the heading with them, or `null` (the default) for none, which leaves every result
 * bit-identical. It needs [externalSettings] and [filterSettings].
 * @property pedestrianSettings settings of the pedestrian dead reckoning (see *Pedestrian dead
 * reckoning* in the class documentation), or `null` (the default) for none, which leaves every
 * result bit-identical. It needs [filterSettings].
 * @throws IllegalArgumentException if [headingAidingSettings] is given and [externalSettings] or
 * [filterSettings] is `null`, or if [pedestrianSettings] is given and [filterSettings] is `null`,
 * or if [ExternalMeasurementSettings.createGeoReferenceFromFirstFix] is set without
 * [headingAidingSettings].
 * @see "Pose mechanisation" page (pose-mechanisation.adoc) of the documentation site.
 * @see "Pose error-state Kalman filter" page (pose-error-state-filter.adoc) of the documentation
 * site.
 * @see "Stationarity detection and zero updates" page (stationarity-zero-updates.adoc) of the
 * documentation site.
 */
class LocalPoseProcessor(
    initialLocation: Location? = null,
    initialVelocity: NEDVelocity = NEDVelocity(),
    var processorListener: OnProcessedListener? = null,
    val filterSettings: PoseFilterSettings? = null,
    stationarityDetectorSettings: StationarityDetectorSettings = StationarityDetectorSettings(),
    val distanceSettings: DistanceSettings? = null,
    val externalSettings: ExternalMeasurementSettings? = null,
    val headingAidingSettings: HeadingAidingSettings? = null,
    val pedestrianSettings: PedestrianSettings? = null
) {
    /**
     * Corrector of the systematic errors of the accelerometer and the gyroscope, or `null` (the
     * default) to compensate only the bias Android reports. See *Sensor calibration* in the
     * class documentation. It takes effect from the next processed sample; set it before the
     * first sample, or call [reset] afterwards, so that a run does not mix both compensations.
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null

    /**
     * Map frame in which external measurements are expressed and the map outputs
     * ([getMapPosition], [getMapVelocity], [getMapHeading], [PositionFrame.MAP]) are given.
     * Not thread safe: change it from the thread that processes the samples.
     *
     * A re-anchoring (see [reanchoringListener]) replaces a map created by the library with
     * another one. **The library owns and reuses those instances**: a frame read from here, and
     * its geo-reference, keep their values until the next move and are overwritten by the one
     * after it. Do not hold them; copy the values, or take the ones given to the listener. This
     * also applies to a library-created frame read here and given to another processor or
     * estimator with re-anchoring: its moves can overwrite the shared instance.
     */
    var mapFrame: MapFrame = MapFrame()
        set(value) {
            field = value
            prepareReanchoring(value)
        }

    /**
     * Pose of the start frame of this processor in the map (see [MapAlignment]); identity by
     * default. Not thread safe: change it from the thread that processes the samples.
     *
     * Without heading aiding it is only an input. With [headingAidingSettings] it is also an
     * output: the coarse initialisation (or the first fix, with
     * [HeadingAidingSettings.useMagneticHeading]) writes x, y and yaw, and the height when the
     * fix is 3D, **into the instance held here**, once, when [headingAidingState] becomes
     * [HeadingAidingState.ALIGNED]; later heading corrections do not change it (they go to
     * [headingCorrectionRad]). The values it had before are kept and [reset] puts them back,
     * because the start frame changes with a reset.
     *
     * Assign this property to give a new alignment: the assigned instance becomes the alignment
     * of the caller, the one [reset] keeps, and while the state is
     * [HeadingAidingState.UNALIGNED] the coarse initialisation starts again without the fixes
     * stored so far. A change made directly to the fields of the instance is not noticed: it
     * does not restart the initialisation, and it is lost at [reset] when the alignment had been
     * estimated or re-anchored. An alignment that is known beforehand is only trusted with
     * [HeadingAidingSettings.alignmentKnown]; otherwise it is replaced by the estimated one.
     *
     * A re-anchoring of a map created by the library also writes into the instance held here:
     * the alignment then has no translation, and its yaw is that in the new map. The values of
     * the caller, estimated or known, are converted to the new map too, and [reset] puts those
     * back: the same place and direction as before the moves.
     */
    var mapAlignment: MapAlignment = MapAlignment()
        set(value) {
            field = value
            headingAiding?.let {
                it.alignmentReplaced = false
                if (headingAidingState == HeadingAidingState.UNALIGNED) {
                    it.initializer.clear()
                }
            }
        }

    /**
     * Updater offered every accepted external measurement with its aligned innovation, or `null`
     * (the default) for none. Called on the thread that processes the samples.
     *
     * With [headingAidingSettings] it is still offered every measurement first; a position fix
     * for which it is `null` or returns `false` is then handled by the built-in updater of the
     * heading aiding (see the class documentation), and one for which it returns `true` is not:
     * such a fix does not feed the initialisation of the alignment, so with an updater that
     * applies every fix the alignment must be given ([HeadingAidingSettings.alignmentKnown]).
     * Once there is an alignment, a fix applied here counts for the timeout of the aiding like
     * one applied by the built-in updater.
     */
    var externalMeasurementUpdater: ExternalMeasurementUpdater? = null

    /**
     * Listener notified of every processed external measurement, accepted or rejected, or `null`.
     * Called on the thread that processes the samples with a reused result.
     */
    var externalMeasurementListener: OnExternalMeasurementProcessedListener? = null

    /**
     * Listener notified once per re-initialisation of the position by a fix and of the covariance
     * by rejected ranges, or `null` (the default). Called on the thread that processes the
     * samples; see [OnReinitialisationListener] for what the getters hold during the call.
     */
    var reinitialisationListener: OnReinitialisationListener? = null

    /**
     * Listener notified once per re-anchoring, or `null` (the default). Called on the thread
     * that processes the samples, after the state has been re-expressed in the new map.
     *
     * **Re-anchoring.** With [ExternalMeasurementSettings.reanchoringDistanceMeters] set, and
     * while [mapFrame] is a map created by the library and [headingAidingState] is
     * [HeadingAidingState.ALIGNED] or [HeadingAidingState.LOST], the origin of the map is moved
     * to the latitude and longitude of the device (at the height of the old origin) as soon as a
     * processed sample leaves the device farther than that distance, horizontally, from the
     * origin. It is checked after the external measurements of the sample, so [processorListener]
     * has already received the pose of that sample in the old frame. Maps given by the caller
     * never move (see [mapPlaneStatus]).
     *
     * The move is a rigid transform of everything kept in the local frame: position, velocity,
     * the covariance of the filter, the marks of a distance, the history of past positions, the
     * queued measurements given in map coordinates, the reference of the floor constraint and
     * the calibration of the step model. The attitude is not tilted. **Global coordinates**
     * ([getGlobalPosition], [getGlobalPositionAt], [getEcefFrame]) **are continuous; the local
     * pose, local displacements and map coordinates jump.** Measurements submitted afterwards
     * in map coordinates are read in the new map. Nothing is allocated.
     */
    var reanchoringListener: OnReanchoringListener? = null

    /**
     * Number of re-anchorings since construction or [reset] (see [reanchoringListener]).
     */
    var reanchoringCount = 0
        private set

    /**
     * Whether the device is within the range of the plane of [mapFrame]: its horizontal distance
     * from the map origin against
     * [ExternalMeasurementSettings.DEFAULT_REANCHORING_DISTANCE_METERS], whatever the value of
     * [ExternalMeasurementSettings.reanchoringDistanceMeters]. It is meant for maps given by the
     * caller, which never move. [MapPlaneStatus.NOT_AVAILABLE] before the first sample, when
     * [mapFrame] has no geo-reference and, with heading aiding, while [headingAidingState] is
     * [HeadingAidingState.UNALIGNED]. Thread that processes the samples only.
     */
    val mapPlaneStatus: MapPlaneStatus
        get() {
            if (!initialized || mapFrame.geoReference == null ||
                (headingAiding != null && headingAidingState == HeadingAidingState.UNALIGNED)
            ) {
                return MapPlaneStatus.NOT_AVAILABLE
            }
            return if (distanceFromMapOrigin() >
                ExternalMeasurementSettings.DEFAULT_REANCHORING_DISTANCE_METERS
            ) {
                MapPlaneStatus.BEYOND_RANGE
            } else {
                MapPlaneStatus.WITHIN_RANGE
            }
        }

    /**
     * Number of external measurements dropped because the queue was full.
     */
    val externalDroppedCount: Long
        get() = externalPipeline?.droppedCount ?: 0L

    /**
     * Number of external measurements older than the history window.
     */
    val externalStaleCount: Long
        get() = externalPipeline?.staleCount ?: 0L

    /**
     * Number of external measurements rejected as not valid or not ready.
     */
    val externalInvalidCount: Long
        get() = externalPipeline?.invalidCount ?: 0L

    /**
     * Number of external measurements accepted and offered to the updater.
     */
    val externalProcessedCount: Long
        get() = externalPipeline?.processedCount ?: 0L

    /**
     * Copy of the location given at construction, or `null` when none was given.
     * It is never written after construction: the estimated position is not stored into it.
     */
    val initialLocation: Location? = initialLocation?.let { Location(it) }

    /**
     * Copy of the velocity given at construction: velocity of the device at the first sample, in
     * the local navigation frame (NED) and m/s. Every run starts from the values it had at
     * construction, even if this instance is modified afterwards.
     */
    val initialVelocity: NEDVelocity =
        NEDVelocity(initialVelocity.vn, initialVelocity.ve, initialVelocity.vd)

    /**
     * Norm of gravity used to compensate the accelerometer, in m/s².
     * It is evaluated once: with the WGS84 gravity model (Groves eq. 2.134 to 2.139) at
     * [initialLocation] when there is one, otherwise it is the standard gravity 9.80665 m/s².
     */
    val gravityNorm: Double = this.initialLocation?.let {
        NEDGravityEstimator.estimateGravityAndReturnNew(Math.toRadians(it.latitude), it.altitude)
            .norm
    } ?: STANDARD_GRAVITY

    /**
     * Settings the stationarity detector runs with in the filtered mode. They are the ones given
     * at construction, except that when those carry neither a gravity norm nor a location their
     * gravity norm is set to [gravityNorm], so that the detector tests the specific force against
     * the same gravity the mechanisation removes. Not used in the pure mechanisation.
     */
    val stationarityDetectorSettings: StationarityDetectorSettings =
        if (stationarityDetectorSettings.gravityNorm == null &&
            stationarityDetectorSettings.location == null
        ) {
            stationarityDetectorSettings.copy(gravityNorm = gravityNorm)
        } else {
            stationarityDetectorSettings
        }

    /**
     * Pose of the device relative to the start, expressed in the start frame with ENU-style
     * axes: the rotation converts device (body) coordinates into start-frame coordinates and the
     * translation is the displacement from the start position in meters.
     * The same instance is reused and updated by every call to [process] and [reset].
     */
    val poseTransformation = EuclideanTransformation3D()

    /**
     * Time elapsed between the last two processed samples, in seconds.
     * It is zero until two samples have been processed.
     */
    var timeIntervalSeconds = 0.0
        private set

    /**
     * Whether the device was detected as stationary at the last processed sample, which is when
     * zero updates are applied. Always `false` in the pure mechanisation, before the detector
     * window (0.5 s by default) is filled, and for samples processed without a gyroscope
     * measurement.
     */
    var isStationary = false
        private set

    /**
     * Confidence between 0 and 1 of the stationarity detector at the last processed sample
     * ([StationarityDetector.confidence]). It is 0 whenever [isStationary] is `false`. The
     * closer to 1, the smaller the noise assumed by the zero-velocity update.
     */
    var stationarityConfidence = 0.0
        private set

    /**
     * Number of times, since the last [reset], a zero update failed because the covariance of
     * the filter was no longer positive definite. Each time the covariance is restored to its
     * initial value, the update is skipped and the pose is kept. It stays 0 in normal operation;
     * a growing value means the filter settings are not usable (for example a measurement noise
     * so small that its square underflows).
     */
    var filterFaultCount = 0
        private set

    /**
     * Number of position fixes, since the last [reset], applied to the filter by the built-in
     * updater, those applied with an inflated noise included. A fix that re-initialised the
     * position is counted in [reinitialisationCount] instead, so that the applied, skipped and
     * rejected fixes and the re-initialisations add up to every fix the gate handled. A fix whose
     * update ended in a filter fault ([filterFaultCount]) is not counted.
     */
    var appliedFixCount = 0
        private set

    /**
     * Number of position fixes, since the last [reset], dropped by the gate
     * ([PositionFixGateAction.REJECT]). Only fixes of the built-in updater are gated.
     */
    var rejectedFixCount = 0
        private set

    /**
     * Number of position fixes, since the last [reset], that failed the gate and were applied
     * with an inflated noise ([PositionFixGateAction.INFLATE]). A fix whose update ended in a
     * filter fault ([filterFaultCount]) was not applied and is not counted.
     */
    var inflatedFixCount = 0
        private set

    /**
     * Number of ranges, since the last [reset], dropped by the gate
     * ([PositionFixGateAction.REJECT] in [PoseFilterSettings.rangeGateAction]). Only ranges of the
     * built-in updater are gated.
     */
    var rejectedRangeCount = 0
        private set

    /**
     * Number of ranges, since the last [reset], that failed the gate and were applied with an
     * inflated noise ([PositionFixGateAction.INFLATE]). A range whose update ended in a filter
     * fault ([filterFaultCount]) was not applied and is not counted.
     */
    var inflatedRangeCount = 0
        private set

    /**
     * Number of ranges, since the last [reset], that the built-in updater did not use: received
     * while [headingAidingState] is [HeadingAidingState.UNALIGNED] (which includes a processor
     * without heading aiding), with [PoseFilterSettings.rangeUpdateMode] equal to
     * [RangeUpdateMode.FIXES], closer than [PoseFilterSettings.minRangeDistanceMeters] to the
     * located point, or without a usable (finite and positive) variance or innovation.
     */
    var ignoredRangeCount = 0
        private set

    /**
     * Number of times, since the last [reset], that the covariance was made large again because
     * the gate dropped ranges of several access points, see
     * [PoseFilterSettings.rangeReinitialisationCount].
     */
    var rangeReinitialisationCount = 0
        private set

    /**
     * Number of position fixes, since the last [reset], skipped because their timestamp is
     * closer than [PoseFilterSettings.minPositionFixIntervalSeconds] to that of the last applied
     * fix of the same source.
     */
    var skippedFixCount = 0
        private set

    /**
     * Number of times, since the last [reset], the position was replaced by a fix after
     * [PoseFilterSettings.positionFixReinitialisationCount] consecutive rejections of the gate of
     * the fixes of one source.
     */
    var reinitialisationCount = 0
        private set

    /**
     * State of the floor (constant height) constraint, see
     * [PoseFilterSettings.floorConstraintEnabled]. It is [FloorConstraintState.INACTIVE] when the
     * constraint is disabled, without filter, or before the first sample after a [reset].
     */
    @Volatile
    var floorConstraintState = FloorConstraintState.INACTIVE
        private set

    /**
     * Number of vertical position updates of the floor constraint applied since the last
     * [reset]. An update that ended in a filter fault ([filterFaultCount]) is not counted.
     */
    var floorUpdateCount = 0
        private set

    /**
     * Number of vertical position updates of the floor constraint dropped by the gate
     * ([PoseFilterSettings.floorGateConfidence]) since the last [reset].
     */
    var rejectedFloorUpdateCount = 0
        private set

    /**
     * Number of steps counted as walking since the last [reset], or 0 without
     * [pedestrianSettings]. Steps detected while the activity is not [ActivityState.WALKING]
     * (for example the gestures of an augmented reality session) are not counted.
     */
    val stepCount: Int
        get() = pedestrian?.classifier?.walkingStepCount ?: 0

    /**
     * Activity the pedestrian dead reckoning currently recognises, or [ActivityState.UNKNOWN]
     * without [pedestrianSettings].
     */
    val activityState: ActivityState
        get() = pedestrian?.classifier?.state ?: ActivityState.UNKNOWN

    /**
     * Number of pedestrian updates applied to the filter since the last [reset]. An update that
     * ended in a filter fault ([filterFaultCount]) is not counted.
     */
    var pedestrianUpdateCount = 0
        private set

    /**
     * Number of pedestrian updates dropped by the gate ([PedestrianSettings.gateConfidence])
     * since the last [reset].
     */
    var rejectedPedestrianUpdateCount = 0
        private set

    /**
     * Current estimate of the offset `c0` of the step length, in meters, or `NaN` without
     * [pedestrianSettings]. It changes only with [PedestrianSettings.estimateStepLength]. [reset]
     * returns it to its initial value: to use a calibration in a later walk, read it with
     * [stepLengthOffsetVariance] before that and give both to
     * [com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings].
     */
    val stepLengthOffset: Double
        get() = pedestrian?.model?.c0 ?: Double.NaN

    /**
     * Current variance of [stepLengthOffset], in m², or `NaN` without [pedestrianSettings].
     */
    val stepLengthOffsetVariance: Double
        get() = pedestrian?.model?.c0Variance ?: Double.NaN

    /**
     * Current estimate of the boresight angle, in radians, or `NaN` without
     * [pedestrianSettings]. It stays at its initial value unless
     * [PedestrianSettings.estimateBoresight], and [reset] returns it to it.
     */
    val boresightAngle: Double
        get() = pedestrian?.calibrator?.boresight ?: Double.NaN

    /**
     * Current standard deviation of the boresight angle, in radians, or `NaN` without
     * [pedestrianSettings]. It stays at its initial value until position fixes determine the angle.
     */
    val boresightStandardDeviation: Double
        get() = pedestrian?.calibrator?.boresightVariance?.let { sqrt(it) } ?: Double.NaN

    /**
     * Time, in seconds and since the last [reset], that the floor constraint has spent in
     * [FloorConstraintState.SUSPENDED].
     */
    var suspendedSeconds = 0.0
        private set

    /**
     * Whether this processor runs the error-state Kalman filter (`true` when [filterSettings]
     * was given) or the pure mechanisation.
     */
    val isFilterEnabled: Boolean
        get() = driftFilter != null

    /**
     * Standard deviation of the position error estimated by the filter, in meters: the root sum
     * square of the three axes, `sqrt(P_nn + P_ee + P_dd)` of the position block of the error
     * covariance, which does not depend on the frame. It starts at
     * `sqrt(3)` times [PoseFilterSettings.initialPositionStandardDeviation], grows while the
     * device moves and shrinks with the zero updates. It is the filter's own estimate of the
     * drift, as good as its tuning. `NaN` in the pure mechanisation.
     */
    val positionStandardDeviation: Double
        get() = blockStandardDeviation(PoseErrorStateKalmanFilter.POSITION_INDEX)

    /**
     * Standard deviation of the velocity error estimated by the filter, in m/s: the root sum
     * square of the three axes of the velocity block of the error covariance. `NaN` in the pure
     * mechanisation.
     */
    val velocityStandardDeviation: Double
        get() = blockStandardDeviation(PoseErrorStateKalmanFilter.VELOCITY_INDEX)

    /**
     * State of the heading aiding (see *Heading aiding* in the class documentation). Always
     * [HeadingAidingState.UNALIGNED] without [headingAidingSettings]. With
     * [HeadingAidingSettings.alignmentKnown] it is [HeadingAidingState.ALIGNED] from
     * construction and after [reset].
     */
    var headingAidingState: HeadingAidingState = HeadingAidingState.UNALIGNED
        private set

    /**
     * Standard deviation of the yaw of the map alignment, in radians: `sqrt(P[ψ_d, ψ_d])`, the
     * heading state of the filter, which once aligned holds the remaining error of
     * [MapAlignment.yawRad] together with the heading error of the injected attitude (they are
     * one quantity, see the class documentation). It is therefore the standard deviation of
     * [getMapHeading] as the filter estimates it, as good as its tuning. `NaN` while
     * [headingAidingState] is [HeadingAidingState.UNALIGNED], which includes a processor without
     * heading aiding. With [HeadingAidingSettings.alignmentKnown] the uncertainty of the known
     * alignment is only included from the first sample on.
     */
    val mapYawStandardDeviation: Double
        get() {
            val filter = driftFilter?.filter
            if (filter == null || headingAidingState == HeadingAidingState.UNALIGNED) {
                return Double.NaN
            }
            val heading = PoseErrorStateKalmanFilter.HEADING_INDEX
            // rounding can leave a tiny negative variance on a state known exactly
            return sqrt(filter.getCovarianceAt(heading, heading).coerceAtLeast(0.0))
        }

    /**
     * Accumulated heading correction, in radians: the twist about the down axis of the
     * accumulated attitude correction `q_c` (see *Attitude correction* in the class
     * documentation), positive clockwise seen from above, within `(-π, π]`. It is what has been
     * added to the heading of the injected attitude. A diagnostic: it is zero in the pure
     * mechanisation, a zero update applies no rotation about the down axis in any state (two
     * tilt corrections about different axes do not commute, which leaves a twist of second
     * order, the product of both angles, and nothing else), and it changes with position fixes
     * while [headingAidingState] is [HeadingAidingState.ALIGNED] and, with
     * [HeadingAidingSettings.estimateHeadingDrift], with the removal of the estimated heading
     * drift.
     */
    val headingCorrectionRad: Double
        get() {
            val a = attitudeCorrection.a
            val d = attitudeCorrection.d
            return atan2(2.0 * a * d, a * a - d * d)
        }

    /**
     * Whether [getNedFrame] and [getEcefFrame] are obtained from the geo-reference of the map
     * instead of [initialLocation]: `true` when [mapFrame] has a [MapFrame.geoReference] and
     * [headingAidingState] is [HeadingAidingState.ALIGNED] or [HeadingAidingState.LOST], that is,
     * when the pose of the start frame in a map whose place on Earth is known has been estimated
     * or given. Both frames are then valid without an initial location and without a north
     * reference in the injected attitude (an attitude source without magnetometer). Always
     * `false` without [headingAidingSettings].
     */
    val isGeoReferenced: Boolean
        get() = mapFrame.geoReference != null &&
                headingAidingState != HeadingAidingState.UNALIGNED

    /**
     * Notified when a global position fix creates the geo-reference of the map
     * ([ExternalMeasurementSettings.createGeoReferenceFromFirstFix]), with the new [mapFrame],
     * after it has been assigned. Called on the thread that processes the samples, at most once
     * while that frame stays. Used by the estimator to keep the frame when it rebuilds its
     * processor.
     */
    internal var onMapFrameCreated: ((MapFrame) -> Unit)? = null

    /**
     * Rotation instance held by [poseTransformation].
     */
    private val poseRotation = Quaternion()

    /**
     * Normalised body-to-navigation attitude of the last processed sample.
     */
    private val nedAttitude = Quaternion()

    /**
     * Inverse of the initial heading twist `q_h`.
     */
    private val inverseHeading = Quaternion()

    /**
     * Attitude relative to the start frame in NED-style axes: `q_h⁻¹ ⊗ q`.
     */
    private val relativeAttitude = Quaternion()

    /**
     * Accelerometer measurement converted to NED, reused between samples.
     */
    private val nedMeasurement = AccelerometerSensorMeasurement()

    /**
     * Bias-compensated (or corrected, see [measurementCorrector]) specific force in the body
     * frame, reused between samples.
     */
    private val specificForce = AccelerationTriad()

    /**
     * Corrector used for the sample being processed. [measurementCorrector] is read once per
     * sample and kept here, because it can be changed from another thread between the steps of
     * one sample.
     */
    private var sampleCorrector: MeasurementCorrector? = null

    /**
     * Gyroscope measurement converted to NED, reused between samples.
     */
    private val nedGyroscope = GyroscopeSensorMeasurement()

    /**
     * Corrected angular speed in the body frame, reused between samples.
     */
    private val angularSpeed = AngularSpeedTriad()

    /**
     * Scratch array used for point conversions between NED and ENU.
     */
    private val point = DoubleArray(COMPONENTS)

    /**
     * Normalised attitude injected with the sample being processed, before the accumulated
     * correction.
     */
    private val injectedAttitude = Quaternion()

    /**
     * Accumulated attitude correction `q_c`: a rotation of the navigation frame applied on the
     * left of every injected attitude. Identity in the pure mechanisation.
     */
    private val attitudeCorrection = Quaternion()

    /**
     * `C_b^n` of the corrected attitude of the last processed sample, in row-major order.
     */
    private val bodyToNav = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Specific force of the last processed sample in the body frame after subtracting
     * [accelerometerBias], in m/s².
     */
    private val compensatedForce = DoubleArray(COMPONENTS)

    /**
     * Specific force of the last processed sample in the body frame as measured (only the bias
     * reported by the measurement is subtracted), in m/s².
     */
    private val measuredForce = DoubleArray(COMPONENTS)

    /**
     * Estimated accelerometer bias `b_a` in the body frame, in m/s². Zero in the pure
     * mechanisation.
     */
    private val accelerometerBias = DoubleArray(COMPONENTS)

    /**
     * Estimated drift rate of the injected attitude `b_g` in the body frame, in rad/s. Zero in
     * the pure mechanisation.
     */
    private val gyroscopeBias = DoubleArray(COMPONENTS)

    /**
     * Scratch vector handed to the filter updates (velocity, displacement or angular rate).
     */
    private val measurementVector = DoubleArray(COMPONENTS)

    /**
     * Displacement held at the first sample of the current rest, for the zero
     * position-displacement update, in meters. Only meaningful while [positionHeld] is true.
     */
    private val heldDisplacement = DoubleArray(COMPONENTS)

    /**
     * Queue, history and alignment of the external measurements, or `null` when there are none.
     */
    @Volatile
    private var externalPipeline: ExternalMeasurementPipeline? =
        externalSettings?.let { ExternalMeasurementPipeline(it) }

    /**
     * Source of the current nominal position and velocity given to the external pipeline, so that
     * it can shift its history by what an updater changed.
     */
    private val externalStateSource = NominalStateSource {
        it[0] = dn
        it[1] = de
        it[2] = dd
        it[3] = vn
        it[4] = ve
        it[5] = vd
    }

    /**
     * Scratch 3x3 covariance used to give the position covariance in the map frame.
     */
    private val mapCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Scratch state interpolated from the history by [getMapPositionAt], in local NED.
     */
    private val historicState = ExternalHistoricState()

    /**
     * Provides the position covariance block to the external measurements pipeline.
     */
    private val externalCovarianceSource = PositionCovarianceSource { readPositionBlock(it) }

    /**
     * Conversion of the global position fixes into map fixes and creation of the geo-reference.
     */
    private val geoReferenceSupport = GeoReferenceSupport()

    /**
     * The two maps between which the origin of a library-created map moves, created when such a
     * map is assigned to [mapFrame] and re-anchoring is enabled; `null` before.
     */
    private var reanchoring: Reanchoring? = null

    /**
     * Converts the queued measurements to the new map at a re-anchoring.
     */
    private val measurementMapConverter = MapMeasurementConverter()

    /**
     * Scratch map position of the device, and of the alignment of the caller at a re-anchoring.
     */
    private val reanchoringPoint = DoubleArray(COMPONENTS)

    /**
     * Scratch map position `(x, y, height)` converted by [getGlobalPosition] and
     * [getGlobalPositionAt].
     */
    private val globalMapPosition = DoubleArray(COMPONENTS)

    /**
     * Scratch geodetic position of [globalMapPosition].
     */
    private val globalGeodetic = NEDPosition()

    /**
     * Scratch ECEF position of [globalMapPosition].
     */
    private val globalEcef = DoubleArray(COMPONENTS)

    /**
     * Scratch covariance of a global position, in NED or ECEF axes.
     */
    private val globalCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Converts the global position fixes of the external measurements pipeline.
     */
    private val globalFixResolver = GlobalFixResolver { fix, result -> resolveGlobalFix(fix, result) }

    /**
     * Listener given to the external measurements pipeline, called when a measurement has been
     * completely processed: notifies its re-initialisation, if any, and then
     * [externalMeasurementListener].
     */
    private val processedMeasurementListener = OnExternalMeasurementProcessedListener {
        notifyReinitialisation()
        externalMeasurementListener?.onProcessed(it)
    }

    /**
     * Re-initialisation done by the measurement being processed and not notified yet:
     * [NO_REINITIALISATION], [POSITION_REINITIALISATION] or [RANGE_REINITIALISATION].
     */
    private var pendingReinitialisation = NO_REINITIALISATION

    /** Source of the measurement of [pendingReinitialisation]. */
    private var pendingReinitialisationSourceId = 0

    /** Profile of the fix of a pending position re-initialisation. */
    private var pendingReinitialisationProfile = 0

    /** Change of the displacement of a pending position re-initialisation, in NED and meters. */
    private val pendingReinitialisationDelta = DoubleArray(COMPONENTS)

    /** Standard deviation of a pending re-initialisation by ranges, in meters. */
    private var pendingReinitialisationDeviation = 0.0

    /**
     * Filter, detector and their settings, or `null` in the pure mechanisation.
     */
    private val driftFilter: DriftFilter? = filterSettings?.let {
        DriftFilter(
            it,
            PoseErrorStateKalmanFilter(
                it.gyroscopeNoisePsd,
                it.accelerometerNoisePsd,
                it.accelerometerBiasPsd,
                it.gyroscopeBiasPsd,
                it.initialAttitudeStandardDeviation,
                it.initialVelocityStandardDeviation,
                it.initialPositionStandardDeviation,
                it.initialAccelerometerBiasStandardDeviation,
                it.initialGyroscopeBiasStandardDeviation
            ),
            StationarityDetector(this.stationarityDetectorSettings)
        )
    }

    /**
     * ECEF position of [initialLocation]. Only meaningful when there is an initial location.
     */
    private val startEcefPosition = ECEFPosition()

    /**
     * `C_n^e` at the start position, in row-major order. Only meaningful when there is an initial
     * location.
     */
    private val nedToEcef = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Jacobian (3x3, row-major) of the map from local NED displacement to geodetic coordinates
     * (latitude, longitude, height) at the start position, computed once. Only meaningful when
     * there is an initial location.
     */
    private val nedToGeodetic = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Jacobian (3x3, row-major) of the map from local NED displacement to the published pose
     * frame, refreshed on every call of [getPositionCovariance].
     */
    private val nedToPose = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Position block (3x3, row-major) of the error covariance, in local NED.
     */
    private val nedPositionCovariance = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Scratch array of [CovarianceTransforms.propagate].
     */
    private val propagationScratch = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Result of the propagation of the position covariance to another frame.
     */
    private val propagatedCovariance = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Attitude block (3x3, row-major) of the error covariance.
     */
    private val attitudeBlock = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * `C_n^e` at the start position as a quaternion. Only meaningful when there is an initial
     * location.
     */
    private val nedToEcefRotation = Quaternion()

    /**
     * Body-to-ECEF attitude, reused by [getEcefFrame].
     */
    private val bodyToEcefRotation = Quaternion()

    /**
     * ECEF frame reused by [getNedFrame].
     */
    private val ecefFrame = ECEFFrame()

    /** North component of the configured initial velocity, m/s. */
    private val initialVn = initialVelocity.vn

    /** East component of the configured initial velocity, m/s. */
    private val initialVe = initialVelocity.ve

    /** Down component of the configured initial velocity, m/s. */
    private val initialVd = initialVelocity.vd

    /**
     * Whether a first sample has been processed since construction or the last [reset].
     */
    private var initialized = false

    /**
     * Timestamp of the last processed sample, in nanoseconds.
     */
    private var previousTimestamp = 0L

    /**
     * Whether [heldDisplacement] holds the displacement of the current rest.
     */
    private var positionHeld = false

    /**
     * Whether the stationarity detector has received a sample since it was last restarted.
     */
    private var hasDetectorSample = false

    /**
     * Timestamp of the last sample the stationarity detector received, in nanoseconds.
     */
    private var lastDetectorTimestamp = 0L

    /**
     * Cosine of the initial heading.
     */
    private var cosHeading = 1.0

    /**
     * Sine of the initial heading.
     */
    private var sinHeading = 0.0

    /** North component of the velocity in the local navigation frame, m/s. */
    private var vn = 0.0

    /** East component of the velocity in the local navigation frame, m/s. */
    private var ve = 0.0

    /** Down component of the velocity in the local navigation frame, m/s. */
    private var vd = 0.0

    /** North component of the displacement from the start, m. */
    private var dn = 0.0

    /** East component of the displacement from the start, m. */
    private var de = 0.0

    /** Down component of the displacement from the start, m. */
    private var dd = 0.0

    /** North component of the acceleration of the previous sample, m/s². */
    private var previousAn = 0.0

    /** East component of the acceleration of the previous sample, m/s². */
    private var previousAe = 0.0

    /** Down component of the acceleration of the previous sample, m/s². */
    private var previousAd = 0.0

    /** North component of the acceleration of the sample being processed, m/s². */
    private var an = 0.0

    /** East component of the acceleration of the sample being processed, m/s². */
    private var ae = 0.0

    /** Down component of the acceleration of the sample being processed, m/s². */
    private var ad = 0.0

    /**
     * Augmented states of the filter that give the variances of the distance and the path length,
     * or `null` when there is no distance estimation, no filter or no uncertainty requested.
     */
    private val distanceAugmentation: FilterAugmentation? = createDistanceAugmentation()

    /**
     * Range offset states of the filter, or `null` when [PoseFilterSettings.rangeOffsetModel] is
     * [RangeOffsetModel.NONE], there are no slots or there is no filter.
     */
    private val rangeOffsetStates: RangeOffsetStates? = createRangeOffsetStates()

    /**
     * Whether the distance estimation is configured (some quantity is enabled).
     */
    private val distanceEnabled: Boolean =
        distanceSettings?.let { it.straightLineEnabled || it.pathLengthEnabled } ?: false

    /**
     * Whether a segment has been started with [markDistanceStart].
     */
    private var segmentStarted = false

    /**
     * Whether the end of the segment has been marked with [markDistanceEnd].
     */
    private var segmentEnded = false

    /**
     * Estimate of the displacement at the start mark `p̂_S` (north, east, down), corrected with
     * the zero updates that follow.
     */
    private val segmentStart = DoubleArray(COMPONENTS)

    /**
     * Estimate of the displacement at the end mark `p̂_E`, corrected like [segmentStart].
     */
    private val segmentEnd = DoubleArray(COMPONENTS)

    /**
     * Estimate of the displacement at the start of the current chord `r̂` (chord mode).
     */
    private val chordStart = DoubleArray(COMPONENTS)

    /**
     * Direction of the chord being closed or of the velocity, scratch.
     */
    private val pathDirection = DoubleArray(COMPONENTS)

    /**
     * Row `g` of the path length state, scratch.
     */
    private val pathRow = DoubleArray(PoseErrorStateKalmanFilter.STATE_SIZE)

    /**
     * Scratch for [getDistance]: 3×3 covariance `Σ_Δ` of the displacement, in m², filled
     * by [PoseErrorStateKalmanFilter.getDisplacementCovariance].
     */
    private val distanceCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Scratch for [getDistance]: the output of [DistanceMath.distanceAndVariance], where index 0
     * is the distance and index 1 its variance.
     */
    private val distanceResult = DoubleArray(2)

    /** Scratch: sensitivity of every augmented column to the yaw error of the alignment. */
    private val cloneSensitivity = DoubleArray(FilterAugmentation.MAX_COLUMNS)

    /** Whether the filter update being fed back is the one of a position fix. */
    private var positionFixFeedBack = false

    /** Whether the filter update being fed back is a position fix that corrected the heading. */
    private var headingFeedBack = false

    /** Heading error fed back by the last filter update, in radians. */
    private var feedBackYaw = 0.0

    /** North component of the result of [turnExplained]. */
    private var turnedNorth = 0.0

    /** East component of the result of [turnExplained]. */
    private var turnedEast = 0.0

    /** Angle that [turnExplained] applied as a rotation, in radians (zero when none). */
    private var turnedAngle = 0.0

    /** North position before the feedback of the last filter update, in meters. */
    private var feedBackPreviousDn = 0.0

    /** East position before the feedback of the last filter update, in meters. */
    private var feedBackPreviousDe = 0.0

    /**
     * Length of the segment travelled in 3D, in meters, accumulated by [integrateSpeed] (velocity
     * mode) or [closeChord] (chord mode).
     */
    private var segmentPathLength = 0.0

    /**
     * Length of the segment travelled horizontally (north and east), in meters, accumulated like
     * [segmentPathLength].
     */
    private var segmentPathLengthHorizontal = 0.0

    /**
     * Rectified 3D speed of the previous sample, in m/s (velocity mode), used by the trapezoidal
     * rule of [integrateSpeed].
     */
    private var previousSpeed = 0.0

    /**
     * Rectified horizontal speed of the previous sample, in m/s (velocity mode), used by the
     * trapezoidal rule of [integrateSpeed].
     */
    private var previousHorizontalSpeed = 0.0

    /**
     * Whether the covariance propagation of the current sample carries the path length row, and
     * the unit velocity that defines it.
     */
    private var pathStepActive = false

    /**
     * Seconds elapsed in the current chord (chord mode).
     */
    private var chordElapsed = 0.0

    /**
     * Timestamp of the start mark, in nanoseconds.
     */
    private var segmentStartTimestamp = 0L

    /**
     * Timestamp of the end mark, in nanoseconds. Until the end is marked it holds the time of the
     * start mark.
     */
    private var segmentEndTimestamp = 0L

    /**
     * Value of [filterFaultCount] when the segment was started.
     */
    private var segmentFaultCount = 0

    /**
     * What the heading aiding adds, or `null` without [headingAidingSettings].
     */
    private val headingAiding: HeadingAiding? = headingAidingSettings?.let {
        require(externalSettings != null && filterSettings != null) {
            "headingAidingSettings needs externalSettings and filterSettings"
        }
        HeadingAiding(it, filterSettings)
    }

    /**
     * What the pedestrian dead reckoning adds, or `null` without [pedestrianSettings].
     */
    private val pedestrian: PedestrianState? = pedestrianSettings?.let {
        require(filterSettings != null) { "pedestrianSettings needs filterSettings" }
        PedestrianState(it)
    }

    /**
     * Scratch vector of the geo-referenced [getEcefFrame]: the map coordinates and then the ECEF
     * components of a position and of a velocity.
     */
    private val ecefFramePoint = DoubleArray(COMPONENTS)

    /**
     * Scratch rotation about the down axis from the local NED frame of the filter to the
     * true-north one.
     */
    private val ecefFrameTwist = Quaternion()

    /**
     * Scratch attitude from the body to the true-north NED frame.
     */
    private val ecefFrameAttitude = Quaternion()

    /**
     * Updater given to the pipeline of external measurements with heading aiding, or `null`
     * without it: it offers the measurement to [externalMeasurementUpdater] and, when that one
     * does not apply it, to the built-in updater ([applyHeadingAiding]). A position fix applied
     * by the updater of the caller is not seen by the built-in one, so it does not feed the
     * initialisation of the alignment, but once there is an alignment it counts as a fix for
     * the timeout of the aiding ([acceptFix]).
     */
    private val headingUpdater: ExternalMeasurementUpdater? = headingAiding?.let { aiding ->
        ExternalMeasurementUpdater { innovation, measurement, state, transform ->
            val caller = externalMeasurementUpdater
            if (caller != null && caller.update(innovation, measurement, state, transform)) {
                if ((measurement is PositionFixMeasurement || measurement is RangeMeasurement) &&
                    headingAidingState != HeadingAidingState.UNALIGNED
                ) {
                    acceptFix(measurement.timestampNs)
                }
                true
            } else {
                applyHeadingAiding(aiding, innovation, measurement, state)
            }
        }
    }

    /**
     * Time of the last position fix applied by the built-in updater (or of the alignment, or of
     * the first sample), in nanoseconds. The aiding is lost
     * [HeadingAidingSettings.aidingTimeoutSeconds] after it.
     */
    private var lastAcceptedFixNs = 0L

    /**
     * Number of consecutive position fixes dropped by the gate in the run of rejections of each
     * slot, the source of which is in [rejectionRunSourceIds]. A slot with 0 is free.
     */
    private val rejectionRunCounts = IntArray(MAX_REJECTION_RUNS)

    /**
     * Identifier of the source of the run of rejections of each slot.
     */
    private val rejectionRunSourceIds = IntArray(MAX_REJECTION_RUNS)

    /**
     * Time of the first fix of the run of rejections of each slot, in nanoseconds.
     */
    private val rejectionRunFirstNs = LongArray(MAX_REJECTION_RUNS)

    /**
     * Latest time of a dropped fix of the run of rejections of each slot, in nanoseconds: the
     * run whose value is the smallest makes room for a further source.
     */
    private val rejectionRunLastNs = LongArray(MAX_REJECTION_RUNS)

    /**
     * Innovation in NED of the first fix of the run of rejections of each slot, in m,
     * [COMPONENTS] values per slot. The down component is zero for a 2D fix.
     */
    private val rejectionRunFirstInnovations = DoubleArray(MAX_REJECTION_RUNS * COMPONENTS)

    /**
     * Score of the current run of ranges dropped by the gate: 1 is added by each dropped range and
     * [ACCEPTED_RANGE_SCORE] subtracted by each applied one, never below zero. A run starts when a
     * range is dropped with a score of zero.
     */
    private var rangeRejectionScore = 0.0

    /**
     * Number of ranges dropped in the current run.
     */
    private var rejectedRunCount = 0

    /**
     * Sum of the squared innovations of the ranges dropped in the current run, in m².
     */
    private var rejectedRunSumSquares = 0.0

    /**
     * Access point of the first range dropped in the current run.
     */
    private var rejectedRunSourceId = 0

    /**
     * Whether the current run has dropped ranges of more than one access point.
     */
    private var rejectedRunHasSeveralSources = false

    /**
     * Identifiers of the sources whose last applied fix is remembered for the rate limit: the
     * first [fixSourceCount] elements are used.
     */
    private val fixSourceIds = IntArray(MAX_FIX_SOURCES)

    /**
     * Latest time of an applied fix of each source of [fixSourceIds], in nanoseconds.
     */
    private val fixSourceTimesNs = LongArray(MAX_FIX_SOURCES)

    /**
     * Number of sources held in [fixSourceIds].
     */
    private var fixSourceCount = 0

    /**
     * Number of profiles with counters of position fixes: the default one and those of
     * [PoseFilterSettings.positionFixProfiles].
     */
    private val fixProfileCount = (filterSettings?.positionFixProfiles?.size ?: 0) + 1

    /**
     * [appliedFixCount] of each profile, indexed by profile.
     */
    private val appliedFixCountsOfProfiles = IntArray(fixProfileCount)

    /**
     * [skippedFixCount] of each profile, indexed by profile.
     */
    private val skippedFixCountsOfProfiles = IntArray(fixProfileCount)

    /**
     * [rejectedFixCount] of each profile, indexed by profile.
     */
    private val rejectedFixCountsOfProfiles = IntArray(fixProfileCount)

    /**
     * [inflatedFixCount] of each profile, indexed by profile.
     */
    private val inflatedFixCountsOfProfiles = IntArray(fixProfileCount)

    /**
     * [reinitialisationCount] of each profile, indexed by profile.
     */
    private val reinitialisationCountsOfProfiles = IntArray(fixProfileCount)

    /**
     * Guards [floorExplicitHeight] and the pending floor change (the handoff from any thread to
     * the thread that delivers the samples).
     */
    private val floorLock = Any()

    /**
     * Height above the map floor to apply after a [reset]: the last one given with
     * [setFloorReferenceHeight] or [notifyFloorChange] while the device is on that floor, `NaN`
     * when none. Guarded by [floorLock].
     */
    private var floorExplicitHeight = Double.NaN

    /**
     * Whether [floorExplicitHeight] changed and was not applied yet. Guarded by [floorLock].
     */
    private var floorExplicitDirty = false

    /**
     * Whether [notifyFloorChange] was called and was not applied yet. Guarded by [floorLock].
     */
    private var floorChangePending = false

    /**
     * Whether the pending floor change carries a height. Guarded by [floorLock].
     */
    private var floorChangeHasHeight = false

    /**
     * Height above the map floor of the pending floor change. Guarded by [floorLock].
     */
    private var floorChangeHeight = Double.NaN

    /**
     * Gate threshold `ConfidenceFactor.joint(floorGateConfidence, 1)²` of the vertical update, or
     * `NaN` when the floor constraint is not enabled.
     */
    private val floorGateThreshold: Double =
        filterSettings?.takeIf { it.floorConstraintEnabled }?.let {
            ConfidenceFactor.joint(it.floorGateConfidence, 1).let { k -> k * k }
        } ?: Double.NaN

    /**
     * Reference down displacement of the floor constraint, in meters, in the start frame.
     */
    private var floorReferenceDown = 0.0

    /**
     * Down velocity low-pass filtered with a time constant of
     * [PoseFilterSettings.floorChangeWindowSeconds], in m/s.
     */
    private var floorFilteredVd = 0.0

    /**
     * Down velocity integrated from the acceleration alone since each of the two checkpoints, in
     * m/s: no measurement (floor constraint, fixes, ranges) has corrected it since then.
     */
    private val floorInertialVelocity = DoubleArray(FLOOR_CHECKPOINTS)

    /**
     * Down displacement integrated from [floorInertialVelocity] since each checkpoint, in meters.
     */
    private val floorInertialDisplacement = DoubleArray(FLOOR_CHECKPOINTS)

    /**
     * Down velocity low-pass filtered with a time constant of half of
     * [PoseFilterSettings.floorChangeSettleSeconds] while suspended, in m/s: what decides that the
     * device is on one floor again. It is faster than [floorFilteredVd] because the velocity drifts
     * while suspended.
     */
    private var floorSettleVd = 0.0

    /**
     * Mean down acceleration of the floor ([floorMeanAd]) at each checkpoint, in m/s²: it is
     * removed from the integration since then.
     */
    private val floorCheckpointMeanAd = DoubleArray(FLOOR_CHECKPOINTS)

    /**
     * Two cascaded low-pass filters of the down acceleration while the constraint is active, in
     * m/s². On one floor the mean vertical acceleration is zero, so the output (the second one) is
     * the error of the accelerometer and the tilt. The cascade suppresses the bounce of the steps.
     */
    private val floorMeanAd = DoubleArray(2)

    /**
     * Down velocity of the bounce of the steps, in m/s: the acceleration integrated with a leak,
     * so it has zero mean and no fix or range corrects it.
     */
    private var floorBounceVd = 0.0

    /**
     * Time since each checkpoint, in seconds.
     */
    private val floorCheckpointAge = DoubleArray(FLOOR_CHECKPOINTS)

    /**
     * Variance of the down velocity, variance of the down position and their covariance at each
     * checkpoint.
     */
    private val floorCheckpointCovariance = DoubleArray(FLOOR_CHECKPOINTS * COMPONENTS)

    /**
     * Index of the older checkpoint, the one that is used.
     */
    private var floorOldest = 0

    /**
     * Time, in seconds, that the filtered vertical velocity has been below the threshold while
     * suspended.
     */
    private var floorQuietSeconds = 0.0

    /**
     * Height above the map floor the caller gave for the floor the device is on (or is changing
     * to, while suspended), in meters; `NaN` when the reference is a height of the filter. The
     * reference follows it when the height of [mapAlignment] changes.
     */
    private var floorCallerHeight = Double.NaN

    /**
     * Part of `reference − dd` that re-anchorings have added and the updates of the floor
     * constraint have not removed yet, in meters down: the height the old plane was off the
     * surface. It is known not to be a motion, so neither the detector of floor changes nor the
     * gate takes it as one. Zero unless the constraint is active with a height of the caller.
     */
    private var floorPlaneOffset = 0.0

    /**
     * Integral of the down velocity over the last half of the quiet period that ends a
     * suspension, in meters.
     */
    private var floorQuietDisplacement = 0.0

    /**
     * Duration of [floorQuietDisplacement] in seconds.
     */
    private var floorQuietDisplacementSeconds = 0.0

    init {
        require(
            externalSettings?.createGeoReferenceFromFirstFix != true ||
                    headingAidingSettings != null
        ) {
            "createGeoReferenceFromFirstFix needs headingAidingSettings"
        }

        poseTransformation.rotation = poseRotation

        this.initialLocation?.let {
            val position = it.toNEDPosition()
            val latitude = position.latitude
            val longitude = position.longitude
            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(
                latitude,
                longitude,
                position.height,
                0.0,
                0.0,
                0.0,
                startEcefPosition,
                ECEFVelocity()
            )

            val matrix = CoordinateTransformation.nedToEcefMatrix(latitude, longitude)
            for (row in 0 until COMPONENTS) {
                for (column in 0 until COMPONENTS) {
                    nedToEcef[row * COMPONENTS + column] = matrix.getElementAt(row, column)
                }
            }
            nedToEcefRotation.fromMatrix(matrix)
            nedToEcefRotation.normalize()

            // radii of curvature are evaluated once at the start position
            val radii = RadiiOfCurvature()
            RadiiOfCurvatureEstimator.estimateRadiiOfCurvature(latitude, radii)
            CovarianceTransforms.nedToGeodeticJacobian(
                latitude,
                position.height,
                radii.rn,
                radii.re,
                nedToGeodetic
            )
        }

        reset()
    }

    /**
     * Gets the current velocity of the device expressed in the start frame with ENU-style axes
     * (the frame of [poseTransformation]), in m/s.
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getVelocity(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }

        // R(q_h)ᵀ v, then NED-style to ENU-style axes
        ENUtoNEDConverter.convertPoint(
            cosHeading * vn + sinHeading * ve,
            -sinHeading * vn + cosHeading * ve,
            vd,
            result
        )
    }

    /**
     * Gets the displacement of the device from the start position expressed in the local
     * navigation frame (North, East, Down axes fixed at the start position), in meters.
     *
     * @param result array of length 3 where the north, east and down components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getNedDisplacement(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }

        result[0] = dn
        result[1] = de
        result[2] = dd
    }

    /**
     * Gets the standard deviation of the position error estimated by the filter on each axis of
     * the local navigation frame, in meters: the square roots of the diagonal of the position
     * block of the error covariance.
     *
     * @param result array of length 3 where the north, east and down standard deviations will be
     * stored. It is left untouched when this method returns `false`.
     * @return `true` if the values were stored, `false` in the pure mechanisation (no filter).
     * @throws IllegalArgumentException if the provided array does not have length 3.
     * @see getPositionCovariance full 3x3 covariance, in several frames
     * @see getFilterAttitudeCovariance covariance of the attitude block of the filter
     */
    @Throws(IllegalArgumentException::class)
    fun getPositionStandardDeviations(result: DoubleArray): Boolean =
        getBlockStandardDeviations(PoseErrorStateKalmanFilter.POSITION_INDEX, result)

    /**
     * Gets the covariance of the position error estimated by the filter, in the requested frame.
     *
     * The 3x3 position block of the error covariance `P` is expressed in the local NED axes
     * (m²) and mapped to the requested frame with `Σ' = J Σ Jᵀ` (first order, the Jacobians do
     * not depend on the state):
     * - [PositionFrame.LOCAL_NED]: `J = I`.
     * - [PositionFrame.POSE]: the axes of the published pose translation, `J` from
     * [CovarianceTransforms.nedToPoseJacobian] with the start heading.
     * - [PositionFrame.ECEF]: `J = C_n^e` at the start position (Groves eq. 2.150), m².
     * - [PositionFrame.MAP]: `(x, y, height)` of the map frame ([mapFrame], [mapAlignment]),
     * `J` the rotation of [MapFrame.rotateCovarianceNedToMap], m².
     * - [PositionFrame.GEODETIC]: latitude (rad), longitude (rad) and height (m), `J` from
     * [CovarianceTransforms.nedToGeodeticJacobian] evaluated once at the start position, so it is
     * only valid for displacements that are small compared with the Earth radius.
     *
     * Tiny negative variances caused by rounding are clamped to zero. Nothing is allocated.
     *
     * @param result instance where the covariance and its frame will be stored. It is left
     * untouched when this method returns `false`.
     * @param frame frame of the returned covariance.
     * @return `true` if the covariance was stored, `false` in the pure mechanisation (no
     * filter), or when [frame] is [PositionFrame.ECEF] or [PositionFrame.GEODETIC] and there is no
     * [initialLocation].
     * @see getPositionStandardDeviations
     */
    fun getPositionCovariance(result: PositionCovariance, frame: PositionFrame): Boolean {
        val filter = driftFilter?.filter ?: return false
        val jacobian = when (frame) {
            PositionFrame.LOCAL_NED -> null
            PositionFrame.POSE -> {
                CovarianceTransforms.nedToPoseJacobian(cosHeading, sinHeading, nedToPose)
                nedToPose
            }
            PositionFrame.ECEF -> {
                if (initialLocation == null) {
                    return false
                }
                nedToEcef
            }
            PositionFrame.GEODETIC -> {
                if (initialLocation == null) {
                    return false
                }
                nedToGeodetic
            }
            PositionFrame.MAP -> null
        }

        val offset = PoseErrorStateKalmanFilter.POSITION_INDEX
        for (i in 0 until COMPONENTS) {
            for (j in 0 until COMPONENTS) {
                var value = filter.getCovarianceAt(offset + i, offset + j)
                if (i == j) {
                    // rounding can leave a tiny negative variance on a state known exactly
                    value = value.coerceAtLeast(0.0)
                }
                nedPositionCovariance[i * COMPONENTS + j] = value
            }
        }

        if (frame == PositionFrame.MAP) {
            readPositionBlock(mapCovariance)
            mapFrame.rotateCovarianceNedToMap(mapCovariance, mapAlignment, mapCovariance)
            result.set(mapCovariance, frame)
        } else if (jacobian == null) {
            result.set(nedPositionCovariance, frame)
        } else {
            CovarianceTransforms.propagate(
                jacobian,
                COMPONENTS,
                COMPONENTS,
                nedPositionCovariance,
                propagationScratch,
                propagatedCovariance
            )
            result.set(propagatedCovariance, frame)
        }
        return true
    }

    /**
     * Gets the current position of the device in the map frame: `(x, y, height above the
     * floor)` obtained from the displacement from the start with [mapFrame] and [mapAlignment].
     *
     * @param result array of length 3 where x, y and height will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getMapPosition(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }
        mapFrame.localNedToMap(dn, de, dd, mapAlignment, result)
    }

    /**
     * Gets the current position of the device in global coordinates, both geodetic (WGS84) and
     * ECEF: the position of [getMapPosition] converted with the geo-reference of [mapFrame] (see
     * [GeodeticMapConverter]). It does not need [externalSettings].
     *
     * With a filter, the result also has the covariance of the position: the position block of
     * the filter is rotated to the map axes with [mapAlignment], as [getPositionCovariance] with
     * [PositionFrame.MAP], and from there to the true-north NED axes at the map origin
     * ([GlobalPosition.covarianceNed]) and to ECEF axes ([GlobalPosition.covarianceEcef]).
     * Without a filter [GlobalPosition.hasCovariance] is false and both covariances are zero.
     *
     * Nothing is allocated after the first call for a map frame. Thread that processes the
     * samples only.
     *
     * @param result instance where the time of the last processed sample, the position and the
     * covariance are stored when the returned status is [GlobalPositionStatus.AVAILABLE]. It is
     * left untouched otherwise.
     * @return [GlobalPositionStatus.NOT_AVAILABLE] when no sample has been processed since
     * construction, [reset] or the replacement of another processor;
     * [GlobalPositionStatus.NO_GEO_REFERENCE] when [mapFrame] has no geo-reference;
     * [GlobalPositionStatus.NOT_ALIGNED] when there is heading aiding and its state is
     * [HeadingAidingState.UNALIGNED]; [GlobalPositionStatus.AVAILABLE] otherwise.
     * @see getGlobalPositionAt
     */
    fun getGlobalPosition(result: GlobalPosition): GlobalPositionStatus {
        if (!initialized) {
            return GlobalPositionStatus.NOT_AVAILABLE
        }
        val frame = mapFrame
        if (frame.geoReference == null) {
            return GlobalPositionStatus.NO_GEO_REFERENCE
        }
        if (headingAiding != null && headingAidingState == HeadingAidingState.UNALIGNED) {
            return GlobalPositionStatus.NOT_ALIGNED
        }
        frame.localNedToMap(dn, de, dd, mapAlignment, globalMapPosition)
        writeGlobalPosition(frame, previousTimestamp, result)
        return GlobalPositionStatus.AVAILABLE
    }

    /**
     * Gets the position the device had in the map frame at a past time: `(x, y, height above the
     * floor)` of the state stored in the history of the external measurements, interpolated
     * linearly at [timestampNs] and converted with [mapFrame] and the **current** [mapAlignment].
     * At the time of the last processed sample it equals [getMapPosition].
     *
     * The answer is a snapshot of the current best estimate of that past position, not a replay
     * of what was reported then: the history is shifted by every later correction of the filter
     * and is expressed with the alignment of now, so two queries of the same time can differ (see
     * *Map position at a past time* in the class documentation).
     *
     * The covariance of the result is in the map axes, m²:
     * - without a filter there is none ([HistoricMapPosition.HistoricCovarianceSource.NONE], the
     * values are set to zero);
     * - otherwise it is the current position block, as [getPositionCovariance] with
     * [PositionFrame.MAP] ([HistoricMapPosition.HistoricCovarianceSource.CURRENT]): the
     * uncertainty of the position now, not the one the filter had at the requested time, and not
     * smoothed.
     *
     * Nothing is allocated. Thread that processes the samples only: the history is not thread
     * safe.
     *
     * @param timestampNs time of the requested position, in nanoseconds, on the clock of the
     * samples given to [process].
     * @param result instance where the time, the position and the covariance are stored when the
     * returned status is [HistoricPositionStatus.AVAILABLE]. It is left untouched otherwise.
     * @return [HistoricPositionStatus.NOT_AVAILABLE] without [externalSettings] or when no sample
     * has been processed since construction, [reset] or the replacement of another processor;
     * [HistoricPositionStatus.NOT_ALIGNED] when there is heading aiding and its state is
     * [HeadingAidingState.UNALIGNED]; [HistoricPositionStatus.TOO_OLD] when [timestampNs] is
     * older than [ExternalMeasurementSettings.historyWindowSeconds] before the last sample or
     * than the oldest stored state; [HistoricPositionStatus.IN_FUTURE] when it is after the last
     * sample; [HistoricPositionStatus.AVAILABLE] otherwise.
     * @see getMapPosition
     */
    fun getMapPositionAt(timestampNs: Long, result: HistoricMapPosition): HistoricPositionStatus {
        val pipeline = externalPipeline ?: return HistoricPositionStatus.NOT_AVAILABLE
        val state = historicState
        val status = pipeline.stateAt(timestampNs, state)
        if (status == StateHistory.Status.EMPTY) {
            return HistoricPositionStatus.NOT_AVAILABLE
        }
        if (headingAiding != null && headingAidingState == HeadingAidingState.UNALIGNED) {
            return HistoricPositionStatus.NOT_ALIGNED
        }
        if (status == StateHistory.Status.TOO_OLD) {
            return HistoricPositionStatus.TOO_OLD
        }
        if (status == StateHistory.Status.IN_FUTURE) {
            return HistoricPositionStatus.IN_FUTURE
        }

        result.timestampNs = timestampNs
        mapFrame.localNedToMap(
            state.position[0], state.position[1], state.position[2], mapAlignment, result.position
        )
        if (driftFilter == null) {
            result.covariance.covariance.fill(0.0)
            result.covariance.frame = PositionFrame.MAP
            result.covarianceSource = HistoricMapPosition.HistoricCovarianceSource.NONE
            return HistoricPositionStatus.AVAILABLE
        }
        readPositionBlock(mapCovariance)
        result.covarianceSource = HistoricMapPosition.HistoricCovarianceSource.CURRENT
        mapFrame.rotateCovarianceNedToMap(mapCovariance, mapAlignment, mapCovariance)
        result.covariance.set(mapCovariance, PositionFrame.MAP)
        return HistoricPositionStatus.AVAILABLE
    }

    /**
     * Gets the position the device had at a past time in global coordinates, both geodetic
     * (WGS84) and ECEF: the position of [getMapPositionAt] converted with the geo-reference of
     * [mapFrame]. At the time of the last processed sample it equals [getGlobalPosition].
     *
     * The position is a snapshot of the current best estimate of the past one, as
     * [getMapPositionAt] explains, and the covariance is that of the **current** position, as in
     * [getGlobalPosition].
     *
     * Nothing is allocated after the first call for a map frame. Thread that processes the
     * samples only: the history is not thread safe.
     *
     * @param timestampNs time of the requested position, in nanoseconds, on the clock of the
     * samples given to [process].
     * @param result instance where the time, the position and the covariance are stored when the
     * returned status is [GlobalPositionStatus.AVAILABLE]. It is left untouched otherwise.
     * @return [GlobalPositionStatus.NOT_AVAILABLE] without [externalSettings] or when no sample
     * has been processed since construction, [reset] or the replacement of another processor;
     * [GlobalPositionStatus.NO_GEO_REFERENCE] when [mapFrame] has no geo-reference;
     * [GlobalPositionStatus.NOT_ALIGNED] when there is heading aiding and its state is
     * [HeadingAidingState.UNALIGNED]; [GlobalPositionStatus.TOO_OLD] and
     * [GlobalPositionStatus.IN_FUTURE] outside the history, as [getMapPositionAt];
     * [GlobalPositionStatus.AVAILABLE] otherwise.
     * @see getGlobalPosition
     */
    fun getGlobalPositionAt(timestampNs: Long, result: GlobalPosition): GlobalPositionStatus {
        val pipeline = externalPipeline ?: return GlobalPositionStatus.NOT_AVAILABLE
        val state = historicState
        val status = pipeline.stateAt(timestampNs, state)
        if (status == StateHistory.Status.EMPTY) {
            return GlobalPositionStatus.NOT_AVAILABLE
        }
        val frame = mapFrame
        if (frame.geoReference == null) {
            return GlobalPositionStatus.NO_GEO_REFERENCE
        }
        if (headingAiding != null && headingAidingState == HeadingAidingState.UNALIGNED) {
            return GlobalPositionStatus.NOT_ALIGNED
        }
        if (status == StateHistory.Status.TOO_OLD) {
            return GlobalPositionStatus.TOO_OLD
        }
        if (status == StateHistory.Status.IN_FUTURE) {
            return GlobalPositionStatus.IN_FUTURE
        }
        frame.localNedToMap(
            state.position[0], state.position[1], state.position[2], mapAlignment, globalMapPosition
        )
        writeGlobalPosition(frame, timestampNs, result)
        return GlobalPositionStatus.AVAILABLE
    }

    /**
     * Gets the current velocity of the device in the map frame `(vx, vy, vheight)`, in m/s.
     *
     * @param result array of length 3 where the components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getMapVelocity(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }
        mapFrame.localNedToMapVelocity(vn, ve, vd, mapAlignment, result)
    }

    /**
     * Gets the heading of the device in the map frame, in radians: the angle from the map x axis
     * towards the map y axis of the device heading. The device heading is the twist of the
     * body-to-NED attitude about the down axis, measured clockwise from north (the same angle
     * whose value at the first sample is removed from the published pose), converted with
     * [MapFrame.localNedToMapHeading]. It is the pose heading plus the start heading, expressed
     * in the map.
     *
     * The attitude is the corrected one, `q_c ⊗ q_inj`: with heading aiding it includes
     * [headingCorrectionRad], so a position fix applied while [headingAidingState] is
     * [HeadingAidingState.ALIGNED] changes this heading at once, and its standard deviation is
     * [mapYawStandardDeviation]. It is only meaningful with a [mapAlignment] that is known: set
     * by the caller, or estimated once the state is not [HeadingAidingState.UNALIGNED]. Without
     * heading aiding it is the heading of the injected attitude through the alignment given by
     * the caller.
     *
     * @return heading in the map frame in radians.
     */
    fun getMapHeading(): Double {
        val a = nedAttitude.a
        val d = nedAttitude.d
        val heading = atan2(2.0 * a * d, a * a - d * d)
        return mapFrame.localNedToMapHeading(heading, mapAlignment)
    }

    /**
     * Queues a position fix expressed in the map frame. It is copied; it will be processed on
     * the thread that processes the samples, right after the first sample that is not older than
     * its timestamp, compared with the state the device had at that time.
     *
     * This and the other [enqueue] overloads are the only members that can be called from another
     * thread. They return `false` (and count the measurement in [externalInvalidCount]) when
     * no sample has been processed, the measurement is not valid or its timestamp is more than
     * `maxFutureSeconds` after the last sample. They return `false` without counting when there
     * is no [externalSettings].
     *
     * @param measurement position fix; its timestamp must use the clock of the samples.
     * @return `true` if it was queued.
     */
    fun enqueue(measurement: PositionFixMeasurement): Boolean =
        externalPipeline?.enqueue(measurement) ?: false

    /**
     * Queues a range to a located point expressed in the map frame. See the other overload.
     *
     * @param measurement range; its timestamp must use the clock of the samples.
     * @return `true` if it was queued.
     */
    fun enqueue(measurement: RangeMeasurement): Boolean =
        externalPipeline?.enqueue(measurement) ?: false

    /**
     * Queues a position fix given in global coordinates (geodetic or ECEF). The measurement is
     * copied, so the caller can reuse it, and it is compared with the state the device had at its
     * timestamp.
     *
     * It is converted into a map fix on the thread that processes the samples, when it is
     * processed, and from then on it is an ordinary position fix: the gate, the updaters and the
     * listener see the map fix.
     *
     * - With a geo-referenced [mapFrame] the fix is converted with that geo-reference. A
     *   horizontal-only fix becomes a 2D map fix, converted at the height of the map floor.
     * - Without it, and with [ExternalMeasurementSettings.createGeoReferenceFromFirstFix], the
     *   first fix that is valid creates the geo-reference: [mapFrame] is replaced by a map whose
     *   origin is the fix (height 0 for a horizontal-only one), with the x axis pointing east and
     *   the y axis north. The new frame stays after [reset]. Fixes stored for the coarse
     *   initialisation of the alignment are discarded. The map is only created while
     *   [headingAidingState] is [HeadingAidingState.UNALIGNED]: once fixes in map coordinates
     *   have aligned the map, or with [HeadingAidingSettings.alignmentKnown], the alignment refers
     *   to the map in use and the fix is rejected as below.
     * - Otherwise the fix is rejected with [MeasurementStatus.REJECTED_NO_GEO_REFERENCE], counted
     *   in [externalInvalidCount], and the state does not change.
     *
     * As the map fix overloads, it can be called from any thread.
     *
     * @param measurement position fix; its timestamp must use the clock of the samples.
     * @return `true` if it was queued, `false` if it was rejected (see the map fix overload).
     */
    fun enqueue(measurement: GlobalPositionFixMeasurement): Boolean =
        externalPipeline?.enqueue(measurement) ?: false

    /**
     * Sets the prior of the range offset of an access point, for example from an offset
     * calibration made by a Wi-Fi library. The prior initialises the offset state of that access
     * point when it gets a slot, and re-initialises the state if it has one already. It only has
     * effect when [PoseFilterSettings.rangeOffsetModel] is not [RangeOffsetModel.NONE] and
     * [PoseFilterSettings.maxRangeOffsetSlots] is positive. Priors survive [reset]. Thread that
     * processes the samples only.
     *
     * @param prior prior to store (copied); its [RangeOffsetPrior.sourceId] and [RangeOffsetPrior.profile] must be
     * those of the ranges of that access point.
     * @return `true` if stored, `false` when the offset states are not enabled, the prior is not
     * valid or the table of [RangeOffsetStates.MAX_PRIORS] priors is full.
     */
    fun setRangeOffsetPrior(prior: RangeOffsetPrior): Boolean {
        val states = rangeOffsetStates ?: return false
        return prior.isValid() &&
                states.setPrior(prior.sourceId, prior.offsetMeters, prior.offsetStandardDeviation, prior.profile)
    }

    /**
     * Fills the counts of the position fixes of one profile that the gate of the built-in updater
     * has handled since the last [reset] (see "Position fix gating" above). The counts of all
     * profiles add up to the global ones ([appliedFixCount], [skippedFixCount],
     * [rejectedFixCount], [inflatedFixCount] and [reinitialisationCount]). Fixes of a profile
     * without element in [PoseFilterSettings.positionFixProfiles] are counted in profile 0. To
     * count a profile apart without changing its behaviour, give it an element with every
     * property `null`. Nothing is allocated. Thread that processes the samples only.
     *
     * @param profile profile whose fixes are counted, 0 for the default one.
     * @param result receives the counts; it is not modified when `false` is returned.
     * @return `true` if the profile has counters, `false` if it is negative or beyond
     * [PoseFilterSettings.positionFixProfiles].
     */
    fun getPositionFixCounts(profile: Int, result: PositionFixCounts): Boolean {
        if (profile < 0 || profile >= fixProfileCount) {
            return false
        }
        result.profile = profile
        result.applied = appliedFixCountsOfProfiles[profile]
        result.skipped = skippedFixCountsOfProfiles[profile]
        result.rejected = rejectedFixCountsOfProfiles[profile]
        result.inflated = inflatedFixCountsOfProfiles[profile]
        result.reinitialisations = reinitialisationCountsOfProfiles[profile]
        return true
    }

    /**
     * Fills the current estimate of the range offset of an access point. Nothing is allocated.
     * Thread that processes the samples only.
     *
     * @param sourceId identifier of the access point.
     * @param result receives the estimate; when the access point has no slot (or the offset
     * states are not enabled) it is set to zero with `active = false`.
     * @param profile profile of the ranges of the offset ([RangeMeasurement.profile]), 0 by default: an access point
     * that gives ranges of two profiles has two offsets.
     * @return `true` if the access point holds a slot for that profile.
     */
    fun getRangeOffsetEstimate(sourceId: Int, result: RangeOffsetEstimate, profile: Int = 0): Boolean {
        val states = rangeOffsetStates
        if (states == null) {
            result.set(sourceId, 0.0, 0.0, 0, false, profile)
            return false
        }
        return states.getEstimate(sourceId, result, profile)
    }

    /**
     * Processes the queued external measurements whose timestamp is not after [timestampNs]. It
     * is called automatically after each sample; call it only to flush measurements without a
     * new sample. Thread that processes the samples only.
     *
     * @param timestampNs time up to which measurements are processed, in nanoseconds.
     */
    fun processPendingMeasurements(timestampNs: Long) {
        externalPipeline?.process(
            timestampNs,
            mapFrame,
            mapAlignment,
            if (driftFilter != null) externalCovarianceSource else null,
            // with heading aiding the built-in updater runs after the one of the caller
            headingUpdater ?: externalMeasurementUpdater,
            processedMeasurementListener,
            externalStateSource,
            globalFixResolver
        )
    }

    /**
     * Gets the covariance of the attitude block `δψ` of the filter, together with the current
     * body-to-NED attitude. The covariance is a full small rotation in rad², resolved in the NED
     * frame ([AttitudeErrorFrame.NED]).
     *
     * This is a diagnostic, not a calibrated figure of the published attitude. Without heading
     * aiding the heading element is a consider state that the filter never corrects (heading is
     * not observable from zero-velocity updates), so it only grows with the process noise, while
     * the tilt elements shrink with zero-velocity updates. With heading aiding the heading
     * element (the square of [mapYawStandardDeviation]) also holds the remaining error of the yaw
     * of [mapAlignment]: it jumps up when the alignment is written, shrinks with the position
     * fixes applied while [headingAidingState] is [HeadingAidingState.ALIGNED] and the device
     * moves, and grows again while it is [HeadingAidingState.LOST]. Nothing is allocated.
     *
     * @param result instance where the attitude and its covariance will be stored. It is left
     * untouched when this method returns `false`.
     * @return `true` if the covariance was stored, `false` in the pure mechanisation (no filter).
     */
    fun getFilterAttitudeCovariance(result: AttitudeCovariance): Boolean {
        val filter = driftFilter?.filter ?: return false
        val offset = PoseErrorStateKalmanFilter.ATTITUDE_INDEX
        for (i in 0 until COMPONENTS) {
            for (j in 0 until COMPONENTS) {
                attitudeBlock[i * COMPONENTS + j] = filter.getCovarianceAt(offset + i, offset + j)
            }
        }
        result.set(nedAttitude, attitudeBlock, AttitudeErrorFrame.NED)
        return true
    }

    /**
     * Gets the standard deviation of the velocity error estimated by the filter on each axis of
     * the local navigation frame, in m/s: the square roots of the diagonal of the velocity block
     * of the error covariance.
     *
     * @param result array of length 3 where the north, east and down standard deviations will be
     * stored. It is left untouched when this method returns `false`.
     * @return `true` if the values were stored, `false` in the pure mechanisation (no filter).
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getVelocityStandardDeviations(result: DoubleArray): Boolean =
        getBlockStandardDeviations(PoseErrorStateKalmanFilter.VELOCITY_INDEX, result)

    /**
     * Gets the accelerometer bias `b_a` estimated by the filter, in m/s². It is the bias left in
     * the measurements after the one they report themselves has been subtracted, and it is what
     * the mechanisation subtracts from the specific force before integrating.
     *
     * The bias is resolved in the body frame with NED-style axes; in Android device axes it is
     * `(y, x, −z)` of the stored values. It is zero in the pure mechanisation and after [reset].
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getAccelerometerBias(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }

        accelerometerBias.copyInto(result)
    }

    /**
     * Gets the gyroscope bias `b_g` estimated by the filter, in rad/s. For this processor it is
     * the drift rate of the injected attitude (see the class documentation): the gyroscope bias
     * when that attitude is the plain integration of the gyroscope, about zero on the observable
     * axes for a fused attitude. The component about the vertical is not observable from
     * zero-velocity updates, so without heading aiding it is not meaningful.
     *
     * With heading aiding, and only after position fixes have been applied while the device
     * moved, the component about the vertical is the heading drift rate of the injected attitude:
     * the vertical gyroscope bias for a plain integration of the gyroscope, the part of it the
     * source does not remove for a fused attitude without magnetometer, and about zero (it then
     * follows the change of the magnetic disturbance, not a bias) for a fused attitude with
     * magnetometer. It is removed from the attitude only with
     * [HeadingAidingSettings.estimateHeadingDrift] and while [headingAidingState] is
     * [HeadingAidingState.ALIGNED]; otherwise it is an estimate that is not applied.
     *
     * The bias is resolved in the body frame with NED-style axes; in Android device axes it is
     * `(y, x, −z)` of the stored values. It is zero in the pure mechanisation and after [reset].
     *
     * @param result array of length 3 where the x, y and z components will be stored.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    @Throws(IllegalArgumentException::class)
    fun getGyroscopeBias(result: DoubleArray) {
        require(result.size == COMPONENTS) { "result must have length 3" }

        gyroscopeBias.copyInto(result)
    }

    /**
     * Gets the absolute position (latitude, longitude, height), velocity and attitude of the
     * device as a geodetic NED frame. It is obtained by converting the frame of [getEcefFrame],
     * so its axes are the North, East and Down directions at the current position.
     *
     * Before any sample is processed the frame is at [initialLocation] with [initialVelocity]
     * and an identity attitude. While [isGeoReferenced] holds the frame comes from the
     * geo-reference of the map instead (see [getEcefFrame]): the position is that of the device
     * in the map and the heading is referred to true north, whatever the injected attitude
     * takes as north.
     *
     * @param result instance where the frame will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the frame was computed, `false` when there is no initial location and
     * [isGeoReferenced] is `false`.
     */
    fun getNedFrame(result: NEDFrame): Boolean {
        if (!getEcefFrame(ecefFrame)) {
            return false
        }

        ECEFtoNEDFrameConverter.convertECEFtoNED(ecefFrame, result)
        return true
    }

    /**
     * Gets the absolute position, velocity and attitude of the device as an ECEF frame.
     *
     * **From the initial location** (the default). The local state is mapped with the
     * navigation-to-ECEF rotation `C_n^e` evaluated at the start position (Groves eq. 2.150),
     * which assumes that the north of the injected attitude is the geodetic north:
     *
     * ```
     * p_ecef = p0_ecef + C_n^e d
     * v_ecef = C_n^e v
     * C_b^e  = C_n^e C_b^n
     * ```
     *
     * Before any sample is processed the frame is at [initialLocation] with [initialVelocity]
     * and an identity body-to-navigation attitude.
     *
     * **From the geo-reference of the map**, while [isGeoReferenced] holds ([mapFrame] has a
     * [MapFrame.geoReference] and [headingAidingState] is [HeadingAidingState.ALIGNED] or
     * [HeadingAidingState.LOST]); it takes precedence over the initial location, which is not
     * needed. The local state is first expressed in the true-north NED frame `t` whose origin is
     * the map origin at floor level (latitude and longitude of the geo-reference, height
     * `MapGeoReference.heightMeters + MapFrame.floorHeightMeters`):
     *
     * ```
     * (x, y, h)  = localNedToMap(d)              with mapAlignment (yaw α)
     * d_t        = mapToLocalNed(x, y, h)        with MapGeoReference.trueNorthAlignment (yaw α_T)
     * v_t        = R_z(θ) v ,  C_b^t = R_z(θ) C_b^n ,  θ = α_T − α
     * p_ecef = p_origin_ecef + C_t^e d_t ,  v_ecef = C_t^e v_t ,  C_b^e = C_t^e C_b^t
     * ```
     *
     * The steps from the map to ECEF (the true-north alignment, `p_origin_ecef` and `C_t^e`) are
     * those of [GeodeticMapConverter] (`mapToEcef`, `mapToEcefVelocity`), which the processor
     * creates once per [mapFrame], so a position converted by the caller with a converter of
     * the same map frame agrees with this frame. Once it exists this method does not allocate.
     *
     * `α` is [MapAlignment.yawRad] of [mapAlignment], `α_T` is
     * [MapGeoReference.trueNorthYawRad] and `C_t^e` is `C_n^e` at the map origin. `R_z(θ)` is a
     * rotation about the down axis, positive clockwise seen from above: the local north of the
     * filter is `α − α_T` counter-clockwise from true north, so **the true-north heading is the
     * heading in the local frame minus `mapAlignment.yawRad − geoReference.trueNorthYawRad`**,
     * and the horizontal components turn as `n_t = n cos θ − e sin θ`,
     * `e_t = n sin θ + e cos θ`. The down axis is shared. Like the first form it uses one
     * tangent plane, here at the map origin, which is exact to first order in the size of the
     * map over the radius of the Earth.
     *
     * The frame is as good as the alignment: its heading error is that of [getMapHeading]
     * ([mapYawStandardDeviation]). The values change at once when the alignment becomes
     * available, because the two forms do not refer to the same origin nor the same north.
     *
     * @param result instance where the frame will be stored. It is left untouched when this
     * method returns `false`.
     * @return `true` if the frame was computed, `false` when there is no initial location and
     * [isGeoReferenced] is `false`.
     */
    fun getEcefFrame(result: ECEFFrame): Boolean {
        val geoReference = mapFrame.geoReference
        if (geoReference != null && headingAidingState != HeadingAidingState.UNALIGNED) {
            getGeoReferencedEcefFrame(result)
            return true
        }
        if (initialLocation == null) {
            return false
        }

        val m = nedToEcef
        result.setCoordinates(
            startEcefPosition.x + m[0] * dn + m[1] * de + m[2] * dd,
            startEcefPosition.y + m[3] * dn + m[4] * de + m[5] * dd,
            startEcefPosition.z + m[6] * dn + m[7] * de + m[8] * dd
        )
        result.setVelocityCoordinates(
            m[0] * vn + m[1] * ve + m[2] * vd,
            m[3] * vn + m[4] * ve + m[5] * vd,
            m[6] * vn + m[7] * ve + m[8] * vd
        )

        Quaternion.product(nedToEcefRotation, nedAttitude, bodyToEcefRotation)
        bodyToEcefRotation.normalize()
        result.setCoordinateTransformationRotation(bodyToEcefRotation)
        return true
    }

    /**
     * Marks the last processed sample as the start of a segment whose straight-line distance and
     * path length are estimated (see [getDistance]). A segment that is already open is discarded
     * and restarted. Stand still at the point for the best result: the zero updates of the rest
     * refine the cloned start position.
     *
     * With heading aiding the mark shares the uncertainty of the map alignment, also when it is
     * made before the alignment exists, so the position fixes do not change the distance in
     * progress (see "Distance in progress" in the class documentation).
     *
     * @return `true` when the start was marked, `false` when there is no distance estimation
     * ([distanceSettings] is `null` or has both quantities disabled) or no sample has been
     * processed yet.
     */
    fun markDistanceStart(): Boolean {
        if (!distanceEnabled || !initialized) {
            return false
        }
        val settings = distanceSettings ?: return false
        val filter = driftFilter?.filter

        releaseSegmentSlots()
        segmentStarted = true
        segmentEnded = false
        segmentStart[0] = dn
        segmentStart[1] = de
        segmentStart[2] = dd
        segmentEnd.fill(0.0)
        chordStart[0] = dn
        chordStart[1] = de
        chordStart[2] = dd
        chordElapsed = 0.0
        segmentPathLength = 0.0
        segmentPathLengthHorizontal = 0.0
        previousSpeed = 0.0
        previousHorizontalSpeed = 0.0
        pathStepActive = false
        segmentStartTimestamp = previousTimestamp
        segmentEndTimestamp = previousTimestamp
        segmentFaultCount = filterFaultCount

        if (filter != null && distanceAugmentation != null) {
            if (settings.straightLineEnabled) {
                filter.markClone(FilterAugmentation.START)
            }
            if (settings.pathLengthEnabled) {
                filter.markClone(FilterAugmentation.PATH)
                if (settings.isChordMode) {
                    filter.markClone(FilterAugmentation.ROLLING)
                }
            }
        }
        return true
    }

    /**
     * Marks the last processed sample as the end of the segment. The last partial chord is added
     * to the path length, the path length stops growing and the end position is cloned, so that
     * the rest that usually follows still refines it. The values stay available through
     * [getDistance] until [clearDistance] or [reset].
     *
     * @return `true` when the end was marked, `false` when there is no distance estimation, the
     * start was not marked or the end is already marked.
     */
    fun markDistanceEnd(): Boolean {
        if (!distanceEnabled || !segmentStarted || segmentEnded) {
            return false
        }
        val settings = distanceSettings ?: return false
        val filter = driftFilter?.filter

        if (settings.pathLengthEnabled && settings.isChordMode) {
            closeChord(settings, true)
        }
        segmentEnded = true
        segmentEnd[0] = dn
        segmentEnd[1] = de
        segmentEnd[2] = dd
        segmentEndTimestamp = previousTimestamp
        pathStepActive = false

        if (filter != null && distanceAugmentation != null) {
            filter.releaseClone(FilterAugmentation.ROLLING)
            distanceAugmentation.clearPathStep()
            if (settings.straightLineEnabled) {
                filter.markClone(FilterAugmentation.END)
            }
        }
        return true
    }

    /**
     * Discards the segment (start and end marks, path length and cloned states). Does nothing
     * when there is no segment.
     */
    fun clearDistance() {
        releaseSegmentSlots()
        segmentStarted = false
        segmentEnded = false
        pathStepActive = false
    }

    /**
     * Gets the distance and the path length of the segment between the marks (or between the
     * start mark and the current position while the end is not marked), with their variances.
     *
     * The straight-line distance is `‖Δ‖` with `Δ = p̂_E − p̂_S`, and its variance `uᵀ Σ_Δ u`
     * with `Σ_Δ` built from the cloned start and end positions. The path length is the sum of the
     * steps accumulated by [processSample], its variance comes from the augmented path state.
     * The 3D path length is never reported below the 3D distance (nor the horizontal one below
     * the horizontal distance). The variance of the horizontal path length scales the 3D one by
     * the square of the ratio of both lengths, an approximation. Variances are `NaN` (and
     * [DistanceEstimate.hasCovariance] `false`) without a filter, with uncertainty disabled, or
     * when the filter was reset after the start mark.
     *
     * With heading aiding the position fixes turn and move the track without changing the
     * distance between the marks; range updates that correct the heading still can (see
     * "Distance in progress" in the class documentation).
     *
     * @param result instance where the estimate is stored.
     * @return `true` when [result] was filled, `false` when there is no distance estimation or no
     * start mark ([result] is untouched).
     */
    fun getDistance(result: DistanceEstimate): Boolean {
        val settings = distanceSettings
        if (settings == null || !distanceEnabled || !segmentStarted) {
            return false
        }
        val filter = driftFilter?.filter

        result.startTimestamp = segmentStartTimestamp
        result.endTimestamp = if (segmentEnded) segmentEndTimestamp else previousTimestamp
        result.isEndMarked = segmentEnded
        result.isValid = filterFaultCount == segmentFaultCount

        val displacement = result.displacement
        if (segmentEnded) {
            displacement[0] = segmentEnd[0] - segmentStart[0]
            displacement[1] = segmentEnd[1] - segmentStart[1]
            displacement[2] = segmentEnd[2] - segmentStart[2]
        } else {
            displacement[0] = dn - segmentStart[0]
            displacement[1] = de - segmentStart[1]
            displacement[2] = dd - segmentStart[2]
        }

        val uncertainty = settings.uncertaintyEnabled
        val hasDisplacementCovariance = uncertainty && settings.straightLineEnabled &&
                filter != null && filter.getDisplacementCovariance(distanceCovariance)
        val pathVariance = if (uncertainty && settings.pathLengthEnabled && filter != null) {
            filter.getAugmentedVariance()
        } else {
            Double.NaN
        }
        result.hasCovariance = hasDisplacementCovariance || !pathVariance.isNaN()

        if (hasDisplacementCovariance) {
            result.displacementCovariance.set(distanceCovariance, PositionFrame.LOCAL_NED)
            DistanceMath.distanceAndVariance(displacement, distanceCovariance, false, distanceResult)
            result.distance3d = distanceResult[0]
            result.distance3dVariance = distanceResult[1]
            DistanceMath.distanceAndVariance(displacement, distanceCovariance, true, distanceResult)
            result.distanceHorizontal = distanceResult[0]
            result.distanceHorizontalVariance = distanceResult[1]
            result.isResolved = DistanceMath.resolved(
                result.distance3d,
                result.distance3dVariance,
                settings.resolvedFactor
            )
        } else {
            result.displacementCovariance.covariance.fill(0.0)
            result.displacementCovariance.frame = PositionFrame.LOCAL_NED
            result.distance3d = DistanceMath.norm(displacement, COMPONENTS)
            result.distanceHorizontal = DistanceMath.norm(displacement, 2)
            result.distance3dVariance = Double.NaN
            result.distanceHorizontalVariance = Double.NaN
            result.isResolved = false
        }

        if (settings.pathLengthEnabled) {
            val path3d = maxOf(segmentPathLength, result.distance3d)
            val pathHorizontal = maxOf(segmentPathLengthHorizontal, result.distanceHorizontal)
            result.pathLength3d = path3d
            result.pathLengthHorizontal = pathHorizontal
            result.pathLength3dVariance = pathVariance
            val ratio = if (path3d > 0.0) pathHorizontal / path3d else 1.0
            result.pathLengthHorizontalVariance = pathVariance * ratio * ratio
        } else {
            result.pathLength3d = 0.0
            result.pathLengthHorizontal = 0.0
            result.pathLength3dVariance = Double.NaN
            result.pathLengthHorizontalVariance = Double.NaN
        }
        return true
    }

    /**
     * Processes one sample that has no gyroscope measurement: integrates the accelerometer
     * measurement using the provided attitude and updates [poseTransformation], the velocity and
     * the displacement.
     *
     * This is all the pure mechanisation needs. In the filtered mode the covariance is still
     * propagated, but the stationarity detector cannot run without a gyroscope, so the sample is
     * taken as not stationary and no zero update is applied; use the overload with a gyroscope
     * measurement instead.
     *
     * The first sample after construction or [reset] only initialises the state (start position,
     * initial heading, [initialVelocity]) and returns `false`. A sample whose timestamp is not
     * greater than the previous one, whose attitude is not finite or has zero norm, or whose
     * specific force is not finite, is ignored and leaves the state unchanged.
     *
     * @param attitude attitude of the device for this sample, as a body-to-navigation (NED)
     * quaternion, which is what the attitude processors of this library output. It does not need
     * to be normalised and it is not modified.
     * @param accelerometerMeasurement accelerometer measurement for this sample, in either ENU
     * (as delivered by Android) or NED coordinates. Its bias, when present, is subtracted. It is
     * not modified.
     * @param timestamp time of the sample in nanoseconds, from a monotonic clock.
     * @return `true` if a new pose was computed (and the listener notified), `false` for the
     * first sample, when the timestamp did not advance or when the sample is not valid.
     */
    fun process(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        timestamp: Long
    ): Boolean = processSample(attitude, accelerometerMeasurement, null, timestamp)

    /**
     * Processes one sample: integrates the accelerometer measurement using the provided attitude
     * and updates [poseTransformation], the velocity and the displacement. In the filtered mode
     * it also propagates the filter, runs the stationarity detector with both measurements and,
     * while the device is stationary, applies the zero updates and feeds their corrections back
     * (see the class documentation). In the pure mechanisation the gyroscope measurement is not
     * used.
     *
     * The first sample after construction or [reset] only initialises the state (start position,
     * initial heading, [initialVelocity]) and returns `false`. A sample whose timestamp is not
     * greater than the previous one, whose attitude is not finite or has zero norm, or whose
     * specific force is not finite, is ignored and leaves the state unchanged. A gyroscope
     * measurement that is not finite does not invalidate the sample: it is integrated, but it
     * restarts the stationarity detector, so no zero update is applied until its window is
     * filled again.
     *
     * @param attitude attitude of the device for this sample, as a body-to-navigation (NED)
     * quaternion, which is what the attitude processors of this library output. It does not need
     * to be normalised and it is not modified.
     * @param accelerometerMeasurement accelerometer measurement for this sample, in either ENU
     * (as delivered by Android) or NED coordinates. Its bias, when present, is subtracted. It is
     * not modified.
     * @param gyroscopeMeasurement gyroscope measurement for this sample, in either ENU (as
     * delivered by Android) or NED coordinates. Its bias, when present, is subtracted. It is not
     * modified.
     * @param timestamp time of the sample in nanoseconds, from a monotonic clock.
     * @return `true` if a new pose was computed (and the listener notified), `false` for the
     * first sample, when the timestamp did not advance or when the sample is not valid.
     */
    fun process(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement,
        timestamp: Long
    ): Boolean =
        processSample(attitude, accelerometerMeasurement, gyroscopeMeasurement, timestamp)

    /**
     * Sets the reference height of the floor constraint ([PoseFilterSettings.floorConstraintEnabled]):
     * the height above the map floor, in meters and up positive, that the device is held at. In the
     * start frame it is the down displacement `d_ref = mapAlignment.height − h`
     * ([MapAlignment.height] is the height of the start position above the floor; if it changes,
     * for example when the alignment is estimated, the height above the floor is the one that is
     * kept). When no reference is set, the constraint takes the height of the
     * filter at its first sample after a [reset].
     *
     * The estimated height is moved to it at the next processed sample: it is a correction, not a
     * motion, so a distance being measured does not change. While the constraint is
     * [FloorConstraintState.SUSPENDED] it is done when it resumes, and the difference is then part
     * of the floor change. It is kept by [reset] until the device leaves the floor (a floor
     * change detected, or reported with [notifyFloorChange]). It can be called from any thread.
     *
     * @param heightMeters height above the floor, in meters, or `null` to capture the current
     * height at the next sample instead.
     * @return `true` if stored; `false` when [heightMeters] is not finite.
     */
    fun setFloorReferenceHeight(heightMeters: Double?): Boolean {
        if (heightMeters != null && !heightMeters.isFinite()) {
            return false
        }
        synchronized(floorLock) {
            floorExplicitHeight = heightMeters ?: Double.NaN
            floorExplicitDirty = true
        }
        return true
    }

    /**
     * Reports that the device changes floor (stairs, lift, escalator): at the next processed
     * sample the floor constraint is suspended and it resumes after
     * [PoseFilterSettings.floorChangeSettleSeconds] of quiet vertical velocity. When
     * [newReferenceHeightMeters] is given it is the reference of the new floor (a height above the
     * same map floor as in [setFloorReferenceHeight]); the height is moved to it when the
     * constraint resumes. Otherwise the reference is set to the height reached at that moment.
     *
     * **Give a height only once the device is on the new floor.** Before the climb the constraint
     * would resume after the quiet time with the height of the new floor, and the climb would then
     * be added to it. When the change is about to start, call it without a height.
     *
     * The new height replaces the one of [setFloorReferenceHeight] (also after a [reset]), and a
     * call without height forgets it. It can be called from any thread; the last call before a
     * sample wins. It does nothing with the constraint disabled.
     *
     * @param newReferenceHeightMeters height above the floor of the new floor, in meters, or
     * `null` to re-anchor to the height where the device settles.
     * @return `true` if queued; `false` when [newReferenceHeightMeters] is not finite.
     */
    fun notifyFloorChange(newReferenceHeightMeters: Double? = null): Boolean {
        if (newReferenceHeightMeters != null && !newReferenceHeightMeters.isFinite()) {
            return false
        }
        synchronized(floorLock) {
            floorChangePending = true
            floorChangeHasHeight = newReferenceHeightMeters != null
            floorChangeHeight = newReferenceHeightMeters ?: Double.NaN
            floorExplicitHeight = floorChangeHeight
            floorExplicitDirty = false
        }
        return true
    }

    /**
     * Gets the reference height of the floor constraint.
     *
     * @return the reference as a height above the map floor, in meters and up positive
     * (`mapAlignment.height − d_ref`), or `NaN` while there is no reference (see
     * [floorConstraintState]).
     */
    fun getFloorReferenceHeight(): Double =
        if (floorConstraintState != FloorConstraintState.INACTIVE) mapAlignment.height - floorReferenceDown else Double.NaN

    /**
     * Discards the estimated state (timestamp, attitude, initial heading, velocity and
     * displacement) so that the next processed sample starts again at the configured initial
     * location with [initialVelocity]. The pose becomes the identity.
     *
     * In the filtered mode it also restores the initial covariance of the filter, empties the
     * window of the stationarity detector and discards the bias estimates and the accumulated
     * attitude correction.
     *
     * With heading aiding it also discards the fixes stored for the coarse initialisation and
     * returns [headingAidingState] to its initial value ([HeadingAidingState.UNALIGNED], or
     * [HeadingAidingState.ALIGNED] with [HeadingAidingSettings.alignmentKnown]). The start frame
     * changes with a reset, so an estimated [mapAlignment] is no longer valid: the values the
     * caller had set (the identity when none) are put back into it. A re-anchored alignment is
     * also put back, converted to the current map, which a reset keeps.
     */
    fun reset() {
        initialized = false
        previousTimestamp = 0L
        timeIntervalSeconds = 0.0

        setIdentity(nedAttitude)
        setIdentity(injectedAttitude)
        setIdentity(attitudeCorrection)
        setIdentity(inverseHeading)
        setIdentityMatrix(bodyToNav)
        accelerometerBias.fill(0.0)
        gyroscopeBias.fill(0.0)
        measuredForce.fill(0.0)
        compensatedForce.fill(0.0)
        isStationary = false
        stationarityConfidence = 0.0
        filterFaultCount = 0
        reanchoringCount = 0
        resetFixGate()
        positionHeld = false
        hasDetectorSample = false
        lastDetectorTimestamp = 0L
        driftFilter?.let {
            it.filter.reset()
            it.detector.reset()
        }
        resetHeadingAiding()
        cosHeading = 1.0
        sinHeading = 0.0
        clearDistance()
        externalPipeline?.reset()
        resetFloorConstraint()
        resetPedestrian()

        vn = initialVn
        ve = initialVe
        vd = initialVd

        dn = 0.0
        de = 0.0
        dd = 0.0

        previousAn = 0.0
        previousAe = 0.0
        previousAd = 0.0

        updatePose()
    }

    /**
     * Makes this processor use the queue, the counters and the history buffer of the external
     * measurements of another processor, which this one replaces. Measurements already queued are
     * kept and whoever submits to either processor reaches the same queue; the history is
     * emptied, because the states of this processor start again. It does nothing when either
     * processor was built without [externalSettings]. It must be called before this processor
     * receives samples and while the other one receives none.
     *
     * The heading aiding of this processor starts again as after [reset] (stored fixes, state
     * and times): nothing of the alignment estimated by the other processor is taken, because
     * the start frame of this one is new.
     *
     * @param other processor being replaced.
     */
    internal fun adoptExternalMeasurements(other: LocalPoseProcessor) {
        if (externalPipeline == null) {
            return
        }
        val pipeline = other.externalPipeline ?: return
        pipeline.restartHistory()
        externalPipeline = pipeline
        resetHeadingAiding()
        resetFixGate()
    }

    /**
     * Takes the height of the floor constraint the caller gave to another processor, so that
     * this one, which replaces it, starts with it as after a [reset].
     *
     * @param other processor being replaced.
     */
    internal fun adoptFloorReference(other: LocalPoseProcessor) {
        val height = synchronized(other.floorLock) { other.floorExplicitHeight }
        synchronized(floorLock) {
            floorExplicitHeight = height
            floorExplicitDirty = !height.isNaN()
        }
    }

    /**
     * Gets the alignment [reset] would put into [mapAlignment], in the current map: the one the
     * caller gave, converted at every re-anchoring, or the current one when nothing has replaced
     * it.
     *
     * @param result receives the alignment.
     */
    internal fun getCallerAlignment(result: MapAlignment) {
        val aiding = headingAiding
        result.copyFrom(
            if (aiding?.alignmentReplaced == true) aiding.callerAlignment else mapAlignment
        )
    }

    /**
     * Implementation of both [process] overloads.
     *
     * @param attitude body-to-navigation attitude of the sample.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param gyroscopeMeasurement gyroscope measurement of the sample, or `null` when there is
     * none.
     * @param timestamp time of the sample in nanoseconds.
     * @return `true` if a new pose was computed, `false` for the first sample, when the timestamp
     * did not advance or when the sample is not valid.
     */
    private fun processSample(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement?,
        timestamp: Long
    ): Boolean {
        if (!initialized) {
            initialize(attitude, accelerometerMeasurement, gyroscopeMeasurement, timestamp)
            return false
        }

        val dt = (timestamp - previousTimestamp) * NANOS_TO_SECONDS
        if (dt <= 0.0) {
            return false
        }

        if (!readSample(attitude, accelerometerMeasurement)) {
            return false
        }

        val aiding = headingAiding
        if (aiding != null && headingAidingState == HeadingAidingState.ALIGNED &&
            timestamp - lastAcceptedFixNs > aiding.timeoutNs
        ) {
            // no fix for too long: heading is a consider state again until the next one
            headingAidingState = HeadingAidingState.LOST
        }

        val drift = driftFilter
        if (drift != null) {
            // the injected attitude drifts at C b_g: remove it from the correction
            removeAttitudeDrift(dt)
        }
        computeAcceleration()

        val previousVn = vn
        val previousVe = ve
        val previousVd = vd

        // trapezoidal integration of acceleration
        val halfDt = 0.5 * dt
        vn = previousVn + halfDt * (previousAn + an)
        ve = previousVe + halfDt * (previousAe + ae)
        vd = previousVd + halfDt * (previousAd + ad)

        // trapezoidal integration of velocity
        dn += halfDt * (previousVn + vn)
        de += halfDt * (previousVe + ve)
        dd += halfDt * (previousVd + vd)

        val settings = distanceSettings
        val pathActive = settings != null && settings.pathLengthEnabled &&
                segmentStarted && !segmentEnded
        if (pathActive && settings != null && !settings.isChordMode) {
            integrateSpeed(dt, settings)
        } else {
            pathStepActive = false
        }

        if (drift != null) {
            propagateCovariance(drift.filter, dt)
            applyZeroUpdates(drift, accelerometerMeasurement, gyroscopeMeasurement, timestamp, dt)
            applyPedestrianUpdate(drift, timestamp)
            applyFloorConstraint(drift, dt)
        }

        if (pathActive && settings != null && settings.isChordMode) {
            chordElapsed += dt
            if (chordElapsed >= settings.pathLengthInterval) {
                closeChord(settings, false)
            }
        }

        previousAn = an
        previousAe = ae
        previousAd = ad
        previousTimestamp = timestamp
        timeIntervalSeconds = dt

        updatePose()

        processorListener?.onProcessed(this, timestamp, poseTransformation)
        externalPipeline?.let {
            recordAndProcessExternal(it, timestamp)
            reanchorIfNeeded(timestamp)
        }
        return true
    }

    /**
     * Initialises the state with the first sample: start time, initial heading, acceleration
     * and initial velocity, with zero displacement. In the filtered mode the sample also starts
     * filling the window of the stationarity detector.
     *
     * @param attitude body-to-navigation attitude of the sample.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param gyroscopeMeasurement gyroscope measurement of the sample, or `null` when there is
     * none.
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun initialize(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement?,
        timestamp: Long
    ) {
        if (!readSample(attitude, accelerometerMeasurement)) {
            // not a valid sample: wait for the next one to start
            return
        }
        computeAcceleration()

        // initial heading: twist of the attitude about the down axis
        val a = nedAttitude.a
        val d = nedAttitude.d
        val squaredNorm = a * a + d * d
        if (squaredNorm < HEADING_SINGULARITY_THRESHOLD) {
            // face down: heading is undefined, fall back to zero
            setIdentity(inverseHeading)
            cosHeading = 1.0
            sinHeading = 0.0
        } else {
            val norm = sqrt(squaredNorm)
            val headingA = a / norm
            val headingD = d / norm
            inverseHeading.a = headingA
            inverseHeading.b = 0.0
            inverseHeading.c = 0.0
            inverseHeading.d = -headingD
            cosHeading = headingA * headingA - headingD * headingD
            sinHeading = 2.0 * headingA * headingD
        }

        previousAn = an
        previousAe = ae
        previousAd = ad

        vn = initialVn
        ve = initialVe
        vd = initialVd

        dn = 0.0
        de = 0.0
        dd = 0.0

        previousTimestamp = timestamp
        timeIntervalSeconds = 0.0
        initialized = true

        headingAiding?.let { startHeadingAiding(it, timestamp) }

        driftFilter?.let {
            detectStationarity(
                it.detector,
                accelerometerMeasurement,
                gyroscopeMeasurement,
                timestamp
            )
        }

        updatePose()
        externalPipeline?.let { recordExternal(it, timestamp) }
    }

    /**
     * Validates a sample and stores its normalised attitude into [injectedAttitude] and its
     * specific force into [measuredForce].
     *
     * Nothing is stored when the sample is not valid, so one bad sample cannot make the state
     * NaN for the rest of the run.
     *
     * @param attitude body-to-navigation attitude of the sample.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @return `true` if the attitude and the specific force were stored, `false` when the
     * attitude is not finite or has zero norm, or the specific force is not finite.
     */
    private fun readSample(
        attitude: Quaternion,
        accelerometerMeasurement: AccelerometerSensorMeasurement
    ): Boolean {
        val squaredNorm = attitude.a * attitude.a + attitude.b * attitude.b +
                attitude.c * attitude.c + attitude.d * attitude.d
        if (!squaredNorm.isFinite() || squaredNorm < ATTITUDE_NORM_THRESHOLD) {
            return false
        }
        val norm = sqrt(squaredNorm)

        // specific force in the body frame (NED-style axes), bias of the measurement compensated,
        // or corrected when there is a corrector
        accelerometerMeasurement.toNed(nedMeasurement)
        val corrector = measurementCorrector
        sampleCorrector = corrector
        if (corrector != null) {
            corrector.correct(nedMeasurement, specificForce)
        } else {
            nedMeasurement.toTriad(specificForce)
        }
        val fx = specificForce.valueX
        val fy = specificForce.valueY
        val fz = specificForce.valueZ
        if (!(fx.isFinite() && fy.isFinite() && fz.isFinite())) {
            return false
        }

        measuredForce[0] = fx
        measuredForce[1] = fy
        measuredForce[2] = fz

        injectedAttitude.a = attitude.a / norm
        injectedAttitude.b = attitude.b / norm
        injectedAttitude.c = attitude.c / norm
        injectedAttitude.d = attitude.d / norm
        return true
    }

    /**
     * Computes, from the sample stored by [readSample] and the current corrections, the corrected
     * attitude `q = q_c ⊗ q_inj` into [nedAttitude] and [bodyToNav], the bias-compensated
     * specific force `f_b − b_a` into [compensatedForce] and the acceleration of the device in
     * the local navigation frame, `a_n = C_b^n (f_b − b_a) + [0, 0, g]`, into [an], [ae] and
     * [ad].
     *
     * In the pure mechanisation the correction is the identity and the bias is zero, so the
     * injected attitude and the measured specific force are used as they are.
     */
    private fun computeAcceleration() {
        if (driftFilter != null) {
            Quaternion.product(attitudeCorrection, injectedAttitude, nedAttitude)
            nedAttitude.normalize()
        } else {
            nedAttitude.a = injectedAttitude.a
            nedAttitude.b = injectedAttitude.b
            nedAttitude.c = injectedAttitude.c
            nedAttitude.d = injectedAttitude.d
        }

        val fx = measuredForce[0] - accelerometerBias[0]
        val fy = measuredForce[1] - accelerometerBias[1]
        val fz = measuredForce[2] - accelerometerBias[2]
        compensatedForce[0] = fx
        compensatedForce[1] = fy
        compensatedForce[2] = fz

        // C_b^n from the quaternion
        val a = nedAttitude.a
        val b = nedAttitude.b
        val c = nedAttitude.c
        val d = nedAttitude.d

        val qaa = a * a
        val qbb = b * b
        val qcc = c * c
        val qdd = d * d
        val qab = a * b
        val qac = a * c
        val qad = a * d
        val qbc = b * c
        val qbd = b * d
        val qcd = c * d

        val m = bodyToNav
        m[0] = qaa + qbb - qcc - qdd
        m[1] = 2.0 * (qbc - qad)
        m[2] = 2.0 * (qbd + qac)
        m[3] = 2.0 * (qbc + qad)
        m[4] = qaa - qbb + qcc - qdd
        m[5] = 2.0 * (qcd - qab)
        m[6] = 2.0 * (qbd - qac)
        m[7] = 2.0 * (qcd + qab)
        m[8] = qaa - qbb - qcc + qdd

        an = m[0] * fx + m[1] * fy + m[2] * fz
        ae = m[3] * fx + m[4] * fy + m[5] * fz
        ad = m[6] * fx + m[7] * fy + m[8] * fz + gravityNorm
    }

    /**
     * Removes from the accumulated attitude correction the drift of the injected attitude over
     * one interval, `q_c ← q(−C_b^n b_g dt) ⊗ q_c`, using `C_b^n` of the previous sample.
     *
     * The component about the down axis (the heading drift) is only removed with
     * [HeadingAidingSettings.estimateHeadingDrift] and while [headingAidingState] is
     * [HeadingAidingState.ALIGNED], which is when position fixes make it observable; otherwise
     * it is left in.
     *
     * @param dt time elapsed since the previous sample, in seconds.
     */
    private fun removeAttitudeDrift(dt: Double) {
        val bx = gyroscopeBias[0]
        val by = gyroscopeBias[1]
        val bz = gyroscopeBias[2]
        if (bx == 0.0 && by == 0.0 && bz == 0.0) {
            return
        }

        val m = bodyToNav
        val aiding = headingAiding
        val down = if (aiding != null && aiding.settings.estimateHeadingDrift &&
            headingAidingState == HeadingAidingState.ALIGNED
        ) {
            -(m[6] * bx + m[7] * by + m[8] * bz) * dt
        } else {
            // heading is not observable: the drift about the down axis is left in
            0.0
        }
        rotateAttitudeCorrection(
            -(m[0] * bx + m[1] * by + m[2] * bz) * dt,
            -(m[3] * bx + m[4] * by + m[5] * bz) * dt,
            down
        )
    }

    /**
     * Applies a small rotation of the navigation frame to the accumulated attitude correction:
     * `q_c ← normalise([1, θ/2] ⊗ q_c)`, which to first order is `C_c ← (I + [θ∧]) C_c`.
     *
     * @param thetaN north component of the rotation vector `θ`, in radians.
     * @param thetaE east component of the rotation vector `θ`, in radians.
     * @param thetaD down component of the rotation vector `θ`, in radians.
     */
    private fun rotateAttitudeCorrection(thetaN: Double, thetaE: Double, thetaD: Double) {
        val sb = 0.5 * thetaN
        val sc = 0.5 * thetaE
        val sd = 0.5 * thetaD

        val ca = attitudeCorrection.a
        val cb = attitudeCorrection.b
        val cc = attitudeCorrection.c
        val cd = attitudeCorrection.d

        // Hamilton product [1, sb, sc, sd] ⊗ [ca, cb, cc, cd]
        val a = ca - sb * cb - sc * cc - sd * cd
        val b = cb + sb * ca + sc * cd - sd * cc
        val c = cc - sb * cd + sc * ca + sd * cb
        val d = cd + sb * cc - sc * cb + sd * ca

        val norm = sqrt(a * a + b * b + c * c + d * d)
        attitudeCorrection.a = a / norm
        attitudeCorrection.b = b / norm
        attitudeCorrection.c = c / norm
        attitudeCorrection.d = d / norm
    }

    /**
     * Propagates the covariance of the filter over the interval between two samples, with the
     * attitude and the bias-compensated specific force the mechanisation has just used. An
     * interval longer than [PoseErrorStateKalmanFilter.MAX_PROPAGATION_INTERVAL_SECONDS] is
     * propagated in equal steps no longer than that, up to [MAX_PROPAGATION_STEPS] steps; beyond
     * that (a gap of more than 20 s) the steps become longer, which is of no consequence
     * because by then the pose is meaningless.
     *
     * @param filter filter to propagate.
     * @param dt time elapsed since the previous sample, in seconds.
     */
    private fun propagateCovariance(filter: PoseErrorStateKalmanFilter, dt: Double) {
        val steps = ceil(dt / PoseErrorStateKalmanFilter.MAX_PROPAGATION_INTERVAL_SECONDS)
            .coerceIn(1.0, MAX_PROPAGATION_STEPS.toDouble()).toInt()
        val step = dt / steps
        val augmentation = distanceAugmentation
        filter.additionalAccelerationNoisePsd = additionalAccelerationNoisePsd()
        repeat(steps) {
            if (augmentation != null) {
                if (pathStepActive) {
                    pathRow[PoseErrorStateKalmanFilter.VELOCITY_INDEX] = step * pathDirection[0]
                    pathRow[PoseErrorStateKalmanFilter.VELOCITY_INDEX + 1] = step * pathDirection[1]
                    pathRow[PoseErrorStateKalmanFilter.VELOCITY_INDEX + 2] = step * pathDirection[2]
                    augmentation.setPathStep(pathRow)
                } else {
                    augmentation.clearPathStep()
                }
            }
            filter.predict(step, bodyToNav, compensatedForce)
        }
    }

    /**
     * Adds the path length travelled during the sample in the velocity mode (trapezoidal rule on
     * the rectified speed) and prepares the row `g = [0, τ uᵀ, 0, 0, 0]` of the path state for
     * the covariance propagation of the sample. A speed below [DistanceSettings.minimumSpeed]
     * counts as zero, and the path does not grow while the previous sample was stationary.
     *
     * The speed is not reduced by the variance of the velocity: that variance is larger than the
     * error it stands for, so subtracting it removes real movement.
     *
     * @param dt interval since the previous sample in seconds.
     * @param settings distance settings.
     */
    private fun integrateSpeed(
        dt: Double,
        settings: DistanceSettings
    ) {
        val speed = sqrt(vn * vn + ve * ve + vd * vd)
        val rectified = if (isStationary || speed < settings.minimumSpeed) 0.0 else speed
        val scale = if (speed > 0.0) rectified / speed else 0.0
        val horizontal = sqrt(vn * vn + ve * ve) * scale

        segmentPathLength += 0.5 * (previousSpeed + rectified) * dt
        segmentPathLengthHorizontal += 0.5 * (previousHorizontalSpeed + horizontal) * dt
        previousSpeed = rectified
        previousHorizontalSpeed = horizontal

        pathStepActive = rectified > 0.0 && speed > 0.0
        if (pathStepActive) {
            pathDirection[0] = vn / speed
            pathDirection[1] = ve / speed
            pathDirection[2] = vd / speed
        }
    }

    /**
     * Closes the current chord (chord mode): when the mean speed over it exceeds
     * [DistanceSettings.minimumSpeed] and the device is not stationary, its length `‖p̂ − r̂‖` is
     * added to the path length and the path state of the filter jumps by `uᵀ (δp − δr)`. The
     * rolling clone is then taken again at the current position.
     *
     * @param settings distance settings.
     * @param partial `true` when closing the last chord at the end mark, which may be shorter
     * than the interval.
     */
    private fun closeChord(settings: DistanceSettings, partial: Boolean) {
        val deltaN = dn - chordStart[0]
        val deltaE = de - chordStart[1]
        val deltaD = dd - chordStart[2]
        val length = sqrt(deltaN * deltaN + deltaE * deltaE + deltaD * deltaD)
        val elapsed = chordElapsed
        val moving = elapsed > 0.0 && length / elapsed > settings.minimumSpeed &&
                (partial || !isStationary)
        if (moving) {
            segmentPathLength += length
            segmentPathLengthHorizontal += sqrt(deltaN * deltaN + deltaE * deltaE)
            val filter = driftFilter?.filter
            if (filter != null && distanceAugmentation != null) {
                pathDirection[0] = deltaN / length
                pathDirection[1] = deltaE / length
                pathDirection[2] = deltaD / length
                filter.addPathChord(pathDirection)
            }
        }
        chordStart[0] = dn
        chordStart[1] = de
        chordStart[2] = dd
        chordElapsed = 0.0
        if (!partial) {
            driftFilter?.filter?.markClone(FilterAugmentation.ROLLING)
        }
    }

    /**
     * Creates the augmentation of the filter for the distance estimation and hands it to the
     * filter.
     *
     * @return the configured augmentation, or `null` when it is not needed or there is no filter.
     */
    private fun createDistanceAugmentation(): FilterAugmentation? {
        val settings = distanceSettings ?: return null
        val filter = driftFilter?.filter ?: return null
        // with heading aiding the clones are also what lets a position fix correct the marks
        // together with the current position, whether the uncertainty is reported or not
        val enabled = settings.straightLineEnabled || settings.pathLengthEnabled
        if (!settings.needsAugmentation && !(enabled && headingAidingSettings != null)) {
            return null
        }
        val augmentation = FilterAugmentation()
        augmentation.configure(
            settings.straightLineEnabled,
            settings.pathLengthEnabled && settings.isChordMode,
            settings.pathLengthEnabled
        )
        filter.augmentation = augmentation
        return augmentation
    }

    /**
     * Creates the range offset states of the filter and hands them to it.
     *
     * @return the states, or `null` when they are not enabled or there is no filter.
     */
    private fun createRangeOffsetStates(): RangeOffsetStates? {
        val drift = driftFilter ?: return null
        val settings = drift.settings
        if (!settings.estimatesAnyRangeOffset() || settings.maxRangeOffsetSlots < 1) {
            return null
        }
        // the states need a model for profile 0: when it is not estimated none is acquired with it, so any
        // model of a profile that is estimated stands in
        val profileModels = List(settings.rangeProfiles.size) { settings.rangeOffsetModelOf(it + 1) }
        val defaultModel = if (settings.rangeOffsetModel != RangeOffsetModel.NONE) {
            settings.rangeOffsetModel
        } else {
            profileModels.first { it != RangeOffsetModel.NONE }
        }
        val states = RangeOffsetStates(
            settings.maxRangeOffsetSlots,
            defaultModel,
            settings.rangeOffsetInitialSd,
            settings.rangeOffsetProcessNoise,
            settings.rangeOffsetTimeConstantSeconds,
            profileModels
        )
        drift.filter.rangeOffsets = states
        return states
    }

    /**
     * Releases every augmented slot of the filter used by a segment.
     */
    private fun releaseSegmentSlots() {
        val filter = driftFilter?.filter
        if (filter != null && distanceAugmentation != null) {
            filter.releaseClone(FilterAugmentation.START)
            filter.releaseClone(FilterAugmentation.END)
            filter.releaseClone(FilterAugmentation.ROLLING)
            filter.releaseClone(FilterAugmentation.PATH)
            distanceAugmentation.clearPathStep()
        }
    }

    /**
     * Applies the corrections of the augmented states produced by the last filter update to the
     * estimates of the segment: `p̂_a ← p̂_a − δ` (same convention as the position). After a
     * position fix that corrected the heading, the start mark is then moved so that the chord of
     * the segment (to the end mark, or to the current position) is the one of [turnExplained]:
     * the part of its correction that the heading explains turns it and does not lengthen it.
     *
     * @param filter filter that produced the corrections.
     */
    private fun feedBackDistance(filter: PoseErrorStateKalmanFilter) {
        val augmentation = distanceAugmentation ?: return
        if (!segmentStarted) {
            return
        }
        val corrections = filter.augmentedCorrections
        // chord of the segment before the corrections: to the end mark, or to the position the
        // device had before this update
        val keepChord = headingFeedBack &&
                augmentation.isActive(FilterAugmentation.START) &&
                (!segmentEnded || augmentation.isActive(FilterAugmentation.END))
        val chordN = (if (segmentEnded) segmentEnd[0] else feedBackPreviousDn) - segmentStart[0]
        val chordE = (if (segmentEnded) segmentEnd[1] else feedBackPreviousDe) - segmentStart[1]
        subtractClone(augmentation, FilterAugmentation.START, segmentStart, corrections)
        subtractClone(augmentation, FilterAugmentation.END, segmentEnd, corrections)
        if (keepChord) {
            // the part of the correction across the chord that the heading correction explains
            // turns it, and must not lengthen it
            val endN = if (segmentEnded) segmentEnd[0] else dn
            val endE = if (segmentEnded) segmentEnd[1] else de
            turnExplained(
                chordN, chordE, endN - segmentStart[0], endE - segmentStart[1], feedBackYaw
            )
            segmentStart[0] = endN - turnedNorth
            segmentStart[1] = endE - turnedEast
        }
        subtractClone(augmentation, FilterAugmentation.ROLLING, chordStart, corrections)
        val path = augmentation.getColumn(FilterAugmentation.PATH)
        if (path >= 0 && augmentation.isActive(FilterAugmentation.PATH)) {
            val correction = corrections[path]
            val ratio = if (segmentPathLength > 0.0) {
                segmentPathLengthHorizontal / segmentPathLength
            } else {
                1.0
            }
            segmentPathLength -= correction
            segmentPathLengthHorizontal -= correction * ratio
        }
    }

    /**
     * Subtracts the corrections of an active clone from its estimate.
     *
     * @param augmentation augmentation that owns the slot.
     * @param slot slot of the clone.
     * @param estimate 3-element estimate of the clone.
     * @param corrections corrections of every augmented column.
     */
    private fun subtractClone(
        augmentation: FilterAugmentation,
        slot: Int,
        estimate: DoubleArray,
        corrections: DoubleArray
    ) {
        val column = augmentation.getColumn(slot)
        if (column >= 0 && augmentation.isActive(slot)) {
            for (i in 0 until COMPONENTS) {
                estimate[i] -= corrections[column + i]
            }
        }
    }

    /**
     * Runs the stationarity detector and, while the device is stationary, applies the
     * zero-velocity update and the optional zero position-displacement update, feeding the
     * corrections of each one back before the next. The acceleration is recomputed at the end
     * so that the next integration step starts from the corrected attitude and biases.
     *
     * @param drift filter, detector and settings.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param gyroscopeMeasurement gyroscope measurement of the sample, or `null` when there is
     * none.
     * @param timestamp time of the sample in nanoseconds.
     * @param dt interval since the previous sample in seconds. The noise of the updates is
     * scaled with it ([PoseFilterSettings.zeroUpdateNoiseScale]).
     */
    private fun applyZeroUpdates(
        drift: DriftFilter,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement?,
        timestamp: Long,
        dt: Double
    ) {
        detectStationarity(
            drift.detector,
            accelerometerMeasurement,
            gyroscopeMeasurement,
            timestamp
        )
        if (!isStationary) {
            positionHeld = false
            return
        }

        val settings = drift.settings
        val filter = drift.filter
        val noiseScale = settings.zeroUpdateNoiseScale(dt)

        try {
            // zero-velocity update: δz = −v
            measurementVector[0] = vn
            measurementVector[1] = ve
            measurementVector[2] = vd
            feedBack(
                filter.updateZeroVelocity(
                    measurementVector,
                    settings.zeroVelocityNoiseStandardDeviation(stationarityConfidence) * noiseScale
                )
            )

            if (settings.zeroPositionDisplacementUpdateEnabled) {
                if (positionHeld) {
                    // zero position-displacement update: δz = d_held − d
                    measurementVector[0] = dn
                    measurementVector[1] = de
                    measurementVector[2] = dd
                    feedBack(
                        filter.updateZeroPositionDisplacement(
                            measurementVector,
                            heldDisplacement,
                            settings.zeroPositionDisplacementNoiseStandardDeviation * noiseScale
                        )
                    )
                } else {
                    // first sample of the rest: this is the position to hold
                    heldDisplacement[0] = dn
                    heldDisplacement[1] = de
                    heldDisplacement[2] = dd
                    positionHeld = true
                }
            }
        } catch (_: IllegalStateException) {
            // the covariance is no longer positive definite and the update was not applied:
            // start the covariance again and keep the nominal state, so that a filter fault
            // never reaches the thread that delivers the sensor samples
            recoverFromFilterFault(filter)
        }

        computeAcceleration()
    }

    /**
     * Pedestrian dead reckoning (Groves 6.4, 16.2.4, 15.4.2): applied after the zero updates on
     * every sample while [pedestrianSettings] is given. Nothing is done without them.
     *
     * 1. The step detector sees the specific force of the sample and the activity classifier its
     *    verdict, the stationarity of the sample and the step. Nothing else happens unless the
     *    activity is [ActivityState.WALKING] and the device is not stationary, which is the
     *    mirror of the zero updates, and the step belongs to the gait
     *    ([ActivityClassifier.isWalkingStep]).
     * 2. Each detected step with a known duration `τ` and force variance `σf²` has the length
     *    `Δr = c0 + c1/τ + c2 σf²` ([StepLengthModel]) and the speed `v = Δr/τ`. Steps slower than
     *    [PedestrianSettings.minimumSpeed] are counted for the calibration but not applied.
     * 3. The walking direction is `ψ = ψ_dev + ψ_bh`: the heading of the first body axis in the
     *    corrected attitude, `atan2(C_21, C_11)`, plus the boresight angle. A step is skipped when
     *    that axis is within about 11 degrees of the vertical, where its heading is undefined, and,
     *    with [PedestrianSettings.estimateBoresight], while the boresight is not known well enough
     *    ([PedestrianCalibrator.isBoresightUsable]).
     * 4. The innovations are `δz_a = v − v̂·u` and `δz_c = −v̂·c` (`u = (cos ψ, sin ψ)`,
     *    `c = (−sin ψ, cos ψ)`), with variances `σ_a² k` and `σ_c² k` (`k` =
     *    [PedestrianSettings.noiseInflation]); an estimated boresight adds `(v σ_ψbh)²` to the
     *    second. They are gated with
     *    `d² ≤ ConfidenceFactor.joint(gateConfidence, 2)²` (a rejected step is only counted) and
     *    applied with [PoseErrorStateKalmanFilter.updateHorizontalVelocity], whose gain only
     *    reaches velocity and position: heading is never corrected. With [headingAidingSettings]
     *    the position fixes correct the heading, and the model also has the term `v δψ_d` across the
     *    walking direction, which comes from that heading: without it the fixes turn the heading
     *    away. Without heading aiding the term is left out, because nothing uses the correlation
     *    and the drift in simulation is larger with it (1.3 against 0.66 % of the distance).
     *
     * Every step that is used is also given to the [PedestrianCalibrator] of the step length and the
     * boresight; one that is detected but not used interrupts it, because the person moved and the
     * steps do not say how much.
     *
     * The accumulated attitude correction is not touched, the noise is not scaled with the
     * sample rate (it is per step, not per sample) and nothing is allocated.
     *
     * @param drift filter, detector and settings.
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun applyPedestrianUpdate(drift: DriftFilter, timestamp: Long) {
        val ped = pedestrian ?: return
        val stepDetected = ped.detector.process(
            measuredForce[0],
            measuredForce[1],
            measuredForce[2],
            timestamp
        )
        val state = ped.classifier.process(
            isStationary,
            stepDetected,
            ped.detector.stepTimeNs,
            timestamp
        )
        if (!stepDetected) {
            return
        }
        val duration = ped.detector.durationSeconds
        val forceVariance = ped.detector.forceVariance
        val m = bodyToNav
        if (state != ActivityState.WALKING || isStationary || !ped.classifier.isWalkingStep ||
            !(duration > 0.0 && duration.isFinite() && forceVariance.isFinite()) ||
            hypot(m[0], m[3]) < PEDESTRIAN_MINIMUM_HORIZONTAL_AXIS
        ) {
            // the person moved, but the length or the direction of the step is not known
            ped.calibrator.interrupt()
            return
        }
        val settings = ped.settings
        val stepLength = ped.model.stepLength(duration, forceVariance)
        val heading = atan2(m[3], m[0])
        ped.calibrator.addStep(stepLength, cos(heading), sin(heading))
        val speed = stepLength / duration
        if (speed < settings.minimumSpeed) {
            return
        }
        if (!ped.calibrator.isBoresightUsable) {
            return
        }
        val direction = heading + ped.calibrator.boresight
        val alongNorth = cos(direction)
        val alongEast = sin(direction)

        val filter = drift.filter
        try {
            updatePedestrianVelocity(ped, filter, alongNorth, alongEast, speed)
        } catch (_: IllegalStateException) {
            // same policy as the zero updates: start the covariance again, keep the nominal state
            recoverFromFilterFault(filter)
        }
        computeAcceleration()
    }

    /**
     * The velocity pseudo-measurement of a step of [applyPedestrianUpdate].
     *
     * @param ped state of the pedestrian dead reckoning.
     * @param filter filter to update.
     * @param alongNorth north component of the unit vector of the walking direction.
     * @param alongEast east component of the unit vector of the walking direction.
     * @param speed speed of the step, in m/s.
     */
    private fun updatePedestrianVelocity(
        ped: PedestrianState,
        filter: PoseErrorStateKalmanFilter,
        alongNorth: Double,
        alongEast: Double,
        speed: Double
    ) {
        val settings = ped.settings
        val along = speed - (vn * alongNorth + ve * alongEast)
        val across = -(-vn * alongEast + ve * alongNorth)
        val acrossSigma = settings.acrossNoiseStandardDeviation
        val alongVariance = settings.alongNoiseStandardDeviation *
                settings.alongNoiseStandardDeviation * settings.noiseInflation
        // a boresight error of σ_ψbh moves the velocity of the step sideways by v σ_ψbh
        val acrossVariance = acrossSigma * acrossSigma * settings.noiseInflation +
                if (settings.estimateBoresight) speed * speed * ped.calibrator.boresightVariance else 0.0
        val headingSpeed = if (headingAidingSettings != null) speed else 0.0
        val nis = filter.horizontalVelocityInnovationStatistic(
            alongNorth, alongEast, along, across, alongVariance, acrossVariance, headingSpeed
        )
        // a NaN statistic fails this comparison: it is a rejection
        if (!(nis <= ped.gateThreshold)) {
            rejectedPedestrianUpdateCount++
            return
        }
        feedBack(
            filter.updateHorizontalVelocity(
                alongNorth, alongEast, along, across, alongVariance, acrossVariance,
                headingSpeed
            )
        )
        pedestrianUpdateCount++
    }

    /**
     * Returns the pedestrian dead reckoning to the state before the first sample, with its
     * counters.
     */
    private fun resetPedestrian() {
        pedestrian?.reset()
        pedestrianUpdateCount = 0
        rejectedPedestrianUpdateCount = 0
    }

    /**
     * Floor (constant height) constraint, Groves 15.4.2: applied after the zero updates on every
     * sample while [PoseFilterSettings.floorConstraintEnabled]. Nothing is done when it is off.
     *
     * 1. Pending [setFloorReferenceHeight] and [notifyFloorChange] calls are taken. The reference
     *    is the explicit one or, when none, the down displacement `dd` of the first sample.
     * 2. The down velocity is low-pass filtered with time constant
     *    [PoseFilterSettings.floorChangeWindowSeconds]: `α = 1 − exp(−dt/τ)`. While active, a
     *    filtered speed above [PoseFilterSettings.floorChangeVelocityThresholdMetersPerSecond] or
     *    a departure from `d_ref` above [PoseFilterSettings.floorChangeHeightThresholdMeters]
     *    suspends the constraint. Both are measured on the vertical state without the corrections
     *    made since the older of two checkpoints (one to two windows ago), because the constraint
     *    itself holds `vd` near zero and `dd` near the reference; on suspension those corrections
     *    are withdrawn ([restoreInertialHeight]). While suspended it resumes after
     *    [PoseFilterSettings.floorChangeSettleSeconds] of filtered speed below the threshold, and
     *    the reference becomes the current height, or the current height becomes the reference when
     *    the caller gave one ([moveToFloorReference]).
     * 3. While active and not stationary: `δz = d_ref − dd`, `R = (σ k)²` with
     *    `k = sqrt(τ_ref/dt)` as in the zero updates, gate `δz²/S ≤ ConfidenceFactor.joint(c, 1)²`
     *    (a rejected update is only counted), then the vertical position update and, when
     *    enabled, the vertical velocity update to zero.
     *
     * The thresholds are in meters and seconds and the filters are derived from `dt`, so the
     * behaviour does not depend on the sample rate.
     *
     * @param drift filter, detector and settings.
     * @param dt interval since the previous sample in seconds.
     */
    private fun applyFloorConstraint(drift: DriftFilter, dt: Double) {
        val settings = drift.settings
        if (!settings.floorConstraintEnabled) {
            return
        }

        var explicitDirty: Boolean
        var explicitHeight: Double
        var change: Boolean
        var changeHasHeight: Boolean
        var changeHeight: Double
        synchronized(floorLock) {
            explicitDirty = floorExplicitDirty
            explicitHeight = floorExplicitHeight
            change = floorChangePending
            changeHasHeight = floorChangeHasHeight
            changeHeight = floorChangeHeight
            floorExplicitDirty = false
            floorChangePending = false
        }

        val suspended = floorConstraintState == FloorConstraintState.SUSPENDED
        if (explicitDirty) {
            floorCallerHeight = explicitHeight
            if (explicitHeight.isNaN() && !suspended) {
                floorReferenceDown = dd
                floorPlaneOffset = 0.0
            }
        }
        if (floorConstraintState == FloorConstraintState.INACTIVE) {
            if (floorCallerHeight.isNaN()) {
                floorReferenceDown = dd
            }
            floorConstraintState = FloorConstraintState.ACTIVE
            floorFilteredVd = vd
            floorQuietSeconds = 0.0
            restartFloorCheckpoints(drift.filter)
        }
        if (isStationary) {
            // at rest the zero updates hold the state and the constraint is not applied
            restartFloorCheckpoints(drift.filter)
        } else {
            advanceFloorCheckpoints(drift.filter, dt, settings.floorChangeWindowSeconds)
        }
        if (change) {
            if (!suspended) {
                restoreInertialHeight(drift)
                suspendFloorConstraint()
            }
            floorQuietSeconds = 0.0
            floorCallerHeight = if (changeHasHeight) changeHeight else Double.NaN
        }
        if (!floorCallerHeight.isNaN()) {
            val reference = mapAlignment.height - floorCallerHeight
            if (floorConstraintState != FloorConstraintState.ACTIVE) {
                floorReferenceDown = reference
            } else if (explicitDirty || reference != floorReferenceDown) {
                // a height given by the caller, or a new height of the alignment
                correctFloorHeight(drift, reference)
            }
        }

        val threshold = settings.floorChangeVelocityThresholdMetersPerSecond

        if (floorConstraintState == FloorConstraintState.ACTIVE) {
            val alpha = 1.0 - exp(-dt / settings.floorChangeWindowSeconds)
            floorFilteredVd += alpha * (floorInertialVelocity[floorOldest] - floorFilteredVd)
            val departure = floorInertialDisplacement[floorOldest] - floorReferenceDown
            val age = floorCheckpointAge[floorOldest]
            if (abs(floorFilteredVd) > threshold || abs(departure) >
                settings.floorChangeHeightThresholdMeters + 0.5 * FLOOR_VELOCITY_DRIFT * age * age
            ) {
                restoreInertialHeight(drift)
                suspendFloorConstraint()
                floorCallerHeight = Double.NaN
                synchronized(floorLock) {
                    if (!floorExplicitDirty && !floorChangePending) {
                        // the device has left the floor of the height the caller gave
                        floorExplicitHeight = Double.NaN
                    }
                }
            }
        } else {
            suspendedSeconds += dt
            val settle = settings.floorChangeSettleSeconds
            val alpha = if (settle > 0.0) 1.0 - exp(-2.0 * dt / settle) else 1.0
            val short = floorCheckpointAge[floorOldest] <=
                    FLOOR_MAX_CHANGE_WINDOWS * settings.floorChangeWindowSeconds
            val velocity = if (short) floorInertialVelocity[floorOldest] else vd
            floorSettleVd += alpha * (velocity - floorSettleVd)
            // the velocity drifts while nothing holds it: without this allowance the drift alone
            // would keep the constraint suspended for ever
            val quiet = threshold + FLOOR_VELOCITY_DRIFT * floorCheckpointAge[floorOldest]
            floorQuietSeconds = if (abs(floorSettleVd) > quiet) 0.0 else floorQuietSeconds + dt
            if (floorQuietSeconds <= 0.5 * settle) {
                floorQuietDisplacement = 0.0
                floorQuietDisplacementSeconds = 0.0
            } else {
                floorQuietDisplacement += velocity * dt
                floorQuietDisplacementSeconds += dt
            }
            if (floorQuietSeconds >= settle) {
                if (short) {
                    restoreInertialHeight(drift)
                }
                removeSettledVelocity(drift)
                if (floorCallerHeight.isNaN()) {
                    floorReferenceDown = dd
                } else {
                    moveToFloorReference(drift)
                }
                restartFloorCheckpoints(drift.filter)
                floorFilteredVd = 0.0
                floorQuietSeconds = 0.0
                floorConstraintState = FloorConstraintState.ACTIVE
            }
        }

        if (floorConstraintState != FloorConstraintState.ACTIVE || isStationary) {
            return
        }
        val innovation = floorReferenceDown - dd
        if (!innovation.isFinite()) {
            return
        }
        limitFloorPlaneOffset()

        val filter = drift.filter
        val noiseScale = settings.zeroUpdateNoiseScale(dt)
        try {
            val sigma = settings.floorHeightNoiseStandardDeviation * noiseScale
            val variance = sigma * sigma
            if (!(variance > 0.0 && variance.isFinite())) {
                // the noise is so small (or large) that its square is not usable: same policy as
                // a covariance that is no longer positive definite
                recoverFromFilterFault(filter)
                return
            }
            // what a re-anchoring added is known, so it does not count as an outlier
            val nis = filter.verticalPositionInnovationStatistic(
                innovation - floorPlaneOffset, variance
            )
            // a NaN statistic fails this comparison: it is a rejection
            if (!(nis <= floorGateThreshold)) {
                rejectedFloorUpdateCount++
                return
            }
            feedBack(filter.updateVerticalPosition(innovation, variance))
            floorUpdateCount++
            if (settings.floorVerticalVelocityUpdateEnabled) {
                val velocitySigma = settings.floorVerticalVelocityNoiseStandardDeviation * noiseScale
                val velocityVariance = velocitySigma * velocitySigma
                if (!(velocityVariance > 0.0 && velocityVariance.isFinite())) {
                    recoverFromFilterFault(filter)
                    return
                }
                feedBack(filter.updateVerticalVelocity(-vd, velocityVariance))
            }
        } catch (_: IllegalStateException) {
            // same policy as the zero updates: start the covariance again, keep the nominal state
            recoverFromFilterFault(filter)
            return
        }
        computeAcceleration()
    }

    /**
     * Suspends the floor constraint. The velocity that decides when it resumes starts at the one
     * that was being watched.
     */
    private fun suspendFloorConstraint() {
        floorSettleVd = floorFilteredVd
        floorQuietSeconds = 0.0
        floorPlaneOffset = 0.0
        floorConstraintState = FloorConstraintState.SUSPENDED
    }

    /**
     * Reduces [floorPlaneOffset] to what is left of it in `reference − dd`, without changing its
     * sign, as the updates move the height to the reference.
     */
    private fun limitFloorPlaneOffset() {
        val remaining = floorReferenceDown - dd
        floorPlaneOffset = if (floorPlaneOffset >= 0.0) {
            min(floorPlaneOffset, max(remaining, 0.0))
        } else {
            max(floorPlaneOffset, min(remaining, 0.0))
        }
    }

    /**
     * Starts both checkpoints of the floor constraint at the current vertical state, with the
     * height it has once [floorPlaneOffset] is removed.
     *
     * @param filter filter that holds the covariance.
     */
    private fun restartFloorCheckpoints(filter: PoseErrorStateKalmanFilter) {
        floorBounceVd = vd
        for (i in 0 until FLOOR_CHECKPOINTS) {
            restartFloorCheckpoint(filter, i, vd, dd + floorPlaneOffset)
        }
    }

    /**
     * Starts a checkpoint of the floor constraint.
     *
     * @param filter filter that holds the covariance.
     * @param index checkpoint.
     * @param velocity down velocity at the checkpoint in m/s.
     * @param displacement down displacement at the checkpoint in meters.
     */
    private fun restartFloorCheckpoint(
        filter: PoseErrorStateKalmanFilter,
        index: Int,
        velocity: Double,
        displacement: Double
    ) {
        val v = PoseErrorStateKalmanFilter.VELOCITY_INDEX + 2
        val d = PoseErrorStateKalmanFilter.POSITION_INDEX + 2
        floorInertialVelocity[index] = velocity
        floorInertialDisplacement[index] = displacement
        floorCheckpointMeanAd[index] = floorMeanAd[1]
        floorCheckpointAge[index] = 0.0
        floorCheckpointCovariance[index * COMPONENTS] = filter.getCovarianceAt(v, v)
        floorCheckpointCovariance[index * COMPONENTS + 1] = filter.getCovarianceAt(d, d)
        floorCheckpointCovariance[index * COMPONENTS + 2] = filter.getCovarianceAt(v, d)
    }

    /**
     * Advances the checkpoints by one sample with the same trapezoidal integration of the
     * acceleration as the nominal state, less the mean acceleration known at the checkpoint.
     *
     * While the constraint is active, when the newer checkpoint is one window old the older one
     * starts again and they swap, so the one in use is always between one and two windows old (once
     * the constraint has run for a window): old enough to precede a climb detected within a window,
     * and recent enough for the accelerometer bias not to look like a climb. The new checkpoint
     * starts at the reference height with the velocity of the bounce only ([floorBounceVd]), which
     * is the vertical state of a device on one floor whatever the fixes and the ranges did to the
     * nominal one. While suspended the checkpoints do not start again.
     *
     * @param filter filter that holds the covariance.
     * @param dt interval since the previous sample in seconds.
     * @param window window in seconds.
     */
    private fun advanceFloorCheckpoints(
        filter: PoseErrorStateKalmanFilter,
        dt: Double,
        window: Double
    ) {
        val meanAcceleration = 0.5 * (previousAd + ad)
        for (i in 0 until FLOOR_CHECKPOINTS) {
            val increment = dt * (meanAcceleration - floorCheckpointMeanAd[i])
            floorInertialDisplacement[i] += dt * (floorInertialVelocity[i] + 0.5 * increment)
            floorInertialVelocity[i] += increment
            floorCheckpointAge[i] += dt
        }
        if (floorConstraintState != FloorConstraintState.ACTIVE) {
            return
        }

        floorBounceVd = (floorBounceVd + dt * (meanAcceleration - floorMeanAd[1])) *
                exp(-dt / (FLOOR_BOUNCE_WINDOWS * window))
        val alpha = 1.0 - exp(-dt / (FLOOR_MEAN_WINDOWS * window))
        floorMeanAd[0] += alpha * (meanAcceleration - floorMeanAd[0])
        floorMeanAd[1] += alpha * (floorMeanAd[0] - floorMeanAd[1])

        val newest = FLOOR_CHECKPOINTS - 1 - floorOldest
        if (floorCheckpointAge[newest] >= window) {
            restartFloorCheckpoint(filter, floorOldest, floorBounceVd, floorReferenceDown)
            floorOldest = newest
        }
    }

    /**
     * Replaces the height and the down velocity by those of the inertial integration since the
     * older checkpoint. It is done twice per floor change:
     *
     * - when the constraint is suspended, because the device was already changing floor and what the
     *   constraint removed was true motion;
     * - when it resumes, if the change was short ([FLOOR_MAX_CHANGE_WINDOWS]), because the height of
     *   a Wi-Fi fix or range has an error of meters and the integration over a flight of stairs one
     *   of decimeters.
     *
     * Their covariance is replaced by that of the integration
     * ([PoseErrorStateKalmanFilter.reinitialiseVertical]). From the values at the checkpoint, with
     * the variance `σ_b²` of the accelerometer bias, the noise density `S_a` and the age `t`:
     *
     * ```
     * P_vv(t) = P_vv + σ_b² t² + S_a t
     * P_vp(t) = P_vp + P_vv t + σ_b² t³/2 + S_a t²/2
     * P_pp(t) = P_pp + 2 P_vp t + P_vv t² + σ_b² t⁴/4 + S_a t³/3
     * ```
     *
     * The vertical part of the fixes and ranges received since the checkpoint is discarded.
     *
     * @param drift filter and settings.
     */
    private fun restoreInertialHeight(drift: DriftFilter) {
        val filter = drift.filter
        val t = floorCheckpointAge[floorOldest]
        val first = floorOldest * COMPONENTS
        val vv = floorCheckpointCovariance[first]
        val pp = floorCheckpointCovariance[first + 1]
        val vp = floorCheckpointCovariance[first + 2]
        val bias = PoseErrorStateKalmanFilter.ACCELEROMETER_BIAS_INDEX + 2
        val biasVariance = filter.getCovarianceAt(bias, bias)
        val psd = drift.settings.accelerometerNoisePsd
        val velocityVariance = vv + biasVariance * t * t + psd * t
        val positionVariance = pp + 2.0 * vp * t + vv * t * t +
                biasVariance * t * t * t * t / 4.0 + psd * t * t * t / 3.0
        val covariance = vp + vv * t + biasVariance * t * t * t / 2.0 + psd * t * t / 2.0
        if (covariance * covariance <= velocityVariance * positionVariance) {
            filter.reinitialiseVertical(velocityVariance, positionVariance, covariance)
        } else {
            // not a covariance (also when it is not finite): same policy as the updates
            recoverFromFilterFault(filter)
        }

        moveVertically(
            floorInertialVelocity[floorOldest] - vd, floorInertialDisplacement[floorOldest] - dd
        )
        // the climb has already entered the mean: go back to the one before it
        floorMeanAd.fill(floorCheckpointMeanAd[floorOldest])
        restartFloorCheckpoints(filter)
    }

    /**
     * The device is on one floor again, so its mean vertical velocity is zero: the mean over the
     * last half of the quiet period is the drift of the suspension. A vertical velocity update
     * with that innovation removes it and, through the correlation that propagation has built, the
     * part of the height that comes from it. The mean is used and not the filtered velocity
     * ([floorSettleVd]), which still contains the end of the climb: its lag would be multiplied
     * by the duration of the climb.
     *
     * @param drift filter and settings.
     */
    private fun removeSettledVelocity(drift: DriftFilter) {
        val sigma = drift.settings.floorVerticalVelocityNoiseStandardDeviation
        val variance = sigma * sigma
        val mean = if (floorQuietDisplacementSeconds > 0.0) {
            floorQuietDisplacement / floorQuietDisplacementSeconds
        } else {
            floorSettleVd
        }
        if (!(variance > 0.0 && variance.isFinite()) || !mean.isFinite()) {
            return
        }
        try {
            feedBack(drift.filter.updateVerticalVelocity(-mean, variance))
        } catch (_: IllegalStateException) {
            recoverFromFilterFault(drift.filter)
        }
    }

    /**
     * Corrects the height while the constraint is active: the caller knows it, or the height of
     * [mapAlignment] has changed. The device has not moved, so what is measured from the old
     * height moves with it: the checkpoints of the detector and the marks of a distance.
     *
     * @param drift filter and settings.
     * @param reference new reference, as a down displacement in the start frame in meters.
     */
    private fun correctFloorHeight(drift: DriftFilter, reference: Double) {
        val shift = reference - floorReferenceDown
        val previous = dd
        floorReferenceDown = reference
        moveToFloorReference(drift)
        for (i in 0 until FLOOR_CHECKPOINTS) {
            floorInertialDisplacement[i] += shift
        }
        if (segmentStarted) {
            val correction = dd - previous
            segmentStart[2] += correction
            segmentEnd[2] += correction
            chordStart[2] += correction
        }
    }

    /**
     * Moves the height to the reference the caller gave. The height is replaced, as with a
     * position fix that re-initialises the position, and its variance becomes that of the
     * reference. Pulling it with updates instead would let the detector take the difference as a
     * new floor change and discard the reference.
     *
     * @param drift filter and settings.
     */
    private fun moveToFloorReference(drift: DriftFilter) {
        val variance = drift.settings.floorHeightNoiseStandardDeviation *
                drift.settings.floorHeightNoiseStandardDeviation
        val difference = floorReferenceDown - dd
        floorPlaneOffset = 0.0
        if (!(variance > 0.0 && variance.isFinite()) || !difference.isFinite()) {
            return
        }
        val v = PoseErrorStateKalmanFilter.VELOCITY_INDEX + 2
        drift.filter.reinitialiseVertical(drift.filter.getCovarianceAt(v, v), variance, 0.0)
        moveVertically(0.0, difference)
    }

    /**
     * Adds a correction to the down velocity and the down displacement, and to what is kept
     * relative to them: the history of states and the position held by the zero updates.
     *
     * @param velocity change of the down velocity in m/s.
     * @param displacement change of the down displacement in meters.
     */
    private fun moveVertically(velocity: Double, displacement: Double) {
        vd += velocity
        dd += displacement
        if (positionHeld) {
            heldDisplacement[2] += displacement
        }
        externalPipeline?.shiftHistory(0.0, 0.0, displacement, 0.0, 0.0, velocity)
    }

    /**
     * Returns the floor constraint to its initial state: no reference (an explicit one given with
     * [setFloorReferenceHeight] is applied again at the next sample), no pending floor change,
     * counters at zero.
     */
    private fun resetFloorConstraint() {
        floorConstraintState = FloorConstraintState.INACTIVE
        floorUpdateCount = 0
        rejectedFloorUpdateCount = 0
        suspendedSeconds = 0.0
        floorReferenceDown = 0.0
        floorPlaneOffset = 0.0
        floorFilteredVd = 0.0
        floorSettleVd = 0.0
        floorMeanAd.fill(0.0)
        floorQuietSeconds = 0.0
        floorCallerHeight = Double.NaN
        floorQuietDisplacement = 0.0
        floorQuietDisplacementSeconds = 0.0
        synchronized(floorLock) {
            floorChangePending = false
            floorExplicitDirty = !floorExplicitHeight.isNaN()
        }
    }

    /**
     * Feeds one sample to the stationarity detector and stores its verdict into [isStationary]
     * and [stationarityConfidence]. The measurements are given as they are (the detector
     * subtracts the bias they report) or, when there is a [measurementCorrector], corrected by it:
     * the estimated biases are not removed, so that a bias
     * correction does not look like motion inside the detector window.
     *
     * A sample without a gyroscope measurement is not fed to the detector. The previous verdict
     * is kept for it, so that one sample the collector delivers without gyroscope does not cost
     * the window and the dwell of a rest already detected, but only while the last sample the
     * detector saw is not older than its window: after that the detector is restarted and the
     * sample is not stationary.
     *
     * @param detector stationarity detector.
     * @param accelerometerMeasurement accelerometer measurement of the sample.
     * @param gyroscopeMeasurement gyroscope measurement of the sample, or `null` when there is
     * none.
     * @param timestamp time of the sample in nanoseconds.
     */
    private fun detectStationarity(
        detector: StationarityDetector,
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement?,
        timestamp: Long
    ) {
        if (gyroscopeMeasurement == null) {
            val recent = hasDetectorSample &&
                    timestamp - lastDetectorTimestamp <= detector.settings.windowNanoseconds
            if (!recent) {
                detector.reset()
                hasDetectorSample = false
                isStationary = false
                stationarityConfidence = 0.0
            }
            return
        }
        hasDetectorSample = true
        lastDetectorTimestamp = timestamp

        // the corrector readSample used for this sample, so that the specific force and the
        // angular speed given to the detector are compensated in the same way
        val corrector = sampleCorrector
        stationarityConfidence = if (corrector != null) {
            // specificForce is the corrected force of this same sample (see readSample)
            gyroscopeMeasurement.toNed(nedGyroscope)
            corrector.correct(nedGyroscope, specificForce, angularSpeed)
            detector.process(
                specificForce.valueX,
                specificForce.valueY,
                specificForce.valueZ,
                angularSpeed.valueX,
                angularSpeed.valueY,
                angularSpeed.valueZ,
                timestamp
            )
        } else {
            detector.process(accelerometerMeasurement, gyroscopeMeasurement, timestamp)
        }
        isStationary = detector.isStationary
    }

    /**
     * Feeds the estimated errors of a filter update back into the nominal state (closed loop):
     * `q_c ← q(−δψ) ⊗ q_c`, `v ← v − δv`, `d ← d − δp`, `b_a ← b_a + δb_a`, `b_g ← b_g + δb_g`
     * (error = estimate − truth, Groves' convention).
     *
     * When the update is the one of a position fix that corrected the heading, the part of the
     * correction of the horizontal velocity that the heading explains is applied as a rotation
     * ([turnExplained]) and the horizontal errors of the covariance are rotated (tilt and
     * position by `−δψ_d`, velocity by the angle it was turned,
     * [PoseErrorStateKalmanFilter.rotateHorizontalErrors]); see "Distance in progress" in the
     * class documentation. Every other update is fed back linearly, as before.
     *
     * @param errors the 15 estimated errors `[δψ, δv, δp, δb_a, δb_g]` returned by the filter.
     */
    private fun feedBack(errors: DoubleArray) {
        val attitude = PoseErrorStateKalmanFilter.ATTITUDE_INDEX
        rotateAttitudeCorrection(-errors[attitude], -errors[attitude + 1], -errors[attitude + 2])

        val velocity = PoseErrorStateKalmanFilter.VELOCITY_INDEX
        val position = PoseErrorStateKalmanFilter.POSITION_INDEX
        val yaw = errors[PoseErrorStateKalmanFilter.HEADING_INDEX]
        val aiding = headingAiding
        val previousVn = vn
        val previousVe = ve
        val previousDn = dn
        val previousDe = de
        headingFeedBack = positionFixFeedBack && aiding != null && yaw != 0.0
        feedBackPreviousDn = dn
        feedBackPreviousDe = de
        feedBackYaw = yaw
        vn -= errors[velocity]
        ve -= errors[velocity + 1]
        dn -= errors[position]
        de -= errors[position + 1]
        if (headingFeedBack) {
            // the part of the correction across the velocity that the heading correction
            // explains turns it, and must not lengthen it
            turnExplained(previousVn, previousVe, vn, ve, yaw)
            vn = turnedNorth
            ve = turnedEast
            // the errors are vectors that turned with their states: the tilt by the whole
            // correction and the velocity by the angle it was turned. The position keeps its
            // linear correction, which is the turn about the pivot to first order, so its errors
            // turn by the whole correction too: taking only the angle its correction has across
            // the lever arm (which the translation of the alignment also moves) left 0.3 mm and
            // 4.5 mm (largest 1.2 cm) of change with exact sensors and fixes of 0.5 and 2 m
            driftFilter?.filter?.rotateHorizontalErrors(-yaw, turnedAngle, -yaw)
        }
        vd -= errors[velocity + 2]
        dd -= errors[position + 2]

        // the stored states carry the same error: keep the history consistent with the correction
        externalPipeline?.shiftHistory(
            dn - previousDn, de - previousDe, -errors[position + 2],
            vn - previousVn, ve - previousVe, -errors[velocity + 2]
        )

        val accelerometer = PoseErrorStateKalmanFilter.ACCELEROMETER_BIAS_INDEX
        val gyroscope = PoseErrorStateKalmanFilter.GYROSCOPE_BIAS_INDEX
        for (i in 0 until COMPONENTS) {
            accelerometerBias[i] += errors[accelerometer + i]
            gyroscopeBias[i] += errors[gyroscope + i]
        }
        driftFilter?.let { feedBackDistance(it.filter) }
    }

    /**
     * Applies a linear correction of a horizontal vector so that the part of it that a heading
     * correction explains is a rotation. A heading error `ε` turns the vector `x` by `−ε` when it
     * is corrected, which to first order is the change `−ε ẑ × x`, across `x`. The linear
     * correction `d = xLinear − x` has the component `d⊥` across `x`; the angle
     * `θ = sign · min(|ε|, |d⊥| / ‖x‖)` (zero when `d⊥` and `−ε` have opposite signs) is the part of
     * it the heading explains, and the result is
     *
     * ```
     * R(θ) x + d − θ ẑ × x
     * ```
     *
     * which equals `xLinear` to first order and keeps the length of `x` when the whole
     * correction is the turn. The result is left in [turnedNorth] and [turnedEast].
     *
     * @param north north component of the vector before the correction.
     * @param east east component of the vector before the correction.
     * @param linearNorth north component after the linear correction.
     * @param linearEast east component after the linear correction.
     * @param yaw heading error `ε` fed back with the correction, in radians.
     */
    private fun turnExplained(
        north: Double,
        east: Double,
        linearNorth: Double,
        linearEast: Double,
        yaw: Double
    ) {
        turnedNorth = linearNorth
        turnedEast = linearEast
        turnedAngle = 0.0
        val squaredLength = north * north + east * east
        if (squaredLength <= 0.0) {
            return
        }
        // d · (ẑ × x) / ‖x‖²: the angle of the linear correction across the vector
        val observed = ((linearNorth - north) * -east + (linearEast - east) * north) / squaredLength
        val predicted = -yaw
        if (observed * predicted <= 0.0) {
            return
        }
        val angle = if (abs(observed) < abs(predicted)) observed else predicted
        turnedAngle = angle
        val s = sin(angle)
        val c = cos(angle)
        turnedNorth = c * north - s * east + (linearNorth - north) + angle * east
        turnedEast = s * north + c * east + (linearEast - east) - angle * north
    }

    /**
     * Root sum square of the standard deviations of a 3-element block of the error state.
     *
     * @param offset index of the first state of the block.
     * @return `sqrt(P[o,o] + P[o+1,o+1] + P[o+2,o+2])`, or `NaN` when there is no filter.
     */
    private fun blockStandardDeviation(offset: Int): Double {
        val filter = driftFilter?.filter ?: return Double.NaN
        var sum = 0.0
        for (i in offset until offset + COMPONENTS) {
            sum += filter.getCovarianceAt(i, i).coerceAtLeast(0.0)
        }
        return sqrt(sum)
    }

    /**
     * Stores the standard deviations of a 3-element block of the error state.
     *
     * @param offset index of the first state of the block.
     * @param result array of length 3 where the standard deviations will be stored.
     * @return `true` if the values were stored, `false` when there is no filter.
     * @throws IllegalArgumentException if the provided array does not have length 3.
     */
    private fun getBlockStandardDeviations(offset: Int, result: DoubleArray): Boolean {
        require(result.size == COMPONENTS) { "result must have length 3" }

        val filter = driftFilter?.filter ?: return false
        for (i in 0 until COMPONENTS) {
            // rounding can leave a tiny negative variance on a state that is known exactly
            result[i] = sqrt(filter.getCovarianceAt(offset + i, offset + i).coerceAtLeast(0.0))
        }
        return true
    }

    /**
     * Stores the state of the current sample in the history of the external measurements.
     *
     * @param pipeline pipeline that owns the history of states.
     * @param timestamp time of the current sample, in nanoseconds.
     */
    private fun recordExternal(pipeline: ExternalMeasurementPipeline, timestamp: Long) {
        pipeline.record(
            timestamp, dn, de, dd, vn, ve, vd,
            nedAttitude.a, nedAttitude.b, nedAttitude.c, nedAttitude.d
        )
    }

    /**
     * Records the state of the sample and processes the pending external measurements.
     *
     * @param pipeline pipeline that owns the history of states and the pending measurements.
     * @param timestamp time of the current sample, in nanoseconds.
     */
    private fun recordAndProcessExternal(pipeline: ExternalMeasurementPipeline, timestamp: Long) {
        recordExternal(pipeline, timestamp)
        processPendingMeasurements(timestamp)
    }

    /**
     * Starts the heading aiding of a run at its first sample: the timeout of the aiding counts
     * from it and, with [HeadingAidingSettings.alignmentKnown], the uncertainty of the alignment
     * given by the caller is added to the covariance of the filter, with no lever arm because
     * the device is at the origin of the start frame.
     *
     * @param aiding heading aiding of this processor.
     * @param timestamp time of the first sample, in nanoseconds.
     */
    private fun startHeadingAiding(aiding: HeadingAiding, timestamp: Long) {
        lastAcceptedFixNs = timestamp
        val settings = aiding.settings
        if (settings.alignmentKnown) {
            aiding.setAlignmentUncertainty(
                settings.knownYawStandardDeviationRad,
                settings.knownPositionStandardDeviationMeters,
                0.0,
                0.0
            )
            driftFilter?.filter?.let { addAlignmentUncertainty(aiding, it) }
        }
    }

    /**
     * Adds to the covariance of the filter the uncertainty the alignment had when it was written
     * (or given, with [HeadingAidingSettings.alignmentKnown]), with the lever arm from its pivot
     * to the current position. It is called when the alignment is written and again after a
     * filter fault: [PoseErrorStateKalmanFilter.reset] starts the covariance again with the
     * initial attitude standard deviation, which says nothing about the yaw of the alignment, so
     * without this the reported [mapYawStandardDeviation] would be over-confident and the later
     * fixes would hardly correct the heading. After a fault the values of the alignment time are
     * used again: what the fixes had learnt since then is lost with the covariance, which is the
     * conservative choice.
     *
     * The position clones of an open distance segment receive the same uncertainty
     * ([cloneAlignmentSensitivity]): they are points of the same start frame.
     *
     * @param aiding heading aiding of this processor.
     * @param filter filter whose covariance is changed.
     */
    private fun addAlignmentUncertainty(aiding: HeadingAiding, filter: PoseErrorStateKalmanFilter) {
        filter.addAlignmentUncertainty(
            aiding.yawStandardDeviation,
            dn - aiding.pivotNorth,
            de - aiding.pivotEast,
            vn,
            ve,
            aiding.translationStandardDeviation,
            cloneAlignmentSensitivity(aiding)
        )
    }

    /**
     * Sensitivity of the position clones of an open segment to the yaw error of the alignment,
     * `ẑ × (a − pivot)` for a clone at `a`: the marks are points of the same start frame as the
     * current position, so the error of the alignment moves them in the same way.
     *
     * @param aiding heading aiding of this processor.
     * @return the sensitivity of every augmented column, or `null` without an open segment.
     */
    private fun cloneAlignmentSensitivity(aiding: HeadingAiding): DoubleArray? {
        val augmentation = distanceAugmentation ?: return null
        if (!segmentStarted || !augmentation.valid) {
            return null
        }
        cloneSensitivity.fill(0.0)
        setCloneSensitivity(augmentation, FilterAugmentation.START, segmentStart, aiding)
        setCloneSensitivity(augmentation, FilterAugmentation.END, segmentEnd, aiding)
        setCloneSensitivity(augmentation, FilterAugmentation.ROLLING, chordStart, aiding)
        return cloneSensitivity
    }

    /**
     * Writes the sensitivity of one active clone into [cloneSensitivity].
     *
     * @param augmentation augmentation that owns the slot.
     * @param slot slot of the clone.
     * @param estimate 3-element estimate of the clone.
     * @param aiding heading aiding of this processor.
     */
    private fun setCloneSensitivity(
        augmentation: FilterAugmentation,
        slot: Int,
        estimate: DoubleArray,
        aiding: HeadingAiding
    ) {
        val column = augmentation.getColumn(slot)
        if (column >= 0 && augmentation.isActive(slot)) {
            cloneSensitivity[column] = -(estimate[1] - aiding.pivotEast)
            cloneSensitivity[column + 1] = estimate[0] - aiding.pivotNorth
        }
    }

    /**
     * Starts the covariance of the filter again after a fault, keeping the nominal state. With
     * heading aiding and an alignment in use, the uncertainty of the alignment is added back
     * (see [addAlignmentUncertainty]).
     *
     * @param filter filter that reported the fault.
     */
    private fun recoverFromFilterFault(filter: PoseErrorStateKalmanFilter) {
        filter.reset()
        filterFaultCount++
        endAllRejectionRuns()
        rangeRejectionScore = 0.0
        val aiding = headingAiding
        if (aiding != null && headingAidingState != HeadingAidingState.UNALIGNED) {
            addAlignmentUncertainty(aiding, filter)
        }
    }

    /**
     * Clears the counters and the memory of the position fix gate.
     */
    private fun resetFixGate() {
        rejectedFixCount = 0
        inflatedFixCount = 0
        rejectedRangeCount = 0
        inflatedRangeCount = 0
        ignoredRangeCount = 0
        rangeReinitialisationCount = 0
        rangeRejectionScore = 0.0
        skippedFixCount = 0
        reinitialisationCount = 0
        endAllRejectionRuns()
        fixSourceCount = 0
        appliedFixCount = 0
        appliedFixCountsOfProfiles.fill(0)
        skippedFixCountsOfProfiles.fill(0)
        rejectedFixCountsOfProfiles.fill(0)
        inflatedFixCountsOfProfiles.fill(0)
        reinitialisationCountsOfProfiles.fill(0)
    }

    /**
     * Returns the heading aiding to the state it has before the first sample: no stored fixes,
     * the initial state and, when [mapAlignment] had been estimated or re-anchored, the values the
     * caller had set in it, in the current map. Does nothing without heading aiding.
     */
    private fun resetHeadingAiding() {
        val aiding = headingAiding ?: return
        aiding.initializer.clear()
        if (aiding.alignmentReplaced) {
            mapAlignment.copyFrom(aiding.callerAlignment)
            aiding.alignmentReplaced = false
        }
        headingAidingState = if (aiding.settings.alignmentKnown) {
            HeadingAidingState.ALIGNED
        } else {
            HeadingAidingState.UNALIGNED
        }
        lastAcceptedFixNs = 0L
    }

    /**
     * Built-in updater of the heading aiding: handles the position fixes the updater of the
     * caller did not apply. While [HeadingAidingState.UNALIGNED] a fix only feeds the
     * initialisation of the alignment; afterwards it is a position update of the filter.
     *
     * @param aiding heading aiding of this processor.
     * @param innovation innovation of the pipeline in NED: the fix minus the position at its
     * time.
     * @param measurement measurement being processed.
     * @param state state the processor had at the time of the measurement.
     * @return `true` if the nominal state was corrected; `false` for a range, while not aligned
     * or when the update was not applied.
     */
    private fun applyHeadingAiding(
        aiding: HeadingAiding,
        innovation: DoubleArray,
        measurement: ExternalMeasurement,
        state: ExternalHistoricState
    ): Boolean {
        val filter = driftFilter?.filter ?: return false
        if (measurement is RangeMeasurement) {
            return updateRangeWithRange(aiding, filter, measurement, innovation)
        }
        val fix = measurement as? PositionFixMeasurement ?: return false
        if (headingAidingState == HeadingAidingState.UNALIGNED) {
            initializeAlignment(aiding, filter, fix, state)
            return false
        }
        if (driftFilter?.settings?.rangeUpdateMode == RangeUpdateMode.RANGES) {
            // the alignment above used the fix, but the update of the filter uses ranges only
            return false
        }
        return updatePositionWithFix(aiding, filter, fix, innovation)
    }

    /**
     * Applies a range to a located point as a scalar update of the filter and feeds its
     * corrections back, with the heading gain only while [HeadingAidingState.ALIGNED]. The
     * position held for the zero position-displacement update is moved like in
     * [updatePositionWithFix].
     *
     * The range is ignored ([ignoredRangeCount]) while [HeadingAidingState.UNALIGNED], with
     * [RangeUpdateMode.FIXES], when the predicted distance is below
     * [PoseFilterSettings.minRangeDistanceMeters] or when its innovation or variance is not
     * usable. Otherwise `R` (given by the pipeline, `σ² + uᵀ Σ_ap u`) is multiplied by
     * [PoseFilterSettings.rangeNoiseInflation], and by
     * [PoseFilterSettings.positiveRangeInnovationInflation] when the innovation, without the
     * estimated offset of the access point, is positive (measured longer than predicted). The statistic `d² = δz² / S` is compared with the
     * chi-squared quantile of [PoseFilterSettings.rangeGateConfidence] for one degree of freedom:
     * a failure is dropped ([rejectedRangeCount]) or applied with `R` multiplied by
     * `d² / k²` ([inflatedRangeCount]) according to [PoseFilterSettings.rangeGateAction].
     * A covariance that is no longer positive definite is handled as in [applyZeroUpdates].
     *
     * @param aiding heading aiding of this processor.
     * @param filter filter to update.
     * @param range range measurement.
     * @param innovation innovation of the pipeline in NED, its first element is `δz`.
     * @return `true` if the update was applied, `false` if the range was dropped.
     */
    private fun updateRangeWithRange(
        aiding: HeadingAiding,
        filter: PoseErrorStateKalmanFilter,
        range: RangeMeasurement,
        innovation: DoubleArray
    ): Boolean {
        val settings = driftFilter?.settings ?: return false
        val pipeline = externalPipeline ?: return false
        if (headingAidingState == HeadingAidingState.UNALIGNED ||
            settings.rangeUpdateMode == RangeUpdateMode.FIXES
        ) {
            ignoredRangeCount++
            return false
        }

        val delta = innovation[0]
        var variance = pipeline.rangeVariance
        if (!(pipeline.rangeDistance >= settings.minRangeDistanceMeters) ||
            !delta.isFinite() || !(variance.isFinite() && variance > 0.0)
        ) {
            ignoredRangeCount++
            return false
        }
        val profile = range.profile
        // the offset state is keyed by the located point and the profile; a profile that does not estimate offsets
        // uses none (the rejection score below still counts the located point)
        val offsetSource = if (settings.rangeOffsetModelOf(profile) == RangeOffsetModel.NONE) {
            RangeOffsetStates.NO_SOURCE
        } else {
            range.sourceId
        }
        variance *= settings.rangeNoiseInflationOf(profile)
        // the sign that matters is the one of the innovation the filter applies, without the
        // estimated offset of the access point
        if (delta - filter.rangeOffsetOf(offsetSource, profile) > 0.0) {
            variance *= settings.positiveRangeInnovationInflationOf(profile)
        }

        val unit = pipeline.rangeUnitNed
        val gateThreshold = aiding.gateThresholdRangeOf(profile)
        try {
            val nis = filter.rangeInnovationStatistic(delta, unit, variance, offsetSource, profile)
            var inflated = false
            // a NaN statistic fails this comparison: it is a rejection
            if (!(nis <= gateThreshold)) {
                if (settings.rangeGateAction != PositionFixGateAction.INFLATE || nis.isNaN()) {
                    rejectedRangeCount++
                    // a profile can keep its rejections out of the score (heavy-tailed ranges)
                    if (settings.rangeCountsForReinitialisationOf(profile)) {
                        recordRejectedRange(
                            filter,
                            range.sourceId,
                            delta - filter.rangeOffsetOf(offsetSource, profile),
                            settings.rangeReinitialisationCount
                        )
                    }
                    return false
                }
                variance *= nis / gateThreshold
                inflated = true
            }

            val errors = filter.updateRange(
                delta,
                unit,
                variance,
                headingAidingState == HeadingAidingState.ALIGNED,
                offsetSource,
                profile
            )
            if (inflated) {
                inflatedRangeCount++
            }
            if (settings.rangeCountsForReinitialisationOf(profile)) {
                rangeRejectionScore = max(0.0, rangeRejectionScore - ACCEPTED_RANGE_SCORE)
            }
            feedBack(errors)
            if (positionHeld) {
                val position = PoseErrorStateKalmanFilter.POSITION_INDEX
                for (i in 0 until COMPONENTS) {
                    heldDisplacement[i] -= errors[position + i]
                }
            }
        } catch (_: IllegalStateException) {
            recoverFromFilterFault(filter)
            return false
        }

        computeAcceleration()
        previousAn = an
        previousAe = ae
        previousAd = ad

        acceptFix(range.timestampNs)
        return true
    }

    /**
     * Records a range dropped by the gate and, when the run of dropped ranges shows that it is the
     * state that is wrong, makes the covariance large again so that the next ranges correct it
     * ([PoseErrorStateKalmanFilter.reinitialiseHorizontalCovariance]).
     *
     * The run must reach a score of [limit] ([rangeRejectionScore]) with ranges of at least two
     * access points: a single obstructed or badly located access point never triggers it. An access
     * point is a `sourceId` (a located point), not an offset state: ranges of two profiles of the same
     * `sourceId` (for example RTT and power) are one access point, however many offset slots it uses. The
     * standard deviation of the position is the root mean square of the dropped innovations; those
     * of the velocity and the tilt are [REINITIALISED_VELOCITY_STANDARD_DEVIATION] and
     * [REINITIALISED_TILT_STANDARD_DEVIATION]. The nominal state does not change.
     *
     * @param filter filter to re-initialise.
     * @param sourceId access point of the range.
     * @param innovation innovation of the range without the estimated offset, in m.
     * @param limit [PoseFilterSettings.rangeReinitialisationCount]; 0 disables it.
     */
    private fun recordRejectedRange(
        filter: PoseErrorStateKalmanFilter,
        sourceId: Int,
        innovation: Double,
        limit: Int
    ) {
        if (rangeRejectionScore <= 0.0) {
            rejectedRunCount = 0
            rejectedRunSumSquares = 0.0
            rejectedRunSourceId = sourceId
            rejectedRunHasSeveralSources = false
        }
        rangeRejectionScore += 1.0
        rejectedRunCount++
        rejectedRunSumSquares += innovation * innovation
        if (sourceId != rejectedRunSourceId) {
            rejectedRunHasSeveralSources = true
        }
        if (limit <= 0 || rangeRejectionScore < limit || !rejectedRunHasSeveralSources) {
            return
        }
        val positionStandardDeviation = sqrt(rejectedRunSumSquares / rejectedRunCount)
        filter.reinitialiseHorizontalCovariance(
            positionStandardDeviation,
            REINITIALISED_VELOCITY_STANDARD_DEVIATION,
            REINITIALISED_TILT_STANDARD_DEVIATION
        )
        rangeRejectionScore = 0.0
        rangeReinitialisationCount++
        pendingReinitialisation = RANGE_REINITIALISATION
        pendingReinitialisationSourceId = sourceId
        pendingReinitialisationDeviation = positionStandardDeviation
    }

    /**
     * PSD of the acceleration error of the attitude source for the next propagation, see
     * [PoseFilterSettings.rangeAccelerationNoisePsd]: only while ranges are applied and the device
     * is not stationary (at rest there is no acceleration for the attitude filter to take as tilt).
     *
     * @return the PSD, in m²/s³.
     */
    private fun additionalAccelerationNoisePsd(): Double {
        val settings = driftFilter?.settings ?: return 0.0
        return if (settings.rangeUpdateMode == RangeUpdateMode.FIXES || isStationary ||
            headingAidingState == HeadingAidingState.UNALIGNED
        ) {
            0.0
        } else {
            settings.rangeAccelerationNoisePsd
        }
    }

    /**
     * Records that a position fix was applied (or that the alignment was written from it): the
     * aiding is [HeadingAidingState.ALIGNED] and its timeout counts from the time of the fix. A
     * fix older than the last one, delivered late, does not move that time backwards.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     */
    private fun acceptFix(timestampNs: Long) {
        headingAidingState = HeadingAidingState.ALIGNED
        if (timestampNs > lastAcceptedFixNs) {
            lastAcceptedFixNs = timestampNs
        }
    }

    /**
     * Converts a global position fix into a fix of the map, creating the geo-reference of the map
     * from it when there is none and the settings ask for it (see [enqueue]). The frame is only
     * replaced when the converted fix is valid and while [headingAidingState] is
     * [HeadingAidingState.UNALIGNED]: once aligned (by fixes in map coordinates, or from the start
     * with [HeadingAidingSettings.alignmentKnown]) the alignment refers to the map in use, so the
     * fix is refused instead.
     *
     * @param fix valid fix in global coordinates.
     * @param result receives the map fix; not valid when the fix cannot be converted.
     * @return the frame [result] is expressed in, or `null` when there is no geo-reference and
     * none can be created.
     */
    private fun resolveGlobalFix(
        fix: GlobalPositionFixMeasurement,
        result: PositionFixMeasurement
    ): MapFrame? {
        val current = mapFrame
        if (current.geoReference != null) {
            geoReferenceSupport.toMapFix(fix, geoReferenceSupport.converter(current), result)
            return current
        }
        if (externalSettings?.createGeoReferenceFromFirstFix != true) {
            return null
        }
        if (headingAidingState != HeadingAidingState.UNALIGNED) {
            // the alignment in use refers to the map without geo-reference: replacing that map
            // would leave the state aligned with a map that no longer exists
            return null
        }
        val created = geoReferenceSupport.createMapFrame(fix)
        if (created == null) {
            result.set(
                fix.timestampNs, fix.sourceId, Double.NaN, Double.NaN, Double.NaN, fix.covariance
            )
            return current
        }
        geoReferenceSupport.toMapFix(fix, geoReferenceSupport.converter(created), result)
        if (result.isValid()) {
            mapFrame = created
            // fixes stored so far were in the coordinates of the replaced frame
            headingAiding?.initializer?.clear()
            onMapFrameCreated?.invoke(created)
        }
        return created
    }

    /**
     * Uses a position fix received while [HeadingAidingState.UNALIGNED] to find the alignment.
     *
     * With [HeadingAidingSettings.useMagneticHeading] and a geo-referenced [mapFrame] the yaw is
     * that of the true north and the translation puts the position at the time of the fix on
     * the fix. Otherwise the fix is stored and the rigid fit over the stored points is accepted
     * when the walked distance and the predicted yaw standard deviation pass the thresholds of
     * the settings. When an alignment results it is written into [mapAlignment], its
     * uncertainty is added to the covariance with the lever arm from its pivot (the position at
     * the fix, or the centroid of the fit) to the current position, and the state becomes
     * [HeadingAidingState.ALIGNED]. The nominal state is not changed.
     *
     * @param aiding heading aiding of this processor.
     * @param filter filter that receives the uncertainty of the alignment.
     * @param fix position fix in the map frame.
     * @param state state the processor had at the time of the fix.
     */
    private fun initializeAlignment(
        aiding: HeadingAiding,
        filter: PoseErrorStateKalmanFilter,
        fix: PositionFixMeasurement,
        state: ExternalHistoricState
    ) {
        val settings = aiding.settings
        val north = state.position[0]
        val east = state.position[1]
        // one variance per fix: the fit takes the horizontal error as isotropic
        val variance = 0.5 * (fix.covariance.getElementAt(0, 0) + fix.covariance.getElementAt(1, 1))
        val weight = 1.0 / variance
        if (!(weight.isFinite() && weight > 0.0 && north.isFinite() && east.isFinite())) {
            return
        }

        val alignment = mapAlignment
        val geoReference = mapFrame.geoReference
        val yawStandardDeviation: Double
        val translationStandardDeviation: Double
        val pivotNorth: Double
        val pivotEast: Double
        if (settings.useMagneticHeading && geoReference != null) {
            aiding.callerAlignment.copyFrom(alignment)
            alignment.yawRad = geoReference.trueNorthYawRad
            // a = fix − R p̂, with R the rotation of the alignment that now has the yaw
            mapFrame.localNedToMapVector(north, east, 0.0, alignment, aiding.mapPoint)
            alignment.x = fix.x - aiding.mapPoint[0]
            alignment.y = fix.y - aiding.mapPoint[1]
            yawStandardDeviation = settings.magneticHeadingStandardDeviationRad
            translationStandardDeviation = sqrt(variance)
            pivotNorth = north
            pivotEast = east
        } else {
            val fit = aiding.fit
            aiding.initializer.add(fix.timestampNs, fix.x, fix.y, weight, north, east)
            if (!aiding.initializer.fit(mapFrame, fit) ||
                fit.distanceMeters < settings.initDistanceMeters ||
                fit.yawStandardDeviation > settings.maxInitialYawStandardDeviationRad
            ) {
                return
            }
            aiding.callerAlignment.copyFrom(alignment)
            alignment.x = fit.x
            alignment.y = fit.y
            alignment.yawRad = fit.yawRad
            yawStandardDeviation = fit.yawStandardDeviation
            translationStandardDeviation = fit.translationStandardDeviation
            pivotNorth = fit.centroidNorth
            pivotEast = fit.centroidEast
        }
        if (!fix.is2D) {
            // h = a_h − d: the height of the start above the floor
            alignment.height = fix.height + state.position[2]
        }
        aiding.alignmentReplaced = true

        aiding.setAlignmentUncertainty(
            yawStandardDeviation,
            translationStandardDeviation,
            pivotNorth,
            pivotEast
        )
        addAlignmentUncertainty(aiding, filter)
        acceptFix(fix.timestampNs)
    }

    /**
     * Applies a position fix as a position update of the filter and feeds its corrections back,
     * with the heading gain only while [HeadingAidingState.ALIGNED]. The state is then
     * [HeadingAidingState.ALIGNED]. The position held for the zero position-displacement update
     * is moved by the same correction: the device has not moved, its estimated position has.
     * The acceleration is recomputed so that the next integration step starts from the corrected
     * attitude and biases.
     *
     * Before the update the fix goes through the gate described in the class documentation
     * ("Position fix gating"): rate limit, noise inflation, chi-squared test of the normalised
     * innovation and, after repeated failures, re-initialisation of the position from the fix.
     *
     * A covariance that is no longer positive definite is handled as in [applyZeroUpdates]: the
     * covariance is restored, the fault is counted and the nominal state and the aiding state
     * are kept.
     *
     * @param aiding heading aiding of this processor.
     * @param filter filter to update.
     * @param fix position fix in the map frame.
     * @param innovation innovation of the pipeline in NED: 2 components for a 2D fix, 3
     * otherwise.
     * @return `true` if the update was applied (or the position re-initialised), `false` if the
     * fix was dropped.
     */
    private fun updatePositionWithFix(
        aiding: HeadingAiding,
        filter: PoseErrorStateKalmanFilter,
        fix: PositionFixMeasurement,
        innovation: DoubleArray
    ): Boolean {
        val size = if (fix.is2D) HORIZONTAL_COMPONENTS else COMPONENTS
        for (i in 0 until size) {
            if (!innovation[i].isFinite()) {
                return false
            }
        }
        mapFrame.rotateCovarianceMapToNed(fix.covariance, mapAlignment, aiding.fixCovariance)
        // the rounding of the rotation must not turn a valid fix into an invalid one: a singular
        // covariance whose null direction the map yaw aligns with north or east
        CovarianceChecks.removeRotationResidue(aiding.fixCovariance, size)
        if (!CovarianceChecks.isValid(aiding.fixCovariance, size, false)) {
            // a covariance at the limit of what a fix accepts (a correlation above one by less
            // than the threshold) can leave it once rotated: the filter would reject it with an
            // exception on the thread that delivers the samples
            return false
        }

        val settings = driftFilter?.settings ?: return false
        val profile = fix.profile
        val countedProfile = countedFixProfile(profile)
        val source = fixSourceSlot(fix.sourceId)
        if (source >= 0 &&
            abs(fix.timestampNs - fixSourceTimesNs[source]) * NANOS_TO_SECONDS <
            settings.minPositionFixIntervalSecondsOf(profile)
        ) {
            // correlated with the last applied fix of its source, whichever of the two is older
            skippedFixCount++
            skippedFixCountsOfProfiles[countedProfile]++
            return false
        }

        val inflation = settings.positionFixNoiseInflationOf(profile)
        if (inflation != 1.0) {
            aiding.fixCovariance.multiplyByScalar(inflation)
        }
        // the fix moved to the current time with the displacement of the filter, which matches the
        // steps counted until now; before the gate, whose verdict depends on the step length
        pedestrian?.calibrator?.addFix(
            dn + innovation[0],
            de + innovation[1],
            0.5 * (aiding.fixCovariance.getElementAt(0, 0) +
                    aiding.fixCovariance.getElementAt(1, 1)),
            fix.timestampNs
        )

        try {
            val nis = filter.positionInnovationStatistic(innovation, size, aiding.fixCovariance)
            val threshold = aiding.gateThresholdOf(profile, fix.is2D)
            var inflated = false
            // a NaN statistic fails this comparison: it is a rejection
            if (!(nis <= threshold)) {
                if (settings.positionFixGateActionOf(profile) != PositionFixGateAction.INFLATE ||
                    nis.isNaN()
                ) {
                    val run = addRejection(fix, innovation, size)
                    val limit = settings.positionFixReinitialisationCountOf(profile)
                    if (limit > 0 && rejectionRunCounts[run] >= limit) {
                        reinitialisePositionFromFix(aiding, filter, fix, innovation, size, run)
                        return true
                    }
                    rejectedFixCount++
                    rejectedFixCountsOfProfiles[countedProfile]++
                    return false
                }
                aiding.fixCovariance.multiplyByScalar(nis / threshold)
                inflated = true
            }

            val errors = filter.updatePosition(
                innovation,
                size,
                aiding.fixCovariance,
                headingAidingState == HeadingAidingState.ALIGNED
            )
            // only an applied fix counts as inflated; it ends the runs of rejections of every
            // source: the position is tracked, so no source that disagrees may replace it
            endAllRejectionRuns()
            appliedFixCount++
            appliedFixCountsOfProfiles[countedProfile]++
            if (inflated) {
                inflatedFixCount++
                inflatedFixCountsOfProfiles[countedProfile]++
            }
            positionFixFeedBack = true
            feedBack(errors)
            positionFixFeedBack = false
            if (positionHeld) {
                val position = PoseErrorStateKalmanFilter.POSITION_INDEX
                for (i in 0 until COMPONENTS) {
                    heldDisplacement[i] -= errors[position + i]
                }
            }
        } catch (_: IllegalStateException) {
            // same policy as the zero updates: start the covariance again, keep the nominal state
            recoverFromFilterFault(filter)
            return false
        }

        computeAcceleration()
        previousAn = an
        previousAe = ae
        previousAd = ad

        markFixApplied(fix)
        return true
    }

    /**
     * Replaces the position by a position fix after repeated rejections of the gate: the nominal
     * position moves by the innovation (the fix minus the position at its time), the position
     * block of the covariance becomes the noise of the fix and the position held for the zero
     * position-displacement update moves by the same amount. Heading and tilt are not corrected.
     *
     * The velocity is kept, because a position fix does not measure it, but its variance on the
     * replaced axes grows by the square of `|δz − δz_first| / (t − t_first)`, where `δz_first`
     * and `t_first` are the innovation and the time of the first fix of the run of rejections
     * of the source of the fix. No fix of any source is applied during a run (an applied fix
     * ends every run), so the two innovations are against a position that no fix corrected in
     * between and their difference over the elapsed time is the velocity error (plus the noise
     * of two fixes): near zero when the position was off by a constant (a wrong start or a
     * source that jumped, where the velocity is right and must stay trusted), and the error of
     * the velocity when that is what carried the position away. The correlation between position
     * and velocity that the propagation builds from that variance is what lets the next fixes
     * correct the velocity. When the run has a single fix (a count of 1) or its fixes share the
     * timestamp, nothing is added.
     *
     * @param aiding heading aiding of this processor, whose scratch covariance holds the noise of
     * the fix in NED.
     * @param filter filter to re-initialise.
     * @param fix position fix in the map frame.
     * @param innovation innovation of the pipeline in NED.
     * @param size number of components of the fix (2 or 3).
     * @param run slot of the run of rejections of the source of the fix.
     */
    private fun reinitialisePositionFromFix(
        aiding: HeadingAiding,
        filter: PoseErrorStateKalmanFilter,
        fix: PositionFixMeasurement,
        innovation: DoubleArray,
        size: Int,
        run: Int
    ) {
        var squaredGrowth = 0.0
        for (i in 0 until size) {
            val k = run * COMPONENTS + i
            val growth = innovation[i] - rejectionRunFirstInnovations[k]
            squaredGrowth += growth * growth
        }
        val elapsed = abs(fix.timestampNs - rejectionRunFirstNs[run]) * NANOS_TO_SECONDS
        val velocityStandardDeviation = if (elapsed > 0.0) sqrt(squaredGrowth) / elapsed else 0.0
        filter.reinitialisePosition(aiding.fixCovariance, size, velocityStandardDeviation)
        dn += innovation[0]
        de += innovation[1]
        if (positionHeld) {
            heldDisplacement[0] += innovation[0]
            heldDisplacement[1] += innovation[1]
        }
        if (size == COMPONENTS) {
            dd += innovation[2]
            if (positionHeld) {
                heldDisplacement[2] += innovation[2]
            }
        }
        computeAcceleration()
        previousAn = an
        previousAe = ae
        previousAd = ad

        reinitialisationCount++
        reinitialisationCountsOfProfiles[countedFixProfile(fix.profile)]++
        endAllRejectionRuns()
        markFixApplied(fix)
        pendingReinitialisation = POSITION_REINITIALISATION
        pendingReinitialisationSourceId = fix.sourceId
        pendingReinitialisationProfile = fix.profile
        for (i in 0 until COMPONENTS) {
            pendingReinitialisationDelta[i] = if (i < size) innovation[i] else 0.0
        }
    }

    /**
     * Tells [reinitialisationListener] the re-initialisation done by the measurement that has just
     * been processed, if any. It is called once the update has finished and the history has been
     * shifted, out of the handling of the filter faults, so that the listener reads a consistent
     * state and an exception it throws reaches the caller instead of being taken as a fault.
     */
    private fun notifyReinitialisation() {
        val kind = pendingReinitialisation
        if (kind == NO_REINITIALISATION) {
            return
        }
        // before the call: nothing is left pending if the listener throws
        pendingReinitialisation = NO_REINITIALISATION
        val listener = reinitialisationListener ?: return
        if (kind == POSITION_REINITIALISATION) {
            listener.onPositionReinitialised(
                previousTimestamp,
                pendingReinitialisationSourceId,
                pendingReinitialisationProfile,
                pendingReinitialisationDelta[0],
                pendingReinitialisationDelta[1],
                pendingReinitialisationDelta[2]
            )
        } else {
            listener.onRangeCovarianceReinitialised(
                previousTimestamp,
                pendingReinitialisationSourceId,
                pendingReinitialisationDeviation
            )
        }
    }

    /**
     * Adds a dropped fix to the run of rejections of its source, starting the run when there is
     * none. Runs are kept for up to [MAX_REJECTION_RUNS] sources; a further source takes the
     * place of the one that was rejected longest ago. A fix older than the last dropped one,
     * delivered late, does not move that time backwards.
     *
     * @param fix dropped position fix.
     * @param innovation innovation of the pipeline in NED.
     * @param size number of components of the fix (2 or 3).
     * @return slot of the run, whose count includes this fix.
     */
    private fun addRejection(
        fix: PositionFixMeasurement,
        innovation: DoubleArray,
        size: Int
    ): Int {
        var slot = rejectionRunSlot(fix.sourceId)
        if (slot < 0) {
            slot = 0
            for (i in 0 until MAX_REJECTION_RUNS) {
                if (rejectionRunCounts[i] == 0) {
                    slot = i
                    break
                }
                if (rejectionRunLastNs[i] < rejectionRunLastNs[slot]) {
                    slot = i
                }
            }
            rejectionRunSourceIds[slot] = fix.sourceId
            rejectionRunCounts[slot] = 0
            rejectionRunFirstNs[slot] = fix.timestampNs
            rejectionRunLastNs[slot] = fix.timestampNs
            val from = slot * COMPONENTS
            rejectionRunFirstInnovations.fill(0.0, from, from + COMPONENTS)
            innovation.copyInto(rejectionRunFirstInnovations, from, 0, size)
        } else if (fix.timestampNs > rejectionRunLastNs[slot]) {
            rejectionRunLastNs[slot] = fix.timestampNs
        }
        rejectionRunCounts[slot]++
        return slot
    }

    /**
     * Finds the slot of the run of rejections of a source.
     *
     * @param sourceId identifier of the source.
     * @return slot, or -1 when the source has no run of rejections.
     */
    private fun rejectionRunSlot(sourceId: Int): Int {
        for (i in 0 until MAX_REJECTION_RUNS) {
            if (rejectionRunCounts[i] > 0 && rejectionRunSourceIds[i] == sourceId) {
                return i
            }
        }
        return -1
    }

    /**
     * Ends the runs of rejections of every source.
     */
    private fun endAllRejectionRuns() {
        rejectionRunCounts.fill(0)
    }

    /**
     * Gets the profile whose counters count the fixes of a profile: a profile without element in
     * [PoseFilterSettings.positionFixProfiles] behaves as profile 0 and is counted as it.
     *
     * @param profile profile of a fix, not negative.
     * @return index in the arrays of counters.
     */
    private fun countedFixProfile(profile: Int): Int =
        if (profile < fixProfileCount) profile else 0

    /**
     * Records that the built-in updater applied a fix: the aiding is accepted and the rate limit
     * of its source counts from it. A fix older than the last applied one, delivered late, does
     * not move the remembered times backwards.
     *
     * @param fix applied position fix.
     */
    private fun markFixApplied(fix: PositionFixMeasurement) {
        val timestampNs = fix.timestampNs
        acceptFix(timestampNs)
        var slot = fixSourceSlot(fix.sourceId)
        if (slot < 0) {
            if (fixSourceCount < MAX_FIX_SOURCES) {
                slot = fixSourceCount++
            } else {
                // every slot is taken: the source applied longest ago makes room
                slot = 0
                for (i in 1 until MAX_FIX_SOURCES) {
                    if (fixSourceTimesNs[i] < fixSourceTimesNs[slot]) {
                        slot = i
                    }
                }
            }
            fixSourceIds[slot] = fix.sourceId
            fixSourceTimesNs[slot] = timestampNs
        } else if (timestampNs > fixSourceTimesNs[slot]) {
            fixSourceTimesNs[slot] = timestampNs
        }
    }

    /**
     * Finds the slot that remembers the last applied fix of a source.
     *
     * @param sourceId identifier of the source.
     * @return index in [fixSourceIds] and [fixSourceTimesNs], or -1 when no applied fix of the
     * source is remembered.
     */
    private fun fixSourceSlot(sourceId: Int): Int {
        for (i in 0 until fixSourceCount) {
            if (fixSourceIds[i] == sourceId) {
                return i
            }
        }
        return -1
    }

    /**
     * Implementation of [getEcefFrame] from the geo-reference of the map (see there for the
     * equations). The conversions from the map to ECEF are those of [GeodeticMapConverter]. Does
     * not allocate once the converter has been created for [mapFrame].
     *
     * @param result instance where the frame is stored.
     */
    private fun getGeoReferencedEcefFrame(result: ECEFFrame) {
        val frame = mapFrame
        val converter = geoReferenceSupport.converter(frame)
        val alignment = mapAlignment
        val point = ecefFramePoint

        // position: local NED of the filter -> map -> true-north NED at the map origin -> ECEF
        frame.localNedToMap(dn, de, dd, alignment, point)
        converter.mapToEcef(point[0], point[1], point[2], point)
        result.setCoordinates(point[0], point[1], point[2])

        // velocity: the same rotation, without the offsets
        frame.localNedToMapVector(vn, ve, vd, alignment, point)
        converter.mapToEcefVelocity(point[0], point[1], point[2], point)
        result.setVelocityCoordinates(point[0], point[1], point[2])

        // attitude: twist about down by θ = α_T − α, then C_t^e
        val halfAngle = 0.5 * (converter.trueNorthAlignment.yawRad - alignment.yawRad)
        val twist = ecefFrameTwist
        twist.a = cos(halfAngle)
        twist.b = 0.0
        twist.c = 0.0
        twist.d = sin(halfAngle)
        Quaternion.product(twist, nedAttitude, ecefFrameAttitude)
        Quaternion.product(converter.nedToEcefRotation, ecefFrameAttitude, bodyToEcefRotation)
        bodyToEcefRotation.normalize()
        result.setCoordinateTransformationRotation(bodyToEcefRotation)
    }

    /**
     * Stores the position block of the filter covariance, in NED.
     *
     * @param result 3x3 matrix that receives the block.
     * @return `false` when there is no filter.
     */
    private fun readPositionBlock(result: Matrix): Boolean {
        val filter = driftFilter?.filter ?: return false
        val offset = PoseErrorStateKalmanFilter.POSITION_INDEX
        for (i in 0 until COMPONENTS) {
            for (j in 0 until COMPONENTS) {
                val value = filter.getCovarianceAt(offset + i, offset + j)
                // rounding can leave a tiny negative variance on a state known exactly
                result.setElementAt(i, j, if (i == j) value.coerceAtLeast(0.0) else value)
            }
        }
        return true
    }

    /**
     * Writes the global position of [globalMapPosition], with the current position covariance
     * when there is a filter.
     *
     * @param frame geo-referenced map frame of [globalMapPosition].
     * @param timestampNs time of the position, in nanoseconds.
     * @param result receives the global position.
     */
    private fun writeGlobalPosition(frame: MapFrame, timestampNs: Long, result: GlobalPosition) {
        val converter = geoReferenceSupport.converter(frame)
        val x = globalMapPosition[0]
        val y = globalMapPosition[1]
        val height = globalMapPosition[2]
        converter.mapToGeodetic(x, y, height, globalGeodetic)
        converter.mapToEcef(x, y, height, globalEcef)

        result.timestampNs = timestampNs
        result.latitudeRadians = globalGeodetic.latitude
        result.longitudeRadians = globalGeodetic.longitude
        result.heightMeters = globalGeodetic.height
        result.x = globalEcef[0]
        result.y = globalEcef[1]
        result.z = globalEcef[2]

        result.hasCovariance = readPositionBlock(mapCovariance)
        if (!result.hasCovariance) {
            result.covarianceNed.covariance.fill(0.0)
            result.covarianceNed.frame = PositionFrame.LOCAL_NED
            result.covarianceEcef.covariance.fill(0.0)
            result.covarianceEcef.frame = PositionFrame.ECEF
            return
        }
        frame.rotateCovarianceNedToMap(mapCovariance, mapAlignment, mapCovariance)
        converter.rotateCovarianceMapToNed(mapCovariance, globalCovariance)
        result.covarianceNed.set(globalCovariance, PositionFrame.LOCAL_NED)
        converter.rotateCovarianceMapToEcef(mapCovariance, globalCovariance)
        result.covarianceEcef.set(globalCovariance, PositionFrame.ECEF)
    }

    /**
     * Creates what a re-anchoring needs for a map created by the library, so that the moves do
     * not allocate. Does nothing when re-anchoring is disabled, the map was not created by the
     * library or it is already one of the two held.
     *
     * @param frame map just assigned to [mapFrame].
     */
    private fun prepareReanchoring(frame: MapFrame) {
        if (externalSettings?.reanchoringDistanceMeters == null || !frame.isLibraryCreated ||
            reanchoring?.holds(frame) == true
        ) {
            return
        }
        val created = Reanchoring(frame)
        reanchoring = created
        geoReferenceSupport.reanchoring = created
    }

    /**
     * Horizontal distance of the device from the origin of [mapFrame], with [mapAlignment].
     *
     * @return distance in meters.
     */
    private fun distanceFromMapOrigin(): Double {
        mapFrame.localNedToMap(dn, de, dd, mapAlignment, reanchoringPoint)
        return hypot(reanchoringPoint[0], reanchoringPoint[1])
    }

    /**
     * Re-anchors the map when the conditions of [reanchoringListener] hold.
     *
     * @param timestamp time of the current sample, in nanoseconds.
     */
    private fun reanchorIfNeeded(timestamp: Long) {
        val threshold = externalSettings?.reanchoringDistanceMeters ?: return
        val support = reanchoring ?: return
        val frame = mapFrame
        if (!support.holds(frame) || headingAidingState == HeadingAidingState.UNALIGNED ||
            !(distanceFromMapOrigin() > threshold)
        ) {
            return
        }
        reanchor(support, frame, timestamp)
    }

    /**
     * Moves the origin of the map to the device and re-expresses in the new local frame
     * everything kept in the old one, with the rigid transform `p' = C p + t`, `v' = C v` of
     * [Reanchoring]: positions are transformed, vectors rotated and the vertical quantities of
     * the floor constraint moved by the change of the down position and velocity of the device.
     * The attitude and the accelerations derived from it are relative to the level at the device,
     * which is the level of the new frame, and are kept, as the heading of the start is.
     *
     * With a floor height given by the caller, the reference of the constraint becomes that
     * height in the new map and the height of the state is not moved: the updates of the
     * constraint remove the difference, which is the height the old plane was off the surface.
     *
     * Nothing is allocated. It must not be called from inside an update of the pipeline.
     *
     * @param support maps of the move.
     * @param oldFrame current map.
     * @param timestamp time of the current sample, in nanoseconds.
     */
    private fun reanchor(support: Reanchoring, oldFrame: MapFrame, timestamp: Long) {
        if (!support.compute(oldFrame, mapAlignment, dn, de, dd)) {
            return
        }
        val newFrame = support.newMapFrame
        val rotation = support.rotation
        val translation = support.translation

        externalPipeline?.let {
            // while the alignment and the down position still are those of the old map
            measurementMapConverter.set(
                support.converter(oldFrame),
                support.converter(newFrame),
                mapAlignment.height - dd
            )
            it.transformPending(measurementMapConverter)
            it.transformHistory(rotation, translation)
        }
        headingAiding?.let {
            it.transformPivot(rotation, translation, dd)
            if (!it.alignmentReplaced) {
                // a known alignment: this move is what replaces the values of the caller
                it.callerAlignment.copyFrom(mapAlignment)
                it.alignmentReplaced = true
            }
            transformCallerAlignment(
                it.callerAlignment,
                support,
                oldFrame,
                newFrame,
                support.newAlignment.yawRad - mapAlignment.yawRad
            )
        }

        val previousDd = dd
        val previousVd = vd
        val north = dn
        val east = de
        dn = transformed(rotation, translation, 0, north, east, previousDd)
        de = transformed(rotation, translation, 1, north, east, previousDd)
        dd = transformed(rotation, translation, 2, north, east, previousDd)
        val speedNorth = vn
        val speedEast = ve
        vn = rotated(rotation, 0, speedNorth, speedEast, previousVd)
        ve = rotated(rotation, 1, speedNorth, speedEast, previousVd)
        vd = rotated(rotation, 2, speedNorth, speedEast, previousVd)

        transformPoint(rotation, translation, heldDisplacement)
        if (segmentStarted) {
            transformPoint(rotation, translation, segmentStart)
            transformPoint(rotation, translation, chordStart)
            if (segmentEnded) {
                transformPoint(rotation, translation, segmentEnd)
            }
            rotateVector(rotation, pathDirection, 0)
        }
        for (run in 0 until MAX_REJECTION_RUNS) {
            rotateVector(rotation, rejectionRunFirstInnovations, run * COMPONENTS)
        }
        pedestrian?.calibrator?.transform(rotation, translation)
        driftFilter?.filter?.rotateFrame(rotation)

        mapFrame = newFrame
        mapAlignment.copyFrom(support.newAlignment)
        transformFloorConstraint(dd - previousDd, vd - previousVd)
        updatePose()
        reanchoringCount++

        val listener = reanchoringListener ?: return
        val geoReference = newFrame.geoReference ?: return
        val previous = oldFrame.geoReference ?: return
        listener.onReanchored(
            this,
            timestamp,
            geoReference.latitudeRadians,
            geoReference.longitudeRadians,
            geoReference.heightMeters,
            previous.latitudeRadians,
            previous.longitudeRadians,
            previous.heightMeters
        )
    }

    /**
     * Re-expresses in the new map the alignment the caller had given, known or later replaced by
     * the estimated one, which [reset] puts back: its translation keeps its geographic position and its yaw turns
     * with the axes of the map. The height above the floor is kept.
     *
     * @param alignment alignment of the caller, modified in place.
     * @param support maps of the move.
     * @param oldFrame map before the move.
     * @param newFrame map after the move.
     * @param yawChange change of the yaw of an alignment between both maps, in radians.
     */
    private fun transformCallerAlignment(
        alignment: MapAlignment,
        support: Reanchoring,
        oldFrame: MapFrame,
        newFrame: MapFrame,
        yawChange: Double
    ) {
        val point = reanchoringPoint
        support.converter(oldFrame).mapToEcef(alignment.x, alignment.y, alignment.height, point)
        support.converter(newFrame).ecefToMap(point[0], point[1], point[2], point)
        val yaw = alignment.yawRad + yawChange
        alignment.set(point[0], point[1], alignment.height, atan2(sin(yaw), cos(yaw)))
    }

    /**
     * Moves what the floor constraint keeps along the down axis with the device at a
     * re-anchoring. With a height given by the caller the reference is that height in the new
     * map. While the constraint is active, its difference with the moved old reference is the
     * height the old plane was off the surface, not a motion of the device: the checkpoints of
     * the detector move with the reference, and [floorPlaneOffset] keeps it until the updates
     * have removed it from the state. Otherwise the detector would take it as a floor change and
     * discard the height of the caller.
     *
     * @param displacement change of the down position of the device, in meters.
     * @param velocity change of the down velocity of the device, in m/s.
     */
    private fun transformFloorConstraint(displacement: Double, velocity: Double) {
        val moved = floorReferenceDown + displacement
        floorReferenceDown = if (floorCallerHeight.isNaN()) {
            moved
        } else {
            mapAlignment.height - floorCallerHeight
        }
        val offset = if (floorConstraintState == FloorConstraintState.ACTIVE) {
            floorReferenceDown - moved
        } else {
            0.0
        }
        floorPlaneOffset += offset
        for (i in 0 until FLOOR_CHECKPOINTS) {
            floorInertialDisplacement[i] += displacement + offset
            floorInertialVelocity[i] += velocity
        }
        floorFilteredVd += velocity
        floorSettleVd += velocity
        floorBounceVd += velocity
        floorQuietDisplacement += velocity * floorQuietDisplacementSeconds
    }

    /**
     * One component of `C p + t`.
     *
     * @param rotation row-major 3x3 rotation `C`.
     * @param translation translation `t`.
     * @param row component to compute.
     * @param north north component of `p`.
     * @param east east component of `p`.
     * @param down down component of `p`.
     * @return the component.
     */
    private fun transformed(
        rotation: DoubleArray,
        translation: DoubleArray,
        row: Int,
        north: Double,
        east: Double,
        down: Double
    ): Double = rotated(rotation, row, north, east, down) + translation[row]

    /**
     * One component of `C v`.
     *
     * @param rotation row-major 3x3 rotation `C`.
     * @param row component to compute.
     * @param north north component of `v`.
     * @param east east component of `v`.
     * @param down down component of `v`.
     * @return the component.
     */
    private fun rotated(
        rotation: DoubleArray,
        row: Int,
        north: Double,
        east: Double,
        down: Double
    ): Double = rotation[row * COMPONENTS] * north + rotation[row * COMPONENTS + 1] * east +
            rotation[row * COMPONENTS + 2] * down

    /**
     * Replaces a position `p` with `C p + t`.
     *
     * @param rotation row-major 3x3 rotation `C`.
     * @param translation translation `t`.
     * @param position position in NED order, modified in place.
     */
    private fun transformPoint(
        rotation: DoubleArray,
        translation: DoubleArray,
        position: DoubleArray
    ) {
        rotateVector(rotation, position, 0)
        for (i in 0 until COMPONENTS) {
            position[i] += translation[i]
        }
    }

    /**
     * Replaces a vector `v` with `C v`.
     *
     * @param rotation row-major 3x3 rotation `C`.
     * @param values array that holds the vector in NED order, modified in place.
     * @param offset index of its north component.
     */
    private fun rotateVector(rotation: DoubleArray, values: DoubleArray, offset: Int) {
        val north = values[offset]
        val east = values[offset + 1]
        val down = values[offset + 2]
        for (i in 0 until COMPONENTS) {
            values[offset + i] = rotated(rotation, i, north, east, down)
        }
    }

    /**
     * Updates [poseTransformation] from the current attitude and displacement: rotation
     * `q_h⁻¹ ⊗ q` and translation `R(q_h)ᵀ d`, converted to ENU-style axes.
     */
    private fun updatePose() {
        Quaternion.product(inverseHeading, nedAttitude, relativeAttitude)
        relativeAttitude.normalize()
        ENUtoNEDConverter.convert(relativeAttitude, poseRotation)

        ENUtoNEDConverter.convertPoint(
            cosHeading * dn + sinHeading * de,
            -sinHeading * dn + cosHeading * de,
            dd,
            point
        )
        poseTransformation.setTranslation(point[0], point[1], point[2])
    }

    /**
     * Sets the provided quaternion to the identity rotation.
     *
     * @param quaternion quaternion to be modified.
     */
    private fun setIdentity(quaternion: Quaternion) {
        quaternion.a = 1.0
        quaternion.b = 0.0
        quaternion.c = 0.0
        quaternion.d = 0.0
    }

    /**
     * Sets the provided 3×3 row-major matrix to the identity.
     *
     * @param matrix matrix to be modified.
     */
    private fun setIdentityMatrix(matrix: DoubleArray) {
        matrix.fill(0.0)
        for (i in 0 until COMPONENTS) {
            matrix[i * COMPONENTS + i] = 1.0
        }
    }

    /**
     * What the filtered mode adds to the mechanisation, kept together so that it is either all
     * present or all absent.
     *
     * @property settings tuning of the filter and of its zero updates.
     * @property filter error-state Kalman filter that tracks the covariance of the nominal state.
     * @property detector stationarity detector that triggers the zero updates.
     */
    private class DriftFilter(
        val settings: PoseFilterSettings,
        val filter: PoseErrorStateKalmanFilter,
        val detector: StationarityDetector
    )

    /**
     * What the pedestrian dead reckoning adds to the filtered mode, allocated once.
     *
     * @property settings settings of the pedestrian dead reckoning.
     */
    private class PedestrianState(val settings: PedestrianSettings) {
        /** Step detector, fed with the specific force of every sample. */
        val detector = StepDetector(settings.stepDetector)

        /** Activity classifier, fed with the stationarity verdict and the steps. */
        val classifier = ActivityClassifier(settings.activityClassifier)

        /** Step length model, whose `c0` the calibrator estimates. */
        val model = StepLengthModel().also { it.settings = settings.stepLength }

        /** Boresight angle and calibration of it and of `c0` with the position fixes. */
        val calibrator = PedestrianCalibrator(settings, model)

        /** Gate threshold `ConfidenceFactor.joint(gateConfidence, 2)²` of a 2D measurement. */
        val gateThreshold: Double =
            ConfidenceFactor.joint(settings.gateConfidence, HORIZONTAL_COMPONENTS).let { it * it }

        /**
         * Returns everything to the state before the first sample.
         */
        fun reset() {
            detector.reset()
            classifier.reset()
            calibrator.reset()
        }
    }

    /**
     * What the heading aiding adds to the filtered mode, allocated once and kept together so
     * that it is either all present or all absent.
     *
     * @property settings settings of the heading aiding.
     * @param filterSettings settings of the pose filter, used to derive the gate thresholds.
     */
    private class HeadingAiding(
        val settings: HeadingAidingSettings,
        filterSettings: PoseFilterSettings
    ) {
        /**
         * Gate threshold `ConfidenceFactor.joint(confidence, 2)²` of a 2D fix of the default
         * profile.
         */
        private val gateThreshold2D: Double = ConfidenceFactor.joint(
            filterSettings.positionFixGateConfidence,
            HORIZONTAL_COMPONENTS
        ).let { it * it }

        /**
         * Gate threshold `ConfidenceFactor.joint(confidence, 1)²` of a range.
         */
        val gateThresholdRange: Double = ConfidenceFactor.joint(
            filterSettings.rangeGateConfidence,
            1
        ).let { it * it }

        /**
         * Gate thresholds of the ranges of the profiles `1..n` of [PoseFilterSettings.rangeProfiles], at index
         * `profile - 1`, computed once.
         */
        private val gateThresholdsOfProfiles: DoubleArray = DoubleArray(filterSettings.rangeProfiles.size) {
            ConfidenceFactor.joint(filterSettings.rangeGateConfidenceOf(it + 1), 1).let { q -> q * q }
        }

        /**
         * Gate threshold of the ranges of a profile.
         *
         * @param profile profile of the range, 0 for the default one.
         * @return [gateThresholdRange] for profile 0 or a profile without element, else that of its element.
         */
        fun gateThresholdRangeOf(profile: Int): Double =
            if (profile >= 1 && profile <= gateThresholdsOfProfiles.size) {
                gateThresholdsOfProfiles[profile - 1]
            } else {
                gateThresholdRange
            }

        /**
         * Gate threshold `ConfidenceFactor.joint(confidence, 3)²` of a 3D fix of the default
         * profile.
         */
        private val gateThreshold3D: Double = ConfidenceFactor.joint(
            filterSettings.positionFixGateConfidence,
            COMPONENTS
        ).let { it * it }

        /**
         * Gate thresholds of the 2D fixes of the profiles `1..n` of
         * [PoseFilterSettings.positionFixProfiles], at index `profile - 1`, computed once.
         */
        private val gateThresholds2DOfProfiles: DoubleArray =
            DoubleArray(filterSettings.positionFixProfiles.size) {
                ConfidenceFactor.joint(
                    filterSettings.positionFixGateConfidenceOf(it + 1),
                    HORIZONTAL_COMPONENTS
                ).let { q -> q * q }
            }

        /**
         * Gate thresholds of the 3D fixes of the profiles `1..n` of
         * [PoseFilterSettings.positionFixProfiles], at index `profile - 1`, computed once.
         */
        private val gateThresholds3DOfProfiles: DoubleArray =
            DoubleArray(filterSettings.positionFixProfiles.size) {
                ConfidenceFactor.joint(
                    filterSettings.positionFixGateConfidenceOf(it + 1),
                    COMPONENTS
                ).let { q -> q * q }
            }

        /**
         * Gate threshold of the position fixes of a profile.
         *
         * @param profile profile of the fix, 0 for the default one.
         * @param is2D whether the fix has only the two horizontal components.
         * @return that of the default profile for profile 0 or a profile without element, else
         * that of its element.
         */
        fun gateThresholdOf(profile: Int, is2D: Boolean): Double =
            if (profile >= 1 && profile <= gateThresholds2DOfProfiles.size) {
                if (is2D) {
                    gateThresholds2DOfProfiles[profile - 1]
                } else {
                    gateThresholds3DOfProfiles[profile - 1]
                }
            } else if (is2D) {
                gateThreshold2D
            } else {
                gateThreshold3D
            }

        /**
         * Buffer and rigid fit of the coarse initialisation of the alignment.
         */
        val initializer = MapYawInitializer(settings.initBufferCapacity)

        /**
         * Result of the fit, reused.
         */
        val fit = MapYawFit()

        /**
         * Scratch 3x3 covariance of a position fix rotated to NED, in m².
         */
        val fixCovariance = Matrix(COMPONENTS, COMPONENTS)

        /**
         * Scratch vector in the map frame.
         */
        val mapPoint = DoubleArray(COMPONENTS)

        /**
         * Values the caller had given to [mapAlignment] before the estimated alignment or a
         * re-anchoring was written into it, in the current map, put back by [reset]. Only
         * meaningful while [alignmentReplaced] is `true`.
         */
        val callerAlignment = MapAlignment()

        /**
         * [HeadingAidingSettings.aidingTimeoutSeconds] in nanoseconds.
         */
        val timeoutNs = (settings.aidingTimeoutSeconds * NANOS_PER_SECOND).toLong()

        /**
         * Whether [mapAlignment] holds an alignment written by the heading aiding or by a
         * re-anchoring since the last time the caller assigned it or [reset] was called.
         */
        var alignmentReplaced = false

        /**
         * Standard deviation of the yaw of the alignment when it was written or given, in
         * radians.
         */
        var yawStandardDeviation = 0.0
            private set

        /**
         * Standard deviation of each horizontal component of the translation of the alignment
         * when it was written or given, in metres.
         */
        var translationStandardDeviation = 0.0
            private set

        /**
         * North coordinate in the start frame of the point about which the yaw error of the
         * alignment rotates, in metres.
         */
        var pivotNorth = 0.0
            private set

        /**
         * East coordinate in the start frame of the pivot of the yaw error, in metres.
         */
        var pivotEast = 0.0
            private set

        /**
         * Stores the uncertainty of the alignment in use, to add it to the covariance of the
         * filter when the alignment is written and again after a filter fault.
         *
         * @param yawStandardDeviation standard deviation of the yaw, in radians.
         * @param translationStandardDeviation standard deviation of each horizontal component
         * of the translation, in metres.
         * @param pivotNorth north coordinate of the pivot of the yaw error, in metres.
         * @param pivotEast east coordinate of the pivot of the yaw error, in metres.
         */
        fun setAlignmentUncertainty(
            yawStandardDeviation: Double,
            translationStandardDeviation: Double,
            pivotNorth: Double,
            pivotEast: Double
        ) {
            this.yawStandardDeviation = yawStandardDeviation
            this.translationStandardDeviation = translationStandardDeviation
            this.pivotNorth = pivotNorth
            this.pivotEast = pivotEast
        }

        /**
         * Moves the pivot of the yaw error to another local frame (re-anchoring).
         *
         * @param rotation row-major 3x3 rotation from the old local axes to the new ones.
         * @param translation position of the old local origin in the new frame.
         * @param down down position, in the old frame, taken for the pivot, which has none.
         */
        fun transformPivot(rotation: DoubleArray, translation: DoubleArray, down: Double) {
            val north = pivotNorth
            val east = pivotEast
            pivotNorth = rotation[0] * north + rotation[1] * east + rotation[2] * down +
                    translation[0]
            pivotEast = rotation[3] * north + rotation[4] * east + rotation[5] * down +
                    translation[1]
        }
    }

    /**
     * Constants of the processor: the standard gravity used without an initial location, the
     * sizes and unit conversions of the mechanisation, the thresholds that reject degenerate
     * attitudes and headings, and the largest number of steps a covariance propagation is split
     * into.
     */
    companion object {
        /**
         * Standard gravity in m/s², used when no initial location is available.
         */
        const val STANDARD_GRAVITY = 9.80665

        /**
         * Amount subtracted from [rangeRejectionScore] by each applied range. With 0.5 the score
         * grows when more than a third of the ranges is dropped.
         */
        private const val ACCEPTED_RANGE_SCORE = 0.5

        /**
         * Standard deviation given to the horizontal velocity when ranges re-initialise the
         * covariance, in m/s: the velocity error seen in the simulated lock-outs is 2 to 4 m/s.
         */
        private const val REINITIALISED_VELOCITY_STANDARD_DEVIATION = 3.0

        /**
         * Standard deviation given to the tilt when ranges re-initialise the covariance, in rad
         * (about 3 degrees): the same as the one of a start.
         */
        private const val REINITIALISED_TILT_STANDARD_DEVIATION =
            PoseFilterSettings.DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION

        /**
         * Number of components of a 3D vector.
         */
        private const val COMPONENTS = 3

        /**
         * Number of checkpoints the floor constraint keeps of the corrections it applies.
         */
        private const val FLOOR_CHECKPOINTS = 2

        /**
         * Time constant of the leak of the vertical bounce, as a fraction of
         * [PoseFilterSettings.floorChangeWindowSeconds]: longer than a step, shorter than a climb.
         */
        private const val FLOOR_BOUNCE_WINDOWS = 0.5

        /**
         * Time constant of each filter of the mean vertical acceleration of the floor constraint,
         * in [PoseFilterSettings.floorChangeWindowSeconds].
         */
        private const val FLOOR_MEAN_WINDOWS = 2.0

        /**
         * Longest floor change, in [PoseFilterSettings.floorChangeWindowSeconds], whose height is
         * taken from the inertial integration instead of the filter: the error of the integration
         * grows with the square of the time and exceeds that of a fix after it.
         */
        private const val FLOOR_MAX_CHANGE_WINDOWS = 5.0

        /**
         * Growth of the vertical velocity threshold with the time suspended, in m/s²: the order of
         * the vertical acceleration error of a phone (bias and tilt). Unvalidated.
         */
        private const val FLOOR_VELOCITY_DRIFT = 0.03

        /**
         * Number of components of a horizontal position (a position fix without height).
         */
        private const val HORIZONTAL_COMPONENTS = 2

        /**
         * Smallest horizontal norm of the first body axis for its heading to be used by the
         * pedestrian dead reckoning (sine of the angle to the vertical).
         */
        private const val PEDESTRIAN_MINIMUM_HORIZONTAL_AXIS = 0.2

        /**
         * Converts nanoseconds to seconds.
         */
        private const val NANOS_TO_SECONDS = 1e-9

        /**
         * Nanoseconds in one second.
         */
        private const val NANOS_PER_SECOND = 1e9

        /**
         * Squared norm below which an attitude quaternion is rejected as not valid.
         */
        private const val ATTITUDE_NORM_THRESHOLD = 1e-12

        /**
         * Squared norm of the twist part of the initial attitude below which the heading is
         * considered undefined (device face down).
         */
        private const val HEADING_SINGULARITY_THRESHOLD = 1e-12

        /**
         * Largest number of steps in which the covariance propagation of one interval is split.
         */
        private const val MAX_PROPAGATION_STEPS = 100

        /**
         * Number of position fix sources whose last applied fix is remembered for the rate
         * limit.
         */
        private const val MAX_FIX_SOURCES = 8

        /** Nothing to notify to the re-initialisation listener. */
        private const val NO_REINITIALISATION = 0

        /** A position fix has replaced the position. */
        private const val POSITION_REINITIALISATION = 1

        /** Rejected ranges have made the covariance large again. */
        private const val RANGE_REINITIALISATION = 2

        /**
         * Number of position fix sources whose run of rejections is tracked at once.
         */
        private const val MAX_REJECTION_RUNS = 8
    }

    /**
     * Listener notified when a new pose has been computed.
     */
    fun interface OnProcessedListener {
        /**
         * Called by [process] on the calling thread every time it returns `true`.
         *
         * @param processor processor that raised this event.
         * @param timestamp time of the processed sample in nanoseconds.
         * @param poseTransformation pose of the device relative to the start, in the start frame
         * with ENU-style axes. The instance is reused: copy it if it must outlive the call.
         */
        fun onProcessed(
            processor: LocalPoseProcessor,
            timestamp: Long,
            poseTransformation: EuclideanTransformation3D
        )
    }
}
