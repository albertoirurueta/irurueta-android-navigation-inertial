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

import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.AccumulatedTriadEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator
import kotlin.math.sqrt

/**
 * Tuning of the 15-state error-state Kalman filter that bounds the drift of the 6DoF pose.
 *
 * The filter carries the errors `δψ` (attitude), `δv` (velocity), `δp` (position), `b_a`
 * (accelerometer bias) and `b_g` (gyroscope bias), three components each, in the order of Groves
 * eq. 15.29. This class only holds numbers: it says how much the filter trusts the inertial sensors
 * (system noise), how uncertain the state is when the filter starts (initial covariance) and how
 * much it trusts the zero updates applied while the device is detected as stationary (measurement
 * noise). It has no dependency on the filter itself.
 *
 * **System noise.** On each propagation of duration `τ` the filter adds
 *
 * `Q = diag(S_rg I3, S_ra I3, 0, S_bad I3, S_bgd I3) τ` (Groves eq. 14.82, valid for `τ ≤ 0.2 s`)
 *
 * to the error covariance, where the four power spectral densities (PSD) are
 * [gyroscopeNoisePsd] (`S_rg`), [accelerometerNoisePsd] (`S_ra`), [accelerometerBiasPsd]
 * (`S_bad`) and [gyroscopeBiasPsd] (`S_bgd`). All gyroscope axes and all accelerometer axes are
 * assumed to have the same noise. The white-noise PSDs follow from the standard deviation `σ` of
 * the noise of one sample and the interval `τ_i` between samples:
 *
 * `S_ra = σ_ra² τ_i`, `S_rg = σ_rg² τ_i` (Groves eq. 14.83)
 *
 * which is what the factories of the companion object compute from measured noise. The bias
 * variation PSDs follow from the standard deviation of the bias change `σ_bd` over a time
 * `τ_bd`:
 *
 * `S_bad = σ_bad² / τ_bad`, `S_bgd = σ_bgd² / τ_bgd` (Groves eq. 14.84)
 *
 * A larger PSD makes the covariance grow faster between updates, so the filter relies more on the
 * zero updates and less on the integrated inertial solution. A PSD that is too small makes the
 * filter overconfident: it stops correcting and may diverge. The values must overbound the real
 * errors, including the ones that are not modelled as states (scale factor, cross-coupling,
 * vibration), which Groves §14.2.6 recommends covering by enlarging the white noise.
 *
 * **Initial covariance.** The initial covariance is diagonal, with the square of each initial
 * standard deviation repeated on the three axes of its block. These values set how fast each state
 * is corrected by the first updates: a large initial bias uncertainty lets the first zero-velocity
 * updates move the biases quickly; a small one freezes them near their initial value (zero).
 *
 * **Zero updates.** While the stationarity detector reports that the device is at rest, the filter
 * receives a zero-velocity update (ZVU, Groves eq. 15.31 and 15.33) with a measurement noise
 * covariance `R = σ_zv² I3`. Groves §15.3.2 requires `σ_zv` to reflect the residual motion that the
 * detector lets through, so it is not constant here: it goes from
 * [minZeroVelocityNoiseStandardDeviation] when the detector is fully confident to
 * [maxZeroVelocityNoiseStandardDeviation] when its confidence is zero (see
 * [zeroVelocityNoiseStandardDeviation]). One more update exists and is disabled by default: the
 * zero position-displacement update (eq. 15.26 and 15.30), which holds the position the device
 * had when the rest began ([zeroPositionDisplacementUpdateEnabled]).
 *
 * A zero-angular-rate update (Groves eq. 15.35 and 15.36) is not implemented. It observes the
 * bias of the gyroscope, whereas the gyroscope-bias state of this filter is the drift rate of the
 * attitude that is injected into the pose processor. Both are the same only for an attitude that
 * is the plain integration of the gyroscope: there the update changed the simulated drift by less
 * than a millimetre, and with a fused attitude it increased the error after a move (4 to 5 cm
 * instead of 0.5 to 4 cm, measured before the heading became a consider state).
 *
 * **Position fix gating.** Position fixes in a map frame (issue #59) are compared with the state
 * before they are applied. The noise covariance `R` of a fix is first multiplied by
 * [positionFixNoiseInflation] (every fix, to account for errors that are correlated between fixes
 * and not modelled), and fixes closer in time than [minPositionFixIntervalSeconds] to the last
 * applied one of the same source are skipped for the same reason. The innovation `ν = z − H x̂` has covariance
 * `S = H P Hᵀ + R` and its normalised squared distance `d² = νᵀ S⁻¹ ν` is compared with the
 * chi-square quantile of [positionFixGateConfidence] for the dimension of the fix
 * (`ConfidenceFactor.joint`). A fix that fails the gate is dropped
 * ([PositionFixGateAction.REJECT]) or applied with `R` multiplied by `d² / k²`
 * ([PositionFixGateAction.INFLATE]). After [positionFixReinitialisationCount] consecutive dropped
 * fixes of the same source (each source has its own run, which only an applied fix of that source,
 * a reinitialisation, a filter fault or a reset ends; up to 8 sources are tracked) the position is
 * reinitialised from the fix and the variance of the velocity grows by the mean velocity error that
 * explains the position error, not counting the corrections made by the fixes of other sources in
 * between (0 disables it). Only fixes applied by the built-in
 * updater of `LocalPoseProcessor` are gated. The gate confidence and action, the re-initialisation count, the noise
 * inflation and the minimum interval can be overridden per profile of fix with [positionFixProfiles].
 *
 * **Range updates.** Ranges to access points of known position (issue #60) are scalar
 * measurements `δz = r − ‖p̂ − a‖` with `H = (0 0 −uᵀ 0 0)` and `R = σ² + uᵀ Σ_ap u`, where `u` is the unit
 * vector from the access point to the device. [rangeUpdateMode] selects whether the built-in updater of
 * `LocalPoseProcessor` uses position fixes ([RangeUpdateMode.FIXES], the default and the behaviour before ranges
 * existed), ranges ([RangeUpdateMode.RANGES]) or both ([RangeUpdateMode.BOTH], which counts the information
 * twice when the fixes are computed from the same ranges). `R` is multiplied by [rangeNoiseInflation] and, for a
 * positive innovation (measured longer than predicted, typical of non-line-of-sight propagation), also by
 * [positiveRangeInnovationInflation]. The innovation is then gated with `d² = δz² / S` against the chi-square
 * quantile of [rangeGateConfidence] with one degree of freedom, and a range that fails is dropped or applied
 * with an inflated `R` according to [rangeGateAction]. Ranges closer than [minRangeDistanceMeters] have no
 * usable direction and are ignored. The offset settings ([maxRangeOffsetSlots], [rangeOffsetModel],
 * [rangeOffsetInitialSd], [rangeOffsetProcessNoise], [rangeOffsetTimeConstantSeconds]) describe the optional
 * per-access-point range offset states. All of them are unvalidated orders of magnitude and simulation only.
 *
 * References: Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation
 * Systems*, 2nd ed., section 3.4.3 (correlated measurement errors), 14.3.1 (measurement update
 * of the error-state Kalman filter), 16.3.1 (loosely coupled position aiding) and 17.3.1
 * (innovation filtering and covariance scaling), and 14.1.3 and 16.3.2 (tightly coupled ranging).
 *
 * [positionFixNoiseInflation] and [minPositionFixIntervalSeconds] were chosen by a sweep over
 * simulated walks with a persistent non-line-of-sight bias (`PositionFixScenariosTest`, see their
 * documentation); a looser gate or a smaller inflation makes the filter over-confident when the
 * errors of the fixes are correlated, and a larger one makes it ignore the fixes.
 *
 * **Defaults.** The default values are orders of magnitude for a consumer-grade phone IMU, chosen
 * to overbound rather than to match a specific device. None of them has been validated on a
 * device; they are a starting point for tuning. Prefer measured noise through
 * [fromNoiseEstimators] when a noise estimation at rest is available.
 *
 * Reference: P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation
 * Systems*, 2nd ed., sections 14.2.6 (system noise, eq. 14.80 to 14.84), 15.2.2 (zero
 * position-displacement, eq. 15.26 to 15.30) and 15.3 (zero updates, eq. 15.31 to 15.33).
 *
 * @property gyroscopeNoisePsd PSD of the gyroscope white noise `S_rg`, in rad²/s (equivalently
 * (rad/s)²/Hz). It drives the growth of the attitude error variance: `S_rg τ` per propagation,
 * which is the square of the angle random walk. Increase it for a noisy gyroscope or under
 * vibration. Default [DEFAULT_GYROSCOPE_NOISE_PSD].
 * @property accelerometerNoisePsd PSD of the accelerometer white noise `S_ra`, in m²/s³
 * (equivalently (m/s²)²/Hz). It drives the growth of the velocity error variance: `S_ra τ` per
 * propagation, the square of the velocity random walk. Increase it for a noisy accelerometer,
 * under vibration or for a hand-held device. Default [DEFAULT_ACCELEROMETER_NOISE_PSD].
 * @property accelerometerBiasPsd PSD of the accelerometer bias variation `S_bad`, in m²/s⁵
 * (equivalently (m/s²)²/s). It lets the estimated accelerometer bias change with time; zero
 * models a constant bias, which the filter stops correcting once its variance has collapsed.
 * Default [DEFAULT_ACCELEROMETER_BIAS_PSD].
 * @property gyroscopeBiasPsd PSD of the gyroscope bias variation `S_bgd`, in rad²/s³
 * (equivalently (rad/s)²/s). It lets the estimated gyroscope bias change with time; zero models a
 * constant bias. Default [DEFAULT_GYROSCOPE_BIAS_PSD].
 * @property initialAttitudeStandardDeviation initial standard deviation of each component of the
 * attitude error `δψ`, in rad. It is the expected error of the attitude injected into the pose
 * processor when the filter starts. Default [DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION].
 * @property initialVelocityStandardDeviation initial standard deviation of each component of the
 * velocity error `δv`, in m/s. The velocity starts at zero, so this is how fast the device may
 * actually be moving when the filter starts. Default
 * [DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION].
 * @property initialPositionStandardDeviation initial standard deviation of each component of the
 * position error `δp`, in m. The pose is relative to the start position, which is the origin by
 * definition, so this is small. Default [DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION].
 * @property initialAccelerometerBiasStandardDeviation initial standard deviation of each component
 * of the accelerometer bias `b_a`, in m/s². It must cover the residual bias left after the factory
 * calibration. Default [DEFAULT_INITIAL_ACCELEROMETER_BIAS_STANDARD_DEVIATION].
 * @property initialGyroscopeBiasStandardDeviation initial standard deviation of each component of
 * the gyroscope bias `b_g`, in rad/s. It must cover the bias of the gyroscope stream that is
 * used: larger for an uncalibrated sensor than for one Android already compensates. Default
 * [DEFAULT_INITIAL_GYROSCOPE_BIAS_STANDARD_DEVIATION].
 * @property minZeroVelocityNoiseStandardDeviation standard deviation per axis of the zero-velocity
 * measurement noise when the stationarity detector is fully confident (confidence 1), in m/s. It
 * is the residual velocity of a device that is really at rest (for example lying on a table). A
 * smaller value pulls the velocity to zero harder and transfers more of the correction to
 * position, attitude and biases. Default [DEFAULT_MIN_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION].
 * @property maxZeroVelocityNoiseStandardDeviation standard deviation per axis of the zero-velocity
 * measurement noise when the confidence of the stationarity detector is zero, in m/s. It is the
 * largest residual velocity the detector may accept as stationary (for example a hand-held device
 * that is nearly still). Default [DEFAULT_MAX_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION].
 * @property zeroPositionDisplacementNoiseStandardDeviation standard deviation per axis of the zero
 * position-displacement measurement noise, in m. It is how far the device may really move from
 * the position held at the start of a rest. Only used when
 * [zeroPositionDisplacementUpdateEnabled] is true. Default
 * [DEFAULT_ZERO_POSITION_DISPLACEMENT_NOISE_STANDARD_DEVIATION].
 * @property zeroUpdateReferenceInterval sample interval `τ_ref` at which the three measurement
 * noise standard deviations above apply, in seconds. Consecutive samples of a rest are not
 * independent measurements, so the noise of each update is scaled with the sample interval `τ`
 * as `R = σ² τ_ref / τ` ([zeroUpdateNoiseScale]): the information the updates add per second is
 * then the same at any sensor rate. Must be positive. Default
 * [DEFAULT_ZERO_UPDATE_REFERENCE_INTERVAL].
 * @property zeroPositionDisplacementUpdateEnabled true to apply zero position-displacement updates
 * while stationary, in addition to the zero-velocity updates. Groves §15.3.2 suggests it for
 * extended stationary periods. Off by default. In simulation (rest for 60 s and a 0.5 m move
 * followed by a rest, consumer-grade sensor errors) it left the drift at rest within a few
 * millimetres of the one without it (final 4 to 5 mm with every attitude source, instead of 1 to
 * 13 mm) and reduced the error after the move from 1.1–3.3 cm to 0.7–1.4 cm with a Kalman attitude; it
 * has not been tried on a device. A rest that is detected by mistake while the device moves
 * slowly pulls the position back to where that rest began.
 * @property positionFixGateConfidence confidence level of the chi-square gate applied to position
 * fixes, unitless, strictly between 0 and 1. Higher values accept more fixes. Unvalidated order of
 * magnitude: 0.99 rejects about 1% of consistent fixes. Default
 * [DEFAULT_POSITION_FIX_GATE_CONFIDENCE].
 * @property positionFixGateAction what to do with a fix that fails the gate. Default
 * [DEFAULT_POSITION_FIX_GATE_ACTION] (drop it, the safest choice against outliers).
 * @property positionFixReinitialisationCount number of consecutive fixes of one source dropped by
 * the gate after which the position is reinitialised from the fix that reaches the count; 0 disables it.
 * A fix applied with an inflated noise ([PositionFixGateAction.INFLATE]) is not a dropped fix: it
 * ends the run of its source, so with that action only fixes whose statistic cannot be computed count.
 * Unvalidated order of magnitude. Default [DEFAULT_POSITION_FIX_REINITIALISATION_COUNT].
 * @property positionFixNoiseInflation factor, unitless and at least 1, that multiplies the noise
 * covariance of every position fix before the gate (so its standard deviation grows by the square
 * root of it); 1 applies the covariance reported by the source. Larger values weigh the fixes
 * less and keep the filter consistent when their errors are correlated between fixes, at the cost
 * of a looser gate (a larger innovation covariance) and slower convergence. Simulation only, see
 * [DEFAULT_POSITION_FIX_NOISE_INFLATION]. Default [DEFAULT_POSITION_FIX_NOISE_INFLATION].
 * @property minPositionFixIntervalSeconds minimum time between the measurement timestamps of two
 * applied position fixes of the same source, in seconds, not negative; a fix closer than that
 * (before or after) to the last applied one of its source is skipped (it is not an error), and 0
 * applies every fix. Fixes of different sources do not limit each other. It must be below the
 * nominal period of the source with some margin, or the timing jitter of the source skips fixes
 * that should have been applied. Simulation only, see [DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS].
 * Default [DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS].
 * @property rangeUpdateMode which external measurements the built-in updater applies to the filter. Default
 * [DEFAULT_RANGE_UPDATE_MODE] (fixes only, as before ranges existed).
 * @property rangeGateConfidence confidence level of the chi-square gate (one degree of freedom) applied to ranges,
 * unitless, strictly between 0 and 1. Default [DEFAULT_RANGE_GATE_CONFIDENCE].
 * @property rangeGateAction what to do with a range that fails the gate. Default [DEFAULT_RANGE_GATE_ACTION].
 * @property positiveRangeInnovationInflation factor, unitless and at least 1, that multiplies the noise variance of a
 * range whose innovation is positive (measured longer than predicted, typical of non-line-of-sight). 1 treats
 * both signs equally. The sign is the one of the innovation without the estimated offset of the access point. With
 * offset states ([rangeOffsetModel]) 2 is recommended, together with a [rangeNoiseInflation] of 2. Default
 * [DEFAULT_POSITIVE_RANGE_INNOVATION_INFLATION].
 * @property minRangeDistanceMeters smallest predicted distance to the access point, in meters and not negative, for
 * which a range is used; below it the unit vector is ill-defined. Default [DEFAULT_MIN_RANGE_DISTANCE_METERS].
 * @property rangeNoiseInflation factor, unitless and at least 1, that multiplies the noise variance of every range,
 * to account for errors correlated between ranges. Default [DEFAULT_RANGE_NOISE_INFLATION].
 * @property maxRangeOffsetSlots maximum number of access points whose range offset is estimated at the same time,
 * not negative; 0 disables the offset states. Default [DEFAULT_MAX_RANGE_OFFSET_SLOTS].
 * @property rangeOffsetModel model of each range offset state. Default [DEFAULT_RANGE_OFFSET_MODEL] (not
 * estimated).
 * @property rangeOffsetInitialSd initial standard deviation of a range offset, in meters, strictly positive.
 * Default [DEFAULT_RANGE_OFFSET_INITIAL_SD].
 * @property rangeOffsetProcessNoise power spectral density of the noise that drives a range offset, in m²/s, not
 * negative. Default [DEFAULT_RANGE_OFFSET_PROCESS_NOISE].
 * @property rangeOffsetTimeConstantSeconds correlation time of a [RangeOffsetModel.GAUSS_MARKOV] offset, in
 * seconds, strictly positive; ignored by the other models. Default [DEFAULT_RANGE_OFFSET_TIME_CONSTANT_SECONDS].
 * @property rangeReinitialisationCount net number of ranges dropped by the gate (each applied range counts as minus
 * one half), of at least two access points, after which the covariance of the horizontal position, the horizontal
 * velocity and the tilt is made large again so that the next ranges correct the state. Not negative; 0 disables it.
 * A smaller value recovers earlier but reacts to a few outliers. Default [DEFAULT_RANGE_REINITIALISATION_COUNT].
 * @property rangeAccelerationNoisePsd PSD added to [accelerometerNoisePsd] while ranges are applied, the map is aligned
 * and the device is not stationary, in m²/s³, not negative; 0 adds nothing. It covers the acceleration error left by an
 * attitude filter that takes part of the acceleration of a walk as tilt, which the tilt states do not describe. A larger
 * value trusts the ranges more and the inertial sensors less. Default [DEFAULT_RANGE_ACCELERATION_NOISE_PSD].
 * @property floorConstraintEnabled true to constrain the height with the floor of the map (issue #61): while the
 * device is assumed to stay on one floor, the built-in updater of `LocalPoseProcessor` applies a scalar vertical
 * position update towards the floor height. Off by default so nothing changes for existing callers.
 * @property floorHeightNoiseStandardDeviation standard deviation of the vertical position measurement of the floor
 * constraint, in m, strictly positive. It is how far the height of the device may depart from the nominal height above
 * the floor (a hand-held phone moves up and down by tens of centimetres). Larger values pull the height less.
 * Unvalidated order of magnitude. Default [DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION].
 * @property floorVerticalVelocityUpdateEnabled true to also apply a vertical velocity update (zero down velocity)
 * while the floor constraint is active. Off by default because a hand-held device does move vertically; it holds the
 * velocity error that the height update only corrects through correlations.
 * @property floorVerticalVelocityNoiseStandardDeviation standard deviation of the vertical velocity measurement, in
 * m/s, strictly positive; the vertical speed of a hand that carries the device on one floor. Default
 * [DEFAULT_FLOOR_VERTICAL_VELOCITY_NOISE_STANDARD_DEVIATION].
 * @property floorGateConfidence confidence level of the chi-square gate (one degree of freedom) applied to the floor
 * height update, unitless, strictly between 0 and 1. An innovation that fails it (for example after a floor change not
 * yet detected) is dropped instead of dragging the height. Default [DEFAULT_FLOOR_GATE_CONFIDENCE].
 * @property floorChangeVelocityThresholdMetersPerSecond vertical speed, in m/s and strictly positive, above which the
 * (filtered) vertical velocity suspends the constraint because stairs, a ramp or a lift are assumed. Default
 * [DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND].
 * @property floorChangeHeightThresholdMeters departure of the height from the reference, in m and strictly positive,
 * above which the constraint is suspended. Default [DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS].
 * @property floorChangeWindowSeconds time constant of the filter of the vertical velocity used to detect a floor
 * change, in seconds and strictly positive; the filter gain is derived from the sample interval, never fixed per
 * sample. Default [DEFAULT_FLOOR_CHANGE_WINDOW_SECONDS].
 * @property floorChangeSettleSeconds time without a floor-change condition, in seconds and not negative, after which a
 * suspended constraint resumes with the reference re-anchored; 0 resumes at once. Default
 * [DEFAULT_FLOOR_CHANGE_SETTLE_SECONDS].
 * @property rangeProfiles overrides of the range settings ([rangeNoiseInflation], [positiveRangeInnovationInflation],
 * [rangeGateConfidence], [rangeOffsetModel], and whether their rejections count for the re-initialisation) for the ranges whose
 * [com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement.profile] is `k >= 1`: element
 * `k - 1` of this list (see [RangeProfileSettings]). Profile 0, and any profile without element, uses the values of this
 * class, so the default (an empty list) changes nothing. Applies to the built-in updater only. Default empty.
 * @property positionFixProfiles overrides of the position fix settings ([positionFixGateConfidence],
 * [positionFixGateAction], [positionFixReinitialisationCount], [positionFixNoiseInflation],
 * [minPositionFixIntervalSeconds]) for the fixes of profile `k >= 1`: element `k - 1` of this list (see
 * [PositionFixProfileSettings]). Profile 0, and any profile without element, uses the values of this class, so the
 * default (an empty list) changes nothing. Applies to the built-in updater only. Default empty.
 * @throws IllegalArgumentException if any PSD or initial standard deviation is negative or not
 * finite, if any measurement noise standard deviation is not strictly positive or not finite, if
 * [minZeroVelocityNoiseStandardDeviation] is greater than
 * [maxZeroVelocityNoiseStandardDeviation], if [positionFixGateConfidence] is not strictly between
 * 0 and 1, if [positionFixReinitialisationCount] is negative, if [positionFixNoiseInflation] is
 * less than 1 or not finite, if [minPositionFixIntervalSeconds] is negative or not finite, if [rangeGateConfidence] is not strictly between 0
 * and 1, if [positiveRangeInnovationInflation] or [rangeNoiseInflation] is less than 1 or not finite, if
 * [minRangeDistanceMeters], [rangeOffsetProcessNoise] is negative or not finite, if [maxRangeOffsetSlots] is
 * negative, if [rangeOffsetInitialSd] or [rangeOffsetTimeConstantSeconds] is not strictly positive or not finite, if
 * [rangeReinitialisationCount] is negative, if [rangeAccelerationNoisePsd] is negative or not finite, if
 * [floorGateConfidence] is not strictly between 0 and 1, if [floorHeightNoiseStandardDeviation],
 * [floorVerticalVelocityNoiseStandardDeviation], [floorChangeVelocityThresholdMetersPerSecond],
 * [floorChangeHeightThresholdMeters] or [floorChangeWindowSeconds] is not strictly positive or not finite, or if
 * [floorChangeSettleSeconds] is negative or not finite.
 * @see PoseErrorStateKalmanFilter
 * @see LocalPoseProcessor
 * @see "Pose error-state Kalman filter" page (pose-error-state-filter.adoc, section "Parameters and
 * their effect") of the documentation site.
 * @see "Stationarity detection and zero updates" page (stationarity-zero-updates.adoc, section
 * "Zero updates") of the documentation site.
 */
data class PoseFilterSettings(
    val gyroscopeNoisePsd: Double = DEFAULT_GYROSCOPE_NOISE_PSD,
    val accelerometerNoisePsd: Double = DEFAULT_ACCELEROMETER_NOISE_PSD,
    val accelerometerBiasPsd: Double = DEFAULT_ACCELEROMETER_BIAS_PSD,
    val gyroscopeBiasPsd: Double = DEFAULT_GYROSCOPE_BIAS_PSD,
    val initialAttitudeStandardDeviation: Double = DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION,
    val initialVelocityStandardDeviation: Double = DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION,
    val initialPositionStandardDeviation: Double = DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION,
    val initialAccelerometerBiasStandardDeviation: Double =
        DEFAULT_INITIAL_ACCELEROMETER_BIAS_STANDARD_DEVIATION,
    val initialGyroscopeBiasStandardDeviation: Double =
        DEFAULT_INITIAL_GYROSCOPE_BIAS_STANDARD_DEVIATION,
    val minZeroVelocityNoiseStandardDeviation: Double =
        DEFAULT_MIN_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION,
    val maxZeroVelocityNoiseStandardDeviation: Double =
        DEFAULT_MAX_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION,
    val zeroPositionDisplacementNoiseStandardDeviation: Double =
        DEFAULT_ZERO_POSITION_DISPLACEMENT_NOISE_STANDARD_DEVIATION,
    val zeroPositionDisplacementUpdateEnabled: Boolean = false,
    val zeroUpdateReferenceInterval: Double = DEFAULT_ZERO_UPDATE_REFERENCE_INTERVAL,
    val positionFixGateConfidence: Double = DEFAULT_POSITION_FIX_GATE_CONFIDENCE,
    val positionFixGateAction: PositionFixGateAction = DEFAULT_POSITION_FIX_GATE_ACTION,
    val positionFixReinitialisationCount: Int = DEFAULT_POSITION_FIX_REINITIALISATION_COUNT,
    val positionFixNoiseInflation: Double = DEFAULT_POSITION_FIX_NOISE_INFLATION,
    val minPositionFixIntervalSeconds: Double = DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS,
    val rangeUpdateMode: RangeUpdateMode = DEFAULT_RANGE_UPDATE_MODE,
    val rangeGateConfidence: Double = DEFAULT_RANGE_GATE_CONFIDENCE,
    val rangeGateAction: PositionFixGateAction = DEFAULT_RANGE_GATE_ACTION,
    val positiveRangeInnovationInflation: Double = DEFAULT_POSITIVE_RANGE_INNOVATION_INFLATION,
    val minRangeDistanceMeters: Double = DEFAULT_MIN_RANGE_DISTANCE_METERS,
    val rangeNoiseInflation: Double = DEFAULT_RANGE_NOISE_INFLATION,
    val maxRangeOffsetSlots: Int = DEFAULT_MAX_RANGE_OFFSET_SLOTS,
    val rangeOffsetModel: RangeOffsetModel = DEFAULT_RANGE_OFFSET_MODEL,
    val rangeOffsetInitialSd: Double = DEFAULT_RANGE_OFFSET_INITIAL_SD,
    val rangeOffsetProcessNoise: Double = DEFAULT_RANGE_OFFSET_PROCESS_NOISE,
    val rangeOffsetTimeConstantSeconds: Double = DEFAULT_RANGE_OFFSET_TIME_CONSTANT_SECONDS,
    val rangeReinitialisationCount: Int = DEFAULT_RANGE_REINITIALISATION_COUNT,
    val rangeAccelerationNoisePsd: Double = DEFAULT_RANGE_ACCELERATION_NOISE_PSD,
    val floorConstraintEnabled: Boolean = false,
    val floorHeightNoiseStandardDeviation: Double = DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION,
    val floorVerticalVelocityUpdateEnabled: Boolean = false,
    val floorVerticalVelocityNoiseStandardDeviation: Double =
        DEFAULT_FLOOR_VERTICAL_VELOCITY_NOISE_STANDARD_DEVIATION,
    val floorGateConfidence: Double = DEFAULT_FLOOR_GATE_CONFIDENCE,
    val floorChangeVelocityThresholdMetersPerSecond: Double =
        DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND,
    val floorChangeHeightThresholdMeters: Double = DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS,
    val floorChangeWindowSeconds: Double = DEFAULT_FLOOR_CHANGE_WINDOW_SECONDS,
    val floorChangeSettleSeconds: Double = DEFAULT_FLOOR_CHANGE_SETTLE_SECONDS,
    val rangeProfiles: List<RangeProfileSettings> = emptyList(),
    val positionFixProfiles: List<PositionFixProfileSettings> = emptyList()
) {
    init {
        requireNonNegative(gyroscopeNoisePsd, "gyroscopeNoisePsd")
        requireNonNegative(accelerometerNoisePsd, "accelerometerNoisePsd")
        requireNonNegative(accelerometerBiasPsd, "accelerometerBiasPsd")
        requireNonNegative(gyroscopeBiasPsd, "gyroscopeBiasPsd")
        requireNonNegative(initialAttitudeStandardDeviation, "initialAttitudeStandardDeviation")
        requireNonNegative(initialVelocityStandardDeviation, "initialVelocityStandardDeviation")
        requireNonNegative(initialPositionStandardDeviation, "initialPositionStandardDeviation")
        requireNonNegative(
            initialAccelerometerBiasStandardDeviation,
            "initialAccelerometerBiasStandardDeviation"
        )
        requireNonNegative(
            initialGyroscopeBiasStandardDeviation,
            "initialGyroscopeBiasStandardDeviation"
        )
        requirePositive(
            minZeroVelocityNoiseStandardDeviation,
            "minZeroVelocityNoiseStandardDeviation"
        )
        requirePositive(
            maxZeroVelocityNoiseStandardDeviation,
            "maxZeroVelocityNoiseStandardDeviation"
        )
        requirePositive(
            zeroPositionDisplacementNoiseStandardDeviation,
            "zeroPositionDisplacementNoiseStandardDeviation"
        )
        requirePositive(zeroUpdateReferenceInterval, "zeroUpdateReferenceInterval")
        require(positionFixGateConfidence > 0.0 && positionFixGateConfidence < 1.0) {
            "positionFixGateConfidence must be in (0, 1), but was $positionFixGateConfidence"
        }
        require(positionFixReinitialisationCount >= 0) {
            "positionFixReinitialisationCount must not be negative, but was " +
                    "$positionFixReinitialisationCount"
        }
        require(positionFixNoiseInflation.isFinite() && positionFixNoiseInflation >= 1.0) {
            "positionFixNoiseInflation must be finite and at least 1, but was " +
                    "$positionFixNoiseInflation"
        }
        requireNonNegative(minPositionFixIntervalSeconds, "minPositionFixIntervalSeconds")
        require(rangeGateConfidence > 0.0 && rangeGateConfidence < 1.0) {
            "rangeGateConfidence must be in (0, 1), but was $rangeGateConfidence"
        }
        require(
            positiveRangeInnovationInflation.isFinite() && positiveRangeInnovationInflation >= 1.0
        ) {
            "positiveRangeInnovationInflation must be finite and at least 1, but was " +
                    "$positiveRangeInnovationInflation"
        }
        requireNonNegative(minRangeDistanceMeters, "minRangeDistanceMeters")
        require(rangeNoiseInflation.isFinite() && rangeNoiseInflation >= 1.0) {
            "rangeNoiseInflation must be finite and at least 1, but was $rangeNoiseInflation"
        }
        require(maxRangeOffsetSlots >= 0) {
            "maxRangeOffsetSlots must not be negative, but was $maxRangeOffsetSlots"
        }
        requirePositive(rangeOffsetInitialSd, "rangeOffsetInitialSd")
        requireNonNegative(rangeOffsetProcessNoise, "rangeOffsetProcessNoise")
        requirePositive(rangeOffsetTimeConstantSeconds, "rangeOffsetTimeConstantSeconds")
        require(rangeReinitialisationCount >= 0) {
            "rangeReinitialisationCount must not be negative, but was $rangeReinitialisationCount"
        }
        requireNonNegative(rangeAccelerationNoisePsd, "rangeAccelerationNoisePsd")
        requirePositive(floorHeightNoiseStandardDeviation, "floorHeightNoiseStandardDeviation")
        requirePositive(
            floorVerticalVelocityNoiseStandardDeviation,
            "floorVerticalVelocityNoiseStandardDeviation"
        )
        require(floorGateConfidence > 0.0 && floorGateConfidence < 1.0) {
            "floorGateConfidence must be in (0, 1), but was $floorGateConfidence"
        }
        requirePositive(
            floorChangeVelocityThresholdMetersPerSecond,
            "floorChangeVelocityThresholdMetersPerSecond"
        )
        requirePositive(floorChangeHeightThresholdMeters, "floorChangeHeightThresholdMeters")
        requirePositive(floorChangeWindowSeconds, "floorChangeWindowSeconds")
        requireNonNegative(floorChangeSettleSeconds, "floorChangeSettleSeconds")
        require(minZeroVelocityNoiseStandardDeviation <= maxZeroVelocityNoiseStandardDeviation) {
            "minZeroVelocityNoiseStandardDeviation ($minZeroVelocityNoiseStandardDeviation) " +
                    "must not be greater than maxZeroVelocityNoiseStandardDeviation " +
                    "($maxZeroVelocityNoiseStandardDeviation)"
        }
    }

    /**
     * Noise inflation of the ranges of a profile: the override of [rangeProfiles] or [rangeNoiseInflation].
     *
     * @param profile profile of the range, 0 for the default one.
     * @return the factor, unitless.
     */
    fun rangeNoiseInflationOf(profile: Int): Double =
        profileOf(profile)?.rangeNoiseInflation ?: rangeNoiseInflation

    /**
     * Inflation of the ranges of a profile with a positive innovation: the override of [rangeProfiles] or
     * [positiveRangeInnovationInflation].
     *
     * @param profile profile of the range, 0 for the default one.
     * @return the factor, unitless.
     */
    fun positiveRangeInnovationInflationOf(profile: Int): Double =
        profileOf(profile)?.positiveRangeInnovationInflation ?: positiveRangeInnovationInflation

    /**
     * Gate confidence of the ranges of a profile: the override of [rangeProfiles] or [rangeGateConfidence].
     *
     * @param profile profile of the range, 0 for the default one.
     * @return the confidence, strictly between 0 and 1.
     */
    fun rangeGateConfidenceOf(profile: Int): Double =
        profileOf(profile)?.rangeGateConfidence ?: rangeGateConfidence

    /**
     * Offset model of the ranges of a profile: the override of [rangeProfiles] or [rangeOffsetModel].
     *
     * @param profile profile of the range, 0 for the default one.
     * @return the model.
     */
    fun rangeOffsetModelOf(profile: Int): RangeOffsetModel =
        profileOf(profile)?.rangeOffsetModel ?: rangeOffsetModel

    /**
     * Whether a range of a profile that the gate drops counts for the re-initialisation of the filter
     * ([rangeReinitialisationCount]): the override of [rangeProfiles], `true` otherwise.
     *
     * @param profile profile of the range, 0 for the default one.
     * @return `true` if its rejections count.
     */
    fun rangeCountsForReinitialisationOf(profile: Int): Boolean =
        profileOf(profile)?.countsForReinitialisation ?: true

    /**
     * Whether the offset of some range is estimated, with the default settings or with those of a profile.
     *
     * @return `true` if [rangeOffsetModel] or the model of a profile is not [RangeOffsetModel.NONE].
     */
    fun estimatesAnyRangeOffset(): Boolean {
        if (rangeOffsetModel != RangeOffsetModel.NONE) {
            return true
        }
        for (i in rangeProfiles.indices) {
            val model = rangeProfiles[i].rangeOffsetModel
            if (model != null && model != RangeOffsetModel.NONE) {
                return true
            }
        }
        return false
    }

    /**
     * Standard deviation per axis of the zero-velocity measurement noise for a given confidence of
     * the stationarity detector, in m/s.
     *
     * Groves §15.3.2 ties the measurement noise of a zero-velocity update to the residual motion
     * that the stationarity detector accepts. The detector reports a confidence `c` in `[0, 1]`
     * (1 when every test quantity is far below its threshold, 0 at the threshold), and the noise
     * is interpolated linearly between the two bounds:
     *
     * `σ_zv(c) = σ_max − (σ_max − σ_min) c`
     *
     * so `σ_zv(1)` is [minZeroVelocityNoiseStandardDeviation] and `σ_zv(0)` is
     * [maxZeroVelocityNoiseStandardDeviation]. The measurement noise covariance of the update is
     * `R = (σ_zv k)² I3`, with `k` the factor of [zeroUpdateNoiseScale] for the sample interval.
     * A confidence outside `[0, 1]` is clamped; a NaN confidence is treated as no
     * confidence and gives the maximum.
     *
     * @param confidence confidence of the stationarity detector, unitless, nominally in `[0, 1]`.
     * @return standard deviation of the zero-velocity measurement noise, in m/s, between
     * [minZeroVelocityNoiseStandardDeviation] and [maxZeroVelocityNoiseStandardDeviation].
     */
    fun zeroVelocityNoiseStandardDeviation(confidence: Double): Double {
        if (confidence.isNaN()) {
            return maxZeroVelocityNoiseStandardDeviation
        }
        val c = confidence.coerceIn(0.0, 1.0)
        return maxZeroVelocityNoiseStandardDeviation -
                (maxZeroVelocityNoiseStandardDeviation - minZeroVelocityNoiseStandardDeviation) * c
    }

    /**
     * Factor that multiplies a zero-update noise standard deviation for a given sample interval:
     * `k = sqrt(τ_ref / τ)`, so that `R = σ² τ_ref / τ`.
     *
     * A zero update is applied on every sample of a rest. With a fixed `R` a sensor at 500 Hz
     * would weigh the same second of rest ten times more than one at 50 Hz, and the covariance
     * would shrink as if those samples were independent. Scaling `R` with `1 / τ` treats the
     * residual motion as a white noise of constant power spectral density `σ² τ_ref`, as the
     * system noise is, so the correction per second does not depend on the rate. At the reference
     * interval the factor is 1.
     *
     * @param timeInterval sample interval `τ` in seconds.
     * @return the factor `k`, unitless; 1 when [timeInterval] is not finite and positive.
     */
    fun zeroUpdateNoiseScale(timeInterval: Double): Double =
        if (timeInterval.isFinite() && timeInterval > 0.0) {
            sqrt(zeroUpdateReferenceInterval / timeInterval)
        } else {
            1.0
        }

    /**
     * Gate confidence of the position fixes of a profile: the override of [positionFixProfiles] or [positionFixGateConfidence].
     *
     * @param profile profile of the fix, 0 for the default one.
     * @return the confidence, strictly between 0 and 1.
     */
    internal fun positionFixGateConfidenceOf(profile: Int): Double =
        positionFixProfileOf(profile)?.positionFixGateConfidence ?: positionFixGateConfidence

    /**
     * Gate action of the position fixes of a profile: the override of [positionFixProfiles] or [positionFixGateAction].
     *
     * @param profile profile of the fix, 0 for the default one.
     * @return the action.
     */
    internal fun positionFixGateActionOf(profile: Int): PositionFixGateAction =
        positionFixProfileOf(profile)?.positionFixGateAction ?: positionFixGateAction

    /**
     * Re-initialisation count of the position fixes of a profile: the override of [positionFixProfiles] or [positionFixReinitialisationCount].
     *
     * @param profile profile of the fix, 0 for the default one.
     * @return the count, 0 if disabled.
     */
    internal fun positionFixReinitialisationCountOf(profile: Int): Int =
        positionFixProfileOf(profile)?.positionFixReinitialisationCount ?: positionFixReinitialisationCount

    /**
     * Noise inflation of the position fixes of a profile: the override of [positionFixProfiles] or [positionFixNoiseInflation].
     *
     * @param profile profile of the fix, 0 for the default one.
     * @return the factor, unitless.
     */
    internal fun positionFixNoiseInflationOf(profile: Int): Double =
        positionFixProfileOf(profile)?.positionFixNoiseInflation ?: positionFixNoiseInflation

    /**
     * Minimum interval of the position fixes of a profile: the override of [positionFixProfiles] or [minPositionFixIntervalSeconds].
     *
     * @param profile profile of the fix, 0 for the default one.
     * @return the interval, in seconds.
     */
    internal fun minPositionFixIntervalSecondsOf(profile: Int): Double =
        positionFixProfileOf(profile)?.minPositionFixIntervalSeconds ?: minPositionFixIntervalSeconds

    /**
     * Gets the override element of a profile.
     *
     * @param profile profile of a range, 0 for the default one.
     * @return the element of [rangeProfiles], or `null` for profile 0 or a profile without element.
     */
    private fun profileOf(profile: Int): RangeProfileSettings? =
        if (profile >= 1 && profile <= rangeProfiles.size) rangeProfiles[profile - 1] else null

    /**
     * Gets the position fix override element of a profile.
     *
     * @param profile profile of a fix, 0 for the default one.
     * @return the element of [positionFixProfiles], or `null` for profile 0 or a profile without element.
     */
    private fun positionFixProfileOf(profile: Int): PositionFixProfileSettings? =
        if (profile >= 1 && profile <= positionFixProfiles.size) positionFixProfiles[profile - 1] else null

    /**
     * Default values of every setting, used by the primary constructor when a value is not given,
     * and the factories that compute the white-noise PSDs from measured noise (`S = σ² τ_i`).
     */
    companion object {
        /**
         * Default PSD of the gyroscope white noise `S_rg`: 1e-7 rad²/s.
         *
         * Its square root, 3.2e-4 rad/√s (0.018 °/√s, about 1.1 °/√h), is the angle random walk.
         * By eq. 14.83 it corresponds to a noise of 4.5e-3 rad/s per sample at 200 Hz. It is the
         * same value as the attitude Kalman filter of this library uses and is a few times larger
         * than the noise density of a phone gyroscope at rest, to leave room for vibration and
         * unmodelled errors.
         */
        const val DEFAULT_GYROSCOPE_NOISE_PSD = 1e-7

        /**
         * Default PSD of the accelerometer white noise `S_ra`: 1e-5 m²/s³.
         *
         * Its square root, 3.2e-3 m/s^1.5 (about 320 µg/√Hz), is the velocity random walk. By
         * eq. 14.83 it corresponds to a noise of 0.045 m/s² per sample at 200 Hz. It is a few
         * times larger than the noise density of a phone accelerometer at rest, to leave room for
         * vibration and unmodelled errors.
         */
        const val DEFAULT_ACCELEROMETER_NOISE_PSD = 1e-5

        /**
         * Default PSD of the accelerometer bias variation `S_bad`: 1e-6 m²/s⁵.
         *
         * By eq. 14.84 (`S_bad = σ_bad² / τ_bad`) it corresponds to a bias that changes by
         * 0.01 m/s² (about 1 mg) in 100 s, or 1e-3 m/s² in one second.
         */
        const val DEFAULT_ACCELEROMETER_BIAS_PSD = 1e-6

        /**
         * Default PSD of the gyroscope bias variation `S_bgd`: 1e-8 rad²/s³.
         *
         * By eq. 14.84 (`S_bgd = σ_bgd² / τ_bgd`) it corresponds to a bias that changes by
         * 1e-3 rad/s (0.057 °/s) in 100 s, or 1e-4 rad/s in one second, which follows the thermal
         * drift of a phone gyroscope. It is the same value as the attitude Kalman filter of this
         * library uses.
         */
        const val DEFAULT_GYROSCOPE_BIAS_PSD = 1e-8

        /**
         * Default initial standard deviation of the attitude error: 0.05 rad (2.9°) per axis.
         */
        const val DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION = 0.05

        /**
         * Default initial standard deviation of the velocity error: 0.1 m/s per axis.
         */
        const val DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION = 0.1

        /**
         * Default initial standard deviation of the position error: 0.01 m per axis.
         */
        const val DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION = 0.01

        /**
         * Default initial standard deviation of the accelerometer bias: 0.1 m/s² (about 10 mg)
         * per axis.
         */
        const val DEFAULT_INITIAL_ACCELEROMETER_BIAS_STANDARD_DEVIATION = 0.1

        /**
         * Default initial standard deviation of the gyroscope bias: 0.01 rad/s (0.57 °/s) per
         * axis.
         */
        const val DEFAULT_INITIAL_GYROSCOPE_BIAS_STANDARD_DEVIATION = 0.01

        /**
         * Default zero-velocity measurement noise standard deviation at full confidence:
         * 0.01 m/s per axis.
         */
        const val DEFAULT_MIN_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION = 0.01

        /**
         * Default zero-velocity measurement noise standard deviation at zero confidence:
         * 0.1 m/s per axis.
         */
        const val DEFAULT_MAX_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION = 0.1

        /**
         * Default zero position-displacement measurement noise standard deviation: 0.01 m per
         * axis.
         */
        const val DEFAULT_ZERO_POSITION_DISPLACEMENT_NOISE_STANDARD_DEVIATION = 0.01

        /**
         * Default sample interval at which the zero-update noise standard deviations apply:
         * 5 ms (200 Hz), the rate the other defaults were chosen at.
         */
        const val DEFAULT_ZERO_UPDATE_REFERENCE_INTERVAL = 0.005

        /**
         * Default confidence of the position fix gate: 0.99, an unvalidated order of magnitude.
         */
        const val DEFAULT_POSITION_FIX_GATE_CONFIDENCE = 0.99

        /**
         * Default action for a position fix that fails the gate: reject it.
         */
        val DEFAULT_POSITION_FIX_GATE_ACTION = PositionFixGateAction.REJECT

        /**
         * Default number of consecutive gate failures that triggers a reinitialisation of the
         * position: 5, an unvalidated order of magnitude (0 disables it).
         */
        const val DEFAULT_POSITION_FIX_REINITIALISATION_COUNT = 5

        /**
         * Default value of [positionFixNoiseInflation]: 1.5 (the standard deviation of every
         * position fix is multiplied by about 1.22).
         *
         * Chosen in simulation (`PositionFixScenariosTest`, sweep, December 2026): walking scenario
         * with true attitude and known alignment, fixes of 4 m per axis with a persistent
         * non-line-of-sight bias of 5 m (4 m east, 3 m north plus a correlated part of 1 m
         * and 3 s) for 9 s, seeds 1 to 10 at 50 and 200 Hz, in two cases: fixes every 3 s with
         * white error and fixes every 1 s with an error correlated over 3 s. The grid was
         * inflation 1, 1.25, 1.5, 2, 3, 4 by interval 0, 2, 2.5, 3, 4 s. A cell is consistent
         * when the mean NEES (2 degrees of freedom, every 2.3 s) of every case is not above the
         * upper 95 % bound and not below 0.9 of the lower one; among those the lowest mean RMS is
         * kept. Only inflation 1.5 with an interval of 2.5 or 3 s is consistent (NEES 1.64 to 1.70
         * with white fixes, 2.13 to 2.15 with correlated ones, bounds 1.76 to 2.26; mean RMS 5.94
         * m). With inflation 1 the NEES is 2.6 to 2.7 (white) and 3.3 to 8.2 (correlated), over
         * confident; with 2 or more it falls to 1.0 to 1.6 and below, conservative, and the RMS keeps
         * falling only because the heading and the velocity learn less from noisy fixes (not
         * because the position is better known), which is not a reason to adopt it: with 4 the
         * gate accepts every 20 m outlier tried. The effect on clean fixes is that the NEES is
         * 1.1 to 1.2 (conservative) and the fused RMS 5.0 m against 5.7 m of the fixes alone
         * every 3 s. Not measured on a device.
         */
        const val DEFAULT_POSITION_FIX_NOISE_INFLATION = 1.5

        /**
         * Default value of [minPositionFixIntervalSeconds], in seconds: 2.5.
         *
         * Chosen with [DEFAULT_POSITION_FIX_NOISE_INFLATION] in the same sweep. Fixes whose error
         * is correlated over 3 s and arrive every 1 s are applied every third one, which with
         * the inflation of 1.5 brings their NEES from 5.6 (not skipping) to 2.1 (inside the 95 %
         * bounds); 2.5 and 3 s give identical results, and 2.5 leaves 0.5 s of margin for a
         * source of one fix every 3 s, which an interval of 3 s would skip at random when its
         * timestamps jitter. An interval above the period of the source throws fixes away
         * (4 s over fixes every 3 s halves them and the RMS grows from 5.9 to 7.2 m); it is
         * only meaningful for sources that deliver faster than their errors decorrelate. Not
         * measured on a device.
         */
        const val DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS = 2.5

        /**
         * Default value of [rangeUpdateMode]: [RangeUpdateMode.FIXES], the behaviour before ranges existed.
         */
        val DEFAULT_RANGE_UPDATE_MODE = RangeUpdateMode.FIXES

        /**
         * Default confidence of the range gate: 0.999 (about 3.29 sigma for one degree of freedom).
         *
         * Chosen with [DEFAULT_POSITIVE_RANGE_INNOVATION_INFLATION], [DEFAULT_RANGE_NOISE_INFLATION] and
         * [DEFAULT_RANGE_GATE_ACTION] in one sweep (`RangeScenariosTest`, 96 cells over ranges with drawn offsets,
         * an obstruction, both, outliers and clean ranges with the true attitude, and over the Kalman and the
         * complementary attitude with and without offsets, 10 seeds): the lowest mean fused horizontal RMS
         * (1.229 m) among the cells that are not over-confident in any scenario, whose largest NEES reaches 90 %
         * of the lower 95 % bound and whose clean ranges are better than the fixes alone. Unvalidated on a device.
         */
        const val DEFAULT_RANGE_GATE_CONFIDENCE = 0.999

        /**
         * Default action for a range that fails the gate: reject it.
         */
        val DEFAULT_RANGE_GATE_ACTION = PositionFixGateAction.REJECT

        /**
         * Default value of [positiveRangeInnovationInflation]: 3 (a standard deviation 1.7 times larger). A range
         * longer than predicted is more likely to come from a reflected path, and an uncalibrated access point
         * adds an offset of 0.5 to 2 m to every range, which the reported standard deviation (0.75 m) does not
         * include.
         *
         * Chosen by the sweep of [DEFAULT_RANGE_GATE_CONFIDENCE], for ranges whose offsets are not estimated
         * ([DEFAULT_RANGE_OFFSET_MODEL]). A larger value gives more weight to the inertial sensors, which is
         * worse with an estimated attitude. With the offset states the sweep chooses 2 (see
         * [DEFAULT_RANGE_OFFSET_MODEL]).
         */
        const val DEFAULT_POSITIVE_RANGE_INNOVATION_INFLATION = 3.0

        /**
         * Default value of [minRangeDistanceMeters]: 0.05 m, the same bound the external measurement
         * pipeline uses to reject ranges, so a smaller value has no effect.
         *
         * Although the position uncertainty is larger than this, a larger minimum brings no benefit in simulation
         * (`RangeScenariosTest`, three access points 10 cm beside the path): the fused RMS is 0.62 m with 0.05, 0.5,
         * 1 and 2 m. Not measured on a device.
         */
        const val DEFAULT_MIN_RANGE_DISTANCE_METERS = 0.05

        /**
         * Default value of [rangeNoiseInflation]: 2.5 (a standard deviation 1.6 times larger than the reported one).
         *
         * Chosen by the sweep of [DEFAULT_RANGE_GATE_CONFIDENCE]: with the reported standard deviation the
         * covariance of ranges with an obstruction and unmodelled offsets is over-confident (NEES 4.2 against the
         * upper bound of 2.26); with 2.5 it is 1.89. With the offset states the sweep chooses 2.
         */
        const val DEFAULT_RANGE_NOISE_INFLATION = 2.5

        /**
         * Default value of [maxRangeOffsetSlots]: 8 access points.
         *
         * With fewer slots than access points in range the least recently used offset is recycled and has to
         * be learnt again: with 5 access points and 4 slots the fused RMS is 1.11 m against 0.82 m with 8. Each
         * slot adds one row to the joint covariance.
         */
        const val DEFAULT_MAX_RANGE_OFFSET_SLOTS = 8

        /**
         * Default value of [rangeOffsetModel]: [RangeOffsetModel.NONE] (offsets are not estimated, so that nothing
         * changes for a caller that does not ask for it).
         *
         * The sweep of [DEFAULT_RANGE_OFFSET_INITIAL_SD] prefers [RangeOffsetModel.GAUSS_MARKOV] over
         * [RangeOffsetModel.RANDOM_CONSTANT] by a small margin (mean fused RMS 0.994 against 0.998 m): enable it for access points that have not been calibrated, together with
         * `positiveRangeInnovationInflation = 2`, `rangeNoiseInflation = 2` and at least as many slots as access
         * points in range. Then 1.5 m of offset in one access point is estimated with an error of 0.22 m
         * rms after 60 s (9 of 10 runs within 0.3 m, the largest 0.47 m) and the fused RMS falls from
         * 0.96 to 0.77 m.
         */
        val DEFAULT_RANGE_OFFSET_MODEL = RangeOffsetModel.NONE

        /**
         * Default value of [rangeOffsetInitialSd]: 3 m, a weak prior (the offsets of the simulation are in
         * 0.5 to 2 m).
         *
         * Chosen with [DEFAULT_RANGE_OFFSET_PROCESS_NOISE] and [DEFAULT_RANGE_OFFSET_TIME_CONSTANT_SECONDS] in a
         * sweep (`RangeScenariosTest`, 48 cells over ten scenarios with offsets, an obstruction, outliers and the
         * Kalman and complementary attitudes, with the inflations recommended with the offset states, 10 seeds):
         * the lowest mean fused RMS (0.994 m) among the cells that are not over-confident and whose largest NEES
         * reaches 90 % of the lower bound. The sweep is flat: the consistent cells are within 1 % of each other.
         */
        const val DEFAULT_RANGE_OFFSET_INITIAL_SD = 3.0

        /**
         * Default value of [rangeOffsetProcessNoise]: 0.01 m²/s (an offset that wanders by about 10 cm in 1 s).
         *
         * Chosen in the sweep of [DEFAULT_RANGE_OFFSET_INITIAL_SD], which hardly tells it from 1e-8 (a constant
         * offset): the mean fused RMS is 0.994 and 0.995 m. Not measured on a device.
         */
        const val DEFAULT_RANGE_OFFSET_PROCESS_NOISE = 1e-2

        /**
         * Default value of [rangeOffsetTimeConstantSeconds]: 300 s.
         *
         * Chosen in the sweep of [DEFAULT_RANGE_OFFSET_INITIAL_SD] among 300, 600 and 1200 s: the mean fused RMS is
         * 0.994, 0.998 and 0.999 m. 300 s is the lowest value of the grid. Used by [RangeOffsetModel.GAUSS_MARKOV]
         * only. Not measured on a device.
         */
        const val DEFAULT_RANGE_OFFSET_TIME_CONSTANT_SECONDS = 300.0

        /**
         * Default value of [rangeReinitialisationCount]: 4.
         *
         * In simulation (`RangeScenariosTest`, start 15 m away from the truth) the fused RMS of 60 s is 2.6 to
         * 2.9 m with 4 and 6.9 to 11.0 m without re-initialisation; ranges with noise, offsets, obstructions or 5 %
         * of outliers never trigger it. Not measured on a device.
         */
        const val DEFAULT_RANGE_REINITIALISATION_COUNT = 4

        /**
         * Default value of [rangeAccelerationNoisePsd]: 0.4 m²/s³, the order of an acceleration error of 0.5 m/s²
         * (3 degrees of tilt) correlated over 1 s.
         *
         * Without it the velocity is trusted to about 0.2 m/s after a stop while the error of the attitude source
         * drives it 2 to 3 m/s away, until the gate drops the good ranges and the position is lost. In simulation
         * (`RangeScenariosTest`) the fused RMS with the Kalman attitude at 50 Hz goes from 5.6 to 1.3 m and with the
         * complementary one from 2.8 to 0.9 m. The price is paid with a good attitude: from 0.54 to 0.68 m with the
         * true one, and a larger error when a single access point is visible (3.9 m against 1.8 m). Use 0 when the
         * attitude is known to be accurate. Not measured on a device.
         */
        const val DEFAULT_RANGE_ACCELERATION_NOISE_PSD = 0.4

        /**
         * Default value of [floorHeightNoiseStandardDeviation]: 0.2 m, the order of the vertical excursion of a phone
         * held in the hand while walking on one floor, so the constraint bounds the drift without fighting the real
         * motion. Unvalidated, simulation only; not measured on a device.
         */
        const val DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION = 0.2

        /**
         * Default value of [floorVerticalVelocityNoiseStandardDeviation]: 0.05 m/s, the order of the vertical speed
         * of a hand that carries the device on one floor (0.2 m excursion at about 0.25 Hz). Unvalidated.
         */
        const val DEFAULT_FLOOR_VERTICAL_VELOCITY_NOISE_STANDARD_DEVIATION = 0.05

        /**
         * Default value of [floorGateConfidence]: 0.99, the same level as the position fixes, which rejects about 1%
         * of consistent height updates (a gate of one degree of freedom at about 2.6 sigma). Unvalidated.
         */
        const val DEFAULT_FLOOR_GATE_CONFIDENCE = 0.99

        /**
         * Default value of [floorChangeVelocityThresholdMetersPerSecond]: 0.3 m/s, above the vertical speed of a hand
         * on one floor and below that of walking up stairs (about 0.2 to 0.5 m/s) and of a lift (0.5 m/s or more) when
         * filtered over [floorChangeWindowSeconds]. Unvalidated.
         */
        const val DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND = 0.3

        /**
         * Default value of [floorChangeHeightThresholdMeters]: 0.5 m, larger than the excursion of a hand and smaller
         * than a flight of stairs (about 3 m), so a height that departs this much from the reference is not the same
         * floor. Unvalidated.
         */
        const val DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS = 0.5

        /**
         * Default value of [floorChangeWindowSeconds]: 2 s, longer than a hand oscillation (a few tenths of a
         * second to a second) so it averages out, and short enough to react within the first steps of a flight of
         * stairs. Unvalidated.
         */
        const val DEFAULT_FLOOR_CHANGE_WINDOW_SECONDS = 2.0

        /**
         * Default value of [floorChangeSettleSeconds]: 1 s without a floor-change condition before the constraint
         * resumes, so a pause on a landing does not re-anchor it. Unvalidated.
         */
        const val DEFAULT_FLOOR_CHANGE_SETTLE_SECONDS = 1.0

        /**
         * Number of axes of a sensor triad.
         */
        private const val AXES = 3

        /**
         * PSD of a white noise from the standard deviation of one sample and the interval between
         * samples:
         *
         * `S = σ² τ_i` (Groves eq. 14.83)
         *
         * The result does not depend on the sample rate for a white noise: sampling faster gives
         * a proportionally larger variance per sample.
         *
         * @param noiseStandardDeviation standard deviation `σ` of the noise of one sample, in the
         * unit of the sensor (m/s² for the accelerometer, rad/s for the gyroscope).
         * @param timeInterval interval `τ_i` between successive samples, in seconds.
         * @return PSD in the squared unit of the sensor times seconds (m²/s³ for the
         * accelerometer, rad²/s for the gyroscope).
         * @throws IllegalArgumentException if [noiseStandardDeviation] is negative or not finite,
         * or [timeInterval] is not strictly positive or not finite.
         */
        fun noisePsd(noiseStandardDeviation: Double, timeInterval: Double): Double {
            requireNonNegative(noiseStandardDeviation, "noiseStandardDeviation")
            requirePositive(timeInterval, "timeInterval")
            return noiseStandardDeviation * noiseStandardDeviation * timeInterval
        }

        /**
         * Builds settings whose white-noise PSDs come from measured noise standard deviations,
         * using `S = σ² τ_i` (Groves eq. 14.83, see [noisePsd]). Every other value is copied from
         * [base].
         *
         * Noise measured with the device at rest does not include vibration or hand tremor, which
         * Groves §14.2.6 says can increase the effective noise significantly; enlarge the result
         * with [copy] if the filter turns out to be overconfident.
         *
         * @param accelerometerNoiseStandardDeviation standard deviation of the accelerometer noise
         * of one sample, in m/s².
         * @param accelerometerTimeInterval interval between accelerometer samples, in seconds.
         * @param gyroscopeNoiseStandardDeviation standard deviation of the gyroscope noise of one
         * sample, in rad/s.
         * @param gyroscopeTimeInterval interval between gyroscope samples, in seconds.
         * @param base settings that provide every value other than the two white-noise PSDs.
         * Defaults to the consumer-grade defaults.
         * @return a copy of [base] with [accelerometerNoisePsd] and [gyroscopeNoisePsd] replaced.
         * @throws IllegalArgumentException if a standard deviation is negative or not finite, or
         * a time interval is not strictly positive or not finite.
         */
        fun fromNoiseStandardDeviations(
            accelerometerNoiseStandardDeviation: Double,
            accelerometerTimeInterval: Double,
            gyroscopeNoiseStandardDeviation: Double,
            gyroscopeTimeInterval: Double,
            base: PoseFilterSettings = PoseFilterSettings()
        ): PoseFilterSettings = base.copy(
            accelerometerNoisePsd = noisePsd(
                accelerometerNoiseStandardDeviation,
                accelerometerTimeInterval
            ),
            gyroscopeNoisePsd = noisePsd(gyroscopeNoiseStandardDeviation, gyroscopeTimeInterval)
        )

        /**
         * Builds settings whose white-noise PSDs come from two completed noise estimations made
         * with the device at rest. Every other value is copied from [base].
         *
         * For each sensor the variance `σ²` is the mean of the variances of the three axes
         * (`varianceX`, `varianceY`, `varianceZ`), because the filter assumes the same noise on
         * every axis, and `τ_i` is the `averageTimeInterval` measured by that estimator, so
         * `S = σ² τ_i` (Groves eq. 14.83). See [fromNoiseStandardDeviations] for the caveat about
         * vibration.
         *
         * @param accelerometerNoiseEstimator completed accelerometer noise estimation.
         * @param gyroscopeNoiseEstimator completed gyroscope noise estimation.
         * @param base settings that provide every value other than the two white-noise PSDs.
         * Defaults to the consumer-grade defaults.
         * @return a copy of [base] with [accelerometerNoisePsd] and [gyroscopeNoisePsd] replaced.
         * @throws IllegalStateException if an estimator has no result available yet
         * (`resultAvailable` is false) or its result was flagged as unreliable
         * (`resultUnreliable` is true).
         * @throws IllegalArgumentException if an estimated variance is negative or not finite, or
         * an estimated time interval is not strictly positive or not finite.
         */
        fun fromNoiseEstimators(
            accelerometerNoiseEstimator: AccelerometerNoiseEstimator,
            gyroscopeNoiseEstimator: GyroscopeNoiseEstimator,
            base: PoseFilterSettings = PoseFilterSettings()
        ): PoseFilterSettings = base.copy(
            accelerometerNoisePsd = estimatedNoisePsd(accelerometerNoiseEstimator, "accelerometer"),
            gyroscopeNoisePsd = estimatedNoisePsd(gyroscopeNoiseEstimator, "gyroscope")
        )

        /**
         * Builds settings whose accelerometer white-noise PSD comes from a completed noise
         * estimation made with the device at rest. Every other value, the gyroscope noise PSD
         * included, is copied from [base]. See [fromNoiseEstimators].
         *
         * @param accelerometerNoiseEstimator completed accelerometer noise estimation.
         * @param base settings that provide every value other than [accelerometerNoisePsd].
         * Defaults to the consumer-grade defaults.
         * @return a copy of [base] with [accelerometerNoisePsd] replaced.
         * @throws IllegalStateException if the estimator has no result available yet or its
         * result was flagged as unreliable.
         * @throws IllegalArgumentException if an estimated variance is negative or not finite, or
         * the estimated time interval is not strictly positive or not finite.
         */
        fun fromAccelerometerNoiseEstimator(
            accelerometerNoiseEstimator: AccelerometerNoiseEstimator,
            base: PoseFilterSettings = PoseFilterSettings()
        ): PoseFilterSettings = base.copy(
            accelerometerNoisePsd = estimatedNoisePsd(accelerometerNoiseEstimator, "accelerometer")
        )

        /**
         * Builds settings whose gyroscope white-noise PSD comes from a completed noise estimation
         * made with the device at rest. Every other value, the accelerometer noise PSD included,
         * is copied from [base]. See [fromNoiseEstimators].
         *
         * @param gyroscopeNoiseEstimator completed gyroscope noise estimation.
         * @param base settings that provide every value other than [gyroscopeNoisePsd]. Defaults
         * to the consumer-grade defaults.
         * @return a copy of [base] with [gyroscopeNoisePsd] replaced.
         * @throws IllegalStateException if the estimator has no result available yet or its
         * result was flagged as unreliable.
         * @throws IllegalArgumentException if an estimated variance is negative or not finite, or
         * the estimated time interval is not strictly positive or not finite.
         */
        fun fromGyroscopeNoiseEstimator(
            gyroscopeNoiseEstimator: GyroscopeNoiseEstimator,
            base: PoseFilterSettings = PoseFilterSettings()
        ): PoseFilterSettings = base.copy(
            gyroscopeNoisePsd = estimatedNoisePsd(gyroscopeNoiseEstimator, "gyroscope")
        )

        /**
         * Computes `S = σ² τ_i` (eq. 14.83) from a completed triad noise estimation, with `σ²` the
         * mean of the three axis variances and `τ_i` the average time interval between samples.
         *
         * @param estimator completed noise estimator.
         * @param sensorName name of the sensor used in error messages.
         * @return noise PSD in the squared unit of the sensor times seconds.
         * @throws IllegalStateException if no reliable result is available.
         * @throws IllegalArgumentException if an estimated value is out of range.
         */
        private fun estimatedNoisePsd(
            estimator: AccumulatedTriadEstimator<*, *, *, *, *, *, *>,
            sensorName: String
        ): Double {
            check(estimator.resultAvailable) {
                "$sensorName noise estimator has no result available"
            }
            check(!estimator.resultUnreliable) {
                "$sensorName noise estimator result is unreliable"
            }
            val varianceX = checkNotNull(estimator.varianceX) { "$sensorName varianceX is missing" }
            val varianceY = checkNotNull(estimator.varianceY) { "$sensorName varianceY is missing" }
            val varianceZ = checkNotNull(estimator.varianceZ) { "$sensorName varianceZ is missing" }
            val timeInterval = checkNotNull(estimator.averageTimeInterval) {
                "$sensorName averageTimeInterval is missing"
            }
            requireNonNegative(varianceX, "$sensorName varianceX")
            requireNonNegative(varianceY, "$sensorName varianceY")
            requireNonNegative(varianceZ, "$sensorName varianceZ")
            requirePositive(timeInterval, "$sensorName averageTimeInterval")
            return (varianceX + varianceY + varianceZ) / AXES * timeInterval
        }

        /**
         * Requires a finite value greater than or equal to zero.
         *
         * @param value value to check.
         * @param name name of the value used in the error message.
         * @throws IllegalArgumentException if the value is negative, NaN or infinite.
         */
        private fun requireNonNegative(value: Double, name: String) {
            require(value.isFinite() && value >= 0.0) {
                "$name must be finite and not negative, but was $value"
            }
        }

        /**
         * Requires a finite value strictly greater than zero.
         *
         * @param value value to check.
         * @param name name of the value used in the error message.
         * @throws IllegalArgumentException if the value is zero, negative, NaN or infinite.
         */
        private fun requirePositive(value: Double, name: String) {
            require(value.isFinite() && value > 0.0) {
                "$name must be finite and positive, but was $value"
            }
        }
    }
}

/**
 * Action taken on a position fix that fails the chi-square gate of [PoseFilterSettings].
 */
enum class PositionFixGateAction {
    /**
     * The fix is dropped and the filter state is not modified.
     */
    REJECT,

    /**
     * The fix is applied with its noise covariance `R` multiplied by `d² / k²`, where `d²` is the
     * normalised innovation squared of the fix and `k²` the squared gate threshold, so the update
     * is applied at the edge of the gate (covariance scaling, Groves 17.3.1).
     */
    INFLATE
}

/**
 * Which external measurements the built-in updater of `LocalPoseProcessor` applies to the pose filter.
 */
enum class RangeUpdateMode {
    /**
     * Only position fixes are applied; ranges are ignored.
     */
    FIXES,

    /**
     * Only ranges are applied; position fixes are still used by the alignment fit but not applied.
     */
    RANGES,

    /**
     * Both are applied. The information is counted twice when the fixes are computed from the same ranges.
     */
    BOTH
}

/**
 * Model of the offset (systematic range error) of one access point estimated by the pose filter.
 */
enum class RangeOffsetModel {
    /**
     * The offset is not estimated.
     */
    NONE,

    /**
     * The offset is constant in time, driven only by [PoseFilterSettings.rangeOffsetProcessNoise].
     */
    RANDOM_CONSTANT,

    /**
     * The offset is a first-order Gauss-Markov process with time constant
     * [PoseFilterSettings.rangeOffsetTimeConstantSeconds].
     */
    GAUSS_MARKOV
}
