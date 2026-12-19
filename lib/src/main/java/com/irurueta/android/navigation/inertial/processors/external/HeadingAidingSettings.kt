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

package com.irurueta.android.navigation.inertial.processors.external

/**
 * Configuration of the heading aiding of the 6DoF pose: the estimation of the transform between
 * the local frame of the start and the map frame ([MapAlignment]: a translation and a yaw) and
 * the correction of the heading with absolute position fixes.
 *
 * **Why.** An inertial pose starts at an arbitrary origin and, without a magnetometer, with an
 * arbitrary heading, and zero-velocity updates cannot observe the heading. Position fixes given
 * in the map frame make both observable, but only while the device moves: a yaw error rotates the
 * estimated track about a point, so it shows as a position error proportional to the distance
 * walked (the lever arm).
 *
 * **Coarse initialisation.** While the state is [HeadingAidingState.UNALIGNED] the position fixes
 * and the inertial horizontal positions at their times are kept in a buffer of
 * [initBufferCapacity] points, and a closed-form weighted 2D rigid fit (rotation and
 * translation) between both gives the alignment for any initial yaw. The fit is accepted, and the
 * state becomes [HeadingAidingState.ALIGNED], when both conditions hold:
 *
 * - the distance walked over the buffer is at least [initDistanceMeters];
 * - the predicted standard deviation of the yaw, `σ_yaw = 1 / sqrt(Σ w (ñ² + ẽ²))` with
 *   `w = 1 / σ_fix²` and `ñ, ẽ` the inertial positions centred at their weighted mean, is at
 *   most [maxInitialYawStandardDeviationRad].
 *
 * The second condition is needed because a distance alone says nothing about the accuracy: with
 * fixes of 4 m every 3 s, 8 m of walking give a yaw of about 30° to 40°. The remaining error of
 * the accepted alignment (yaw and translation) is moved to the filter covariance, and from then
 * on the filter corrects it together with the heading of the attitude source.
 *
 * **Alternatives to the coarse initialisation.** With [alignmentKnown] the alignment set by the
 * caller is trusted from the first sample, with the uncertainty given by
 * [knownYawStandardDeviationRad] and [knownPositionStandardDeviationMeters]. With
 * [useMagneticHeading] and a geo-referenced map, the yaw is the one of the true north with the
 * uncertainty [magneticHeadingStandardDeviationRad], and only the translation comes from the
 * first position fix.
 *
 * **Loss of aiding.** After [aidingTimeoutSeconds] without an accepted position fix the state is
 * [HeadingAidingState.LOST] and the heading is no longer corrected until the next accepted fix.
 *
 * **Measured accuracy, in simulation only** (a walk of 60 s with position fixes of 4 m every
 * 3 s, default values): with the true attitude the alignment is taken after 12.5 s with a yaw
 * error of 24.2° rms, and the yaw error is 19.4 to 19.8° rms at 30 s and 15.5 to 15.9° at 60 s,
 * about twice the information bound of those fixes (9.77° and 7.50°); with a Kalman attitude it
 * is 27.4 to 35.8° at 30 s and 19.0 to 29.0° at 60 s, biased and not covered by the reported
 * standard deviation (the alignment is taken with a yaw error of 35 to 48° rms and an inertial
 * track 2.3 to 6.1 m off, because the attitude filter reads the acceleration of walking as tilt).
 * The tilt pause of `LocalPoseEstimator.maxTiltCorrectionPauseSeconds` does not fix it (#81): a
 * walk that starts moving never rests before the alignment, so the pause never arms and nothing
 * changes, and a pause armed after 2 s of convergence is no better (31 to 53° rms at 30 s); shorter
 * initialisation windows ([initDistanceMeters] 6 or 4 m) give identical results, so the defaults
 * are unchanged. What does fix it in simulation is the pedestrian dead reckoning (`PedestrianSettings` of
 * `LocalPoseProcessor`): with it the Kalman attitude gives 13.4 to 16.5° rms at 30 s and 14.1 to 16.1° at
 * 60 s, covered by the reported standard deviation, as the true attitude does (at 50 Hz the position is
 * worse with it). With a complementary attitude the yaw does not converge (131 to 157° rms; 22 to
 * 26° at 30 s and 25 to 32° at 60 s only with a pause armed from the first sample, which a real
 * start does not provide), so `LocalPoseEstimator` rejects that combination with an
 * [IllegalArgumentException] at construction unless [alignmentKnown] is true (the processor itself accepts any injected
 * attitude). See `LocalPoseProcessor`.
 *
 * Every default is an unvalidated order of magnitude: none has been measured on a device.
 *
 * @property initDistanceMeters minimum distance walked over the buffered points before the coarse
 * initialisation is accepted, in metres. A larger value delays the alignment and makes it more
 * accurate. Must be finite and positive. Default [DEFAULT_INIT_DISTANCE_METERS].
 * @property maxInitialYawStandardDeviationRad maximum predicted standard deviation of the yaw of
 * the coarse initialisation for it to be accepted, in radians. A smaller value delays the
 * alignment; a larger one hands the filter an error beyond its small-angle model. Must be finite
 * and positive. Default [DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD].
 * @property initBufferCapacity number of position fixes kept for the coarse initialisation; when
 * full the oldest one is overwritten, so it also bounds the time span of the fit. Must be at
 * least [MIN_INIT_BUFFER_CAPACITY], the fewest points the fit accepts. Default
 * [DEFAULT_INIT_BUFFER_CAPACITY].
 * @property aidingTimeoutSeconds time without an accepted position fix after which the state
 * becomes [HeadingAidingState.LOST], in seconds. Must be finite and positive. Default
 * [DEFAULT_AIDING_TIMEOUT_SECONDS].
 * @property estimateHeadingDrift true to remove from the injected attitude, while the state is
 * [HeadingAidingState.ALIGNED], the heading drift rate that the filter estimates (the component
 * of its gyroscope-bias state about the vertical). When false the heading is corrected only by
 * the updates. In simulation it does not help (see [DEFAULT_ESTIMATE_HEADING_DRIFT]), and while
 * it is on a zero-velocity update can turn the heading through that bias state (about 1.3° in a
 * stop of 5 s). Default [DEFAULT_ESTIMATE_HEADING_DRIFT].
 * @property useMagneticHeading true to take the yaw of the alignment from the heading of the
 * attitude source through the geo-reference of the map (true north) instead of from the coarse
 * initialisation. It needs an attitude source that uses the magnetometer and a geo-referenced
 * map. Default [DEFAULT_USE_MAGNETIC_HEADING].
 * @property magneticHeadingStandardDeviationRad standard deviation of the yaw taken from the
 * magnetic heading when [useMagneticHeading] is true, in radians. Must be finite and positive.
 * Default [DEFAULT_MAGNETIC_HEADING_STANDARD_DEVIATION_RAD].
 * @property alignmentKnown true when the alignment set by the caller is trusted: the state starts
 * as [HeadingAidingState.ALIGNED] and there is no coarse initialisation. Default
 * [DEFAULT_ALIGNMENT_KNOWN].
 * @property knownYawStandardDeviationRad standard deviation of the yaw of the alignment given by
 * the caller when [alignmentKnown] is true, in radians. Must be finite and positive. Default
 * [DEFAULT_KNOWN_YAW_STANDARD_DEVIATION_RAD].
 * @property knownPositionStandardDeviationMeters standard deviation, per horizontal axis, of the
 * translation of the alignment given by the caller when [alignmentKnown] is true, in metres. Must
 * be finite and positive. Default [DEFAULT_KNOWN_POSITION_STANDARD_DEVIATION_METERS].
 * @throws IllegalArgumentException if [initBufferCapacity] is below [MIN_INIT_BUFFER_CAPACITY] or
 * if any distance, time or standard deviation is not finite and strictly positive.
 */
data class HeadingAidingSettings(
    val initDistanceMeters: Double = DEFAULT_INIT_DISTANCE_METERS,
    val maxInitialYawStandardDeviationRad: Double = DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD,
    val initBufferCapacity: Int = DEFAULT_INIT_BUFFER_CAPACITY,
    val aidingTimeoutSeconds: Double = DEFAULT_AIDING_TIMEOUT_SECONDS,
    val estimateHeadingDrift: Boolean = DEFAULT_ESTIMATE_HEADING_DRIFT,
    val useMagneticHeading: Boolean = DEFAULT_USE_MAGNETIC_HEADING,
    val magneticHeadingStandardDeviationRad: Double =
        DEFAULT_MAGNETIC_HEADING_STANDARD_DEVIATION_RAD,
    val alignmentKnown: Boolean = DEFAULT_ALIGNMENT_KNOWN,
    val knownYawStandardDeviationRad: Double = DEFAULT_KNOWN_YAW_STANDARD_DEVIATION_RAD,
    val knownPositionStandardDeviationMeters: Double =
        DEFAULT_KNOWN_POSITION_STANDARD_DEVIATION_METERS
) {

    init {
        requirePositive(initDistanceMeters, "initDistanceMeters")
        requirePositive(maxInitialYawStandardDeviationRad, "maxInitialYawStandardDeviationRad")
        require(initBufferCapacity >= MIN_INIT_BUFFER_CAPACITY) {
            "initBufferCapacity must be at least $MIN_INIT_BUFFER_CAPACITY, " +
                "but was $initBufferCapacity"
        }
        requirePositive(aidingTimeoutSeconds, "aidingTimeoutSeconds")
        requirePositive(
            magneticHeadingStandardDeviationRad,
            "magneticHeadingStandardDeviationRad"
        )
        requirePositive(knownYawStandardDeviationRad, "knownYawStandardDeviationRad")
        requirePositive(
            knownPositionStandardDeviationMeters,
            "knownPositionStandardDeviationMeters"
        )
    }

    /**
     * Default values of the settings, and the smallest buffer of the coarse initialisation. Each
     * default is documented with its own constant.
     */
    companion object {
        /**
         * Default value of [initDistanceMeters], in metres: the distance to walk before the
         * coarse initialisation of the alignment is accepted. With position fixes of a few metres
         * of standard deviation, 5 to 10 m is the shortest walk whose direction they can tell.
         * Unvalidated order of magnitude.
         */
        const val DEFAULT_INIT_DISTANCE_METERS = 8.0

        /**
         * Default value of [maxInitialYawStandardDeviationRad], in radians (about 29°): the
         * largest predicted yaw standard deviation with which the coarse initialisation is
         * accepted. At that size the linearisation error of the small-angle filter over a lever
         * arm of 10 m (about 1 m) is still below the noise of a Wi-Fi position fix. Unvalidated
         * order of magnitude.
         */
        const val DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD = 0.5

        /**
         * Default value of [initBufferCapacity]: the number of position fixes kept for the coarse
         * initialisation. With one fix every 1 to 3 s it spans 30 to 100 s of walking.
         * Unvalidated order of magnitude.
         */
        const val DEFAULT_INIT_BUFFER_CAPACITY = 32

        /**
         * Default value of [aidingTimeoutSeconds], in seconds: the time without an accepted
         * position fix after which the aiding is considered lost, about ten periods of a fix
         * every 3 s. Unvalidated order of magnitude.
         */
        const val DEFAULT_AIDING_TIMEOUT_SECONDS = 30.0

        /**
         * Default value of [estimateHeadingDrift]: the heading drift rate estimated by the filter
         * is not removed from the injected attitude.
         *
         * Decided in simulation (`HeadingAidingScenariosTest`, walking scenario with position
         * fixes of 4 m every 3 s, 50 to 500 Hz, 30 runs per case): removing it does not reduce
         * the yaw error at 60 s. With the true attitude and a source drift of 0, 3 and 10 °/min
         * the error is 15.7, 15.4 and 15.2° rms without the removal and 17.9, 17.5 and 16.9° with
         * it; with the Kalman attitude 23.7° and 36.8°. The differences are within the spread of
         * the runs (15° and 23°), so the default stays `false`: one minute with a heading sigma
         * above 10° is too short to observe a drift of a few degrees per minute. Not measured on
         * a device.
         */
        const val DEFAULT_ESTIMATE_HEADING_DRIFT = false

        /**
         * Default value of [useMagneticHeading]: the yaw of the alignment comes from the coarse
         * initialisation, not from the magnetic heading, which indoors is disturbed.
         */
        const val DEFAULT_USE_MAGNETIC_HEADING = false

        /**
         * Default value of [magneticHeadingStandardDeviationRad], in radians (about 20°): the
         * standard deviation given to a yaw taken from the magnetic heading, which indoors is
         * disturbed by steel and by currents. Unvalidated order of magnitude.
         */
        const val DEFAULT_MAGNETIC_HEADING_STANDARD_DEVIATION_RAD = 0.35

        /**
         * Default value of [alignmentKnown]: the alignment is not known beforehand and is
         * estimated by the coarse initialisation.
         */
        const val DEFAULT_ALIGNMENT_KNOWN = false

        /**
         * Default value of [knownYawStandardDeviationRad], in radians (about 3°): the standard
         * deviation of the yaw of an alignment given by the caller, the same as the initial
         * attitude standard deviation of the pose filter. Unvalidated order of magnitude.
         */
        const val DEFAULT_KNOWN_YAW_STANDARD_DEVIATION_RAD = 0.05

        /**
         * Default value of [knownPositionStandardDeviationMeters], in metres: the standard
         * deviation, per horizontal axis, of the translation of an alignment given by the caller,
         * for example a start point marked by hand on a floor plan. Unvalidated order of
         * magnitude.
         */
        const val DEFAULT_KNOWN_POSITION_STANDARD_DEVIATION_METERS = 1.0

        /**
         * Smallest valid [initBufferCapacity]: the rigid fit of the coarse initialisation needs
         * at least three points.
         */
        const val MIN_INIT_BUFFER_CAPACITY = 3

        /**
         * Requires a finite and strictly positive value.
         *
         * @param value value to check.
         * @param name name of the value used in the error message.
         * @throws IllegalArgumentException if the value is not finite and positive.
         */
        private fun requirePositive(value: Double, name: String) {
            require(value.isFinite() && value > 0.0) {
                "$name must be finite and positive, but was $value"
            }
        }
    }
}
