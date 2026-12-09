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

package com.irurueta.android.navigation.inertial.processors.distance

/**
 * Configuration of the distance measurement between two marked points of the 6DoF pose.
 *
 * A distance segment starts when the caller marks a start point and ends when it marks an end
 * point. Between both the estimator can report, for the 3D and horizontal components:
 *
 * - the **straight-line distance** `‖p_E − p_S‖` between both points ([straightLineEnabled]);
 * - the **path length** travelled, `∫ ‖v‖ dt` ([pathLengthEnabled]).
 *
 * **Uncertainty.** When [uncertaintyEnabled] is true, the error-state Kalman filter of the pose is
 * augmented with clones of the position at the marked points (and a path length state), so that
 * the variance of the distance accounts for the cross-covariance between the points: the
 * errors common to both points (for example a slowly varying bias) cancel in the difference,
 * which a pair of independent position variances cannot represent. The price is extra covariance
 * columns, see [augmentedColumnCount]: each column makes every propagation and update of the
 * filter more expensive. When [uncertaintyEnabled] is false no augmentation exists, the distance
 * and path length are plain integrals of the nominal state, and their variances and standard
 * deviations are not available (`NaN`), so the result carries no indication of how much it can be
 * trusted.
 *
 * **Path length.** With [pathLengthInterval] equal to zero the speed is integrated on every
 * sample, which is cheap but accumulates the noise of the velocity as spurious length while the
 * device is nearly still: the speed is a norm and never negative, so noise never cancels. With a
 * positive [pathLengthInterval] the path is approximated by chords between positions sampled
 * every [pathLengthInterval] seconds (chord mode), which needs one more clone of the position
 * (three more columns when the uncertainty is requested) and underestimates the length of curved
 * motion shorter than the interval. [minimumSpeed] and [resolvedFactor] decide when a motion is
 * considered real and not noise: speeds below [minimumSpeed] do not add to the path length, and a
 * distance is reported as resolved when it exceeds [resolvedFactor] times its standard deviation.
 *
 * @property straightLineEnabled true to compute the straight-line distance between the marked
 * points. Costs six augmented columns when [uncertaintyEnabled] is true (start and end clones).
 * Default [DEFAULT_STRAIGHT_LINE_ENABLED].
 * @property pathLengthEnabled true to compute the path length. Costs one augmented column when
 * [uncertaintyEnabled] is true. Default [DEFAULT_PATH_LENGTH_ENABLED].
 * @property uncertaintyEnabled true to augment the filter and report variances and standard
 * deviations. When false they are not available (`NaN`). Default
 * [DEFAULT_UNCERTAINTY_ENABLED].
 * @property pathLengthInterval interval between the positions of the chords used for the path
 * length, in seconds. Zero integrates the speed on every sample; a positive value selects chord
 * mode. Must be finite and not negative. Default [DEFAULT_PATH_LENGTH_INTERVAL].
 * @property minimumSpeed speed below which a motion does not add to the path length, in m/s. Must
 * be finite and not negative. Default [DEFAULT_MINIMUM_SPEED].
 * @property resolvedFactor number of standard deviations that a distance must exceed to be
 * reported as resolved (distinguishable from zero). Must be finite and positive. Default
 * [DEFAULT_RESOLVED_FACTOR].
 * @property updateInterval minimum time between two notifications of the distance while a segment
 * is open, in seconds. Zero notifies on every sample. Must be finite and not negative. Default
 * [DEFAULT_UPDATE_INTERVAL].
 * @throws IllegalArgumentException if [pathLengthInterval], [minimumSpeed] or [updateInterval]
 * is negative, NaN or infinite, or if [resolvedFactor] is not finite and strictly positive.
 */
data class DistanceSettings(
    val straightLineEnabled: Boolean = DEFAULT_STRAIGHT_LINE_ENABLED,
    val pathLengthEnabled: Boolean = DEFAULT_PATH_LENGTH_ENABLED,
    val uncertaintyEnabled: Boolean = DEFAULT_UNCERTAINTY_ENABLED,
    val pathLengthInterval: Double = DEFAULT_PATH_LENGTH_INTERVAL,
    val minimumSpeed: Double = DEFAULT_MINIMUM_SPEED,
    val resolvedFactor: Double = DEFAULT_RESOLVED_FACTOR,
    val updateInterval: Double = DEFAULT_UPDATE_INTERVAL
) {

    init {
        requireNonNegative(pathLengthInterval, "pathLengthInterval")
        requireNonNegative(minimumSpeed, "minimumSpeed")
        require(resolvedFactor.isFinite() && resolvedFactor > 0.0) {
            "resolvedFactor must be finite and positive, but was $resolvedFactor"
        }
        requireNonNegative(updateInterval, "updateInterval")
    }

    /**
     * True when the path length is computed from chords sampled every [pathLengthInterval]
     * seconds, that is, when [pathLengthInterval] is greater than zero.
     */
    val isChordMode: Boolean
        get() = pathLengthInterval > 0.0

    /**
     * True when the filter must be augmented: the uncertainty is requested and at least one of
     * the straight-line distance or the path length is enabled.
     */
    val needsAugmentation: Boolean
        get() = uncertaintyEnabled && (straightLineEnabled || pathLengthEnabled)

    /**
     * Number of columns that the augmentation adds to the filter covariance: 6 for the start and
     * end clones when [straightLineEnabled], 3 for the rolling clone when [isChordMode] and 1
     * for the path length state when [pathLengthEnabled]. Zero when [needsAugmentation] is false.
     *
     * Note that the chord clone is counted whenever [isChordMode], as in the specification of
     * the settings, even if [pathLengthEnabled] is false.
     */
    val augmentedColumnCount: Int
        get() {
            if (!needsAugmentation) {
                return 0
            }
            var count = 0
            if (straightLineEnabled) {
                count += START_END_COLUMNS
            }
            if (isChordMode) {
                count += CHORD_COLUMNS
            }
            if (pathLengthEnabled) {
                count += PATH_LENGTH_COLUMNS
            }
            return count
        }

    companion object {
        /**
         * Default value of [straightLineEnabled].
         */
        const val DEFAULT_STRAIGHT_LINE_ENABLED = true

        /**
         * Default value of [pathLengthEnabled].
         */
        const val DEFAULT_PATH_LENGTH_ENABLED = true

        /**
         * Default value of [uncertaintyEnabled].
         */
        const val DEFAULT_UNCERTAINTY_ENABLED = true

        /**
         * Default value of [pathLengthInterval], in seconds.
         */
        const val DEFAULT_PATH_LENGTH_INTERVAL = 0.1

        /**
         * Default value of [minimumSpeed], in m/s. Simulated with `TYPICAL_PHONE` (200 Hz), a
         * rest (with and without hand tremor) adds 0.1 to 0.4 mm of path length for every value
         * from 0 to 0.05 m/s, because the zero updates already hold the velocity at zero; what
         * decides the value is the bias of slow moves: 0.05 m/s discards the slow start and end
         * of a 3 s move (path 1.1 cm, 1.3%, short), 0.01 m/s limits it to 0.1 to 0.25 cm.
         */
        const val DEFAULT_MINIMUM_SPEED = 0.01

        /**
         * Default value of [resolvedFactor].
         */
        const val DEFAULT_RESOLVED_FACTOR = 3.0

        /**
         * Default value of [updateInterval], in seconds.
         */
        const val DEFAULT_UPDATE_INTERVAL = 0.1

        /**
         * Columns of the start and end clones of the position.
         */
        private const val START_END_COLUMNS = 6

        /**
         * Columns of the rolling clone of the position used by the chord mode.
         */
        private const val CHORD_COLUMNS = 3

        /**
         * Columns of the path length state.
         */
        private const val PATH_LENGTH_COLUMNS = 1

        /**
         * Requires a finite value that is not negative.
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
    }
}
