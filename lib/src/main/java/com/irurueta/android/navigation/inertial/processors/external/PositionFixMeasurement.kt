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

import com.irurueta.algebra.Matrix

/**
 * Position fix of the device in the map frame, with its uncertainty, obtained from an external
 * source (for example a Wi-Fi RTT multilateration).
 *
 * The position is expressed by [x] and [y] (map axes) in meters and, for a 3D fix, by
 * [height] in meters. A 2D fix has [height] equal to `NaN` and uses only the upper-left 2x2
 * block of [covariance]. The covariance is a preallocated 3x3 [Matrix] of irurueta-algebra, in
 * m², which is the type the position estimators of the irurueta libraries give, so it can be
 * passed on without conversion. The class is mutable and reusable: nothing is allocated by [set]
 * or [copyFrom].
 *
 * @property timestampNs time of the fix, in nanoseconds, on the clock of the inertial sensors.
 * @property sourceId identifier of the source that produced the fix.
 * @property profile number chosen by the caller to tell apart kinds of fix, 0 (default) or positive. It means nothing
 * about the technology that gave the fix. Set it with [setProfile] after [set], which resets it to 0.
 * @property x first map-axis coordinate, in meters.
 * @property y second map-axis coordinate, in meters.
 * @property height height in meters, `NaN` for a 2D fix.
 * @property covariance 3x3 covariance in the map axes `(x, y, height)`, in m². Use [set] or
 * write to its elements; do not resize it.
 */
class PositionFixMeasurement : ExternalMeasurement {

    override var timestampNs: Long = 0L
        private set

    override var sourceId: Int = 0
        private set

    var profile: Int = 0
        private set

    var x: Double = 0.0
        private set

    var y: Double = 0.0
        private set

    var height: Double = Double.NaN
        private set

    val covariance: Matrix = Matrix(CovarianceChecks.ROWS, CovarianceChecks.ROWS)

    /**
     * True when the fix has no height, that is, when [height] is `NaN`.
     */
    val is2D: Boolean
        get() = height.isNaN()

    /**
     * Sets all the values of the fix.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param x first map-axis coordinate, in meters.
     * @param y second map-axis coordinate, in meters.
     * @param height height in meters, `NaN` for a 2D fix.
     * @param covariance 3x3 covariance, or 2x2 horizontal covariance (the rest is then set to
     * zero), copied into [covariance]. It is required: a fix has no meaning without it, and a
     * reused instance must not keep the covariance of the previous fix.
     * @throws IllegalArgumentException if [covariance] is neither 2x2 nor 3x3.
     */
    fun set(
        timestampNs: Long,
        sourceId: Int,
        x: Double,
        y: Double,
        height: Double = Double.NaN,
        covariance: Matrix
    ) {
        CovarianceChecks.copy(covariance, this.covariance)
        setValues(timestampNs, sourceId, x, y, height)
    }

    /**
     * Sets the profile of the fix, after [set] (which resets it to 0).
     *
     * @param profile profile, 0 or positive.
     * @throws IllegalArgumentException if [profile] is negative.
     */
    fun setProfile(profile: Int) {
        require(profile >= 0) { "profile must not be negative" }
        this.profile = profile
    }

    /**
     * Copies all the values of another fix into this one.
     *
     * @param other fix to copy from.
     */
    fun copyFrom(other: PositionFixMeasurement) {
        timestampNs = other.timestampNs
        sourceId = other.sourceId
        profile = other.profile
        x = other.x
        y = other.y
        height = other.height
        covariance.copyFrom(other.covariance)
    }

    /**
     * Checks that the fix can be used: [x] and [y] are finite, [height] is finite or `NaN`, and
     * the relevant block of [covariance] (2x2 for a 2D fix, 3x3 otherwise) is finite, symmetric,
     * positive semi-definite and has a strictly positive diagonal. Symmetry and definiteness are
     * checked relative to the variances, as `com.irurueta.algebra.Utils.isValidCovariance` does.
     * It only reads the fix, so it can be called from any thread.
     *
     * @return true if the fix is valid.
     */
    override fun isValid(): Boolean {
        if (!x.isFinite() || !y.isFinite()) {
            return false
        }
        if (!is2D && !height.isFinite()) {
            return false
        }
        return CovarianceChecks.isValid(covariance, if (is2D) 2 else 3, true)
    }

    /**
     * Replaces the map-frame coordinates, keeping every other value. Used when the map moves
     * to a new origin ([MapMeasurementConverter]). The covariance is not changed here.
     *
     * @param x first map-axis coordinate, in meters.
     * @param y second map-axis coordinate, in meters.
     * @param height height in meters, `NaN` for a 2D measurement.
     */
    internal fun setMapCoordinates(x: Double, y: Double, height: Double) {
        this.x = x
        this.y = y
        this.height = height
    }

    /**
     * Stores the values of the fix other than its covariance.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param x first map-axis coordinate, in meters.
     * @param y second map-axis coordinate, in meters.
     * @param height height in meters, `NaN` for a 2D fix.
     */
    private fun setValues(timestampNs: Long, sourceId: Int, x: Double, y: Double, height: Double) {
        this.timestampNs = timestampNs
        this.sourceId = sourceId
        this.profile = 0
        this.x = x
        this.y = y
        this.height = height
    }
}
