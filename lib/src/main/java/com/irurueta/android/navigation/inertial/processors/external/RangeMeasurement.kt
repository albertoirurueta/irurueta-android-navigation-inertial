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
 * Distance from the device to a located point (for example a Wi-Fi RTT access point) whose
 * position in the map frame is known.
 *
 * The located point is given by [x] and [y] (map axes) and optionally [height], in meters;
 * [height] equal to `NaN` means that the point is considered in 2D. The position of the point
 * may itself be uncertain, described by [pointCovariance] (a 3x3 [Matrix] of irurueta-algebra in
 * the map axes, in m², zeros when the position is exact; the upper-left 2x2 block is used in
 * 2D). The class is mutable and reusable: nothing is allocated by [set] or [copyFrom].
 *
 * @property timestampNs time of the range, in nanoseconds, on the clock of the inertial
 * sensors.
 * @property sourceId identifier of the located point.
 * @property rangeMeters measured distance, in meters.
 * @property rangeStandardDeviation standard deviation of the measured distance, in meters.
 * @property x first map-axis coordinate of the located point, in meters.
 * @property y second map-axis coordinate of the located point, in meters.
 * @property height height of the located point in meters, `NaN` for 2D.
 * @property pointCovariance 3x3 covariance of the located point position in the map axes
 * `(x, y, height)`, in m². Use [set] or write to its elements; do not resize it.
 */
class RangeMeasurement : ExternalMeasurement {

    override var timestampNs: Long = 0L
        private set

    override var sourceId: Int = 0
        private set

    var rangeMeters: Double = 0.0
        private set

    var rangeStandardDeviation: Double = 0.0
        private set

    var x: Double = 0.0
        private set

    var y: Double = 0.0
        private set

    var height: Double = Double.NaN
        private set

    val pointCovariance: Matrix = Matrix(CovarianceChecks.ROWS, CovarianceChecks.ROWS)

    /**
     * True when the located point has no height, that is, when [height] is `NaN`.
     */
    val is2D: Boolean
        get() = height.isNaN()

    /**
     * Sets all the values of the range.
     *
     * @param timestampNs time of the range, in nanoseconds.
     * @param sourceId identifier of the located point.
     * @param rangeMeters measured distance, in meters.
     * @param rangeStandardDeviation standard deviation of the distance, in meters.
     * @param x first map-axis coordinate of the located point, in meters.
     * @param y second map-axis coordinate of the located point, in meters.
     * @param height height of the located point in meters, `NaN` for 2D.
     * @param pointCovariance 3x3 covariance, or 2x2 horizontal covariance (the rest is then set
     * to zero), copied into [pointCovariance]; null means that the position of the point is exact
     * (zeros).
     * @throws IllegalArgumentException if [pointCovariance] is not null and is neither 2x2 nor
     * 3x3.
     */
    fun set(
        timestampNs: Long,
        sourceId: Int,
        rangeMeters: Double,
        rangeStandardDeviation: Double,
        x: Double,
        y: Double,
        height: Double = Double.NaN,
        pointCovariance: Matrix? = null
    ) {
        if (pointCovariance != null) {
            CovarianceChecks.copy(pointCovariance, this.pointCovariance)
        } else {
            this.pointCovariance.initialize(0.0)
        }
        this.timestampNs = timestampNs
        this.sourceId = sourceId
        this.rangeMeters = rangeMeters
        this.rangeStandardDeviation = rangeStandardDeviation
        this.x = x
        this.y = y
        this.height = height
    }

    /**
     * Sets all the values of the range, with the covariance of the located point given as an
     * array.
     *
     * @param timestampNs time of the range, in nanoseconds.
     * @param sourceId identifier of the located point.
     * @param rangeMeters measured distance, in meters.
     * @param rangeStandardDeviation standard deviation of the distance, in meters.
     * @param x first map-axis coordinate of the located point, in meters.
     * @param y second map-axis coordinate of the located point, in meters.
     * @param height height of the located point in meters, `NaN` for 2D.
     * @param pointCovariance row-major 3x3 covariance with 9 entries, copied into
     * [pointCovariance].
     * @throws IllegalArgumentException if [pointCovariance] does not have 9 entries.
     */
    fun set(
        timestampNs: Long,
        sourceId: Int,
        rangeMeters: Double,
        rangeStandardDeviation: Double,
        x: Double,
        y: Double,
        height: Double,
        pointCovariance: DoubleArray
    ) {
        require(pointCovariance.size == CovarianceChecks.SIZE) {
            "pointCovariance must have ${CovarianceChecks.SIZE} entries"
        }
        set(timestampNs, sourceId, rangeMeters, rangeStandardDeviation, x, y, height)
        CovarianceChecks.copy(pointCovariance, this.pointCovariance)
    }

    /**
     * Copies all the values of another range into this one.
     *
     * @param other range to copy from.
     */
    fun copyFrom(other: RangeMeasurement) {
        timestampNs = other.timestampNs
        sourceId = other.sourceId
        rangeMeters = other.rangeMeters
        rangeStandardDeviation = other.rangeStandardDeviation
        x = other.x
        y = other.y
        height = other.height
        pointCovariance.copyFrom(other.pointCovariance)
    }

    /**
     * Checks that the range can be used: [rangeMeters] is finite and not negative,
     * [rangeStandardDeviation] is finite and positive, [x] and [y] are finite, [height] is finite
     * or `NaN`, and the relevant block of [pointCovariance] is finite, symmetric and positive
     * semi-definite (zeros are valid).
     *
     * @return true if the range is valid.
     */
    override fun isValid(): Boolean {
        if (!rangeMeters.isFinite() || rangeMeters < 0.0) {
            return false
        }
        if (!rangeStandardDeviation.isFinite() || rangeStandardDeviation <= 0.0) {
            return false
        }
        if (!x.isFinite() || !y.isFinite()) {
            return false
        }
        if (!is2D && !height.isFinite()) {
            return false
        }
        return CovarianceChecks.isValid(pointCovariance, if (is2D) 2 else 3, false)
    }
}
