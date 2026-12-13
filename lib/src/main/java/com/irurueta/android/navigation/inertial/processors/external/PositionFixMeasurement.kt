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
 * Position fix of the device in the map frame, with its uncertainty, obtained from an external
 * source (for example a Wi-Fi RTT multilateration).
 *
 * The position is expressed by [x] and [y] (map axes) in meters and, for a 3D fix, by
 * [height] in meters. A 2D fix has [height] equal to `NaN` and uses only the upper-left 2x2
 * block of [covariance]. The covariance is stored row-major in a preallocated array of 9
 * entries, in m². The class is mutable and reusable: nothing is allocated by [set] or
 * [copyFrom].
 *
 * @property timestampNs time of the fix, in nanoseconds, on the clock of the inertial sensors.
 * @property sourceId identifier of the source that produced the fix.
 * @property x first map-axis coordinate, in meters.
 * @property y second map-axis coordinate, in meters.
 * @property height height in meters, `NaN` for a 2D fix.
 * @property covariance row-major 3x3 covariance, in m². Do not replace its entries with a
 * differently sized array; use [set] or write to its entries.
 */
class PositionFixMeasurement : ExternalMeasurement {

    override var timestampNs: Long = 0L
        private set

    override var sourceId: Int = 0
        private set

    var x: Double = 0.0
        private set

    var y: Double = 0.0
        private set

    var height: Double = Double.NaN
        private set

    val covariance: DoubleArray = DoubleArray(CovarianceChecks.SIZE)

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
     * @param covariance row-major 3x3 covariance with 9 entries, copied into [covariance]; null
     * leaves the current covariance unchanged.
     * @throws IllegalArgumentException if [covariance] is not null and does not have 9 entries.
     */
    fun set(
        timestampNs: Long,
        sourceId: Int,
        x: Double,
        y: Double,
        height: Double = Double.NaN,
        covariance: DoubleArray? = null
    ) {
        if (covariance != null) {
            require(covariance.size == CovarianceChecks.SIZE) {
                "covariance must have ${CovarianceChecks.SIZE} entries"
            }
            covariance.copyInto(this.covariance)
        }
        this.timestampNs = timestampNs
        this.sourceId = sourceId
        this.x = x
        this.y = y
        this.height = height
    }

    /**
     * Copies all the values of another fix into this one.
     *
     * @param other fix to copy from.
     */
    fun copyFrom(other: PositionFixMeasurement) {
        timestampNs = other.timestampNs
        sourceId = other.sourceId
        x = other.x
        y = other.y
        height = other.height
        other.covariance.copyInto(covariance)
    }

    /**
     * Checks that the fix can be used: [x] and [y] are finite, [height] is finite or `NaN`, and
     * the relevant block of [covariance] (2x2 for a 2D fix, 3x3 otherwise) is finite, symmetric,
     * positive semi-definite and has a strictly positive diagonal.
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
}
