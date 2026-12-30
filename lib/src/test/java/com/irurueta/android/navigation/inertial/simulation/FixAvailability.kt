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

package com.irurueta.android.navigation.inertial.simulation

import kotlin.math.cos
import kotlin.math.sin

/**
 * Where and how well the synthetic position fixes of [PositionFixSimulator.synthetic] are
 * obtained, as a function of the time and the true position of the device. It describes, for
 * example, a place without signal or one where the fixes are degraded.
 */
fun interface FixAvailability {

    /**
     * Gets the condition of the fix of an instant.
     *
     * @param timeSeconds time of the trajectory, in seconds.
     * @param truePositionMap true position `[x, y, height above the floor]` in the map frame, in
     * meters.
     * @return condition of the fix.
     */
    fun conditionAt(timeSeconds: Double, truePositionMap: DoubleArray): FixCondition

    companion object {
        /** A fix is always obtained, with its nominal error and reported accuracy. */
        val ALWAYS = FixAvailability { _, _ -> FixCondition(available = true) }
    }
}

/**
 * Condition of one synthetic position fix.
 *
 * @property available whether the fix is obtained at all.
 * @property errorFactor factor applied to the real error of the fix. Positive.
 * @property reportedAccuracyFactor factor applied to the reported standard deviation of the fix.
 * Positive. A factor smaller than [errorFactor] gives a fix that reports a better accuracy than it
 * has.
 * @throws IllegalArgumentException if a factor is not finite and positive.
 */
class FixCondition(
    val available: Boolean,
    val errorFactor: Double = 1.0,
    val reportedAccuracyFactor: Double = 1.0
) {
    init {
        require(errorFactor.isFinite() && errorFactor > 0.0) {
            "errorFactor must be finite and positive"
        }
        require(reportedAccuracyFactor.isFinite() && reportedAccuracyFactor > 0.0) {
            "reportedAccuracyFactor must be finite and positive"
        }
    }
}

/**
 * Offset between the coordinates a source of fixes reports and the map frame: an error of the
 * origin and of the bearing of the geo-reference of the map. A position `p` is reported as
 *
 * ```
 * p' = Rz(rotation) p + (x, y, 0)
 * ```
 *
 * with `Rz` the rotation about the vertical axis through the map origin, from the x axis of the
 * map towards its y axis. The height is not changed.
 *
 * @property xMeters offset along the x axis of the map, in meters.
 * @property yMeters offset along the y axis of the map, in meters.
 * @property rotationRad rotation about the map origin, in radians.
 * @throws IllegalArgumentException if any value is not finite.
 */
class MapOffset(
    val xMeters: Double,
    val yMeters: Double,
    val rotationRad: Double
) {
    init {
        require(xMeters.isFinite()) { "xMeters must be finite" }
        require(yMeters.isFinite()) { "yMeters must be finite" }
        require(rotationRad.isFinite()) { "rotationRad must be finite" }
    }

    /**
     * Applies the offset to a position (see the class description).
     *
     * @param position position `[x, y, height above the floor]` in the map frame, in meters. It is
     * not modified.
     * @return new array with the reported position, in meters.
     * @throws IllegalArgumentException if [position] does not have 3 components.
     */
    fun apply(position: DoubleArray): DoubleArray {
        require(position.size == COMPONENTS) { "position must have 3 components" }
        val cosRotation = cos(rotationRad)
        val sinRotation = sin(rotationRad)
        return doubleArrayOf(
            cosRotation * position[0] - sinRotation * position[1] + xMeters,
            sinRotation * position[0] + cosRotation * position[1] + yMeters,
            position[2]
        )
    }

    companion object {
        /** No offset: positions are reported in the map frame. */
        val NONE = MapOffset(0.0, 0.0, 0.0)

        /** Number of components of a position. */
        private const val COMPONENTS = 3
    }
}
