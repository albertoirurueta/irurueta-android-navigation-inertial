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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

/**
 * Settings of the boresight angle `ψ_bh`: the angle, about the vertical axis, from the heading of
 * the device to the direction in which its bearer walks, positive clockwise seen from above.
 *
 * Without estimation ([PedestrianSettings.estimateBoresight] off) the walking direction is the
 * device heading plus [initialAngle], taken as exact. With it, [initialAngle] and
 * [initialStandardDeviation] are the start of the estimation of [PedestrianCalibrator], and no step is applied to the
 * filter while the standard deviation is above [maximumStandardDeviation]: a direction that is not
 * known would pull the position to a wrong side.
 *
 * @property initialAngle initial (or fixed) `ψ_bh`, in rad. Must be finite.
 * @property initialStandardDeviation initial standard deviation of `ψ_bh`, in rad. The default is
 * π (nothing is known). Must be positive and finite.
 * @property maximumStandardDeviation largest standard deviation of `ψ_bh`, in rad, with which steps
 * are applied to the filter and the step length is calibrated. Must be positive and finite.
 * @throws IllegalArgumentException if any value is out of the range stated above.
 * @see PedestrianCalibrator
 */
data class BoresightSettings(
    val initialAngle: Double = DEFAULT_INITIAL_ANGLE,
    val initialStandardDeviation: Double = DEFAULT_INITIAL_STANDARD_DEVIATION,
    val maximumStandardDeviation: Double = DEFAULT_MAXIMUM_STANDARD_DEVIATION
) {
    init {
        require(initialAngle.isFinite()) { "initialAngle must be finite" }
        require(initialStandardDeviation.isFinite() && initialStandardDeviation > 0.0) {
            "initialStandardDeviation must be positive and finite"
        }
        require(maximumStandardDeviation.isFinite() && maximumStandardDeviation > 0.0) {
            "maximumStandardDeviation must be positive and finite"
        }
    }

    /**
     * Default values of every setting. They are orders of magnitude, not validated on a device.
     */
    companion object {
        /** Default initial angle: the device points where the person walks. */
        const val DEFAULT_INITIAL_ANGLE = 0.0

        /** Default initial standard deviation: π rad. */
        const val DEFAULT_INITIAL_STANDARD_DEVIATION = Math.PI

        /** Default largest standard deviation with which steps are used: 30 degrees, in rad. */
        const val DEFAULT_MAXIMUM_STANDARD_DEVIATION = 0.5235987756
    }
}
