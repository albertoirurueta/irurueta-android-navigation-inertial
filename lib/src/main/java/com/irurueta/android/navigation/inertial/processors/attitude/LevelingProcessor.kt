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

package com.irurueta.android.navigation.inertial.processors.attitude

import com.irurueta.navigation.inertial.estimators.LevelingEstimator

/**
 * Estimates the leveling of the device (roll and pitch angles) from the gravity component of the
 * specific force.
 *
 * With the gravity vector `(gx, gy, gz)` expressed in the body frame with NED axes, the angles
 * are those of the upstream `LevelingEstimator` of irurueta-navigation-inertial (Groves,
 * eq. 5.101):
 *
 * ```
 * roll  = atan2(-gy, -gz)
 * pitch = atan(gx / sqrt(gy² + gz²))
 * ```
 *
 * Roll covers `(-π, π]` and pitch `[-π/2, π/2]`. The result is stored as the body-to-navigation
 * quaternion of the Euler angles `(roll, pitch, 0)`: yaw is not estimated, because a magnetometer
 * or a gyroscope would be needed, and it is set to zero. Only ratios of the components are used,
 * so the norm of the input does not change the result.
 *
 * The equations assume that the input is gravity alone. Any linear acceleration left in it is
 * read as tilt: an error of `a` m/s² perpendicular to gravity tilts the result by about `a / g`
 * radians. The upstream equations also neglect the Earth rotation and the north component of
 * gravity (about 1 mrad).
 *
 * @param processorListener listener notified, on the calling thread, of each new leveled
 * attitude, or `null` for none.
 * @see BaseGravityProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Roll and pitch") of the
 * documentation site.
 */
class LevelingProcessor(processorListener: OnProcessedListener? = null) :
    BaseLevelingProcessor(processorListener) {

    /**
     * Computes `roll = atan2(-gy, -gz)` and `pitch = atan(gx / sqrt(gy² + gz²))` from the
     * gravity component of the specific force (for example the output of a
     * [BaseGravityProcessor]), stores the quaternion of `(roll, pitch, 0)` in [attitude] and the
     * input in [gx], [gy], [gz], and notifies [processorListener].
     *
     * A zero vector has no direction: the pitch is then not a number.
     *
     * @param gx x-coordinate of the gravity component of the specific force, in the body frame
     * with NED axes and in meters per squared second (m/s^2).
     * @param gy y-coordinate of the gravity component of the specific force, in the body frame
     * with NED axes and in meters per squared second (m/s^2).
     * @param gz z-coordinate of the gravity component of the specific force, in the body frame
     * with NED axes and in meters per squared second (m/s^2).
     */
    override fun process(gx: Double, gy: Double, gz: Double) {
        val roll = LevelingEstimator.getRoll(gy, gz)
        val pitch = LevelingEstimator.getPitch(
            gx,
            gy,
            gz
        )

        attitude.setFromEulerAngles(roll, pitch, 0.0)

        this.gx = gx
        this.gy = gy
        this.gz = gz

        processorListener?.onProcessed(this, attitude)
    }
}