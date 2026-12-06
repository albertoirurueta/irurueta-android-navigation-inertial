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

import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.AccelerationUnit

/**
 * Base class of the processors that obtain the leveling of the device (roll and pitch angles)
 * from the gravity component of the specific force.
 *
 * At rest the accelerometer only senses the reaction to gravity, whose direction in the body
 * frame depends on roll and pitch but not on yaw (Groves, section 5.6.2). A subclass implements
 * [process] to turn that vector into [attitude]; this class keeps the last processed vector
 * ([gx], [gy], [gz]) and the result. Yaw cannot be observed from gravity, so the attitude always
 * has zero yaw.
 *
 * The gravity vector is expected in the body frame with NED axes (x forward, y right, z down), as
 * produced by a [BaseGravityProcessor], and it is `-g` on the z axis when the device lies flat
 * (Groves, eq. 5.100). Instances are not thread-safe.
 *
 * @property processorListener listener notified, on the calling thread, of each new leveled
 * attitude, or `null` for none.
 * @see LevelingProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Roll and pitch") of the
 * documentation site.
 */
abstract class BaseLevelingProcessor(var processorListener: OnProcessedListener?) {

    /**
     * Last estimated leveling: body-to-navigation (NED) Hamilton quaternion built from the
     * estimated roll and pitch with zero yaw. It is the identity until the first sample is
     * processed and after [reset]. The same instance is updated in place by every call to
     * [process], so it must be copied to keep a value across samples.
     */
    var attitude = Quaternion()
        protected set

    /**
     * X-coordinate of the last processed gravity component of the specific force, in the body
     * frame with NED axes, in meters per squared second (m/s^2). Zero until the first sample is
     * processed and after [reset].
     */
    var gx: Double = 0.0
        protected set

    /**
     * Y-coordinate of the last processed gravity component of the specific force, in the body
     * frame with NED axes, in meters per squared second (m/s^2). Zero until the first sample is
     * processed and after [reset].
     */
    var gy: Double = 0.0
        protected set

    /**
     * Z-coordinate of the last processed gravity component of the specific force, in the body
     * frame with NED axes, in meters per squared second (m/s^2). Zero until the first sample is
     * processed and after [reset].
     */
    var gz: Double = 0.0
        protected set

    /**
     * Last processed gravity component of the specific force ([gx], [gy], [gz]) as a triad, in
     * the body frame with NED axes and in meters per squared second (m/s^2). A new instance is
     * allocated on every read; use [getGravity] on per-sample paths.
     */
    val gravity: AccelerationTriad
        get() = AccelerationTriad(gx, gy, gz)

    /**
     * Copies the last processed gravity component of the specific force ([gx], [gy], [gz]) into
     * the provided triad, in the body frame with NED axes, without allocating.
     *
     * @param result instance where the gravity is stored. Its unit is set to meters per squared
     * second (m/s^2).
     */
    fun getGravity(result: AccelerationTriad) {
        result.setValueCoordinatesAndUnit(gx, gy, gz, AccelerationUnit.METERS_PER_SQUARED_SECOND)
    }

    /**
     * Estimates roll and pitch from the gravity component of the specific force (for example the
     * output of a [BaseGravityProcessor]), stores the result in [attitude] and the input in [gx],
     * [gy], [gz], and notifies [processorListener].
     *
     * Only the direction of the vector matters, so its norm does not need to be adjusted. The
     * vector must not be zero.
     *
     * @param gx x-coordinate of the gravity component of the specific force, in the body frame
     * with NED axes and in meters per squared second (m/s^2).
     * @param gy y-coordinate of the gravity component of the specific force, in the body frame
     * with NED axes and in meters per squared second (m/s^2).
     * @param gz z-coordinate of the gravity component of the specific force, in the body frame
     * with NED axes and in meters per squared second (m/s^2).
     */
    abstract fun process(gx: Double, gy: Double, gz: Double)

    /**
     * Resets this processor to its initial values: zero gravity and identity [attitude]. The
     * listener is kept and it is not notified.
     */
    fun reset() {
        gx = 0.0
        gy = 0.0
        gz = 0.0
        attitude.setFromEulerAngles(0.0, 0.0, 0.0)
    }

    /**
     * Listener notified each time a new leveled attitude has been estimated.
     */
    fun interface OnProcessedListener {
        /**
         * Called, on the thread that called [process], when a new leveled attitude is estimated.
         *
         * @param processor processor that raised this event.
         * @param attitude estimated body-to-navigation (NED) attitude with zero yaw. The instance
         * is reused by the processor, so it must be copied to be kept after this call returns.
         */
        fun onProcessed(
            processor: BaseLevelingProcessor,
            attitude: Quaternion
        )
    }
}