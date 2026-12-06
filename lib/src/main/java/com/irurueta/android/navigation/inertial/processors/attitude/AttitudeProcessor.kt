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

import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.geometry.Quaternion

/**
 * Converts the attitude reported by one of the Android rotation vector sensors to the convention
 * of the library.
 *
 * Android reports the attitude of the device with respect to an ENU (east, north, up) world frame
 * (`TYPE_ROTATION_VECTOR`, `TYPE_GEOMAGNETIC_ROTATION_VECTOR`) or to an arbitrary frame whose
 * z axis points up (`TYPE_GAME_ROTATION_VECTOR`). This processor changes both the world and the
 * body axes to NED (north, east, down) with `AttitudeSensorMeasurement.toNed`, so that the result
 * is a body-to-navigation (Hamilton) quaternion as used by the rest of the library. A measurement
 * that is already expressed in NED is copied unchanged.
 *
 * The processor does no filtering and keeps no state other than the last converted attitude: the
 * fusion is done by Android. It is the attitude source of the pose pipeline when the rotation
 * vector is selected. Instances are not thread-safe.
 *
 * @property processorListener listener notified, on the calling thread, of each converted
 * attitude, or `null` for none.
 * @see "Conventions" documentation page (`conventions.adoc`), section "Attitude"
 */
class AttitudeProcessor(var processorListener: OnProcessedListener? = null) {

    /**
     * Measurement in NED coordinates to be reused.
     */
    private val nedMeasurement = AttitudeSensorMeasurement()

    /**
     * Last converted attitude: body-to-navigation (NED) Hamilton quaternion, absolute or relative
     * depending on the sensor that produced the measurement. It is the identity until the first
     * measurement is processed.
     *
     * [process] replaces this reference with the quaternion of an internally reused measurement,
     * whose content is overwritten by the next call: copy it to keep a value across samples.
     */
    var nedAttitude = Quaternion()
        private set

    /**
     * Converts an attitude measurement to NED, stores it in [nedAttitude] and notifies
     * [processorListener] with the timestamp and accuracy of the measurement.
     *
     * @param measurement attitude measurement of an Android rotation vector sensor, in ENU (as
     * collected) or NED coordinates. It is not modified.
     * @return the converted body-to-navigation (NED) attitude. It is the instance exposed as
     * [nedAttitude], which is overwritten by the next call.
     */
    fun process(measurement: AttitudeSensorMeasurement): Quaternion {
        measurement.toNed(nedMeasurement)
        nedAttitude = nedMeasurement.attitude

        processorListener?.onProcessed(
            this,
            nedAttitude,
            measurement.timestamp,
            measurement.accuracy
        )

        return nedAttitude
    }

    /**
     * Listener notified each time an attitude measurement has been converted to NED.
     */
    fun interface OnProcessedListener {
        /**
         * Called, on the thread that called [process], when a new attitude measurement is
         * converted.
         *
         * @param processor processor that raised this event.
         * @param attitude absolute or relative body-to-navigation (NED) attitude. The instance is
         * reused by the processor, so it must be copied to be kept after this call returns.
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * will be monotonically increasing using the same time base as
         * [android.os.SystemClock.elapsedRealtimeNanos].
         * @param accuracy accuracy reported by Android for the attitude sensor, or `null` when it
         * is unknown.
         */
        fun onProcessed(
            processor: AttitudeProcessor,
            attitude: Quaternion,
            timestamp: Long,
            accuracy: SensorAccuracy?
        )
    }
}