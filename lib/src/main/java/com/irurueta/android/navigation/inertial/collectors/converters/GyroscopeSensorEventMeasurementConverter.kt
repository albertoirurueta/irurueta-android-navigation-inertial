/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.collectors.converters

import android.hardware.SensorEvent
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem

/**
 * Converts [android.hardware.SensorEvent] data into an [com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement].
 * Values are copied exactly as reported by Android: in the device frame (ENU-based) and in
 * radians per second (rad/s). Events of any other sensor type are rejected. The
 * measurement keeps the event timestamp (nanoseconds, same time base as
 * `SystemClock.elapsedRealtimeNanos`) and accuracy.
 * For the uncalibrated sensor type, the bias estimated by Android is stored in its own
 * fields and is not subtracted from the values; it is null for the calibrated type.
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
object GyroscopeSensorEventMeasurementConverter {

    /**
     * Converts [android.hardware.SensorEvent] data into a [com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement] by setting proper values
     * into provided [result] parameter.
     *
     * @param event event to convert from.
     * @param result instance where result of conversion will be stored.
     * @param startOffset optional parameter to offset timestamps of measurements. If not provided,
     * no offset is applied, otherwise provided [startOffset] is added to [android.hardware.SensorEvent.timestamp].
     * @return true if result measurement has been updated, false if no event is provided or belongs
     * to a non-supported sensor type.
     */
    fun convert(
        event: SensorEvent?,
        result: GyroscopeSensorMeasurement,
        startOffset: Long? = null
    ): Boolean {
        if (event == null) {
            return false
        }

        val sensorType = GyroscopeSensorType.from(event.sensor.type) ?: return false

        val sensorAccuracy = SensorAccuracy.from(event.accuracy)
        val timestamp = event.timestamp

        val wx = event.values[0]
        val wy = event.values[1]
        val wz = event.values[2]
        var bx: Float? = null
        var by: Float? = null
        var bz: Float? = null
        if (sensorType == GyroscopeSensorType.GYROSCOPE_UNCALIBRATED) {
            bx = event.values[3]
            by = event.values[4]
            bz = event.values[5]
        }

        // update result measurement values
        result.wx = wx
        result.wy = wy
        result.wz = wz
        result.bx = bx
        result.by = by
        result.bz = bz
        result.timestamp = timestamp + (startOffset ?: 0L)
        result.accuracy = sensorAccuracy
        result.sensorType = sensorType
        // Android sensors use ENU coordinate system
        result.sensorCoordinateSystem = SensorCoordinateSystem.ENU
        return true
    }

    /**
     * Converts [SensorEvent] data into a new instance of
     * [GyroscopeSensorMeasurement]
     *
     * @param event event to convert from
     * @return converted measurement or null if no sensor event or invalid one is provided.
     */
    fun convert(event: SensorEvent?): GyroscopeSensorMeasurement? {
        if (event == null) {
            return null
        }

        val measurement = GyroscopeSensorMeasurement()
        return if (convert(event, measurement)) {
            measurement
        } else {
            null
        }
    }
}