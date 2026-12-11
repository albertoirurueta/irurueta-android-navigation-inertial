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

package com.irurueta.android.navigation.inertial.collectors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import com.irurueta.android.navigation.inertial.collectors.converters.AttitudeSensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy

/**
 * Manages and collects attitude sensor measurements.
 * This collector does not have an internal buffer.
 *
 * Each sensor event is converted into a single reused measurement instance and notified as
 * it arrives, on the background thread owned by the collector (or, when [listenerHandler] is
 * set, a copy is posted to that handler). Values are delivered as reported by Android: in
 * the ENU-based device frame, with the bias fields of uncalibrated sensor types when the
 * sensor has them. Threading and lifecycle are those of [SensorCollector].
 *
 * @property context Android context.
 * @property sensorType One of the supported attitude sensor types.
 * @property sensorDelay Delay of sensor between samples.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @property measurementListener listener to notify new measurements. It must be noticed that
 * measurements notification might be delayed.
 * @see "Sensor collectors" page (sensor-collectors.adoc) of the documentation site.
 */
class AttitudeSensorCollector(
    context: Context,
    val sensorType: AttitudeSensorType = AttitudeSensorType.ABSOLUTE_ATTITUDE,
    sensorDelay: SensorDelay = SensorDelay.FASTEST,
    accuracyChangedListener: OnAccuracyChangedListener<AttitudeSensorMeasurement, AttitudeSensorCollector>? = null,
    measurementListener: OnMeasurementListener<AttitudeSensorMeasurement, AttitudeSensorCollector>? = null
) : SensorCollector<AttitudeSensorMeasurement, AttitudeSensorCollector>(
    context,
    sensorDelay,
    accuracyChangedListener,
    measurementListener
) {
    /**
     * Instance of measurement being reused and notified after conversion of sensor events.
     */
    override val measurement = AttitudeSensorMeasurement()

    /**
     * Sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see sensorAvailable
     */
    override val sensor: Sensor? by lazy { sensorManager?.getDefaultSensor(sensorType.value) }

    /**
     * Updates measurement values with provided [SensorEvent].
     *
     * @param measurement measurement to be updated.
     * @param event event containing data to update measurement
     * @return true if measurement was successfully updated, false otherwise.
     */
    override fun updateMeasurementWithSensorEvent(
        measurement: AttitudeSensorMeasurement,
        event: SensorEvent?
    ): Boolean {
        return AttitudeSensorEventMeasurementConverter.convert(event, measurement)
    }

    /**
     * Processes accuracy changed event for proper notification.
     *
     * @param sensor sensor whose accuracy has changed.
     * @param accuracy new accuracy.
     */
    override fun processAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        if (sensor == null) {
            return
        }
        if (AttitudeSensorType.from(sensor.type) == null) {
            return
        }

        val sensorAccuracy = SensorAccuracy.from(accuracy)
        notifyAccuracyChanged(sensorAccuracy)
    }
}