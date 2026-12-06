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

package com.irurueta.android.navigation.inertial.collectors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import com.irurueta.android.navigation.inertial.collectors.converters.AccelerometerSensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.converters.AttitudeSensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.converters.GyroscopeSensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.interpolators.AccelerometerSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.interpolators.AttitudeSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.interpolators.GyroscopeSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType

/**
 * Collector that synchronizes attitude, accelerometer and gyroscope measurements.
 *
 * A synced measurement is emitted for each sample of the [primarySensor], containing that
 * sample and the value of every other sensor interpolated at its timestamp (or held from its
 * closest sample when it cannot be interpolated, see [SyncPolicy]). The sensors are sampled
 * independently, each one at its own requested delay, so the rate of the primary sensor is
 * the output rate. Buffering, emission policy, stalled sensor detection, threading and
 * lifecycle are those of [SyncedSensorCollector].
 *
 * @property context Android context.
 * @property windowNanoseconds amount of time to keep measurements buffered expressed in
 * nanoseconds.
 * @property attitudeSensorType One of the supported attitude sensor types.
 * @property accelerometerSensorType One of the supported accelerometer sensor types.
 * @property gyroscopeSensorType One of the supported gyroscope sensor types.
 * @property attitudeSensorDelay sensor delay between samples for attitude sensor.
 * @property accelerometerSensorDelay sensor delay between samples for accelerometer sensor.
 * @property gyroscopeSensorDelay sensor delay between samples for gyroscope sensor.
 * @property primarySensor Indicates the sensor type of the primary sensor being used for
 * measurements synchronization.
 * @property interpolationEnabled indicates whether measurements interpolation is enabled or not.
 * @property measurementListener listener to notify new measurements.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
 * documentation site.
 */
class AttitudeAccelerometerAndGyroscopeSyncedSensorCollector(
    context: Context,
    windowNanoseconds: Long = DEFAULT_WINDOW_NANOSECONDS,
    val attitudeSensorType: AttitudeSensorType = AttitudeSensorType.ABSOLUTE_ATTITUDE,
    val accelerometerSensorType: AccelerometerSensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    val attitudeSensorDelay: SensorDelay = SensorDelay.FASTEST,
    val accelerometerSensorDelay: SensorDelay = SensorDelay.FASTEST,
    val gyroscopeSensorDelay: SensorDelay = SensorDelay.FASTEST,
    val primarySensor: PrimarySensor = PrimarySensor.GYROSCOPE,
    interpolationEnabled: Boolean = true,
    measurementListener: OnMeasurementListener<AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement, AttitudeAccelerometerAndGyroscopeSyncedSensorCollector>? = null,
    accuracyChangedListener: OnAccuracyChangedListener<AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement, AttitudeAccelerometerAndGyroscopeSyncedSensorCollector>? = null
) : SyncedSensorCollector<AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement, AttitudeAccelerometerAndGyroscopeSyncedSensorCollector>(
    context,
    windowNanoseconds,
    interpolationEnabled,
    measurementListener,
    accuracyChangedListener
) {
    /**
     * Attitude sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see attitudeSensorAvailable
     */
    val attitudeSensor: Sensor? by lazy {
        sensorManager?.getDefaultSensor(attitudeSensorType.value)
    }

    /**
     * Accelerometer sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see accelerometerSensorAvailable
     */
    val accelerometerSensor: Sensor? by lazy {
        sensorManager?.getDefaultSensor(
            accelerometerSensorType.value
        )
    }

    /**
     * Gyroscope sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see gyroscopeSensorAvailable
     */
    val gyroscopeSensor: Sensor? by lazy {
        sensorManager?.getDefaultSensor(
            gyroscopeSensorType.value
        )
    }

    /**
     * Indicates whether requested attitude sensor is available or not.
     */
    val attitudeSensorAvailable: Boolean
        get() = attitudeSensor != null

    /**
     * Indicates whether requested accelerometer sensor is available or not.
     */
    val accelerometerSensorAvailable: Boolean
        get() = accelerometerSensor != null

    /**
     * Indicates whether requested gyroscope sensor is available or not.
     */
    val gyroscopeSensorAvailable: Boolean
        get() = gyroscopeSensor != null

    /**
     * Indicates the sensor type of the primary sensor being used for measurements synchronization.
     */
    override val primarySensorType: Int
        get() {
            return when (primarySensor) {
                PrimarySensor.ATTITUDE -> attitudeSensorType.value
                PrimarySensor.ACCELEROMETER -> accelerometerSensorType.value
                PrimarySensor.GYROSCOPE -> gyroscopeSensorType.value
            }
        }

    /**
     * Instance of measurement being reused and notified after conversion and synchronization of
     * sensor events.
     */
    override val measurement = AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement()

    /**
     * Attitude measurement being reused.
     * This measurement will store interpolated or closest attitude samples from buffers when
     * synchronization is performed.
     */
    private val attitudeMeasurement = AttitudeSensorMeasurement()

    /**
     * Accelerometer measurement being reused.
     * This measurement will store interpolated or closest accelerometer samples from buffers when
     * synchronization is performed.
     */
    private val accelerometerMeasurement = AccelerometerSensorMeasurement()

    /**
     * Gyroscope measurement being reused.
     * This measurement will store interpolated or closest gyroscope samples from buffers when
     * synchronization is performed.
     */
    private val gyroscopeMeasurement = GyroscopeSensorMeasurement()

    /**
     * Attitude measurement interpolator.
     * Performs interpolation or picks closest measurement from buffers.
     */
    private val attitudeInterpolator = AttitudeSensorMeasurementInterpolator()

    /**
     * Accelerometer measurement interpolator.
     * Performs interpolation or picks closest measurement from buffers.
     */
    private val accelerometerInterpolator = AccelerometerSensorMeasurementInterpolator()

    /**
     * Gyroscope measurement interpolator.
     * Performs interpolation or picks closest measurement from buffers.
     */
    private val gyroscopeInterpolator = GyroscopeSensorMeasurementInterpolator()

    /**
     * Sensors being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensors.
     * @see sensorsAvailable
     */
    override val sensors: Collection<Sensor>?
        get() {
            val attitudeSensor = this.attitudeSensor
            val accelerometerSensor = this.accelerometerSensor
            val gyroscopeSensor = this.gyroscopeSensor
            return if (attitudeSensor != null && accelerometerSensor != null && gyroscopeSensor != null) {
                setOf(attitudeSensor, accelerometerSensor, gyroscopeSensor)
            } else {
                null
            }
        }

    /**
     * Gets sensor delay for provided sensor.
     *
     * @param sensor sensor to get delay for.
     * @return sensor delay as an integer value.
     */
    override fun getSensorDelayFor(sensor: Sensor): Int {
        return if (sensor === attitudeSensor) {
            attitudeSensorDelay.value
        } else if (sensor === accelerometerSensor) {
            accelerometerSensorDelay.value
        } else {
            gyroscopeSensorDelay.value
        }
    }

    /**
     * Indicates whether requested sensors are available or not.
     */
    override val sensorsAvailable: Boolean
        get() = attitudeSensorAvailable && accelerometerSensorAvailable && gyroscopeSensorAvailable

    /**
     * Creates a new empty measurement for provided sensor type.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) to create a measurement for.
     * @return a new measurement, or null if the sensor type is not used by this collector.
     */
    override fun newSensorMeasurement(sensorType: Int): SensorMeasurement<*>? {
        return when (sensorType) {
            attitudeSensorType.value -> AttitudeSensorMeasurement()
            accelerometerSensorType.value -> AccelerometerSensorMeasurement()
            gyroscopeSensorType.value -> GyroscopeSensorMeasurement()
            else -> null
        }
    }

    /**
     * Updates provided measurement with the data of provided event, using the converter of the
     * sensor that generated the event.
     *
     * @param event event containing data to update measurement.
     * @param measurement measurement to be updated.
     * @return true if measurement was updated, false if event or measurement is not supported.
     */
    override fun updateSensorMeasurement(
        event: SensorEvent,
        measurement: SensorMeasurement<*>
    ): Boolean {
        return when (event.sensor.type) {
            attitudeSensorType.value -> {
                measurement is AttitudeSensorMeasurement &&
                        AttitudeSensorEventMeasurementConverter.convert(event, measurement)
            }

            accelerometerSensorType.value -> {
                measurement is AccelerometerSensorMeasurement &&
                        AccelerometerSensorEventMeasurementConverter.convert(event, measurement)
            }

            gyroscopeSensorType.value -> {
                measurement is GyroscopeSensorMeasurement &&
                        GyroscopeSensorEventMeasurementConverter.convert(event, measurement)
            }

            else -> false
        }
    }

    /**
     * Performs interpolation of buffered measurements at a given timestamp when measurement from
     * primary sensor arrives, and stores the age of the sample used for each sensor in
     * [measurement].
     *
     * @param nowNanoSeconds timestamp expressed in nanoseconds from last received measurement in
     * primary sensor.
     * @return true if every sensor had data and [measurement] was updated, false otherwise.
     */
    override fun processSyncedSample(nowNanoSeconds: Long): Boolean {
        val attitudeQueue =
            bufferedSamples<AttitudeSensorMeasurement>(attitudeSensorType.value) ?: return false
        val accelerometerQueue =
            bufferedSamples<AccelerometerSensorMeasurement>(accelerometerSensorType.value) ?: return false
        val gyroscopeQueue =
            bufferedSamples<GyroscopeSensorMeasurement>(gyroscopeSensorType.value) ?: return false

        val hasAttitude = syncSample(
            SensorType.from(attitudeSensorType),
            attitudeQueue,
            attitudeInterpolator,
            nowNanoSeconds,
            attitudeMeasurement
        )
        val hasAccelerometer = syncSample(
            SensorType.from(accelerometerSensorType),
            accelerometerQueue,
            accelerometerInterpolator,
            nowNanoSeconds,
            accelerometerMeasurement
        )
        val hasGyroscope = syncSample(
            SensorType.from(gyroscopeSensorType),
            gyroscopeQueue,
            gyroscopeInterpolator,
            nowNanoSeconds,
            gyroscopeMeasurement
        )

        if (!hasAttitude || !hasAccelerometer || !hasGyroscope) {
            return false
        }

        measurement.attitudeMeasurement = attitudeMeasurement
        measurement.accelerometerMeasurement = accelerometerMeasurement
        measurement.gyroscopeMeasurement = gyroscopeMeasurement
        measurement.timestamp = nowNanoSeconds
        return true
    }

    /**
     * Indicates the sensor type of the primary sensor being used for measurements synchronization.
     *
     * The primary sensor is the one that drives synchronization: a synced measurement is built
     * for the timestamp of each of its samples, so its rate is the output rate of the collector
     * and its values are never interpolated nor held (its sample age is always 0). The other
     * sensors are interpolated at that timestamp. Choose the sensor the consuming algorithm
     * integrates.
     *
     * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
     * documentation site.
     */
    enum class PrimarySensor {
        /**
         * Primary sensor is attitude.
         */
        ATTITUDE,

        /**
         * Primary sensor is accelerometer.
         */
        ACCELEROMETER,

        /**
         * Primary sensor is gyroscope.
         */
        GYROSCOPE
    }
}