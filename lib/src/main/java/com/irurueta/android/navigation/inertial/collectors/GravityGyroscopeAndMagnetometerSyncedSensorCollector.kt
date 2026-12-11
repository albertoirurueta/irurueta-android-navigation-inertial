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
import com.irurueta.android.navigation.inertial.collectors.converters.GravitySensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.converters.GyroscopeSensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.converters.MagnetometerSensorEventMeasurementConverter
import com.irurueta.android.navigation.inertial.collectors.interpolators.GravitySensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.interpolators.GyroscopeSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.interpolators.MagnetometerSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType

/**
 * Collector that synchronizes gravity, gyroscope and magnetometer measurements.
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
 * @property gyroscopeSensorType One of the supported gyroscope sensor types.
 * @property magnetometerSensorType One of the supported magnetometer sensor types
 * @property gravitySensorDelay sensor delay between samples for gravity sensor.
 * @property gyroscopeSensorDelay sensor delay between samples for gyroscope sensor.
 * @property magnetometerSensorDelay sensor delay between samples for magnetometer sensor.
 * @property primarySensor Indicates the sensor type of the primary sensor being used for
 * measurements synchronization.
 * @property interpolationEnabled indicates whether measurements interpolation is enabled or not.
 * @property measurementListener listener to notify new measurements.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
 * documentation site.
 */
class GravityGyroscopeAndMagnetometerSyncedSensorCollector(
    context: Context,
    windowNanoseconds: Long = DEFAULT_WINDOW_NANOSECONDS,
    val gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    val magnetometerSensorType: MagnetometerSensorType = MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
    val gravitySensorDelay: SensorDelay = SensorDelay.FASTEST,
    val gyroscopeSensorDelay: SensorDelay = SensorDelay.FASTEST,
    val magnetometerSensorDelay: SensorDelay = SensorDelay.FASTEST,
    val primarySensor: PrimarySensor = PrimarySensor.GYROSCOPE,
    interpolationEnabled: Boolean = true,
    measurementListener: OnMeasurementListener<GravityGyroscopeAndMagnetometerSyncedSensorMeasurement, GravityGyroscopeAndMagnetometerSyncedSensorCollector>? = null,
    accuracyChangedListener: OnAccuracyChangedListener<GravityGyroscopeAndMagnetometerSyncedSensorMeasurement, GravityGyroscopeAndMagnetometerSyncedSensorCollector>? = null
) : SyncedSensorCollector<GravityGyroscopeAndMagnetometerSyncedSensorMeasurement, GravityGyroscopeAndMagnetometerSyncedSensorCollector>(
    context,
    windowNanoseconds,
    interpolationEnabled,
    measurementListener,
    accuracyChangedListener
) {

    /**
     * Sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see gravitySensorAvailable
     */
    val gravitySensor: Sensor? by lazy { sensorManager?.getDefaultSensor(Sensor.TYPE_GRAVITY) }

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
     * Magnetometer sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see magnetometerSensorAvailable
     */
    val magnetometerSensor: Sensor? by lazy {
        sensorManager?.getDefaultSensor(
            magnetometerSensorType.value
        )
    }

    /**
     * Indicates whether requested gravity sensor is available or not.
     */
    val gravitySensorAvailable: Boolean
        get() = gravitySensor != null

    /**
     * Indicates whether requested gyroscope sensor is available or not.
     */
    val gyroscopeSensorAvailable: Boolean
        get() = gyroscopeSensor != null

    /**
     * Indicates whether requested magnetometer sensor is available or not.
     */
    val magnetometerSensorAvailable: Boolean
        get() = magnetometerSensor != null

    /**
     * Indicates the sensor type of the primary sensor being used for measurements synchronization.
     */
    override val primarySensorType: Int
        get() {
            return when (primarySensor) {
                PrimarySensor.GRAVITY -> Sensor.TYPE_GRAVITY
                PrimarySensor.GYROSCOPE -> gyroscopeSensorType.value
                PrimarySensor.MAGNETOMETER -> magnetometerSensorType.value
            }
        }

    /**
     * Instance of measurement being reused and notified after conversion and synchronization of
     * sensor events.
     */
    override val measurement = GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()

    /**
     * Gravity measurement being reused.
     * This measurement will store interpolated or closest gravity samples from buffers when
     * synchronization is performed.
     */
    private val gravityMeasurement = GravitySensorMeasurement()

    /**
     * Gyroscope measurement being reused.
     * This measurement will store interpolated or closest gyroscope samples from buffers when
     * synchronization is performed.
     */
    private val gyroscopeMeasurement = GyroscopeSensorMeasurement()

    /**
     * Magnetometer measurement being reused.
     * This measurement will store interpolated or closest magnetometer samples from buffers when
     * synchronization is performed.
     */
    private val magnetometerMeasurement = MagnetometerSensorMeasurement()

    /**
     * Gravity measurement interpolator.
     * Performs interpolation or picks closest measurement from buffers.
     */
    private val gravityInterpolator = GravitySensorMeasurementInterpolator()

    /**
     * Gyroscope measurement interpolator.
     * Performs interpolation or picks closest measurement from buffers.
     */
    private val gyroscopeInterpolator = GyroscopeSensorMeasurementInterpolator()

    /**
     * Magnetometer measurement interpolator.
     * Performs interpolation or picks closest measurement from buffers.
     */
    private val magnetometerInterpolator = MagnetometerSensorMeasurementInterpolator()

    /**
     * Sensors being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensors.
     * @see sensorsAvailable
     */
    override val sensors: Collection<Sensor>?
        get() {
            val gravitySensor = this.gravitySensor
            val gyroscopeSensor = this.gyroscopeSensor
            val magnetometerSensor = this.magnetometerSensor
            return if (gravitySensor != null && gyroscopeSensor != null && magnetometerSensor != null) {
                setOf(gravitySensor, gyroscopeSensor, magnetometerSensor)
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
        return when (sensor) {
            gravitySensor -> {
                gravitySensorDelay.value
            }
            gyroscopeSensor -> {
                gyroscopeSensorDelay.value
            }
            else -> {
                magnetometerSensorDelay.value
            }
        }
    }

    /**
     * Indicates whether requested sensors are available or not.
     */
    override val sensorsAvailable: Boolean
        get() = gravitySensorAvailable && gyroscopeSensorAvailable && magnetometerSensorAvailable

    /**
     * Creates a new empty measurement for provided sensor type.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) to create a measurement for.
     * @return a new measurement, or null if the sensor type is not used by this collector.
     */
    override fun newSensorMeasurement(sensorType: Int): SensorMeasurement<*>? {
        return when (sensorType) {
            Sensor.TYPE_GRAVITY -> GravitySensorMeasurement()
            gyroscopeSensorType.value -> GyroscopeSensorMeasurement()
            magnetometerSensorType.value -> MagnetometerSensorMeasurement()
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
            Sensor.TYPE_GRAVITY -> {
                measurement is GravitySensorMeasurement &&
                        GravitySensorEventMeasurementConverter.convert(event, measurement)
            }

            gyroscopeSensorType.value -> {
                measurement is GyroscopeSensorMeasurement &&
                        GyroscopeSensorEventMeasurementConverter.convert(event, measurement)
            }

            magnetometerSensorType.value -> {
                measurement is MagnetometerSensorMeasurement &&
                        MagnetometerSensorEventMeasurementConverter.convert(event, measurement)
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
        val gravityQueue =
            bufferedSamples<GravitySensorMeasurement>(Sensor.TYPE_GRAVITY) ?: return false
        val gyroscopeQueue =
            bufferedSamples<GyroscopeSensorMeasurement>(gyroscopeSensorType.value) ?: return false
        val magnetometerQueue =
            bufferedSamples<MagnetometerSensorMeasurement>(magnetometerSensorType.value) ?: return false

        val hasGravity = syncSample(
            SensorType.GRAVITY,
            gravityQueue,
            gravityInterpolator,
            nowNanoSeconds,
            gravityMeasurement
        )
        val hasGyroscope = syncSample(
            SensorType.from(gyroscopeSensorType),
            gyroscopeQueue,
            gyroscopeInterpolator,
            nowNanoSeconds,
            gyroscopeMeasurement
        )
        val hasMagnetometer = syncSample(
            SensorType.from(magnetometerSensorType),
            magnetometerQueue,
            magnetometerInterpolator,
            nowNanoSeconds,
            magnetometerMeasurement
        )

        if (!hasGravity || !hasGyroscope || !hasMagnetometer) {
            return false
        }

        measurement.gravityMeasurement = gravityMeasurement
        measurement.gyroscopeMeasurement = gyroscopeMeasurement
        measurement.magnetometerMeasurement = magnetometerMeasurement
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
         * Primary sensor is gravity.
         */
        GRAVITY,

        /**
         * Primary sensor is gyroscope.
         */
        GYROSCOPE,

        /**
         * Primary sensor is magnetometer.
         */
        MAGNETOMETER
    }
}