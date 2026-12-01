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

import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType

/**
 * One time-aligned set of raw sensor readings in the Android device frame (ENU world), in Android
 * units. It is the common currency between simulated streams ([SimulatedSample.toFrame]) and
 * device recordings ([RecordingReplay]), so both feed processors through the same helpers.
 *
 * @property timestampNs timestamp in nanoseconds.
 * @property accelerometer specific force `[x, y, z]` in m/s².
 * @property accelerometerBias optional estimated accelerometer bias (uncalibrated sensor), in m/s².
 * @property gravity optional gravity sensor reading `[x, y, z]` in m/s².
 * @property gyroscope angular speed `[x, y, z]` in rad/s.
 * @property gyroscopeBias optional estimated gyroscope bias (uncalibrated sensor), in rad/s.
 * @property magnetometer magnetic flux density `[x, y, z]` in µT.
 * @property magnetometerBias optional hard-iron estimate (uncalibrated sensor), in µT.
 * @property rotationVector optional Android rotation vector `[x, y, z]` (device attitude in ENU),
 * only available in device recordings. It is the reference of the device validation procedure.
 */
class SensorFrame(
    val timestampNs: Long,
    val accelerometer: DoubleArray,
    val gyroscope: DoubleArray,
    val magnetometer: DoubleArray,
    val gravity: DoubleArray? = null,
    val accelerometerBias: DoubleArray? = null,
    val gyroscopeBias: DoubleArray? = null,
    val magnetometerBias: DoubleArray? = null,
    val rotationVector: DoubleArray? = null
) {
    private fun accelerometerMeasurement() = AccelerometerSensorMeasurement(
        accelerometer[0].toFloat(), accelerometer[1].toFloat(), accelerometer[2].toFloat(),
        accelerometerBias?.get(0)?.toFloat(), accelerometerBias?.get(1)?.toFloat(),
        accelerometerBias?.get(2)?.toFloat(),
        timestampNs, SensorAccuracy.HIGH,
        if (accelerometerBias != null) AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
        else AccelerometerSensorType.ACCELEROMETER
    )

    private fun gravityMeasurement(): GravitySensorMeasurement {
        val g = checkNotNull(gravity) { "frame has no gravity reading" }
        return GravitySensorMeasurement(
            g[0].toFloat(), g[1].toFloat(), g[2].toFloat(), timestampNs, SensorAccuracy.HIGH
        )
    }

    private fun gyroscopeMeasurement() = GyroscopeSensorMeasurement(
        gyroscope[0].toFloat(), gyroscope[1].toFloat(), gyroscope[2].toFloat(),
        gyroscopeBias?.get(0)?.toFloat(), gyroscopeBias?.get(1)?.toFloat(),
        gyroscopeBias?.get(2)?.toFloat(),
        timestampNs, SensorAccuracy.HIGH,
        if (gyroscopeBias != null) GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
        else GyroscopeSensorType.GYROSCOPE
    )

    private fun magnetometerMeasurement() = MagnetometerSensorMeasurement(
        magnetometer[0].toFloat(), magnetometer[1].toFloat(), magnetometer[2].toFloat(),
        magnetometerBias?.get(0)?.toFloat(), magnetometerBias?.get(1)?.toFloat(),
        magnetometerBias?.get(2)?.toFloat(),
        timestampNs, SensorAccuracy.HIGH,
        if (magnetometerBias != null) MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        else MagnetometerSensorType.MAGNETOMETER
    )

    /**
     * Builds an accelerometer + gyroscope synced measurement (ENU, [SensorAccuracy.HIGH]).
     *
     * @return synced measurement.
     */
    fun toAccelerometerGyroscope() = AccelerometerAndGyroscopeSyncedSensorMeasurement(
        accelerometerMeasurement(), gyroscopeMeasurement(), timestampNs
    )

    /**
     * Builds a gravity + gyroscope synced measurement.
     *
     * @return synced measurement.
     * @throws IllegalStateException if the frame has no gravity reading.
     */
    fun toGravityGyroscope() = GravityAndGyroscopeSyncedSensorMeasurement(
        gravityMeasurement(), gyroscopeMeasurement(), timestampNs
    )

    /**
     * Builds an accelerometer + gravity + gyroscope synced measurement.
     *
     * @return synced measurement.
     * @throws IllegalStateException if the frame has no gravity reading.
     */
    fun toAccelerometerGravityGyroscope() =
        AccelerometerGravityAndGyroscopeSyncedSensorMeasurement(
            accelerometerMeasurement(), gravityMeasurement(), gyroscopeMeasurement(), timestampNs
        )

    /**
     * Builds a gravity + magnetometer synced measurement.
     *
     * @return synced measurement.
     * @throws IllegalStateException if the frame has no gravity reading.
     */
    fun toGravityMagnetometer() = GravityAndMagnetometerSyncedSensorMeasurement(
        gravityMeasurement(), magnetometerMeasurement(), timestampNs
    )

    /**
     * Builds an accelerometer + gyroscope + magnetometer synced measurement.
     *
     * @return synced measurement.
     */
    fun toAccelerometerGyroscopeMagnetometer() =
        AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement(
            accelerometerMeasurement(), gyroscopeMeasurement(), magnetometerMeasurement(),
            timestampNs
        )

    /**
     * Builds a gravity + gyroscope + magnetometer synced measurement.
     *
     * @return synced measurement.
     * @throws IllegalStateException if the frame has no gravity reading.
     */
    fun toGravityGyroscopeMagnetometer() =
        GravityGyroscopeAndMagnetometerSyncedSensorMeasurement(
            gravityMeasurement(), gyroscopeMeasurement(), magnetometerMeasurement(), timestampNs
        )

    /**
     * Builds an accelerometer + gravity + gyroscope + magnetometer synced measurement.
     *
     * @return synced measurement.
     * @throws IllegalStateException if the frame has no gravity reading.
     */
    fun toAccelerometerGravityGyroscopeMagnetometer() =
        AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement(
            accelerometerMeasurement(), gravityMeasurement(), gyroscopeMeasurement(),
            magnetometerMeasurement(), timestampNs
        )
}

/**
 * Converts a simulated sample into a [SensorFrame]. The gravity reading is the gravity vector in
 * the device frame, `Rᵀ [0, 0, g]`, computed from the ground truth attitude.
 *
 * @return frame with accelerometer, gyroscope, magnetometer and gravity readings.
 */
fun SimulatedSample.toFrame() = SensorFrame(
    timestampNs, accelerometer, gyroscope, magnetometer, gravity
)

/**
 * Builds an accelerometer + gyroscope synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedAccelerometerGyroscope() = toFrame().toAccelerometerGyroscope()

/**
 * Builds a gravity + gyroscope synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedGravityGyroscope() = toFrame().toGravityGyroscope()

/**
 * Builds an accelerometer + gravity + gyroscope synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedAccelerometerGravityGyroscope() =
    toFrame().toAccelerometerGravityGyroscope()

/**
 * Builds an accelerometer + gyroscope + magnetometer synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedAccelerometerGyroscopeMagnetometer() =
    toFrame().toAccelerometerGyroscopeMagnetometer()

/**
 * Builds a gravity + gyroscope + magnetometer synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedGravityGyroscopeMagnetometer() =
    toFrame().toGravityGyroscopeMagnetometer()

/**
 * Builds an accelerometer + gravity + gyroscope + magnetometer synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedAccelerometerGravityGyroscopeMagnetometer() =
    toFrame().toAccelerometerGravityGyroscopeMagnetometer()

/**
 * Builds a gravity + magnetometer synced measurement for this sample.
 *
 * @return synced measurement.
 */
fun SimulatedSample.toSyncedGravityMagnetometer() = toFrame().toGravityMagnetometer()
