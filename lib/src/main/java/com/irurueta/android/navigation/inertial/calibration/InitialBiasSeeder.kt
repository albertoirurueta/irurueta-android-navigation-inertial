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
package com.irurueta.android.navigation.inertial.calibration

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.units.MagneticFluxDensityConverter
import com.irurueta.units.MagneticFluxDensityUnit

/**
 * Seeds the initial bias (or hard iron) guess of a calibrator from the bias that Android reports
 * with the first uncalibrated measurement of each sensor.
 *
 * Android defines `uncalibrated = calibrated + bias`, so the reported bias is the value that the
 * device itself removes to obtain the calibrated measurement. It is only used as an initial guess:
 * calibrators keep feeding raw (uncompensated) values to the interval detectors and measurement
 * generators and estimate the bias themselves.
 *
 * Each sensor is seeded once, with the first measurement received after [reset]. Reported values
 * are converted to the local plane NED frame with `toNed` (swap x and y, negate z) and to the
 * units used by calibrators: m/s^2 for the accelerometer, rad/s for the gyroscope and Tesla for
 * the magnetometer hard iron. When the sensor type is the calibrated one, the measurement carries
 * no bias, and the seeded value is zero, since measurements are assumed to be already compensated.
 *
 * Values explicitly set by the user take precedence over seeded values (see
 * [SeededTriad.isXExplicit]) and they are never touched by [reset].
 *
 * @see "Calibrators" page (calibrators.adoc, section "Initial bias seeding") of the documentation
 * site.
 * @see "Calibration" page (calibration.adoc, section "Initial bias") of the documentation site.
 */
internal class InitialBiasSeeder : AccelerometerInitialBias, GyroscopeInitialBias,
    MagnetometerInitialHardIron {

    /**
     * Seeded accelerometer bias in NED coordinates expressed in meters per squared second
     * (m/s^2), or null if the accelerometer has not been seeded yet.
     */
    val accelerometer = SeededTriad()

    /**
     * Seeded gyroscope bias in NED coordinates expressed in radians per second (rad/s), or null
     * if the gyroscope has not been seeded yet.
     */
    val gyroscope = SeededTriad()

    /**
     * Seeded magnetometer hard iron in NED coordinates expressed in Teslas (T), or null if the
     * magnetometer has not been seeded yet.
     */
    val magnetometer = SeededTriad()

    /**
     * Indicates whether explicit initial values cannot be changed at the moment (the calibrator is
     * running). Set by the calibrator owning this seeder.
     */
    var isLocked: () -> Boolean = { false }

    override var accelerometerInitialBiasX: Double?
        get() = accelerometer.explicitX ?: accelerometer.x
        set(value) {
            checkUnlocked()
            accelerometer.explicitX = value
        }

    override var accelerometerInitialBiasY: Double?
        get() = accelerometer.explicitY ?: accelerometer.y
        set(value) {
            checkUnlocked()
            accelerometer.explicitY = value
        }

    override var accelerometerInitialBiasZ: Double?
        get() = accelerometer.explicitZ ?: accelerometer.z
        set(value) {
            checkUnlocked()
            accelerometer.explicitZ = value
        }

    override var gyroscopeInitialBiasX: Double?
        get() = gyroscope.explicitX ?: gyroscope.x
        set(value) {
            checkUnlocked()
            gyroscope.explicitX = value
        }

    override var gyroscopeInitialBiasY: Double?
        get() = gyroscope.explicitY ?: gyroscope.y
        set(value) {
            checkUnlocked()
            gyroscope.explicitY = value
        }

    override var gyroscopeInitialBiasZ: Double?
        get() = gyroscope.explicitZ ?: gyroscope.z
        set(value) {
            checkUnlocked()
            gyroscope.explicitZ = value
        }

    override var magnetometerInitialHardIronX: Double?
        get() = magnetometer.explicitX ?: magnetometer.x
        set(value) {
            checkUnlocked()
            magnetometer.explicitX = value
        }

    override var magnetometerInitialHardIronY: Double?
        get() = magnetometer.explicitY ?: magnetometer.y
        set(value) {
            checkUnlocked()
            magnetometer.explicitY = value
        }

    override var magnetometerInitialHardIronZ: Double?
        get() = magnetometer.explicitZ ?: magnetometer.z
        set(value) {
            checkUnlocked()
            magnetometer.explicitZ = value
        }

    private val nedAccelerometer = AccelerometerSensorMeasurement()

    private val nedGyroscope = GyroscopeSensorMeasurement()

    private val nedMagnetometer = MagnetometerSensorMeasurement()

    /**
     * Seeds the accelerometer bias from the provided measurement, unless it has already been
     * seeded since the last [reset].
     *
     * @param measurement accelerometer measurement, expressed either in ENU or NED coordinates.
     */
    fun onAccelerometerMeasurement(measurement: AccelerometerSensorMeasurement) {
        if (accelerometer.isSeeded) {
            return
        }

        if (measurement.sensorType == AccelerometerSensorType.ACCELEROMETER) {
            accelerometer.seed(0.0, 0.0, 0.0)
            return
        }

        measurement.toNed(nedAccelerometer)
        accelerometer.seed(
            nedAccelerometer.bx?.toDouble() ?: 0.0,
            nedAccelerometer.by?.toDouble() ?: 0.0,
            nedAccelerometer.bz?.toDouble() ?: 0.0
        )
    }

    /**
     * Seeds the gyroscope bias from the provided measurement, unless it has already been
     * seeded since the last [reset].
     *
     * @param measurement gyroscope measurement, expressed either in ENU or NED coordinates.
     */
    fun onGyroscopeMeasurement(measurement: GyroscopeSensorMeasurement) {
        if (gyroscope.isSeeded) {
            return
        }

        if (measurement.sensorType == GyroscopeSensorType.GYROSCOPE) {
            gyroscope.seed(0.0, 0.0, 0.0)
            return
        }

        measurement.toNed(nedGyroscope)
        gyroscope.seed(
            nedGyroscope.bx?.toDouble() ?: 0.0,
            nedGyroscope.by?.toDouble() ?: 0.0,
            nedGyroscope.bz?.toDouble() ?: 0.0
        )
    }

    /**
     * Seeds the magnetometer hard iron from the provided measurement, unless it has already been
     * seeded since the last [reset].
     *
     * @param measurement magnetometer measurement, expressed either in ENU or NED coordinates and
     * in micro Teslas (µT).
     */
    fun onMagnetometerMeasurement(measurement: MagnetometerSensorMeasurement) {
        if (magnetometer.isSeeded) {
            return
        }

        if (measurement.sensorType == MagnetometerSensorType.MAGNETOMETER) {
            magnetometer.seed(0.0, 0.0, 0.0)
            return
        }

        measurement.toNed(nedMagnetometer)
        magnetometer.seed(
            microteslaToTesla(nedMagnetometer.hardIronX),
            microteslaToTesla(nedMagnetometer.hardIronY),
            microteslaToTesla(nedMagnetometer.hardIronZ)
        )
    }

    /**
     * Forgets all seeded values so that the next measurement of each sensor seeds them again.
     */
    fun reset() {
        accelerometer.reset()
        gyroscope.reset()
        magnetometer.reset()
    }

    private fun checkUnlocked() {
        check(!isLocked())
    }

    private companion object {
        fun microteslaToTesla(value: Float?): Double {
            return if (value != null) {
                MagneticFluxDensityConverter.convert(
                    value.toDouble(),
                    MagneticFluxDensityUnit.MICROTESLA,
                    MagneticFluxDensityUnit.TESLA
                )
            } else {
                0.0
            }
        }
    }

    /**
     * Seeded coordinates of one sensor.
     */
    class SeededTriad {
        /**
         * Seeded x-coordinate, or null if not seeded yet.
         */
        val x: Double?
            get() = seeded?.get(0)

        /**
         * Seeded y-coordinate, or null if not seeded yet.
         */
        val y: Double?
            get() = seeded?.get(1)

        /**
         * Seeded z-coordinate, or null if not seeded yet.
         */
        val z: Double?
            get() = seeded?.get(2)

        /**
         * X-coordinate explicitly set by the user, or null if none. It takes precedence over
         * the seeded one and is not cleared by [reset].
         */
        @Volatile
        var explicitX: Double? = null

        /**
         * Y-coordinate explicitly set by the user, or null if none. It takes precedence over
         * the seeded one and is not cleared by [reset].
         */
        @Volatile
        var explicitY: Double? = null

        /**
         * Z-coordinate explicitly set by the user, or null if none. It takes precedence over
         * the seeded one and is not cleared by [reset].
         */
        @Volatile
        var explicitZ: Double? = null

        /**
         * Indicates whether the x-coordinate has been explicitly set by the user. Explicit values
         * take precedence over seeded ones and are not cleared by [reset].
         */
        @Volatile
        var isXExplicit = false

        /**
         * Indicates whether the y-coordinate has been explicitly set by the user. Explicit values
         * take precedence over seeded ones and are not cleared by [reset].
         */
        @Volatile
        var isYExplicit = false

        /**
         * Indicates whether the z-coordinate has been explicitly set by the user. Explicit values
         * take precedence over seeded ones and are not cleared by [reset].
         */
        @Volatile
        var isZExplicit = false

        /**
         * Indicates whether this triad has been seeded since the last [reset].
         */
        val isSeeded
            get() = seeded != null

        /**
         * Seeded coordinates, published together since they are written on the sensor thread
         * and read from other threads. The array is never modified once published.
         */
        @Volatile
        private var seeded: DoubleArray? = null

        /**
         * Seeds the triad.
         *
         * @param x x-coordinate.
         * @param y y-coordinate.
         * @param z z-coordinate.
         */
        fun seed(x: Double, y: Double, z: Double) {
            seeded = doubleArrayOf(x, y, z)
        }

        /**
         * Clears seeded values. Explicitly set values are kept.
         */
        fun reset() {
            seeded = null
        }
    }
}
