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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import java.io.InputStream
import java.io.OutputStream
import java.util.Properties

private const val MATRIX_SIZE = 9

private fun requireFinite(value: Double, name: String) {
    require(value.isFinite()) { "$name must be finite" }
}

private fun requireMatrix(values: List<Double>, name: String) {
    require(values.size == MATRIX_SIZE) { "$name must have $MATRIX_SIZE values" }
    values.forEachIndexed { i, v -> requireFinite(v, "$name[$i]") }
}

private val IDENTITY: List<Double> = listOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

/**
 * Accelerometer calibration parameters, expressed in the body (device) frame and SI units.
 *
 * The calibrated specific force is `f = Ma^-1 * (f_measured - bias)`.
 *
 * @property biasX bias along the x axis in m/s². Must be finite.
 * @property biasY bias along the y axis in m/s². Must be finite.
 * @property biasZ bias along the z axis in m/s². Must be finite.
 * @property ma scale factor and cross coupling matrix (dimensionless), 9 finite values in row-major
 * order (xx, xy, xz, yx, yy, yz, zx, zy, zz). Defaults to the identity.
 * @property sensorType sensor type the parameters were solved with. A bias solved from the
 * uncalibrated type includes the bias Android removes in the calibrated type, so the parameters are
 * only valid for measurements of this same type (see [CalibrationResult.requireSensorTypes]).
 * @throws IllegalArgumentException if any value is not finite or `ma` does not have 9 values.
 */
data class AccelerometerCalibration(
    val biasX: Double = 0.0,
    val biasY: Double = 0.0,
    val biasZ: Double = 0.0,
    val ma: List<Double> = IDENTITY,
    val sensorType: AccelerometerSensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
) {
    init {
        requireFinite(biasX, "biasX")
        requireFinite(biasY, "biasY")
        requireFinite(biasZ, "biasZ")
        requireMatrix(ma, "ma")
    }
}

/**
 * Gyroscope calibration parameters, expressed in the body (device) frame and SI units.
 *
 * @property biasX bias along the x axis in rad/s. Must be finite.
 * @property biasY bias along the y axis in rad/s. Must be finite.
 * @property biasZ bias along the z axis in rad/s. Must be finite.
 * @property mg scale factor and cross coupling matrix (dimensionless), 9 finite values in row-major
 * order. Defaults to the identity.
 * @property gg g-sensitivity matrix in (rad/s)/(m/s²), 9 finite values in row-major order. Defaults
 * to zero.
 * @property sensorType sensor type the parameters were solved with. A bias solved from the
 * uncalibrated type includes the bias Android removes in the calibrated type, so the parameters are
 * only valid for measurements of this same type (see [CalibrationResult.requireSensorTypes]).
 * @throws IllegalArgumentException if any value is not finite or a matrix does not have 9 values.
 */
data class GyroscopeCalibration(
    val biasX: Double = 0.0,
    val biasY: Double = 0.0,
    val biasZ: Double = 0.0,
    val mg: List<Double> = IDENTITY,
    val gg: List<Double> = List(MATRIX_SIZE) { 0.0 },
    val sensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
) {
    init {
        requireFinite(biasX, "biasX")
        requireFinite(biasY, "biasY")
        requireFinite(biasZ, "biasZ")
        requireMatrix(mg, "mg")
        requireMatrix(gg, "gg")
    }
}

/**
 * Magnetometer calibration parameters, expressed in the body (device) frame and SI units.
 *
 * @property hardIronX hard iron along the x axis in tesla (not microtesla). Must be finite.
 * @property hardIronY hard iron along the y axis in tesla. Must be finite.
 * @property hardIronZ hard iron along the z axis in tesla. Must be finite.
 * @property mm soft iron matrix (dimensionless), 9 finite values in row-major order. Defaults to the
 * identity.
 * @property sensorType sensor type the parameters were solved with. A bias solved from the
 * uncalibrated type includes the bias Android removes in the calibrated type, so the parameters are
 * only valid for measurements of this same type (see [CalibrationResult.requireSensorTypes]).
 * @throws IllegalArgumentException if any value is not finite or `mm` does not have 9 values.
 */
data class MagnetometerCalibration(
    val hardIronX: Double = 0.0,
    val hardIronY: Double = 0.0,
    val hardIronZ: Double = 0.0,
    val mm: List<Double> = IDENTITY,
    val sensorType: MagnetometerSensorType = MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
) {
    init {
        requireFinite(hardIronX, "hardIronX")
        requireFinite(hardIronY, "hardIronY")
        requireFinite(hardIronZ, "hardIronZ")
        requireMatrix(mm, "mm")
    }
}

/**
 * Immutable result of a sensor calibration, which can be saved and restored losslessly.
 *
 * Sensor blocks that were not calibrated are `null`. Values are in the body frame and SI units
 * (m/s², rad/s, tesla).
 *
 * The serialized form is a flat [Properties] file with a `version` key (see [VERSION]); doubles are
 * written with [Double.toString], which round trips exactly. Absent blocks are simply not written
 * and restore as `null`. A [SensorNoiseProfile] whose fields are all `null` restores as `null`.
 *
 * @property accelerometer accelerometer calibration, if available.
 * @property gyroscope gyroscope calibration, if available.
 * @property magnetometer magnetometer calibration, if available.
 * @property timestampMillis wall clock time in milliseconds since the epoch when it was computed.
 * @property temperatureCelsius device temperature in Celsius when it was computed, if known. Must
 * be finite when present.
 * @property noise estimated sensor noise, if available.
 * @throws IllegalArgumentException if `temperatureCelsius` is not finite.
 */
data class CalibrationResult(
    val accelerometer: AccelerometerCalibration? = null,
    val gyroscope: GyroscopeCalibration? = null,
    val magnetometer: MagnetometerCalibration? = null,
    val timestampMillis: Long = 0L,
    val temperatureCelsius: Double? = null,
    val noise: SensorNoiseProfile? = null
) {
    init {
        temperatureCelsius?.let { requireFinite(it, "temperatureCelsius") }
    }

    /**
     * Converts this result into a flat [Properties] instance.
     *
     * @return properties containing the `version` key and one key per present value.
     */
    fun toProperties(): Properties {
        val p = Properties()
        p.setProperty(KEY_VERSION, VERSION.toString())
        p.setProperty(KEY_TIMESTAMP, timestampMillis.toString())
        temperatureCelsius?.let { p.setProperty(KEY_TEMPERATURE, it.toString()) }
        accelerometer?.let {
            putVector(p, "accelerometer.bias", it.biasX, it.biasY, it.biasZ)
            putMatrix(p, "accelerometer.ma", it.ma)
            p.setProperty(KEY_ACCELEROMETER_TYPE, it.sensorType.name)
        }
        gyroscope?.let {
            putVector(p, "gyroscope.bias", it.biasX, it.biasY, it.biasZ)
            putMatrix(p, "gyroscope.mg", it.mg)
            putMatrix(p, "gyroscope.gg", it.gg)
            p.setProperty(KEY_GYROSCOPE_TYPE, it.sensorType.name)
        }
        magnetometer?.let {
            putVector(p, "magnetometer.hardIron", it.hardIronX, it.hardIronY, it.hardIronZ)
            putMatrix(p, "magnetometer.mm", it.mm)
            p.setProperty(KEY_MAGNETOMETER_TYPE, it.sensorType.name)
        }
        noise?.let {
            putOptional(p, "noise.accelerometerStandardDeviation", it.accelerometerStandardDeviation)
            putOptional(p, "noise.gyroscopeStandardDeviation", it.gyroscopeStandardDeviation)
            putOptional(p, "noise.magnetometerStandardDeviation", it.magnetometerStandardDeviation)
            putOptional(p, "noise.accelerometerPsd", it.accelerometerPsd)
            putOptional(p, "noise.gyroscopePsd", it.gyroscopePsd)
            putOptional(p, "noise.magnetometerPsd", it.magnetometerPsd)
        }
        return p
    }

    /**
     * Writes this result to a stream in [Properties] text format.
     *
     * @param output destination stream. It is not closed.
     */
    fun save(output: OutputStream) {
        toProperties().store(output, "CalibrationResult")
    }

    /**
     * Checks that every calibrated sensor of this result was solved with the sensor type it is going
     * to be applied to.
     *
     * Android defines `uncalibrated = calibrated + bias`. A bias solved from the uncalibrated type
     * therefore includes the bias Android removes in the calibrated type, and applying it to
     * calibrated measurements would subtract that bias twice (and the other way round it would
     * not be subtracted at all). Estimators call this when a calibration is set.
     *
     * @param accelerometerSensorType accelerometer type the result will be applied to, or `null`
     * when no accelerometer is used.
     * @param gyroscopeSensorType gyroscope type the result will be applied to, or `null` when no
     * gyroscope is used.
     * @param magnetometerSensorType magnetometer type the result will be applied to, or `null` when
     * no magnetometer is used.
     * @throws IllegalArgumentException if a sensor that is both calibrated and used has a
     * different type.
     */
    @Throws(IllegalArgumentException::class)
    fun requireSensorTypes(
        accelerometerSensorType: AccelerometerSensorType? = null,
        gyroscopeSensorType: GyroscopeSensorType? = null,
        magnetometerSensorType: MagnetometerSensorType? = null
    ) {
        val a = accelerometer?.sensorType
        require(a == null || accelerometerSensorType == null || a == accelerometerSensorType) {
            "accelerometer calibration was solved with $a, not $accelerometerSensorType"
        }
        val g = gyroscope?.sensorType
        require(g == null || gyroscopeSensorType == null || g == gyroscopeSensorType) {
            "gyroscope calibration was solved with $g, not $gyroscopeSensorType"
        }
        val m = magnetometer?.sensorType
        require(m == null || magnetometerSensorType == null || m == magnetometerSensorType) {
            "magnetometer calibration was solved with $m, not $magnetometerSensorType"
        }
    }

    /**
     * Builds a [MeasurementCorrector] applying this calibration.
     *
     * Sensors without a calibration block are not set in the corrector, so its measurement-level
     * `correct` methods keep for them the compensation Android reports. Values are in NED and SI units (m/s², rad/s, tesla), as expected by the corrector.
     *
     * @return a new corrector.
     * @throws IllegalArgumentException if any scale factor and cross coupling matrix is singular.
     */
    fun toMeasurementCorrector(): MeasurementCorrector {
        val corrector = MeasurementCorrector()
        accelerometer?.let {
            corrector.setAccelerometer(it.biasX, it.biasY, it.biasZ, it.ma.toDoubleArray())
        }
        gyroscope?.let {
            corrector.setGyroscope(
                it.biasX, it.biasY, it.biasZ, it.mg.toDoubleArray(), it.gg.toDoubleArray()
            )
        }
        magnetometer?.let {
            corrector.setMagnetometer(
                it.hardIronX, it.hardIronY, it.hardIronZ, it.mm.toDoubleArray()
            )
        }
        return corrector
    }

    companion object {
        /** Current serialization format version. */
        const val VERSION = 1

        private const val KEY_VERSION = "version"
        private const val KEY_TIMESTAMP = "timestampMillis"
        private const val KEY_TEMPERATURE = "temperatureCelsius"
        private const val KEY_ACCELEROMETER_TYPE = "accelerometer.sensorType"
        private const val KEY_GYROSCOPE_TYPE = "gyroscope.sensorType"
        private const val KEY_MAGNETOMETER_TYPE = "magnetometer.sensorType"

        /**
         * Restores a result from flat properties.
         *
         * @param properties properties produced by [toProperties].
         * @return restored result; blocks with no keys are `null`.
         * @throws IllegalArgumentException if the version is missing or not [VERSION], a required
         * key is missing, a value cannot be parsed, or the restored values are invalid.
         */
        @JvmStatic
        fun fromProperties(properties: Properties): CalibrationResult {
            val version = properties.getProperty(KEY_VERSION)
            require(version == VERSION.toString()) { "Unsupported version: $version" }
            try {
                val timestamp = requireNotNull(properties.getProperty(KEY_TIMESTAMP)) {
                    "Missing $KEY_TIMESTAMP"
                }.toLong()
                val accelerometer = if (properties.containsKey("accelerometer.biasX")) {
                    val b = getVector(properties, "accelerometer.bias")
                    AccelerometerCalibration(
                        b[0], b[1], b[2],
                        getMatrix(properties, "accelerometer.ma"),
                        enumValueOf<AccelerometerSensorType>(
                            getString(properties, KEY_ACCELEROMETER_TYPE)
                        )
                    )
                } else null
                val gyroscope = if (properties.containsKey("gyroscope.biasX")) {
                    val b = getVector(properties, "gyroscope.bias")
                    GyroscopeCalibration(
                        b[0], b[1], b[2],
                        getMatrix(properties, "gyroscope.mg"),
                        getMatrix(properties, "gyroscope.gg"),
                        enumValueOf<GyroscopeSensorType>(getString(properties, KEY_GYROSCOPE_TYPE))
                    )
                } else null
                val magnetometer = if (properties.containsKey("magnetometer.hardIronX")) {
                    val b = getVector(properties, "magnetometer.hardIron")
                    MagnetometerCalibration(
                        b[0], b[1], b[2],
                        getMatrix(properties, "magnetometer.mm"),
                        enumValueOf<MagnetometerSensorType>(
                            getString(properties, KEY_MAGNETOMETER_TYPE)
                        )
                    )
                } else null
                val noiseKeys = properties.stringPropertyNames().any { it.startsWith("noise.") }
                val noise = if (noiseKeys) {
                    SensorNoiseProfile(
                        getOptional(properties, "noise.accelerometerStandardDeviation"),
                        getOptional(properties, "noise.gyroscopeStandardDeviation"),
                        getOptional(properties, "noise.magnetometerStandardDeviation"),
                        getOptional(properties, "noise.accelerometerPsd"),
                        getOptional(properties, "noise.gyroscopePsd"),
                        getOptional(properties, "noise.magnetometerPsd")
                    )
                } else null
                return CalibrationResult(
                    accelerometer,
                    gyroscope,
                    magnetometer,
                    timestamp,
                    getOptional(properties, KEY_TEMPERATURE),
                    noise
                )
            } catch (e: NumberFormatException) {
                throw IllegalArgumentException("Invalid number in calibration result", e)
            }
        }

        /**
         * Reads a result from a stream written by [save].
         *
         * @param input source stream. It is not closed.
         * @return restored result.
         * @throws IllegalArgumentException see [fromProperties].
         */
        @JvmStatic
        fun load(input: InputStream): CalibrationResult {
            val p = Properties()
            p.load(input)
            return fromProperties(p)
        }

        /**
         * Creates a result from a solved accelerometer calibrator.
         *
         * The estimated `Ma` of the calibrators is the deviation from the identity of the model
         * `measured = b + (I + Ma) * f`, so the stored matrix is `I + Ma`.
         *
         * @param calibrator calibrator to read.
         * @param timestampMillis time to store, in milliseconds since the epoch.
         * @param temperatureCelsius device temperature, if known.
         * @param noise estimated noise, if available.
         * @return result with the accelerometer block, or `null` if the calibrator has not solved.
         */
        @JvmStatic
        @JvmOverloads
        fun fromAccelerometerCalibrator(
            calibrator: StaticIntervalAccelerometerCalibrator,
            timestampMillis: Long = System.currentTimeMillis(),
            temperatureCelsius: Double? = null,
            noise: SensorNoiseProfile? = null
        ): CalibrationResult? {
            val accelerometer = accelerometerOf(
                calibrator.estimatedAccelerometerBiasX,
                calibrator.estimatedAccelerometerBiasY,
                calibrator.estimatedAccelerometerBiasZ,
                calibrator.estimatedAccelerometerMa,
                calibrator.accelerometerSensorType
            ) ?: return null
            return CalibrationResult(
                accelerometer = accelerometer,
                timestampMillis = timestampMillis,
                temperatureCelsius = temperatureCelsius,
                noise = noise
            )
        }

        /**
         * Creates a result from a solved gyroscope calibrator.
         *
         * Stored matrix is `I + Mg`, see [fromAccelerometerCalibrator]. A missing G-dependent
         * matrix is stored as zero.
         *
         * @param calibrator calibrator to read.
         * @param timestampMillis time to store, in milliseconds since the epoch.
         * @param temperatureCelsius device temperature, if known.
         * @param noise estimated noise, if available.
         * @return result with the gyroscope block, or `null` if the calibrator has not solved.
         */
        @JvmStatic
        @JvmOverloads
        fun fromGyroscopeCalibrator(
            calibrator: StaticIntervalGyroscopeCalibrator,
            timestampMillis: Long = System.currentTimeMillis(),
            temperatureCelsius: Double? = null,
            noise: SensorNoiseProfile? = null
        ): CalibrationResult? {
            val gyroscope = gyroscopeOf(
                calibrator.estimatedGyroscopeBiasX,
                calibrator.estimatedGyroscopeBiasY,
                calibrator.estimatedGyroscopeBiasZ,
                calibrator.estimatedGyroscopeMg,
                calibrator.estimatedGyroscopeGg,
                calibrator.gyroscopeSensorType
            ) ?: return null
            return CalibrationResult(
                gyroscope = gyroscope,
                timestampMillis = timestampMillis,
                temperatureCelsius = temperatureCelsius,
                noise = noise
            )
        }

        /**
         * Creates a result from a solved magnetometer calibrator.
         *
         * Hard iron is stored in tesla and the matrix is `I + Mm`, see
         * [fromAccelerometerCalibrator].
         *
         * @param calibrator calibrator to read.
         * @param timestampMillis time to store, in milliseconds since the epoch.
         * @param temperatureCelsius device temperature, if known.
         * @param noise estimated noise, if available.
         * @return result with the magnetometer block, or `null` if the calibrator has not solved.
         */
        @JvmStatic
        @JvmOverloads
        fun fromMagnetometerCalibrator(
            calibrator: StaticIntervalMagnetometerCalibrator,
            timestampMillis: Long = System.currentTimeMillis(),
            temperatureCelsius: Double? = null,
            noise: SensorNoiseProfile? = null
        ): CalibrationResult? {
            val magnetometer = magnetometerOf(
                calibrator.estimatedMagnetometerHardIronX,
                calibrator.estimatedMagnetometerHardIronY,
                calibrator.estimatedMagnetometerHardIronZ,
                calibrator.estimatedMagnetometerMm,
                calibrator.magnetometerSensorType
            ) ?: return null
            return CalibrationResult(
                magnetometer = magnetometer,
                timestampMillis = timestampMillis,
                temperatureCelsius = temperatureCelsius,
                noise = noise
            )
        }

        /**
         * Creates a result from a solved accelerometer and gyroscope calibrator.
         *
         * @param calibrator calibrator to read.
         * @param timestampMillis time to store, in milliseconds since the epoch.
         * @param temperatureCelsius device temperature, if known.
         * @param noise estimated noise, if available.
         * @return result with both blocks, or `null` if the calibrator has not solved.
         * @see fromAccelerometerCalibrator
         * @see fromGyroscopeCalibrator
         */
        @JvmStatic
        @JvmOverloads
        fun fromAccelerometerAndGyroscopeCalibrator(
            calibrator: StaticIntervalAccelerometerAndGyroscopeCalibrator,
            timestampMillis: Long = System.currentTimeMillis(),
            temperatureCelsius: Double? = null,
            noise: SensorNoiseProfile? = null
        ): CalibrationResult? {
            val accelerometer = accelerometerOf(
                calibrator.estimatedAccelerometerBiasX,
                calibrator.estimatedAccelerometerBiasY,
                calibrator.estimatedAccelerometerBiasZ,
                calibrator.estimatedAccelerometerMa,
                calibrator.accelerometerSensorType
            ) ?: return null
            val gyroscope = gyroscopeOf(
                calibrator.estimatedGyroscopeBiasX,
                calibrator.estimatedGyroscopeBiasY,
                calibrator.estimatedGyroscopeBiasZ,
                calibrator.estimatedGyroscopeMg,
                calibrator.estimatedGyroscopeGg,
                calibrator.gyroscopeSensorType
            ) ?: return null
            return CalibrationResult(
                accelerometer = accelerometer,
                gyroscope = gyroscope,
                timestampMillis = timestampMillis,
                temperatureCelsius = temperatureCelsius,
                noise = noise
            )
        }

        /**
         * Creates a result from a solved accelerometer, gyroscope and magnetometer calibrator.
         *
         * @param calibrator calibrator to read.
         * @param timestampMillis time to store, in milliseconds since the epoch.
         * @param temperatureCelsius device temperature, if known.
         * @param noise estimated noise, if available.
         * @return result with the three blocks, or `null` if the calibrator has not solved.
         * @see fromAccelerometerCalibrator
         * @see fromGyroscopeCalibrator
         * @see fromMagnetometerCalibrator
         */
        @JvmStatic
        @JvmOverloads
        fun fromAccelerometerGyroscopeAndMagnetometerCalibrator(
            calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
            timestampMillis: Long = System.currentTimeMillis(),
            temperatureCelsius: Double? = null,
            noise: SensorNoiseProfile? = null
        ): CalibrationResult? {
            val accelerometer = accelerometerOf(
                calibrator.estimatedAccelerometerBiasX,
                calibrator.estimatedAccelerometerBiasY,
                calibrator.estimatedAccelerometerBiasZ,
                calibrator.estimatedAccelerometerMa,
                calibrator.accelerometerSensorType
            ) ?: return null
            val gyroscope = gyroscopeOf(
                calibrator.estimatedGyroscopeBiasX,
                calibrator.estimatedGyroscopeBiasY,
                calibrator.estimatedGyroscopeBiasZ,
                calibrator.estimatedGyroscopeMg,
                calibrator.estimatedGyroscopeGg,
                calibrator.gyroscopeSensorType
            ) ?: return null
            val magnetometer = magnetometerOf(
                calibrator.estimatedMagnetometerHardIronX,
                calibrator.estimatedMagnetometerHardIronY,
                calibrator.estimatedMagnetometerHardIronZ,
                calibrator.estimatedMagnetometerMm,
                calibrator.magnetometerSensorType
            ) ?: return null
            return CalibrationResult(
                accelerometer = accelerometer,
                gyroscope = gyroscope,
                magnetometer = magnetometer,
                timestampMillis = timestampMillis,
                temperatureCelsius = temperatureCelsius,
                noise = noise
            )
        }

        private fun accelerometerOf(
            biasX: Double?,
            biasY: Double?,
            biasZ: Double?,
            ma: Matrix?,
            sensorType: AccelerometerSensorType
        ): AccelerometerCalibration? {
            val m = identityPlus(ma)
            if (biasX == null || biasY == null || biasZ == null || m == null) {
                return null
            }
            return finiteOrNull { AccelerometerCalibration(biasX, biasY, biasZ, m, sensorType) }
        }

        private fun gyroscopeOf(
            biasX: Double?,
            biasY: Double?,
            biasZ: Double?,
            mg: Matrix?,
            gg: Matrix?,
            sensorType: GyroscopeSensorType
        ): GyroscopeCalibration? {
            val m = identityPlus(mg)
            if (biasX == null || biasY == null || biasZ == null || m == null) {
                return null
            }
            val g = rowMajor(gg) ?: List(MATRIX_SIZE) { 0.0 }
            return finiteOrNull { GyroscopeCalibration(biasX, biasY, biasZ, m, g, sensorType) }
        }

        private fun magnetometerOf(
            hardIronX: Double?,
            hardIronY: Double?,
            hardIronZ: Double?,
            mm: Matrix?,
            sensorType: MagnetometerSensorType
        ): MagnetometerCalibration? {
            val m = identityPlus(mm)
            if (hardIronX == null || hardIronY == null || hardIronZ == null || m == null) {
                return null
            }
            return finiteOrNull { MagnetometerCalibration(hardIronX, hardIronY, hardIronZ, m, sensorType)
            }
        }

        private fun <T> finiteOrNull(block: () -> T): T? =
            try {
                block()
            } catch (_: IllegalArgumentException) {
                null
            }

        private fun rowMajor(matrix: Matrix?): List<Double>? {
            if (matrix == null || matrix.rows != 3 || matrix.columns != 3) {
                return null
            }
            return List(MATRIX_SIZE) { matrix.getElementAt(it / 3, it % 3) }
        }

        private fun identityPlus(matrix: Matrix?): List<Double>? =
            rowMajor(matrix)?.mapIndexed { i, v -> if (i % 4 == 0) v + 1.0 else v }

        private fun putVector(p: Properties, prefix: String, x: Double, y: Double, z: Double) {
            p.setProperty(prefix + "X", x.toString())
            p.setProperty(prefix + "Y", y.toString())
            p.setProperty(prefix + "Z", z.toString())
        }

        private fun putMatrix(p: Properties, prefix: String, values: List<Double>) {
            values.forEachIndexed { i, v -> p.setProperty("$prefix.$i", v.toString()) }
        }

        private fun putOptional(p: Properties, key: String, value: Double?) {
            value?.let { p.setProperty(key, it.toString()) }
        }

        private fun getString(p: Properties, key: String): String =
            requireNotNull(p.getProperty(key)) { "Missing $key" }

        private fun getRequired(p: Properties, key: String): Double {
            val v = requireNotNull(p.getProperty(key)) { "Missing $key" }
            return v.toDouble()
        }

        private fun getVector(p: Properties, prefix: String): List<Double> =
            listOf("X", "Y", "Z").map { getRequired(p, prefix + it) }

        private fun getMatrix(p: Properties, prefix: String): List<Double> =
            List(MATRIX_SIZE) { getRequired(p, "$prefix.$it") }

        private fun getOptional(p: Properties, key: String): Double? =
            p.getProperty(key)?.toDouble()
    }
}
