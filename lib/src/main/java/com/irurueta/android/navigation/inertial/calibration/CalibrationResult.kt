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
import java.util.Objects
import java.util.Properties

/** Number of rows and columns of the calibration matrices. */
private const val MATRIX_ROWS = 3

/** Number of values of a calibration matrix. */
private const val MATRIX_SIZE = MATRIX_ROWS * MATRIX_ROWS

/**
 * Requires a value to be finite.
 *
 * @param value value to check.
 * @param name name of the value, used in the error message.
 * @throws IllegalArgumentException if the value is NaN or infinite.
 */
private fun requireFinite(value: Double, name: String) {
    require(value.isFinite()) { "$name must be finite" }
}

/**
 * Requires a matrix to be 3x3 with finite values and returns a private copy of it.
 *
 * [Matrix] is mutable, so the calibration blocks never keep the instance they are given: they keep
 * this copy, and hand out copies too.
 *
 * @param matrix matrix to check.
 * @param name name of the matrix, used in the error message.
 * @return a copy of the matrix.
 * @throws IllegalArgumentException if the matrix is not 3x3 or has a value that is not finite.
 */
private fun copyOfMatrix(matrix: Matrix, name: String): Matrix {
    require(matrix.rows == MATRIX_ROWS && matrix.columns == MATRIX_ROWS) {
        "$name must be ${MATRIX_ROWS}x$MATRIX_ROWS"
    }
    for (row in 0 until MATRIX_ROWS) {
        for (column in 0 until MATRIX_ROWS) {
            requireFinite(matrix.getElementAt(row, column), "$name[$row, $column]")
        }
    }
    return Matrix(matrix)
}

/**
 * Creates a new 3x3 identity matrix.
 *
 * @return a new identity matrix.
 */
private fun identityMatrix(): Matrix = Matrix.identity(MATRIX_ROWS, MATRIX_ROWS)

/**
 * Creates a new 3x3 matrix of zeros.
 *
 * @return a new zero matrix.
 */
private fun zeroMatrix(): Matrix = Matrix(MATRIX_ROWS, MATRIX_ROWS)

/**
 * Accelerometer calibration parameters, expressed in the body (device) frame and SI units.
 *
 * The calibrated specific force is `f = Ma^-1 * (f_measured - bias)`.
 *
 * The instance is immutable: [Matrix] is mutable, so the matrix given at construction is copied and
 * [ma] returns a new copy on every call (use [getMa] to reuse an instance).
 *
 * @property biasX bias along the x axis in m/s². Must be finite.
 * @property biasY bias along the y axis in m/s². Must be finite.
 * @property biasZ bias along the z axis in m/s². Must be finite.
 * @param ma scale factor and cross coupling matrix (dimensionless), 3x3 with finite values.
 * Defaults to the identity. It is copied.
 * @property sensorType sensor type the parameters were solved with. A bias solved from the
 * uncalibrated type includes the bias Android removes in the calibrated type, so the parameters are
 * only valid for measurements of this same type (see [CalibrationResult.requireSensorTypes]).
 * @throws IllegalArgumentException if any value is not finite or `ma` is not 3x3.
 * @see "Applying a calibration" page (calibration-application.adoc) of the documentation site.
 * @see "Calibration" page (calibration.adoc, section "Results") of the documentation site.
 */
class AccelerometerCalibration(
    val biasX: Double = 0.0,
    val biasY: Double = 0.0,
    val biasZ: Double = 0.0,
    ma: Matrix = identityMatrix(),
    val sensorType: AccelerometerSensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
) {
    /** Private copy of the scale factor and cross coupling matrix. */
    private val maMatrix: Matrix

    init {
        requireFinite(biasX, "biasX")
        requireFinite(biasY, "biasY")
        requireFinite(biasZ, "biasZ")
        maMatrix = copyOfMatrix(ma, "ma")
    }

    /**
     * Scale factor and cross coupling matrix (dimensionless, 3x3). A new copy is returned on every
     * call, so modifying it has no effect on this instance.
     */
    val ma: Matrix
        get() = Matrix(maMatrix)

    /**
     * Copies the scale factor and cross coupling matrix into the provided instance.
     *
     * @param result instance where the matrix is stored. It is resized if needed.
     */
    fun getMa(result: Matrix) {
        result.copyFrom(maMatrix)
    }

    /**
     * Indicates whether another object is an accelerometer calibration with the same values.
     *
     * @param other object to compare.
     * @return `true` if both have the same bias, matrix and sensor type.
     */
    override fun equals(other: Any?): Boolean =
        this === other || (other is AccelerometerCalibration && biasX == other.biasX &&
                biasY == other.biasY && biasZ == other.biasZ && maMatrix == other.maMatrix &&
                sensorType == other.sensorType)

    /**
     * Computes a hash code consistent with [equals].
     *
     * @return hash code.
     */
    override fun hashCode(): Int = Objects.hash(biasX, biasY, biasZ, maMatrix, sensorType)

    /**
     * Returns a text with the values of this calibration.
     *
     * @return text representation.
     */
    override fun toString(): String =
        "AccelerometerCalibration(biasX=$biasX, biasY=$biasY, biasZ=$biasZ, " +
                "ma=${maMatrix.toArray(false).contentToString()}, sensorType=$sensorType)"
}

/**
 * Gyroscope calibration parameters, expressed in the body (device) frame and SI units.
 *
 * The instance is immutable: [Matrix] is mutable, so the matrices given at construction are copied
 * and [mg] and [gg] return a new copy on every call (use [getMg] and [getGg] to reuse an instance).
 *
 * @property biasX bias along the x axis in rad/s. Must be finite.
 * @property biasY bias along the y axis in rad/s. Must be finite.
 * @property biasZ bias along the z axis in rad/s. Must be finite.
 * @param mg scale factor and cross coupling matrix (dimensionless), 3x3 with finite values.
 * Defaults to the identity. It is copied.
 * @param gg g-sensitivity matrix in (rad/s)/(m/s²), 3x3 with finite values. Defaults to zero. It is
 * copied.
 * @property sensorType sensor type the parameters were solved with. A bias solved from the
 * uncalibrated type includes the bias Android removes in the calibrated type, so the parameters are
 * only valid for measurements of this same type (see [CalibrationResult.requireSensorTypes]).
 * @throws IllegalArgumentException if any value is not finite or a matrix is not 3x3.
 * @see "Applying a calibration" page (calibration-application.adoc) of the documentation site.
 * @see "Calibration" page (calibration.adoc, section "Results") of the documentation site.
 */
class GyroscopeCalibration(
    val biasX: Double = 0.0,
    val biasY: Double = 0.0,
    val biasZ: Double = 0.0,
    mg: Matrix = identityMatrix(),
    gg: Matrix = zeroMatrix(),
    val sensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
) {
    /** Private copy of the scale factor and cross coupling matrix. */
    private val mgMatrix: Matrix

    /** Private copy of the g-sensitivity matrix. */
    private val ggMatrix: Matrix

    init {
        requireFinite(biasX, "biasX")
        requireFinite(biasY, "biasY")
        requireFinite(biasZ, "biasZ")
        mgMatrix = copyOfMatrix(mg, "mg")
        ggMatrix = copyOfMatrix(gg, "gg")
    }

    /**
     * Scale factor and cross coupling matrix (dimensionless, 3x3). A new copy is returned on every
     * call, so modifying it has no effect on this instance.
     */
    val mg: Matrix
        get() = Matrix(mgMatrix)

    /**
     * G-sensitivity matrix in (rad/s)/(m/s²) (3x3). A new copy is returned on every call, so
     * modifying it has no effect on this instance.
     */
    val gg: Matrix
        get() = Matrix(ggMatrix)

    /**
     * Copies the scale factor and cross coupling matrix into the provided instance.
     *
     * @param result instance where the matrix is stored. It is resized if needed.
     */
    fun getMg(result: Matrix) {
        result.copyFrom(mgMatrix)
    }

    /**
     * Copies the g-sensitivity matrix into the provided instance.
     *
     * @param result instance where the matrix is stored. It is resized if needed.
     */
    fun getGg(result: Matrix) {
        result.copyFrom(ggMatrix)
    }

    /**
     * Indicates whether another object is a gyroscope calibration with the same values.
     *
     * @param other object to compare.
     * @return `true` if both have the same bias, matrices and sensor type.
     */
    override fun equals(other: Any?): Boolean =
        this === other || (other is GyroscopeCalibration && biasX == other.biasX &&
                biasY == other.biasY && biasZ == other.biasZ && mgMatrix == other.mgMatrix &&
                ggMatrix == other.ggMatrix && sensorType == other.sensorType)

    /**
     * Computes a hash code consistent with [equals].
     *
     * @return hash code.
     */
    override fun hashCode(): Int =
        Objects.hash(biasX, biasY, biasZ, mgMatrix, ggMatrix, sensorType)

    /**
     * Returns a text with the values of this calibration.
     *
     * @return text representation.
     */
    override fun toString(): String =
        "GyroscopeCalibration(biasX=$biasX, biasY=$biasY, biasZ=$biasZ, " +
                "mg=${mgMatrix.toArray(false).contentToString()}, " +
                "gg=${ggMatrix.toArray(false).contentToString()}, sensorType=$sensorType)"
}

/**
 * Magnetometer calibration parameters, expressed in the body (device) frame and SI units.
 *
 * The instance is immutable: [Matrix] is mutable, so the matrix given at construction is copied and
 * [mm] returns a new copy on every call (use [getMm] to reuse an instance).
 *
 * @property hardIronX hard iron along the x axis in tesla (not microtesla). Must be finite.
 * @property hardIronY hard iron along the y axis in tesla. Must be finite.
 * @property hardIronZ hard iron along the z axis in tesla. Must be finite.
 * @param mm soft iron matrix (dimensionless), 3x3 with finite values. Defaults to the identity. It
 * is copied.
 * @property sensorType sensor type the parameters were solved with. A bias solved from the
 * uncalibrated type includes the bias Android removes in the calibrated type, so the parameters are
 * only valid for measurements of this same type (see [CalibrationResult.requireSensorTypes]).
 * @throws IllegalArgumentException if any value is not finite or `mm` is not 3x3.
 * @see "Applying a calibration" page (calibration-application.adoc) of the documentation site.
 * @see "Calibration" page (calibration.adoc, section "Results") of the documentation site.
 */
class MagnetometerCalibration(
    val hardIronX: Double = 0.0,
    val hardIronY: Double = 0.0,
    val hardIronZ: Double = 0.0,
    mm: Matrix = identityMatrix(),
    val sensorType: MagnetometerSensorType = MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
) {
    /** Private copy of the soft iron matrix. */
    private val mmMatrix: Matrix

    init {
        requireFinite(hardIronX, "hardIronX")
        requireFinite(hardIronY, "hardIronY")
        requireFinite(hardIronZ, "hardIronZ")
        mmMatrix = copyOfMatrix(mm, "mm")
    }

    /**
     * Soft iron matrix (dimensionless, 3x3). A new copy is returned on every call, so modifying it
     * has no effect on this instance.
     */
    val mm: Matrix
        get() = Matrix(mmMatrix)

    /**
     * Copies the soft iron matrix into the provided instance.
     *
     * @param result instance where the matrix is stored. It is resized if needed.
     */
    fun getMm(result: Matrix) {
        result.copyFrom(mmMatrix)
    }

    /**
     * Indicates whether another object is a magnetometer calibration with the same values.
     *
     * @param other object to compare.
     * @return `true` if both have the same hard iron, matrix and sensor type.
     */
    override fun equals(other: Any?): Boolean =
        this === other || (other is MagnetometerCalibration && hardIronX == other.hardIronX &&
                hardIronY == other.hardIronY && hardIronZ == other.hardIronZ &&
                mmMatrix == other.mmMatrix && sensorType == other.sensorType)

    /**
     * Computes a hash code consistent with [equals].
     *
     * @return hash code.
     */
    override fun hashCode(): Int =
        Objects.hash(hardIronX, hardIronY, hardIronZ, mmMatrix, sensorType)

    /**
     * Returns a text with the values of this calibration.
     *
     * @return text representation.
     */
    override fun toString(): String =
        "MagnetometerCalibration(hardIronX=$hardIronX, hardIronY=$hardIronY, " +
                "hardIronZ=$hardIronZ, mm=${mmMatrix.toArray(false).contentToString()}, " +
                "sensorType=$sensorType)"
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
 * @see "Applying a calibration" page (calibration-application.adoc) of the documentation site.
 * @see "Calibration" page (calibration.adoc, section "Results") of the documentation site.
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
            corrector.setAccelerometer(it.biasX, it.biasY, it.biasZ, it.ma)
        }
        gyroscope?.let {
            corrector.setGyroscope(
                it.biasX, it.biasY, it.biasZ, it.mg, it.gg
            )
        }
        magnetometer?.let {
            corrector.setMagnetometer(
                it.hardIronX, it.hardIronY, it.hardIronZ, it.mm
            )
        }
        return corrector
    }

    /**
     * Serialization format constants and the factories that restore a result or build it from a
     * solved calibrator.
     */
    companion object {
        /** Current serialization format version. */
        const val VERSION = 1

        /** Key of the serialization format version. */
        private const val KEY_VERSION = "version"

        /** Key of the time the calibration was solved, in milliseconds since the epoch. */
        private const val KEY_TIMESTAMP = "timestampMillis"

        /** Key of the optional temperature, in degrees Celsius. */
        private const val KEY_TEMPERATURE = "temperatureCelsius"

        /** Key of the sensor type the accelerometer block was solved with. */
        private const val KEY_ACCELEROMETER_TYPE = "accelerometer.sensorType"

        /** Key of the sensor type the gyroscope block was solved with. */
        private const val KEY_GYROSCOPE_TYPE = "gyroscope.sensorType"

        /** Key of the sensor type the magnetometer block was solved with. */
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

        /**
         * Builds the accelerometer block from the values estimated by a calibrator.
         *
         * @param biasX estimated bias along x in m/s², or `null` if not solved.
         * @param biasY estimated bias along y in m/s², or `null` if not solved.
         * @param biasZ estimated bias along z in m/s², or `null` if not solved.
         * @param ma estimated scale factor and cross coupling errors (`M`, so that the full matrix
         * is `I + M`), or `null` if not solved.
         * @param sensorType sensor type the calibrator used.
         * @return the block, or `null` if any value is missing, is not finite or `ma` is not 3x3.
         */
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
            return validOrNull { AccelerometerCalibration(biasX, biasY, biasZ, m, sensorType) }
        }

        /**
         * Builds the gyroscope block from the values estimated by a calibrator.
         *
         * @param biasX estimated bias along x in rad/s, or `null` if not solved.
         * @param biasY estimated bias along y in rad/s, or `null` if not solved.
         * @param biasZ estimated bias along z in rad/s, or `null` if not solved.
         * @param mg estimated scale factor and cross coupling errors (`M`, so that the full matrix
         * is `I + M`), or `null` if not solved.
         * @param gg estimated g-sensitivity matrix, or `null` to use zero.
         * @param sensorType sensor type the calibrator used.
         * @return the block, or `null` if any required value is missing, is not finite or a matrix
         * is not 3x3.
         */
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
            val g = gg ?: zeroMatrix()
            return validOrNull { GyroscopeCalibration(biasX, biasY, biasZ, m, g, sensorType) }
        }

        /**
         * Builds the magnetometer block from the values estimated by a calibrator.
         *
         * @param hardIronX estimated hard iron along x in tesla, or `null` if not solved.
         * @param hardIronY estimated hard iron along y in tesla, or `null` if not solved.
         * @param hardIronZ estimated hard iron along z in tesla, or `null` if not solved.
         * @param mm estimated soft iron errors (`M`, so that the full matrix is `I + M`), or
         * `null` if not solved.
         * @param sensorType sensor type the calibrator used.
         * @return the block, or `null` if any value is missing, is not finite or `mm` is not 3x3.
         */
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
            return validOrNull {
                MagnetometerCalibration(hardIronX, hardIronY, hardIronZ, m, sensorType)
            }
        }

        /**
         * Runs a block that builds a calibration block and returns `null` when its values are
         * rejected.
         *
         * @param block builder to run.
         * @return the built value, or `null` if the builder throws [IllegalArgumentException].
         */
        private fun <T> validOrNull(block: () -> T): T? =
            try {
                block()
            } catch (_: IllegalArgumentException) {
                null
            }

        /**
         * Adds the identity to an error matrix reported by a calibrator. Calibrators report the
         * scale factor and cross coupling errors `M` of the model `measured = bias + (I + M) true`,
         * while the calibration blocks hold the full matrix `I + M`.
         *
         * @param matrix 3x3 error matrix, or `null`.
         * @return a new matrix `I + M`, or `null` if the matrix is `null` or is not 3x3.
         */
        private fun identityPlus(matrix: Matrix?): Matrix? {
            if (matrix == null || matrix.rows != MATRIX_ROWS || matrix.columns != MATRIX_ROWS) {
                return null
            }
            val result = Matrix(matrix)
            for (i in 0 until MATRIX_ROWS) {
                result.setElementAt(i, i, result.getElementAt(i, i) + 1.0)
            }
            return result
        }

        /**
         * Stores the three coordinates of a vector under the keys `<prefix>X`, `<prefix>Y` and
         * `<prefix>Z`.
         *
         * @param p properties to write to.
         * @param prefix key prefix.
         * @param x x coordinate.
         * @param y y coordinate.
         * @param z z coordinate.
         */
        private fun putVector(p: Properties, prefix: String, x: Double, y: Double, z: Double) {
            p.setProperty(prefix + "X", x.toString())
            p.setProperty(prefix + "Y", y.toString())
            p.setProperty(prefix + "Z", z.toString())
        }

        /**
         * Stores the values of a 3x3 matrix in row-major order under the keys `<prefix>.0` to
         * `<prefix>.8`.
         *
         * @param p properties to write to.
         * @param prefix key prefix.
         * @param matrix matrix to store.
         */
        private fun putMatrix(p: Properties, prefix: String, matrix: Matrix) {
            for (i in 0 until MATRIX_SIZE) {
                val value = matrix.getElementAt(i / MATRIX_ROWS, i % MATRIX_ROWS)
                p.setProperty("$prefix.$i", value.toString())
            }
        }

        /**
         * Stores a value when it is not `null`.
         *
         * @param p properties to write to.
         * @param key key of the value.
         * @param value value to store, or `null` to store nothing.
         */
        private fun putOptional(p: Properties, key: String, value: Double?) {
            value?.let { p.setProperty(key, it.toString()) }
        }

        /**
         * Reads a required text value.
         *
         * @param p properties to read from.
         * @param key key of the value.
         * @return the value.
         * @throws IllegalArgumentException if the key is missing.
         */
        private fun getString(p: Properties, key: String): String =
            requireNotNull(p.getProperty(key)) { "Missing $key" }

        /**
         * Reads a required number.
         *
         * @param p properties to read from.
         * @param key key of the value.
         * @return the value.
         * @throws IllegalArgumentException if the key is missing.
         * @throws NumberFormatException if the value is not a number.
         */
        private fun getRequired(p: Properties, key: String): Double {
            val v = requireNotNull(p.getProperty(key)) { "Missing $key" }
            return v.toDouble()
        }

        /**
         * Reads the three coordinates of a vector stored by [putVector].
         *
         * @param p properties to read from.
         * @param prefix key prefix.
         * @return the x, y and z coordinates.
         * @throws IllegalArgumentException if a key is missing.
         * @throws NumberFormatException if a value is not a number.
         */
        private fun getVector(p: Properties, prefix: String): List<Double> =
            listOf("X", "Y", "Z").map { getRequired(p, prefix + it) }

        /**
         * Reads a 3x3 matrix stored by [putMatrix].
         *
         * @param p properties to read from.
         * @param prefix key prefix.
         * @return a new matrix.
         * @throws IllegalArgumentException if a key is missing.
         * @throws NumberFormatException if a value is not a number.
         */
        private fun getMatrix(p: Properties, prefix: String): Matrix {
            val result = Matrix(MATRIX_ROWS, MATRIX_ROWS)
            for (i in 0 until MATRIX_SIZE) {
                result.setElementAt(
                    i / MATRIX_ROWS,
                    i % MATRIX_ROWS,
                    getRequired(p, "$prefix.$i")
                )
            }
            return result
        }

        /**
         * Reads an optional number.
         *
         * @param p properties to read from.
         * @param key key of the value.
         * @return the value, or `null` if the key is missing.
         * @throws NumberFormatException if the value is not a number.
         */
        private fun getOptional(p: Properties, key: String): Double? =
            p.getProperty(key)?.toDouble()
    }
}
