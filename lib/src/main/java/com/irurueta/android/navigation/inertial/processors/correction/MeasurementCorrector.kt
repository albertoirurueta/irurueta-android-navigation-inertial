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

package com.irurueta.android.navigation.inertial.processors.correction

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.units.AccelerationConverter
import com.irurueta.units.AccelerationUnit
import com.irurueta.units.AngularSpeedConverter
import com.irurueta.units.AngularSpeedUnit
import com.irurueta.units.MagneticFluxDensityConverter
import com.irurueta.units.MagneticFluxDensityUnit
import kotlin.math.abs

/**
 * Removes systematic sensor errors from raw accelerometer, gyroscope and magnetometer samples.
 *
 * The corrector is independent of how the parameters were obtained (it does not depend on the
 * calibration package): any source of bias and matrices, such as a calibration result, can be
 * written into it with [setAccelerometer], [setGyroscope] and [setMagnetometer].
 *
 * Error models (Groves, sections 4.4.1 to 4.4.3), with all vectors expressed in the same body frame
 * as the samples being corrected (NED body axes, as produced by the library converters) and in SI
 * units:
 *
 * - Accelerometer: `f_raw = b_a + (I + Ma)·f`, hence `f = Ma⁻¹·(f_raw − b_a)`, where `Ma`
 *   is the full scale factor and cross-coupling matrix as used by the calibrators (i.e. it already
 *   includes the identity: the neutral value is the identity matrix).
 * - Gyroscope: `ω_raw = b_g + Mg·ω + Gg·f`, hence `ω = Mg⁻¹·(ω_raw − b_g − Gg·f)`, where
 *   `f` is the specific force (the corrected acceleration is preferred, the raw one is a
 *   first-order approximation) and `Gg` the g-dependent bias matrix in (rad/s)/(m/s²).
 * - Magnetometer: `m_raw = Mm·m + h`, hence `m = Mm⁻¹·(m_raw − h)`, where `h` is the
 *   hard iron vector (tesla) and `Mm` the soft iron matrix.
 *
 * Units: acceleration bias in m/s², angular speed bias in rad/s, `Gg` in (rad/s)/(m/s²), hard
 * iron in tesla, matrices dimensionless (row-major, 9 values). Input triads may be in any unit of
 * their kind: values are converted to SI before correcting, and the result is written in the unit
 * the result triad already has. A magnetometer triad in microtesla (Android) is therefore correct
 * against a hard iron in tesla.
 *
 * Defaults are neutral: zero bias, hard iron and `Gg`, identity matrices. Matrices are inverted
 * once in closed form (adjugate over determinant) when set; correcting a sample does not allocate
 * and the input and result triads may be the same instance.
 *
 * The instance is not thread safe: the setters and resets change the parameters in place. Set
 * the parameters before giving the corrector to a processor and do not change them afterwards
 * while that processor receives samples, or a sample could be corrected with parameters that are
 * only partly updated. To change a calibration, build a new corrector and set it on the processor
 * (its `measurementCorrector` property is volatile), which is what the estimators do.
 *
 * @see "Applying a calibration" page (calibration-application.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc, section "Bias compensation") of the documentation
 * site.
 */
class MeasurementCorrector {

    /** Accelerometer bias in m/s² (x, y, z). */
    private val accelerometerBias = DoubleArray(3)

    /** Inverse of the accelerometer matrix `Ma`, row-major. */
    private val accelerometerInverse = identity()

    /** Gyroscope bias in rad/s (x, y, z). */
    private val gyroscopeBias = DoubleArray(3)

    /** Inverse of the gyroscope matrix `Mg`, row-major. */
    private val gyroscopeInverse = identity()

    /** Gyroscope g-dependent cross-bias matrix `Gg` in (rad/s)/(m/s²), row-major. */
    private val gyroscopeGg = DoubleArray(9)

    /** Magnetometer hard iron in tesla (x, y, z). */
    private val hardIron = DoubleArray(3)

    /** Inverse of the magnetometer matrix `Mm`, row-major. */
    private val magnetometerInverse = identity()

    /** Zero specific force used when the gyroscope is corrected without an accelerometer sample. */
    private val zeroSpecificForce = AccelerationTriad()

    /**
     * Whether accelerometer parameters were set ([setAccelerometer]) and not reset. When `false`
     * the measurement-level [correct] leaves the accelerometer as Android reports it.
     */
    var hasAccelerometer = false
        private set

    /**
     * Whether gyroscope parameters were set ([setGyroscope]) and not reset. When `false` the
     * measurement-level [correct] leaves the gyroscope as Android reports it.
     */
    var hasGyroscope = false
        private set

    /**
     * Whether magnetometer parameters were set ([setMagnetometer]) and not reset. When `false`
     * the measurement-level [correct] leaves the magnetometer as Android reports it.
     */
    var hasMagnetometer = false
        private set

    /**
     * Whether the gyroscope g-dependent cross-bias matrix `Gg` has any non-zero value, in which
     * case the gyroscope can only be corrected together with a specific force.
     */
    var hasGDependentCrossBias = false
        private set

    /**
     * Sets the accelerometer parameters.
     *
     * Nothing is modified if an exception is thrown.
     *
     * @param biasX x coordinate of the bias in m/s².
     * @param biasY y coordinate of the bias in m/s².
     * @param biasZ z coordinate of the bias in m/s².
     * @param ma scale factor and cross-coupling matrix (row-major, 9 values, identity when neutral).
     * @throws IllegalArgumentException if [ma] does not have 9 values, contains a value that is not
     * finite or is singular.
     */
    fun setAccelerometer(biasX: Double, biasY: Double, biasZ: Double, ma: DoubleArray) {
        val inverse = DoubleArray(9)
        invert(ma, inverse)
        accelerometerBias[0] = biasX
        accelerometerBias[1] = biasY
        accelerometerBias[2] = biasZ
        inverse.copyInto(accelerometerInverse)
        hasAccelerometer = true
    }

    /**
     * Sets the gyroscope parameters.
     *
     * Nothing is modified if an exception is thrown.
     *
     * @param biasX x coordinate of the bias in rad/s.
     * @param biasY y coordinate of the bias in rad/s.
     * @param biasZ z coordinate of the bias in rad/s.
     * @param mg scale factor and cross-coupling matrix (row-major, 9 values, identity when neutral).
     * @param gg g-dependent bias matrix in (rad/s)/(m/s²) (row-major, 9 values, zero when neutral).
     * @throws IllegalArgumentException if [gg] does not have 9 values, or if [mg] does not have 9
     * values, contains a value that is not finite or is singular.
     */
    fun setGyroscope(
        biasX: Double,
        biasY: Double,
        biasZ: Double,
        mg: DoubleArray,
        gg: DoubleArray = DoubleArray(9)
    ) {
        require(gg.size == 9) { "gg must have 9 values" }
        val inverse = DoubleArray(9)
        invert(mg, inverse)
        gyroscopeBias[0] = biasX
        gyroscopeBias[1] = biasY
        gyroscopeBias[2] = biasZ
        inverse.copyInto(gyroscopeInverse)
        gg.copyInto(gyroscopeGg)
        hasGDependentCrossBias = gg.any { it != 0.0 }
        hasGyroscope = true
    }

    /**
     * Sets the magnetometer parameters.
     *
     * Nothing is modified if an exception is thrown.
     *
     * @param hardIronX x coordinate of the hard iron in tesla.
     * @param hardIronY y coordinate of the hard iron in tesla.
     * @param hardIronZ z coordinate of the hard iron in tesla.
     * @param mm soft iron matrix (row-major, 9 values, identity when neutral).
     * @throws IllegalArgumentException if [mm] does not have 9 values, contains a value that is not
     * finite or is singular.
     */
    fun setMagnetometer(hardIronX: Double, hardIronY: Double, hardIronZ: Double, mm: DoubleArray) {
        val inverse = DoubleArray(9)
        invert(mm, inverse)
        hardIron[0] = hardIronX
        hardIron[1] = hardIronY
        hardIron[2] = hardIronZ
        inverse.copyInto(magnetometerInverse)
        hasMagnetometer = true
    }

    /**
     * Sets the accelerometer parameters from a matrix.
     *
     * Nothing is modified if an exception is thrown.
     *
     * @param biasX x coordinate of the bias in m/s².
     * @param biasY y coordinate of the bias in m/s².
     * @param biasZ z coordinate of the bias in m/s².
     * @param ma 3x3 scale factor and cross-coupling matrix (identity when neutral). It is not kept.
     * @throws IllegalArgumentException if [ma] is not 3x3, contains a value that is not finite or
     * is singular.
     */
    fun setAccelerometer(biasX: Double, biasY: Double, biasZ: Double, ma: Matrix) {
        setAccelerometer(biasX, biasY, biasZ, rowMajor(ma, "ma"))
    }

    /**
     * Sets the gyroscope parameters from matrices.
     *
     * Nothing is modified if an exception is thrown.
     *
     * @param biasX x coordinate of the bias in rad/s.
     * @param biasY y coordinate of the bias in rad/s.
     * @param biasZ z coordinate of the bias in rad/s.
     * @param mg 3x3 scale factor and cross-coupling matrix (identity when neutral). It is not kept.
     * @param gg 3x3 g-dependent cross-bias matrix in (rad/s)/(m/s²), or `null` for zero. It is not
     * kept.
     * @throws IllegalArgumentException if a matrix is not 3x3, [mg] contains a value that is not
     * finite or is singular.
     */
    fun setGyroscope(biasX: Double, biasY: Double, biasZ: Double, mg: Matrix, gg: Matrix? = null) {
        setGyroscope(
            biasX,
            biasY,
            biasZ,
            rowMajor(mg, "mg"),
            if (gg != null) rowMajor(gg, "gg") else DoubleArray(9)
        )
    }

    /**
     * Sets the magnetometer parameters from a matrix.
     *
     * Nothing is modified if an exception is thrown.
     *
     * @param hardIronX x coordinate of the hard iron in tesla.
     * @param hardIronY y coordinate of the hard iron in tesla.
     * @param hardIronZ z coordinate of the hard iron in tesla.
     * @param mm 3x3 soft iron matrix (identity when neutral). It is not kept.
     * @throws IllegalArgumentException if [mm] is not 3x3, contains a value that is not finite or
     * is singular.
     */
    fun setMagnetometer(hardIronX: Double, hardIronY: Double, hardIronZ: Double, mm: Matrix) {
        setMagnetometer(hardIronX, hardIronY, hardIronZ, rowMajor(mm, "mm"))
    }

    /**
     * Restores the neutral accelerometer parameters (zero bias, identity matrix).
     */
    fun resetAccelerometer() {
        accelerometerBias.fill(0.0)
        setIdentity(accelerometerInverse)
        hasAccelerometer = false
    }

    /**
     * Restores the neutral gyroscope parameters (zero bias and `Gg`, identity matrix).
     */
    fun resetGyroscope() {
        gyroscopeBias.fill(0.0)
        gyroscopeGg.fill(0.0)
        setIdentity(gyroscopeInverse)
        hasGDependentCrossBias = false
        hasGyroscope = false
    }

    /**
     * Restores the neutral magnetometer parameters (zero hard iron, identity matrix).
     */
    fun resetMagnetometer() {
        hardIron.fill(0.0)
        setIdentity(magnetometerInverse)
        hasMagnetometer = false
    }

    /**
     * Corrects an acceleration sample: `f = Ma⁻¹·(f_raw − b_a)`.
     *
     * @param raw raw specific force, in any acceleration unit.
     * @param result receives the corrected specific force in the unit it already has. May be [raw].
     */
    fun correctAcceleration(raw: AccelerationTriad, result: AccelerationTriad) {
        val unit = raw.unit
        val x = toSiAcceleration(raw.valueX, unit) - accelerometerBias[0]
        val y = toSiAcceleration(raw.valueY, unit) - accelerometerBias[1]
        val z = toSiAcceleration(raw.valueZ, unit) - accelerometerBias[2]
        val m = accelerometerInverse
        val resultUnit = result.unit
        result.setValueCoordinates(
            fromSiAcceleration(m[0] * x + m[1] * y + m[2] * z, resultUnit),
            fromSiAcceleration(m[3] * x + m[4] * y + m[5] * z, resultUnit),
            fromSiAcceleration(m[6] * x + m[7] * y + m[8] * z, resultUnit)
        )
    }

    /**
     * Corrects an angular speed sample: `ω = Mg⁻¹·(ω_raw − b_g − Gg·f)`.
     *
     * @param raw raw angular speed, in any angular speed unit.
     * @param specificForce specific force `f` measured at the same instant, in any acceleration
     * unit.
     * @param result receives the corrected angular speed in the unit it already has. May be [raw].
     */
    fun correctAngularSpeed(
        raw: AngularSpeedTriad,
        specificForce: AccelerationTriad,
        result: AngularSpeedTriad
    ) {
        val fUnit = specificForce.unit
        val fx = toSiAcceleration(specificForce.valueX, fUnit)
        val fy = toSiAcceleration(specificForce.valueY, fUnit)
        val fz = toSiAcceleration(specificForce.valueZ, fUnit)
        val g = gyroscopeGg
        val unit = raw.unit
        val x = toSiAngularSpeed(raw.valueX, unit) - gyroscopeBias[0] -
                (g[0] * fx + g[1] * fy + g[2] * fz)
        val y = toSiAngularSpeed(raw.valueY, unit) - gyroscopeBias[1] -
                (g[3] * fx + g[4] * fy + g[5] * fz)
        val z = toSiAngularSpeed(raw.valueZ, unit) - gyroscopeBias[2] -
                (g[6] * fx + g[7] * fy + g[8] * fz)
        val m = gyroscopeInverse
        val resultUnit = result.unit
        result.setValueCoordinates(
            fromSiAngularSpeed(m[0] * x + m[1] * y + m[2] * z, resultUnit),
            fromSiAngularSpeed(m[3] * x + m[4] * y + m[5] * z, resultUnit),
            fromSiAngularSpeed(m[6] * x + m[7] * y + m[8] * z, resultUnit)
        )
    }

    /**
     * Corrects a magnetic flux density sample: `m = Mm⁻¹·(m_raw − h)`.
     *
     * @param raw raw magnetic flux density, in any unit (Android reports microtesla).
     * @param result receives the corrected magnetic flux density in the unit it already has. May
     * be [raw].
     */
    fun correctMagneticFlux(raw: MagneticFluxDensityTriad, result: MagneticFluxDensityTriad) {
        val unit = raw.unit
        val x = toTesla(raw.valueX, unit) - hardIron[0]
        val y = toTesla(raw.valueY, unit) - hardIron[1]
        val z = toTesla(raw.valueZ, unit) - hardIron[2]
        val m = magnetometerInverse
        val resultUnit = result.unit
        result.setValueCoordinates(
            fromTesla(m[0] * x + m[1] * y + m[2] * z, resultUnit),
            fromTesla(m[3] * x + m[4] * y + m[5] * z, resultUnit),
            fromTesla(m[6] * x + m[7] * y + m[8] * z, resultUnit)
        )
    }

    /**
     * Converts an accelerometer measurement into a triad, corrected with the accelerometer
     * parameters when they were set ([hasAccelerometer]): the raw reading is used and the
     * calibration bias replaces the one Android reports. Otherwise the measurement is converted as
     * without a corrector, subtracting the bias Android reports, so that a calibration that does
     * not cover this sensor never removes Android's own compensation.
     *
     * @param measurement accelerometer measurement, in the frame the parameters refer to (NED).
     * @param result instance where the triad is stored.
     * @return `true` if the calibration was applied, `false` if Android's compensation was kept.
     */
    fun correct(measurement: AccelerometerSensorMeasurement, result: AccelerationTriad): Boolean {
        if (!hasAccelerometer) {
            measurement.toTriad(result)
            return false
        }
        measurement.toRawTriad(result)
        correctAcceleration(result, result)
        return true
    }

    /**
     * Converts a gyroscope measurement into a triad, corrected with the gyroscope parameters when
     * they were set ([hasGyroscope]). Otherwise the measurement is converted as without a
     * corrector, subtracting the bias Android reports.
     *
     * The calibrated bias is solved together with `Gg`, so it is only valid when the g-dependent
     * term `Gg·f` is removed too. When [specificForce] is `null` (no accelerometer sample goes with
     * the gyroscope one) and `Gg` is not zero ([hasGDependentCrossBias]), the calibration is not
     * applied and Android's compensation is kept, because Android's bias already absorbs the
     * g-dependent term of a device at rest while the calibrated one does not.
     *
     * @param measurement gyroscope measurement, in the frame the parameters refer to (NED).
     * @param specificForce specific force of the same sample (corrected when the accelerometer is
     * calibrated), or `null` when there is none.
     * @param result instance where the triad is stored.
     * @return `true` if the calibration was applied, `false` if Android's compensation was kept.
     */
    fun correct(
        measurement: GyroscopeSensorMeasurement,
        specificForce: AccelerationTriad?,
        result: AngularSpeedTriad
    ): Boolean {
        if (!hasGyroscope || (specificForce == null && hasGDependentCrossBias)) {
            measurement.toTriad(result)
            return false
        }
        measurement.toRawTriad(result)
        correctAngularSpeed(result, specificForce ?: zeroSpecificForce, result)
        return true
    }

    /**
     * Converts a magnetometer measurement into a triad, corrected with the magnetometer parameters
     * when they were set ([hasMagnetometer]). Otherwise the measurement is converted as without a
     * corrector, subtracting the hard iron Android reports. The unit of the measurement
     * (microtesla) is kept.
     *
     * @param measurement magnetometer measurement, in the frame the parameters refer to (NED).
     * @param result instance where the triad is stored.
     * @return `true` if the calibration was applied, `false` if Android's compensation was kept.
     */
    fun correct(
        measurement: MagnetometerSensorMeasurement,
        result: MagneticFluxDensityTriad
    ): Boolean {
        if (!hasMagnetometer) {
            measurement.toTriad(result)
            return false
        }
        measurement.toRawTriad(result)
        correctMagneticFlux(result, result)
        return true
    }

    /**
     * Converts an acceleration to m/s². No conversion is done when the unit is already the SI one.
     *
     * @param value value in [unit].
     * @param unit unit of the value.
     * @return the value in m/s².
     */
    private fun toSiAcceleration(value: Double, unit: AccelerationUnit) =
        if (unit == AccelerationUnit.METERS_PER_SQUARED_SECOND) value
        else AccelerationConverter.convert(value, unit, AccelerationUnit.METERS_PER_SQUARED_SECOND)

    /**
     * Converts an acceleration in m/s² to another unit. No conversion is done when the unit is already the SI one.
     *
     * @param value value in m/s².
     * @param unit unit to convert to.
     * @return the value in [unit].
     */
    private fun fromSiAcceleration(value: Double, unit: AccelerationUnit) =
        if (unit == AccelerationUnit.METERS_PER_SQUARED_SECOND) value
        else AccelerationConverter.convert(value, AccelerationUnit.METERS_PER_SQUARED_SECOND, unit)

    /**
     * Converts an angular speed to rad/s. No conversion is done when the unit is already the SI one.
     *
     * @param value value in [unit].
     * @param unit unit of the value.
     * @return the value in rad/s.
     */
    private fun toSiAngularSpeed(value: Double, unit: AngularSpeedUnit) =
        if (unit == AngularSpeedUnit.RADIANS_PER_SECOND) value
        else AngularSpeedConverter.convert(value, unit, AngularSpeedUnit.RADIANS_PER_SECOND)

    /**
     * Converts an angular speed in rad/s to another unit. No conversion is done when the unit is already the SI one.
     *
     * @param value value in rad/s.
     * @param unit unit to convert to.
     * @return the value in [unit].
     */
    private fun fromSiAngularSpeed(value: Double, unit: AngularSpeedUnit) =
        if (unit == AngularSpeedUnit.RADIANS_PER_SECOND) value
        else AngularSpeedConverter.convert(value, AngularSpeedUnit.RADIANS_PER_SECOND, unit)

    /**
     * Converts a magnetic flux density to tesla. No conversion is done when the unit is already the SI one.
     *
     * @param value value in [unit].
     * @param unit unit of the value.
     * @return the value in tesla.
     */
    private fun toTesla(value: Double, unit: MagneticFluxDensityUnit) =
        if (unit == MagneticFluxDensityUnit.TESLA) value
        else MagneticFluxDensityConverter.convert(value, unit, MagneticFluxDensityUnit.TESLA)

    /**
     * Converts a magnetic flux density in tesla to another unit. No conversion is done when the unit is already the SI one.
     *
     * @param value value in tesla.
     * @param unit unit to convert to.
     * @return the value in [unit].
     */
    private fun fromTesla(value: Double, unit: MagneticFluxDensityUnit) =
        if (unit == MagneticFluxDensityUnit.TESLA) value
        else MagneticFluxDensityConverter.convert(value, MagneticFluxDensityUnit.TESLA, unit)

    /** Constants and 3x3 matrix helpers working on row-major arrays. */
    companion object {
        /**
         * Relative determinant threshold below which a matrix is considered singular:
         * `|det| ≤ EPS·(max|aᵢⱼ|)³`.
         */
        private const val SINGULAR_EPS = 1e-12

        /**
         * Creates a 3x3 identity matrix.
         *
         * @return a new row-major array with the identity.
         */
        private fun identity() = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

        /**
         * Sets a 3x3 matrix to the identity.
         *
         * @param m row-major array to modify.
         */
        private fun setIdentity(m: DoubleArray) {
            m.fill(0.0)
            m[0] = 1.0
            m[4] = 1.0
            m[8] = 1.0
        }

        /**
         * Closed-form 3x3 inverse (adjugate / determinant) of row-major [a] into [result].
         *
         * @param a matrix to invert, 9 values in row-major order.
         * @param result array of 9 values where the inverse is stored in row-major order. It is
         * only written when [a] is valid.
         * @throws IllegalArgumentException if [a] does not have 9 values, contains a value that
         * is not finite or is singular (`|det| ≤ 1e-12·(max|aᵢⱼ|)³`).
         */
        private fun invert(a: DoubleArray, result: DoubleArray) {
            require(a.size == 9) { "matrix must have 9 values" }
            require(a.all { it.isFinite() }) { "matrix must be finite" }
            val c00 = a[4] * a[8] - a[5] * a[7]
            val c01 = a[5] * a[6] - a[3] * a[8]
            val c02 = a[3] * a[7] - a[4] * a[6]
            val det = a[0] * c00 + a[1] * c01 + a[2] * c02
            var max = 0.0
            for (v in a) {
                max = maxOf(max, abs(v))
            }
            require(max > 0.0 && abs(det) > SINGULAR_EPS * max * max * max) {
                "matrix is singular"
            }
            val inv = 1.0 / det
            result[0] = c00 * inv
            result[1] = (a[2] * a[7] - a[1] * a[8]) * inv
            result[2] = (a[1] * a[5] - a[2] * a[4]) * inv
            result[3] = c01 * inv
            result[4] = (a[0] * a[8] - a[2] * a[6]) * inv
            result[5] = (a[2] * a[3] - a[0] * a[5]) * inv
            result[6] = c02 * inv
            result[7] = (a[1] * a[6] - a[0] * a[7]) * inv
            result[8] = (a[0] * a[4] - a[1] * a[3]) * inv
        }

        /**
         * Copies a 3x3 matrix into a new row-major array.
         *
         * @param matrix matrix to copy.
         * @param name name of the matrix, used in the error message.
         * @return a new array with the 9 values in row-major order.
         * @throws IllegalArgumentException if the matrix is not 3x3.
         */
        private fun rowMajor(matrix: Matrix, name: String): DoubleArray {
            require(matrix.rows == 3 && matrix.columns == 3) { "$name must be 3x3" }
            return matrix.toArray(false)
        }
    }
}
