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

import android.location.Location
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.CalibrationRunResult
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.SensorTruth
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.StaticIntervalSimulator
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.units.AccelerationUnit
import com.irurueta.units.AngularSpeedUnit
import com.irurueta.units.MagneticFluxDensityUnit
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.sqrt

/**
 * Tests the join between solved calibrators (simulated session with [ImuErrorModel.TYPICAL_PHONE])
 * and [CalibrationResult] / [MeasurementCorrector].
 *
 * The model of the calibrators is `measured = b + (I + M) * x`, so a raw sample is built from the
 * injected truth and the corrector must bring it back to `x` within the recovery tolerance of the
 * calibration (the antisymmetric part of M is unobservable, see the simulation tests).
 */
@RunWith(RobolectricTestRunner::class)
class CalibrationResultCalibratorsTest {

    private val context = CalibrationSimulationRunner.newContext()

    @Test
    fun fromAccelerometerCalibrator_whenSolved_correctorRemovesInjectedErrors() {
        for (rate in RATES) {
            val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
            val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location())
            val run = CalibrationSimulationRunner.run(calibrator, simulation)
            assertTrue("rate $rate", run.solved)

            val result = CalibrationResult.fromAccelerometerCalibrator(calibrator, 5L, 21.5)

            val calibration = requireNotNull(result)
            assertNull(calibration.gyroscope)
            assertNull(calibration.magnetometer)
            assertEquals(5L, calibration.timestampMillis)
            assertEquals(21.5, calibration.temperatureCelsius!!, 0.0)
            assertAccelerationCorrected(calibration, run.truth.accelerometer, rate)
        }
    }

    @Test
    fun fromGyroscopeCalibrator_whenSolved_storesIdentityPlusMgAndZeroGg() {
        val simulation = StaticIntervalSimulator.simulate(200, ImuErrorModel.TYPICAL_PHONE)
        val calibrator = StaticIntervalGyroscopeCalibrator(context)
        val run = CalibrationSimulationRunner.run(calibrator, simulation)
        assertTrue(run.solved)

        val result = requireNotNull(CalibrationResult.fromGyroscopeCalibrator(calibrator))

        val gyroscope = requireNotNull(result.gyroscope)
        assertNull(result.accelerometer)
        assertEquals(1.0 + calibrator.estimatedGyroscopeSx!!, gyroscope.mg.getElementAt(0, 0), 1e-12)
        assertEquals(calibrator.estimatedGyroscopeMxy!!, gyroscope.mg.getElementAt(0, 1), 1e-12)
        assertEquals(calibrator.estimatedGyroscopeBiasZ!!, gyroscope.biasZ, 0.0)
        assertEquals(3, gyroscope.gg.rows)
        assertEquals(3, gyroscope.gg.columns)
        assertEquals(gyroscope, CalibrationResult.fromProperties(result.toProperties()).gyroscope)
    }

    @Test
    fun fromMagnetometerCalibrator_whenSolved_correctorRemovesHardIron() {
        val simulation = StaticIntervalSimulator.simulate(200, ImuErrorModel.TYPICAL_PHONE)
        val calibrator = StaticIntervalMagnetometerCalibrator(context, location = location())
        val run = CalibrationSimulationRunner.run(calibrator, simulation)
        assertTrue(run.solved)

        val result = CalibrationResult.fromMagnetometerCalibrator(calibrator)

        val calibration = requireNotNull(result)
        assertNull(calibration.accelerometer)
        val truth = run.truth.magnetometer
        // hard iron is in tesla: it is the injected microtesla bias scaled by 1e-6
        val magnetometer = requireNotNull(calibration.magnetometer)
        assertEquals(truth.bias[0], magnetometer.hardIronX, 1e-6)
        assertEquals(truth.bias[1], magnetometer.hardIronY, 1e-6)
        assertEquals(truth.bias[2], magnetometer.hardIronZ, 1e-6)
        assertMagneticFluxCorrected(calibration, truth)
    }

    @Test
    fun fromAccelerometerAndGyroscopeCalibrator_whenSolved_correctorRemovesInjectedErrors() {
        for (rate in RATES) {
            val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
            val calibrator = StaticIntervalAccelerometerAndGyroscopeCalibrator(context, location = location())
            val run = CalibrationSimulationRunner.run(calibrator, simulation)
            assertTrue("rate $rate", run.solved)

            val result = CalibrationResult.fromAccelerometerAndGyroscopeCalibrator(calibrator)

            val calibration = requireNotNull(result)
            assertNull(calibration.magnetometer)
            assertAccelerationCorrected(calibration, run.truth.accelerometer, rate)
            assertAngularSpeedCorrected(calibration, run, rate)
        }
    }

    @Test
    fun fromAccelerometerGyroscopeAndMagnetometerCalibrator_whenSolved_correctorRemovesInjectedErrors() {
        for (rate in RATES) {
            val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
            val calibrator = StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(
                context,
                location = location()
            )
            val run = CalibrationSimulationRunner.run(calibrator, simulation)
            assertTrue("rate $rate", run.solved)

            val result = CalibrationResult.fromAccelerometerGyroscopeAndMagnetometerCalibrator(calibrator)

            val calibration = requireNotNull(result)
            assertNotNull(calibration.magnetometer)
            assertAccelerationCorrected(calibration, run.truth.accelerometer, rate)
            assertAngularSpeedCorrected(calibration, run, rate)
            assertMagneticFluxCorrected(calibration, run.truth.magnetometer)
        }
    }

    @Test
    fun fromCalibrator_whenNotSolved_returnsNull() {
        assertNull(CalibrationResult.fromAccelerometerCalibrator(StaticIntervalAccelerometerCalibrator(context)))
        assertNull(CalibrationResult.fromGyroscopeCalibrator(StaticIntervalGyroscopeCalibrator(context)))
        assertNull(CalibrationResult.fromMagnetometerCalibrator(StaticIntervalMagnetometerCalibrator(context)))
        assertNull(
            CalibrationResult.fromAccelerometerAndGyroscopeCalibrator(
                StaticIntervalAccelerometerAndGyroscopeCalibrator(context)
            )
        )
        assertNull(
            CalibrationResult.fromAccelerometerGyroscopeAndMagnetometerCalibrator(
                StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(context)
            )
        )
    }

    private fun assertAccelerationCorrected(calibration: CalibrationResult, truth: SensorTruth, rate: Int) {
        val corrector = calibration.toMeasurementCorrector()
        val x = doubleArrayOf(1.0, -2.0, 9.80665)
        val raw = apply(truth, x)
        val corrected = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)

        corrector.correctAcceleration(AccelerationTriad(raw[0], raw[1], raw[2]), corrected)

        val after = error(corrected.valueX, corrected.valueY, corrected.valueZ, x)
        val before = error(raw[0], raw[1], raw[2], x)
        assertTrue("rate $rate after $after", after < 2e-2)
        assertTrue("rate $rate after $after before $before", after < before / 2.0)
    }

    private fun assertAngularSpeedCorrected(calibration: CalibrationResult, run: CalibrationRunResult, rate: Int) {
        val corrector = calibration.toMeasurementCorrector()
        val truth = run.truth.gyroscope
        val x = doubleArrayOf(0.5, -0.3, 0.2)
        val raw = apply(truth, x)
        val corrected = AngularSpeedTriad(AngularSpeedUnit.RADIANS_PER_SECOND)

        corrector.correctAngularSpeed(
            AngularSpeedTriad(raw[0], raw[1], raw[2]),
            AccelerationTriad(0.0, 0.0, 0.0),
            corrected
        )

        val after = error(corrected.valueX, corrected.valueY, corrected.valueZ, x)
        val before = error(raw[0], raw[1], raw[2], x)
        assertTrue("rate $rate after $after", after < 5e-3)
        // the unobservable antisymmetric part of M limits the improvement
        assertTrue("rate $rate after $after before $before", after < before)
    }

    private fun assertMagneticFluxCorrected(calibration: CalibrationResult, truth: SensorTruth) {
        val corrector = calibration.toMeasurementCorrector()
        // zero field isolates the hard iron: soft iron is recovered up to a global scale only
        // (see CLAUDE.md), which would add an error proportional to the field
        val x = doubleArrayOf(0.0, 0.0, 0.0)
        val raw = apply(truth, x)
        val corrected = MagneticFluxDensityTriad(MagneticFluxDensityUnit.TESLA)

        corrector.correctMagneticFlux(
            MagneticFluxDensityTriad(
                MagneticFluxDensityUnit.TESLA, raw[0], raw[1], raw[2]
            ),
            corrected
        )

        val after = error(corrected.valueX, corrected.valueY, corrected.valueZ, x)
        val before = error(raw[0], raw[1], raw[2], x)
        assertTrue("after $after before $before", after < before / 2.0)
    }

    /** `b + (I + M) x`. */
    private fun apply(truth: SensorTruth, x: DoubleArray) = DoubleArray(3) { i ->
        var sum = truth.bias[i] + x[i]
        for (j in 0 until 3) {
            sum += truth.scaleAndCrossCoupling[i * 3 + j] * x[j]
        }
        sum
    }

    private fun error(a: Double, b: Double, c: Double, x: DoubleArray): Double {
        val dx = a - x[0]
        val dy = b - x[1]
        val dz = c - x[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private fun location(): Location {
        // standard gravity, as the simulator uses
        val location = Location("simulation")
        location.latitude = 45.5
        location.longitude = 0.0
        location.altitude = 0.0
        return location
    }

    private companion object {
        val RATES = intArrayOf(50, 200, 500)

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
