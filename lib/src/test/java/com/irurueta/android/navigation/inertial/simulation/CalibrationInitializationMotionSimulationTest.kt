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

import com.irurueta.android.navigation.inertial.calibration.BaseStaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalCalibrator
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerAndGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.CalibrationRunResult
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.RunOptions
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Simulated calibrations where the device moves during the initialization at rest (issue #49).
 *
 * The calibrator measures the noise level at rest during initialization and uses four times
 * that level as the threshold between still and moving. Two checks catch motion during
 * initialization: a sudden-movement check, which compares the noise of the current window with
 * the noise accumulated so far, and an overall check, which compares the final noise level with
 * `baseNoiseLevelAbsoluteThreshold`. The sudden check cannot see motion that starts with the
 * initialization, because the accumulated noise already contains it. Upstream disables the
 * overall check (`Double.MAX_VALUE`); the calibrators of this library enable it by default
 * ([BaseStaticIntervalWithMeasurementGeneratorCalibrator.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD]
 * and the single-sensor defaults), so the motion is reported and the calibrator stops collecting.
 *
 * Still initializations with the default threshold are covered by the calibrator simulation
 * tests (`CalibrationSimulationRunnerTest` and the `*SimulationTest` classes), which all
 * calibrate with their defaults at 50, 200 and 500 Hz.
 */
@RunWith(RobolectricTestRunner::class)
class CalibrationInitializationMotionSimulationTest {

    private val context = CalibrationSimulationRunner.newContext()
    private val location = CalibrationSimulationRunner.defaultLocation()

    @Test
    fun motionFromTheStart_withDefaults_failsAndStopsCollecting_forEveryCalibrator() {
        val simulation = movingFromTheStart()
        val runs = mapOf(
            "accelerometer" to run(StaticIntervalAccelerometerCalibrator(context, location = location), simulation),
            "gyroscope" to run(StaticIntervalGyroscopeCalibrator(context), simulation),
            "magnetometer" to run(StaticIntervalMagnetometerCalibrator(context, location = location), simulation),
            "accelerometer and gyroscope" to run(
                StaticIntervalAccelerometerAndGyroscopeCalibrator(context, location = location), simulation
            ),
            "accelerometer, gyroscope and magnetometer" to run(
                StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(context, location = location),
                simulation
            ),
            "single sensor accelerometer" to run(
                SingleSensorStaticIntervalAccelerometerCalibrator(context, location = location), simulation
            ),
            "single sensor magnetometer" to run(
                SingleSensorStaticIntervalMagnetometerCalibrator(context, location = location), simulation
            )
        )

        for ((name, result) in runs) {
            assertEquals(
                name,
                CalibratorErrorReason.OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,
                result.errorReason
            )
            // collection stopped at the end of the initialization, not at the end of the session
            assertTrue(name, result.fedSamples < simulation.samples.size)
            assertFalse(name, result.solved)
        }
    }

    @Test
    fun motionFromTheStart_withTheCheckDisabled_completesInitializationWithoutError() {
        val simulation = movingFromTheStart()
        val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)
        calibrator.baseNoiseLevelAbsoluteThreshold = Double.MAX_VALUE
        var initialized = false
        calibrator.initializationCompletedListener =
            StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationCompletedListener { initialized = true }

        val result = run(calibrator, simulation)

        // the failure reported on the device before issue #49: no error, initialization
        // "completes", and the calibration never gets the positions it needs
        assertNull(result.errorReason)
        assertTrue(initialized)
        assertFalse(result.solved)
    }

    @Test
    fun defaults_areTheDocumentedThresholds() {
        assertEquals(
            0.1 * 0.1,
            StaticIntervalAccelerometerCalibrator(context).baseNoiseLevelAbsoluteThreshold,
            1e-15
        )
        assertEquals(
            0.1 * 0.1,
            SingleSensorStaticIntervalAccelerometerCalibrator(context).baseNoiseLevelAbsoluteThreshold,
            1e-15
        )
        // tesla squared: (2 µT)^2
        assertEquals(
            2e-6 * 2e-6,
            SingleSensorStaticIntervalMagnetometerCalibrator(context).baseNoiseLevelAbsoluteThreshold,
            1e-24
        )
    }

    private fun movingFromTheStart() = StaticIntervalSimulator.simulate(
        RATE_HZ,
        ImuErrorModel.TYPICAL_PHONE,
        staticSeconds = STATIC_SECONDS,
        dynamicSeconds = DYNAMIC_SECONDS,
        initialStaticSeconds = INITIAL_STATIC_SECONDS
    )

    private fun run(
        calibrator: StaticIntervalAccelerometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun run(
        calibrator: StaticIntervalGyroscopeCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun run(
        calibrator: StaticIntervalMagnetometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun run(
        calibrator: StaticIntervalAccelerometerAndGyroscopeCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun run(
        calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun run(
        calibrator: SingleSensorStaticIntervalAccelerometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun run(
        calibrator: SingleSensorStaticIntervalMagnetometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ): CalibrationRunResult {
        tune(calibrator)
        return CalibrationSimulationRunner.run(calibrator, simulation, NO_AUTO_TUNE)
    }

    private fun tune(calibrator: StaticIntervalWithMeasurementGeneratorCalibrator<*, *>) {
        calibrator.windowSize = WINDOW_SIZE
        calibrator.initialStaticSamples = INITIAL_STATIC_SAMPLES
    }

    private fun tune(calibrator: SingleSensorStaticIntervalCalibrator<*, *, *, *, *, *>) {
        calibrator.windowSize = WINDOW_SIZE
        calibrator.initialStaticSamples = INITIAL_STATIC_SAMPLES
    }

    private companion object {
        const val RATE_HZ = 200

        /** The device is put down for 2 s at each position and rotates for 1.5 s in between. */
        const val STATIC_SECONDS = 2.0
        const val DYNAMIC_SECONDS = 1.5

        /** Practically no rest before the first rotation: the device moves from the start. */
        const val INITIAL_STATIC_SECONDS = 0.05

        /** 0.4 s window at 200 Hz (odd). */
        const val WINDOW_SIZE = 81

        /** 7 s of initialization: two rotations and the rests between them. */
        const val INITIAL_STATIC_SAMPLES = 7 * RATE_HZ

        /** The detection parameters are set by [tune], not scaled by the runner. */
        val NO_AUTO_TUNE = RunOptions(autoTune = false)

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
