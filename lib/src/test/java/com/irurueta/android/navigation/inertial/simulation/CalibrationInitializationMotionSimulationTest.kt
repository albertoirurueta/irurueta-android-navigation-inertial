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

import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.RunOptions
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
 * that level as the threshold between still and moving. Two checks are meant to catch motion
 * during initialization: a sudden-movement check, which compares the noise of the current window
 * with the noise accumulated so far, and an overall check, which compares the final noise level
 * with `baseNoiseLevelAbsoluteThreshold`. The overall check is disabled by default
 * (`Double.MAX_VALUE`), and the sudden check cannot see motion that starts with the
 * initialization, because the accumulated noise already contains it.
 */
@RunWith(RobolectricTestRunner::class)
class CalibrationInitializationMotionSimulationTest {

    private val context = CalibrationSimulationRunner.newContext()
    private val location = CalibrationSimulationRunner.defaultLocation()

    @Test
    fun motionFromTheStart_withDefaultThreshold_completesInitializationWithoutError() {
        val simulation = movingFromTheStart()
        val calibrator = movingCalibrator()
        var initialized = false
        calibrator.initializationCompletedListener =
            StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationCompletedListener { initialized = true }

        val result = CalibrationSimulationRunner.run(calibrator, simulation, RunOptions(autoTune = false))

        // the failure reported on the device: no error, initialization "completes", and the
        // calibration never gets the positions it needs
        assertNull(result.errorReason)
        assertTrue(initialized)
        assertFalse(result.solved)
    }

    @Test
    fun motionFromTheStart_withAbsoluteThreshold_failsAndStopsCollecting() {
        val simulation = movingFromTheStart()
        val calibrator = movingCalibrator()
        calibrator.baseNoiseLevelAbsoluteThreshold = THRESHOLD_M_S2 * THRESHOLD_M_S2
        var initialized = false
        calibrator.initializationCompletedListener =
            StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationCompletedListener { initialized = true }

        val result = CalibrationSimulationRunner.run(calibrator, simulation, RunOptions(autoTune = false))

        assertEquals(
            CalibratorErrorReason.OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,
            result.errorReason
        )
        assertFalse(initialized)
        assertFalse(calibrator.running)
        // collection stopped at the end of the initialization, not at the end of the session
        assertTrue(result.fedSamples < simulation.samples.size)
        assertFalse(result.solved)
    }

    @Test
    fun stillInitialization_withAbsoluteThreshold_stillCalibrates() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
            val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)
            calibrator.baseNoiseLevelAbsoluteThreshold = THRESHOLD_M_S2 * THRESHOLD_M_S2

            val result = CalibrationSimulationRunner.run(calibrator, simulation)

            assertNull("rate $rate", result.errorReason)
            assertTrue("rate $rate", result.solved)
        }
    }

    private fun movingFromTheStart() = StaticIntervalSimulator.simulate(
        RATE_HZ,
        ImuErrorModel.TYPICAL_PHONE,
        staticSeconds = STATIC_SECONDS,
        dynamicSeconds = DYNAMIC_SECONDS,
        initialStaticSeconds = INITIAL_STATIC_SECONDS
    )

    private fun movingCalibrator(): StaticIntervalAccelerometerCalibrator {
        val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)
        calibrator.windowSize = WINDOW_SIZE
        calibrator.initialStaticSamples = INITIAL_STATIC_SAMPLES
        return calibrator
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

        /**
         * Threshold of the sample app, in m/s² (square root of the variance-norm threshold).
         * Phones at rest read about 0.01 to 0.05; moving by hand reads 0.3 or more.
         */
        const val THRESHOLD_M_S2 = 0.1
    }
}
