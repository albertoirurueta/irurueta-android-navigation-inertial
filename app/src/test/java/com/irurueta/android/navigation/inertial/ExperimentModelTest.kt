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

package com.irurueta.android.navigation.inertial

import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * Tests of the calibration progress contract of [CalibrationRunner.Listener], [CalibrationStep]
 * and the progress fields of [CalibrationExperimentUiState].
 */
class ExperimentModelTest {

    @Test
    fun calibrationStep_entries_followTheCalibrationOrder() {
        assertEquals(
            listOf(
                CalibrationStep.INITIALIZING,
                CalibrationStep.WAITING_FOR_POSITION,
                CalibrationStep.MOVING,
                CalibrationStep.STILL,
                CalibrationStep.SOLVING
            ),
            CalibrationStep.entries
        )
    }

    @Test
    fun uiState_defaults_startInitializingWithNoProgress() {
        val state = CalibrationExperimentUiState()

        assertEquals(CalibrationStep.INITIALIZING, state.calibrationStep)
        assertEquals(0f, state.initializationProgress, 0f)
        assertEquals(0, state.measurementsFound)
        assertEquals(0, state.measurementsRequired)
        assertFalse(state.lastPositionSkipped)
    }

    @Test
    fun protocols_defineDurationAndExpectedRotation() {
        assertEquals(15.0, ExperimentProtocol.ROTATION.durationSeconds, 0.0)
        assertEquals(90.0, ExperimentProtocol.ROTATION.expectedRotationDegrees!!, 0.0)
        assertEquals(60.0, ExperimentProtocol.HALF_TURN.durationSeconds, 0.0)
        assertEquals(180.0, ExperimentProtocol.HALF_TURN.expectedRotationDegrees!!, 0.0)
        for (protocol in listOf(
            ExperimentProtocol.REST_ATTITUDE, ExperimentProtocol.REST_POSE, ExperimentProtocol.MOVE
        )) {
            assertNull(protocol.expectedRotationDegrees)
        }
        for (protocol in listOf(ExperimentProtocol.ROTATION, ExperimentProtocol.HALF_TURN)) {
            assertEquals(0.0, protocol.expectedDisplacementMeters, 0.0)
        }
    }

    @Test
    fun uiState_defaults_useTheComplementaryFilter() {
        assertEquals(
            ExperimentAttitudeFilter.COMPLEMENTARY, CalibrationExperimentUiState().attitudeFilter
        )
    }

    @Test
    fun listener_defaultProgressMethods_doNothing() {
        val listener = OutcomeOnlyListener()

        listener.onInitializing()
        listener.onInitializationProgress(PROCESSED, TOTAL)
        listener.onInitialized()
        listener.onStill()
        listener.onMoving()
        listener.onPositionSkipped()
        listener.onPositionRecorded(FOUND, REQUIRED)
        listener.onSolving()

        assertEquals(0, listener.completed)
        assertEquals(0, listener.errors)
    }

    /**
     * Listener that only implements the outcome, as implementers written before the progress
     * callbacks do.
     */
    private class OutcomeOnlyListener : CalibrationRunner.Listener {
        var completed = 0
        var errors = 0

        override fun onCompleted(result: CalibrationResult) {
            completed++
        }

        override fun onError(reason: String) {
            errors++
        }
    }

    private companion object {
        const val PROCESSED = 100
        const val TOTAL = 5000
        const val FOUND = 3
        const val REQUIRED = 13
    }
}
