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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class PedestrianSettingsTest {

    @Test
    fun defaults_areDocumented() {
        val s = PedestrianSettings()
        assertEquals(StepDetectorSettings(), s.stepDetector)
        assertEquals(StepLengthSettings(), s.stepLength)
        assertEquals(ActivityClassifierSettings(), s.activityClassifier)
        assertEquals(BoresightSettings(), s.boresight)
        assertEquals(PedestrianSettings.DEFAULT_ALONG_NOISE_STANDARD_DEVIATION, s.alongNoiseStandardDeviation, 0.0)
        assertEquals(PedestrianSettings.DEFAULT_ACROSS_NOISE_STANDARD_DEVIATION, s.acrossNoiseStandardDeviation, 0.0)
        assertEquals(PedestrianSettings.DEFAULT_NOISE_INFLATION, s.noiseInflation, 0.0)
        assertEquals(PedestrianSettings.DEFAULT_GATE_CONFIDENCE, s.gateConfidence, 0.0)
        assertEquals(PedestrianSettings.DEFAULT_MINIMUM_SPEED, s.minimumSpeed, 0.0)
        assertFalse(s.estimateStepLength)
        assertFalse(s.estimateBoresight)
        assertEquals(PedestrianSettings.DEFAULT_CALIBRATION_MEMORY_SECONDS, s.calibrationMemorySeconds, 0.0)
    }

    @Test
    fun builder_roundTrip() {
        val detector = StepDetectorSettings(minimumStepIntervalSeconds = 0.3)
        val length = StepLengthSettings(c0 = 0.6)
        val classifier = ActivityClassifierSettings(minimumSteps = 5)
        val bore = BoresightSettings(initialAngle = 0.4)
        val s = PedestrianSettings.Builder()
            .setStepDetector(detector)
            .setStepLength(length)
            .setActivityClassifier(classifier)
            .setBoresight(bore)
            .setAlongNoiseStandardDeviation(0.2)
            .setAcrossNoiseStandardDeviation(0.25)
            .setNoiseInflation(2.0)
            .setGateConfidence(0.95)
            .setMinimumSpeed(0.5)
            .setEstimateStepLength(true)
            .setEstimateBoresight(true)
            .setCalibrationMemorySeconds(20.0)
            .build()
        assertEquals(detector, s.stepDetector)
        assertEquals(length, s.stepLength)
        assertEquals(classifier, s.activityClassifier)
        assertEquals(bore, s.boresight)
        assertEquals(0.2, s.alongNoiseStandardDeviation, 0.0)
        assertEquals(0.25, s.acrossNoiseStandardDeviation, 0.0)
        assertEquals(2.0, s.noiseInflation, 0.0)
        assertEquals(0.95, s.gateConfidence, 0.0)
        assertEquals(0.5, s.minimumSpeed, 0.0)
        assertTrue(s.estimateStepLength)
        assertTrue(s.estimateBoresight)
        assertEquals(20.0, s.calibrationMemorySeconds, 0.0)
        assertEquals(s, s.toBuilder().build())
        assertEquals(PedestrianSettings(), PedestrianSettings.Builder().build())
    }

    @Test(expected = IllegalArgumentException::class)
    fun alongNoise_zero_throws() {
        PedestrianSettings(alongNoiseStandardDeviation = 0.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun alongNoise_nan_throws() {
        PedestrianSettings(alongNoiseStandardDeviation = Double.NaN)
    }

    @Test(expected = IllegalArgumentException::class)
    fun acrossNoise_negative_throws() {
        PedestrianSettings(acrossNoiseStandardDeviation = -1.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun noiseInflation_belowOne_throws() {
        PedestrianSettings(noiseInflation = 0.5)
    }

    @Test(expected = IllegalArgumentException::class)
    fun noiseInflation_infinite_throws() {
        PedestrianSettings(noiseInflation = Double.POSITIVE_INFINITY)
    }

    @Test(expected = IllegalArgumentException::class)
    fun gateConfidence_zero_throws() {
        PedestrianSettings(gateConfidence = 0.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun gateConfidence_one_throws() {
        PedestrianSettings(gateConfidence = 1.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun minimumSpeed_negative_throws() {
        PedestrianSettings(minimumSpeed = -0.1)
    }

    @Test(expected = IllegalArgumentException::class)
    fun calibrationMemory_zero_throws() {
        PedestrianSettings(calibrationMemorySeconds = 0.0)
    }

    @Test
    fun minimumSpeed_zero_isValid() {
        assertEquals(0.0, PedestrianSettings(minimumSpeed = 0.0).minimumSpeed, 0.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun builder_invalidValue_throwsOnBuild() {
        PedestrianSettings.Builder().setGateConfidence(2.0).build()
    }

    @Test
    fun boresight_invalid_throws() {
        val invalid = listOf<() -> Unit>(
            { BoresightSettings(initialAngle = Double.NaN) },
            { BoresightSettings(initialStandardDeviation = 0.0) },
            { BoresightSettings(maximumStandardDeviation = 0.0) }
        )
        for (block in invalid) {
            assertThrows(IllegalArgumentException::class.java) { block() }
        }
    }
}
