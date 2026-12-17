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

import android.location.Location
import com.irurueta.android.navigation.inertial.releaseMocks
import io.mockk.mockk
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Tests of [StepDetectorSettings]: defaults and validation.
 */
class StepDetectorSettingsTest {

    @Test
    fun constructor_whenDefaults_setsDocumentedDefaults() {
        val settings = StepDetectorSettings()

        assertNull(settings.location)
        assertNull(settings.gravityNorm)
        assertEquals(0.04, settings.lowPassTimeConstantSeconds, 0.0)
        assertEquals(1.0, settings.highPassTimeConstantSeconds, 0.0)
        assertEquals(0.25, settings.minimumStepIntervalSeconds, 0.0)
        assertEquals(2.0, settings.maximumStepIntervalSeconds, 0.0)
        assertEquals(1.0, settings.peakAmplitudeThreshold, 0.0)
        assertEquals(0.5, settings.adaptiveThresholdFraction, 0.0)
        assertEquals(9.80665, StepDetectorSettings.DEFAULT_GRAVITY_NORM, 0.0)
    }

    @Test
    fun constructor_whenValuesProvided_keepsThem() {
        val location = mockk<Location>()

        val settings = StepDetectorSettings(location, 9.79, 0.0, 2.0, 0.3, 3.0, 2.0, 0.0)

        assertSame(location, settings.location)
        assertEquals(9.79, settings.gravityNorm ?: Double.NaN, 0.0)
        assertEquals(0.0, settings.lowPassTimeConstantSeconds, 0.0)
        assertEquals(2.0, settings.highPassTimeConstantSeconds, 0.0)
        assertEquals(0.3, settings.minimumStepIntervalSeconds, 0.0)
        assertEquals(3.0, settings.maximumStepIntervalSeconds, 0.0)
        assertEquals(2.0, settings.peakAmplitudeThreshold, 0.0)
        assertEquals(0.0, settings.adaptiveThresholdFraction, 0.0)
    }

    @Test
    fun constructor_whenInvalidValues_throws() {
        val bad = listOf(Double.NaN, Double.POSITIVE_INFINITY)
        assertThrows(IllegalArgumentException::class.java) { StepDetectorSettings(gravityNorm = 0.0) }
        assertThrows(IllegalArgumentException::class.java) { StepDetectorSettings(gravityNorm = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(lowPassTimeConstantSeconds = -0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(highPassTimeConstantSeconds = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(minimumStepIntervalSeconds = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(maximumStepIntervalSeconds = 0.25)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(peakAmplitudeThreshold = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(adaptiveThresholdFraction = 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StepDetectorSettings(adaptiveThresholdFraction = -0.1)
        }
        for (value in bad) {
            assertThrows(IllegalArgumentException::class.java) {
                StepDetectorSettings(lowPassTimeConstantSeconds = value)
            }
            assertThrows(IllegalArgumentException::class.java) {
                StepDetectorSettings(maximumStepIntervalSeconds = value)
            }
            assertThrows(IllegalArgumentException::class.java) {
                StepDetectorSettings(peakAmplitudeThreshold = value)
            }
        }
    }

    private companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
