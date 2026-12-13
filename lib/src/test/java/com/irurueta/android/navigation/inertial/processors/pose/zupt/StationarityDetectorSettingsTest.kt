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

package com.irurueta.android.navigation.inertial.processors.pose.zupt

import android.location.Location
import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GravityNormEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator
import com.irurueta.android.navigation.inertial.releaseMocks
import io.mockk.every
import io.mockk.mockk
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Tests of [StationarityDetectorSettings]: defaults, validation and the factories that take
 * measured noise.
 */
class StationarityDetectorSettingsTest {

    @Test
    fun constructor_whenDefaultValues_setsDocumentedDefaults() {
        val settings = StationarityDetectorSettings()

        assertNull(settings.location)
        assertNull(settings.gravityNorm)
        assertEquals(500_000_000L, settings.windowNanoseconds)
        assertEquals(0.5, settings.gravityTolerance, 0.0)
        assertEquals(0.015, settings.accelerometerNoiseStandardDeviation, 0.0)
        assertEquals(0.001, settings.gyroscopeNoiseStandardDeviation, 0.0)
        assertEquals(4.0, settings.accelerometerVarianceFactor, 0.0)
        assertEquals(3.0, settings.gyroscopeMeanFactor, 0.0)
        assertEquals(4.0, settings.gyroscopeVarianceFactor, 0.0)
        assertEquals(0.02, settings.gyroscopeBiasTolerance, 0.0)
        assertEquals(0.1, settings.gyroscopeTremorTolerance, 0.0)
        assertEquals(2.0, settings.hysteresisRatio, 0.0)
        assertEquals(250_000_000L, settings.minimumDwellNanoseconds)
        assertEquals(9.80665, StationarityDetectorSettings.DEFAULT_GRAVITY_NORM, 0.0)
    }

    @Test
    fun constructor_whenValuesProvided_keepsThem() {
        val location = mockk<Location>()

        val settings = StationarityDetectorSettings(
            location, 9.79, 300_000_000L, 0.1, 0.03, 0.004, 5.0, 2.0, 6.0, 0.0, 0.05, 1.0, 0L
        )

        assertSame(location, settings.location)
        assertEquals(9.79, settings.gravityNorm ?: Double.NaN, 0.0)
        assertEquals(300_000_000L, settings.windowNanoseconds)
        assertEquals(0.1, settings.gravityTolerance, 0.0)
        assertEquals(0.03, settings.accelerometerNoiseStandardDeviation, 0.0)
        assertEquals(0.004, settings.gyroscopeNoiseStandardDeviation, 0.0)
        assertEquals(5.0, settings.accelerometerVarianceFactor, 0.0)
        assertEquals(2.0, settings.gyroscopeMeanFactor, 0.0)
        assertEquals(6.0, settings.gyroscopeVarianceFactor, 0.0)
        assertEquals(0.0, settings.gyroscopeBiasTolerance, 0.0)
        assertEquals(0.05, settings.gyroscopeTremorTolerance, 0.0)
        assertEquals(1.0, settings.hysteresisRatio, 0.0)
        assertEquals(0L, settings.minimumDwellNanoseconds)
    }

    @Test
    fun constructor_whenInvalidValue_throwsIllegalArgumentException() {
        val invalid = listOf<() -> StationarityDetectorSettings>(
            { StationarityDetectorSettings(gravityNorm = 0.0) },
            { StationarityDetectorSettings(gravityNorm = -9.8) },
            { StationarityDetectorSettings(gravityNorm = Double.NaN) },
            { StationarityDetectorSettings(gravityNorm = Double.POSITIVE_INFINITY) },
            { StationarityDetectorSettings(windowNanoseconds = 0L) },
            { StationarityDetectorSettings(windowNanoseconds = -1L) },
            { StationarityDetectorSettings(gravityTolerance = 0.0) },
            { StationarityDetectorSettings(gravityTolerance = Double.NaN) },
            { StationarityDetectorSettings(accelerometerNoiseStandardDeviation = 0.0) },
            { StationarityDetectorSettings(accelerometerNoiseStandardDeviation = Double.NaN) },
            { StationarityDetectorSettings(gyroscopeNoiseStandardDeviation = 0.0) },
            { StationarityDetectorSettings(gyroscopeNoiseStandardDeviation = Double.NaN) },
            { StationarityDetectorSettings(accelerometerVarianceFactor = 1.0) },
            { StationarityDetectorSettings(accelerometerVarianceFactor = Double.NaN) },
            { StationarityDetectorSettings(gyroscopeMeanFactor = 0.0) },
            { StationarityDetectorSettings(gyroscopeMeanFactor = Double.NaN) },
            { StationarityDetectorSettings(gyroscopeVarianceFactor = 1.0) },
            { StationarityDetectorSettings(gyroscopeVarianceFactor = Double.NaN) },
            { StationarityDetectorSettings(gyroscopeBiasTolerance = -1e-9) },
            { StationarityDetectorSettings(gyroscopeBiasTolerance = Double.NaN) },
            { StationarityDetectorSettings(gyroscopeTremorTolerance = -1e-9) },
            { StationarityDetectorSettings(gyroscopeTremorTolerance = Double.NaN) },
            { StationarityDetectorSettings(hysteresisRatio = 0.99) },
            { StationarityDetectorSettings(hysteresisRatio = Double.NaN) },
            { StationarityDetectorSettings(minimumDwellNanoseconds = -1L) }
        )
        for (build in invalid) {
            assertThrows(IllegalArgumentException::class.java) { build() }
        }
    }

    @Test
    fun fromNoise_whenMeasuredValues_usesThem() {
        val location = mockk<Location>()

        val settings = StationarityDetectorSettings.fromNoise(0.008, 0.0007, 9.803, location)

        assertEquals(
            StationarityDetectorSettings(
                location = location,
                gravityNorm = 9.803,
                accelerometerNoiseStandardDeviation = 0.008,
                gyroscopeNoiseStandardDeviation = 0.0007
            ),
            settings
        )
    }

    @Test
    fun fromNoise_whenValuesMissingOrNotUsable_keepsBase() {
        val location = mockk<Location>()
        val base = StationarityDetectorSettings(
            location = location,
            gravityNorm = 9.79,
            windowNanoseconds = 300_000_000L,
            accelerometerNoiseStandardDeviation = 0.03,
            gyroscopeNoiseStandardDeviation = 0.004,
            hysteresisRatio = 1.5
        )

        assertEquals(StationarityDetectorSettings(), StationarityDetectorSettings.fromNoise(null, null))
        assertEquals(base, StationarityDetectorSettings.fromNoise(null, null, base = base))
        for (unusable in doubleArrayOf(0.0, -0.01, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertEquals(
                base,
                StationarityDetectorSettings.fromNoise(unusable, unusable, unusable, base = base)
            )
        }

        // only the measured values replace those of the base
        val measured = StationarityDetectorSettings.fromNoise(0.008, null, base = base)
        assertEquals(base.copy(accelerometerNoiseStandardDeviation = 0.008), measured)
    }

    @Test
    fun fromEstimators_whenResultsAvailable_usesAverageStandardDeviationAndGravityNorm() {
        val accelerometerNoiseEstimator = mockk<AccelerometerNoiseEstimator>()
        every { accelerometerNoiseEstimator.averageStandardDeviation } returns 0.012
        val gyroscopeNoiseEstimator = mockk<GyroscopeNoiseEstimator>()
        every { gyroscopeNoiseEstimator.averageStandardDeviation } returns 0.0009
        val gravityNormEstimator = mockk<GravityNormEstimator>()
        every { gravityNormEstimator.averageNorm } returns 9.801
        val location = mockk<Location>()

        val settings = StationarityDetectorSettings.fromEstimators(
            accelerometerNoiseEstimator, gyroscopeNoiseEstimator, gravityNormEstimator, location
        )

        assertEquals(
            StationarityDetectorSettings(
                location = location,
                gravityNorm = 9.801,
                accelerometerNoiseStandardDeviation = 0.012,
                gyroscopeNoiseStandardDeviation = 0.0009
            ),
            settings
        )
    }

    @Test
    fun fromEstimators_whenNoResult_keepsBase() {
        // an estimator that has not completed returns null
        val accelerometerNoiseEstimator = mockk<AccelerometerNoiseEstimator>()
        every { accelerometerNoiseEstimator.averageStandardDeviation } returns null
        val gyroscopeNoiseEstimator = mockk<GyroscopeNoiseEstimator>()
        every { gyroscopeNoiseEstimator.averageStandardDeviation } returns null
        val gravityNormEstimator = mockk<GravityNormEstimator>()
        every { gravityNormEstimator.averageNorm } returns null
        val base = StationarityDetectorSettings(gyroscopeBiasTolerance = 0.005)

        assertEquals(
            base,
            StationarityDetectorSettings.fromEstimators(
                accelerometerNoiseEstimator, gyroscopeNoiseEstimator, gravityNormEstimator,
                base = base
            )
        )
        assertEquals(base, StationarityDetectorSettings.fromEstimators(null, null, base = base))
        assertEquals(
            StationarityDetectorSettings(), StationarityDetectorSettings.fromEstimators(null, null)
        )
    }

    companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
