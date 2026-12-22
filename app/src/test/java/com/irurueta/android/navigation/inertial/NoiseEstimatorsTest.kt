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

import android.content.Context
import androidx.test.core.app.ApplicationProvider
import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.MagnetometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.StopMode
import io.mockk.every
import io.mockk.mockk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Tests of [NoiseEstimators].
 */
@RunWith(RobolectricTestRunner::class)
class NoiseEstimatorsTest {

    @Test
    fun stop_whenEstimatorFinishesMeanwhile_ignoresTheError() {
        val accelerometer = mockk<AccelerometerNoiseEstimator>(relaxed = true)
        val gyroscope = mockk<GyroscopeNoiseEstimator>(relaxed = true)
        every { accelerometer.running } returns true
        every { accelerometer.stop() } throws IllegalStateException("not running")
        every { gyroscope.running } returns true

        NoiseEstimators(accelerometer, gyroscope, mockk(relaxed = true)).stop()

        verify { gyroscope.stop() }
    }

    @Test
    fun profile_whenResultUnreliable_isNull() {
        val magnetometer = mockk<MagnetometerNoiseEstimator>(relaxed = true)
        every { magnetometer.resultAvailable } returns true
        every { magnetometer.resultUnreliable } returns true

        val estimators = NoiseEstimators(mockk(relaxed = true), mockk(relaxed = true), magnetometer)

        assertNull(estimators.profile())
    }

    @Test
    fun create_usesTheSameFixedDurationForTheThreeSensors() {
        val context: Context = ApplicationProvider.getApplicationContext()

        val estimators = NoiseEstimators.create(context)

        assertEquals(
            listOf(NoiseEstimators.MAX_DURATION_MILLIS),
            listOf(
                estimators.accelerometer.maxDurationMillis,
                estimators.gyroscope.maxDurationMillis,
                estimators.magnetometer.maxDurationMillis
            ).distinct()
        )
        assertEquals(
            listOf(StopMode.MAX_DURATION_ONLY),
            listOf(
                estimators.accelerometer.stopMode,
                estimators.gyroscope.stopMode,
                estimators.magnetometer.stopMode
            ).distinct()
        )
    }

    companion object {
        @AfterClass
        @JvmStatic
        fun tearDownClass() {
            releaseMocks()
        }
    }
}
