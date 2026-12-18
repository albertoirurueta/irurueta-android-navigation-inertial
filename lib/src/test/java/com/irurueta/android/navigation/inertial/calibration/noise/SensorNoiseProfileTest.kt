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

package com.irurueta.android.navigation.inertial.calibration.noise

import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.releaseMocks
import io.mockk.clearAllMocks
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.unmockkAll
import org.junit.After
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Rule
import org.junit.Test
import kotlin.math.sqrt

class SensorNoiseProfileTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var accelerometerEstimator: AccelerometerNoiseEstimator

    @MockK
    private lateinit var gyroscopeEstimator: GyroscopeNoiseEstimator

    @MockK
    private lateinit var magnetometerEstimator: MagnetometerNoiseEstimator

    @After
    fun tearDown() {
        clearAllMocks()
        unmockkAll()
    }

    @Test
    fun constructor_whenDefault_hasNoValues() {
        val profile = SensorNoiseProfile()

        assertNull(profile.accelerometerStandardDeviation)
        assertNull(profile.gyroscopeStandardDeviation)
        assertNull(profile.magnetometerStandardDeviation)
        assertNull(profile.accelerometerPsd)
        assertNull(profile.gyroscopePsd)
        assertNull(profile.magnetometerPsd)
    }

    @Test
    fun fromEstimators_whenAllFinished_readsEveryValue() {
        stub(accelerometerEstimator, 0.02, 4e-6)
        stub(gyroscopeEstimator, 0.001, 2e-7)
        stub(magnetometerEstimator, 1e-6, 3e-12)

        val profile = SensorNoiseProfile.fromEstimators(
            accelerometerEstimator,
            gyroscopeEstimator,
            magnetometerEstimator
        )

        assertEquals(SensorNoiseProfile(0.02, 0.001, 1e-6, 4e-6, 2e-7, 3e-12), profile)
    }

    @Test
    fun fromEstimators_whenNullOrNotFinished_ignoresThem() {
        every { accelerometerEstimator.resultAvailable }.returns(false)
        every { gyroscopeEstimator.resultAvailable }.returns(true)
        every { gyroscopeEstimator.resultUnreliable }.returns(true)

        val profile = SensorNoiseProfile.fromEstimators(
            accelerometerEstimator,
            gyroscopeEstimator,
            null
        )

        assertEquals(SensorNoiseProfile(), profile)
        assertEquals(SensorNoiseProfile(), SensorNoiseProfile.fromEstimators())
    }

    @Test
    fun toPoseFilterSettings_whenMeasured_replacesNoisePsdsOnly() {
        val base = PoseFilterSettings().copy(accelerometerBiasPsd = 3e-6)
        val profile = SensorNoiseProfile(accelerometerPsd = 4e-6, gyroscopePsd = 2e-7)

        val settings = profile.toPoseFilterSettings(base)

        assertEquals(4e-6, settings.accelerometerNoisePsd, 0.0)
        assertEquals(2e-7, settings.gyroscopeNoisePsd, 0.0)
        assertEquals(3e-6, settings.accelerometerBiasPsd, 0.0)
    }

    @Test
    fun toPoseFilterSettings_whenMissingOrInvalid_keepsBase() {
        val base = PoseFilterSettings()

        assertEquals(base, SensorNoiseProfile().toPoseFilterSettings(base))
        assertEquals(
            base,
            SensorNoiseProfile(accelerometerPsd = Double.NaN, gyroscopePsd = -1.0)
                .toPoseFilterSettings(base)
        )
        assertEquals(base, SensorNoiseProfile(accelerometerPsd = 0.0).toPoseFilterSettings())
    }

    @Test
    fun toStationarityDetectorSettings_whenMeasured_usesStandardDeviations() {
        val profile = SensorNoiseProfile(
            accelerometerStandardDeviation = 0.02,
            gyroscopeStandardDeviation = 0.002,
            accelerometerPsd = 1.0,
            gyroscopePsd = 1.0
        )

        val settings = profile.toStationarityDetectorSettings()

        assertEquals(0.02, settings.accelerometerNoiseStandardDeviation, 0.0)
        assertEquals(0.002, settings.gyroscopeNoiseStandardDeviation, 0.0)
    }

    @Test
    fun toStationarityDetectorSettings_whenMissingOrInvalid_keepsBase() {
        val base = StationarityDetectorSettings()

        assertEquals(base, SensorNoiseProfile().toStationarityDetectorSettings(base))
        assertEquals(
            base,
            SensorNoiseProfile(
                accelerometerStandardDeviation = 0.0,
                gyroscopeStandardDeviation = Double.POSITIVE_INFINITY
            ).toStationarityDetectorSettings(base)
        )
    }

    @Test
    fun toKalmanNoiseParameters_whenMeasured_usesPsdForAllSensors() {
        val profile = SensorNoiseProfile(
            accelerometerStandardDeviation = 0.02,
            gyroscopeStandardDeviation = 0.5,
            magnetometerStandardDeviation = 1e-6,
            accelerometerPsd = 0.5,
            gyroscopePsd = 2e-7,
            magnetometerPsd = 5e-15
        )

        val params = profile.toKalmanNoiseParameters()

        assertEquals(2e-7, params.gyroscopeNoisePsd, 0.0)
        // sqrt(0.5 / 0.02): one sample at 50 Hz
        assertEquals(5.0, params.accelerometerNoiseStandardDeviation, 1e-12)
        // sqrt(5e-15 / 0.02): one sample at 50 Hz
        assertEquals(5e-7, params.magnetometerNoiseStandardDeviation, 1e-18)
    }

    @Test
    fun toKalmanNoiseParameters_whenWhiteNoiseIsMeasuredAtAnyRate_magnetometerNoiseIsTheSame() {
        val psd = 5e-15
        for (rate in doubleArrayOf(50.0, 200.0, 500.0)) {
            val params = SensorNoiseProfile(
                magnetometerStandardDeviation = sqrt(psd * rate),
                magnetometerPsd = psd
            ).toKalmanNoiseParameters()

            assertEquals(5e-7, params.magnetometerNoiseStandardDeviation, 1e-18)
        }
    }

    @Test
    fun toKalmanNoiseParameters_whenWhiteNoiseIsMeasuredAtAnyRate_accelerometerNoiseIsTheSame() {
        val psd = 4.5e-6
        val expected = sqrt(psd / 0.02)
        for (rate in doubleArrayOf(50.0, 200.0, 500.0)) {
            val params = SensorNoiseProfile(
                accelerometerStandardDeviation = sqrt(psd * rate),
                accelerometerPsd = psd
            ).toKalmanNoiseParameters()

            assertEquals(expected, params.accelerometerNoiseStandardDeviation, 1e-15)
        }
    }

    @Test
    fun toKalmanNoiseParameters_whenAccelerometerPsdIsNotValid_usesStandardDeviation() {
        for (psd in arrayOf(null, 0.0, -1.0, Double.NaN)) {
            val params = SensorNoiseProfile(
                accelerometerStandardDeviation = 0.02,
                accelerometerPsd = psd
            ).toKalmanNoiseParameters()

            assertEquals(0.02, params.accelerometerNoiseStandardDeviation, 0.0)
        }
    }

    @Test
    fun toKalmanNoiseParameters_whenNeitherAccelerometerValueIsValid_usesProcessorDefault() {
        val params = SensorNoiseProfile(
            accelerometerStandardDeviation = 0.0,
            accelerometerPsd = Double.NaN
        ).toKalmanNoiseParameters()

        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            params.accelerometerNoiseStandardDeviation,
            0.0
        )
    }

    @Test
    fun toKalmanNoiseParameters_whenMagnetometerPsdIsNotValid_usesStandardDeviation() {
        for (psd in arrayOf(null, 0.0, -1.0, Double.NaN)) {
            val params = SensorNoiseProfile(
                magnetometerStandardDeviation = 1e-6,
                magnetometerPsd = psd
            ).toKalmanNoiseParameters()

            assertEquals(1e-6, params.magnetometerNoiseStandardDeviation, 0.0)
        }
    }

    @Test
    fun toKalmanNoiseParameters_whenMissingOrInvalid_usesProcessorDefaults() {
        val params = SensorNoiseProfile(
            accelerometerStandardDeviation = Double.NaN,
            gyroscopePsd = -1.0
        ).toKalmanNoiseParameters()

        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD,
            params.gyroscopeNoisePsd,
            0.0
        )
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            params.accelerometerNoiseStandardDeviation,
            0.0
        )
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION,
            params.magnetometerNoiseStandardDeviation,
            0.0
        )
    }

    private fun stub(estimator: AccumulatedTriadEstimator<*, *, *, *, *, *, *>, std: Double, psd: Double) {
        every { estimator.resultAvailable }.returns(true)
        every { estimator.resultUnreliable }.returns(false)
        every { estimator.averageStandardDeviation }.returns(std)
        every { estimator.averageNoisePsd }.returns(psd)
    }

    companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
