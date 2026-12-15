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

package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator
import com.irurueta.android.navigation.inertial.releaseMocks
import io.mockk.clearAllMocks
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.unmockkAll
import org.junit.After
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import kotlin.math.sqrt

class PoseFilterSettingsTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var accelerometerNoiseEstimator: AccelerometerNoiseEstimator

    @MockK
    private lateinit var gyroscopeNoiseEstimator: GyroscopeNoiseEstimator

    @After
    fun tearDown() {
        clearAllMocks()
        unmockkAll()
    }

    @Test
    fun constructor_whenDefaultValues_setsConsumerGradeDefaults() {
        val settings = PoseFilterSettings()

        assertEquals(1e-7, settings.gyroscopeNoisePsd, 0.0)
        assertEquals(1e-5, settings.accelerometerNoisePsd, 0.0)
        assertEquals(1e-6, settings.accelerometerBiasPsd, 0.0)
        assertEquals(1e-8, settings.gyroscopeBiasPsd, 0.0)
        assertEquals(0.05, settings.initialAttitudeStandardDeviation, 0.0)
        assertEquals(0.1, settings.initialVelocityStandardDeviation, 0.0)
        assertEquals(0.01, settings.initialPositionStandardDeviation, 0.0)
        assertEquals(0.1, settings.initialAccelerometerBiasStandardDeviation, 0.0)
        assertEquals(0.01, settings.initialGyroscopeBiasStandardDeviation, 0.0)
        assertEquals(0.01, settings.minZeroVelocityNoiseStandardDeviation, 0.0)
        assertEquals(0.1, settings.maxZeroVelocityNoiseStandardDeviation, 0.0)
        assertEquals(0.01, settings.zeroPositionDisplacementNoiseStandardDeviation, 0.0)
        assertFalse(settings.zeroPositionDisplacementUpdateEnabled)
    }

    @Test
    fun constructor_whenDefaultValues_matchesCompanionConstants() {
        val settings = PoseFilterSettings()

        assertEquals(PoseFilterSettings.DEFAULT_GYROSCOPE_NOISE_PSD, settings.gyroscopeNoisePsd, 0.0)
        assertEquals(
            PoseFilterSettings.DEFAULT_ACCELEROMETER_NOISE_PSD,
            settings.accelerometerNoisePsd,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_ACCELEROMETER_BIAS_PSD,
            settings.accelerometerBiasPsd,
            0.0
        )
        assertEquals(PoseFilterSettings.DEFAULT_GYROSCOPE_BIAS_PSD, settings.gyroscopeBiasPsd, 0.0)
        assertEquals(
            PoseFilterSettings.DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION,
            settings.initialAttitudeStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION,
            settings.initialVelocityStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION,
            settings.initialPositionStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_INITIAL_ACCELEROMETER_BIAS_STANDARD_DEVIATION,
            settings.initialAccelerometerBiasStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_INITIAL_GYROSCOPE_BIAS_STANDARD_DEVIATION,
            settings.initialGyroscopeBiasStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_MIN_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION,
            settings.minZeroVelocityNoiseStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_MAX_ZERO_VELOCITY_NOISE_STANDARD_DEVIATION,
            settings.maxZeroVelocityNoiseStandardDeviation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_ZERO_POSITION_DISPLACEMENT_NOISE_STANDARD_DEVIATION,
            settings.zeroPositionDisplacementNoiseStandardDeviation,
            0.0
        )
    }

    @Test
    fun constructor_whenDefaultValues_noisePsdsMatchDocumentedPerSampleNoiseAt200Hz() {
        // the KDoc of the defaults states the equivalent per-sample noise at 200 Hz (eq. 14.83)
        val interval = 1.0 / 200.0

        val gyroscopeSd = sqrt(PoseFilterSettings.DEFAULT_GYROSCOPE_NOISE_PSD / interval)
        val accelerometerSd = sqrt(PoseFilterSettings.DEFAULT_ACCELEROMETER_NOISE_PSD / interval)

        assertEquals(4.5e-3, gyroscopeSd, 1e-4)
        assertEquals(0.045, accelerometerSd, 1e-3)
    }

    @Test
    fun constructor_whenCustomValues_setsExpectedValues() {
        val settings = PoseFilterSettings(
            gyroscopeNoisePsd = 1.0,
            accelerometerNoisePsd = 2.0,
            accelerometerBiasPsd = 3.0,
            gyroscopeBiasPsd = 4.0,
            initialAttitudeStandardDeviation = 5.0,
            initialVelocityStandardDeviation = 6.0,
            initialPositionStandardDeviation = 7.0,
            initialAccelerometerBiasStandardDeviation = 8.0,
            initialGyroscopeBiasStandardDeviation = 9.0,
            minZeroVelocityNoiseStandardDeviation = 10.0,
            maxZeroVelocityNoiseStandardDeviation = 11.0,
            zeroPositionDisplacementNoiseStandardDeviation = 13.0,
            zeroPositionDisplacementUpdateEnabled = true
        )

        assertEquals(1.0, settings.gyroscopeNoisePsd, 0.0)
        assertEquals(2.0, settings.accelerometerNoisePsd, 0.0)
        assertEquals(3.0, settings.accelerometerBiasPsd, 0.0)
        assertEquals(4.0, settings.gyroscopeBiasPsd, 0.0)
        assertEquals(5.0, settings.initialAttitudeStandardDeviation, 0.0)
        assertEquals(6.0, settings.initialVelocityStandardDeviation, 0.0)
        assertEquals(7.0, settings.initialPositionStandardDeviation, 0.0)
        assertEquals(8.0, settings.initialAccelerometerBiasStandardDeviation, 0.0)
        assertEquals(9.0, settings.initialGyroscopeBiasStandardDeviation, 0.0)
        assertEquals(10.0, settings.minZeroVelocityNoiseStandardDeviation, 0.0)
        assertEquals(11.0, settings.maxZeroVelocityNoiseStandardDeviation, 0.0)
        assertEquals(13.0, settings.zeroPositionDisplacementNoiseStandardDeviation, 0.0)
        assertTrue(settings.zeroPositionDisplacementUpdateEnabled)
    }

    @Test
    fun constructor_whenZeroPsdsAndZeroInitialStandardDeviations_isAccepted() {
        val settings = PoseFilterSettings(
            gyroscopeNoisePsd = 0.0,
            accelerometerNoisePsd = 0.0,
            accelerometerBiasPsd = 0.0,
            gyroscopeBiasPsd = 0.0,
            initialAttitudeStandardDeviation = 0.0,
            initialVelocityStandardDeviation = 0.0,
            initialPositionStandardDeviation = 0.0,
            initialAccelerometerBiasStandardDeviation = 0.0,
            initialGyroscopeBiasStandardDeviation = 0.0
        )

        assertEquals(0.0, settings.gyroscopeNoisePsd, 0.0)
        assertEquals(0.0, settings.initialGyroscopeBiasStandardDeviation, 0.0)
    }

    @Test
    fun constructor_whenEqualZeroVelocityBounds_isAccepted() {
        val settings = PoseFilterSettings(
            minZeroVelocityNoiseStandardDeviation = 0.02,
            maxZeroVelocityNoiseStandardDeviation = 0.02
        )

        assertEquals(0.02, settings.zeroVelocityNoiseStandardDeviation(0.0), 0.0)
        assertEquals(0.02, settings.zeroVelocityNoiseStandardDeviation(1.0), 0.0)
    }

    @Test
    fun constructor_whenPsdOrInitialStandardDeviationIsInvalid_throwsIllegalArgumentException() {
        for (invalid in INVALID_NON_NEGATIVE) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(gyroscopeNoisePsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(accelerometerNoisePsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(accelerometerBiasPsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(gyroscopeBiasPsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(initialAttitudeStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(initialVelocityStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(initialPositionStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(initialAccelerometerBiasStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(initialGyroscopeBiasStandardDeviation = invalid)
            }
        }
    }

    @Test
    fun constructor_whenMeasurementNoiseIsNotPositive_throwsIllegalArgumentException() {
        for (invalid in INVALID_NON_NEGATIVE + 0.0) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(minZeroVelocityNoiseStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(maxZeroVelocityNoiseStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(zeroPositionDisplacementNoiseStandardDeviation = invalid)
            }
        }
    }

    @Test
    fun constructor_whenMinZeroVelocityNoiseExceedsMax_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings(
                minZeroVelocityNoiseStandardDeviation = 0.2,
                maxZeroVelocityNoiseStandardDeviation = 0.1
            )
        }
    }

    @Test
    fun copy_whenInvalidValue_throwsIllegalArgumentException() {
        val settings = PoseFilterSettings()

        assertThrows(IllegalArgumentException::class.java) {
            settings.copy(accelerometerNoisePsd = -1.0)
        }
    }

    @Test
    fun constructor_whenDefaultValues_positionFixGatingDefaults() {
        val settings = PoseFilterSettings()

        assertEquals(0.99, settings.positionFixGateConfidence, 0.0)
        assertEquals(PositionFixGateAction.REJECT, settings.positionFixGateAction)
        assertEquals(5, settings.positionFixReinitialisationCount)
        assertEquals(1.5, settings.positionFixNoiseInflation, 0.0)
        assertEquals(2.5, settings.minPositionFixIntervalSeconds, 0.0)
        assertEquals(
            PoseFilterSettings.DEFAULT_POSITION_FIX_GATE_CONFIDENCE,
            settings.positionFixGateConfidence,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_POSITION_FIX_GATE_ACTION,
            settings.positionFixGateAction
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_POSITION_FIX_REINITIALISATION_COUNT,
            settings.positionFixReinitialisationCount
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_POSITION_FIX_NOISE_INFLATION,
            settings.positionFixNoiseInflation,
            0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS,
            settings.minPositionFixIntervalSeconds,
            0.0
        )
    }

    @Test
    fun constructor_whenCustomPositionFixGating_setsValuesAndCopyKeepsThem() {
        val settings = PoseFilterSettings(
            positionFixGateConfidence = 0.95,
            positionFixGateAction = PositionFixGateAction.INFLATE,
            positionFixReinitialisationCount = 0,
            positionFixNoiseInflation = 4.0,
            minPositionFixIntervalSeconds = 1.5
        )

        assertEquals(0.95, settings.positionFixGateConfidence, 0.0)
        assertEquals(PositionFixGateAction.INFLATE, settings.positionFixGateAction)
        assertEquals(0, settings.positionFixReinitialisationCount)
        assertEquals(4.0, settings.positionFixNoiseInflation, 0.0)
        assertEquals(1.5, settings.minPositionFixIntervalSeconds, 0.0)

        val copy = settings.copy(gyroscopeNoisePsd = 2.0)

        assertEquals(2.0, copy.gyroscopeNoisePsd, 0.0)
        assertEquals(0.95, copy.positionFixGateConfidence, 0.0)
        assertEquals(PositionFixGateAction.INFLATE, copy.positionFixGateAction)
        assertEquals(0, copy.positionFixReinitialisationCount)
        assertEquals(4.0, copy.positionFixNoiseInflation, 0.0)
        assertEquals(1.5, copy.minPositionFixIntervalSeconds, 0.0)
    }

    @Test
    fun constructor_whenPositionFixGatingInvalid_throwsIllegalArgumentException() {
        val invalidConfidences = doubleArrayOf(
            0.0, 1.0, -0.1, 1.1, Double.NaN, Double.POSITIVE_INFINITY
        )
        for (value in invalidConfidences) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(positionFixGateConfidence = value)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings(positionFixReinitialisationCount = -1)
        }
        val invalidInflations = doubleArrayOf(
            0.99, 0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY
        )
        for (value in invalidInflations) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(positionFixNoiseInflation = value)
            }
        }
        val invalidIntervals = doubleArrayOf(-0.001, Double.NaN, Double.POSITIVE_INFINITY)
        for (value in invalidIntervals) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(minPositionFixIntervalSeconds = value)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings().copy(positionFixGateConfidence = 1.0)
        }
    }

    @Test
    fun constructor_whenPositionFixGatingAtLimits_isAccepted() {
        val settings = PoseFilterSettings(
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = 0.0,
            positionFixReinitialisationCount = 0,
            positionFixGateConfidence = 0.5
        )

        assertEquals(1.0, settings.positionFixNoiseInflation, 0.0)
    }

    @Test
    fun derivedSettings_keepPositionFixGatingAtDefaults() {
        val settings = PoseFilterSettings.fromNoiseStandardDeviations(
            accelerometerNoiseStandardDeviation = 0.03,
            accelerometerTimeInterval = 0.005,
            gyroscopeNoiseStandardDeviation = 0.002,
            gyroscopeTimeInterval = 0.0025
        )

        assertEquals(0.99, settings.positionFixGateConfidence, 0.0)
        assertEquals(PositionFixGateAction.REJECT, settings.positionFixGateAction)
        assertEquals(5, settings.positionFixReinitialisationCount)
        assertEquals(1.5, settings.positionFixNoiseInflation, 0.0)
        assertEquals(2.5, settings.minPositionFixIntervalSeconds, 0.0)
    }

    @Test
    fun zeroVelocityNoiseStandardDeviation_whenConfidenceInRange_interpolatesBetweenBounds() {
        val settings = PoseFilterSettings(
            minZeroVelocityNoiseStandardDeviation = 0.01,
            maxZeroVelocityNoiseStandardDeviation = 0.11
        )

        assertEquals(0.11, settings.zeroVelocityNoiseStandardDeviation(0.0), ABSOLUTE_ERROR)
        assertEquals(0.085, settings.zeroVelocityNoiseStandardDeviation(0.25), ABSOLUTE_ERROR)
        assertEquals(0.06, settings.zeroVelocityNoiseStandardDeviation(0.5), ABSOLUTE_ERROR)
        assertEquals(0.01, settings.zeroVelocityNoiseStandardDeviation(1.0), ABSOLUTE_ERROR)
    }

    @Test
    fun zeroVelocityNoiseStandardDeviation_whenConfidenceDrops_noiseGrows() {
        val settings = PoseFilterSettings()

        var previous = settings.zeroVelocityNoiseStandardDeviation(1.0)
        for (i in 9 downTo 0) {
            val current = settings.zeroVelocityNoiseStandardDeviation(i / 10.0)
            assertTrue(current > previous)
            previous = current
        }
    }

    @Test
    fun zeroVelocityNoiseStandardDeviation_whenConfidenceOutOfRange_clampsToBounds() {
        val settings = PoseFilterSettings()

        assertEquals(
            settings.maxZeroVelocityNoiseStandardDeviation,
            settings.zeroVelocityNoiseStandardDeviation(-0.5),
            0.0
        )
        assertEquals(
            settings.maxZeroVelocityNoiseStandardDeviation,
            settings.zeroVelocityNoiseStandardDeviation(Double.NEGATIVE_INFINITY),
            0.0
        )
        assertEquals(
            settings.minZeroVelocityNoiseStandardDeviation,
            settings.zeroVelocityNoiseStandardDeviation(1.5),
            ABSOLUTE_ERROR
        )
        assertEquals(
            settings.minZeroVelocityNoiseStandardDeviation,
            settings.zeroVelocityNoiseStandardDeviation(Double.POSITIVE_INFINITY),
            ABSOLUTE_ERROR
        )
    }

    @Test
    fun zeroUpdateNoiseScale_scalesNoiseVarianceWithInverseOfInterval() {
        val settings = PoseFilterSettings()
        assertEquals(0.005, settings.zeroUpdateReferenceInterval, 0.0)
        assertEquals(
            PoseFilterSettings.DEFAULT_ZERO_UPDATE_REFERENCE_INTERVAL,
            settings.zeroUpdateReferenceInterval,
            0.0
        )

        // 1 at the reference interval; R = σ² τ_ref / τ at any other
        assertEquals(1.0, settings.zeroUpdateNoiseScale(0.005), 0.0)
        assertEquals(0.5, settings.zeroUpdateNoiseScale(0.02), ABSOLUTE_ERROR)
        assertEquals(sqrt(2.5), settings.zeroUpdateNoiseScale(0.002), ABSOLUTE_ERROR)
        val other = PoseFilterSettings(zeroUpdateReferenceInterval = 0.02)
        assertEquals(1.0, other.zeroUpdateNoiseScale(0.02), 0.0)
        assertEquals(2.0, other.zeroUpdateNoiseScale(0.005), ABSOLUTE_ERROR)

        // an interval that is not usable leaves the noise as it is
        for (invalid in doubleArrayOf(0.0, -0.01, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertEquals(1.0, settings.zeroUpdateNoiseScale(invalid), 0.0)
        }

        for (invalid in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(zeroUpdateReferenceInterval = invalid)
            }
        }
    }

    @Test
    fun zeroVelocityNoiseStandardDeviation_whenConfidenceIsNaN_returnsMaximum() {
        val settings = PoseFilterSettings()

        assertEquals(
            settings.maxZeroVelocityNoiseStandardDeviation,
            settings.zeroVelocityNoiseStandardDeviation(Double.NaN),
            0.0
        )
    }

    @Test
    fun noisePsd_whenValidValues_returnsVarianceTimesInterval() {
        // eq. 14.83: S = sigma^2 * tau_i
        assertEquals(0.04 * 0.04 * 0.005, PoseFilterSettings.noisePsd(0.04, 0.005), 1e-18)
        assertEquals(0.0, PoseFilterSettings.noisePsd(0.0, 0.02), 0.0)
    }

    @Test
    fun noisePsd_whenWhiteNoiseSampledAtDifferentRates_returnsSamePsd() {
        // a white noise of a given PSD has a per-sample variance of S / tau_i, so the PSD
        // recovered at 50, 200 and 500 Hz must be the same
        val psd = 1e-5
        for (rate in doubleArrayOf(50.0, 200.0, 500.0)) {
            val interval = 1.0 / rate
            val sd = sqrt(psd / interval)

            assertEquals(psd, PoseFilterSettings.noisePsd(sd, interval), 1e-18)
        }
    }

    @Test
    fun noisePsd_whenInvalidValues_throwsIllegalArgumentException() {
        for (invalid in INVALID_NON_NEGATIVE) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings.noisePsd(invalid, 0.005)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings.noisePsd(0.04, invalid)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.noisePsd(0.04, 0.0)
        }
    }

    @Test
    fun fromNoiseStandardDeviations_whenDefaultBase_replacesOnlyWhiteNoisePsds() {
        val settings = PoseFilterSettings.fromNoiseStandardDeviations(
            accelerometerNoiseStandardDeviation = 0.03,
            accelerometerTimeInterval = 0.005,
            gyroscopeNoiseStandardDeviation = 0.002,
            gyroscopeTimeInterval = 0.0025
        )

        assertEquals(0.03 * 0.03 * 0.005, settings.accelerometerNoisePsd, 1e-18)
        assertEquals(0.002 * 0.002 * 0.0025, settings.gyroscopeNoisePsd, 1e-18)
        assertEquals(
            PoseFilterSettings().copy(
                accelerometerNoisePsd = settings.accelerometerNoisePsd,
                gyroscopeNoisePsd = settings.gyroscopeNoisePsd
            ),
            settings
        )
    }

    @Test
    fun fromNoiseStandardDeviations_whenBaseProvided_keepsOtherBaseValues() {
        val base = customBase()

        val settings = PoseFilterSettings.fromNoiseStandardDeviations(0.03, 0.005, 0.002, 0.0025, base)

        assertEquals(
            base.copy(
                accelerometerNoisePsd = 0.03 * 0.03 * 0.005,
                gyroscopeNoisePsd = 0.002 * 0.002 * 0.0025
            ),
            settings
        )
    }

    @Test
    fun fromNoiseStandardDeviations_whenInvalidValues_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromNoiseStandardDeviations(-0.03, 0.005, 0.002, 0.0025)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromNoiseStandardDeviations(0.03, 0.0, 0.002, 0.0025)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromNoiseStandardDeviations(0.03, 0.005, Double.NaN, 0.0025)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromNoiseStandardDeviations(0.03, 0.005, 0.002, -0.0025)
        }
    }

    @Test
    fun fromNoiseEstimators_whenResultsAvailable_usesMeanVarianceTimesAverageInterval() {
        stubAccelerometerEstimator()
        stubGyroscopeEstimator()

        val settings = PoseFilterSettings.fromNoiseEstimators(
            accelerometerNoiseEstimator,
            gyroscopeNoiseEstimator
        )

        assertEquals(EXPECTED_ACCELEROMETER_PSD, settings.accelerometerNoisePsd, 1e-18)
        assertEquals(EXPECTED_GYROSCOPE_PSD, settings.gyroscopeNoisePsd, 1e-18)
        assertEquals(
            PoseFilterSettings().copy(
                accelerometerNoisePsd = settings.accelerometerNoisePsd,
                gyroscopeNoisePsd = settings.gyroscopeNoisePsd
            ),
            settings
        )
    }

    @Test
    fun fromNoiseEstimators_whenBaseProvided_keepsOtherBaseValues() {
        stubAccelerometerEstimator()
        stubGyroscopeEstimator()
        val base = customBase()

        val settings = PoseFilterSettings.fromNoiseEstimators(
            accelerometerNoiseEstimator,
            gyroscopeNoiseEstimator,
            base
        )

        assertEquals(EXPECTED_ACCELEROMETER_PSD, settings.accelerometerNoisePsd, 1e-18)
        assertEquals(EXPECTED_GYROSCOPE_PSD, settings.gyroscopeNoisePsd, 1e-18)
        assertEquals(
            base.copy(
                accelerometerNoisePsd = settings.accelerometerNoisePsd,
                gyroscopeNoisePsd = settings.gyroscopeNoisePsd
            ),
            settings
        )
    }

    @Test
    fun fromNoiseEstimators_whenAccelerometerResultNotAvailable_throwsIllegalStateException() {
        stubAccelerometerEstimator(resultAvailable = false)
        stubGyroscopeEstimator()

        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromNoiseEstimators(
                accelerometerNoiseEstimator,
                gyroscopeNoiseEstimator
            )
        }
    }

    @Test
    fun fromNoiseEstimators_whenGyroscopeResultNotAvailable_throwsIllegalStateException() {
        stubAccelerometerEstimator()
        stubGyroscopeEstimator(resultAvailable = false)

        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromNoiseEstimators(
                accelerometerNoiseEstimator,
                gyroscopeNoiseEstimator
            )
        }
    }

    @Test
    fun fromNoiseEstimators_whenResultUnreliable_throwsIllegalStateException() {
        stubAccelerometerEstimator()
        stubGyroscopeEstimator(resultUnreliable = true)

        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromNoiseEstimators(
                accelerometerNoiseEstimator,
                gyroscopeNoiseEstimator
            )
        }
    }

    @Test
    fun fromAccelerometerNoiseEstimator_whenResultAvailable_replacesOnlyAccelerometerNoisePsd() {
        stubAccelerometerEstimator()
        val base = customBase()

        val settings = PoseFilterSettings.fromAccelerometerNoiseEstimator(
            accelerometerNoiseEstimator,
            base
        )

        assertEquals(EXPECTED_ACCELEROMETER_PSD, settings.accelerometerNoisePsd, 1e-18)
        assertEquals(base.copy(accelerometerNoisePsd = settings.accelerometerNoisePsd), settings)
    }

    @Test
    fun fromAccelerometerNoiseEstimator_whenDefaultBase_keepsDefaults() {
        stubAccelerometerEstimator()

        val settings = PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)

        assertEquals(
            PoseFilterSettings().copy(accelerometerNoisePsd = settings.accelerometerNoisePsd),
            settings
        )
    }

    @Test
    fun fromAccelerometerNoiseEstimator_whenResultUnreliable_throwsIllegalStateException() {
        stubAccelerometerEstimator(resultUnreliable = true)

        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }
    }

    @Test
    fun fromAccelerometerNoiseEstimator_whenValueMissing_throwsIllegalStateException() {
        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.varianceX }.returns(null)
        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }

        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.varianceY }.returns(null)
        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }

        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.varianceZ }.returns(null)
        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }

        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.averageTimeInterval }.returns(null)
        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }
    }

    @Test
    fun fromAccelerometerNoiseEstimator_whenEstimatedValueInvalid_throwsIllegalArgumentException() {
        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.varianceX }.returns(Double.NaN)
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }

        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.varianceY }.returns(-1.0)
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }

        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.varianceZ }.returns(Double.POSITIVE_INFINITY)
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }

        stubAccelerometerEstimator()
        every { accelerometerNoiseEstimator.averageTimeInterval }.returns(0.0)
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings.fromAccelerometerNoiseEstimator(accelerometerNoiseEstimator)
        }
    }

    @Test
    fun fromGyroscopeNoiseEstimator_whenResultAvailable_replacesOnlyGyroscopeNoisePsd() {
        stubGyroscopeEstimator()
        val base = customBase()

        val settings = PoseFilterSettings.fromGyroscopeNoiseEstimator(gyroscopeNoiseEstimator, base)

        assertEquals(EXPECTED_GYROSCOPE_PSD, settings.gyroscopeNoisePsd, 1e-18)
        assertEquals(base.copy(gyroscopeNoisePsd = settings.gyroscopeNoisePsd), settings)
    }

    @Test
    fun fromGyroscopeNoiseEstimator_whenDefaultBase_keepsDefaults() {
        stubGyroscopeEstimator()

        val settings = PoseFilterSettings.fromGyroscopeNoiseEstimator(gyroscopeNoiseEstimator)

        assertEquals(
            PoseFilterSettings().copy(gyroscopeNoisePsd = settings.gyroscopeNoisePsd),
            settings
        )
    }

    @Test
    fun fromGyroscopeNoiseEstimator_whenResultNotAvailable_throwsIllegalStateException() {
        stubGyroscopeEstimator(resultAvailable = false)

        assertThrows(IllegalStateException::class.java) {
            PoseFilterSettings.fromGyroscopeNoiseEstimator(gyroscopeNoiseEstimator)
        }
    }

    private fun stubAccelerometerEstimator(
        resultAvailable: Boolean = true,
        resultUnreliable: Boolean = false
    ) {
        every { accelerometerNoiseEstimator.resultAvailable }.returns(resultAvailable)
        every { accelerometerNoiseEstimator.resultUnreliable }.returns(resultUnreliable)
        every { accelerometerNoiseEstimator.varianceX }.returns(ACCELEROMETER_VARIANCE_X)
        every { accelerometerNoiseEstimator.varianceY }.returns(ACCELEROMETER_VARIANCE_Y)
        every { accelerometerNoiseEstimator.varianceZ }.returns(ACCELEROMETER_VARIANCE_Z)
        every { accelerometerNoiseEstimator.averageTimeInterval }.returns(ACCELEROMETER_INTERVAL)
    }

    private fun stubGyroscopeEstimator(
        resultAvailable: Boolean = true,
        resultUnreliable: Boolean = false
    ) {
        every { gyroscopeNoiseEstimator.resultAvailable }.returns(resultAvailable)
        every { gyroscopeNoiseEstimator.resultUnreliable }.returns(resultUnreliable)
        every { gyroscopeNoiseEstimator.varianceX }.returns(GYROSCOPE_VARIANCE_X)
        every { gyroscopeNoiseEstimator.varianceY }.returns(GYROSCOPE_VARIANCE_Y)
        every { gyroscopeNoiseEstimator.varianceZ }.returns(GYROSCOPE_VARIANCE_Z)
        every { gyroscopeNoiseEstimator.averageTimeInterval }.returns(GYROSCOPE_INTERVAL)
    }

    private fun customBase() = PoseFilterSettings(
        gyroscopeNoisePsd = 1.0,
        accelerometerNoisePsd = 2.0,
        accelerometerBiasPsd = 3.0,
        gyroscopeBiasPsd = 4.0,
        initialAttitudeStandardDeviation = 5.0,
        initialVelocityStandardDeviation = 6.0,
        initialPositionStandardDeviation = 7.0,
        initialAccelerometerBiasStandardDeviation = 8.0,
        initialGyroscopeBiasStandardDeviation = 9.0,
        minZeroVelocityNoiseStandardDeviation = 10.0,
        maxZeroVelocityNoiseStandardDeviation = 11.0,
        zeroPositionDisplacementNoiseStandardDeviation = 13.0,
        zeroPositionDisplacementUpdateEnabled = true
    )

    private companion object {
        const val ABSOLUTE_ERROR = 1e-12

        // accelerometer variances per axis, in (m/s^2)^2, sampled every 5 ms (200 Hz)
        const val ACCELEROMETER_VARIANCE_X = 1.0e-3
        const val ACCELEROMETER_VARIANCE_Y = 1.6e-3
        const val ACCELEROMETER_VARIANCE_Z = 2.2e-3
        const val ACCELEROMETER_INTERVAL = 0.005

        // gyroscope variances per axis, in (rad/s)^2, sampled every 2.5 ms (400 Hz)
        const val GYROSCOPE_VARIANCE_X = 1.0e-5
        const val GYROSCOPE_VARIANCE_Y = 2.5e-5
        const val GYROSCOPE_VARIANCE_Z = 4.0e-5
        const val GYROSCOPE_INTERVAL = 0.0025

        // S = mean(variance) * interval (Groves eq. 14.83), computed by hand:
        // 1.6e-3 * 0.005 = 8e-6 m^2/s^3 and 2.5e-5 * 0.0025 = 6.25e-8 rad^2/s
        const val EXPECTED_ACCELEROMETER_PSD = 8.0e-6
        const val EXPECTED_GYROSCOPE_PSD = 6.25e-8

        val INVALID_NON_NEGATIVE = doubleArrayOf(
            -1.0,
            Double.NaN,
            Double.POSITIVE_INFINITY,
            Double.NEGATIVE_INFINITY
        )

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
