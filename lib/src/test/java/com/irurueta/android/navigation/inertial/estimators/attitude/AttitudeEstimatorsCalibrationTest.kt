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

package com.irurueta.android.navigation.inertial.estimators.attitude

import android.content.Context
import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.GyroscopeCalibration
import com.irurueta.android.navigation.inertial.calibration.MagnetometerCalibration
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.processors.attitude.AccelerometerGravityProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.RelativeGyroscopeAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.AccelerationUnit
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test

/**
 * Tests that attitude estimators forward a [CalibrationResult] to the corrector of their
 * processors, and that the Kalman estimator derives its noise values from the noise profile.
 */
class AttitudeEstimatorsCalibrationTest {
    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun complementary_whenCalibrationSet_setsAndClearsProcessorCorrector() {
        val estimator = ComplementaryAttitudeEstimator(context)
        val processor = estimator.processor
        assertNull(processor.measurementCorrector)
        assertNull(estimator.calibration)

        estimator.calibration = calibration()

        assertBiasCorrected(processor.measurementCorrector)

        estimator.calibration = null

        assertNull(estimator.calibration)
        assertNull(processor.measurementCorrector)
    }

    @Test
    fun kalman_whenCalibrationSet_setsAndClearsProcessorCorrector() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)
        val processor: KalmanAbsoluteAttitudeProcessor = requireNotNull(
            estimator.getPrivateProperty("processor")
        )
        assertNull(processor.measurementCorrector)

        estimator.calibration = calibration()

        assertBiasCorrected(processor.measurementCorrector)

        estimator.calibration = null

        assertNull(processor.measurementCorrector)
    }

    @Test
    fun geomagnetic_whenCalibrationSet_setsCorrectorOnBothProcessorsAndGravityProcessor() {
        val estimator = GeomagneticAttitudeEstimator(context)
        val accelerometerProcessor: com.irurueta.android.navigation.inertial.processors.attitude.AccelerometerGeomagneticAttitudeProcessor =
            requireNotNull(estimator.getPrivateProperty("accelerometerProcessor"))
        val gravityProcessor: com.irurueta.android.navigation.inertial.processors.attitude.GeomagneticAttitudeProcessor =
            requireNotNull(estimator.getPrivateProperty("gravityProcessor"))
        val innerGravityProcessor: AccelerometerGravityProcessor = requireNotNull(
            accelerometerProcessor.getPrivateProperty("gravityProcessor")
        )

        estimator.calibration = calibration()

        assertBiasCorrected(accelerometerProcessor.measurementCorrector)
        assertBiasCorrected(gravityProcessor.measurementCorrector)
        assertBiasCorrected(innerGravityProcessor.measurementCorrector)

        estimator.calibration = null

        assertNull(accelerometerProcessor.measurementCorrector)
        assertNull(gravityProcessor.measurementCorrector)
        assertNull(innerGravityProcessor.measurementCorrector)
    }

    @Test
    fun leveling_whenCalibrationSet_setsAndClearsAccelerometerGravityProcessorCorrector() {
        val estimator = LevelingEstimator(context)
        val processor: AccelerometerGravityProcessor = requireNotNull(
            getPrivateProperty(
                BaseLevelingEstimator::class,
                estimator,
                "accelerometerGravityProcessor"
            )
        )

        estimator.calibration = calibration()

        assertBiasCorrected(processor.measurementCorrector)

        estimator.calibration = null

        assertNull(processor.measurementCorrector)
    }

    @Test
    fun relativeGyroscope_whenCalibrationSet_setsAndClearsProcessorCorrector() {
        val estimator = RelativeGyroscopeAttitudeEstimator(context)
        val processor: RelativeGyroscopeAttitudeProcessor =
            requireNotNull(estimator.getPrivateProperty("processor"))

        estimator.calibration = calibration()

        assertBiasCorrected(processor.measurementCorrector)

        estimator.calibration = null

        assertNull(processor.measurementCorrector)
    }

    @Test
    fun kalmanFromCalibration_whenNoiseNotGiven_usesProfileValues() {
        val result = calibration(
            SensorNoiseProfile(
                accelerometerStandardDeviation = 0.02,
                gyroscopePsd = 3e-7,
                magnetometerStandardDeviation = 4e-7
            )
        )

        val estimator = KalmanAbsoluteAttitudeEstimator.fromCalibration(context, result)

        assertEquals(3e-7, estimator.gyroscopeNoisePsd, 0.0)
        assertEquals(0.02, estimator.accelerometerNoiseStandardDeviation, 0.0)
        assertEquals(4e-7, estimator.magnetometerNoiseStandardDeviation, 0.0)
        assertSame(result, estimator.calibration)
        val processor: KalmanAbsoluteAttitudeProcessor =
            requireNotNull(estimator.getPrivateProperty("processor"))
        assertBiasCorrected(processor.measurementCorrector)
        assertEquals(3e-7, processor.gyroscopeNoisePsd, 0.0)
    }

    @Test
    fun kalmanFromCalibration_whenNoiseGiven_explicitValuesWin() {
        val result = calibration(
            SensorNoiseProfile(
                accelerometerStandardDeviation = 0.02,
                gyroscopePsd = 3e-7,
                magnetometerStandardDeviation = 4e-7
            )
        )

        val estimator = KalmanAbsoluteAttitudeEstimator.fromCalibration(
            context,
            result,
            gyroscopeNoisePsd = 1e-6,
            accelerometerNoiseStandardDeviation = 0.5
        )

        assertEquals(1e-6, estimator.gyroscopeNoisePsd, 0.0)
        assertEquals(0.5, estimator.accelerometerNoiseStandardDeviation, 0.0)
        assertEquals(4e-7, estimator.magnetometerNoiseStandardDeviation, 0.0)
    }

    @Test
    fun kalmanFromCalibration_whenNoProfile_usesDefaults() {
        val estimator = KalmanAbsoluteAttitudeEstimator.fromCalibration(context, calibration())

        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD,
            estimator.gyroscopeNoisePsd,
            0.0
        )
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            estimator.accelerometerNoiseStandardDeviation,
            0.0
        )
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION,
            estimator.magnetometerNoiseStandardDeviation,
            0.0
        )
    }

    @Test
    fun kalmanFromCalibration_accelerometerNoiseIsMeasuredOnlyIfItComesFromAPsd() {
        fun isMeasured(noise: SensorNoiseProfile?, explicit: Double? = null): Boolean {
            val estimator = KalmanAbsoluteAttitudeEstimator.fromCalibration(
                context,
                calibration(noise),
                accelerometerNoiseStandardDeviation = explicit
            )
            val processor: KalmanAbsoluteAttitudeProcessor =
                requireNotNull(estimator.getPrivateProperty("processor"))
            return processor.isAccelerometerNoiseMeasured
        }

        assertTrue(isMeasured(SensorNoiseProfile(accelerometerPsd = 4.5e-6)))
        assertFalse(isMeasured(SensorNoiseProfile(accelerometerPsd = 4.5e-6), explicit = 0.5))
        assertFalse(isMeasured(SensorNoiseProfile(accelerometerPsd = Double.NaN)))
        assertFalse(isMeasured(SensorNoiseProfile(accelerometerStandardDeviation = 0.02)))
        assertFalse(isMeasured(null))
    }

    @Test
    fun kalmanFromCalibration_magnetometerNoiseIsMeasuredOnlyIfItComesFromAPsd() {
        fun isMeasured(noise: SensorNoiseProfile?, explicit: Double? = null): Boolean {
            val estimator = KalmanAbsoluteAttitudeEstimator.fromCalibration(
                context,
                calibration(noise),
                magnetometerNoiseStandardDeviation = explicit
            )
            val processor: KalmanAbsoluteAttitudeProcessor =
                requireNotNull(estimator.getPrivateProperty("processor"))
            assertFalse(processor.isAccelerometerNoiseMeasured)
            return processor.isMagnetometerNoiseMeasured
        }

        assertTrue(isMeasured(SensorNoiseProfile(magnetometerPsd = 4.5e-16)))
        assertFalse(isMeasured(SensorNoiseProfile(magnetometerPsd = 4.5e-16), explicit = 4e-7))
        assertFalse(isMeasured(SensorNoiseProfile(magnetometerPsd = Double.NaN)))
        assertFalse(isMeasured(SensorNoiseProfile(magnetometerStandardDeviation = 4e-7)))
        assertFalse(isMeasured(null))
    }

    @Test
    fun calibration_whenSolvedWithAnotherSensorType_isRejected() {
        val kalman = KalmanAbsoluteAttitudeEstimator(
            context,
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER
        )
        assertThrows(IllegalArgumentException::class.java) { kalman.calibration = calibration() }
        assertNull(kalman.calibration)

        val complementary = ComplementaryAttitudeEstimator(
            context,
            gyroscopeSensorType = GyroscopeSensorType.GYROSCOPE
        )
        assertThrows(IllegalArgumentException::class.java) {
            complementary.calibration = calibration()
        }
        assertNull(complementary.calibration)
        assertNull(complementary.processor.measurementCorrector)

        // a sensor the result does not calibrate is not checked
        complementary.calibration = CalibrationResult(
            accelerometer = AccelerometerCalibration(biasX = BIAS)
        )
        assertBiasCorrected(complementary.processor.measurementCorrector)
    }

    @Test
    fun calibration_whenRunning_isRejected() {
        val complementary = ComplementaryAttitudeEstimator(context)
        complementary.setPrivateProperty("running", true)
        assertThrows(IllegalStateException::class.java) {
            complementary.calibration = calibration()
        }
        assertNull(complementary.calibration)
        assertNull(complementary.processor.measurementCorrector)

        val kalman = KalmanAbsoluteAttitudeEstimator(context)
        kalman.setPrivateProperty("running", true)
        assertThrows(IllegalStateException::class.java) { kalman.calibration = calibration() }
        assertNull(kalman.calibration)

        val geomagnetic = GeomagneticAttitudeEstimator(context)
        geomagnetic.setPrivateProperty("running", true)
        assertThrows(IllegalStateException::class.java) { geomagnetic.calibration = calibration() }
        assertNull(geomagnetic.calibration)
    }

    private fun calibration(noise: SensorNoiseProfile? = null) = CalibrationResult(
        accelerometer = AccelerometerCalibration(biasX = BIAS),
        gyroscope = GyroscopeCalibration(biasX = 0.001),
        magnetometer = MagnetometerCalibration(hardIronX = 1.0),
        noise = noise
    )

    private fun assertBiasCorrected(corrector: MeasurementCorrector?) {
        assertNotNull(corrector)
        val raw = AccelerationTriad(1.0, 2.0, 3.0)
        val result = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        requireNotNull(corrector).correctAcceleration(raw, result)
        assertEquals(1.0 - BIAS, result.valueX, 1e-12)
        assertEquals(2.0, result.valueY, 1e-12)
        assertEquals(3.0, result.valueZ, 1e-12)
    }

    private companion object {
        const val BIAS = 0.1

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
