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

import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import io.mockk.every
import io.mockk.mockk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment

/**
 * Tests of [AndroidExperimentEngine]: the attitude source, sensor types and calibration of the
 * estimator of each variant.
 */
@RunWith(RobolectricTestRunner::class)
class AndroidExperimentEngineTest {

    private val calibration = CalibrationResult(
        accelerometer = AccelerometerCalibration(0.01, 0.02, 0.03),
        timestampMillis = 5L,
        noise = SensorNoiseProfile(accelerometerStandardDeviation = 0.02)
    )

    private val created = ArrayList<Created>()

    @Test
    fun start_mapsTheFilterToTheAttitudeSourceOfEveryVariant() {
        for ((filter, source) in listOf(
            ExperimentAttitudeFilter.COMPLEMENTARY to AttitudeSource.COMPLEMENTARY,
            ExperimentAttitudeFilter.KALMAN to AttitudeSource.KALMAN
        )) {
            created.clear()

            val failed = engine().start(ALL, calibration, filter) { _, _, _, _ -> }

            assertEquals(emptyMap<ExperimentVariant, String>(), failed)
            assertEquals(ALL.size, created.size)
            assertEquals(List(ALL.size) { source }, created.map { it.attitudeSource })
        }
    }

    @Test
    fun start_setsSensorTypesAndCalibrationOfEachVariant() {
        for (variant in ExperimentVariant.entries) {
            created.clear()

            engine().start(
                setOf(variant), calibration, ExperimentAttitudeFilter.KALMAN
            ) { _, _, _, _ -> }

            val estimator = created.single()
            assertEquals(
                variant.name, variant == ExperimentVariant.ANDROID_CALIBRATED,
                estimator.calibratedSensors
            )
            when (variant) {
                ExperimentVariant.LIBRARY_CALIBRATION ->
                    verify(exactly = 1) { estimator.estimator.calibration = calibration }

                ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE -> verify(exactly = 1) {
                    estimator.estimator.calibration = calibration.copy(noise = null)
                }

                else -> verify(exactly = 0) { estimator.estimator.calibration = any() }
            }
        }
    }

    @Test
    fun start_whenAnEstimatorCannotStart_reportsItAndStopsOnlyTheStartedOnes() {
        val engine = engine { calibratedSensors -> !calibratedSensors }

        val failed = engine.start(
            ALL, calibration, ExperimentAttitudeFilter.COMPLEMENTARY
        ) { _, _, _, _ -> }
        engine.stop()
        engine.stop()

        assertEquals(
            mapOf(ExperimentVariant.ANDROID_CALIBRATED to "sensor unavailable"), failed
        )
        for (estimator in created) {
            verify(exactly = if (estimator.calibratedSensors) 0 else 1) {
                estimator.estimator.stop()
            }
        }
    }

    @Test
    fun poses_areForwardedWithTheirVariant() {
        var variant: ExperimentVariant? = null
        var time = 0L
        var attitude = DoubleArray(0)
        var position = DoubleArray(0)
        engine().start(
            setOf(ExperimentVariant.ANDROID_UNCALIBRATED), null,
            ExperimentAttitudeFilter.COMPLEMENTARY
        ) { v, t, a, p ->
            variant = v
            time = t
            attitude = a.copyOf()
            position = p.copyOf()
        }
        val rotation = Quaternion(0.5, 0.5, 0.5, 0.5)
        val pose = EuclideanTransformation3D(rotation, doubleArrayOf(1.0, 2.0, 3.0))

        val single = created.single()
        single.listener.onPoseAvailable(single.estimator, 42L, pose)

        assertEquals(ExperimentVariant.ANDROID_UNCALIBRATED, variant)
        assertEquals(42L, time)
        assertArrayEquals(doubleArrayOf(0.5, 0.5, 0.5, 0.5), attitude, 1e-12)
        assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0), position, 0.0)
    }

    @Test
    fun createLocalPoseEstimator_usesTheSensorTypesAndSource() {
        val context = RuntimeEnvironment.getApplication()

        val calibrated = AndroidExperimentEngine.createLocalPoseEstimator(
            context, AttitudeSource.COMPLEMENTARY, true
        ) { _, _, _ -> }
        val uncalibrated = AndroidExperimentEngine.createLocalPoseEstimator(
            context, AttitudeSource.KALMAN, false
        ) { _, _, _ -> }

        assertEquals(AttitudeSource.COMPLEMENTARY, calibrated.attitudeSource)
        assertEquals(AccelerometerSensorType.ACCELEROMETER, calibrated.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, calibrated.gyroscopeSensorType)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, calibrated.magnetometerSensorType)
        assertEquals(AttitudeSource.KALMAN, uncalibrated.attitudeSource)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            uncalibrated.accelerometerSensorType
        )
        assertEquals(
            GyroscopeSensorType.GYROSCOPE_UNCALIBRATED, uncalibrated.gyroscopeSensorType
        )
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED, uncalibrated.magnetometerSensorType
        )
        assertNull(uncalibrated.calibration)
    }

    @Test
    fun publicConstructor_stopWithoutStart_doesNothing() {
        AndroidExperimentEngine(RuntimeEnvironment.getApplication()).stop()

        assertEquals(0, created.size)
    }

    /**
     * Engine whose estimators are mocks recorded in [created], which start when [starts] says so.
     */
    private fun engine(starts: (calibratedSensors: Boolean) -> Boolean = { true }) =
        AndroidExperimentEngine { attitudeSource, calibratedSensors, listener ->
            val estimator = mockk<LocalPoseEstimator>(relaxed = true)
            every { estimator.start(any()) } returns starts(calibratedSensors)
            created.add(Created(attitudeSource, calibratedSensors, listener, estimator))
            estimator
        }

    /** Estimator created by the engine and the values it was created with. */
    private class Created(
        val attitudeSource: AttitudeSource,
        val calibratedSensors: Boolean,
        val listener: LocalPoseEstimator.OnPoseAvailableListener,
        val estimator: LocalPoseEstimator
    )

    companion object {
        /** Every variant. */
        private val ALL = ExperimentVariant.entries.toSet()

        /** Releases the mocks created by the tests of this class. */
        @JvmStatic
        @AfterClass
        fun release() {
            releaseMocks()
        }
    }
}
