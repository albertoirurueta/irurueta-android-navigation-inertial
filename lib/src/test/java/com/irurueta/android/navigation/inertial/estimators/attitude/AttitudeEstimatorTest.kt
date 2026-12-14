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
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.AttitudeSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.AttitudeProcessor
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType
import com.irurueta.statistics.UniformRandomizer
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.justRun
import io.mockk.mockkStatic
import io.mockk.spyk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test

class AttitudeEstimatorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK(relaxUnitFun = true)
    private lateinit var attitudeAvailableListener: AttitudeEstimator.OnAttitudeAvailableListener

    @MockK(relaxUnitFun = true)
    private lateinit var accuracyChangedListener: AttitudeEstimator.OnAccuracyChangedListener

    @MockK
    private lateinit var context: Context

    @Test
    fun constructor_whenRequiredProperties_setsDefaultValues() {
        val estimator = AttitudeEstimator(context)

        // check
        assertSame(context, estimator.context)
        assertEquals(SensorDelay.FASTEST, estimator.sensorDelay)
        assertEquals(AttitudeSensorType.ABSOLUTE_ATTITUDE, estimator.attitudeSensorType)
        assertFalse(estimator.estimateCoordinateTransformation)
        assertTrue(estimator.estimateEulerAngles)
        assertNull(estimator.attitudeAvailableListener)
        assertNull(estimator.accuracyChangedListener)
        assertFalse(estimator.running)
    }

    @Test
    fun constructor_whenAllProperties_setsDefaultValues() {
        val estimator = AttitudeEstimator(
            context,
            SensorDelay.FASTEST,
            AttitudeSensorType.RELATIVE_ATTITUDE,
            estimateCoordinateTransformation = true,
            estimateEulerAngles = false,
            attitudeAvailableListener = attitudeAvailableListener,
            accuracyChangedListener = accuracyChangedListener
        )

        // check
        assertSame(context, estimator.context)
        assertEquals(SensorDelay.FASTEST, estimator.sensorDelay)
        assertEquals(AttitudeSensorType.RELATIVE_ATTITUDE, estimator.attitudeSensorType)
        assertTrue(estimator.estimateCoordinateTransformation)
        assertFalse(estimator.estimateEulerAngles)
        assertSame(attitudeAvailableListener, estimator.attitudeAvailableListener)
        assertSame(accuracyChangedListener, estimator.accuracyChangedListener)
        assertFalse(estimator.running)
    }

    @Test
    fun attitudeAvailableListener_setsExpectedValue() {
        val estimator = AttitudeEstimator(context)

        // check default value
        assertNull(estimator.attitudeAvailableListener)

        // set new value
        estimator.attitudeAvailableListener = attitudeAvailableListener

        // check
        assertSame(attitudeAvailableListener, estimator.attitudeAvailableListener)
    }

    @Test
    fun accuracyChangedListener_setsExpectedValue() {
        val estimator = AttitudeEstimator(context)

        // check default value
        assertNull(estimator.accuracyChangedListener)

        // set new value
        estimator.accuracyChangedListener = accuracyChangedListener

        // check
        assertSame(accuracyChangedListener, estimator.accuracyChangedListener)
    }

    @Test
    fun start_whenRunning_throwsIllegalStateException() {
        mockkStatic(SystemClock::class) {
            val startTimestamp = System.nanoTime()
            every { SystemClock.elapsedRealtimeNanos() }.returns(startTimestamp)

            val estimator = AttitudeEstimator(context)

            // set as running
            estimator.setPrivateProperty("running", true)

            // start
            assertThrows(IllegalStateException::class.java) {
                estimator.start()
            }
        }
    }

    @Test
    fun start_whenNotRunning_callsInternalCollector() {
        val estimator = AttitudeEstimator(context)

        // setup spy
        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)
        val attitudeSensorCollectorSpy = spyk(attitudeSensorCollector)
        every { attitudeSensorCollectorSpy.start(any()) }.returns(true)
        estimator.setPrivateProperty("attitudeSensorCollector", attitudeSensorCollectorSpy)


        val startTimestamp = System.nanoTime()
        assertTrue(estimator.start(startTimestamp))

        verify(exactly = 1) { attitudeSensorCollectorSpy.start(startTimestamp) }
    }

    @Test
    fun stop_callsInternalCollector() {
        val estimator = AttitudeEstimator(context)

        // setup spy
        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)
        val attitudeSensorCollectorSpy = spyk(attitudeSensorCollector)
        justRun { attitudeSensorCollectorSpy.stop() }
        estimator.setPrivateProperty("attitudeSensorCollector", attitudeSensorCollectorSpy)

        // set as running
        estimator.setPrivateProperty("running", true)


        // stop
        estimator.stop()

        // check
        assertFalse(estimator.running)
        verify(exactly = 1) { attitudeSensorCollectorSpy.stop() }
    }

    @Test
    fun attitudeSensorCollector_whenAccuracyChangedAndNoListener_makesNoAction() {
        val estimator = AttitudeEstimator(context)

        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)

        val listener = attitudeSensorCollector.accuracyChangedListener
        requireNotNull(listener)
        listener.onAccuracyChanged(attitudeSensorCollector, null)
    }

    @Test
    fun attitudeSensorCollector_whenAccuracyChangedAndListener_notifies() {
        val estimator =
            AttitudeEstimator(context, accuracyChangedListener = accuracyChangedListener)

        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)

        val listener = attitudeSensorCollector.accuracyChangedListener
        requireNotNull(listener)
        listener.onAccuracyChanged(attitudeSensorCollector, SensorAccuracy.HIGH)

        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator,
                SensorType.ABSOLUTE_ATTITUDE,
                SensorAccuracy.HIGH
            )
        }
    }

    @Test
    fun attitudeSensorCollector_whenMeasurementAndNoListener_processesMeasurement() {
        val estimator = AttitudeEstimator(
            context,
            estimateCoordinateTransformation = false,
            estimateEulerAngles = false
        )

        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)

        val listener = attitudeSensorCollector.measurementListener
        requireNotNull(listener)

        val attitude: Quaternion? = estimator.getPrivateProperty("attitude")
        requireNotNull(attitude)

        // setup spy
        val attitudeProcessor: AttitudeProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // check default value
        assertEquals(Quaternion(), attitude)

        // call listener
        val measurementAttitude = getAttitude()
        val randomizer = UniformRandomizer()
        val headingAccuracy =
            Math.toRadians(randomizer.nextDouble(0.0, MAX_ANGLE_DEGREES)).toFloat()
        val timestamp = System.nanoTime()
        val measurement =
            AttitudeSensorMeasurement(
                measurementAttitude,
                headingAccuracy,
                timestamp,
                SensorAccuracy.HIGH
            )
        listener.onMeasurement(attitudeSensorCollector, measurement)

        // check
        assertEquals(
            ENUtoNEDConverter.conversionRotation.multiplyAndReturnNew(
                ENUtoNEDConverter.conversionRotation.multiplyAndReturnNew(
                    measurementAttitude.inverseAndReturnNew()
                ).inverseAndReturnNew()
            ), attitude
        )

        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }

        val coordinateTransformation: CoordinateTransformation? =
            estimator.getPrivateProperty("coordinateTransformation")
        assertEquals(
            CoordinateTransformation(
                FrameType.BODY_FRAME,
                FrameType.LOCAL_NAVIGATION_FRAME
            ), coordinateTransformation
        )

        val eulerAngles: DoubleArray? = estimator.getPrivateProperty("eulerAngles")
        assertArrayEquals(DoubleArray(Quaternion.N_ANGLES), eulerAngles, 0.0)
    }

    @Test
    fun attitudeSensorCollector_whenMeasurementListenerCoordinateTransformationAndEulerAnglesDisabled_notifies() {
        val estimator = AttitudeEstimator(
            context,
            estimateCoordinateTransformation = false,
            estimateEulerAngles = false,
            attitudeAvailableListener = attitudeAvailableListener
        )

        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)

        val listener = attitudeSensorCollector.measurementListener
        requireNotNull(listener)

        val attitude: Quaternion? = estimator.getPrivateProperty("attitude")
        requireNotNull(attitude)

        // setup spy
        val attitudeProcessor: AttitudeProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // check default value
        assertEquals(Quaternion(), attitude)

        // call listener
        val measurementAttitude = getAttitude()
        val randomizer = UniformRandomizer()
        val headingAccuracy =
            Math.toRadians(randomizer.nextDouble(0.0, MAX_ANGLE_DEGREES)).toFloat()
        val timestamp = System.nanoTime()
        val measurement = AttitudeSensorMeasurement(
            measurementAttitude,
            headingAccuracy,
            timestamp,
            SensorAccuracy.HIGH
        )
        listener.onMeasurement(attitudeSensorCollector, measurement)

        // check
        val expectedAttitude =
            ENUtoNEDConverter.conversionRotation.multiplyAndReturnNew(
                ENUtoNEDConverter.conversionRotation.multiplyAndReturnNew(
                    measurementAttitude.inverseAndReturnNew()
                ).inverseAndReturnNew()
            )
        assertEquals(expectedAttitude, attitude)

        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }

        val coordinateTransformation: CoordinateTransformation? =
            estimator.getPrivateProperty("coordinateTransformation")
        assertEquals(
            CoordinateTransformation(
                FrameType.BODY_FRAME,
                FrameType.LOCAL_NAVIGATION_FRAME
            ), coordinateTransformation
        )

        val eulerAngles: DoubleArray? = estimator.getPrivateProperty("eulerAngles")
        assertArrayEquals(DoubleArray(Quaternion.N_ANGLES), eulerAngles, 0.0)

        verify(exactly = 1) {
            attitudeAvailableListener.onAttitudeAvailable(
                estimator,
                expectedAttitude,
                timestamp,
                headingAccuracy,
                null,
                null,
                null,
                null
            )
        }
    }

    @Test
    fun attitudeSensorCollector_whenMeasurementListenerCoordinateTransformationAndEulerAnglesEnabled_notifies() {
        val estimator = AttitudeEstimator(
            context,
            estimateCoordinateTransformation = true,
            estimateEulerAngles = true,
            attitudeAvailableListener = attitudeAvailableListener
        )

        val attitudeSensorCollector: AttitudeSensorCollector? =
            estimator.getPrivateProperty("attitudeSensorCollector")
        requireNotNull(attitudeSensorCollector)

        val listener = attitudeSensorCollector.measurementListener
        requireNotNull(listener)

        val attitude: Quaternion? = estimator.getPrivateProperty("attitude")
        requireNotNull(attitude)

        // setup spy
        val attitudeProcessor: AttitudeProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // check default value
        assertEquals(Quaternion(), attitude)

        // call listener
        val measurementAttitude = getAttitude()
        val randomizer = UniformRandomizer()
        val headingAccuracy = Math.toRadians(randomizer.nextDouble(0.0, MAX_ANGLE_DEGREES))
            .toFloat()
        val timestamp = System.nanoTime()
        val measurement = AttitudeSensorMeasurement(
            measurementAttitude,
            headingAccuracy,
            timestamp,
            SensorAccuracy.HIGH
        )
        listener.onMeasurement(attitudeSensorCollector, measurement)

        // check
        val expectedAttitude = ENUtoNEDConverter.convertAndReturnNew(measurementAttitude)
        assertEquals(expectedAttitude, attitude)

        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }

        val expectedCoordinateTransformation = CoordinateTransformation(
            expectedAttitude,
            FrameType.BODY_FRAME,
            FrameType.LOCAL_NAVIGATION_FRAME
        )
        val coordinateTransformation: CoordinateTransformation? =
            estimator.getPrivateProperty("coordinateTransformation")
        assertEquals(expectedCoordinateTransformation, coordinateTransformation)

        val expectedEulerAngles = expectedAttitude.toEulerAngles()
        val eulerAngles: DoubleArray? = estimator.getPrivateProperty("eulerAngles")
        assertArrayEquals(expectedEulerAngles, eulerAngles, 0.0)

        verify(exactly = 1) {
            attitudeAvailableListener.onAttitudeAvailable(
                estimator,
                expectedAttitude,
                timestamp,
                headingAccuracy,
                expectedEulerAngles[0],
                expectedEulerAngles[1],
                expectedEulerAngles[2],
                expectedCoordinateTransformation
            )
        }
    }

    private companion object {
        const val MIN_ANGLE_DEGREES = -45.0
        const val MAX_ANGLE_DEGREES = 45.0

        fun getAttitude(): Quaternion {
            val randomizer = UniformRandomizer()
            val roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
            val pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
            val yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))

            return Quaternion(roll, pitch, yaw)
        }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}