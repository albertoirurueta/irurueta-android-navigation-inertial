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

package com.irurueta.android.navigation.inertial.processors.attitude

import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.statistics.UniformRandomizer
import io.mockk.Called
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.mockk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test

class RelativeGyroscopeAttitudeProcessorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK(relaxUnitFun = true)
    private lateinit var listener: BaseRelativeGyroscopeAttitudeProcessor.OnProcessedListener

    @Test
    fun constructor_whenNoParameters_setsDefaultValues() {
        val processor = RelativeGyroscopeAttitudeProcessor()

        assertNull(processor.processorListener)
        assertEquals(Quaternion(), processor.attitude)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
    }

    @Test
    fun constructor_whenListener_setsExpectedValues() {
        val processor = RelativeGyroscopeAttitudeProcessor(listener)

        assertSame(listener, processor.processorListener)
        assertEquals(Quaternion(), processor.attitude)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
    }

    @Test
    fun processorListener_setsExpectedValue() {
        val processor = RelativeGyroscopeAttitudeProcessor()

        // check default value
        assertNull(processor.processorListener)

        // set new value
        processor.processorListener = listener

        // check
        assertSame(listener, processor.processorListener)
    }

    @Test
    fun process_whenFirstMeasurement_setsPreviousTimestamp() {
        val processor = RelativeGyroscopeAttitudeProcessor(listener)

        val previousTimestamp1: Long? = getPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "previousTimestamp"
        )
        requireNotNull(previousTimestamp1)
        assertEquals(-1L, previousTimestamp1)

        val randomizer = UniformRandomizer()
        val wx = randomizer.nextFloat()
        val wy = randomizer.nextFloat()
        val wz = randomizer.nextFloat()
        val timestamp = System.nanoTime()
        val measurement = GyroscopeSensorMeasurement(wx, wy, wz, null, null, null, timestamp)
        assertFalse(processor.process(measurement))

        // check
        val previousTimestamp2: Long? = getPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "previousTimestamp"
        )
        requireNotNull(previousTimestamp2)
        assertEquals(timestamp, previousTimestamp2)

        assertEquals(Quaternion(), processor.attitude)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)

        verify { listener wasNot Called }
    }

    @Test
    fun constructor_setsDefaultStepType() {
        assertEquals(
            RelativeGyroscopeAttitudeProcessor.StepType.RUNGE_KUTTA,
            RelativeGyroscopeAttitudeProcessor().stepType
        )
        assertEquals(
            RelativeGyroscopeAttitudeProcessor.StepType.EULER,
            RelativeGyroscopeAttitudeProcessor(
                stepType = RelativeGyroscopeAttitudeProcessor.StepType.EULER
            ).stepType
        )
    }

    @Test
    fun stepType_setsExpectedValue() {
        val processor = RelativeGyroscopeAttitudeProcessor()

        processor.stepType = RelativeGyroscopeAttitudeProcessor.StepType.EULER

        assertEquals(RelativeGyroscopeAttitudeProcessor.StepType.EULER, processor.stepType)
    }

    @Test
    fun process_whenNotFirstMeasurement_notifiesAndIntegratesExpectedAttitude() {
        for (stepType in RelativeGyroscopeAttitudeProcessor.StepType.values()) {
            val localListener =
                mockk<BaseRelativeGyroscopeAttitudeProcessor.OnProcessedListener>(
                    relaxUnitFun = true
                )
            val processor = RelativeGyroscopeAttitudeProcessor(localListener, stepType)

            val wx = 0.3
            val wy = -0.2
            val wz = 0.5
            val timestamp = System.nanoTime()

            // first sample only stores timestamp and angular speed
            assertFalse(processor.process(enuMeasurement(wx, wy, wz, timestamp)))
            assertTrue(
                processor.process(
                    enuMeasurement(wx, wy, wz, timestamp + INTERVAL_NANOS, SensorAccuracy.HIGH)
                )
            )

            // constant angular speed along a fixed axis is a single body rotation
            val expected = rotation(wx, wy, wz, INTERVAL_SECONDS)
            assertQuaternionEquals(expected, processor.attitude)
            assertEquals(INTERVAL_SECONDS, processor.timeIntervalSeconds, 1e-12)

            verify(exactly = 1) {
                localListener.onProcessed(processor, processor.attitude, SensorAccuracy.HIGH)
            }
        }
    }

    @Test
    fun process_whenMultiAxisRotations_composesIncrementOnTheRight() {
        for (stepType in RelativeGyroscopeAttitudeProcessor.StepType.values()) {
            val processor = RelativeGyroscopeAttitudeProcessor(stepType = stepType)
            val timestamp = System.nanoTime()

            // rotate about x for a while and then about y: q = qx ⊗ qy (not qy ⊗ qx)
            val rate = 1.0
            val steps = 100
            var t = timestamp
            processor.process(enuMeasurement(rate, 0.0, 0.0, t))
            repeat(steps) {
                t += INTERVAL_NANOS
                processor.process(enuMeasurement(rate, 0.0, 0.0, t))
            }
            // previous rate of the first y step is still x, which makes Runge-Kutta use a mix
            // of both: use zero rate sample to settle it
            t += INTERVAL_NANOS
            processor.process(enuMeasurement(0.0, 0.0, 0.0, t))
            val afterX = Quaternion(processor.attitude)
            t += INTERVAL_NANOS
            processor.process(enuMeasurement(0.0, 0.0, 0.0, t))
            repeat(steps) {
                t += INTERVAL_NANOS
                processor.process(enuMeasurement(0.0, rate, 0.0, t))
            }

            val qy = rotation(0.0, rate, 0.0, steps * INTERVAL_SECONDS)
            val expected = Quaternion()
            Quaternion.product(afterX, qy, expected)
            // the settling step of Runge-Kutta/Euler adds a small error, hence the tolerance
            assertQuaternionEquals(expected, processor.attitude, 2e-2)

            val wrongOrder = Quaternion()
            Quaternion.product(qy, afterX, wrongOrder)
            assertTrue(
                quaternionDistance(wrongOrder, processor.attitude) >
                        quaternionDistance(expected, processor.attitude)
            )
        }
    }

    @Test
    fun process_whenRungeKuttaFirstStep_usesCurrentRateAsPreviousRate() {
        val processor = RelativeGyroscopeAttitudeProcessor(
            stepType = RelativeGyroscopeAttitudeProcessor.StepType.RUNGE_KUTTA
        )
        val timestamp = System.nanoTime()

        // constant rate from the very first sample: a zero previous rate would halve the rotation
        processor.process(enuMeasurement(1.0, 0.0, 0.0, timestamp))
        processor.process(enuMeasurement(1.0, 0.0, 0.0, timestamp + INTERVAL_NANOS))

        assertQuaternionEquals(rotation(1.0, 0.0, 0.0, INTERVAL_SECONDS), processor.attitude)
    }

    @Test
    fun process_whenBias_subtractsBias() {
        val processor = RelativeGyroscopeAttitudeProcessor()
        val timestamp = System.nanoTime()

        // ENU measurement (y, x, -z) with bias (by, bx, -bz)
        val wx = 0.5
        val bx = 0.2
        processor.process(
            GyroscopeSensorMeasurement(
                0.0f, wx.toFloat(), 0.0f, 0.0f, bx.toFloat(), 0.0f, timestamp
            )
        )
        processor.process(
            GyroscopeSensorMeasurement(
                0.0f, wx.toFloat(), 0.0f, 0.0f, bx.toFloat(), 0.0f, timestamp + INTERVAL_NANOS
            )
        )

        assertQuaternionEquals(
            rotation(wx - bx, 0.0, 0.0, INTERVAL_SECONDS),
            processor.attitude,
            1e-6
        )
    }

    @Test
    fun process_whenProvidedTimestamp_usesProvidedTimestamp() {
        val processor = RelativeGyroscopeAttitudeProcessor(listener)
        val timestamp = System.nanoTime()

        val measurement = enuMeasurement(0.0, 1.0, 0.0, 1L)
        assertFalse(processor.process(measurement, timestamp))
        assertTrue(processor.process(measurement, timestamp + INTERVAL_NANOS))

        assertEquals(INTERVAL_SECONDS, processor.timeIntervalSeconds, 1e-12)
        assertQuaternionEquals(rotation(0.0, 1.0, 0.0, INTERVAL_SECONDS), processor.attitude)
    }

    @Test
    fun reset_clearsPreviousAngularSpeed() {
        val processor = RelativeGyroscopeAttitudeProcessor()
        val timestamp = System.nanoTime()

        processor.process(enuMeasurement(2.0, 0.0, 0.0, timestamp))
        processor.process(enuMeasurement(2.0, 0.0, 0.0, timestamp + INTERVAL_NANOS))
        processor.reset()

        assertEquals(Quaternion(), processor.attitude)
        for (name in listOf("previousWx", "previousWy", "previousWz")) {
            val value: Double? = processor.getPrivateProperty(name)
            requireNotNull(value)
            assertEquals(0.0, value, 0.0)
        }

        // after reset first sample does not produce an attitude again
        assertFalse(processor.process(enuMeasurement(2.0, 0.0, 0.0, timestamp + 2 * INTERVAL_NANOS)))
    }

    private fun enuMeasurement(
        wx: Double,
        wy: Double,
        wz: Double,
        timestamp: Long,
        accuracy: SensorAccuracy? = null
    ) = GyroscopeSensorMeasurement(
        wy.toFloat(), wx.toFloat(), -wz.toFloat(), null, null, null, timestamp, accuracy
    )

    private fun rotation(wx: Double, wy: Double, wz: Double, dt: Double): Quaternion {
        val norm = Math.sqrt(wx * wx + wy * wy + wz * wz)
        val half = norm * dt / 2.0
        val s = Math.sin(half) / norm
        return Quaternion(Math.cos(half), wx * s, wy * s, wz * s)
    }

    private fun quaternionDistance(expected: Quaternion, actual: Quaternion): Double {
        val dot = expected.a * actual.a + expected.b * actual.b + expected.c * actual.c +
                expected.d * actual.d
        return 1.0 - Math.abs(dot)
    }

    private fun assertQuaternionEquals(
        expected: Quaternion,
        actual: Quaternion,
        tolerance: Double = 1e-5
    ) {
        assertTrue(
            "expected $expected but was $actual",
            quaternionDistance(expected, actual) < tolerance
        )
    }

    @Test
    fun reset_restoresInitialState() {
        val processor = RelativeGyroscopeAttitudeProcessor()

        val previousTimestamp1 = System.nanoTime()
        setPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "previousTimestamp",
            previousTimestamp1
        )
        setPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "timeIntervalSeconds",
            INTERVAL_SECONDS
        )

        val randomizer = UniformRandomizer()
        val roll1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
        val pitch1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
        val yaw1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
        processor.attitude.fromQuaternion(Quaternion(roll1, pitch1, yaw1))

        val roll2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
        val pitch2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
        val yaw2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES))
        val internalAttitude: Quaternion? = getPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "internalAttitude"
        )
        requireNotNull(internalAttitude)
        internalAttitude.fromQuaternion(Quaternion(roll2, pitch2, yaw2))

        processor.reset()

        // check
        val previousTimestamp: Long? = getPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "previousTimestamp"
        )
        requireNotNull(previousTimestamp)
        assertEquals(-1L, previousTimestamp)

        val timeIntervalSeconds: Double? = getPrivateProperty(
            BaseRelativeGyroscopeAttitudeProcessor::class,
            processor,
            "timeIntervalSeconds"
        )
        requireNotNull(timeIntervalSeconds)
        assertEquals(0.0, timeIntervalSeconds, 0.0)

        assertEquals(Quaternion(), processor.attitude)
        assertEquals(Quaternion(), internalAttitude)
    }

    private companion object {
        const val INTERVAL_NANOS = 10_000_000 // 0,01 seconds

        const val INTERVAL_SECONDS = 0.01

        const val MIN_ANGLE_DEGREES = -45.0
        const val MAX_ANGLE_DEGREES = 45.0

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}