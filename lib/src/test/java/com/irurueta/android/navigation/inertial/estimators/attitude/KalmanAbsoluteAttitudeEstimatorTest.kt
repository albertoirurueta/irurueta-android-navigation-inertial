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
import android.location.Location
import android.os.SystemClock
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.mockkStatic
import io.mockk.spyk
import io.mockk.verify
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

class KalmanAbsoluteAttitudeEstimatorTest {
    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @MockK(relaxed = true)
    private lateinit var location: Location

    @Test
    fun constructor_whenRequiredProperties_setsDefaultValues() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        assertSame(context, estimator.context)
        assertNull(estimator.location)
        assertEquals(SensorDelay.GAME, estimator.sensorDelay)
        assertTrue(estimator.useMagnetometer)
        assertEquals(SensorType.ABSOLUTE_ATTITUDE, estimator.attitudeSensorType)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            estimator.accelerometerSensorType
        )
        assertEquals(GyroscopeSensorType.GYROSCOPE_UNCALIBRATED, estimator.gyroscopeSensorType)
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
            estimator.magnetometerSensorType
        )
        assertFalse(estimator.estimateCoordinateTransformation)
        assertTrue(estimator.estimateEulerAngles)
        assertTrue(estimator.estimateCovariances)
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
        assertNull(estimator.attitudeAvailableListener)
        assertNull(estimator.accuracyChangedListener)
        assertFalse(estimator.running)

        val processor = estimator.processor()
        assertTrue(processor.useMagnetometer)
        assertTrue(processor.computeEulerAngles)
        assertTrue(processor.computeCovariances)
        assertTrue(processor.computeEulerAnglesCovariance)
        assertFalse(processor.computeExternalAcceleration)
        assertNotNull(estimator.absoluteCollector())
        assertNull(estimator.relativeCollector())
    }

    @Test
    fun constructor_whenAllProperties_forwardsEverythingToProcessorAndCollector() {
        val attitudeListener = KalmanAbsoluteAttitudeEstimator.OnAttitudeAvailableListener { _, _, _, _, _, _, _, _, _, _, _ -> }
        val accuracyListener = KalmanAbsoluteAttitudeEstimator.OnAccuracyChangedListener { _, _, _ -> }
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            location,
            SensorDelay.NORMAL,
            useMagnetometer = true,
            AccelerometerSensorType.ACCELEROMETER,
            GyroscopeSensorType.GYROSCOPE,
            MagnetometerSensorType.MAGNETOMETER,
            estimateCoordinateTransformation = true,
            estimateEulerAngles = false,
            estimateCovariances = false,
            gyroscopeNoisePsd = 1e-6,
            accelerometerNoiseStandardDeviation = 0.5,
            magnetometerNoiseStandardDeviation = 1e-5,
            attitudeAvailableListener = attitudeListener,
            accuracyChangedListener = accuracyListener
        )

        assertSame(location, estimator.location)
        assertEquals(SensorDelay.NORMAL, estimator.sensorDelay)
        assertEquals(AccelerometerSensorType.ACCELEROMETER, estimator.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, estimator.gyroscopeSensorType)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, estimator.magnetometerSensorType)
        assertTrue(estimator.estimateCoordinateTransformation)
        assertFalse(estimator.estimateEulerAngles)
        assertFalse(estimator.estimateCovariances)
        assertSame(attitudeListener, estimator.attitudeAvailableListener)
        assertSame(accuracyListener, estimator.accuracyChangedListener)

        val processor = estimator.processor()
        assertSame(location, processor.location)
        assertFalse(processor.computeEulerAngles)
        assertFalse(processor.computeCovariances)
        assertFalse(processor.computeEulerAnglesCovariance)
        assertEquals(1e-6, processor.gyroscopeNoisePsd, 0.0)
        assertEquals(0.5, processor.accelerometerNoiseStandardDeviation, 0.0)
        assertEquals(1e-5, processor.magnetometerNoiseStandardDeviation, 0.0)

        val collector = requireNotNull(estimator.absoluteCollector())
        assertEquals(AccelerometerSensorType.ACCELEROMETER, collector.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, collector.gyroscopeSensorType)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, collector.magnetometerSensorType)
        assertEquals(SensorDelay.NORMAL, collector.accelerometerSensorDelay)
        assertEquals(SensorDelay.NORMAL, collector.gyroscopeSensorDelay)
        assertEquals(SensorDelay.NORMAL, collector.magnetometerSensorDelay)
    }

    @Test
    fun constructor_whenMagnetometerNotUsed_onlyBuildsAccelerometerAndGyroscopeCollector() {
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            useMagnetometer = false,
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER,
            gyroscopeSensorType = GyroscopeSensorType.GYROSCOPE,
            sensorDelay = SensorDelay.UI
        )

        assertFalse(estimator.useMagnetometer)
        assertEquals(SensorType.RELATIVE_ATTITUDE, estimator.attitudeSensorType)
        assertFalse(estimator.processor().useMagnetometer)
        assertNull(estimator.absoluteCollector())
        val collector = requireNotNull(estimator.relativeCollector())
        assertEquals(AccelerometerSensorType.ACCELEROMETER, collector.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, collector.gyroscopeSensorType)
        assertEquals(SensorDelay.UI, collector.accelerometerSensorDelay)
        assertEquals(SensorDelay.UI, collector.gyroscopeSensorDelay)
    }

    @Test
    fun location_whenSet_forwardsToProcessor() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        estimator.location = location

        assertSame(location, estimator.location)
        assertSame(location, estimator.processor().location)

        estimator.location = null

        assertNull(estimator.location)
        assertNull(estimator.processor().location)
    }

    @Test
    fun start_whenRunning_throwsIllegalStateException() {
        for (useMagnetometer in listOf(true, false)) {
            val estimator = KalmanAbsoluteAttitudeEstimator(context, useMagnetometer = useMagnetometer)
            spyCollectors(estimator, true)
            assertTrue(estimator.start(System.nanoTime()))

            assertThrows(IllegalStateException::class.java) { estimator.start(System.nanoTime()) }
        }
    }

    @Test
    fun start_whenDefaultTimestamp_usesElapsedRealtime() {
        mockkStatic(SystemClock::class) {
            val timestamp = System.nanoTime()
            every { SystemClock.elapsedRealtimeNanos() }.returns(timestamp)

            val estimator = KalmanAbsoluteAttitudeEstimator(context)
            val spies = spyCollectors(estimator, true)

            assertTrue(estimator.start())

            verify(exactly = 1) { spies.first.start(timestamp) }
        }
    }

    @Test
    fun start_startsOnlyCollectorMatchingUseMagnetometerAndResetsProcessor() {
        for (useMagnetometer in listOf(true, false)) {
            for (succeeds in listOf(true, false)) {
                val estimator =
                    KalmanAbsoluteAttitudeEstimator(context, useMagnetometer = useMagnetometer)
                val processorSpy = spyk(estimator.processor())
                estimator.setPrivateProperty("processor", processorSpy)
                val spies = spyCollectors(estimator, succeeds)

                val timestamp = System.nanoTime()
                assertEquals(succeeds, estimator.start(timestamp))
                assertEquals(succeeds, estimator.running)

                verify(exactly = 1) { processorSpy.reset() }
                if (useMagnetometer) {
                    verify(exactly = 1) { spies.first.start(timestamp) }
                    verify(exactly = 0) { spies.second.start(any()) }
                } else {
                    verify(exactly = 0) { spies.first.start(any()) }
                    verify(exactly = 1) { spies.second.start(timestamp) }
                }
            }
        }
    }

    @Test
    fun stop_stopsCollectorsAndClearsRunning() {
        for (useMagnetometer in listOf(true, false)) {
            val estimator =
                KalmanAbsoluteAttitudeEstimator(context, useMagnetometer = useMagnetometer)
            val spies = spyCollectors(estimator, true)
            assertTrue(estimator.start(System.nanoTime()))

            estimator.stop()

            assertFalse(estimator.running)
            val used = if (useMagnetometer) spies.first else spies.second
            verify(exactly = 1) { used.stop() }
        }
    }

    @Test
    fun accuracyChanged_whenNoListener_makesNoAction() {
        for (useMagnetometer in listOf(true, false)) {
            val estimator = KalmanAbsoluteAttitudeEstimator(context, useMagnetometer = useMagnetometer)

            estimator.notifyAccuracy(SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW)
        }
    }

    @Test
    fun accuracyChanged_whenListener_notifiesSensorTypeAndAccuracy() {
        for (useMagnetometer in listOf(true, false)) {
            val received = ArrayList<Pair<SensorType, SensorAccuracy?>>()
            var source: KalmanAbsoluteAttitudeEstimator? = null
            val estimator = KalmanAbsoluteAttitudeEstimator(
                context,
                useMagnetometer = useMagnetometer,
                accuracyChangedListener = { e, type, accuracy ->
                    source = e
                    received.add(Pair(type, accuracy))
                }
            )

            estimator.notifyAccuracy(SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW)
            estimator.notifyAccuracy(SensorType.ACCELEROMETER_UNCALIBRATED, SensorAccuracy.HIGH)

            assertSame(estimator, source)
            assertEquals(
                listOf(
                    Pair(SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW),
                    Pair(SensorType.ACCELEROMETER_UNCALIBRATED, SensorAccuracy.HIGH)
                ),
                received
            )
        }
    }

    @Test
    fun measurement_whenAbsolute_notifiesAttitudeCovariancesAndBiases() {
        val payloads = ArrayList<Payload>()
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            location = null,
            estimateCoordinateTransformation = true,
            attitudeAvailableListener = { e, attitude, timestamp, roll, pitch, yaw, c, qCov, eCov, bg, ba ->
                payloads.add(
                    Payload(
                        e, Quaternion(attitude), timestamp, roll, pitch, yaw, c, qCov?.let { Matrix(it) },
                        eCov?.let { Matrix(it) }, Matrix(bg), Matrix(ba)
                    )
                )
            }
        )

        val frames = flatFrames(20)
        feedAbsolute(estimator, frames)

        assertEquals(frames.size, payloads.size)
        val last = payloads.last()
        assertSame(estimator, last.estimator)
        assertEquals(frames.last().timestampNs, last.timestamp)
        assertEquals(1.0, last.attitude.a * last.attitude.a + last.attitude.b * last.attitude.b +
                last.attitude.c * last.attitude.c + last.attitude.d * last.attitude.d, 1e-9)
        assertNotNull(last.roll)
        assertNotNull(last.pitch)
        assertNotNull(last.yaw)
        // device lying flat: no roll nor pitch
        assertEquals(0.0, last.roll ?: Double.NaN, 1e-3)
        assertEquals(0.0, last.pitch ?: Double.NaN, 1e-3)
        assertNotNull(last.coordinateTransformation)
        val quaternionCovariance = requireNotNull(last.quaternionCovariance)
        assertEquals(Quaternion.N_PARAMS, quaternionCovariance.rows)
        assertEquals(Quaternion.N_PARAMS, quaternionCovariance.columns)
        assertNotNull(last.eulerAnglesCovariance)
        // covariance is published (not null placeholder) and not all zero
        assertTrue(quaternionCovariance.getElementAt(0, 0) != 0.0 ||
                quaternionCovariance.getElementAt(1, 1) != 0.0)
        assertEquals(3, last.gyroscopeBias.rows)
        assertEquals(1, last.gyroscopeBias.columns)
        assertEquals(3, last.accelerometerBias.rows)
        assertEquals(1, last.accelerometerBias.columns)
    }

    @Test
    fun measurement_whenAbsolute_publishesProcessorBiases() {
        var gyroscopeBias: Matrix? = null
        var accelerometerBias: Matrix? = null
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            attitudeAvailableListener = { _, _, _, _, _, _, _, _, _, bg, ba ->
                gyroscopeBias = Matrix(bg)
                accelerometerBias = Matrix(ba)
            }
        )

        feedAbsolute(estimator, flatFrames(50, gyroscope = doubleArrayOf(0.0, 0.0, 0.0)))

        val processor = estimator.processor()
        assertEquals(processor.bg, requireNotNull(gyroscopeBias))
        assertEquals(processor.ba, requireNotNull(accelerometerBias))
    }

    @Test
    fun measurement_whenOptionalOutputsDisabled_notifiesNulls() {
        var notified = 0
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            estimateCoordinateTransformation = false,
            estimateEulerAngles = false,
            estimateCovariances = false,
            attitudeAvailableListener = { _, _, _, roll, pitch, yaw, c, qCov, eCov, _, _ ->
                notified++
                assertNull(roll)
                assertNull(pitch)
                assertNull(yaw)
                assertNull(c)
                assertNull(qCov)
                assertNull(eCov)
            }
        )

        feedAbsolute(estimator, flatFrames(5))

        assertEquals(5, notified)
    }

    @Test
    fun measurement_whenEulerAnglesWithoutCovariances_notifiesAnglesOnly() {
        var notified = 0
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            estimateEulerAngles = true,
            estimateCovariances = false,
            attitudeAvailableListener = { _, _, _, roll, _, _, _, qCov, eCov, _, _ ->
                notified++
                assertNotNull(roll)
                assertNull(qCov)
                assertNull(eCov)
            }
        )

        feedAbsolute(estimator, flatFrames(5))

        assertEquals(5, notified)
    }

    @Test
    fun measurement_whenNoListener_doesNotFail() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        feedAbsolute(estimator, flatFrames(5))
    }

    @Test
    fun measurement_whenRelative_usesAccelerometerAndGyroscopeOnly() {
        val payloads = ArrayList<Pair<Long, Quaternion>>()
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            useMagnetometer = false,
            attitudeAvailableListener = { _, attitude, timestamp, _, _, _, _, _, _, _, _ ->
                payloads.add(Pair(timestamp, Quaternion(attitude)))
            }
        )

        val frames = flatFrames(10)
        val collector = requireNotNull(estimator.relativeCollector())
        for (frame in frames) {
            requireNotNull(collector.measurementListener)
                .onMeasurement(collector, frame.toAccelerometerGyroscope())
        }

        assertEquals(frames.size, payloads.size)
        assertEquals(frames.last().timestampNs, payloads.last().first)
        // heading is zero at start and the device is flat
        val processor = estimator.processor()
        assertEquals(processor.bodyAttitude.a, payloads.last().second.a, 1e-12)
        assertEquals(1.0, payloads.last().second.a, 1e-6)
    }

    @Test
    fun measurement_whenNotProcessed_doesNotNotify() {
        var notified = 0
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            attitudeAvailableListener = { _, _, _, _, _, _, _, _, _, _, _ -> notified++ }
        )
        val collector = requireNotNull(estimator.absoluteCollector())
        // non finite accelerometer reading cannot initialize the filter
        val frame = SensorFrame(
            0L,
            doubleArrayOf(Double.NaN, 0.0, G),
            doubleArrayOf(0.0, 0.0, 0.0),
            doubleArrayOf(0.0, 25.0, -40.0)
        )

        requireNotNull(collector.measurementListener)
            .onMeasurement(collector, frame.toAccelerometerGyroscopeMagnetometer())

        assertEquals(0, notified)
    }

    @Test
    fun notifiedAttitude_isCopyOfProcessorAttitude() {
        var notified: Quaternion? = null
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            attitudeAvailableListener = { _, attitude, _, _, _, _, _, _, _, _, _ ->
                notified = attitude
            }
        )

        feedAbsolute(estimator, flatFrames(3))

        val attitude = requireNotNull(notified)
        assertTrue(attitude !== estimator.processor().bodyAttitude)
        assertEquals(estimator.processor().bodyAttitude.a, attitude.a, 0.0)
        assertEquals(estimator.processor().bodyAttitude.b, attitude.b, 0.0)
        assertEquals(estimator.processor().bodyAttitude.c, attitude.c, 0.0)
        assertEquals(estimator.processor().bodyAttitude.d, attitude.d, 0.0)
    }

    @Test
    fun errorMarginConfidence_whenDefault_is95Percent() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        assertEquals(ConfidenceFactor.DEFAULT_CONFIDENCE, estimator.errorMarginConfidence, 0.0)
        assertEquals(1.959964, estimator.errorMarginFactor, 1e-5)
    }

    @Test
    fun errorMarginConfidence_whenValid_recomputesFactor() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        estimator.errorMarginConfidence = 0.6827
        assertEquals(0.6827, estimator.errorMarginConfidence, 0.0)
        assertEquals(ConfidenceFactor.perAxis(0.6827), estimator.errorMarginFactor, 0.0)
        assertEquals(1.0, estimator.errorMarginFactor, 1e-3)
    }

    @Test
    fun errorMarginConfidence_whenInvalid_throwsAndKeepsValue() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        assertThrows(IllegalArgumentException::class.java) { estimator.errorMarginConfidence = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { estimator.errorMarginConfidence = 1.0 }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.errorMarginConfidence = Double.NaN
        }

        assertEquals(ConfidenceFactor.DEFAULT_CONFIDENCE, estimator.errorMarginConfidence, 0.0)
        assertEquals(1.959964, estimator.errorMarginFactor, 1e-5)
    }

    @Test
    fun getters_whenCovariancesDisabled_returnFalse() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context, estimateCovariances = false)
        feedAbsolute(estimator, flatFrames(20))

        val covariance = AttitudeCovariance()
        val margins = DoubleArray(3) { -1.0 }
        assertFalse(estimator.getAttitudeCovariance(covariance))
        assertFalse(estimator.getEulerAnglesErrorMargins(margins))
        assertFalse(estimator.getRotationVectorErrorMargins(margins))
        assertEquals(-1.0, margins[0], 0.0)
    }

    @Test
    fun getters_whenNoAttitudeYet_returnFalse() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        val covariance = AttitudeCovariance()
        val margins = DoubleArray(3)
        assertFalse(estimator.getAttitudeCovariance(covariance))
        assertFalse(estimator.getEulerAnglesErrorMargins(margins))
        assertFalse(estimator.getRotationVectorErrorMargins(margins))
    }

    @Test
    fun getMargins_whenResultTooSmall_throwsIllegalArgumentException() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)

        assertThrows(IllegalArgumentException::class.java) {
            estimator.getEulerAnglesErrorMargins(DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.getRotationVectorErrorMargins(DoubleArray(2))
        }
    }

    @Test
    fun getAttitudeCovariance_whenAttitudeAvailable_matchesEventAttitude() {
        var eventAttitude: Quaternion? = null
        val estimator = KalmanAbsoluteAttitudeEstimator(
            context,
            attitudeAvailableListener = { _, attitude, _, _, _, _, _, _, _, _, _ ->
                eventAttitude = Quaternion(attitude)
            }
        )
        feedAbsolute(estimator, flatFrames(20))

        val covariance = AttitudeCovariance()
        assertTrue(estimator.getAttitudeCovariance(covariance))

        val expected = requireNotNull(eventAttitude)
        assertEquals(AttitudeErrorFrame.BODY, covariance.frame)
        assertEquals(expected.a, covariance.attitude.a, 0.0)
        assertEquals(expected.b, covariance.attitude.b, 0.0)
        assertEquals(expected.c, covariance.attitude.c, 0.0)
        assertEquals(expected.d, covariance.attitude.d, 0.0)
        var trace = 0.0
        for (i in 0 until 3) {
            trace += covariance.covariance[i * 3 + i]
        }
        assertTrue(trace > 0.0)
        // 4 times the attitude block of the filter covariance
        val kalman = estimator.processor().kalmanErrorCovariance
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(
                    4.0 * kalman.getElementAt(i, j),
                    covariance.covariance[i * 3 + j],
                    1e-18
                )
            }
        }
    }

    @Test
    fun getErrorMargins_whenAttitudeAvailable_areFactorTimesStandardDeviation() {
        val estimator = KalmanAbsoluteAttitudeEstimator(context)
        feedAbsolute(estimator, flatFrames(20))

        val covariance = AttitudeCovariance()
        assertTrue(estimator.getAttitudeCovariance(covariance))
        val expectedEuler = DoubleArray(3)
        val expectedRotationVector = DoubleArray(3)

        val euler = DoubleArray(3)
        val rotationVector = DoubleArray(3)
        assertTrue(estimator.getEulerAnglesErrorMargins(euler))
        assertTrue(estimator.getRotationVectorErrorMargins(rotationVector))
        val k = estimator.errorMarginFactor
        covariance.getEulerAnglesMargins(1.0, expectedEuler)
        covariance.getRotationVectorMargins(1.0, expectedRotationVector)
        for (i in 0 until 3) {
            assertEquals(k * expectedEuler[i], euler[i], 1e-12)
            assertEquals(k * expectedRotationVector[i], rotationVector[i], 1e-12)
            assertTrue(euler[i] > 0.0)
        }

        // margins scale with the confidence
        estimator.errorMarginConfidence = 0.5
        val narrower = DoubleArray(3)
        assertTrue(estimator.getEulerAnglesErrorMargins(narrower))
        for (i in 0 until 3) {
            assertEquals(estimator.errorMarginFactor * expectedEuler[i], narrower[i], 1e-12)
            assertTrue(narrower[i] < euler[i])
        }
    }

    private fun KalmanAbsoluteAttitudeEstimator.processor(): KalmanAbsoluteAttitudeProcessor =
        requireNotNull(getPrivateProperty("processor"))

    private fun KalmanAbsoluteAttitudeEstimator.absoluteCollector():
            AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
        getPrivateProperty("absoluteCollector")

    private fun KalmanAbsoluteAttitudeEstimator.relativeCollector():
            AccelerometerAndGyroscopeSyncedSensorCollector? =
        getPrivateProperty("relativeCollector")

    private fun KalmanAbsoluteAttitudeEstimator.notifyAccuracy(
        type: SensorType,
        accuracy: SensorAccuracy
    ) {
        val collector = absoluteCollector()
        if (collector != null) {
            requireNotNull(collector.accuracyChangedListener)
                .onAccuracyChanged(collector, type, accuracy)
        } else {
            val relative = requireNotNull(relativeCollector())
            requireNotNull(relative.accuracyChangedListener)
                .onAccuracyChanged(relative, type, accuracy)
        }
    }

    /**
     * Replaces the collectors in use by spies whose start returns [startResult].
     * Returns the pair (absolute collector spy, relative collector spy); only the one matching the
     * estimator configuration is a real spy, the other one is a spy of a standalone collector so
     * that it can be verified not to be used.
     */
    private fun spyCollectors(
        estimator: KalmanAbsoluteAttitudeEstimator,
        startResult: Boolean
    ): Pair<com.irurueta.android.navigation.inertial.collectors.SyncedSensorCollector<*, *>,
            com.irurueta.android.navigation.inertial.collectors.SyncedSensorCollector<*, *>> {
        val absolute = estimator.absoluteCollector()?.let { spyk(it) }
            ?: spyk(AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector(context))
        val relative = estimator.relativeCollector()?.let { spyk(it) }
            ?: spyk(AccelerometerAndGyroscopeSyncedSensorCollector(context))
        every { absolute.start(any()) }.returns(startResult)
        every { relative.start(any()) }.returns(startResult)
        every { absolute.stop() }.returns(Unit)
        every { relative.stop() }.returns(Unit)
        if (estimator.absoluteCollector() != null) {
            estimator.setPrivateProperty("absoluteCollector", absolute)
        }
        if (estimator.relativeCollector() != null) {
            estimator.setPrivateProperty("relativeCollector", relative)
        }
        return Pair(absolute, relative)
    }

    private fun feedAbsolute(estimator: KalmanAbsoluteAttitudeEstimator, frames: List<SensorFrame>) {
        val collector = requireNotNull(estimator.absoluteCollector())
        for (frame in frames) {
            requireNotNull(collector.measurementListener)
                .onMeasurement(collector, frame.toAccelerometerGyroscopeMagnetometer())
        }
    }

    private fun flatFrames(
        count: Int,
        gyroscope: DoubleArray = doubleArrayOf(0.0, 0.0, 0.0)
    ) = (0 until count).map {
        SensorFrame(
            it * DT_NS,
            doubleArrayOf(0.0, 0.0, G),
            gyroscope,
            doubleArrayOf(0.0, 25.0, -40.0)
        )
    }

    private class Payload(
        val estimator: KalmanAbsoluteAttitudeEstimator,
        val attitude: Quaternion,
        val timestamp: Long,
        val roll: Double?,
        val pitch: Double?,
        val yaw: Double?,
        val coordinateTransformation: CoordinateTransformation?,
        val quaternionCovariance: Matrix?,
        val eulerAnglesCovariance: Matrix?,
        val gyroscopeBias: Matrix,
        val accelerometerBias: Matrix
    )

    private companion object {
        const val G = 9.80665
        const val DT_NS = 20_000_000L

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
