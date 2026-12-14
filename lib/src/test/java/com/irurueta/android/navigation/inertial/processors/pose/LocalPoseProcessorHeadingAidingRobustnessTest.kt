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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import java.util.Random
import kotlin.math.abs

/**
 * Tests of the heading aiding of [LocalPoseProcessor] together with other parts of the filter:
 * the recovery from a filter fault and the distance between marks.
 */
class LocalPoseProcessorHeadingAidingRobustnessTest {

    @Test
    fun filterFault_whileAligned_keepsTheUncertaintyOfTheAlignment() {
        // a covariance of exactly zero and a zero-velocity noise whose square underflows: the
        // innovation covariance of every zero update is singular and the filter is reset
        val filterSettings = PoseFilterSettings(
            gyroscopeNoisePsd = 0.0,
            accelerometerNoisePsd = 0.0,
            accelerometerBiasPsd = 0.0,
            gyroscopeBiasPsd = 0.0,
            initialAttitudeStandardDeviation = 0.0,
            initialVelocityStandardDeviation = 0.0,
            initialPositionStandardDeviation = 0.0,
            initialAccelerometerBiasStandardDeviation = 0.0,
            initialGyroscopeBiasStandardDeviation = 0.0,
            minZeroVelocityNoiseStandardDeviation = 1e-170,
            maxZeroVelocityNoiseStandardDeviation = 1e-170
        )
        val settings = HeadingAidingSettings(alignmentKnown = true)
        val processor = LocalPoseProcessor(
            filterSettings = filterSettings,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = settings
        )
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val deviations = DoubleArray(3)

        for (index in 0 until REST_SAMPLES) {
            processor.process(attitude, accelerometer(0.0f, 0.0f), gyroscope(), timestamp(index))
        }

        assertTrue(processor.isStationary)
        assertTrue(processor.filterFaultCount > 0)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        // the covariance started again, but it still holds the uncertainty of the alignment
        // (without it both would be the initial values, which are zero here)
        assertEquals(
            settings.knownYawStandardDeviationRad, processor.mapYawStandardDeviation, 1e-9
        )
        assertTrue(processor.getPositionStandardDeviations(deviations))
        assertEquals(settings.knownPositionStandardDeviationMeters, deviations[0], 1e-9)
        assertEquals(settings.knownPositionStandardDeviationMeters, deviations[1], 1e-9)
    }

    @Test
    fun lateOlderFix_doesNotBringTheTimeoutOfTheAidingForward() {
        val processor = knownAlignmentProcessor(0.0)
        // a fix of t = 3 s, then a fix of t = 1.5 s that arrives after it
        val schedule = mapOf(seconds(3.1) to 3.0, seconds(3.2) to 1.5)

        walk(processor, schedule, until = seconds(4.8))

        // 1.8 s after the newest fix: the older one did not move the timeout back to 1.5 s
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)

        walk(processor, emptyMap(), from = seconds(4.8), until = seconds(5.2))

        assertEquals(HeadingAidingState.LOST, processor.headingAidingState)
    }

    @Test
    fun fixesAppliedByTheUpdaterOfTheCaller_keepTheAidingAlive() {
        val processor = knownAlignmentProcessor(0.0)
        var calls = 0
        processor.externalMeasurementUpdater = ExternalMeasurementUpdater { _, _, _, _ ->
            calls++
            true
        }
        val schedule = (1..5).associate { seconds(it + 0.1) to it.toDouble() }

        walk(processor, schedule, until = seconds(5.5))

        // the built-in updater saw none of them, and the last one is 0.5 s old
        assertEquals(schedule.size, calls)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)

        walk(processor, emptyMap(), from = seconds(5.5), until = seconds(7.5))

        assertEquals(HeadingAidingState.LOST, processor.headingAidingState)
    }

    @Test
    fun fixWhoseCovarianceIsNotValidOnceRotated_isNotAppliedAndDoesNotThrow() {
        // accepted as a fix (its determinant is inside the tolerance), but rotated by 45 degrees
        // its diagonal is (1 + rho, 1 - rho), with a negative element
        val rho = 1.0 + 4e-10
        val covariance = covarianceMatrix(1.0, rho, 0.0, rho, 1.0, 0.0, 0.0, 0.0, 1e-4)
        val processor = knownAlignmentProcessor(Math.PI / 4.0)
        val results = ArrayList<Boolean>()
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            results.add(it.updateApplied)
        }
        val fix = PositionFixMeasurement()
        fix.set(timestamp(seconds(1.0)), FIX_SOURCE, 0.0, 0.0, Double.NaN, covariance)
        assertTrue(fix.isValid())

        walk(processor, emptyMap(), until = seconds(1.1))
        assertTrue(processor.enqueue(fix))
        walk(processor, emptyMap(), from = seconds(1.1), until = seconds(1.3))

        assertEquals(listOf(false), results)
        assertEquals(0, processor.filterFaultCount)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
    }

    @Test
    fun distanceBetweenMarks_withFixesAfterTheStartMark_staysWithinItsReportedSigma() {
        val plain = walk(heading = null)
        val aided = walk(heading = HeadingAidingSettings())

        // the inertial solution of this walk is exact
        assertEquals(0.0, plain[ERROR], 1e-9)
        assertEquals(0.0, plain[ALIGNED], 0.0)
        // the fixes move the current position and not the mark: the distance changes, by what
        // its standard deviation says (measured: 8.7 cm against 9.3 cm)
        assertEquals(1.0, aided[ALIGNED], 0.0)
        assertTrue("error ${aided[ERROR]}", abs(aided[ERROR]) > DISTANCE_TOLERANCE)
        assertTrue(
            "error ${aided[ERROR]} sigma ${aided[SIGMA]}",
            abs(aided[ERROR]) <= 3.0 * aided[SIGMA]
        )
    }

    @Ignore(
        "Known limit of the heading aiding (#58): position fixes correct the current position " +
                "and not the position clones of the distance marks, so a distance in progress " +
                "takes the error of the fixes even when the inertial solution is exact (8.7 cm " +
                "in 44.7 m with fixes of 0.5 m, 0.52 m with fixes of 2 m). Sharing the " +
                "uncertainty of the alignment with the clones to first order was tried and " +
                "rejected: 2.8 mm with fixes of 0.05 m, but 0.27 m and 3.4 m with fixes of " +
                "0.5 m and 2 m, outside its reported sigma, because a first-order rotation " +
                "of a long chord lengthens it."
    )
    @Test
    fun distanceBetweenMarks_withExactInertialSensors_isNotMovedByTheFixes() {
        val aided = walk(heading = HeadingAidingSettings())

        assertEquals(0.0, aided[ERROR], DISTANCE_TOLERANCE)
    }

    /**
     * Walks north at a constant speed with ideal sensors and noisy position fixes, with a start
     * mark before the alignment exists.
     *
     * @return error of the horizontal distance from the mark ([ERROR]), its reported standard
     * deviation ([SIGMA]) and whether the processor ended aligned (1) or not (0) ([ALIGNED]).
     */
    private fun walk(heading: HeadingAidingSettings?): DoubleArray {
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = EXACT_INERTIAL,
            distanceSettings = DistanceSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = heading
        )
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val random = Random(FIX_SEED)
        val variance = FIX_SIGMA * FIX_SIGMA
        val covariance = covarianceMatrix(variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, 1e-4)
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, TRUE_YAW)
        val position = DoubleArray(3)
        val fix = PositionFixMeasurement()

        for (index in 0 until WALK_SAMPLES) {
            if (index > MARK_INDEX && index % FIX_PERIOD == 0) {
                val north = SPEED * (index - FIX_LATENCY) * INTERVAL_SECONDS
                processor.mapFrame.localNedToMap(north, 0.0, 0.0, truth, position)
                fix.set(
                    timestamp(index - FIX_LATENCY),
                    FIX_SOURCE,
                    position[0] + FIX_SIGMA * random.nextGaussian(),
                    position[1] + FIX_SIGMA * random.nextGaussian(),
                    Double.NaN,
                    covariance
                )
                assertTrue(processor.enqueue(fix))
            }
            processor.process(attitude, accelerometer(0.0f, 0.0f), timestamp(index))
            if (index == MARK_INDEX) {
                assertTrue(processor.markDistanceStart())
            }
        }

        val estimate = DistanceEstimate()
        assertTrue(processor.getDistance(estimate))
        val expected = SPEED * (WALK_SAMPLES - 1 - MARK_INDEX) * INTERVAL_SECONDS
        return doubleArrayOf(
            estimate.distanceHorizontal - expected,
            estimate.distanceHorizontalStandardDeviation,
            if (processor.headingAidingState == HeadingAidingState.ALIGNED) 1.0 else 0.0
        )
    }

    /**
     * Creates a processor that walks north at [SPEED] with an alignment given as known (the
     * identity but for its yaw) and an aiding timeout of [TIMEOUT_SECONDS].
     *
     * @param yawRad yaw of the alignment, in radians.
     */
    private fun knownAlignmentProcessor(yawRad: Double): LocalPoseProcessor {
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(
                alignmentKnown = true, aidingTimeoutSeconds = TIMEOUT_SECONDS
            )
        )
        processor.mapAlignment = MapAlignment().set(0.0, 0.0, 0.0, yawRad)
        return processor
    }

    /**
     * Feeds the samples `from` (inclusive) to `until` (exclusive) of a walk north at a constant
     * speed with ideal sensors, submitting exact position fixes before the samples of a schedule.
     *
     * @param processor processor that receives the samples and the fixes.
     * @param schedule time of each fix, in seconds, by the index of the sample before which it
     * is submitted.
     * @param from index of the first sample.
     * @param until index after the last sample.
     */
    private fun walk(
        processor: LocalPoseProcessor,
        schedule: Map<Int, Double>,
        from: Int = 0,
        until: Int
    ) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val variance = FIX_SIGMA * FIX_SIGMA
        val covariance = covarianceMatrix(variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, 1e-4)
        val position = DoubleArray(3)
        val fix = PositionFixMeasurement()
        for (index in from until until) {
            val fixSeconds = schedule[index]
            if (fixSeconds != null) {
                processor.mapFrame.localNedToMap(
                    SPEED * fixSeconds, 0.0, 0.0, processor.mapAlignment, position
                )
                fix.set(
                    timestamp(seconds(fixSeconds)),
                    FIX_SOURCE,
                    position[0],
                    position[1],
                    Double.NaN,
                    covariance
                )
                assertTrue(processor.enqueue(fix))
            }
            processor.process(attitude, accelerometer(0.0f, 0.0f), timestamp(index))
        }
    }

    /**
     * Index of the sample at a time of the walk.
     *
     * @param time time since the first sample, in seconds.
     */
    private fun seconds(time: Double) = Math.round(time / INTERVAL_SECONDS).toInt()

    /** Specific force of a level device (NED body axes) with a horizontal acceleration. */
    private fun accelerometer(north: Float, east: Float) = AccelerometerSensorMeasurement(
        ax = north,
        ay = east,
        az = -G.toFloat(),
        sensorType = AccelerometerSensorType.ACCELEROMETER,
        sensorCoordinateSystem = SensorCoordinateSystem.NED
    )

    /** Gyroscope of a device that does not rotate. */
    private fun gyroscope() = GyroscopeSensorMeasurement(
        wx = 0.0f,
        wy = 0.0f,
        wz = 0.0f,
        sensorType = GyroscopeSensorType.GYROSCOPE,
        sensorCoordinateSystem = SensorCoordinateSystem.NED
    )

    /** Timestamp of the sample with the given index, in nanoseconds. */
    private fun timestamp(index: Int) = START + index * INTERVAL

    private companion object {
        /** Timeout of the aiding in the tests of its timeout, in seconds. */
        const val TIMEOUT_SECONDS = 2.0

        /**
         * A filter told that the inertial solution is exact, as it is in these tests: the only
         * uncertainty left is the one of the alignment.
         */
        val EXACT_INERTIAL = PoseFilterSettings(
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

        /** Gravity of the accelerometer samples, in m/s²: the standard gravity of the processor. */
        const val G = LocalPoseProcessor.STANDARD_GRAVITY

        /** Timestamp of the first sample, in nanoseconds. */
        const val START = 1_000_000_000L

        /** Sampling interval, in nanoseconds: 50 Hz. */
        const val INTERVAL = 20_000_000L

        /** Sampling interval ([INTERVAL]), in seconds. */
        const val INTERVAL_SECONDS = 0.02

        /** Samples of the rest of the filter fault test: 3 s. */
        const val REST_SAMPLES = 150

        /** Speed of the walk north, in m/s. */
        const val SPEED = 1.5

        /** Samples of the walk: 30 s. */
        const val WALK_SAMPLES = 1501

        /** Sample after which the start of the distance is marked: 0.2 s, before any fix. */
        const val MARK_INDEX = 10

        /** Samples between two position fixes: one every second. */
        const val FIX_PERIOD = 50

        /** Samples between the time of a fix and its delivery: 0.1 s. */
        const val FIX_LATENCY = 5

        /** Source identifier given to every position fix. */
        const val FIX_SOURCE = 7

        /** Standard deviation of the error of a fix per horizontal axis, in meters. */
        const val FIX_SIGMA = 0.5

        /** Seed of the generator of the errors of the fixes. */
        const val FIX_SEED = 11L

        /** Map x coordinate of the start position in the true alignment, in meters. */
        const val TRUE_X = 12.0

        /** Map y coordinate of the start position in the true alignment, in meters. */
        const val TRUE_Y = -7.0

        /** Angle from the map x axis to the local north axis in the true alignment, in radians. */
        const val TRUE_YAW = 0.7

        /** Index of the error of the horizontal distance, in meters, in the result of [walk]. */
        const val ERROR = 0

        /** Index of the reported standard deviation of the distance, in meters, in that result. */
        const val SIGMA = 1

        /** Index of the flag that is 1 when the processor ended aligned, in that result. */
        const val ALIGNED = 2

        /** Tolerance of the error of the horizontal distance between marks, in meters: 1 cm. */
        const val DISTANCE_TOLERANCE = 0.01
    }
}
