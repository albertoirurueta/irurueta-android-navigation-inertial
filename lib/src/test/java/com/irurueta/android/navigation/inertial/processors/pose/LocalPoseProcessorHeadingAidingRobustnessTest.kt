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
import com.irurueta.android.navigation.inertial.simulation.scenarios.DistanceFixWalk
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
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
        // accepted as a fix (its correlation exceeds 1 by less than the threshold), but rotated by
        // 45 degrees its diagonal is (1 + rho, 1 - rho), with a negative element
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
    fun fixWhoseCovarianceIsSingularOnceRotated_isNotDroppedForItsRoundingResidue() {
        // fully correlated at 45 degrees: rotated by that yaw one horizontal variance is zero up
        // to a rounding residue, which must not make a valid fix invalid
        val covariance = covarianceMatrix(1.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1e-4)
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

        assertEquals(listOf(true), results)
        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.filterFaultCount)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
    }

    @Test
    fun distanceBetweenMarks_withFixesAfterTheStartMark_keepsTheExactInertialDistance() {
        for (fixSigma in doubleArrayOf(0.05, 0.5, 2.0)) {
            val result = walk(fixSigma = fixSigma)

            // the inertial solution of this walk is exact, and the fixes only say how the map is
            // aligned: they turn and move the track, and must not change its length (#82)
            assertEquals(0.0, result.unaidedError, 1e-9)
            assertTrue(result.aligned)
            assertTrue(result.appliedFixes > 0)
            assertEquals(result.error, result.change, 1e-9)
            assertEquals("fixes of $fixSigma m", 0.0, result.change, EXACT_DISTANCE_TOLERANCE)
            assertEquals("fixes of $fixSigma m", 0.0, result.pathChange, EXACT_DISTANCE_TOLERANCE)
            // the fixes did move the track: its end is not where the unaided one is
            assertTrue(abs(result.positionJumpEast + result.propagatedEast) > fixSigma / 100.0)
        }
    }

    @Test
    fun distanceBetweenMarks_withoutUncertainty_keepsTheExactInertialDistance() {
        // without the uncertainty the clones still exist with heading aiding, because they are
        // what lets a fix correct the marks; only the covariance is not reported
        val result = DistanceFixWalk.run(distance = DistanceSettings(uncertaintyEnabled = false))

        assertTrue(result.aligned)
        assertTrue(result.appliedFixes > 0)
        assertFalse(result.hasCovariance)
        assertTrue(result.sigma.isNaN())
        assertEquals(0.0, result.change, EXACT_DISTANCE_TOLERANCE)
        assertEquals(0.0, result.pathChange, EXACT_DISTANCE_TOLERANCE)
    }

    @Test
    fun distanceBetweenMarks_withTypicalPhoneSensors_returnsTheChangeCausedByTheFixes() {
        val result = walk(sensors = DistanceFixWalk.Sensors.TYPICAL_PHONE)

        // measured, not asserted (see DistanceHeadingAidingScenariosTest): the walk only has to
        // run, align and report a finite change and standard deviation
        assertTrue(result.aligned)
        assertTrue(result.appliedFixes > 0)
        assertTrue("change ${result.change}", result.change.isFinite())
        assertTrue("sigma ${result.sigma}", result.sigma > 0.0 && result.sigma.isFinite())
        assertEquals(result.distance - result.unaidedDistance, result.change, 0.0)
    }

    @Test
    fun distanceBetweenMarks_withExactInertialSensors_isNotMovedByTheFixes() {
        val result = walk()

        assertEquals(0.0, result.change, DISTANCE_TOLERANCE)
    }

    @Test
    fun distanceBetweenMarks_withoutHeadingAiding_isBitIdenticalToTheRecordedOne() {
        val values = distanceWithoutFixes(null)

        assertArrayEquals(RECORDED_NO_AIDING, values, 0.0)
    }

    @Test
    fun distanceBetweenMarks_withHeadingAidingAndNoFix_isBitIdenticalToTheRecordedOne() {
        val values = distanceWithoutFixes(HeadingAidingSettings())

        assertArrayEquals(RECORDED_NO_FIX, values, 0.0)
        assertArrayEquals(distanceWithoutFixes(null), values, 0.0)
    }

    /**
     * Distance of a walk north at a constant speed with ideal sensors and no fix, marked after
     * 0.2 s and read at 3 s.
     *
     * @param heading heading aiding of the processor (none when `null`).
     * @return displacement north, east and down, variance of the 3D distance and horizontal
     * distance.
     */
    private fun distanceWithoutFixes(
        heading: HeadingAidingSettings?
    ): DoubleArray {
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = PoseFilterSettings(),
            distanceSettings = DistanceSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = heading
        )
        walk(processor, emptyMap(), until = seconds(0.2))
        assertTrue(processor.markDistanceStart())
        walk(processor, emptyMap(), from = seconds(0.2), until = seconds(3.0))
        val estimate = DistanceEstimate()
        assertTrue(processor.getDistance(estimate))
        return doubleArrayOf(
            estimate.displacement[0], estimate.displacement[1], estimate.displacement[2],
            estimate.distance3dVariance, estimate.distanceHorizontal
        )
    }

    /**
     * Walks north at a constant speed with noisy position fixes, with a start mark before the
     * alignment exists, for the processor with heading aiding and for the same one without it.
     *
     * @param fixSigma standard deviation of the error of a fix per axis, in meters.
     * @param fixSeed seed of the errors of the fixes.
     * @param rateHz sampling rate, in Hz.
     * @param sensors ideal sensors (default) or the errors of a typical phone.
     * @return the error of the horizontal distance, its reported standard deviation, whether the
     * processor ended aligned, and the distance without the fixes ([DistanceFixWalk.Result.change]
     * is the difference).
     */
    private fun walk(
        fixSigma: Double = DistanceFixWalk.DEFAULT_FIX_SIGMA,
        fixSeed: Long = DistanceFixWalk.DEFAULT_FIX_SEED,
        rateHz: Int = DistanceFixWalk.DEFAULT_RATE_HZ,
        sensors: DistanceFixWalk.Sensors = DistanceFixWalk.Sensors.EXACT
    ): DistanceFixWalk.Result = DistanceFixWalk.run(fixSigma, fixSeed, rateHz, sensors)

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

        /** Source identifier given to every position fix. */
        const val FIX_SOURCE = 7

        /** Standard deviation of the error of a fix per horizontal axis, in meters. */
        const val FIX_SIGMA = 0.5

        /** Values given as hexadecimal floating point literals, so that they are exact. */
        fun hexArray(vararg values: String) =
            DoubleArray(values.size) { java.lang.Double.parseDouble(values[it]) }

        /** Distance of a walk without fixes and without heading aiding, recorded before #82 (the code of #82 left them unchanged). */
        val RECORDED_NO_AIDING = hexArray(
            "0x1.0ccccccccccc4p2", "0x0.0p0", "-0x1.8028af62b01ffp-21", "0x1.464001751a643p2",
            "0x1.0ccccccccccc4p2"
        )

        /** Same with heading aiding and no fix, recorded before #82 (the code of #82 left them unchanged). */
        val RECORDED_NO_FIX = hexArray(
            "0x1.0ccccccccccc4p2", "0x0.0p0", "-0x1.8028af62b01ffp-21", "0x1.464001751a643p2",
            "0x1.0ccccccccccc4p2"
        )

        /** Tolerance of the error of the horizontal distance between marks, in meters: 1 cm. */
        const val DISTANCE_TOLERANCE = 0.01

        /**
         * Largest change of the distance of the exact walk caused by the fixes, in meters:
         * the rounding of 30 s of samples and fixes (measured: below 1e-9).
         */
        const val EXACT_DISTANCE_TOLERANCE = 1e-6
    }
}
