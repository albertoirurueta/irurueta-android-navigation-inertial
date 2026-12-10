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
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sqrt

/**
 * Tests of the distance and path length of [LocalPoseProcessor] with synthetic data: a device
 * that stays level with a fixed heading, so that the acceleration in NED is given directly.
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseProcessorDistanceTest {

    @Test
    fun distanceSettings_byDefault_isNull() {
        val processor = LocalPoseProcessor()

        assertNull(processor.distanceSettings)
    }

    @Test
    fun distanceSettings_whenProvided_isExposed() {
        val settings = DistanceSettings(pathLengthInterval = 0.0)
        val processor = LocalPoseProcessor(distanceSettings = settings)

        assertSame(settings, processor.distanceSettings)
    }

    @Test
    fun marks_whenFeatureIsOff_returnFalse() {
        val processor = LocalPoseProcessor()
        val driver = Driver(processor)
        driver.rest(0.5)

        assertFalse(processor.markDistanceStart())
        assertFalse(processor.markDistanceEnd())
        assertFalse(processor.getDistance(DistanceEstimate()))
        processor.clearDistance()
    }

    @Test
    fun marks_whenBothQuantitiesAreDisabled_returnFalse() {
        val processor = LocalPoseProcessor(
            distanceSettings = DistanceSettings(
                straightLineEnabled = false,
                pathLengthEnabled = false
            )
        )
        Driver(processor).rest(0.5)

        assertFalse(processor.markDistanceStart())
        assertFalse(processor.getDistance(DistanceEstimate()))
    }

    @Test
    fun featureOff_resultsAreBitIdenticalToAProcessorWithoutSettings() {
        val plain = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val withSettings = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = null
        )
        val plainDriver = Driver(plain)
        val otherDriver = Driver(withSettings)
        plainDriver.rest(1.0)
        otherDriver.rest(1.0)
        plainDriver.move(1.0, 0.0, 0.0, 1.0)
        otherDriver.move(1.0, 0.0, 0.0, 1.0)

        assertArrayEquals(displacement(plain), displacement(withSettings), 0.0)
        assertArrayEquals(velocity(plain), velocity(withSettings), 0.0)
    }

    @Test
    fun featureOn_doesNotChangeTheNominalState() {
        val plain = LocalPoseProcessor()
        val measured = LocalPoseProcessor(distanceSettings = DistanceSettings())
        val plainDriver = Driver(plain)
        val measuredDriver = Driver(measured)
        plainDriver.rest(0.5)
        measuredDriver.rest(0.5)
        measured.markDistanceStart()
        plainDriver.move(1.0, 0.5, 0.0, 1.0)
        measuredDriver.move(1.0, 0.5, 0.0, 1.0)

        assertArrayEquals(displacement(plain), displacement(measured), 0.0)
    }

    @Test
    fun markDistanceStart_beforeTheFirstSample_returnsFalse() {
        val processor = LocalPoseProcessor(distanceSettings = DistanceSettings())

        assertFalse(processor.markDistanceStart())
        assertFalse(processor.getDistance(DistanceEstimate()))

        Driver(processor).rest(0.0)
        assertTrue(processor.markDistanceStart())
    }

    @Test
    fun markDistanceEnd_whenWrongOrder_returnsFalse() {
        val processor = LocalPoseProcessor(distanceSettings = DistanceSettings())
        val driver = Driver(processor)
        driver.rest(0.5)

        assertFalse(processor.markDistanceEnd())
        assertTrue(processor.markDistanceStart())
        assertTrue(processor.markDistanceEnd())
        assertFalse(processor.markDistanceEnd())

        // a new start restarts the segment
        assertTrue(processor.markDistanceStart())
        val estimate = DistanceEstimate()
        assertTrue(processor.getDistance(estimate))
        assertFalse(estimate.isEndMarked)
    }

    @Test
    fun getDistance_beforeStartMark_returnsFalseAndLeavesResultUntouched() {
        val processor = LocalPoseProcessor(distanceSettings = DistanceSettings())
        Driver(processor).rest(0.5)
        val estimate = DistanceEstimate()
        estimate.distance3d = 42.0

        assertFalse(processor.getDistance(estimate))
        assertEquals(42.0, estimate.distance3d, 0.0)
    }

    @Test
    fun straightMove_velocityMode_distanceAndPathLengthEqualTheAnalyticValue() {
        val estimate = straightMove(DistanceSettings(pathLengthInterval = 0.0))

        assertEquals(2.0, estimate.distance3d, 0.02)
        assertEquals(2.0, estimate.distanceHorizontal, 0.02)
        assertEquals(2.0, estimate.pathLength3d, 0.02)
        assertEquals(2.0, estimate.pathLengthHorizontal, 0.02)
        assertEquals(2.0, estimate.displacement[0], 0.02)
        assertEquals(0.0, estimate.displacement[1], 1e-6)
        assertTrue(estimate.isEndMarked)
        assertTrue(estimate.isValid)
        assertFalse(estimate.hasCovariance)
        assertTrue(estimate.distance3dStandardDeviation.isNaN())
        assertTrue(estimate.pathLength3dStandardDeviation.isNaN())
        assertFalse(estimate.isResolved)
        assertEquals(3.0, estimate.duration, 0.011)
    }

    @Test
    fun straightMove_chordMode_distanceAndPathLengthEqualTheAnalyticValue() {
        val estimate = straightMove(DistanceSettings(pathLengthInterval = 0.1))

        assertEquals(2.0, estimate.distance3d, 0.02)
        assertEquals(2.0, estimate.pathLength3d, 0.03)
        assertEquals(2.0, estimate.pathLengthHorizontal, 0.03)
    }

    @Test
    fun lShapedMove_pathLengthIsLargerThanTheDistance() {
        for (interval in doubleArrayOf(0.0, 0.1)) {
            val processor = LocalPoseProcessor(
                distanceSettings = DistanceSettings(pathLengthInterval = interval)
            )
            val driver = Driver(processor)
            driver.rest(0.5)
            processor.markDistanceStart()
            driver.move(1.0, 0.0, 0.0, 1.0)
            driver.move(0.0, 1.0, 0.0, 1.0)
            processor.markDistanceEnd()
            val estimate = DistanceEstimate()
            assertTrue(processor.getDistance(estimate))

            assertEquals(2.0 * sqrt(2.0) * 1.0 + 0.0, estimate.distance3d, 0.05)
            assertEquals(4.0, estimate.pathLength3d, 0.08)
            assertEquals(4.0, estimate.pathLengthHorizontal, 0.08)
            assertTrue(estimate.pathLength3d > estimate.distance3d + 1.0)
        }
    }

    @Test
    fun verticalMove_horizontalQuantitiesStayAtZero() {
        val processor = LocalPoseProcessor(distanceSettings = DistanceSettings())
        val driver = Driver(processor)
        driver.rest(0.5)
        processor.markDistanceStart()
        driver.move(0.0, 0.0, 1.0, 1.0)
        processor.markDistanceEnd()
        val estimate = DistanceEstimate()
        processor.getDistance(estimate)

        assertEquals(2.0, estimate.distance3d, 0.03)
        assertEquals(0.0, estimate.distanceHorizontal, 1e-4)
        assertEquals(0.0, estimate.pathLengthHorizontal, 1e-4)
        assertTrue(estimate.pathLength3d >= estimate.distance3d)
    }

    @Test
    fun rest_doesNotGrowThePathLength() {
        for (interval in doubleArrayOf(0.0, 0.1)) {
            val processor = LocalPoseProcessor(
                filterSettings = PoseFilterSettings(),
                distanceSettings = DistanceSettings(pathLengthInterval = interval)
            )
            val driver = Driver(processor, gyroscope = true)
            driver.rest(2.0)
            processor.markDistanceStart()
            driver.rest(5.0)
            val estimate = DistanceEstimate()
            assertTrue(processor.getDistance(estimate))

            assertTrue(processor.isStationary)
            assertEquals(0.0, estimate.pathLength3d, 1e-3)
            assertEquals(0.0, estimate.distance3d, 1e-3)
            assertTrue(estimate.hasCovariance)
            assertTrue(estimate.distance3dVariance >= 0.0)
            assertTrue(estimate.pathLength3dVariance >= 0.0)
            assertFalse(estimate.distance3dStandardDeviation.isNaN())
            assertFalse(estimate.isEndMarked)
        }
    }

    @Test
    fun tremor_chordModeIgnoresTheOscillationThatVelocityModeIntegrates() {
        val tremor = 3.0
        val omega = 2.0 * PI * 5.0
        val lengths = DoubleArray(2)
        for ((index, interval) in doubleArrayOf(0.0, 0.5).withIndex()) {
            val processor = LocalPoseProcessor(
                distanceSettings = DistanceSettings(
                    pathLengthInterval = interval,
                    minimumSpeed = 0.0
                )
            )
            val driver = Driver(processor)
            driver.rest(0.5)
            processor.markDistanceStart()
            val samples = (2.0 / Driver.INTERVAL_SECONDS).toInt()
            for (k in 1..samples) {
                val t = k * Driver.INTERVAL_SECONDS
                driver.sample(tremor * cos(omega * t), 0.0, 0.0)
            }
            val estimate = DistanceEstimate()
            processor.getDistance(estimate)
            lengths[index] = estimate.pathLength3d
        }

        assertTrue(lengths[0] > 0.1)
        assertTrue(lengths[1] < 0.5 * lengths[0])
    }

    @Test
    fun uncertaintyDisabled_withFilter_reportsValuesWithoutDeviations() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = DistanceSettings(uncertaintyEnabled = false)
        )
        val driver = Driver(processor, gyroscope = true)
        driver.rest(1.0)
        processor.markDistanceStart()
        driver.rest(1.0)
        val estimate = DistanceEstimate()

        assertTrue(processor.getDistance(estimate))
        assertFalse(estimate.hasCovariance)
        assertTrue(estimate.distance3dVariance.isNaN())
        assertTrue(estimate.pathLength3dStandardDeviation.isNaN())
        assertTrue(estimate.distance3d.isFinite())
    }

    @Test
    fun withoutFilter_reportsValuesWithoutDeviations() {
        val estimate = straightMove(DistanceSettings())

        assertFalse(estimate.hasCovariance)
        assertTrue(estimate.distance3dVariance.isNaN())
        assertTrue(estimate.pathLength3dVariance.isNaN())
    }

    @Test
    fun onlyPathLength_withFilter_hasPathVarianceAndNoDistanceVariance() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = DistanceSettings(straightLineEnabled = false)
        )
        val driver = Driver(processor, gyroscope = true)
        driver.rest(1.0)
        processor.markDistanceStart()
        driver.rest(1.0)
        val estimate = DistanceEstimate()
        processor.getDistance(estimate)

        assertTrue(estimate.hasCovariance)
        assertTrue(estimate.distance3dVariance.isNaN())
        assertFalse(estimate.pathLength3dVariance.isNaN())
    }

    @Test
    fun onlyStraightLine_reportsNoPathLength() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = DistanceSettings(pathLengthEnabled = false)
        )
        val driver = Driver(processor, gyroscope = true)
        driver.rest(1.0)
        processor.markDistanceStart()
        driver.rest(1.0)
        val estimate = DistanceEstimate()
        processor.getDistance(estimate)

        assertTrue(estimate.hasCovariance)
        assertEquals(0.0, estimate.pathLength3d, 0.0)
        assertTrue(estimate.pathLength3dVariance.isNaN())
        assertFalse(estimate.distance3dVariance.isNaN())
    }

    @Test
    fun endMark_restAfterwardsRefinesTheEndPoint() {
        for (interval in doubleArrayOf(0.0, 0.1)) {
            val processor = LocalPoseProcessor(
                filterSettings = PoseFilterSettings(),
                distanceSettings = DistanceSettings(pathLengthInterval = interval)
            )
            val driver = Driver(processor, gyroscope = true, noise = Random(7))
            driver.rest(2.0)
            processor.markDistanceStart()
            driver.move(0.5, 0.0, 0.0, 1.0)
            processor.markDistanceEnd()
            val atMark = DistanceEstimate()
            processor.getDistance(atMark)
            driver.rest(4.0)
            val afterRest = DistanceEstimate()
            processor.getDistance(afterRest)

            assertTrue(afterRest.isEndMarked)
            assertTrue(afterRest.hasCovariance)
            assertTrue(atMark.distance3dVariance >= 0.0)
            assertTrue(afterRest.distance3dVariance <= atMark.distance3dVariance)
            assertTrue(afterRest.pathLength3dVariance <= atMark.pathLength3dVariance * 1.0001)
            // the path length is frozen at the end mark
            assertEquals(atMark.pathLength3d, afterRest.pathLength3d, 0.05)
            assertTrue(afterRest.pathLength3d >= afterRest.distance3d)
        }
    }

    @Test
    fun getDistance_whileMoving_endsAtTheLastSample() {
        val processor = LocalPoseProcessor(distanceSettings = DistanceSettings())
        val driver = Driver(processor)
        driver.rest(0.5)
        processor.markDistanceStart()
        driver.move(1.0, 0.0, 0.0, 0.5)
        val estimate = DistanceEstimate()
        processor.getDistance(estimate)

        assertFalse(estimate.isEndMarked)
        assertEquals(estimate.startTimestamp + 1_500_000_000L, estimate.endTimestamp)
        assertTrue(estimate.distance3d > 0.1)
    }

    @Test
    fun result_afterForcedFilterFault_isNotValid() {
        val settings = PoseFilterSettings(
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
        val processor = LocalPoseProcessor(
            filterSettings = settings,
            distanceSettings = DistanceSettings()
        )
        val driver = Driver(processor, gyroscope = true)
        driver.rest(0.0)
        processor.markDistanceStart()
        val before = DistanceEstimate()
        processor.getDistance(before)
        assertTrue(before.isValid)

        driver.rest(3.0)
        val after = DistanceEstimate()
        assertTrue(processor.getDistance(after))

        assertTrue(processor.filterFaultCount > 0)
        assertFalse(after.isValid)
        assertFalse(after.hasCovariance)
    }

    @Test
    fun reset_clearsTheSegment() {
        val processor = LocalPoseProcessor(distanceSettings = DistanceSettings())
        val driver = Driver(processor)
        driver.rest(0.5)
        processor.markDistanceStart()
        assertTrue(processor.getDistance(DistanceEstimate()))

        processor.reset()

        assertFalse(processor.getDistance(DistanceEstimate()))
        assertFalse(processor.markDistanceStart())
        assertFalse(processor.markDistanceEnd())
    }

    @Test
    fun clearDistance_discardsTheSegment() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = DistanceSettings()
        )
        val driver = Driver(processor, gyroscope = true)
        driver.rest(1.0)
        processor.markDistanceStart()
        processor.clearDistance()

        assertFalse(processor.getDistance(DistanceEstimate()))
        assertFalse(processor.markDistanceEnd())
        assertTrue(processor.markDistanceStart())
    }

    @Test
    fun process_withDistanceOn_reusesItsWorkArrays() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = DistanceSettings()
        )
        val driver = Driver(processor, gyroscope = true)
        driver.rest(1.0)
        processor.markDistanceStart()
        val arrays = listOf(
            "segmentStart", "segmentEnd", "chordStart", "pathDirection", "pathRow",
            "distanceCovariance", "distanceResult"
        )
        val before = arrays.map { readField(processor, it) }

        driver.move(1.0, 0.0, 0.0, 1.0)
        driver.rest(1.0)
        processor.markDistanceEnd()
        processor.getDistance(DistanceEstimate())

        for ((index, name) in arrays.withIndex()) {
            assertSame(name, before[index], readField(processor, name))
        }
        assertNotNull(readField(processor, "distanceAugmentation"))
    }

    private fun straightMove(settings: DistanceSettings): DistanceEstimate {
        val processor = LocalPoseProcessor(distanceSettings = settings)
        val driver = Driver(processor)
        driver.rest(0.5)
        processor.markDistanceStart()
        // accelerate 1 s, cruise 1 s, brake 1 s: 0.5 + 1 + 0.5 m
        driver.move(1.0, 0.0, 0.0, 1.0)
        processor.markDistanceEnd()
        driver.rest(0.5)
        val estimate = DistanceEstimate()
        assertTrue(processor.getDistance(estimate))
        return estimate
    }

    private fun readField(target: Any, name: String): Any {
        val field = target.javaClass.getDeclaredField(name)
        field.isAccessible = true
        return field.get(target)!!
    }

    private fun displacement(processor: LocalPoseProcessor): DoubleArray {
        val result = DoubleArray(3)
        processor.getNedDisplacement(result)
        return result
    }

    private fun velocity(processor: LocalPoseProcessor): DoubleArray {
        val result = DoubleArray(3)
        processor.getVelocity(result)
        return result
    }

    /**
     * Feeds samples of a level device with a fixed attitude, continuing the timestamps.
     */
    private class Driver(
        private val processor: LocalPoseProcessor,
        private val gyroscope: Boolean = false,
        private val noise: Random? = null
    ) {
        private var timestamp = START_TIMESTAMP - INTERVAL_NANOS
        private val attitude = Quaternion()

        fun rest(seconds: Double) {
            repeat((seconds / INTERVAL_SECONDS).toInt() + 1) { sample(0.0, 0.0, 0.0) }
        }

        /**
         * Accelerates for [seconds] at the given NED acceleration, cruises for [seconds] and
         * brakes for [seconds].
         */
        fun move(an: Double, ae: Double, ad: Double, seconds: Double) {
            val steps = (seconds / INTERVAL_SECONDS).toInt()
            repeat(steps) { sample(an, ae, ad) }
            repeat(steps) { sample(0.0, 0.0, 0.0) }
            repeat(steps) { sample(-an, -ae, -ad) }
        }

        fun sample(an: Double, ae: Double, ad: Double) {
            timestamp += INTERVAL_NANOS
            val ax = an + (noise?.let { ACCELEROMETER_NOISE * it.nextGaussian() } ?: 0.0)
            val ay = ae + (noise?.let { ACCELEROMETER_NOISE * it.nextGaussian() } ?: 0.0)
            val az = ad + (noise?.let { ACCELEROMETER_NOISE * it.nextGaussian() } ?: 0.0)
            // specific force f = a - [0, 0, g] in the body frame (identity attitude), NED-style
            // axes, to the Android device frame: swap x and y, negate z
            val measurement = AccelerometerSensorMeasurement(
                ax = ay.toFloat(),
                ay = ax.toFloat(),
                az = (-(az - GRAVITY)).toFloat(),
                sensorType = AccelerometerSensorType.ACCELEROMETER,
                sensorCoordinateSystem = SensorCoordinateSystem.ENU
            )
            if (gyroscope) {
                val rate = GyroscopeSensorMeasurement(
                    wx = 0.0f,
                    wy = 0.0f,
                    wz = 0.0f,
                    sensorType = GyroscopeSensorType.GYROSCOPE,
                    sensorCoordinateSystem = SensorCoordinateSystem.ENU
                )
                processor.process(attitude, measurement, rate, timestamp)
            } else {
                processor.process(attitude, measurement, timestamp)
            }
        }

        companion object {
            const val START_TIMESTAMP = 1_000_000_000L
            const val INTERVAL_NANOS = 10_000_000L
            const val INTERVAL_SECONDS = INTERVAL_NANOS * 1e-9
            const val GRAVITY = LocalPoseProcessor.STANDARD_GRAVITY
            const val ACCELEROMETER_NOISE = 0.015
        }
    }
}
