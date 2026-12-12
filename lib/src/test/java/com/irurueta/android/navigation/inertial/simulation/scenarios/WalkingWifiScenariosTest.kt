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
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.RecordedSensorType
import com.irurueta.android.navigation.inertial.simulation.Recording
import com.irurueta.android.navigation.inertial.simulation.RecordingReader
import com.irurueta.android.navigation.inertial.simulation.RecordingWriter
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.io.StringReader
import java.io.StringWriter
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.roundToLong
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Checks [WalkingWifiScenario.standard] at 50, 200 and 500 Hz: that the walk is the documented
 * one, that every stream has the configured timing and statistics, that the radio streams do not
 * depend on the sampling rate, that the inertial samples are consistent with the truth (a
 * [LocalPoseProcessor] without filter, fed with ideal sensors and the true attitude, reproduces
 * the walked position) and that the scenario survives a recording round trip.
 *
 * Statistical tolerances are four standard deviations of the estimate for the number of values
 * it is computed from, so they follow from the sample count and not from the output.
 *
 * The runs print `SCENARIO|walkingWifi|...` lines with the figures quoted in the documentation.
 */
@RunWith(RobolectricTestRunner::class)
class WalkingWifiScenariosTest {

    @Test
    fun standard_walk_staysInsideOfficeWithLeftAndRightTurnsAndOneStop() {
        val trajectory = WalkingWifiScenario.trajectory()
        val parameters = trajectory.parameters

        assertEquals(EXPECTED_PATH_LENGTH_METERS, trajectory.pathLengthMeters, 1e-9)
        assertEquals(EXPECTED_DURATION_SECONDS, trajectory.durationSeconds, 1e-9)
        assertTrue("about 60 s", abs(trajectory.durationSeconds - 60.0) < 1.0)

        var leftTurn = false
        var rightTurn = false
        var stops = 0
        var stoppedSeconds = 0.0
        var walking = false
        val steps = (trajectory.durationSeconds / SCAN_STEP_SECONDS).toInt()
        for (i in 0..steps) {
            val t = i * SCAN_STEP_SECONDS
            val truth = trajectory.truthAt(t)
            val position = truth.positionEnu
            assertTrue(
                "east ${position[0]} m at $t s",
                position[0] > WALL_MARGIN_METERS &&
                        position[0] < FloorPlans.OFFICE_WIDTH_METERS - WALL_MARGIN_METERS
            )
            assertTrue(
                "north ${position[1]} m at $t s",
                position[1] > WALL_MARGIN_METERS &&
                        position[1] < FloorPlans.OFFICE_DEPTH_METERS - WALL_MARGIN_METERS
            )
            assertTrue(
                "height ${position[2]} m at $t s",
                position[2] >= parameters.carryHeightMeters - 1e-12 &&
                        position[2] <= parameters.carryHeightMeters +
                        2.0 * parameters.verticalAmplitudeMeters + 1e-12
            )

            val yawRate = trajectory.angularRateDevice(t)[2]
            leftTurn = leftTurn || yawRate > YAW_RATE_THRESHOLD
            rightTurn = rightTurn || yawRate < -YAW_RATE_THRESHOLD

            val nowWalking = trajectory.isWalkingAt(t)
            if (walking && !nowWalking && i < steps) {
                stops++
            }
            if (!nowWalking && i in 1 until steps) {
                stoppedSeconds += SCAN_STEP_SECONDS
            }
            walking = nowWalking
        }
        assertTrue("left turn", leftTurn)
        assertTrue("right turn", rightTurn)
        assertEquals("stops", 1, stops)
        assertEquals(
            "time at rest", WalkingWifiScenario.STOP_SECONDS, stoppedSeconds,
            2.0 * SCAN_STEP_SECONDS
        )

        // ends where the table of the scenario says, heading west
        val end = trajectory.truthAt(trajectory.durationSeconds).positionEnu
        val gaitOffset = parameters.forwardAmplitudeMeters
        assertEquals(EXPECTED_END_EAST_METERS, end[0], gaitOffset + 1e-9)
        assertEquals(EXPECTED_END_NORTH_METERS, end[1], 1e-9)
        assertEquals(
            PI, abs(Metrics.angleDifferenceRad(
                trajectory.walkingHeadingRadAt(trajectory.durationSeconds), 0.0
            )), 1e-9
        )
    }

    @Test
    fun standard_samples_countAndPeriodMatchRate() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)
            val samples = scenario.samples
            val expectedCount =
                floor(scenario.trajectory.durationSeconds * rate + 1e-9).toInt() + 1
            assertEquals("$rate Hz: rate", rate, scenario.rateHz)
            assertEquals("$rate Hz: count", expectedCount, samples.size)
            assertEquals(
                "$rate Hz: first timestamp",
                SensorStreamSimulator.START_TIMESTAMP_NS, samples.first().timestampNs
            )
            val periodNs = NANOS_PER_SECOND / rate
            for (i in 1 until samples.size) {
                assertEquals(
                    "$rate Hz: period at $i",
                    periodNs, samples[i].timestampNs - samples[i - 1].timestampNs
                )
            }
            // the samples stop less than one period before the end of the walk
            val spanSeconds = (samples.last().timestampNs - samples.first().timestampNs) * 1e-9
            assertTrue(
                "$rate Hz: span $spanSeconds s",
                scenario.trajectory.durationSeconds - spanSeconds < 1.0 / rate + 1e-9
            )
        }
    }

    @Test
    fun standard_rangesAndFixes_doNotDependOnRate() {
        val reference = WalkingWifiScenario.standard(ScenarioSupport.RATES_HZ[0])
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)
            assertRangesEqual("$rate Hz", reference.ranges, scenario.ranges)
            assertFixesEqual("$rate Hz, range fixes", reference.rangeFixes, scenario.rangeFixes)
            assertFixesEqual(
                "$rate Hz, synthetic fixes", reference.syntheticFixes, scenario.syntheticFixes
            )
        }
    }

    @Test
    fun standard_seed_isDeterministicAndChangesEveryStream() {
        val rate = ScenarioSupport.RATES_HZ[0]
        val first = WalkingWifiScenario.standard(rate)
        val again = WalkingWifiScenario.standard(rate, seed = 1)
        val other = WalkingWifiScenario.standard(rate, seed = 2)

        assertEquals(1L, first.seed)
        assertEquals(2L, other.seed)
        assertRangesEqual("same seed", first.ranges, again.ranges)
        assertFixesEqual("same seed", first.rangeFixes, again.rangeFixes)
        assertFixesEqual("same seed", first.syntheticFixes, again.syntheticFixes)
        assertArrayEquals(
            first.samples[10].accelerometer, again.samples[10].accelerometer, 0.0
        )

        assertNotEquals(first.ranges[0].distanceMeters, other.ranges[0].distanceMeters, 0.0)
        assertNotEquals(
            first.syntheticFixes[0].positionMap[0], other.syntheticFixes[0].positionMap[0], 0.0
        )
        assertNotEquals(first.samples[10].accelerometer[0], other.samples[10].accelerometer[0], 0.0)

        // the sensor noise and the synthetic fixes do not share their random sequence: with
        // the same generator the first fix error would be the first noise values scaled
        val settings = WalkingWifiScenario.syntheticFixSettings()
        val fix = first.syntheticFixes[0]
        val ideal = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
        val model = ImuErrorModel.TYPICAL_PHONE
        val noise = (first.samples[0].accelerometer[0] - model.accelerometerBias[0] -
                (1.0 + model.accelerometerScaleFactor[0]) * ideal.samples[0].accelerometer[0] -
                model.accelerometerCrossCoupling[1] * ideal.samples[0].accelerometer[1] -
                model.accelerometerCrossCoupling[2] * ideal.samples[0].accelerometer[2]) /
                model.accelerometerNoiseStd
        val fixError = (fix.positionMap[0] - fix.truePositionMap[0]) / settings.horizontalStdMeters
        assertNotEquals(noise, fixError, 1e-6)
    }

    @Test
    fun standard_verticalAccelerationAtCruise_dominantFrequencyIsStepFrequency() {
        val trajectory = WalkingWifiScenario.trajectory()
        val parameters = trajectory.parameters
        // the window is at cruise: the distance grows at the cruise speed all along it
        assertEquals(
            parameters.speedMetersPerSecond * CRUISE_WINDOW_SECONDS,
            trajectory.distanceWalkedAt(CRUISE_WINDOW_START_SECONDS + CRUISE_WINDOW_SECONDS) -
                    trajectory.distanceWalkedAt(CRUISE_WINDOW_START_SECONDS),
            1e-9
        )

        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = WalkingWifiScenario.standard(rate).samples
            val first = (CRUISE_WINDOW_START_SECONDS * rate).roundToLong().toInt()
            val count = (CRUISE_WINDOW_SECONDS * rate).roundToLong().toInt()
            val vertical = DoubleArray(count) { verticalSpecificForce(samples[first + it]) }

            val frequency = dominantFrequencyHz(vertical, rate)
            println(
                "SCENARIO|walkingWifi|%d Hz|stepFrequency|n=%d|dominant=%.3f Hz|configured=%.3f Hz"
                    .format(rate, count, frequency, parameters.stepFrequencyHz)
            )
            // resolution of a spectrum of CRUISE_WINDOW_SECONDS: one bin
            assertEquals(
                "$rate Hz", parameters.stepFrequencyHz, frequency, 1.0 / CRUISE_WINDOW_SECONDS
            )
        }
    }

    @Test
    fun standard_ranges_matchErrorModel() {
        val errors = WalkingWifiScenario.rttErrors()
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)
            val ranges = scenario.ranges
            val accessPoints = scenario.floorPlan.accessPoints
            val requests = floor(
                scenario.trajectory.durationSeconds / errors.rangingPeriodSeconds + 1e-9
            ).toInt() + 1
            assertEquals("$rate Hz: count", requests * accessPoints.size, ranges.size)

            val periodNs = (errors.rangingPeriodSeconds * NANOS_PER_SECOND).roundToLong()
            val latencyNs = (errors.latencySeconds * NANOS_PER_SECOND).roundToLong()
            val sums = DoubleArray(accessPoints.size)
            for ((index, range) in ranges.withIndex()) {
                val request = index / accessPoints.size
                val accessPoint = index % accessPoints.size
                // period, order and latency
                assertEquals(accessPoints[accessPoint].id, range.accessPointId)
                assertEquals(
                    SensorStreamSimulator.START_TIMESTAMP_NS + request * periodNs,
                    range.timestampNs
                )
                assertEquals(range.timestampNs + latencyNs, range.deliveryTimestampNs)
                assertEquals(errors.reportedStdMeters, range.reportedStdMeters, 0.0)
                assertFalse(range.nonLineOfSight)
                assertFalse(range.outlier)
                sums[accessPoint] += range.distanceMeters - range.trueDistanceMeters
            }

            // offset of each access point: the mean error of its ranges
            val meanTolerance = SIGMAS * errors.noiseStdMeters / sqrt(requests.toDouble())
            val offsets = DoubleArray(accessPoints.size) { sums[it] / requests }
            for ((index, offset) in offsets.withIndex()) {
                assertTrue(
                    "$rate Hz: offset $offset m of ${accessPoints[index].id}",
                    offset > errors.offsetMinMeters - meanTolerance &&
                            offset < errors.offsetMaxMeters + meanTolerance
                )
            }

            // white noise: deviation of the errors about the offset of their access point
            var squares = 0.0
            for ((index, range) in ranges.withIndex()) {
                val residual = range.distanceMeters - range.trueDistanceMeters -
                        offsets[index % accessPoints.size]
                squares += residual * residual
            }
            val degreesOfFreedom = ranges.size - accessPoints.size
            val noiseStd = sqrt(squares / degreesOfFreedom)
            val stdTolerance =
                SIGMAS * errors.noiseStdMeters / sqrt(2.0 * degreesOfFreedom)
            println(
                ("SCENARIO|walkingWifi|%d Hz|ranges|n=%d|noise std=%.4f m|configured=%.4f m" +
                        "|offsets=%s m").format(
                    rate, ranges.size, noiseStd, errors.noiseStdMeters,
                    offsets.joinToString(", ") { "%.3f".format(it) }
                )
            )
            assertEquals("$rate Hz: noise", errors.noiseStdMeters, noiseStd, stdTolerance)
        }
    }

    @Test
    fun standard_syntheticFixes_matchSettings() {
        val settings = WalkingWifiScenario.syntheticFixSettings()
        assertEquals(4.0, settings.horizontalStdMeters, 0.0)
        assertEquals(3.0, settings.periodSeconds, 0.0)

        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)
            val fixes = scenario.syntheticFixes
            val count = floor(
                scenario.trajectory.durationSeconds / settings.periodSeconds + 1e-9
            ).toInt() + 1
            assertEquals("$rate Hz: count", count, fixes.size)

            val periodNs = (settings.periodSeconds * NANOS_PER_SECOND).roundToLong()
            val latencyNs = (settings.latencySeconds * NANOS_PER_SECOND).roundToLong()
            val expectedCovariance = DoubleArray(9)
            expectedCovariance[0] = settings.horizontalStdMeters * settings.horizontalStdMeters
            expectedCovariance[4] = expectedCovariance[0]
            expectedCovariance[8] = settings.verticalStdMeters * settings.verticalStdMeters

            var horizontalSquares = 0.0
            var verticalSquares = 0.0
            var neesSum = 0.0
            val horizontalErrors = DoubleArray(count)
            for ((index, fix) in fixes.withIndex()) {
                assertEquals(
                    SensorStreamSimulator.START_TIMESTAMP_NS + index * periodNs, fix.timestampNs
                )
                assertEquals(fix.timestampNs + latencyNs, fix.deliveryTimestampNs)
                assertEquals(scenario.floorPlan.frame.floor, fix.floor)
                assertTrue(fix.accessPointIds.isEmpty())
                assertArrayEquals(expectedCovariance, fix.covariance, 0.0)
                assertTruthOfFix("$rate Hz", scenario.trajectory, fix)

                val error = DoubleArray(3) { fix.positionMap[it] - fix.truePositionMap[it] }
                horizontalSquares += error[0] * error[0] + error[1] * error[1]
                verticalSquares += error[2] * error[2]
                neesSum += Metrics.nees(error, fix.covariance)
                horizontalErrors[index] =
                    Metrics.horizontalError(fix.positionMap, fix.truePositionMap)
            }

            // zero-mean errors of known sigma: the standard deviation estimated from n values
            // has a standard deviation of sigma / sqrt(2 n)
            val horizontalStd = sqrt(horizontalSquares / (2 * count))
            val verticalStd = sqrt(verticalSquares / count)
            val averageNees = neesSum / count
            println(
                ("SCENARIO|walkingWifi|%d Hz|syntheticFixes|n=%d|horizontal std=%.3f m" +
                        "|vertical std=%.3f m|nees=%.3f|horizontal error rms=%.3f m|p95=%.3f m" +
                        "|max=%.3f m").format(
                    rate, count, horizontalStd, verticalStd, averageNees,
                    Metrics.rmse(horizontalErrors), Metrics.percentile(horizontalErrors, 0.95),
                    Metrics.maxError(horizontalErrors)
                )
            )
            assertEquals(
                "$rate Hz: horizontal sigma", settings.horizontalStdMeters, horizontalStd,
                SIGMAS * settings.horizontalStdMeters / sqrt(2.0 * 2 * count)
            )
            assertEquals(
                "$rate Hz: vertical sigma", settings.verticalStdMeters, verticalStd,
                SIGMAS * settings.verticalStdMeters / sqrt(2.0 * count)
            )
            // the reported covariance is the true one: the mean NEES is consistent
            val bounds = Metrics.averageNeesBounds(3, count, NEES_CONFIDENCE)
            assertTrue("$rate Hz: NEES $averageNees not in $bounds", averageNees in bounds)
        }
    }

    @Test
    fun standard_rangeFixes_followWindowsOfRanges() {
        val errors = WalkingWifiScenario.rttErrors()
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)
            val fixes = scenario.rangeFixes
            val ids = scenario.floorPlan.accessPoints.map { it.id }
            val requests = scenario.ranges.size / ids.size
            val perWindow =
                (WalkingWifiScenario.RANGE_FIX_PERIOD_SECONDS / errors.rangingPeriodSeconds)
                    .roundToLong().toInt()
            // one fix per complete or partial window of requests, at its latest request,
            // except the windows whose solve gives no fix
            val windows = (requests + perWindow - 1) / perWindow
            val rangingPeriodNs = (errors.rangingPeriodSeconds * NANOS_PER_SECOND).roundToLong()
            val expectedTimestamps = (0 until windows).map { window ->
                val request = minOf((window + 1) * perWindow, requests) - 1
                SensorStreamSimulator.START_TIMESTAMP_NS + request * rangingPeriodNs
            }
            val timestamps = fixes.map { it.timestampNs }
            val missing = expectedTimestamps.filter { it !in timestamps }.map {
                (it - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND.toDouble()
            }
            assertEquals(
                "$rate Hz: fixes", expectedTimestamps.filter { it in timestamps }, timestamps
            )
            assertEquals(
                "$rate Hz: windows without fix",
                WalkingWifiScenario.RANGE_FIX_MISSING_SECONDS.toList(), missing
            )

            val latencyNs = ((errors.latencySeconds +
                    WalkingWifiScenario.RANGE_FIX_LATENCY_SECONDS) * NANOS_PER_SECOND)
                .roundToLong()
            val horizontalErrors = DoubleArray(fixes.size)
            for ((index, fix) in fixes.withIndex()) {
                assertEquals(fix.timestampNs + latencyNs, fix.deliveryTimestampNs)
                assertEquals(ids, fix.accessPointIds)
                assertEquals(scenario.floorPlan.frame.floor, fix.floor)
                assertTruthOfFix("$rate Hz", scenario.trajectory, fix)
                // 2D solve at the assumed height, with its configured variance
                assertEquals(
                    PositionFixSimulator.DEFAULT_DEVICE_HEIGHT_METERS, fix.positionMap[2], 0.0
                )
                assertEquals(
                    PositionFixSimulator.DEFAULT_HEIGHT_STD_METERS *
                            PositionFixSimulator.DEFAULT_HEIGHT_STD_METERS,
                    fix.covariance[8], 0.0
                )
                assertTrue(fix.covariance[0] > 0.0 && fix.covariance[4] > 0.0)
                horizontalErrors[index] =
                    Metrics.horizontalError(fix.positionMap, fix.truePositionMap)
                assertTrue(horizontalErrors[index].isFinite())
            }
            println(
                ("SCENARIO|walkingWifi|%d Hz|rangeFixes|n=%d|horizontal error rms=%.3f m" +
                        "|p95=%.3f m|max=%.3f m").format(
                    rate, fixes.size, Metrics.rmse(horizontalErrors),
                    Metrics.percentile(horizontalErrors, 0.95), Metrics.maxError(horizontalErrors)
                )
            )
        }
    }

    @Test
    fun standard_radioTimestamps_lieWithinTimeSpanOfSamples() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)
            val span = scenario.samples.first().timestampNs..scenario.samples.last().timestampNs
            for (range in scenario.ranges) {
                assertTrue("$rate Hz: range", range.timestampNs in span)
                assertTrue("$rate Hz: range delivery", range.deliveryTimestampNs in span)
                assertTrue(range.deliveryTimestampNs >= range.timestampNs)
            }
            for (fix in scenario.rangeFixes + scenario.syntheticFixes) {
                assertTrue("$rate Hz: fix", fix.timestampNs in span)
                assertTrue("$rate Hz: fix delivery", fix.deliveryTimestampNs in span)
                assertTrue(fix.deliveryTimestampNs >= fix.timestampNs)
            }
        }
    }

    /**
     * The inertial samples are consistent with the truth: integrating them reproduces the walk.
     *
     * The bounds are those of the trapezoidal rule of [LocalPoseProcessor] for this trajectory
     * (see [horizontalBoundMeters] and [verticalBoundMeters]), which follow from the sample
     * period and the analytic trajectory, not from the output of the processor. The horizontal
     * one is dominated by a term linear in the period that is a limit of the trajectory model,
     * not of the processor: the curvature of the path is piecewise constant, so the centripetal
     * acceleration steps where an arc starts and ends, and no integration rule can place a step
     * that falls between two samples.
     */
    @Test
    fun standard_idealSensorsAndTrueAttitude_poseProcessorReproducesWalk() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
            val samples = scenario.samples
            val origin = samples.first().truth
            val processor = LocalPoseProcessor(
                initialVelocity = NEDVelocity(
                    origin.velocityEnu[1], origin.velocityEnu[0], -origin.velocityEnu[2]
                )
            )
            val estimatedNed = DoubleArray(3)
            val horizontal = DoubleArray(samples.size)
            var maxVertical = 0.0
            for ((index, sample) in samples.withIndex()) {
                processor.process(
                    ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude),
                    checkNotNull(sample.toSyncedAccelerometerGyroscope().accelerometerMeasurement),
                    sample.timestampNs
                )
                processor.getNedDisplacement(estimatedNed)
                val position = sample.truth.positionEnu
                val truthNed = doubleArrayOf(
                    position[1] - origin.positionEnu[1],
                    position[0] - origin.positionEnu[0],
                    -(position[2] - origin.positionEnu[2])
                )
                horizontal[index] = Metrics.horizontalError(estimatedNed, truthNed)
                maxVertical =
                    maxOf(maxVertical, abs(Metrics.verticalError(estimatedNed, truthNed)))
            }

            val horizontalBound = horizontalBoundMeters(scenario.trajectory, 1.0 / rate)
            val verticalBound = verticalBoundMeters(scenario.trajectory, 1.0 / rate)
            val max = Metrics.maxError(horizontal)
            println(
                ("SCENARIO|walkingWifi|%d Hz|LocalPoseProcessor trueAttitude idealSensors|n=%d" +
                        "|horizontal rms=%.6f m|p95=%.6f m|max=%.6f m|horizontal bound=%.6f m" +
                        "|vertical max=%.6f m|vertical bound=%.6f m").format(
                    rate, samples.size, Metrics.rmse(horizontal),
                    Metrics.percentile(horizontal, 0.95), max, horizontalBound, maxVertical,
                    verticalBound
                )
            )
            assertTrue(
                "$rate Hz: horizontal error $max m above $horizontalBound m",
                max < horizontalBound
            )
            assertTrue(
                "$rate Hz: vertical error $maxVertical m above $verticalBound m",
                maxVertical < verticalBound
            )
        }
    }

    @Test
    fun standard_recording_readsBackEqual() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate)

            // a recording holds one series of fixes (their timestamps must increase): the
            // range fixes go with the ranges they come from and the synthetic ones on their own
            val text = StringWriter()
            RecordingWriter(text, DEVICE_MODEL, rate).use { writer ->
                writer.writeFloorPlan(scenario.floorPlan)
                writer.writeSamples(scenario.samples)
                writer.writeRanges(scenario.ranges)
                writer.writeFixes(scenario.rangeFixes)
            }
            val recording = RecordingReader.read(StringReader(text.toString()))

            assertEquals(RecordingReader.SUPPORTED_FORMAT, recording.formatVersion)
            assertEquals(DEVICE_MODEL, recording.deviceModel)
            assertEquals(rate, recording.rateHz)

            val accessPoints = scenario.floorPlan.accessPoints
            assertEquals(accessPoints.size, recording.accessPoints.size)
            for ((index, accessPoint) in accessPoints.withIndex()) {
                val read = recording.accessPoints[index]
                assertEquals(accessPoint.id, read.id)
                assertArrayEquals(accessPoint.positionMap, read.positionMap, 0.0)
                assertEquals(accessPoint.positionStdMeters, read.positionStdMeters, 0.0)
            }

            assertEquals(EVENTS_PER_SAMPLE * scenario.samples.size, recording.events.size)
            for ((index, sample) in scenario.samples.withIndex()) {
                val expected = listOf(
                    RecordedSensorType.ACCELEROMETER to sample.accelerometer,
                    RecordedSensorType.MAGNETOMETER to sample.magnetometer,
                    RecordedSensorType.GRAVITY to sample.gravity,
                    RecordedSensorType.GYROSCOPE to sample.gyroscope
                )
                for ((offset, pair) in expected.withIndex()) {
                    val event = recording.events[EVENTS_PER_SAMPLE * index + offset]
                    assertEquals(pair.first, event.sensorType)
                    assertEquals(sample.timestampNs, event.timestampNs)
                    assertArrayEquals(pair.second, event.values, 0.0)
                }
            }

            assertEquals(scenario.ranges.size, recording.ranges.size)
            for ((index, range) in scenario.ranges.withIndex()) {
                val read = recording.ranges[index]
                assertEquals(range.accessPointId, read.accessPointId)
                assertEquals(range.timestampNs, read.timestampNs)
                assertEquals(range.deliveryTimestampNs, read.deliveryTimestampNs)
                assertEquals(range.distanceMeters, read.distanceMeters, 0.0)
                assertEquals(range.reportedStdMeters, read.stdMeters, 0.0)
            }
            assertFixesReadBack("$rate Hz, range fixes", scenario.rangeFixes, recording)

            val syntheticText = StringWriter()
            RecordingWriter(syntheticText, DEVICE_MODEL, rate).use { writer ->
                writer.writeFixes(scenario.syntheticFixes)
            }
            assertFixesReadBack(
                "$rate Hz, synthetic fixes", scenario.syntheticFixes,
                RecordingReader.read(StringReader(syntheticText.toString()))
            )
        }
    }

    /**
     * Asserts that the fixes of a recording are the measured part of [expected]. Only the upper
     * triangle of the covariance is stored, and the reader mirrors it.
     */
    private fun assertFixesReadBack(
        label: String,
        expected: List<SimulatedPositionFix>,
        recording: Recording
    ) {
        assertEquals("$label: count", expected.size, recording.fixes.size)
        for ((index, fix) in expected.withIndex()) {
            val read = recording.fixes[index]
            assertEquals(fix.timestampNs, read.timestampNs)
            assertEquals(fix.deliveryTimestampNs, read.deliveryTimestampNs)
            assertEquals(fix.floor, read.floor)
            assertArrayEquals(fix.positionMap, read.positionMap, 0.0)
            for (row in 0 until 3) {
                for (column in row until 3) {
                    val value = fix.covariance[3 * row + column]
                    assertEquals("$label: covariance", value, read.covariance[3 * row + column], 0.0)
                    assertEquals("$label: covariance", value, read.covariance[3 * column + row], 0.0)
                }
            }
        }
    }

    /** Asserts that two lists of ranges are equal field by field, truth included. */
    private fun assertRangesEqual(
        label: String,
        expected: List<SimulatedRange>,
        actual: List<SimulatedRange>
    ) {
        assertEquals("$label: range count", expected.size, actual.size)
        for ((index, range) in expected.withIndex()) {
            val other = actual[index]
            assertEquals(range.accessPointId, other.accessPointId)
            assertEquals(range.timestampNs, other.timestampNs)
            assertEquals(range.deliveryTimestampNs, other.deliveryTimestampNs)
            assertEquals(range.distanceMeters, other.distanceMeters, 0.0)
            assertEquals(range.reportedStdMeters, other.reportedStdMeters, 0.0)
            assertEquals(range.trueDistanceMeters, other.trueDistanceMeters, 0.0)
            assertEquals(range.nonLineOfSight, other.nonLineOfSight)
            assertEquals(range.outlier, other.outlier)
        }
    }

    /** Asserts that two lists of fixes are equal field by field, truth included. */
    private fun assertFixesEqual(
        label: String,
        expected: List<SimulatedPositionFix>,
        actual: List<SimulatedPositionFix>
    ) {
        assertEquals("$label: fix count", expected.size, actual.size)
        for ((index, fix) in expected.withIndex()) {
            val other = actual[index]
            assertEquals(fix.timestampNs, other.timestampNs)
            assertEquals(fix.deliveryTimestampNs, other.deliveryTimestampNs)
            assertArrayEquals(fix.positionMap, other.positionMap, 0.0)
            assertArrayEquals(fix.covariance, other.covariance, 0.0)
            assertEquals(fix.floor, other.floor)
            assertArrayEquals(fix.truePositionMap, other.truePositionMap, 0.0)
            assertEquals(fix.accessPointIds, other.accessPointIds)
        }
    }

    /** Asserts that the truth of a fix is the position of the trajectory at its timestamp. */
    private fun assertTruthOfFix(
        label: String,
        trajectory: WalkingTrajectory,
        fix: SimulatedPositionFix
    ) {
        val t = (fix.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * 1e-9
        // the map frame of the office is the ENU frame
        assertArrayEquals(
            "$label: truth of the fix", trajectory.truthAt(t).positionEnu, fix.truePositionMap,
            1e-9
        )
    }

    /**
     * Specific force along the true vertical, in m/s²: the accelerometer reading projected on
     * the up axis expressed in the device frame (`Rᵀ e_up`), so it does not depend on how the
     * device is tilted. At cruise it is `g + A_v (2π f)² cos(2π f t)` plus the sensor errors.
     */
    private fun verticalSpecificForce(sample: SimulatedSample): Double {
        val up = SensorStreamSimulator.rotateToDevice(
            sample.truth.attitude, doubleArrayOf(0.0, 0.0, 1.0)
        )
        return up[0] * sample.accelerometer[0] + up[1] * sample.accelerometer[1] +
                up[2] * sample.accelerometer[2]
    }

    /**
     * Frequency of the largest component of a signal, in Hz: the mean is removed and the
     * discrete Fourier transform is evaluated at its bins `m / T` (`T` the length of the signal
     * in seconds) between [MIN_SPECTRUM_HZ] and [MAX_SPECTRUM_HZ], which are below the Nyquist
     * frequency of every scenario rate.
     */
    private fun dominantFrequencyHz(signal: DoubleArray, rateHz: Int): Double {
        val mean = signal.average()
        val seconds = signal.size.toDouble() / rateHz
        var best = 0.0
        var bestPower = -1.0
        var bin = floor(MIN_SPECTRUM_HZ * seconds).toInt()
        while (bin / seconds <= MAX_SPECTRUM_HZ) {
            val frequency = bin / seconds
            var real = 0.0
            var imaginary = 0.0
            for ((index, value) in signal.withIndex()) {
                val angle = 2.0 * PI * frequency * index / rateHz
                real += (value - mean) * cos(angle)
                imaginary += (value - mean) * sin(angle)
            }
            val power = real * real + imaginary * imaginary
            if (power > bestPower) {
                bestPower = power
                best = frequency
            }
            bin++
        }
        return best
    }

    /**
     * Bound of the horizontal position error of the trapezoidal integration of the ideal
     * samples of the walk, at the end of it, for a sample period `dt`.
     *
     * Between the ends of the arcs the acceleration is smooth and the trapezoidal rule has the
     * Euler-Maclaurin error `dt²/12 (ȧ(t) − ȧ(0))` in velocity. Where an arc starts or ends
     * (`m_j` counts the change of curvature in units of `1 / R`: 1 at the end of an arc next to
     * a straight, 2 where a right arc follows a left one, 0 between two arcs to the same side) the centripetal
     * acceleration steps by up to `Δa = σ̇_max² / R` and its derivative by up to
     * `ΔJ = 2 σ̇_max σ̈_max / R + σ̇_max³ / R²`. A step that falls a fraction `θ` into a sample
     * interval leaves the velocity error `Δa dt (θ − 1/2)`, at most `Δa dt / 2`, which stays for
     * the rest of the walk, `T − t_j`. Adding the terms, with `S = Σ m_j (T − t_j)`,
     * `M = Σ m_j` and `a_max = σ̈_max + Δa`:
     *
     * ```
     * e ≤ dt · Δa S / 2 + dt²/12 · (4 a_max + ΔJ S + 4 Δa M) + q T² / 2
     * ```
     *
     * The first term is first order because of the steps (a limit of the piecewise constant
     * curvature of [WalkingTrajectory]). The second gathers the second order terms: twice
     * `2 a_max` for the smooth part (velocity and position integrals), the derivative steps and
     * the kinks of the velocity at the steps. The last one is the floor of the measurements,
     * see [quantisationAcceleration].
     *
     * Here `σ̇_max = V (1 + A_f k)` and `σ̈_max = 1.875 V / T_a · (1 + A_f k) + A_f k² V²` (the
     * peak of the ramp and the along-track oscillation), with `k = 2π / L`.
     *
     * @param trajectory the walk.
     * @param dt sample period, in seconds.
     * @return bound in meters.
     */
    private fun horizontalBoundMeters(trajectory: WalkingTrajectory, dt: Double): Double {
        val parameters = trajectory.parameters
        val speed = parameters.speedMetersPerSecond
        val k = 2.0 * PI / parameters.stepLengthMeters
        val gain = 1.0 + parameters.forwardAmplitudeMeters * k
        val maxRate = speed * gain
        val maxAcceleration = RAMP_PEAK * speed / parameters.accelerationSeconds * gain +
                parameters.forwardAmplitudeMeters * k * k * speed * speed
        val radius = WalkingWifiScenario.TURN_RADIUS_METERS
        val step = maxRate * maxRate / radius
        val derivativeStep = 2.0 * maxRate * maxAcceleration / radius +
                maxRate * maxRate * maxRate / (radius * radius)

        // ends of the arcs: the sign of the yaw rate (left, none, right) changes
        val duration = trajectory.durationSeconds
        var remaining = 0.0
        var multiplicity = 0
        var previous = 0
        val steps = (duration / SCAN_STEP_SECONDS).toInt()
        for (i in 0..steps) {
            val t = i * SCAN_STEP_SECONDS
            val yawRate = trajectory.angularRateDevice(t)[2]
            val sign = when {
                yawRate > YAW_RATE_THRESHOLD -> 1
                yawRate < -YAW_RATE_THRESHOLD -> -1
                else -> 0
            }
            if (sign != previous) {
                val m = abs(sign - previous)
                // the step is somewhere in the last scan interval: take its start
                remaining += m * (duration - t + SCAN_STEP_SECONDS)
                multiplicity += m
            }
            previous = sign
        }
        // every arc of the scenario was found: the two right turns follow each other with
        // the same curvature, so they are one arc
        assertEquals(2 * (WalkingWifiScenario.TURN_COUNT - 1), multiplicity)

        return dt * step * remaining / 2.0 +
                dt * dt / 12.0 * (4.0 * (maxAcceleration + step) + derivativeStep * remaining +
                4.0 * step * multiplicity) +
                quantisationAcceleration(trajectory) * duration * duration / 2.0
    }

    /**
     * Bound of the vertical position error of the trapezoidal integration of the ideal samples
     * of the walk for a sample period `dt`.
     *
     * The vertical acceleration `a_up = A_v k (s̈ sin φ + k ṡ² cos φ)` has no steps and starts
     * at zero with zero derivative, so the Euler-Maclaurin error of the double integration is
     * `dt²/12 · 2 a_up(t)`, at most `dt²/6 · a_up,max` with
     * `a_up,max = A_v k (1.875 V / T_a + k V²)`. The bound is twice that, for the higher order
     * terms, plus the floor of the measurements (see [quantisationAcceleration]):
     *
     * ```
     * e ≤ dt²/3 · a_up,max + q T² / 2
     * ```
     *
     * @param trajectory the walk.
     * @param dt sample period, in seconds.
     * @return bound in meters.
     */
    private fun verticalBoundMeters(trajectory: WalkingTrajectory, dt: Double): Double {
        val parameters = trajectory.parameters
        val speed = parameters.speedMetersPerSecond
        val k = 2.0 * PI / parameters.stepLengthMeters
        val maxAcceleration = parameters.verticalAmplitudeMeters * k *
                (RAMP_PEAK * speed / parameters.accelerationSeconds + k * speed * speed)
        val duration = trajectory.durationSeconds
        return dt * dt / 3.0 * maxAcceleration +
                quantisationAcceleration(trajectory) * duration * duration / 2.0
    }

    /**
     * Largest acceleration error `q` that the single precision of the measurements can cause, in
     * m/s². The library measurements hold `Float` values, as Android sensor events do, so each
     * axis of the specific force is rounded by up to half a unit in the last place of a value of
     * the size of gravity plus the largest acceleration of the walk; `q` is the norm of that
     * error on the three axes. If it did not change during the walk (it does not during the
     * stop) it would displace the position by `q T² / 2`, which does not depend on the rate.
     */
    private fun quantisationAcceleration(trajectory: WalkingTrajectory): Double {
        val parameters = trajectory.parameters
        val speed = parameters.speedMetersPerSecond
        val k = 2.0 * PI / parameters.stepLengthMeters
        val largest = SensorStreamSimulator.GRAVITY +
                (parameters.verticalAmplitudeMeters + parameters.forwardAmplitudeMeters) * k * k *
                speed * speed +
                RAMP_PEAK * speed / parameters.accelerationSeconds +
                speed * speed * 2.0 / WalkingWifiScenario.TURN_RADIUS_METERS
        return sqrt(3.0) * Math.ulp(largest.toFloat()) / 2.0
    }

    private companion object {
        /** Nanoseconds in one second. */
        const val NANOS_PER_SECOND = 1_000_000_000L

        /** Number of standard deviations of the statistical tolerances. */
        const val SIGMAS = 4.0

        /**
         * Probability of the bounds of the mean NEES of the synthetic fixes. It is high because
         * the scenario is one seeded realisation: the test must not depend on the luck of a
         * seed.
         */
        const val NEES_CONFIDENCE = 0.999

        /** Length of the path of the walk `55 + 6π`, in meters. */
        const val EXPECTED_PATH_LENGTH_METERS = 55.0 + 6.0 * PI

        /** Duration of the walk: two blocks with their ramps of 1 s and the stop of 5 s. */
        const val EXPECTED_DURATION_SECONDS = EXPECTED_PATH_LENGTH_METERS / 1.4 + 2.0 + 5.0

        /** East coordinate of the end of the walk, in meters. */
        const val EXPECTED_END_EAST_METERS = 5.0

        /** North coordinate of the end of the walk, in meters. */
        const val EXPECTED_END_NORTH_METERS = 2.0

        /** Distance the walk keeps from the walls of the office, in meters. */
        const val WALL_MARGIN_METERS = 1.9

        /** Step of the scans of the trajectory in time, in seconds. */
        const val SCAN_STEP_SECONDS = 0.001

        /** Yaw rate, in rad/s, above which the walker is taken to be on an arc. */
        const val YAW_RATE_THRESHOLD = 1e-9

        /** Start of the window used to measure the step frequency, in seconds: at cruise. */
        const val CRUISE_WINDOW_START_SECONDS = 2.0

        /** Length of the window used to measure the step frequency, in seconds. */
        const val CRUISE_WINDOW_SECONDS = 20.0

        /** Lowest frequency searched for the step frequency, in Hz. */
        const val MIN_SPECTRUM_HZ = 0.5

        /** Highest frequency searched for the step frequency, in Hz. */
        const val MAX_SPECTRUM_HZ = 10.0

        /** Peak of the derivative of the smootherstep ramp, `30 u² (1 − u)²` at `u = 1/2`. */
        const val RAMP_PEAK = 1.875

        /** Sensor events written per sample: accelerometer, magnetometer, gravity, gyroscope. */
        const val EVENTS_PER_SAMPLE = 4

        /** Device model written in the header of the recordings. */
        const val DEVICE_MODEL = "simulated"
    }
}
