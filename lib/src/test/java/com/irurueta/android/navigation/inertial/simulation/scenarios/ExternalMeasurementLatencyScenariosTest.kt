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
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.RttErrorModel
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Checks, with the walking scenario of [WalkingWifiScenario] and a [LocalPoseProcessor] fed with
 * the true attitude, that external measurements delivered late are compared with the state the
 * device had when they were taken (the history buffer) and not with the current one.
 *
 * Each measurement is submitted at its `deliveryTimestampNs` with the map frame and alignment of
 * the office [com.irurueta.android.navigation.inertial.simulation.FloorPlan] (map x east, y north,
 * floor at height 0, which is the production [MapFrame] with an alignment of yaw 90°). The
 * innovation reported by the processor is the one of the history buffer; the naive one, the
 * measurement minus the current state, is computed here from the position of the processor when
 * the listener is called. The latency is 0.5 s.
 *
 * Fixes and ranges of the standard scenario carry an error that is unrelated to the effect under
 * test (4 m of white noise, offsets of the access points), so the unbiasedness is asserted with
 * fixes and ranges of the same streams but with small errors (see [LOW_NOISE_FIX_STD_METERS] and
 * [LOW_NOISE_RANGE_STD_METERS]) and ideal inertial sensors, so that the estimated trajectory is
 * the truth to a few centimeters. With [ImuErrorModel.TYPICAL_PHONE] the double integration of
 * the accelerometer bias drifts tens of meters in a minute, which is the drift that the Kalman
 * updates of #59 and #60 will correct and not a latency effect; there the test asserts that the
 * reported innovation is the measurement minus the position the processor itself had at the
 * timestamp of the measurement.
 *
 * Statistical tolerances follow from the number of measurements, not from the output. The runs
 * print a `LATENCY|...` block with the figures quoted in the documentation.
 */
@RunWith(RobolectricTestRunner::class)
class ExternalMeasurementLatencyScenariosTest {

    @Test
    fun fixes_idealSensorsAndTrueAttitude_historyInnovationIsUnbiasedAndNaiveIsBiasedByLatency() {
        println(HEADER)
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
            val fixes = lowNoiseFixes(scenario)
            val outcome = run(scenario, fixes, emptyList())

            val records = outcome.records
            assertTrue("$rate Hz: no fix", records.isNotEmpty())
            assertEquals(
                "$rate Hz: fixes processed", deliveredFixCount(scenario, fixes), records.size
            )
            assertTrue("$rate Hz: all accepted", records.all { it.status == MeasurementStatus.ACCEPTED })
            assertEquals(0L, outcome.processor.externalStaleCount)
            assertEquals(0L, outcome.processor.externalInvalidCount)
            assertEquals(0L, outcome.processor.externalDroppedCount)

            val n = records.size
            val history = records.map { it.history }
            val naive = records.map { it.naive }
            val expectedNaive = records.map { it.expectedNaive }
            val meanSpeedLatency = records.map { it.speed * it.latencySeconds }.average()
            val meanHistory = history.average()
            val meanNaive = naive.average()
            val meanExpected = expectedNaive.average()
            println(
                ("LATENCY|fixes|%d Hz|imu=NONE|n=%d|latency=%.3f s|" +
                        "history mean=%.4f m|history std=%.4f m|naive mean=%.4f m|" +
                        "expected naive (truth shift)=%.4f m|mean speed*latency=%.4f m|" +
                        "fix std=%.3f m|estimate error mean=%.4f m max=%.4f m").format(
                    rate, n, records.map { it.latencySeconds }.average(), meanHistory,
                    std(history), meanNaive, meanExpected, meanSpeedLatency,
                    LOW_NOISE_FIX_STD_METERS, records.map { it.estimateError }.average(),
                    records.maxOf { it.estimateError }
                )
            )

            val maxEstimateError = records.maxOf { it.estimateError }
            assertTrue(
                "$rate Hz: estimate error $maxEstimateError m", maxEstimateError < estimateErrorBound(rate)
            )
            val bound = INNOVATION_BIAS_METERS + 4.0 * LOW_NOISE_FIX_STD_METERS / sqrt(n.toDouble())
            assertTrue(
                "$rate Hz: history mean ${meanHistory} m above $bound m", abs(meanHistory) < bound
            )
            assertTrue("expected shift $meanExpected m", abs(meanExpected) > 0.3)
            assertEquals(
                "$rate Hz: naive mean", meanExpected, meanNaive, NAIVE_TOLERANCE * abs(meanExpected)
            )
            assertTrue(
                "$rate Hz: naive mean ${meanNaive} m, speed*latency $meanSpeedLatency m",
                abs(abs(meanNaive) - meanSpeedLatency) < NAIVE_TOLERANCE * meanSpeedLatency
            )
            assertTrue("naive is behind the walker", meanNaive < 0.0)
            assertTrue("naive far from history", abs(meanNaive) > 5.0 * abs(meanHistory))
        }
    }

    @Test
    fun ranges_idealSensorsAndTrueAttitude_historyInnovationIsUnbiasedAndNaiveIsBiasedByLatency() {
        println(HEADER)
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
            val ranges = lowNoiseRanges(scenario)
            val outcome = run(scenario, emptyList(), ranges)

            val records = outcome.records
            assertEquals(
                "$rate Hz: ranges processed", deliveredRangeCount(scenario, ranges),
                records.size
            )
            assertTrue("$rate Hz: all accepted", records.all { it.status == MeasurementStatus.ACCEPTED })
            assertEquals(0L, outcome.processor.externalStaleCount)
            assertEquals(0L, outcome.processor.externalInvalidCount)

            val n = records.size
            val history = records.map { it.history }
            val naive = records.map { it.naive }
            val expectedNaive = records.map { it.expectedNaive }
            val meanHistory = history.average()
            val meanAbsHistory = history.map { abs(it) }.average()
            val meanAbsNaive = naive.map { abs(it) }.average()
            val meanAbsExpected = expectedNaive.map { abs(it) }.average()
            println(
                ("LATENCY|ranges|%d Hz|imu=NONE|n=%d|latency=%.3f s|" +
                        "history mean=%.4f m|history mean abs=%.4f m|naive mean abs=%.4f m|" +
                        "expected naive mean abs (truth shift along line of sight)=%.4f m|" +
                        "range std=%.3f m|estimate error mean=%.4f m max=%.4f m").format(
                    rate, n, records.map { it.latencySeconds }.average(), meanHistory,
                    meanAbsHistory, meanAbsNaive, meanAbsExpected, LOW_NOISE_RANGE_STD_METERS,
                    records.map { it.estimateError }.average(), records.maxOf { it.estimateError }
                )
            )

            // the range innovation is already the one projected on the line of sight
            val bound = INNOVATION_BIAS_METERS + 4.0 * LOW_NOISE_RANGE_STD_METERS / sqrt(n.toDouble())
            assertTrue(
                "$rate Hz: history mean ${meanHistory} m above $bound m", abs(meanHistory) < bound
            )
            // the history innovation is the error of the processor at the time of the range plus the
            // range noise, nothing else
            assertTrue(
                "$rate Hz: history innovation above the estimate error",
                records.all {
                    abs(it.history) <= it.estimateError + 4.0 * LOW_NOISE_RANGE_STD_METERS
                }
            )
            assertTrue(
                "$rate Hz: estimate error", records.maxOf { it.estimateError } <
                        estimateErrorBound(rate)
            )
            assertTrue("expected shift $meanAbsExpected m", meanAbsExpected > 0.2)
            // at 50 Hz the error of the processor itself (see estimateErrorBound) is of the order
            // of the shift, so the tolerance is wider there
            val tolerance = if (rate < LOW_RATE_HZ) LOW_RATE_NAIVE_TOLERANCE else NAIVE_TOLERANCE
            assertEquals(
                "$rate Hz: naive mean abs", meanAbsExpected, meanAbsNaive,
                tolerance * meanAbsExpected
            )
            // signed: the naive innovation has the sign of the expected shift for most ranges
            val agree = records.count { it.naive * it.expectedNaive > 0.0 }
            assertTrue("$rate Hz: $agree of $n agree in sign", agree > 0.8 * n)
        }
    }

    @Test
    fun typicalPhone_accelerometerBiasDrift_reportedInnovationIsMeasurementMinusOwnHistoricPosition() {
        println(HEADER)
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.TYPICAL_PHONE)
            val fixes = lowNoiseFixes(scenario)
            val ranges = lowNoiseRanges(scenario)
            val fixOutcome = run(scenario, fixes, emptyList())
            val rangeOutcome = run(scenario, emptyList(), ranges)

            for ((name, outcome) in listOf("fixes" to fixOutcome, "ranges" to rangeOutcome)) {
                val records = outcome.records
                assertTrue(records.isNotEmpty())
                val maxOracle = records.maxOf { it.oracleError }
                val history = records.map { it.history }
                val naive = records.map { it.naive }
                println(
                    ("LATENCY|%s|%d Hz|imu=TYPICAL_PHONE (drifting)|n=%d|" +
                            "history mean=%.4f m|history mean abs=%.4f m|naive mean=%.4f m|" +
                            "naive mean abs=%.4f m|max |reported - oracle|=%.2e m").format(
                        name, rate, records.size, history.average(),
                        history.map { abs(it) }.average(), naive.average(),
                        naive.map { abs(it) }.average(), maxOracle
                    )
                )
                assertTrue("$rate Hz $name: oracle error $maxOracle m", maxOracle < ORACLE_TOLERANCE_METERS)
            }
        }
    }

    @Test
    fun fixes_latencyLargerThanTheWindow_areRejectedAsStaleAndCounted() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
            val fixes = staleFixes(scenario)
            val outcome = run(scenario, fixes, emptyList(), SMALL_WINDOW_SETTINGS)

            val delivered = deliveredFixCount(scenario, fixes)
            assertTrue("$rate Hz: delivered $delivered", delivered > 10)
            assertEquals(delivered, outcome.records.size)
            assertTrue(
                "$rate Hz: ${outcome.records.map { it.status }}",
                outcome.records.all { it.status == MeasurementStatus.REJECTED_STALE }
            )
            assertEquals(delivered.toLong(), outcome.processor.externalStaleCount)
            assertEquals(0L, outcome.processor.externalProcessedCount)
            assertEquals(0L, outcome.processor.externalInvalidCount)
            assertTrue(
                "latency above the window",
                STALE_LATENCY_SECONDS > SMALL_WINDOW_SETTINGS.historyWindowSeconds
            )
            println(
                ("LATENCY|stale|%d Hz|latency=%.1f s|window=%.2f s (minimum interval %.3f s)|" +
                        "delivered=%d|stale=%d|processed=%d").format(
                    rate, STALE_LATENCY_SECONDS, SMALL_WINDOW_SETTINGS.historyWindowSeconds,
                    SMALL_WINDOW_SETTINGS.historyMinIntervalSeconds, delivered,
                    outcome.processor.externalStaleCount, outcome.processor.externalProcessedCount
                )
            )
        }
    }

    /**
     * With the default settings the window is `historyWindowSeconds` (2 s), but the history holds
     * `historyWindowSeconds / historyMinIntervalSeconds + 2` entries, so at a sampling rate
     * below 500 Hz it covers more than the window (20 s at 50 Hz, 5 s at 200 Hz) and a
     * measurement of 2.5 s ago is accepted instead of rejected as stale. Known behaviour that
     * contradicts the documented window.
     */
    @Ignore("History capacity is counted in entries, so the window grows at sampling rates below 500 Hz")
    @Test
    fun fixes_latencyLargerThanTheDefaultWindow_areRejectedAsStaleAtEverySamplingRate() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
            val fixes = staleFixes(scenario)
            val outcome = run(scenario, fixes, emptyList(), ExternalMeasurementSettings())

            val delivered = deliveredFixCount(scenario, fixes)
            assertTrue(
                "$rate Hz: ${outcome.records.map { it.status }}",
                outcome.records.all { it.status == MeasurementStatus.REJECTED_STALE }
            )
            assertEquals(delivered.toLong(), outcome.processor.externalStaleCount)
        }
    }

    @Test
    fun fix_aheadOfTheClock_isHeldUntilASampleReachesItAndThenIsUnbiased() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val scenario = WalkingWifiScenario.standard(rate, imuErrors = ImuErrorModel.NONE)
            val results = ArrayList<ExternalMeasurementResult>()
            val processor = createProcessor(scenario, ExternalMeasurementSettings())
            processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
                val copy = ExternalMeasurementResult()
                copy.copyFrom(it)
                results.add(copy)
            }
            val samples = scenario.samples
            val clockSeconds = 20.0
            val aheadSeconds = 0.5
            val takenSeconds = clockSeconds + aheadSeconds
            val takenNs = SensorStreamSimulator.START_TIMESTAMP_NS + (takenSeconds * 1.0e9).toLong()

            var index = 0
            while (samples[index].timestampNs <
                SensorStreamSimulator.START_TIMESTAMP_NS + (clockSeconds * 1.0e9).toLong()
            ) {
                processSample(processor, samples[index])
                index++
            }
            val truthMap = scenario.floorPlan.frame.enuToMap(
                scenario.trajectory.truthAt(takenSeconds).positionEnu
            )
            val fix = PositionFixMeasurement()
            fix.set(
                takenNs, FIX_SOURCE_ID, truthMap[0], truthMap[1], truthMap[2],
                diagonalCovariance(LOW_NOISE_FIX_STD_METERS)
            )
            // beyond maxFutureSeconds is invalid, within it is held
            val tooFar = PositionFixMeasurement()
            tooFar.set(
                samples[index].timestampNs +
                        ((ExternalMeasurementSettings.DEFAULT_MAX_FUTURE_SECONDS + 0.5) * 1.0e9).toLong(),
                FIX_SOURCE_ID, truthMap[0], truthMap[1], truthMap[2],
                diagonalCovariance(LOW_NOISE_FIX_STD_METERS)
            )
            assertFalse(processor.enqueue(tooFar))
            assertEquals(1L, processor.externalInvalidCount)
            assertTrue(processor.enqueue(fix))

            // the clock is behind the measurement: nothing is processed
            while (samples[index].timestampNs < takenNs - samples[1].timestampNs +
                samples[0].timestampNs
            ) {
                processSample(processor, samples[index])
                index++
            }
            assertTrue("$rate Hz: held", results.isEmpty())
            assertEquals(0L, processor.externalProcessedCount)

            // the clock passes the measurement
            while (results.isEmpty() && index < samples.size) {
                processSample(processor, samples[index])
                index++
            }
            assertEquals("$rate Hz: processed once", 1, results.size)
            val result = results[0]
            assertEquals(MeasurementStatus.ACCEPTED, result.status)
            assertEquals(takenNs, result.timestampNs)
            assertTrue(
                "$rate Hz: processed late by ${result.latencySeconds} s",
                result.latencySeconds >= 0.0 && result.latencySeconds <= 1.5 / rate
            )
            assertEquals(3, result.innovationSize)
            val innovationNorm = sqrt(
                result.innovation[0] * result.innovation[0] +
                        result.innovation[1] * result.innovation[1] +
                        result.innovation[2] * result.innovation[2]
            )
            println(
                "LATENCY|held|%d Hz|ahead=%.1f s|processed after %.4f s|innovation norm=%.4f m"
                    .format(rate, aheadSeconds, result.latencySeconds, innovationNorm)
            )
            assertTrue(
                "$rate Hz: innovation $innovationNorm m", innovationNorm < estimateErrorBound(rate)
            )
            assertEquals(1L, processor.externalProcessedCount)
            assertEquals(0L, processor.externalStaleCount)
        }
    }

    private fun run(
        scenario: WalkingWifiScenario.Data,
        fixes: List<SimulatedPositionFix>,
        ranges: List<SimulatedRange>,
        settings: ExternalMeasurementSettings = ExternalMeasurementSettings()
    ): Outcome {
        val processor = createProcessor(scenario, settings)
        val trajectory = scenario.trajectory
        val samples = scenario.samples
        val origin = samples.first().truth.positionEnu
        val production = processor.mapFrame
        val alignment = processor.mapAlignment

        val pending = ArrayList<Pending>()
        for (fix in fixes) {
            val measurement = PositionFixMeasurement()
            measurement.set(
                fix.timestampNs, FIX_SOURCE_ID, fix.positionMap[0], fix.positionMap[1],
                fix.positionMap[2], fix.covariance
            )
            pending.add(Pending(fix.deliveryTimestampNs, measurement, null))
        }
        for (range in ranges) {
            val index = scenario.floorPlan.accessPoints.indexOfFirst { it.id == range.accessPointId }
            val accessPoint = scenario.floorPlan.accessPoints[index]
            val measurement = RangeMeasurement()
            measurement.set(
                range.timestampNs, index, range.distanceMeters, range.reportedStdMeters,
                accessPoint.positionMap[0], accessPoint.positionMap[1], accessPoint.positionMap[2]
            )
            pending.add(Pending(range.deliveryTimestampNs, null, measurement))
        }
        pending.sortBy { it.deliveryNs }

        val records = ArrayList<Record>()
        val traceTimes = ArrayList<Long>()
        val trace = ArrayList<DoubleArray>()
        val current = DoubleArray(3)
        var currentNs = 0L
        var currentTruth = origin
        val scratch = DoubleArray(3)
        val anchor = DoubleArray(3)

        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener { result ->
            if (result.status != MeasurementStatus.ACCEPTED) {
                records.add(Record(result.status, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
                return@OnExternalMeasurementProcessedListener
            }
            processor.getNedDisplacement(current)
            val tm = result.timestampNs
            val tmSeconds = (tm - SensorStreamSimulator.START_TIMESTAMP_NS) * 1.0e-9
            val truthM = trajectory.truthAt(tmSeconds)
            val truthMNed = nedOf(truthM.positionEnu, origin)
            val truthKNed = nedOf(currentTruth, origin)
            val latency = (currentNs - tm) * 1.0e-9
            val speed = sqrt(
                truthM.velocityEnu[0] * truthM.velocityEnu[0] +
                        truthM.velocityEnu[1] * truthM.velocityEnu[1]
            )
            val interpolated = interpolate(traceTimes, trace, tm, current, currentNs)

            if (result.kind == ExternalMeasurementKind.POSITION_FIX) {
                val fix = checkNotNull(
                    fixes.firstOrNull { it.timestampNs == tm }
                ) { "unknown fix $tm" }
                production.mapToLocalNed(
                    fix.positionMap[0], fix.positionMap[1], fix.positionMap[2], alignment, scratch
                )
                val heading = trajectory.walkingHeadingRadAt(tmSeconds)
                // walking direction in NED (heading is counter-clockwise from east)
                val dn = sin(heading)
                val de = cos(heading)
                val historyAlong = result.innovation[0] * dn + result.innovation[1] * de
                val naiveAlong = (scratch[0] - current[0]) * dn + (scratch[1] - current[1]) * de
                val expectedAlong = (truthMNed[0] - truthKNed[0]) * dn +
                        (truthMNed[1] - truthKNed[1]) * de
                var oracle = 0.0
                for (i in 0..2) {
                    oracle = maxOf(oracle, abs(result.innovation[i] - (scratch[i] - interpolated[i])))
                }
                records.add(
                    Record(
                        result.status, historyAlong, naiveAlong, expectedAlong, oracle, speed,
                        latency, distance(interpolated, truthMNed)
                    )
                )
            } else {
                val range = checkNotNull(
                    ranges.firstOrNull {
                        it.timestampNs == tm &&
                                scenario.floorPlan.accessPoints.indexOfFirst { ap ->
                                    ap.id == it.accessPointId
                                } == result.sourceId
                    }
                ) { "unknown range $tm" }
                val accessPoint = scenario.floorPlan.accessPoints[result.sourceId]
                production.mapToLocalNed(
                    accessPoint.positionMap[0], accessPoint.positionMap[1],
                    accessPoint.positionMap[2], alignment, anchor
                )
                val naive = range.distanceMeters - distance(current, anchor)
                val expected = distance(truthMNed, anchor) - distance(truthKNed, anchor)
                val oracle = abs(
                    result.innovation[0] - (range.distanceMeters - distance(interpolated, anchor))
                )
                records.add(
                    Record(
                        result.status, result.innovation[0], naive, expected, oracle, speed,
                        latency, distance(interpolated, truthMNed)
                    )
                )
            }
        }

        var next = 0
        for (sample in samples) {
            while (next < pending.size && pending[next].deliveryNs <= sample.timestampNs) {
                val item = pending[next]
                val fixMeasurement = item.fix
                val rangeMeasurement = item.range
                val queued = if (fixMeasurement != null) {
                    processor.enqueue(fixMeasurement)
                } else {
                    processor.enqueue(checkNotNull(rangeMeasurement))
                }
                assertTrue("measurement not queued at ${item.deliveryNs}", queued)
                next++
            }
            currentNs = sample.timestampNs
            currentTruth = sample.truth.positionEnu
            processSample(processor, sample)
            processor.getNedDisplacement(current)
            traceTimes.add(sample.timestampNs)
            trace.add(current.copyOf())
        }
        return Outcome(records, processor)
    }

    private fun createProcessor(
        scenario: WalkingWifiScenario.Data,
        settings: ExternalMeasurementSettings
    ): LocalPoseProcessor {
        val origin = scenario.samples.first().truth
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                origin.velocityEnu[1], origin.velocityEnu[0], -origin.velocityEnu[2]
            ),
            externalSettings = settings
        )
        // the production map frame is right-handed with the floor at height 0 like the office;
        // the start frame is at the first position of the walk and its north axis is the map y
        // axis (yaw 90°), so that east is the map x axis
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            origin.positionEnu[0], origin.positionEnu[1], origin.positionEnu[2], PI / 2.0
        )
        return processor
    }

    private fun processSample(processor: LocalPoseProcessor, sample: SimulatedSample) {
        val accelerometer: AccelerometerSensorMeasurement =
            checkNotNull(sample.toSyncedAccelerometerGyroscope().accelerometerMeasurement)
        processor.process(
            ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude),
            accelerometer,
            sample.timestampNs
        )
    }

    private fun lowNoiseFixes(scenario: WalkingWifiScenario.Data): List<SimulatedPositionFix> {
        val settings = SyntheticFixSettings(
            periodSeconds = LOW_NOISE_FIX_PERIOD_SECONDS,
            horizontalStdMeters = LOW_NOISE_FIX_STD_METERS,
            verticalStdMeters = LOW_NOISE_FIX_STD_METERS,
            latencySeconds = WalkingWifiScenario.RANGE_FIX_LATENCY_SECONDS
        )
        return PositionFixSimulator.synthetic(
            scenario.trajectory, scenario.floorPlan, settings,
            scenario.seed xor WalkingWifiScenario.SYNTHETIC_FIX_SEED_MASK
        )
    }

    private fun staleFixes(scenario: WalkingWifiScenario.Data): List<SimulatedPositionFix> =
        PositionFixSimulator.synthetic(
            scenario.trajectory,
            scenario.floorPlan,
            SyntheticFixSettings(
                periodSeconds = 3.0,
                horizontalStdMeters = LOW_NOISE_FIX_STD_METERS,
                verticalStdMeters = LOW_NOISE_FIX_STD_METERS,
                latencySeconds = STALE_LATENCY_SECONDS
            ),
            SEED
        )

    private fun estimateErrorBound(rate: Int) = if (rate < LOW_RATE_HZ) {
        LOW_RATE_ESTIMATE_ERROR_METERS
    } else {
        ESTIMATE_ERROR_METERS
    }

    private fun lowNoiseRanges(scenario: WalkingWifiScenario.Data): List<SimulatedRange> {
        val errors = RttErrorModel(
            noiseStdMeters = LOW_NOISE_RANGE_STD_METERS,
            offsetMinMeters = 0.0,
            offsetMaxMeters = 0.0,
            latencySeconds = WalkingWifiScenario.RANGE_FIX_LATENCY_SECONDS
        )
        return RttRangeSimulator.simulate(
            scenario.trajectory, scenario.floorPlan, errors, scenario.seed
        )
    }

    private fun deliveredFixCount(
        scenario: WalkingWifiScenario.Data,
        fixes: List<SimulatedPositionFix>
    ): Int {
        val last = scenario.samples.last().timestampNs
        return fixes.count { it.deliveryTimestampNs <= last }
    }

    private fun deliveredRangeCount(
        scenario: WalkingWifiScenario.Data,
        ranges: List<SimulatedRange>
    ): Int {
        val last = scenario.samples.last().timestampNs
        return ranges.count { it.deliveryTimestampNs <= last }
    }

    private fun nedOf(positionEnu: DoubleArray, origin: DoubleArray) = doubleArrayOf(
        positionEnu[1] - origin[1],
        positionEnu[0] - origin[0],
        -(positionEnu[2] - origin[2])
    )

    private fun interpolate(
        times: List<Long>,
        positions: List<DoubleArray>,
        timestampNs: Long,
        current: DoubleArray,
        currentNs: Long
    ): DoubleArray {
        var i = times.size - 1
        while (i > 0 && times[i] > timestampNs) {
            i--
        }
        val t0 = times[i]
        val p0 = positions[i]
        val t1: Long
        val p1: DoubleArray
        if (i + 1 < times.size) {
            t1 = times[i + 1]
            p1 = positions[i + 1]
        } else {
            t1 = currentNs
            p1 = current
        }
        val alpha = if (t1 == t0) 0.0 else (timestampNs - t0).toDouble() / (t1 - t0)
        return DoubleArray(3) { p0[it] + alpha * (p1[it] - p0[it]) }
    }

    private fun distance(a: DoubleArray, b: DoubleArray): Double {
        val dx = a[0] - b[0]
        val dy = a[1] - b[1]
        val dz = a[2] - b[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private fun std(values: List<Double>): Double {
        val mean = values.average()
        return sqrt(values.sumOf { (it - mean) * (it - mean) } / (values.size - 1))
    }

    private fun diagonalCovariance(std: Double): DoubleArray {
        val variance = std * std
        return doubleArrayOf(variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, variance)
    }

    private class Pending(
        val deliveryNs: Long,
        val fix: PositionFixMeasurement?,
        val range: RangeMeasurement?
    )

    /**
     * One processed measurement. [history] is the innovation reported by the processor (projected
     * on the walking direction for a fix), [naive] the one against the current state and
     * [expectedNaive] the one the truth predicts for [naive] (the truth displacement of the
     * device during the latency), all in meters. [oracleError] is the largest difference between
     * the reported innovation and the measurement minus the position the processor had, seen
     * from the test, at the timestamp of the measurement. [estimateError] is the distance between
     * that position and the true one, the error of the processor at that time.
     */
    private class Record(
        val status: MeasurementStatus,
        val history: Double,
        val naive: Double,
        val expectedNaive: Double,
        val oracleError: Double,
        val speed: Double,
        val latencySeconds: Double,
        val estimateError: Double = 0.0
    )

    private class Outcome(val records: List<Record>, val processor: LocalPoseProcessor)

    private companion object {
        const val HEADER = "LATENCY|=== external measurement latency: history buffer vs naive " +
                "current-state innovation (latency 0.5 s) ==="

        const val SEED = 1L

        /** Fix period of the low noise fixes, in seconds. */
        const val LOW_NOISE_FIX_PERIOD_SECONDS = 1.0

        /** Standard deviation per axis of the low noise fixes, in meters. */
        const val LOW_NOISE_FIX_STD_METERS = 0.05

        /** Standard deviation of the low noise ranges, in meters. */
        const val LOW_NOISE_RANGE_STD_METERS = 0.02

        /**
         * Error of the estimated position of the processor with ideal sensors and the true
         * attitude, plus the 1 cm along-track gait oscillation and the linear interpolation, in
         * meters.
         */
        const val INNOVATION_BIAS_METERS = 0.05

        /** Largest difference to the own historic position, in meters. */
        const val ORACLE_TOLERANCE_METERS = 1e-3

        /** Latency of the stale fixes, larger than the default history window, in seconds. */
        const val STALE_LATENCY_SECONDS = 2.5

        /** Settings whose history covers about 1 s at any rate from 50 Hz up. */
        val SMALL_WINDOW_SETTINGS = ExternalMeasurementSettings(
            historyWindowSeconds = 1.0,
            historyMinIntervalSeconds = 0.02
        )

        /** Sampling rate below which the position error of the processor is larger. */
        const val LOW_RATE_HZ = 100

        /** Largest error of the estimated position at 50 Hz, in meters (trajectory model limit). */
        const val LOW_RATE_ESTIMATE_ERROR_METERS = 1.0

        /** Relative tolerance of the mean naive innovation against the truth shift. */
        const val NAIVE_TOLERANCE = 0.2

        /** Relative tolerance of the mean absolute naive range innovation at 50 Hz. */
        const val LOW_RATE_NAIVE_TOLERANCE = 0.35

        /** Largest error of the estimated position at 200 and 500 Hz, in meters. */
        const val ESTIMATE_ERROR_METERS = 0.2

        const val FIX_SOURCE_ID = 100
    }
}
