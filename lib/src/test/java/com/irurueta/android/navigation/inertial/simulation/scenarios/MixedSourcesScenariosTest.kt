/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixCounts
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixGateAction
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixProfileSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeProfileSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.processors.pose.RecordingReinitialisationListener
import com.irurueta.android.navigation.inertial.simulation.PowerToRangeAdapter
import com.irurueta.android.navigation.inertial.simulation.ReceivedPowerSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * One run of the walk of [IndoorOutdoorScenario] that mixes every kind of external measurement
 * (#117), to check that the counters tell the sources apart:
 *
 * - ranges like those of Wi-Fi RTT (range profile 0);
 * - ranges converted from received power with [PowerToRangeAdapter] (range profile
 *   [POWER_PROFILE]), of the same located points;
 * - position fixes solved from the ranges, of one source and position profile
 *   ([RANGE_FIX_PROFILE], gate `INFLATE` and a longer minimum interval);
 * - global (geodetic) fixes of another source and profile ([GLOBAL_PROFILE]) on the
 *   geo-referenced map.
 *
 * Outliers are added so that every counter is not zero: some range fixes are displaced (inflated),
 * a run of far global fixes in the gap re-initialises the position, some ranges are too long
 * (rejected or inflated) and a burst of them re-initialises the covariance; ranges to a point
 * closer than [PoseFilterSettings.minRangeDistanceMeters] are ignored. This is not an accuracy
 * scenario: the run is the true attitude at [RATE_HZ] with seed 1 and no error is asserted.
 *
 * The processor has no count of applied ranges, so the counters are compared with the results that
 * [OnExternalMeasurementProcessedListener] reports for each submitted measurement.
 */
class MixedSourcesScenariosTest {

    @Test
    fun mixedSources_rejectingRanges_countsEverySourceApart() {
        val run = run(PositionFixGateAction.REJECT)
        val processor = run.processor

        assertPositionFixCounts(run)
        assertRangeCounts(run)
        assertTrue("rejected ranges", processor.rejectedRangeCount > 0)
        assertEquals("inflated ranges", 0, processor.inflatedRangeCount)
        assertTrue("ignored ranges", processor.ignoredRangeCount > 0)
        assertTrue("re-initialised ranges", processor.rangeReinitialisationCount > 0)
    }

    @Test
    fun mixedSources_inflatingRanges_countsInflatedAndRejectsNone() {
        val run = run(PositionFixGateAction.INFLATE)
        val processor = run.processor

        assertPositionFixCounts(run)
        assertRangeCounts(run)
        assertEquals("rejected ranges", 0, processor.rejectedRangeCount)
        assertTrue("inflated ranges", processor.inflatedRangeCount > 0)
        assertTrue("ignored ranges", processor.ignoredRangeCount > 0)
        assertEquals("re-initialised ranges", 0, processor.rangeReinitialisationCount)
    }

    /**
     * Checks the counts of each position profile against the submitted fixes and the listener, and
     * their sum against the totals of the processor.
     *
     * @param run run.
     */
    private fun assertPositionFixCounts(run: Run) {
        val processor = run.processor
        val counts = (0..GLOBAL_PROFILE).map { profile ->
            PositionFixCounts().also {
                assertTrue(processor.getPositionFixCounts(profile, it))
            }
        }
        assertFalse(processor.getPositionFixCounts(GLOBAL_PROFILE + 1, PositionFixCounts()))

        for ((profile, count) in counts.withIndex()) {
            val name = "position profile $profile"
            val submitted = run.submitted[Key(ExternalMeasurementKind.POSITION_FIX, profile)] ?: 0
            val applied = run.applied[Key(ExternalMeasurementKind.POSITION_FIX, profile)] ?: 0
            assertEquals(
                "$name: every fix counted once", submitted,
                count.applied + count.skipped + count.rejected + count.reinitialisations
            )
            // the fix that re-initialises the position is reported as an applied update
            assertEquals("$name: applied", applied, count.applied + count.reinitialisations)
            assertEquals(
                "$name: re-initialisations",
                run.reinitialisations.positions.count { it[PROFILE_ARGUMENT].toInt() == profile },
                count.reinitialisations
            )
            assertTrue("$name: inflated", count.inflated <= count.applied)
        }
        assertEquals(0, counts[0].applied + counts[0].skipped + counts[0].rejected)
        assertTrue(counts[RANGE_FIX_PROFILE].applied > 0)
        assertTrue(counts[RANGE_FIX_PROFILE].skipped > 0)
        assertTrue(counts[RANGE_FIX_PROFILE].inflated > 0)
        assertEquals(0, counts[RANGE_FIX_PROFILE].rejected)
        assertTrue(counts[GLOBAL_PROFILE].applied > 0)
        assertTrue(counts[GLOBAL_PROFILE].rejected > 0)
        assertEquals(0, counts[GLOBAL_PROFILE].inflated)
        assertTrue(counts[GLOBAL_PROFILE].reinitialisations > 0)

        assertEquals(processor.appliedFixCount, counts.sumOf { it.applied })
        assertEquals(processor.skippedFixCount, counts.sumOf { it.skipped })
        assertEquals(processor.rejectedFixCount, counts.sumOf { it.rejected })
        assertEquals(processor.inflatedFixCount, counts.sumOf { it.inflated })
        assertEquals(processor.reinitialisationCount, counts.sumOf { it.reinitialisations })
    }

    /**
     * Checks the range counters of the processor against the results of the listener.
     *
     * @param run run.
     */
    private fun assertRangeCounts(run: Run) {
        val processor = run.processor
        var submitted = 0
        var applied = 0
        for (profile in listOf(0, POWER_PROFILE)) {
            val key = Key(ExternalMeasurementKind.RANGE, profile)
            assertTrue("ranges of profile $profile", (run.submitted[key] ?: 0) > 0)
            assertTrue("applied ranges of profile $profile", (run.applied[key] ?: 0) > 0)
            submitted += run.submitted[key] ?: 0
            applied += run.applied[key] ?: 0
        }
        assertEquals(
            "ranges not applied",
            submitted - applied,
            processor.rejectedRangeCount + processor.ignoredRangeCount
        )
        assertTrue(processor.inflatedRangeCount <= applied)
        assertEquals(run.reinitialisations.ranges.size, processor.rangeReinitialisationCount)
    }

    /**
     * Runs the walk with every source.
     *
     * @param rangeGateAction what the filter does with a range that fails the gate.
     * @return the processor, what was submitted and what the listeners reported.
     */
    private fun run(rangeGateAction: PositionFixGateAction): Run {
        val data = IndoorOutdoorScenario.standard(RATE_HZ, SEED)
        val processorFrame = MapFrame(geoReference = data.geoReference)
        val pending = pending(data, processorFrame)

        val start = data.samples.first().truth
        val startMap = data.floorPlan.frame.enuToMap(start.positionEnu)
        val velocity = start.velocityEnu
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(velocity[1], velocity[0], -velocity[2]),
            filterSettings = PoseFilterSettings(
                rangeUpdateMode = RangeUpdateMode.BOTH,
                rangeGateAction = rangeGateAction,
                minRangeDistanceMeters = MIN_RANGE_DISTANCE_METERS,
                rangeProfiles = listOf(
                    RangeProfileSettings(
                        rangeNoiseInflation = 10.0,
                        positiveRangeInnovationInflation = 6.0
                    )
                ),
                positionFixProfiles = listOf(
                    PositionFixProfileSettings(
                        positionFixGateAction = PositionFixGateAction.INFLATE,
                        minPositionFixIntervalSeconds = 4.0
                    ),
                    PositionFixProfileSettings()
                )
            ),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = processorFrame
        processor.mapAlignment.set(
            startMap[0], startMap[1], startMap[2], HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val run = Run(processor)
        processor.reinitialisationListener = run.reinitialisations
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener { result ->
            assertEquals(MeasurementStatus.ACCEPTED, result.status)
            val key = Key(result.kind, result.profile)
            if (result.updateApplied) {
                run.applied[key] = (run.applied[key] ?: 0) + 1
            }
            run.processed[key] = (run.processed[key] ?: 0) + 1
        }

        val attitudes =
            HandoverRunFixture.attitudes(data.samples, HeadingAidingFixture.Source.TRUE)
        var next = 0
        for ((i, sample) in data.samples.withIndex()) {
            while (next < pending.size && pending[next].deliveryNs <= sample.timestampNs) {
                val item = pending[next]
                val queued = when {
                    item.fix != null -> processor.enqueue(item.fix)
                    item.global != null -> processor.enqueue(item.global)
                    else -> processor.enqueue(checkNotNull(item.range))
                }
                assertTrue(queued)
                val key = item.key
                run.submitted[key] = (run.submitted[key] ?: 0) + 1
                next++
            }
            val synced = sample.toSyncedAccelerometerGyroscope()
            processor.process(
                checkNotNull(attitudes[i]),
                checkNotNull(synced.accelerometerMeasurement),
                checkNotNull(synced.gyroscopeMeasurement),
                sample.timestampNs
            )
        }
        assertEquals("processed", run.submitted, run.processed)
        assertEquals(0, processor.filterFaultCount)
        return run
    }

    /**
     * Builds every measurement of the run, with its outliers, ordered by delivery time. Those that
     * would be delivered after the last sample, or are older than the first one, are not kept.
     *
     * @param data run of the scenario.
     * @param frame geo-referenced map frame of the processor.
     * @return measurements to submit.
     */
    private fun pending(data: IndoorOutdoorScenario.Data, frame: MapFrame): List<Pending> {
        val result = ArrayList<Pending>()
        val first = SensorStreamSimulator.START_TIMESTAMP_NS

        // ranges like RTT, some of them much too long
        data.ranges.forEachIndexed { i, range ->
            val measurement = ExternalRunFixture.rangeOf(range, data.floorPlan)
            if (i % RANGE_OUTLIER_PERIOD == 0) {
                lengthen(measurement)
            }
            result.add(Pending(range.deliveryTimestampNs, range = measurement))
        }
        // a burst of long ranges to several points, which re-initialises the covariance
        val burst = data.ranges.filter { data.secondsOf(it.timestampNs) >= BURST_SECONDS }
            .distinctBy { it.accessPointId }
        check(burst.size >= 2)
        repeat(BURST_REPETITIONS) {
            for (range in burst) {
                val measurement = ExternalRunFixture.rangeOf(range, data.floorPlan)
                lengthen(measurement)
                result.add(Pending(range.deliveryTimestampNs, range = measurement))
            }
        }

        // ranges from received power, indoors and outside the gap
        val adapter = PowerToRangeAdapter()
        val powers = ReceivedPowerSimulator.simulate(data.trajectory, data.floorPlan, seed = SEED)
        for (power in powers) {
            val t = data.secondsOf(power.timestampNs)
            if (power.timestampNs < first || data.isInGap(t) ||
                !IndoorOutdoorWalk.isIndoors(data.trajectory.truthAt(t).positionEnu)
            ) {
                continue
            }
            val point = data.floorPlan.accessPoints.first { it.id == power.sourceId }
            val measurement = RangeMeasurement()
            measurement.set(
                power.timestampNs,
                ExternalRunFixture.sourceIdOf(power.sourceId),
                adapter.distanceMeters(power.powerDbm),
                adapter.standardDeviationOfPower(power.powerDbm, power.reportedStdDb),
                point.positionMap[0], point.positionMap[1], point.positionMap[2]
            )
            measurement.setProfile(POWER_PROFILE)
            result.add(Pending(power.deliveryTimestampNs, range = measurement))
        }

        // fixes solved from the ranges, some of them displaced
        data.rangeFixes.forEachIndexed { i, fix ->
            val measurement = PositionFixMeasurement()
            val x = fix.positionMap[0] +
                    if (i % FIX_OUTLIER_PERIOD == 1) FIX_OUTLIER_METERS else 0.0
            measurement.set(
                fix.timestampNs, RANGE_FIX_SOURCE_ID, x, fix.positionMap[1], fix.positionMap[2],
                covarianceMatrix(*fix.covariance)
            )
            measurement.setProfile(RANGE_FIX_PROFILE)
            result.add(Pending(fix.deliveryTimestampNs, fix = measurement))
        }

        // geodetic fixes of the outdoor source, and a run of far ones in the gap
        val converter = GeodeticMapConverter(frame)
        for (fix in data.outdoorFixes) {
            result.add(
                Pending(
                    fix.deliveryTimestampNs,
                    global = globalFix(
                        converter, fix.timestampNs, fix.positionMap, fix.covariance
                    )
                )
            )
        }
        val gapStart = checkNotNull(data.gapStartSeconds)
        val farPosition = doubleArrayOf(FAR_METERS, FAR_METERS, 0.0)
        val farCovariance = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        for (i in 1..FAR_FIXES) {
            val timestampNs = first + ((gapStart + i) * NANOS_PER_SECOND).toLong()
            result.add(
                Pending(timestampNs, global = globalFix(converter, timestampNs, farPosition, farCovariance))
            )
        }

        val last = data.samples.last().timestampNs
        return result.filter { it.deliveryNs <= last }.sortedBy { it.deliveryNs }
    }

    /**
     * Makes a range [RANGE_OUTLIER_METERS] longer.
     *
     * @param range range to change.
     */
    private fun lengthen(range: RangeMeasurement) {
        range.set(
            range.timestampNs, range.sourceId, range.rangeMeters + RANGE_OUTLIER_METERS,
            range.rangeStandardDeviation, range.x, range.y, range.height
        )
    }

    /**
     * Converts a position of the map to a geodetic fix of the outdoor source.
     *
     * @param converter converter of the geo-referenced map.
     * @param timestampNs time of the fix, in nanoseconds.
     * @param position position in the map, in meters.
     * @param covariance row-major 3x3 covariance in the map (x east, y north), in m².
     * @return the fix, with the covariance in NED axes.
     */
    private fun globalFix(
        converter: GeodeticMapConverter,
        timestampNs: Long,
        position: DoubleArray,
        covariance: DoubleArray
    ): GlobalPositionFixMeasurement {
        val geodetic = NEDPosition()
        converter.mapToGeodetic(position[0], position[1], position[2], geodetic)
        val ned = doubleArrayOf(
            covariance[4], covariance[3], 0.0,
            covariance[1], covariance[0], 0.0,
            0.0, 0.0, covariance[8]
        )
        val fix = GlobalPositionFixMeasurement()
        fix.setGeodetic(
            timestampNs, GLOBAL_SOURCE_ID, geodetic.latitude, geodetic.longitude,
            covarianceMatrix(*ned), geodetic.height
        )
        fix.setProfile(GLOBAL_PROFILE)
        return fix
    }

    /**
     * Kind and profile of a measurement.
     *
     * @property kind kind.
     * @property profile profile of the range or of the position fix.
     */
    private data class Key(val kind: ExternalMeasurementKind, val profile: Int)

    /**
     * A measurement to submit at its delivery time: exactly one of [fix], [global] and [range].
     *
     * @property deliveryNs time at which it is submitted, in nanoseconds.
     * @property fix fix in map coordinates.
     * @property global fix in global coordinates.
     * @property range range.
     */
    private class Pending(
        val deliveryNs: Long,
        val fix: PositionFixMeasurement? = null,
        val global: GlobalPositionFixMeasurement? = null,
        val range: RangeMeasurement? = null
    ) {
        /** Kind and profile of the measurement. */
        val key: Key
            get() = range?.let { Key(ExternalMeasurementKind.RANGE, it.profile) } ?: Key(
                ExternalMeasurementKind.POSITION_FIX,
                fix?.profile ?: checkNotNull(global).profile
            )
    }

    /**
     * One run and what was observed in it.
     *
     * @property processor processor after the run.
     */
    private class Run(val processor: LocalPoseProcessor) {
        /** Measurements submitted. */
        val submitted = HashMap<Key, Int>()

        /** Measurements the listener reported. */
        val processed = HashMap<Key, Int>()

        /** Measurements the listener reported as applied. */
        val applied = HashMap<Key, Int>()

        /** Re-initialisation events. */
        val reinitialisations = RecordingReinitialisationListener()
    }

    private companion object {
        /** Rate of the inertial samples, in hertz. */
        const val RATE_HZ = 50

        /** Seed of the run. */
        const val SEED = 1L

        /** Range profile of the ranges from received power. */
        const val POWER_PROFILE = 1

        /** Position profile of the fixes solved from the ranges. */
        const val RANGE_FIX_PROFILE = 1

        /** Position profile of the global fixes. */
        const val GLOBAL_PROFILE = 2

        /** Source identifier of the fixes solved from the ranges. */
        const val RANGE_FIX_SOURCE_ID = 100

        /** Source identifier of the global fixes. */
        const val GLOBAL_SOURCE_ID = 200

        /** Distance below which a range is ignored in this run, in meters. */
        const val MIN_RANGE_DISTANCE_METERS = 4.0

        /** One RTT range of every this many is too long. */
        const val RANGE_OUTLIER_PERIOD = 25

        /** Excess of a too long range, in meters. */
        const val RANGE_OUTLIER_METERS = 40.0

        /** Instant of the burst of long ranges, in seconds. */
        const val BURST_SECONDS = 15.0

        /** Long ranges per access point in the burst. */
        const val BURST_REPETITIONS = 4

        /** One range fix of every this many is displaced. */
        const val FIX_OUTLIER_PERIOD = 4

        /** Displacement of a displaced range fix, in meters. */
        const val FIX_OUTLIER_METERS = 30.0

        /** Map coordinate of the far fixes, in meters. */
        const val FAR_METERS = 2000.0

        /** Number of far fixes in the gap. */
        const val FAR_FIXES = 8

        /** Index of the profile among the arguments of a position re-initialisation event. */
        const val PROFILE_ARGUMENT = 2

        /** Nanoseconds in one second. */
        const val NANOS_PER_SECOND = 1.0e9
    }
}
