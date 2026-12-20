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

import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.AccessPoint
import com.irurueta.android.navigation.inertial.simulation.FloorPlan
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FIX_SOURCE_ID
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertTrue
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Pieces shared by the scenario tests that feed external measurements (position fixes and ranges)
 * to a [LocalPoseProcessor] on the walk of [WalkingWifiScenario]: the floor plans of 3, 5 and 8
 * access points, the conversion of simulated fixes and ranges to the measurements of the library,
 * and the closed loop that feeds a processor with the inertial samples and the measurements at
 * their delivery time and measures the horizontal error and the covariance consistency.
 *
 * It was extracted from `RangeScenariosTest` so that `PowerScenariosTest` does not copy it; the
 * metrics and the numbers it computes are those of that class.
 */
internal object ExternalRunFixture {

    /** Components of a position. */
    const val COMPONENTS = 3

    /** Time between the epochs where the NEES is taken, in seconds. */
    const val EPOCH_SECONDS = 2.3

    /** Height of the access points next to the path, that of the device, in meters. */
    const val NEAR_HEIGHT_METERS = 1.2

    /** A measurement to enqueue at its delivery time: a fix or a range. */
    class Pending(
        /** Time at which the measurement is enqueued, in nanoseconds. */
        val deliveryNs: Long,
        /** Position fix, if any. */
        val fix: PositionFixMeasurement?,
        /** Range, if any. */
        val range: RangeMeasurement?
    )

    /** Metrics of one run. */
    class ExternalRunResult {
        /** Sum of the squared horizontal errors, in m². */
        var sumSquares = 0.0
        /** Number of epochs of the error. */
        var count = 0
        /** Sum of the squared horizontal errors of the fixes alone, in m². */
        var fixSumSquares = 0.0
        /** Number of fixes compared. */
        var fixCount = 0
        /** Sum of the NEES of the horizontal error. */
        var neesSum = 0.0
        /** Number of epochs of the NEES. */
        var neesCount = 0
        /** Ranges rejected by the gate. */
        var rejectedRanges = 0
        /** Ranges applied with an inflated covariance. */
        var inflatedRanges = 0
        /** Ranges ignored. */
        var ignoredRanges = 0
        /** Position fixes rejected. */
        var rejectedFixes = 0
        /** Filter faults. */
        var faults = 0
        /** Re-initialisations of the position. */
        var reinitialisations = 0
        /** Measurements older than the history window. */
        var staleMeasurements = 0L
        /** Measurements dropped by the queue. */
        var droppedMeasurements = 0L
        /** Measurements processed from the queue. */
        var processedMeasurements = 0L
        /** Horizontal error at the end of the run, in meters. */
        var endError = Double.NaN
        /** Largest error in the window of interest, in meters. */
        var windowMax = 0.0
        /** Error of the estimated range offset, in meters. */
        var offsetError = Double.NaN
        /** Standard deviation of the estimated range offset, in meters. */
        var offsetSd = Double.NaN
    }

    /** The runs of one case pooled over the seeds. */
    class ExternalRunSummary(val runs: List<ExternalRunResult>) {
        /** Horizontal RMS of the fixes alone against the truth, in meters, `NaN` if there are none. */
        val fixRms = if (runs.sumOf { it.fixCount } > 0) {
            sqrt(runs.sumOf { it.fixSumSquares } / runs.sumOf { it.fixCount })
        } else {
            Double.NaN
        }

        /** Horizontal RMS of the processor, in meters. */
        val fusedRms = sqrt(runs.sumOf { it.sumSquares } / runs.sumOf { it.count })

        /** Mean NEES of the horizontal error, 2 degrees of freedom. */
        val nees = runs.sumOf { it.neesSum } / runs.sumOf { it.neesCount }

        /** Number of filter faults. */
        val faults = runs.sumOf { it.faults }

        /** Mean horizontal error at the end of a run, in meters. */
        val endError = runs.map { it.endError }.average()

        /** Largest horizontal RMS of one run, in meters (the worst seed). */
        val worstRunRms = runs.maxOf { if (it.count > 0) sqrt(it.sumSquares / it.count) else Double.NaN }

        /** 95 % bounds of the mean NEES. */
        private val bounds = Metrics.averageNeesBounds(2, runs.sumOf { it.neesCount })

        /** Whether [nees] is inside the 95 % bounds. */
        val neesInsideBounds = nees in bounds

        /** Upper 95 % bound of [nees]. */
        val neesUpper = bounds.endInclusive

        /** Lower 95 % bound of [nees]. */
        val neesLower = bounds.start
    }

    /**
     * Gets the identifier of an access point as the source identifier of its ranges: the number
     * after `ap-`.
     *
     * @param accessPointId identifier of the access point of the plan.
     * @return source identifier.
     */
    fun sourceIdOf(accessPointId: String) = accessPointId.removePrefix("ap-").toInt()

    /**
     * Floor plans with 3, 5 (the office of the scenario) and 8 access points.
     *
     * @param count number of access points, 3, 5 or 8.
     * @return the plan.
     * @throws IllegalArgumentException if [count] is not supported.
     */
    fun planOf(count: Int): FloorPlan {
        val office = FloorPlans.office()
        val all = office.accessPoints + listOf(
            AccessPoint("ap-6", doubleArrayOf(10.0, 1.0, 2.6)),
            AccessPoint("ap-7", doubleArrayOf(10.0, 14.0, 2.7)),
            AccessPoint("ap-8", doubleArrayOf(1.0, 7.5, 2.9))
        )
        val chosen = when (count) {
            3 -> listOf("ap-1", "ap-2", "ap-4")
            5 -> listOf("ap-1", "ap-2", "ap-3", "ap-4", "ap-5")
            8 -> all.map { it.id }
            else -> throw IllegalArgumentException("unsupported number of access points: $count")
        }
        return FloorPlan(office.frame, all.filter { it.id in chosen })
    }

    /**
     * The [count] access points of [planOf] and three more at the height of the device, 10 cm
     * beside the path of the walk.
     *
     * @param count number of access points of [planOf].
     * @return the plan.
     */
    fun nearPlan(count: Int): FloorPlan {
        val office = FloorPlans.office()
        val near = listOf(
            AccessPoint("ap-11", doubleArrayOf(9.0, 2.1, NEAR_HEIGHT_METERS)),
            AccessPoint("ap-12", doubleArrayOf(17.9, 8.0, NEAR_HEIGHT_METERS)),
            AccessPoint("ap-13", doubleArrayOf(10.0, 12.9, NEAR_HEIGHT_METERS))
        )
        return FloorPlan(office.frame, near + planOf(count).accessPoints)
    }

    /**
     * Converts a simulated fix to the measurement of the library.
     *
     * @param fix simulated fix.
     * @return measurement with the source identifier [FIX_SOURCE_ID].
     */
    fun fixOf(fix: SimulatedPositionFix): PositionFixMeasurement {
        val measurement = PositionFixMeasurement()
        measurement.set(
            fix.timestampNs, FIX_SOURCE_ID, fix.positionMap[0], fix.positionMap[1], fix.positionMap[2],
            covarianceMatrix(*fix.covariance)
        )
        return measurement
    }

    /**
     * Converts a simulated range to the measurement of the library, with [sourceIdOf] as source.
     *
     * @param range simulated range.
     * @param plan plan with the access point of the range.
     * @return measurement.
     */
    fun rangeOf(range: SimulatedRange, plan: FloorPlan): RangeMeasurement =
        rangeOf(range, plan, sourceIdOf(range.accessPointId))

    /**
     * Converts a simulated range to the measurement of the library.
     *
     * @param range simulated range.
     * @param plan plan with the access point of the range.
     * @param sourceId source identifier given to the measurement.
     * @return measurement.
     */
    fun rangeOf(range: SimulatedRange, plan: FloorPlan, sourceId: Int): RangeMeasurement {
        val accessPoint = plan.accessPoints.first { it.id == range.accessPointId }
        val measurement = RangeMeasurement()
        measurement.set(
            range.timestampNs, sourceId, range.distanceMeters, range.reportedStdMeters,
            accessPoint.positionMap[0], accessPoint.positionMap[1], accessPoint.positionMap[2]
        )
        return measurement
    }

    /**
     * Feeds one realisation of the scenario to a new processor with an attitude source and the known
     * (or estimated) alignment, enqueuing every measurement at its delivery time, and measures the
     * horizontal error against the truth.
     *
     * @param result where the metrics are accumulated (the counters of the processor are set at the
     * end).
     * @param streams streams of the scenario.
     * @param source attitude given to the processor.
     * @param settings settings of the filter.
     * @param externalSettings settings of the queue and the history.
     * @param estimateAlignment whether the alignment of the map is estimated instead of known.
     * @param startOffsetMeters error of the start position given to the processor, in meters.
     * @param pending measurements to enqueue, in any order.
     * @param windowFromSeconds start of the window of the largest error, in seconds.
     * @param windowToSeconds end of the window of the largest error, in seconds.
     * @return the processor after the run.
     */
    fun execute(
        result: ExternalRunResult,
        streams: Streams,
        source: HeadingAidingFixture.Source,
        settings: PoseFilterSettings,
        externalSettings: ExternalMeasurementSettings,
        estimateAlignment: Boolean,
        startOffsetMeters: Double,
        pending: MutableList<Pending>,
        windowFromSeconds: Double = 0.0,
        windowToSeconds: Double = 0.0
    ): LocalPoseProcessor {
        pending.sortBy { it.deliveryNs }
        val attitudes = streams.attitudes(source)
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = settings,
            externalSettings = externalSettings,
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = !estimateAlignment)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0] + startOffsetMeters, streams.trueMapY[0], streams.startHeight,
            TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val injected = Quaternion()
        val position = DoubleArray(COMPONENTS)
        val covariance = PositionCovariance()
        val error = DoubleArray(2)
        val block = DoubleArray(4)
        var next = 0
        var nextEpoch = EPOCH_SECONDS
        for (i in attitudes.indices) {
            val attitude = attitudes[i] ?: continue
            while (next < pending.size && pending[next].deliveryNs <= streams.timestamps[i]) {
                val item = pending[next]
                val queued = item.fix?.let { processor.enqueue(it) }
                    ?: processor.enqueue(checkNotNull(item.range))
                assertTrue("measurement not queued at ${streams.times[i]} s", queued)
                next++
            }
            HeadingOffsets.rotateAboutDown(attitude, 0.0, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

            processor.getMapPosition(position)
            if (processor.headingAidingState == HeadingAidingState.UNALIGNED) {
                continue
            }
            error[0] = position[0] - streams.trueMapX[i]
            error[1] = position[1] - streams.trueMapY[i]
            val distance = hypot(error[0], error[1])
            result.sumSquares += distance * distance
            result.count++
            result.endError = distance
            val time = streams.times[i]
            if (time >= windowFromSeconds && time <= windowToSeconds) {
                result.windowMax = max(result.windowMax, distance)
            }
            if (time >= nextEpoch) {
                nextEpoch += EPOCH_SECONDS
                if (processor.getPositionCovariance(covariance, PositionFrame.MAP)) {
                    block[0] = covariance.covariance[0]
                    block[1] = covariance.covariance[1]
                    block[2] = covariance.covariance[3]
                    block[3] = covariance.covariance[4]
                    val nees = Metrics.nees(error, block)
                    if (nees.isFinite()) {
                        result.neesSum += nees
                        result.neesCount++
                    }
                }
            }
        }
        result.rejectedRanges = processor.rejectedRangeCount
        result.inflatedRanges = processor.inflatedRangeCount
        result.ignoredRanges = processor.ignoredRangeCount
        result.rejectedFixes = processor.rejectedFixCount
        result.faults = processor.filterFaultCount
        result.reinitialisations = processor.rangeReinitialisationCount
        result.staleMeasurements = processor.externalStaleCount
        result.droppedMeasurements = processor.externalDroppedCount
        result.processedMeasurements = processor.externalProcessedCount
        return processor
    }
}
