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
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * Feeds a new [LocalPoseProcessor] with one run of [IndoorOutdoorScenario] and accumulates, per
 * [Phase], the squared horizontal error of the fused position and of the fixes of each source on
 * their own.
 *
 * ## Processor
 *
 * [PoseFilterSettings] with the given `rangeUpdateMode` and everything else at its default,
 * [ExternalMeasurementSettings] and [HeadingAidingSettings] at their defaults with a known
 * alignment, and a map alignment with the true start position and the true north of the
 * scenario.
 *
 * A walk with ranges runs with [RangeUpdateMode.BOTH] and not `RANGES`: with `RANGES` the
 * built-in updater ignores every position fix, also outdoors, and the setting cannot change
 * while the processor runs. Ranges are only measured indoors, so `BOTH` behaves as `RANGES`
 * there. Outdoors it is not the default configuration: while the mode is not `FIXES` and the
 * device moves, the processor adds `rangeAccelerationNoisePsd` to the process noise, also where
 * there is no range. A walk without ranges therefore runs with the default
 * [RangeUpdateMode.FIXES].
 *
 * Every range and every outdoor fix is enqueued at its delivery time, before the first sample not
 * older than it. The range fixes are never enqueued.
 *
 * ## Errors
 *
 * - **Fused**: at every sample, [LocalPoseProcessor.getMapPosition] against the truth.
 * - **Indoor source alone** (the range fixes) and **outdoor source alone** (the outdoor fixes):
 *   each fix against the truth at its own timestamp, in the phase of that timestamp. It is the
 *   error of the position of the fix, so it does not pay the latency that the fused position
 *   has to cover, and the fixes come at their own rate, not once per sample.
 */
internal object HandoverRunFixture {

    /** Length of the windows that follow a transition or the gap, in seconds. */
    const val TRANSITION_WINDOW_SECONDS = 10.0

    /**
     * Part of a walk in which errors are pooled. [INDOORS], [OUTDOORS] and [GAP] do not overlap
     * and cover the walk; the other three are parts of [INDOORS] or [OUTDOORS].
     *
     * @property label name of the phase in the printed tables.
     */
    enum class Phase(val label: String) {
        /** Inside the building. */
        INDOORS("indoors"),

        /** Outside the building, without the gap. */
        OUTDOORS("outdoors"),

        /** The first [TRANSITION_WINDOW_SECONDS] after the building is left. */
        AFTER_EXIT("after exit"),

        /** The first [TRANSITION_WINDOW_SECONDS] after the building is entered again. */
        AFTER_ENTRY("after entry"),

        /** The gap without any measurement. */
        GAP("gap"),

        /** The first [TRANSITION_WINDOW_SECONDS] after the gap. */
        AFTER_GAP("after gap")
    }

    /**
     * What an error belongs to.
     *
     * @property label name in the printed tables.
     */
    enum class Kind(val label: String) {
        /** Fixes solved from the ranges, on their own. */
        INDOOR_SOURCE("indoor"),

        /** Fixes of the outdoor source, on their own. */
        OUTDOOR_SOURCE("outdoor"),

        /** Position of the processor. */
        FUSED("fused")
    }

    /** Sums of squared horizontal errors per kind and phase, of one run or of several. */
    class Errors {
        /** Sums of the squared errors, in m². */
        private val sumSquares = Array(Kind.entries.size) { DoubleArray(Phase.entries.size) }

        /** Number of errors added. */
        private val counts = Array(Kind.entries.size) { IntArray(Phase.entries.size) }

        /**
         * Adds one error.
         *
         * @param kind what the error belongs to.
         * @param phase phase of the error.
         * @param squared squared horizontal error, in m².
         */
        fun add(kind: Kind, phase: Phase, squared: Double) {
            sumSquares[kind.ordinal][phase.ordinal] += squared
            counts[kind.ordinal][phase.ordinal]++
        }

        /**
         * Adds the errors of another run.
         *
         * @param other errors to add.
         */
        fun add(other: Errors) {
            for (kind in Kind.entries.indices) {
                for (phase in Phase.entries.indices) {
                    sumSquares[kind][phase] += other.sumSquares[kind][phase]
                    counts[kind][phase] += other.counts[kind][phase]
                }
            }
        }

        /**
         * Root mean square of the errors.
         *
         * @param kind what the errors belong to.
         * @param phase phase of the errors.
         * @return horizontal RMS error in meters, or `NaN` if there is none.
         */
        fun rms(kind: Kind, phase: Phase): Double {
            val count = counts[kind.ordinal][phase.ordinal]
            return if (count > 0) sqrt(sumSquares[kind.ordinal][phase.ordinal] / count) else Double.NaN
        }
    }

    /** Counters of one run or of several. */
    class Counters {
        /** Measurements that were offered to [LocalPoseProcessor.enqueue]. */
        var enqueued = 0L

        /** Measurements that the queue did not accept. */
        var notQueued = 0L

        /** Measurements taken from the queue and accepted. */
        var processed = 0L

        /** Measurements older than the history. */
        var stale = 0L

        /** Measurements dropped by a full queue. */
        var dropped = 0L

        /** Measurements that were not valid or came before the first sample. */
        var invalid = 0L

        /** Filter faults. */
        var faults = 0L

        /** Measurements not delivered before the last sample, so never offered. */
        var undelivered = 0L

        /**
         * Samples at which the heading aiding was not `ALIGNED`. With a known alignment it starts
         * `ALIGNED`, so these are the samples in `LOST`, after a time without an applied fix.
         */
        var notAligned = 0L

        /** Position fixes skipped because another one had just been applied. */
        var skippedFixes = 0L

        /** Position fixes dropped by the gate. */
        var rejectedFixes = 0L

        /** Positions replaced by a fix after consecutive rejections. */
        var reinitialisations = 0L

        /** Ranges dropped by the gate. */
        var rejectedRanges = 0L

        /** Ranges ignored. */
        var ignoredRanges = 0L

        /** Covariance enlargements after consecutive rejections of ranges. */
        var rangeReinitialisations = 0L

        /**
         * Adds the counters of another run.
         *
         * @param other counters to add.
         */
        fun add(other: Counters) {
            enqueued += other.enqueued
            notQueued += other.notQueued
            processed += other.processed
            stale += other.stale
            dropped += other.dropped
            invalid += other.invalid
            faults += other.faults
            undelivered += other.undelivered
            notAligned += other.notAligned
            skippedFixes += other.skippedFixes
            rejectedFixes += other.rejectedFixes
            reinitialisations += other.reinitialisations
            rejectedRanges += other.rejectedRanges
            ignoredRanges += other.ignoredRanges
            rangeReinitialisations += other.rangeReinitialisations
        }

        override fun toString(): String = "enqueued $enqueued, processed $processed, " +
                "not queued $notQueued, stale $stale, dropped $dropped, invalid $invalid, " +
                "undelivered $undelivered, faults $faults, samples not aligned $notAligned; " +
                "fixes skipped $skippedFixes, rejected " +
                "$rejectedFixes, re-initialised $reinitialisations; ranges rejected " +
                "$rejectedRanges, ignored $ignoredRanges, re-initialised $rangeReinitialisations"
    }

    /**
     * Result of one run or of several pooled.
     *
     * @property errors squared errors.
     * @property counters counters.
     */
    class Result(val errors: Errors = Errors(), val counters: Counters = Counters()) {
        /**
         * Adds another run.
         *
         * @param other result to add.
         */
        fun add(other: Result) {
            errors.add(other.errors)
            counters.add(other.counters)
        }
    }

    /**
     * Runs one realisation through a new processor.
     *
     * @param data run of the scenario; its samples, ranges and fixes are simulated if not yet read.
     * @param attitudes body-to-NED attitude given to the processor at each sample of [data].
     * @param rangeUpdateMode measurements that the built-in updater applies; a walk without
     * ranges has to use [RangeUpdateMode.FIXES], the default of the library.
     * @return the errors and counters of the run.
     */
    fun run(
        data: IndoorOutdoorScenario.Data,
        attitudes: List<Quaternion?>,
        rangeUpdateMode: RangeUpdateMode = RangeUpdateMode.BOTH
    ): Result {
        val result = Result()
        addSource(result.errors, Kind.INDOOR_SOURCE, data, data.rangeFixes)
        addSource(result.errors, Kind.OUTDOOR_SOURCE, data, data.outdoorFixes)

        val pending = ArrayList<ExternalRunFixture.Pending>()
        for (range in data.ranges) {
            pending.add(
                ExternalRunFixture.Pending(
                    range.deliveryTimestampNs, null, ExternalRunFixture.rangeOf(range, data.floorPlan)
                )
            )
        }
        for (fix in data.outdoorFixes) {
            pending.add(
                ExternalRunFixture.Pending(
                    fix.deliveryTimestampNs, ExternalRunFixture.fixOf(fix), null
                )
            )
        }
        pending.sortBy { it.deliveryNs }

        val frame = data.floorPlan.frame
        val start = data.samples.first().truth
        val startMap = frame.enuToMap(start.positionEnu)
        val velocity = start.velocityEnu
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(velocity[1], velocity[0], -velocity[2]),
            filterSettings = PoseFilterSettings(rangeUpdateMode = rangeUpdateMode),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            startMap[0], startMap[1], startMap[2], HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val counters = result.counters
        val attitude = Quaternion()
        val position = DoubleArray(ExternalRunFixture.COMPONENTS)
        var next = 0
        for ((i, sample) in data.samples.withIndex()) {
            val given = attitudes[i] ?: continue
            while (next < pending.size && pending[next].deliveryNs <= sample.timestampNs) {
                val item = pending[next]
                val queued = item.fix?.let { processor.enqueue(it) }
                    ?: processor.enqueue(checkNotNull(item.range))
                counters.enqueued++
                if (!queued) {
                    counters.notQueued++
                }
                next++
            }
            val synced = sample.toSyncedAccelerometerGyroscope()
            attitude.a = given.a
            attitude.b = given.b
            attitude.c = given.c
            attitude.d = given.d
            processor.process(
                attitude,
                checkNotNull(synced.accelerometerMeasurement),
                checkNotNull(synced.gyroscopeMeasurement),
                sample.timestampNs
            )
            if (processor.headingAidingState != HeadingAidingState.ALIGNED) {
                counters.notAligned++
            }
            processor.getMapPosition(position)
            addError(result.errors, Kind.FUSED, data, sample, position)
        }

        counters.undelivered = (pending.size - next).toLong()
        counters.processed = processor.externalProcessedCount
        counters.stale = processor.externalStaleCount
        counters.dropped = processor.externalDroppedCount
        counters.invalid = processor.externalInvalidCount
        counters.faults = processor.filterFaultCount.toLong()
        counters.skippedFixes = processor.skippedFixCount.toLong()
        counters.rejectedFixes = processor.rejectedFixCount.toLong()
        counters.reinitialisations = processor.reinitialisationCount.toLong()
        counters.rejectedRanges = processor.rejectedRangeCount.toLong()
        counters.ignoredRanges = processor.ignoredRangeCount.toLong()
        counters.rangeReinitialisations = processor.rangeReinitialisationCount.toLong()
        return result
    }

    /**
     * Attitude given to the processor at each sample of a run, body to NED. It depends only on
     * the samples, so it can be shared by the runs of one walk, rate and seed.
     *
     * @param samples samples of the run.
     * @param source true attitude or the output of the Kalman attitude filter.
     * @return attitudes, `null` where the source gave none.
     */
    fun attitudes(
        samples: List<SimulatedSample>,
        source: HeadingAidingFixture.Source
    ): List<Quaternion?> {
        val adapter = when (source) {
            HeadingAidingFixture.Source.TRUE -> AttitudeRunnerAdapter { it.truth.attitude }
            HeadingAidingFixture.Source.KALMAN -> AttitudeRunner.kalmanAbsolute(
                KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            )
            HeadingAidingFixture.Source.COMPLEMENTARY ->
                AttitudeRunner.complementary(useAccelerometer = true)
        }
        return samples.map { sample ->
            adapter.process(sample)?.let { ENUtoNEDConverter.convertAndReturnNew(it) }
        }
    }

    /**
     * Adds the errors of the fixes of one source.
     *
     * @param errors where they are accumulated.
     * @param kind source.
     * @param data run of the scenario.
     * @param fixes fixes of the source.
     */
    private fun addSource(
        errors: Errors,
        kind: Kind,
        data: IndoorOutdoorScenario.Data,
        fixes: List<SimulatedPositionFix>
    ) {
        for (fix in fixes) {
            val t = data.secondsOf(fix.timestampNs)
            val dx = fix.positionMap[0] - fix.truePositionMap[0]
            val dy = fix.positionMap[1] - fix.truePositionMap[1]
            addToPhases(errors, kind, data, t, dx * dx + dy * dy)
        }
    }

    /**
     * Adds the error of the position of the processor at one sample.
     *
     * @param errors where it is accumulated.
     * @param kind what the position is.
     * @param data run of the scenario.
     * @param sample sample with the truth.
     * @param position position in the map, in meters.
     */
    private fun addError(
        errors: Errors,
        kind: Kind,
        data: IndoorOutdoorScenario.Data,
        sample: SimulatedSample,
        position: DoubleArray
    ) {
        val truth = data.floorPlan.frame.enuToMap(sample.truth.positionEnu)
        val distance = hypot(position[0] - truth[0], position[1] - truth[1])
        addToPhases(errors, kind, data, data.secondsOf(sample.timestampNs), distance * distance)
    }

    /**
     * Adds an error to every phase that contains its instant.
     *
     * @param errors where it is accumulated.
     * @param kind what the error belongs to.
     * @param data run of the scenario.
     * @param t instant of the error, in seconds.
     * @param squared squared horizontal error, in m².
     */
    private fun addToPhases(
        errors: Errors,
        kind: Kind,
        data: IndoorOutdoorScenario.Data,
        t: Double,
        squared: Double
    ) {
        val exit = data.exitSeconds
        val entry = data.entrySeconds
        val indoors = exit != null && entry != null && (t < exit || t >= entry)
        val phase = when {
            data.isInGap(t) -> Phase.GAP
            indoors -> Phase.INDOORS
            else -> Phase.OUTDOORS
        }
        errors.add(kind, phase, squared)

        if (isInWindowAfter(t, exit)) {
            errors.add(kind, Phase.AFTER_EXIT, squared)
        }
        if (isInWindowAfter(t, entry)) {
            errors.add(kind, Phase.AFTER_ENTRY, squared)
        }
        val gapStart = data.gapStartSeconds
        val gapEnd = data.gapEndSeconds
        if (gapStart != null && gapEnd != null && gapEnd > gapStart && isInWindowAfter(t, gapEnd)) {
            errors.add(kind, Phase.AFTER_GAP, squared)
        }
    }

    /**
     * Tells whether an instant is within [TRANSITION_WINDOW_SECONDS] after another.
     *
     * @param t instant, in seconds.
     * @param from start of the window, or `null` if there is no window.
     * @return true from [from], included, to the end of the window, excluded.
     */
    private fun isInWindowAfter(t: Double, from: Double?): Boolean =
        from != null && t >= from && t < from + TRANSITION_WINDOW_SECONDS
}
