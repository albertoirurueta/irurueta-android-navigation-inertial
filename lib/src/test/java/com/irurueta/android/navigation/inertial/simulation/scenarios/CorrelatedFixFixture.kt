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
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixCounts
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Runs the outdoor walk of [IndoorOutdoorScenario.outdoor], whose fixes come every second with an
 * error correlated over 30 s (issue #115), through a [LocalPoseProcessor] with given settings, and
 * measures the horizontal error, the consistency of the reported covariance and the counts of the
 * fixes.
 *
 * The processor is that of [HandoverRunFixture] except for its filter settings: known alignment,
 * true start position and velocity, every fix enqueued at its delivery time. The fixes can be given
 * a profile, so that a case sets its values either in [PoseFilterSettings] (profile 0) or in an
 * element of [PoseFilterSettings.positionFixProfiles].
 */
internal object CorrelatedFixFixture {

    /** 95 % point of the chi-square distribution with 2 degrees of freedom. */
    const val CHI_SQUARE_95_2D = 5.991

    /**
     * One configuration to run.
     *
     * @property settings settings of the filter.
     * @property profile profile given to every fix.
     */
    class Case(val settings: PoseFilterSettings = PoseFilterSettings(), val profile: Int = 0)

    /** Figures of one run, or of several pooled. */
    class Result {
        /** Sum of the squared horizontal errors of the fused position, in m². */
        var sumSquares = 0.0

        /** Number of samples of the fused error. */
        var count = 0L

        /** Sum of the squared horizontal errors of the fixes alone, in m². */
        var fixSumSquares = 0.0

        /** Number of fixes. */
        var fixCount = 0L

        /** Samples whose error is inside the reported horizontal 95 % region. */
        var inside = 0L

        /** Samples with a usable covariance. */
        var covarianceCount = 0L

        /** Fixes applied. */
        var applied = 0L

        /** Fixes skipped by the minimum interval. */
        var skipped = 0L

        /** Fixes rejected by the gate. */
        var rejected = 0L

        /** Fixes applied with an inflated noise after failing the gate. */
        var inflated = 0L

        /** Re-initialisations of the position. */
        var reinitialisations = 0L

        /** Filter faults. */
        var faults = 0L

        /** Horizontal RMS error of the fused position, in meters. */
        val fusedRms get() = sqrt(sumSquares / count)

        /** Horizontal RMS error of the fixes alone, at their own timestamps, in meters. */
        val fixRms get() = sqrt(fixSumSquares / fixCount)

        /** Share of the samples inside the reported horizontal 95 % region. */
        val share95 get() = inside.toDouble() / covarianceCount

        /**
         * Adds another run.
         *
         * @param other run to add.
         */
        fun add(other: Result) {
            sumSquares += other.sumSquares
            count += other.count
            fixSumSquares += other.fixSumSquares
            fixCount += other.fixCount
            inside += other.inside
            covarianceCount += other.covarianceCount
            applied += other.applied
            skipped += other.skipped
            rejected += other.rejected
            inflated += other.inflated
            reinitialisations += other.reinitialisations
            faults += other.faults
        }

        override fun toString(): String = String.format(
            java.util.Locale.US,
            "fused %.3f m, fixes %.3f m, share95 %.4f, applied %d, skipped %d, rejected %d, " +
                    "inflated %d, re-initialised %d, faults %d",
            fusedRms, fixRms, share95, applied, skipped, rejected, inflated, reinitialisations,
            faults
        )
    }

    /**
     * Runs every case with every attitude over the seeds 1 to [seeds], in parallel. The cases share
     * the inertial samples and the attitudes of each seed.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param sources attitudes given to the processor.
     * @param cases configurations.
     * @param seeds number of seeds.
     * @return pooled result of each case and attitude, `result[case][source]`.
     */
    fun runSeeds(
        rateHz: Int,
        sources: List<HeadingAidingFixture.Source>,
        cases: List<Case>,
        seeds: Int
    ): List<List<Result>> {
        val pooled = cases.map { sources.map { Result() } }
        val pool = Executors.newFixedThreadPool(
            max(1, min(seeds, Runtime.getRuntime().availableProcessors()))
        )
        try {
            val futures = (1L..seeds).map { seed ->
                pool.submit(Callable {
                    val data = IndoorOutdoorScenario.outdoor(rateHz, seed)
                    val attitudes = sources.map {
                        HandoverRunFixture.attitudes(data.samples, it)
                    }
                    cases.map { case -> attitudes.map { run(data, it, case) } }
                })
            }
            for (future in futures) {
                future.get().forEachIndexed { c, results ->
                    results.forEachIndexed { s, result -> pooled[c][s].add(result) }
                }
            }
        } finally {
            pool.shutdown()
        }
        return pooled
    }

    /**
     * Runs one realisation through a new processor.
     *
     * @param data run of the outdoor walk.
     * @param attitudes body-to-NED attitude given to the processor at each sample of [data].
     * @param case configuration.
     * @return the figures of the run.
     */
    fun run(
        data: IndoorOutdoorScenario.Data,
        attitudes: List<Quaternion?>,
        case: Case
    ): Result {
        val result = Result()
        val fixes = data.outdoorFixes
        for (fix in fixes) {
            val dx = fix.positionMap[0] - fix.truePositionMap[0]
            val dy = fix.positionMap[1] - fix.truePositionMap[1]
            result.fixSumSquares += dx * dx + dy * dy
            result.fixCount++
        }
        val pending = fixes.sortedBy { it.deliveryTimestampNs }

        val frame = data.floorPlan.frame
        val start = data.samples.first().truth
        val startMap = frame.enuToMap(start.positionEnu)
        val velocity = start.velocityEnu
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(velocity[1], velocity[0], -velocity[2]),
            filterSettings = case.settings,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            startMap[0], startMap[1], startMap[2], HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val attitude = Quaternion()
        val position = DoubleArray(ExternalRunFixture.COMPONENTS)
        val covariance = PositionCovariance()
        var next = 0
        for ((i, sample) in data.samples.withIndex()) {
            val given = attitudes[i] ?: continue
            while (next < pending.size && pending[next].deliveryTimestampNs <= sample.timestampNs) {
                val measurement = ExternalRunFixture.fixOf(pending[next])
                measurement.setProfile(case.profile)
                check(processor.enqueue(measurement)) { "fix not queued" }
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
            processor.getMapPosition(position)
            val truth = frame.enuToMap(sample.truth.positionEnu)
            val ex = position[0] - truth[0]
            val ey = position[1] - truth[1]
            result.sumSquares += ex * ex + ey * ey
            result.count++
            if (processor.getPositionCovariance(covariance, PositionFrame.MAP)) {
                val xx = covariance.covariance[0]
                val xy = covariance.covariance[1]
                val yy = covariance.covariance[4]
                val determinant = xx * yy - xy * xy
                if (determinant > 0.0) {
                    val squared = (yy * ex * ex - 2.0 * xy * ex * ey + xx * ey * ey) / determinant
                    result.covarianceCount++
                    if (squared <= CHI_SQUARE_95_2D) {
                        result.inside++
                    }
                }
            }
        }

        val counts = PositionFixCounts()
        check(processor.getPositionFixCounts(case.profile, counts)) { "unknown profile" }
        result.applied = counts.applied.toLong()
        result.skipped = counts.skipped.toLong()
        result.rejected = counts.rejected.toLong()
        result.inflated = counts.inflated.toLong()
        result.reinitialisations = counts.reinitialisations.toLong()
        result.faults = processor.filterFaultCount.toLong()
        return result
    }
}
