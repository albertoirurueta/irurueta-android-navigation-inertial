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
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.simulation.RttErrorModel
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.Pending
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FixNoise
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.INDEPENDENT_FIX_SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.NANOS_TO_SECONDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.navigation.frames.NEDVelocity
import kotlin.math.sqrt

/**
 * What the scenarios of the map position at a past time (#94) share: the measurements of each
 * kind of aiding, the processor of a run and a [Replay] that feeds it sample by sample while it
 * keeps, for every sample, the position the processor reported and how much of every later change
 * of that position was a correction and not the motion of the device.
 *
 * The runs are those of the range scenarios (`RangeScenariosTest`): one realisation of
 * [WalkingWifiScenario.standard], a processor with a filter, external measurements and heading
 * aiding with a known alignment (the true one of the office), and an attitude source injected as
 * it is.
 */
internal object HistoricMapPositionFixture {

    /** Components of a position or of a velocity. */
    const val COMPONENTS = 3

    /**
     * Acceleration, in m/s², that the horizontal and vertical accelerations of the processor are
     * taken not to exceed while it reports the device as stationary. Only used for the slack of
     * [Replay.slack]; it is generous on purpose (the stationarity detector does not report rest
     * with a tenth of it).
     */
    const val REST_ACCELERATION_BOUND = 1.0

    /**
     * External measurements a run submits.
     *
     * @property label name of the kind in the printed tables.
     * @property mode which measurements the built-in updater of the processor applies.
     */
    enum class Aiding(val label: String, val mode: RangeUpdateMode) {
        /** No measurement: the only corrections are the built-in ones (zero updates). */
        NONE("none", RangeUpdateMode.FIXES),

        /**
         * The synthetic position fixes of the scenario (`σ = 4 m` every 3 s, delivered 0.5 s
         * later) with the seeds of [INDEPENDENT_FIX_SEEDS].
         */
        FIXES("fixes", RangeUpdateMode.FIXES),

        /**
         * Ranges to the 5 access points of the office every 1 s, delivered 0.1 s later, with
         * white noise of 0.75 m and no offset, generated with the seeds of
         * [INDEPENDENT_FIX_SEEDS] as `RangeScenariosTest` does.
         */
        RANGES("ranges", RangeUpdateMode.RANGES)
    }

    /**
     * Measurements of one run, ordered by delivery time.
     *
     * @param data realisation of the scenario.
     * @param streams streams of [data].
     * @param aiding kind of measurements.
     * @return the measurements to enqueue, each one at its delivery time; empty for
     * [Aiding.NONE].
     */
    fun pending(data: WalkingWifiScenario.Data, streams: Streams, aiding: Aiding): List<Pending> {
        val pending = when (aiding) {
            Aiding.NONE -> emptyList()
            Aiding.FIXES -> streams.fixes(FixNoise.INDEPENDENT).map {
                Pending(it.deliveryNs, it.measurement, null)
            }
            Aiding.RANGES -> {
                val errors = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0)
                val seed = INDEPENDENT_FIX_SEEDS[(data.seed - 1).toInt()]
                RttRangeSimulator.simulate(data.trajectory, data.floorPlan, errors, seed)
                    // a caller drops the (rare) negative distance of a close access point
                    .filter { it.distanceMeters >= 0.0 }
                    .map {
                        Pending(
                            it.deliveryTimestampNs, null, ExternalRunFixture.rangeOf(it, data.floorPlan)
                        )
                    }
            }
        }
        return pending.sortedBy { it.deliveryNs }
    }

    /**
     * True height of the device above the floor of the map at each sample of a run.
     *
     * @param data realisation of the scenario.
     * @param streams streams of [data].
     * @return the heights, in meters, one per sample of [streams].
     */
    fun trueHeights(data: WalkingWifiScenario.Data, streams: Streams) =
        DoubleArray(streams.simulatedSamples.size) {
            data.floorPlan.frame.enuToMap(streams.simulatedSamples[it].truth.positionEnu)[2]
        }

    /**
     * Processor of a run: default filter settings (with the update mode of [aiding]), the true
     * start velocity and, when there are [externalSettings], heading aiding with the known
     * alignment of the office (map x east, y north, the start at its true place).
     *
     * @param streams streams of the run.
     * @param aiding kind of measurements the run submits.
     * @param externalSettings settings of the queue and of the history, or `null` for a processor
     * without external measurements (and without heading aiding, which needs them).
     * @return a new processor.
     */
    fun processor(
        streams: Streams,
        aiding: Aiding,
        externalSettings: ExternalMeasurementSettings? = ExternalMeasurementSettings()
    ): LocalPoseProcessor {
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = PoseFilterSettings(rangeUpdateMode = aiding.mode),
            externalSettings = externalSettings,
            headingAidingSettings = externalSettings?.let { HeadingAidingSettings(alignmentKnown = true) }
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0], streams.trueMapY[0], streams.startHeight, TRUE_NED_ALIGNMENT_YAW_RAD
        )
        return processor
    }

    /**
     * Feeds a processor with the samples of a run, one per call of [step], enqueuing every
     * measurement at its delivery time, and keeps what is needed to say what a later query of a
     * past position must return.
     *
     * ## What is kept
     *
     * After the sample `k` the position `p_k` of [LocalPoseProcessor.getMapPosition] is stored
     * ([reported]). The change from `p_(k-1)` to `p_k` has three parts, and only the first one is
     * the motion of the device:
     *
     * - the propagation of the navigation equations, `½ dt (v_(k-1) + v_k⁻)`, with `v_k⁻` the
     *   velocity before any correction of the sample;
     * - the built-in corrections (the zero updates), which the processor applies before it calls
     *   its [LocalPoseProcessor.OnProcessedListener];
     * - the corrections of the external measurements, which it applies after that call.
     *
     * The **external** part `e_k` is measured exactly and without the history: it is the position
     * read after [LocalPoseProcessor.process] minus the one read inside the listener. The
     * **built-in** part cannot be isolated with the public interface, because the velocity before
     * the correction is not visible. Its estimate is `ẑ_k = p_k^L − p_(k-1) − ½ dt (v_(k-1) + v_k^L)`
     * with the position and the velocity read in the listener: it is exact (to rounding) when the
     * sample has no built-in correction and it misses `½ dt δv_k` when it has one, `δv_k` being the
     * correction of the velocity. That miss is bounded by `½ dt (|v_k^L| + |v_(k-1)| + dt a)` with
     * `a =` [REST_ACCELERATION_BOUND], which is the slack of the sample when the processor reports
     * the device as stationary and zero otherwise (zero updates are only applied at rest).
     *
     * The three are kept as running sums, so [expected] and [slack] of any pair of samples cost
     * nothing. Nothing is allocated by [step].
     *
     * @param streams streams of the run.
     * @param processor processor to feed; its `processorListener` is replaced.
     * @param pending measurements to enqueue, ordered by delivery time.
     * @param source attitude given to the processor.
     */
    class Replay(
        private val streams: Streams,
        val processor: LocalPoseProcessor,
        private val pending: List<Pending> = emptyList(),
        source: Source = Source.TRUE
    ) {
        /** Number of samples of the run. */
        val size = streams.timestamps.size

        /** Number of samples already given to the processor. */
        var count = 0
            private set

        /** Number of measurements that the queue of the processor did not take. */
        var notQueued = 0
            private set

        /**
         * Index of the first sample given to the processor, or -1 before it: an estimated
         * attitude source ([Source.KALMAN]) gives no attitude for its first samples, which are
         * skipped (nothing is stored for them and a query of their time is not available).
         */
        var first = -1
            private set

        /** Position reported after each sample, 3 values per sample, in the map and meters. */
        private val reported = DoubleArray(size * COMPONENTS)

        /** Sum of the external corrections up to each sample, 3 values per sample, in meters. */
        private val external = DoubleArray(size * COMPONENTS)

        /** Sum of the estimated built-in corrections up to each sample, 3 values per sample. */
        private val builtIn = DoubleArray(size * COMPONENTS)

        /** Sum of the slack of the built-in estimate up to each sample, in meters. */
        private val slackSum = DoubleArray(size)

        /** Number of samples up to each one at which the processor reported rest. */
        private val stationarySum = IntArray(size)

        /** Attitude of each sample, body to NED. */
        private val attitudes = streams.attitudes(source)

        /** Position read inside the listener of the processor, in the map. */
        private val listenerPosition = DoubleArray(COMPONENTS)

        /** Velocity read inside the listener of the processor, in the map. */
        private val listenerVelocity = DoubleArray(COMPONENTS)

        /** Position read after the sample, in the map. */
        private val position = DoubleArray(COMPONENTS)

        /** Velocity read after the sample, in the map. */
        private val velocity = DoubleArray(COMPONENTS)

        /** Velocity read after the previous sample, in the map. */
        private val previousVelocity = DoubleArray(COMPONENTS)

        /** Whether the listener of the processor was called for the current sample. */
        private var notified = false

        /** Index of the next measurement to enqueue. */
        private var nextPending = 0

        init {
            processor.processorListener = LocalPoseProcessor.OnProcessedListener { _, _, _ ->
                processor.getMapPosition(listenerPosition)
                processor.getMapVelocity(listenerVelocity)
                notified = true
            }
        }

        /**
         * Gives the next sample to the processor, after the measurements delivered up to its
         * time, and stores its position and the corrections of the sample.
         *
         * @return index of the sample, processed unless the attitude source had no attitude for
         * it (see [first]).
         * @throws IllegalStateException if every sample was already processed, or if the attitude
         * source gives no attitude after it gave one.
         */
        fun step(): Int {
            val k = count
            check(k < size) { "no samples left" }
            val timestamp = streams.timestamps[k]
            while (nextPending < pending.size && pending[nextPending].deliveryNs <= timestamp) {
                val item = pending[nextPending]
                val fix = item.fix
                val range = item.range
                val queued = if (fix != null) {
                    processor.enqueue(fix)
                } else {
                    range != null && processor.enqueue(range)
                }
                if (!queued) {
                    notQueued++
                }
                nextPending++
            }
            notified = false
            val attitude = attitudes[k]
            if (attitude == null) {
                // the source has no attitude yet: the sample is not given to the processor
                check(first < 0) { "the attitude source stopped giving an attitude" }
                count = k + 1
                return k
            }
            if (first < 0) {
                first = k
            }
            processor.process(attitude, streams.accelerometer[k], streams.gyroscope[k], timestamp)
            processor.getMapPosition(position)
            processor.getMapVelocity(velocity)

            val offset = k * COMPONENTS
            if (k > first) {
                val before = offset - COMPONENTS
                var bound = 0.0
                if (notified) {
                    val halfDt = 0.5 * (timestamp - streams.timestamps[k - 1]) * NANOS_TO_SECONDS
                    for (c in 0 until COMPONENTS) {
                        external[offset + c] = external[before + c] + position[c] - listenerPosition[c]
                        builtIn[offset + c] = builtIn[before + c] + listenerPosition[c] -
                                reported[before + c] -
                                halfDt * (previousVelocity[c] + listenerVelocity[c])
                    }
                    if (processor.isStationary) {
                        bound = halfDt * (norm(listenerVelocity) + norm(previousVelocity) +
                                2.0 * halfDt * REST_ACCELERATION_BOUND)
                    }
                } else {
                    for (c in 0 until COMPONENTS) {
                        external[offset + c] = external[before + c]
                        builtIn[offset + c] = builtIn[before + c]
                    }
                }
                slackSum[k] = slackSum[k - 1] + bound
                stationarySum[k] = stationarySum[k - 1] + if (notified && processor.isStationary) 1 else 0
            }
            for (c in 0 until COMPONENTS) {
                reported[offset + c] = position[c]
                previousVelocity[c] = velocity[c]
            }
            count = k + 1
            return k
        }

        /**
         * Timestamp of a sample.
         *
         * @param index index of the sample.
         * @return its time in nanoseconds.
         */
        fun timestampNs(index: Int) = streams.timestamps[index]

        /**
         * Gets the position the processor reported after a sample.
         *
         * @param index index of a processed sample.
         * @param result array of 3 values that receives the position in the map, in meters.
         */
        fun reported(index: Int, result: DoubleArray) {
            val offset = index * COMPONENTS
            for (c in 0 until COMPONENTS) {
                result[c] = reported[offset + c]
            }
        }

        /**
         * Gets the sum of the external corrections applied after a sample and up to a later one:
         * `Σ e_k` for `from < k <= to`.
         *
         * @param from index of the earlier sample.
         * @param to index of the later sample.
         * @param result array of 3 values that receives the sum in the map, in meters.
         */
        fun externalCorrection(from: Int, to: Int, result: DoubleArray) {
            for (c in 0 until COMPONENTS) {
                result[c] = external[to * COMPONENTS + c] - external[from * COMPONENTS + c]
            }
        }

        /**
         * Gets the position that a query of the time of the sample [from] must return after the
         * sample [to]: the position reported then plus every correction applied since, external
         * (exact) and built-in (estimated, see the description of the class).
         *
         * @param from index of the sample whose time is queried.
         * @param to index of the last processed sample at the time of the query.
         * @param result array of 3 values that receives the position in the map, in meters.
         */
        fun expected(from: Int, to: Int, result: DoubleArray) {
            val a = from * COMPONENTS
            val b = to * COMPONENTS
            for (c in 0 until COMPONENTS) {
                result[c] = reported[a + c] + external[b + c] - external[a + c] +
                        builtIn[b + c] - builtIn[a + c]
            }
        }

        /**
         * Gets how much of the built-in corrections applied after the sample [from] and up to
         * [to] the estimate of [expected] can miss.
         *
         * @param from index of the earlier sample.
         * @param to index of the later sample.
         * @return the slack in meters; zero when the processor reported no rest in between.
         */
        fun slack(from: Int, to: Int) = slackSum[to] - slackSum[from]

        /**
         * Gets the number of samples after [from] and up to [to] at which the processor reported
         * the device as stationary, the only ones with built-in corrections.
         *
         * @param from index of the earlier sample.
         * @param to index of the later sample.
         * @return the number of samples.
         */
        fun stationaryCount(from: Int, to: Int) = stationarySum[to] - stationarySum[from]

        /**
         * Euclidean norm of a vector of 3 components.
         *
         * @param vector the vector.
         * @return its norm.
         */
        private fun norm(vector: DoubleArray) =
            sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2])
    }
}
