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

import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.simulation.FixAvailability
import com.irurueta.android.navigation.inertial.simulation.FixCondition
import com.irurueta.android.navigation.inertial.simulation.FloorPlan
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.MapOffset
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory

/**
 * Inertial samples and measurements of the walks of [IndoorOutdoorWalk], with two sources of
 * positioning that do not cover the same places: ranges to the access points of the building,
 * only indoors, and position fixes of a receiver in the open, only outdoors.
 *
 * ## Streams
 *
 * - **Samples**: [SensorStreamSimulator.simulate] with [ImuErrorModel.TYPICAL_PHONE] and the seed
 *   of the run.
 * - **Ranges**: [RttRangeSimulator.simulate] with its default error model over the whole walk and
 *   the seed of the run, keeping those measured indoors and outside the gap.
 * - **Range fixes**: [PositionFixSimulator.fromRanges] of those ranges, with the window and latency
 *   of [WalkingWifiScenario]. They are the reference of the indoor source alone and are never meant
 *   to be submitted to a filter.
 * - **Outdoor fixes**: [PositionFixSimulator.synthetic] with [SyntheticFixSettings.outdoor] and the
 *   offset of the options: none indoors nor in the gap, degraded outdoors within
 *   [Options.degradedRadiusMeters] of the door.
 *
 * ## Gap
 *
 * A stretch without any measurement of any source (the inertial samples go on), centred in the time
 * spent outdoors: `[tExit + (tEntry − tExit − gap) / 2, … + gap)`, the end excluded so that a gap
 * of 0 removes nothing. The outdoor walk has none.
 *
 * ## Seeds
 *
 * Samples and ranges take the seed of the run and mix it as their simulators do. The outdoor fixes
 * take [RttRangeSimulator.streamSeed] of the seed and the name of the source, never `seed + k`, so
 * that their errors are not those of another source or of another run.
 */
internal object IndoorOutdoorScenario {

    /** Name of the stream of the outdoor fixes, mixed with the seed of the run. */
    const val OUTDOOR_STREAM_NAME = "outdoor"

    /** Index of the stream of the outdoor fixes. */
    private const val OUTDOOR_STREAM = 1L

    /** Step of the search of the instants at which the walls are crossed, in seconds. */
    private const val SEARCH_STEP_SECONDS = 0.01

    /** Bisections that refine an instant at which a wall is crossed. */
    private const val BISECTIONS = 30

    /**
     * Run of the walk that goes from indoors to outdoors and back ([IndoorOutdoorWalk.trajectory]).
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param seed seed of the run.
     * @param options conditions of the measurements.
     * @return the run; its streams are simulated when first read.
     * @throws IllegalArgumentException if the gap is longer than the time spent outdoors.
     */
    fun standard(rateHz: Int, seed: Long = 1, options: Options = Options()): Data {
        val trajectory = IndoorOutdoorWalk.trajectory()
        val crossings = crossings(trajectory)
        check(crossings.size == 2) { "the walk must leave the building once and enter it once" }
        val exit = crossings[0]
        val entry = crossings[1]
        require(options.gapSeconds <= entry - exit) {
            "gapSeconds must not be longer than the time spent outdoors"
        }
        val gapStart = exit + (entry - exit - options.gapSeconds) / 2.0
        return Data(
            trajectory, rateHz, seed, options, exit, entry, gapStart, gapStart + options.gapSeconds
        )
    }

    /**
     * Run of the walk that is always outdoors ([IndoorOutdoorWalk.outdoorTrajectory]): it has no
     * gap, no offset and no range.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param seed seed of the run.
     * @return the run; its streams are simulated when first read.
     */
    fun outdoor(rateHz: Int, seed: Long = 1): Data = Data(
        IndoorOutdoorWalk.outdoorTrajectory(), rateHz, seed, Options(gapSeconds = 0.0),
        null, null, null, null
    )

    /**
     * Instants at which a trajectory crosses the walls of the building.
     *
     * @param trajectory trajectory, whose ENU frame is the map frame.
     * @return instants in seconds, in order.
     */
    private fun crossings(trajectory: WalkingTrajectory): List<Double> =
        changes(0.0, trajectory.durationSeconds) {
            IndoorOutdoorWalk.isIndoors(trajectory.truthAt(it).positionEnu)
        }

    /**
     * Instants at which a condition changes.
     *
     * @param from start of the search, in seconds.
     * @param to end of the search, in seconds.
     * @param condition condition at an instant; changes shorter than [SEARCH_STEP_SECONDS] can be
     * missed.
     * @return first instants with the new value, in order.
     */
    private fun changes(from: Double, to: Double, condition: (Double) -> Boolean): List<Double> {
        val result = ArrayList<Double>()
        var previous = from
        var value = condition(previous)
        while (previous < to) {
            val next = minOf(previous + SEARCH_STEP_SECONDS, to)
            if (condition(next) != value) {
                var low = previous
                var high = next
                repeat(BISECTIONS) {
                    val middle = (low + high) / 2.0
                    if (condition(middle) == value) low = middle else high = middle
                }
                result.add(high)
                value = !value
            }
            previous = next
        }
        return result
    }

    /**
     * Conditions of the measurements of [standard]. The defaults are the starting guesses of issue
     * #112: none was measured on a device nor taken from a verified reference.
     *
     * @property offset offset of the coordinates of the outdoor fixes from the map frame. Default
     * none (guess; 1, 3 and 5 m are the values to try).
     * @property gapSeconds length of the gap without any measurement, in seconds. Default 60 s.
     * @property degradedRadiusMeters distance to the door within which the outdoor fixes are
     * degraded, in meters. Default 10 m.
     * @property degradedErrorFactor factor of the real error of a degraded fix. Default 3.
     * @property degradedReportedAccuracyFactor factor of the reported standard deviation of a
     * degraded fix. Default 1.5, so that it claims to be twice better than it is.
     * @throws IllegalArgumentException if a length or time is not finite or is negative, or a
     * factor is not finite and positive.
     */
    class Options(
        val offset: MapOffset = MapOffset.NONE,
        val gapSeconds: Double = 60.0,
        val degradedRadiusMeters: Double = 10.0,
        val degradedErrorFactor: Double = 3.0,
        val degradedReportedAccuracyFactor: Double = 1.5
    ) {
        /** Condition of a degraded fix. */
        val degradedCondition = FixCondition(
            available = true,
            errorFactor = degradedErrorFactor,
            reportedAccuracyFactor = degradedReportedAccuracyFactor
        )

        init {
            require(gapSeconds.isFinite() && gapSeconds >= 0.0) {
                "gapSeconds must be finite and not negative"
            }
            require(degradedRadiusMeters.isFinite() && degradedRadiusMeters >= 0.0) {
                "degradedRadiusMeters must be finite and not negative"
            }
        }
    }

    /**
     * One run. Every stream is simulated when first read and kept.
     *
     * @property trajectory ground truth (ENU, equal to the map frame).
     * @property rateHz rate of the inertial samples, in hertz.
     * @property seed seed of the run.
     * @property options conditions of the measurements.
     * @property exitSeconds instant the building is left, or `null` for the outdoor walk.
     * @property entrySeconds instant the building is entered again, or `null` for the outdoor walk.
     * @property gapStartSeconds start of the gap (included), or `null` for the outdoor walk.
     * @property gapEndSeconds end of the gap (excluded), or `null` for the outdoor walk.
     */
    class Data(
        val trajectory: WalkingTrajectory,
        val rateHz: Int,
        val seed: Long,
        val options: Options,
        val exitSeconds: Double?,
        val entrySeconds: Double?,
        val gapStartSeconds: Double?,
        val gapEndSeconds: Double?
    ) {
        /** Plan of the building, with the map frame and the access points. */
        val floorPlan: FloorPlan = FloorPlans.office()

        /** Geographic reference of the map. */
        val geoReference: MapGeoReference = IndoorOutdoorWalk.geoReference()

        /** Where and how well outdoor fixes are obtained. */
        val availability = FixAvailability { timeSeconds, truePositionMap ->
            when {
                isInGap(timeSeconds) || IndoorOutdoorWalk.isIndoors(truePositionMap) ->
                    FixCondition(available = false)

                IndoorOutdoorWalk.doorDistance(truePositionMap) <= options.degradedRadiusMeters ->
                    options.degradedCondition

                else -> FixCondition(available = true)
            }
        }

        /**
         * Instant the walker, outdoors, leaves the degraded zone around the door (the disc of
         * [Options.degradedRadiusMeters]) for the first time, or `null` if it never does or the
         * walk does not leave the building. The zone is entered at [exitSeconds].
         */
        val degradedZoneLeftSeconds: Double? by lazy { degradedZoneChange(inside = false) }

        /**
         * Instant the walker, outdoors, enters the degraded zone for the last time, or `null` if
         * it never does or the walk does not leave the building. The zone is left at
         * [entrySeconds].
         */
        val degradedZoneEnteredSeconds: Double? by lazy { degradedZoneChange(inside = true) }

        /** Inertial samples. */
        val samples: List<SimulatedSample> by lazy {
            SensorStreamSimulator.simulate(
                trajectory, rateHz, ImuErrorModel.TYPICAL_PHONE, seed = seed
            )
        }

        /** Ranges, measured indoors and outside the gap. */
        val ranges: List<SimulatedRange> by lazy {
            RttRangeSimulator.simulate(trajectory, floorPlan, seed = seed).filter {
                val t = secondsOf(it.timestampNs)
                !isInGap(t) && IndoorOutdoorWalk.isIndoors(trajectory.truthAt(t).positionEnu)
            }
        }

        /** Fixes solved from [ranges]: the indoor source alone, not to be submitted. */
        val rangeFixes: List<SimulatedPositionFix> by lazy {
            PositionFixSimulator.fromRanges(
                trajectory,
                ranges,
                floorPlan,
                WalkingWifiScenario.RANGE_FIX_PERIOD_SECONDS,
                WalkingWifiScenario.RANGE_FIX_LATENCY_SECONDS
            )
        }

        /** Fixes of the outdoor source. */
        val outdoorFixes: List<SimulatedPositionFix> by lazy { outdoorFixes(options.offset) }

        /**
         * Tells whether an instant is inside the gap.
         *
         * @param timeSeconds time of the trajectory, in seconds.
         * @return true from the start of the gap, included, to its end, excluded.
         */
        fun isInGap(timeSeconds: Double): Boolean {
            val start = gapStartSeconds ?: return false
            val end = gapEndSeconds ?: return false
            return timeSeconds >= start && timeSeconds < end
        }

        /**
         * Time of the trajectory of a timestamp of a measurement or a sample.
         *
         * @param timestampNs timestamp in the time base of the samples, in nanoseconds.
         * @return time in seconds.
         */
        fun secondsOf(timestampNs: Long): Double =
            (timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND

        /**
         * Simulates outdoor fixes with the availability of this run, for example to compare the
         * coordinates of two systems or to separate the parts of the error.
         *
         * @param offset offset of the coordinates of the fixes from the map frame.
         * @param settings settings of the fixes.
         * @param streamName name of the random stream; [outdoorFixes] uses [OUTDOOR_STREAM_NAME].
         * @return fixes ordered by time.
         */
        fun outdoorFixes(
            offset: MapOffset,
            settings: SyntheticFixSettings = SyntheticFixSettings.outdoor(),
            streamName: String = OUTDOOR_STREAM_NAME
        ): List<SimulatedPositionFix> = PositionFixSimulator.synthetic(
            trajectory,
            floorPlan,
            settings,
            RttRangeSimulator.streamSeed(seed, streamName, OUTDOOR_STREAM),
            availability,
            offset
        )

        /**
         * Crossing of the border of the degraded zone between exit and entry.
         *
         * @param inside true for the last time the zone is entered, false for the first time it
         * is left.
         * @return instant in seconds, or `null` if there is none.
         */
        private fun degradedZoneChange(inside: Boolean): Double? {
            val from = exitSeconds ?: return null
            val to = entrySeconds ?: return null
            fun insideAt(t: Double) = IndoorOutdoorWalk.doorDistance(
                trajectory.truthAt(t).positionEnu
            ) <= options.degradedRadiusMeters

            val changes = changes(from, to) { insideAt(it) }
            return if (inside) {
                changes.lastOrNull { insideAt(it) }
            } else {
                changes.firstOrNull { !insideAt(it) }
            }
        }
    }

    /** Nanoseconds in one second. */
    private const val NANOS_PER_SECOND = 1.0e9
}
