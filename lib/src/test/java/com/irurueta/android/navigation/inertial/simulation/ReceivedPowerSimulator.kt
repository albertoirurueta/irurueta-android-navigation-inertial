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
package com.irurueta.android.navigation.inertial.simulation

import java.util.Random
import kotlin.math.ceil
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Error model of the received powers (RSSI) that [ReceivedPowerSimulator] produces.
 *
 * The power measured from one source at the time `t` the source was seen is
 *
 * ```
 * Pr = n' · kdB + Pt' − 10 · n' · log10(d_true) + s
 * Pt' = Pt + e_Pt,    n' = n + e_n
 * ```
 *
 * with the nominal `Pt`, `n` and `kdB` of a [PathLossModel] (the model an estimator believes) and
 *
 * - `e_Pt`: **error of the transmitted power** of the source, a constant for the whole run,
 *   `N(0, transmittedPowerErrorStdDb²)`, drawn once per source. It models a transmitted power or
 *   an antenna gain that differs from the nominal one. It shifts every power of the source by the
 *   same number of dB, so the distance is wrong by a constant factor `10^(−e_Pt / (10 n))` (an
 *   excess of power makes the source look closer).
 * - `e_n`: **error of the path loss exponent**, a constant for the whole run,
 *   `N(0, pathLossExponentErrorStd²)`, drawn once per source and limited so that `n'` is not
 *   below [MIN_EXPONENT]. It makes the error of the distance depend on the distance itself.
 * - `s`: **shadowing**, in dB, a zero mean first-order Gauss-Markov process in the *travelled
 *   distance* of the device with standard deviation [shadowingStdDb] and decorrelation distance
 *   [decorrelationDistanceMeters] `d_c` (Gudmundson model): between two results seen with a path
 *   of length `Δs` between them, `s ← φ s + σ sqrt(1 − φ²) w`, `φ = e^(−Δs / d_c)`, `w ~ N(0, 1)`
 *   (see [RttRangeSimulator.gaussMarkovStep], with meters in place of seconds). The autocorrelation
 *   at a lag `Δs` is `σ² e^(−Δs / d_c)`, and a device that does not move keeps its shadowing.
 *   `d_c = 0` makes it white (independent for every result). Every source has its own process.
 *   The travelled distance is the length of the path of the trajectory between the two times
 *   the results refer to, integrated in steps of 0.05 s.
 *
 * Times. A scan is requested every [scanPeriodSeconds] from `t = 0`. The result of a source keeps
 * the time the source was last seen, so it is older than the scan: it refers to the time
 * `t_k − age`, with `age` uniform in `[ageSeconds − ageJitterSeconds, ageSeconds + ageJitterSeconds]`
 * (the time is not before the start of the trajectory), and that time, the position of the device
 * and the shadowing are those of the result. The result reaches the application `latency` after
 * the scan, with `latency` uniform in `latencySeconds ± latencyJitterSeconds`. Hence
 * `timestampNs` can be several seconds before `deliveryTimestampNs`, and
 * `deliveryTimestampNs − timestampNs = age + latency ≥ 0`.
 *
 * In addition a result is missing with probability [dropoutProbability], a source farther than
 * [maxRangeMeters] (at the time it was seen) is not heard, and the power can be rounded to a
 * multiple of [quantizationDb] (Android reports integer dBm). The standard deviation reported
 * with each result is `shadowingStdDb · reportedStdFactor`: it covers the shadowing only, not the
 * errors of `Pt` and `n`, and a factor other than 1 makes it wrong on purpose.
 *
 * Every parameter is a time, a probability, a length or a power, never a per-sample factor. The
 * defaults are orders of magnitude of indoor measurements, not values validated on a device.
 *
 * **Not modelled**: fast fading, the dependence of the shadowing on the geometry (walls), a
 * correlation between sources, the antenna pattern and orientation of the phone (the body of
 * the user attenuates by several dB), channel hopping and the clock drift between the time bases.
 *
 * @property shadowingStdDb standard deviation of the shadowing, in dB. Not negative.
 * @property decorrelationDistanceMeters decorrelation distance `d_c` of the shadowing, in meters.
 * Not negative; 0 makes the shadowing white.
 * @property transmittedPowerErrorStdDb standard deviation of the error of `Pt` of a source, in dB.
 * Not negative.
 * @property pathLossExponentErrorStd standard deviation of the error of `n` of a source. Not
 * negative.
 * @property scanPeriodSeconds time between scans, in seconds, in `(0, 60]`.
 * @property ageSeconds mean age of a result (time since the source was seen), in seconds. Not
 * negative.
 * @property ageJitterSeconds half-width of the uniform variation of the age, in seconds, in
 * `[0, ageSeconds]`.
 * @property latencySeconds mean time from the scan to the delivery of its results, in seconds.
 * Not negative.
 * @property latencyJitterSeconds half-width of the uniform variation of the latency, in seconds,
 * in `[0, latencySeconds]`.
 * @property dropoutProbability probability that a source in range gives no result in a scan, in
 * `[0, 1]`.
 * @property maxRangeMeters true distance beyond which a source is not heard, in meters. Positive.
 * @property reportedStdFactor ratio between the reported and the true standard deviation of the
 * shadowing. Positive.
 * @property quantizationDb quantisation step of the reported power, in dB. Not negative; 0 does
 * not quantise.
 * @throws IllegalArgumentException if any value is not finite or is out of the stated range.
 */
class ReceivedPowerErrorModel(
    val shadowingStdDb: Double = 4.0,
    val decorrelationDistanceMeters: Double = 5.0,
    val transmittedPowerErrorStdDb: Double = 0.0,
    val pathLossExponentErrorStd: Double = 0.0,
    val scanPeriodSeconds: Double = 5.0,
    val ageSeconds: Double = 1.0,
    val ageJitterSeconds: Double = 0.5,
    val latencySeconds: Double = 0.2,
    val latencyJitterSeconds: Double = 0.0,
    val dropoutProbability: Double = 0.0,
    val maxRangeMeters: Double = 40.0,
    val reportedStdFactor: Double = 1.0,
    val quantizationDb: Double = 0.0
) {
    init {
        require(shadowingStdDb.isFinite() && shadowingStdDb >= 0.0) {
            "shadowingStdDb must be finite and not negative"
        }
        require(decorrelationDistanceMeters.isFinite() && decorrelationDistanceMeters >= 0.0) {
            "decorrelationDistanceMeters must be finite and not negative"
        }
        require(transmittedPowerErrorStdDb.isFinite() && transmittedPowerErrorStdDb >= 0.0) {
            "transmittedPowerErrorStdDb must be finite and not negative"
        }
        require(pathLossExponentErrorStd.isFinite() && pathLossExponentErrorStd >= 0.0) {
            "pathLossExponentErrorStd must be finite and not negative"
        }
        require(scanPeriodSeconds > 0.0 && scanPeriodSeconds <= MAX_SCAN_PERIOD_SECONDS) {
            "scanPeriodSeconds must be in (0, 60]"
        }
        require(ageSeconds.isFinite() && ageSeconds >= 0.0) {
            "ageSeconds must be finite and not negative"
        }
        require(ageJitterSeconds in 0.0..ageSeconds) {
            "ageJitterSeconds must be in [0, ageSeconds]"
        }
        require(latencySeconds.isFinite() && latencySeconds >= 0.0) {
            "latencySeconds must be finite and not negative"
        }
        require(latencyJitterSeconds in 0.0..latencySeconds) {
            "latencyJitterSeconds must be in [0, latencySeconds]"
        }
        require(dropoutProbability in 0.0..1.0) { "dropoutProbability must be in [0, 1]" }
        require(maxRangeMeters.isFinite() && maxRangeMeters > 0.0) {
            "maxRangeMeters must be finite and positive"
        }
        require(reportedStdFactor.isFinite() && reportedStdFactor > 0.0) {
            "reportedStdFactor must be finite and positive"
        }
        require(quantizationDb.isFinite() && quantizationDb >= 0.0) {
            "quantizationDb must be finite and not negative"
        }
    }

    /**
     * Standard deviation reported with every power, in dB: `shadowingStdDb · reportedStdFactor`.
     */
    val reportedStdDb: Double
        get() = shadowingStdDb * reportedStdFactor

    companion object {
        /** Longest scan period accepted, in seconds. */
        const val MAX_SCAN_PERIOD_SECONDS = 60.0

        /** Smallest path loss exponent of a source after adding its error. */
        const val MIN_EXPONENT = 0.5
    }
}

/**
 * One simulated received power, together with the ground truth needed to judge it.
 *
 * Times are in nanoseconds in the time base of the IMU samples of [SensorStreamSimulator].
 *
 * @property sourceId identifier of the source (an access point of the [FloorPlan]).
 * @property timestampNs time the source was seen, which the power refers to.
 * @property deliveryTimestampNs time at which the application receives the power. Not before
 * [timestampNs].
 * @property powerDbm received power, in dBm.
 * @property reportedStdDb standard deviation reported with the power, in dB.
 * @property trueDistanceMeters true distance between the device and the source at [timestampNs],
 * in meters.
 */
class SimulatedPower(
    val sourceId: String,
    val timestampNs: Long,
    val deliveryTimestampNs: Long,
    val powerDbm: Double,
    val reportedStdDb: Double,
    val trueDistanceMeters: Double
)

/**
 * Synthesises the received powers that a device following an analytic [Trajectory] would measure
 * from the access points of a [FloorPlan], with the log-distance model of [PathLossModel].
 *
 * **Times.** Scans happen at `t_k = k · scanPeriodSeconds`, from `t = 0` while `t_k` is not past
 * the duration of the trajectory. Each source gives, at every scan, a result that refers to
 * `max(0, t_k − age)` and is delivered at `t_k + latency`; see [ReceivedPowerErrorModel]. The
 * timestamps are `START_TIMESTAMP_NS + round(t · 1e9)`. Results are ordered by scan and, within
 * one scan, by the order of the access points in the plan (so **not** by `timestampNs` when the
 * age has jitter, as on a device).
 *
 * **True distance.** The truth position at the time the source was seen is converted to the map
 * frame with [MapFrame.enuToMap] and the distance is the Euclidean distance to
 * [AccessPoint.positionMap]. A source farther than [ReceivedPowerErrorModel.maxRangeMeters] gives
 * no result. The power is computed with the nominal model plus the errors of `Pt` and `n` of the
 * source, at no less than [MIN_DISTANCE_METERS] from it.
 *
 * **Randomness.** All of it is seeded, so the result is deterministic. As in [RttRangeSimulator],
 * each access point has two `java.util.Random` generators of its own, whose seeds come from
 * [RttRangeSimulator.streamSeed] (the SplitMix64 finalizer of `seed`, the identifier of the access
 * point and the stream), so that adding, removing or reordering access points does not change the
 * results of the others:
 * - the *measurement* generator draws the errors of `Pt` and `n` once and then, for every scan,
 *   the dropout, the age jitter and the latency jitter;
 * - the *shadowing* generator draws the initial shadowing and then, for every scan, its
 *   innovation.
 *
 * Every draw is made whether it is used or not, so changing one parameter does not change the
 * realisation of the other terms.
 */
object ReceivedPowerSimulator {

    /** Closest distance to a source used to compute a power, in meters. */
    const val MIN_DISTANCE_METERS = 0.1

    /** Nanoseconds in one second, to convert the times of the trajectory to timestamps. */
    private const val NANOS_PER_SECOND = 1.0e9

    /** Tolerance, in scans, so that a duration that is a multiple of the period includes it. */
    private const val COUNT_EPSILON = 1e-9

    /** Step used to integrate the travelled distance, in seconds. */
    private const val PATH_STEP_SECONDS = 0.05

    /** Stream index of the measurement generator of an access point. */
    private const val MEASUREMENT_STREAM = 1L

    /** Stream index of the shadowing generator of an access point. */
    private const val SHADOWING_STREAM = 2L

    /**
     * Simulates the powers of a trajectory.
     *
     * @param trajectory ground truth trajectory (ENU).
     * @param floorPlan plan with the map frame and the access points.
     * @param errors error model of the powers.
     * @param pathLoss nominal path loss model, the one an estimator would use.
     * @param seed seed of the random generators.
     * @return powers ordered by scan and, within one scan, by the order of the access points in the
     * plan. Empty if the plan has no access points.
     */
    fun simulate(
        trajectory: Trajectory,
        floorPlan: FloorPlan,
        errors: ReceivedPowerErrorModel = ReceivedPowerErrorModel(),
        pathLoss: PathLossModel = PathLossModel(),
        seed: Long = 1
    ): List<SimulatedPower> {
        val period = errors.scanPeriodSeconds
        val duration = trajectory.durationSeconds
        val count = (duration / period + COUNT_EPSILON).toInt() + 1
        val channels = floorPlan.accessPoints.map { Channel(it, errors, pathLoss, seed) }

        val result = ArrayList<SimulatedPower>(count * channels.size)
        for (k in 0 until count) {
            val scanTime = min(k * period, duration)
            for (channel in channels) {
                val power = channel.measure(trajectory, floorPlan.frame, scanTime)
                if (power != null) {
                    result.add(power)
                }
            }
        }
        return result
    }

    /**
     * Gets the length of the path of a trajectory between two times, integrated with steps of
     * 0.05 s as the sum of the distances between consecutive positions.
     *
     * @param trajectory ground truth trajectory.
     * @param from first time, in seconds.
     * @param to second time, in seconds. It can be before [from].
     * @return length of the path, in meters. Not negative.
     */
    internal fun pathLength(trajectory: Trajectory, from: Double, to: Double): Double {
        val start = min(from, to)
        val span = max(from, to) - start
        val steps = max(1, ceil(span / PATH_STEP_SECONDS).toInt())
        var previous = trajectory.truthAt(start).positionEnu
        var length = 0.0
        for (i in 1..steps) {
            val current = trajectory.truthAt(start + span * i / steps).positionEnu
            length += distance(previous, current)
            previous = current
        }
        return length
    }

    /**
     * Euclidean distance between two positions of the same frame.
     *
     * @param a first position, 3 components.
     * @param b second position, 3 components.
     * @return distance, in the units of the positions.
     */
    private fun distance(a: DoubleArray, b: DoubleArray): Double {
        val dx = a[0] - b[0]
        val dy = a[1] - b[1]
        val dz = a[2] - b[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    /**
     * State of the reception from one access point: its generators, its real path loss model and
     * its shadowing.
     *
     * @property accessPoint access point of the channel.
     * @property errors error model.
     * @param nominal nominal path loss model.
     * @param seed seed of the run.
     */
    private class Channel(
        private val accessPoint: AccessPoint,
        private val errors: ReceivedPowerErrorModel,
        nominal: PathLossModel,
        seed: Long
    ) {
        /** Generator of the errors of `Pt` and `n`, dropout and the jitters. */
        private val measurementRandom = Random(
            RttRangeSimulator.streamSeed(seed, accessPoint.id, MEASUREMENT_STREAM)
        )

        /** Generator of the shadowing. */
        private val shadowingRandom = Random(
            RttRangeSimulator.streamSeed(seed, accessPoint.id, SHADOWING_STREAM)
        )

        /** Real path loss model of the source (nominal plus its constant errors). */
        private val real: PathLossModel

        /** Shadowing at the last result, in dB. */
        private var shadowing: Double

        /** Time the last result referred to, in seconds, or `null` before the first one. */
        private var lastSeenTime: Double? = null

        init {
            val powerError = errors.transmittedPowerErrorStdDb * measurementRandom.nextGaussian()
            val drawnExponentError =
                errors.pathLossExponentErrorStd * measurementRandom.nextGaussian()
            val exponentError = max(
                drawnExponentError,
                ReceivedPowerErrorModel.MIN_EXPONENT - nominal.pathLossExponent
            )
            real = nominal.perturbed(powerError, exponentError)
            shadowing = errors.shadowingStdDb * shadowingRandom.nextGaussian()
        }

        /**
         * Makes one scan.
         *
         * @param trajectory ground truth trajectory.
         * @param frame map frame of the plan.
         * @param scanTime time of the scan, in seconds.
         * @return the power, or `null` if the source is out of range or the result is dropped.
         */
        fun measure(trajectory: Trajectory, frame: MapFrame, scanTime: Double): SimulatedPower? {
            // fixed number of draws per scan, used or not
            val dropped = measurementRandom.nextDouble() < errors.dropoutProbability
            val age = errors.ageSeconds +
                    errors.ageJitterSeconds * (2.0 * measurementRandom.nextDouble() - 1.0)
            val latency = errors.latencySeconds +
                    errors.latencyJitterSeconds * (2.0 * measurementRandom.nextDouble() - 1.0)
            val innovation = shadowingRandom.nextGaussian()

            val seenTime = max(0.0, scanTime - age)
            val previous = lastSeenTime
            if (previous != null) {
                shadowing = RttRangeSimulator.gaussMarkovStep(
                    shadowing,
                    pathLength(trajectory, previous, seenTime),
                    errors.shadowingStdDb,
                    errors.decorrelationDistanceMeters,
                    innovation
                )
            }
            lastSeenTime = seenTime

            val positionMap = frame.enuToMap(trajectory.truthAt(seenTime).positionEnu)
            val trueDistance = distance(positionMap, accessPoint.positionMap)
            if (dropped || trueDistance > errors.maxRangeMeters) {
                return null
            }
            var power = real.power(max(trueDistance, MIN_DISTANCE_METERS)) + shadowing
            if (errors.quantizationDb > 0.0) {
                power = Math.round(power / errors.quantizationDb) * errors.quantizationDb
            }
            val timestampNs = SensorStreamSimulator.START_TIMESTAMP_NS +
                    (seenTime * NANOS_PER_SECOND).roundToLong()
            val deliveryNs = SensorStreamSimulator.START_TIMESTAMP_NS +
                    ((scanTime + latency) * NANOS_PER_SECOND).roundToLong()
            return SimulatedPower(
                accessPoint.id,
                timestampNs,
                max(timestampNs, deliveryNs),
                power,
                errors.reportedStdDb,
                trueDistance
            )
        }
    }
}
