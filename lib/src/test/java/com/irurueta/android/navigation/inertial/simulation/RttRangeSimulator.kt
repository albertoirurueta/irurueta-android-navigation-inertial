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
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Error model of the Wi-Fi RTT ranges that [RttRangeSimulator] produces.
 *
 * The range measured to one access point at time `t` is
 *
 * ```
 * d = d_true + o + n + b_nlos + e_outlier
 * ```
 *
 * - `d_true`: true distance between the device and the access point.
 * - `o`: **offset** of the access point, a constant for the whole run. It models the calibration
 *   error of the responder and of the phone chipset, which in practice makes ranges too long by a
 *   metre or so. It is drawn once per access point, uniformly in
 *   `[offsetMinMeters, offsetMaxMeters]`, unless [offsets] fixes it for that access point.
 * - `n`: **white noise**, `N(0, noiseStdMeters²)`, independent for every range.
 * - `b_nlos`: **non-line-of-sight bias**. Each access point has a two-state chain (line of sight or
 *   not). It is a continuous-time Markov chain with exponential holding times of mean
 *   [meanLineOfSightSeconds] and [meanNonLineOfSightSeconds], observed at the ranging instants:
 *   with `π = meanNlos / (meanLos + meanNlos)` (the share of time without line of sight, which is
 *   also the probability of the initial state) and `λ = 1 / meanLos + 1 / meanNlos`, the
 *   probability of being obstructed `Δt` after a known state `s` (1 obstructed, 0 not) is
 *   `π + (s − π) e^(−λ Δt)`. This is the exact transition of the chain, so its statistics do not
 *   depend on the ranging period. [meanNonLineOfSightSeconds] `= 0` means the path is never
 *   obstructed. While obstructed the bias is `max(0, nlosBiasMeanMeters + g)`: an obstructed path
 *   is longer than the straight one, never shorter. `g` is a first-order Gauss-Markov process
 *   (Groves, section 3.4.3) with standard deviation [nlosBiasStdMeters] and correlation time
 *   [nlosCorrelationSeconds], see [RttRangeSimulator.gaussMarkovStep]; it runs all the time,
 *   also with line of sight, so it is stationary.
 * - `e_outlier`: with probability [outlierProbability] per range, a positive error uniform in
 *   `[outlierMinMeters, outlierMaxMeters]` (a gross error such as a detection of a late multipath
 *   component).
 *
 * In addition a ranging request fails with probability [dropoutProbability], an access point
 * farther than [maxRangeMeters] is not in range, ranges are measured every
 * [rangingPeriodSeconds] and delivered `latencySeconds ± latencyJitterSeconds` later (uniform).
 *
 * The standard deviation reported with each range is `noiseStdMeters · reportedStdFactor`. It
 * covers the white noise only (not the offset, the non-line-of-sight bias or the outliers, as on a
 * device), and a factor other than 1 makes it wrong on purpose, to test estimators against an
 * optimistic or pessimistic report.
 *
 * Every parameter is a time, a probability or a length, never a per-sample factor. The defaults
 * are orders of magnitude taken from published 802.11mc measurements, not values validated on a
 * device.
 *
 * **Not modelled**: multipath fading (the noise does not depend on the place nor on the signal
 * strength), a bias or a noise that depends on the distance, the dependence of obstruction on
 * the geometry (the chain ignores walls and where the device is), any correlation between access
 * points, and the clock drift between the IMU and the Wi-Fi time base (both share one time base;
 * only a latency separates them).
 *
 * @property noiseStdMeters standard deviation of the white noise of a range, in meters. Not
 * negative.
 * @property offsetMinMeters lower limit of the offset drawn per access point, in meters.
 * @property offsetMaxMeters upper limit of the offset drawn per access point, in meters. Not below
 * [offsetMinMeters].
 * @property offsets offsets fixed by the caller, in meters, by access point identifier. An access
 * point that is not in the map draws its offset.
 * @property meanLineOfSightSeconds mean duration of a period with line of sight, in seconds.
 * Positive. Only used when [meanNonLineOfSightSeconds] is positive.
 * @property meanNonLineOfSightSeconds mean duration of a period without line of sight, in seconds.
 * Not negative; 0 means there is always line of sight.
 * @property nlosBiasMeanMeters mean of the non-line-of-sight bias before it is clipped at 0, in
 * meters.
 * @property nlosBiasStdMeters standard deviation of the Gauss-Markov term of the
 * non-line-of-sight bias, in meters. Not negative.
 * @property nlosCorrelationSeconds correlation time of the Gauss-Markov term, in seconds. Not
 * negative; 0 makes it white.
 * @property outlierProbability probability that a range is an outlier, in `[0, 1]`.
 * @property outlierMinMeters smallest outlier error, in meters. Not negative.
 * @property outlierMaxMeters largest outlier error, in meters. Not below [outlierMinMeters].
 * @property dropoutProbability probability that a ranging request to an access point in range
 * gives no result, in `[0, 1]`.
 * @property maxRangeMeters true distance beyond which an access point gives no range, in meters.
 * Positive.
 * @property rangingPeriodSeconds time between ranging requests, in seconds, in `[0.2, 5]`. Every
 * request ranges to all the access points at the same instant.
 * @property latencySeconds mean time from the measurement to its delivery, in seconds. Not
 * negative.
 * @property latencyJitterSeconds half-width of the uniform variation of the latency, in seconds,
 * in `[0, latencySeconds]` so that a range is never delivered before it is measured.
 * @property reportedStdFactor ratio between the reported and the true standard deviation of the
 * white noise. Positive.
 * @throws IllegalArgumentException if any value is not finite or is out of the stated range.
 */
class RttErrorModel(
    val noiseStdMeters: Double = 0.75,
    val offsetMinMeters: Double = 0.5,
    val offsetMaxMeters: Double = 2.0,
    val offsets: Map<String, Double> = emptyMap(),
    val meanLineOfSightSeconds: Double = 30.0,
    val meanNonLineOfSightSeconds: Double = 0.0,
    val nlosBiasMeanMeters: Double = 2.0,
    val nlosBiasStdMeters: Double = 1.0,
    val nlosCorrelationSeconds: Double = 5.0,
    val outlierProbability: Double = 0.0,
    val outlierMinMeters: Double = 5.0,
    val outlierMaxMeters: Double = 20.0,
    val dropoutProbability: Double = 0.0,
    val maxRangeMeters: Double = 40.0,
    val rangingPeriodSeconds: Double = 1.0,
    val latencySeconds: Double = 0.1,
    val latencyJitterSeconds: Double = 0.0,
    val reportedStdFactor: Double = 1.0
) {
    init {
        require(noiseStdMeters.isFinite() && noiseStdMeters >= 0.0) {
            "noiseStdMeters must be finite and not negative"
        }
        require(
            offsetMinMeters.isFinite() && offsetMaxMeters.isFinite() &&
                    offsetMinMeters <= offsetMaxMeters
        ) { "offsetMinMeters and offsetMaxMeters must be finite and ordered" }
        require(offsets.values.all { it.isFinite() }) { "offsets must be finite" }
        require(meanLineOfSightSeconds.isFinite() && meanLineOfSightSeconds > 0.0) {
            "meanLineOfSightSeconds must be finite and positive"
        }
        require(meanNonLineOfSightSeconds.isFinite() && meanNonLineOfSightSeconds >= 0.0) {
            "meanNonLineOfSightSeconds must be finite and not negative"
        }
        require(nlosBiasMeanMeters.isFinite()) { "nlosBiasMeanMeters must be finite" }
        require(nlosBiasStdMeters.isFinite() && nlosBiasStdMeters >= 0.0) {
            "nlosBiasStdMeters must be finite and not negative"
        }
        require(nlosCorrelationSeconds.isFinite() && nlosCorrelationSeconds >= 0.0) {
            "nlosCorrelationSeconds must be finite and not negative"
        }
        require(outlierProbability in 0.0..1.0) { "outlierProbability must be in [0, 1]" }
        require(
            outlierMinMeters.isFinite() && outlierMaxMeters.isFinite() &&
                    outlierMinMeters >= 0.0 && outlierMinMeters <= outlierMaxMeters
        ) { "outlierMinMeters and outlierMaxMeters must be finite, not negative and ordered" }
        require(dropoutProbability in 0.0..1.0) { "dropoutProbability must be in [0, 1]" }
        require(maxRangeMeters.isFinite() && maxRangeMeters > 0.0) {
            "maxRangeMeters must be finite and positive"
        }
        require(rangingPeriodSeconds in MIN_RANGING_PERIOD_SECONDS..MAX_RANGING_PERIOD_SECONDS) {
            "rangingPeriodSeconds must be in [0.2, 5]"
        }
        require(latencySeconds.isFinite() && latencySeconds >= 0.0) {
            "latencySeconds must be finite and not negative"
        }
        require(latencyJitterSeconds in 0.0..latencySeconds) {
            "latencyJitterSeconds must be in [0, latencySeconds]"
        }
        require(reportedStdFactor.isFinite() && reportedStdFactor > 0.0) {
            "reportedStdFactor must be finite and positive"
        }
    }

    /**
     * Standard deviation reported with every range, in meters:
     * `noiseStdMeters · reportedStdFactor`.
     */
    val reportedStdMeters: Double
        get() = noiseStdMeters * reportedStdFactor

    companion object {
        /** Shortest ranging period accepted, in seconds (5 requests per second). */
        const val MIN_RANGING_PERIOD_SECONDS = 0.2

        /** Longest ranging period accepted, in seconds. */
        const val MAX_RANGING_PERIOD_SECONDS = 5.0
    }
}

/**
 * Synthesises the Wi-Fi RTT ranges that a device following an analytic [Trajectory] would measure
 * to the access points of a [FloorPlan].
 *
 * **Times.** Ranging requests happen at `t_k = k · rangingPeriodSeconds`, from `t = 0` while
 * `t_k` is not past the duration of the trajectory. Every request ranges to all the access points
 * at the same instant, so their ranges share the timestamp
 * `START_TIMESTAMP_NS + round(t_k · 1e9)`, in the time base of the IMU samples of
 * [SensorStreamSimulator]. The delivery timestamp adds a latency drawn per range, uniform in
 * `[latencySeconds − latencyJitterSeconds, latencySeconds + latencyJitterSeconds]`.
 *
 * **True distance.** The truth position is converted to the map frame of the plan with
 * [MapFrame.enuToMap], which already gives the height above the floor, and the distance is the
 * Euclidean distance to [AccessPoint.positionMap] in that same frame (the conversion preserves
 * distances, so it equals the distance in ENU). An access point farther than
 * [RttErrorModel.maxRangeMeters] gives no range at that instant.
 *
 * **Errors.** See [RttErrorModel] for the measurement equation and every term.
 *
 * **Randomness.** All of it is seeded, so the result is deterministic. Each access point has two
 * `java.util.Random` generators of its own, whose seeds are derived from `seed` and the
 * identifier of the access point (not its index in the plan), so that adding, removing or
 * reordering access points does not change the ranges of the others:
 * - the *measurement* generator draws the offset once and then, for every request, the dropout,
 *   the white noise, the outlier decision, the outlier size and the latency jitter;
 * - the *obstruction* generator draws the initial state and the initial Gauss-Markov value and
 *   then, for every request, the state transition and the Gauss-Markov innovation.
 *
 * Every draw is made whether it is used or not (for example when the access point is out of
 * range or the probability is 0), so changing one parameter of the model does not change the
 * realisation of the other terms.
 */
object RttRangeSimulator {

    /** Nanoseconds in one second, to convert the times of the trajectory to timestamps. */
    private const val NANOS_PER_SECOND = 1.0e9

    /** Tolerance, in requests, so that a duration that is a multiple of the period includes it. */
    private const val COUNT_EPSILON = 1e-9

    /** Stream index of the measurement generator of an access point. */
    private const val MEASUREMENT_STREAM = 1L

    /** Stream index of the obstruction (state chain and Gauss-Markov) generator. */
    private const val OBSTRUCTION_STREAM = 2L

    /** Increment of the SplitMix64 generator (the golden ratio in 64 bits). */
    private const val GOLDEN_GAMMA = -0x61c8864680b583ebL

    /** First multiplier of the SplitMix64 finalizer. */
    private const val MIX_MULTIPLIER_1 = -0x40a7b892e31b1a47L

    /** Second multiplier of the SplitMix64 finalizer. */
    private const val MIX_MULTIPLIER_2 = -0x6b2fb644ecceee15L

    /**
     * Simulates the ranges of a trajectory.
     *
     * @param trajectory ground truth trajectory (ENU).
     * @param floorPlan plan with the map frame and the access points.
     * @param errors error model of the ranges.
     * @param seed seed of the random generators.
     * @return ranges ordered by measurement time and, within one instant, by the order of the
     * access points in the plan. Empty if the plan has no access points.
     */
    fun simulate(
        trajectory: Trajectory,
        floorPlan: FloorPlan,
        errors: RttErrorModel = RttErrorModel(),
        seed: Long = 1
    ): List<SimulatedRange> {
        val period = errors.rangingPeriodSeconds
        val count = (trajectory.durationSeconds / period + COUNT_EPSILON).toInt() + 1
        val channels = floorPlan.accessPoints.map { Channel(it, errors, seed) }
        val reportedStd = errors.reportedStdMeters

        val result = ArrayList<SimulatedRange>(count * channels.size)
        for (k in 0 until count) {
            val t = min(k * period, trajectory.durationSeconds)
            val timestampNs =
                SensorStreamSimulator.START_TIMESTAMP_NS + (t * NANOS_PER_SECOND).roundToLong()
            val positionMap = floorPlan.frame.enuToMap(trajectory.truthAt(t).positionEnu)
            for (channel in channels) {
                val range = channel.measure(positionMap, timestampNs, k > 0, reportedStd)
                if (range != null) {
                    result.add(range)
                }
            }
        }
        return result
    }

    /**
     * Advances a first-order Gauss-Markov process by one step of any length (Groves, section
     * 3.4.3):
     *
     * ```
     * g ← φ g + σ sqrt(1 − φ²) w,    φ = e^(−Δt / τ)
     * ```
     *
     * With `w ~ N(0, 1)` this is the exact discretisation of the continuous process: the variance
     * stays at `σ²` and the autocovariance at a lag `T` is `σ² e^(−T / τ)` whatever the step, so
     * the process does not depend on the ranging period. `τ = 0` gives `φ = 0`, a white sequence
     * `σ w`; `Δt = 0` leaves the value unchanged.
     *
     * @param previous value of the process before the step, in meters.
     * @param dtSeconds length of the step `Δt`, in seconds. Not negative.
     * @param stdMeters stationary standard deviation `σ`, in meters.
     * @param correlationSeconds correlation time `τ`, in seconds. Not negative.
     * @param w standard normal innovation of the step.
     * @return value of the process after the step, in meters.
     */
    internal fun gaussMarkovStep(
        previous: Double,
        dtSeconds: Double,
        stdMeters: Double,
        correlationSeconds: Double,
        w: Double
    ): Double {
        val phi = if (correlationSeconds > 0.0) exp(-dtSeconds / correlationSeconds) else 0.0
        return phi * previous + stdMeters * sqrt(1.0 - phi * phi) * w
    }

    /**
     * Derives the seed of one generator from the seed of the run, the identifier of the access
     * point and the index of the stream. The three are combined and passed through the SplitMix64
     * finalizer, because `java.util.Random` gives correlated first values for seeds that differ in
     * a few bits. `String.hashCode` is fixed by the language specification, so the result is the
     * same on every machine.
     *
     * @param seed seed of the run.
     * @param accessPointId identifier of the access point.
     * @param stream index of the stream ([MEASUREMENT_STREAM] or [OBSTRUCTION_STREAM]).
     * @return seed of the generator.
     */
    internal fun streamSeed(seed: Long, accessPointId: String, stream: Long): Long {
        var z = seed + GOLDEN_GAMMA * (accessPointId.hashCode().toLong() * 2L + stream)
        z = (z xor (z ushr 30)) * MIX_MULTIPLIER_1
        z = (z xor (z ushr 27)) * MIX_MULTIPLIER_2
        return z xor (z ushr 31)
    }

    /**
     * State of the ranging to one access point: its generators, its offset, whether the path is
     * obstructed and the Gauss-Markov term of the non-line-of-sight bias.
     *
     * @property accessPoint access point of the channel.
     * @property errors error model.
     * @param seed seed of the run.
     */
    private class Channel(
        private val accessPoint: AccessPoint,
        private val errors: RttErrorModel,
        seed: Long
    ) {
        /** Generator of the offset, dropout, noise, outlier and latency jitter. */
        private val measurementRandom =
            Random(streamSeed(seed, accessPoint.id, MEASUREMENT_STREAM))

        /** Generator of the state chain and the Gauss-Markov term. */
        private val obstructionRandom =
            Random(streamSeed(seed, accessPoint.id, OBSTRUCTION_STREAM))

        /** Constant offset of the access point, in meters. */
        private val offset: Double

        /** Share of time without line of sight, `π`; 0 when it never happens. */
        private val nlosShare = if (errors.meanNonLineOfSightSeconds > 0.0) {
            errors.meanNonLineOfSightSeconds /
                    (errors.meanLineOfSightSeconds + errors.meanNonLineOfSightSeconds)
        } else {
            0.0
        }

        /** Memory of the state chain over one ranging period, `e^(−λ Δt)`. */
        private val stateMemory = if (errors.meanNonLineOfSightSeconds > 0.0) {
            exp(
                -errors.rangingPeriodSeconds *
                        (1.0 / errors.meanLineOfSightSeconds +
                                1.0 / errors.meanNonLineOfSightSeconds)
            )
        } else {
            0.0
        }

        /** Whether the path is obstructed at the current request. */
        private var nonLineOfSight: Boolean

        /** Gauss-Markov term `g` at the current request, in meters. */
        private var gaussMarkov: Double

        init {
            val drawn = errors.offsetMinMeters +
                    (errors.offsetMaxMeters - errors.offsetMinMeters) *
                    measurementRandom.nextDouble()
            offset = errors.offsets[accessPoint.id] ?: drawn
            nonLineOfSight = obstructionRandom.nextDouble() < nlosShare
            gaussMarkov = errors.nlosBiasStdMeters * obstructionRandom.nextGaussian()
        }

        /**
         * Makes one ranging request.
         *
         * @param positionMap true position of the device in the map frame, in meters.
         * @param timestampNs time of the measurement, in nanoseconds.
         * @param advance `true` to advance the obstruction state by one ranging period before
         * measuring (every request but the first).
         * @param reportedStd standard deviation to report, in meters.
         * @return the range, or `null` if the access point is out of range or the request is
         * dropped.
         */
        fun measure(
            positionMap: DoubleArray,
            timestampNs: Long,
            advance: Boolean,
            reportedStd: Double
        ): SimulatedRange? {
            if (advance) {
                advanceObstruction()
            }
            // fixed number of draws per request, used or not
            val dropped = measurementRandom.nextDouble() < errors.dropoutProbability
            val noise = errors.noiseStdMeters * measurementRandom.nextGaussian()
            val outlier = measurementRandom.nextDouble() < errors.outlierProbability
            val outlierError = errors.outlierMinMeters +
                    (errors.outlierMaxMeters - errors.outlierMinMeters) *
                    measurementRandom.nextDouble()
            val latency = errors.latencySeconds +
                    errors.latencyJitterSeconds * (2.0 * measurementRandom.nextDouble() - 1.0)

            val trueDistance = distance(positionMap, accessPoint.positionMap)
            if (dropped || trueDistance > errors.maxRangeMeters) {
                return null
            }
            var measured = trueDistance + offset + noise
            if (nonLineOfSight) {
                measured += max(0.0, errors.nlosBiasMeanMeters + gaussMarkov)
            }
            if (outlier) {
                measured += outlierError
            }
            return SimulatedRange(
                accessPoint.id,
                timestampNs,
                timestampNs + max(0L, (latency * NANOS_PER_SECOND).roundToLong()),
                measured,
                reportedStd,
                trueDistance,
                nonLineOfSight,
                outlier
            )
        }

        /**
         * Advances the state chain and the Gauss-Markov term by one ranging period: the path is
         * obstructed with probability `π + (s − π) e^(−λ Δt)` (see [RttErrorModel]).
         */
        private fun advanceObstruction() {
            val state = if (nonLineOfSight) 1.0 else 0.0
            val probability = nlosShare + (state - nlosShare) * stateMemory
            nonLineOfSight = obstructionRandom.nextDouble() < probability
            gaussMarkov = gaussMarkovStep(
                gaussMarkov,
                errors.rangingPeriodSeconds,
                errors.nlosBiasStdMeters,
                errors.nlosCorrelationSeconds,
                obstructionRandom.nextGaussian()
            )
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
    }
}
