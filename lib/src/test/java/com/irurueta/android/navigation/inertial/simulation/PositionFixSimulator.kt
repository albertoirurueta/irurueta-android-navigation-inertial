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

import com.irurueta.algebra.AlgebraException
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import java.util.Random
import java.util.TreeMap
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Settings of the synthetic position fixes of [PositionFixSimulator.synthetic].
 *
 * A synthetic fix is the true position plus an error per axis of the map frame. The error of each
 * axis is a first-order Gauss-Markov process (Groves, section 3.4.3) with the standard deviation
 * of the axis and the correlation time [correlationSeconds], independent of the other axes; a
 * correlation time of 0 makes it white (independent from one fix to the next). Every parameter is
 * a time or a length, never a per-sample factor. The defaults are orders of magnitude of a Wi-Fi
 * position fix, not values validated on a device; [outdoor] gives those of a satellite receiver in
 * the open.
 *
 * On top of the correlated error a white one, independent from one fix to the next, of standard
 * deviation [horizontalWhiteStdMeters] or [verticalWhiteStdMeters] can be added. With `σ_c` the
 * correlated standard deviation and `σ_w` the white one, the error of an axis has the variance
 * `σ_c² + σ_w²`, and the variance reported with each fix is `(σ_c² + σ_w²) · f²`, with `f` the
 * [reportedStdFactor] (reported = real x factor, as in [RttErrorModel]).
 *
 * @property periodSeconds time between fixes, in seconds. Positive.
 * @property horizontalStdMeters standard deviation of the error of each horizontal axis (x and y
 * of the map frame), in meters. Not negative.
 * @property verticalStdMeters standard deviation of the error of the height, in meters. Not
 * negative.
 * @property correlationSeconds correlation time of the error, in seconds. Not negative; 0 makes
 * the error white.
 * @property latencySeconds time from the instant the fix refers to until the application receives
 * it, in seconds. Not negative.
 * @property horizontalWhiteStdMeters standard deviation of the white error of each horizontal
 * axis, added to the correlated one, in meters. Not negative.
 * @property verticalWhiteStdMeters standard deviation of the white error of the height, added to
 * the correlated one, in meters. Not negative.
 * @property reportedStdFactor ratio between the reported and the true standard deviation of the
 * error. Positive; 1 reports the true one.
 * @throws IllegalArgumentException if any value is not finite or is out of the stated range.
 */
class SyntheticFixSettings(
    val periodSeconds: Double = 3.0,
    val horizontalStdMeters: Double = 4.0,
    val verticalStdMeters: Double = 2.0,
    val correlationSeconds: Double = 0.0,
    val latencySeconds: Double = 0.5,
    val horizontalWhiteStdMeters: Double = 0.0,
    val verticalWhiteStdMeters: Double = 0.0,
    val reportedStdFactor: Double = 1.0
) {
    init {
        require(periodSeconds.isFinite() && periodSeconds > 0.0) {
            "periodSeconds must be finite and positive"
        }
        require(horizontalStdMeters.isFinite() && horizontalStdMeters >= 0.0) {
            "horizontalStdMeters must be finite and not negative"
        }
        require(verticalStdMeters.isFinite() && verticalStdMeters >= 0.0) {
            "verticalStdMeters must be finite and not negative"
        }
        require(correlationSeconds.isFinite() && correlationSeconds >= 0.0) {
            "correlationSeconds must be finite and not negative"
        }
        require(latencySeconds.isFinite() && latencySeconds >= 0.0) {
            "latencySeconds must be finite and not negative"
        }
        require(horizontalWhiteStdMeters.isFinite() && horizontalWhiteStdMeters >= 0.0) {
            "horizontalWhiteStdMeters must be finite and not negative"
        }
        require(verticalWhiteStdMeters.isFinite() && verticalWhiteStdMeters >= 0.0) {
            "verticalWhiteStdMeters must be finite and not negative"
        }
        require(reportedStdFactor.isFinite() && reportedStdFactor > 0.0) {
            "reportedStdFactor must be finite and positive"
        }
    }

    companion object {
        /**
         * Settings of the fixes of a satellite receiver in the open. Every figure is a guess: none
         * was measured on a device nor taken from a verified reference.
         *
         * - period 1 s (guess);
         * - correlated error of 3 m per horizontal axis and 4.5 m in height (guess), with a
         *   correlation time of 30 s (guess);
         * - white error of 1 m per horizontal axis and 1.5 m in height (guess);
         * - latency 0.5 s (guess).
         *
         * @return new settings.
         */
        fun outdoor(): SyntheticFixSettings = SyntheticFixSettings(
            periodSeconds = 1.0,
            horizontalStdMeters = 3.0,
            verticalStdMeters = 4.5,
            correlationSeconds = 30.0,
            latencySeconds = 0.5,
            horizontalWhiteStdMeters = 1.0,
            verticalWhiteStdMeters = 1.5
        )
    }
}

/**
 * Synthesises absolute position fixes in the map frame of a [FloorPlan], in two ways: solved from
 * simulated Wi-Fi RTT ranges ([fromRanges]) or as the truth plus a configurable error
 * ([synthetic]).
 *
 * In both cases the positions are `[x, y, height above the floor]` in the [MapFrame] of the plan
 * (the frame of [AccessPoint.positionMap]; the height of the floor is never added a second time),
 * the timestamps are in the time base of the IMU samples
 * ([SensorStreamSimulator.START_TIMESTAMP_NS] plus the trajectory time, in nanoseconds), and
 * **the truth of a fix is the true position of the device at the timestamp of the fix**
 * ([SimulatedPositionFix.truePositionMap] is `enuToMap(truthAt(t))` at
 * [SimulatedPositionFix.timestampNs], with `t` clamped to the duration of the trajectory).
 *
 * ## Fixes from ranges
 *
 * The measurement times are divided into consecutive windows of `periodSeconds`
 * (`[k T, (k + 1) T)` from the start timestamp). In every window the **latest** range of each
 * access point of the plan is kept, and the position `p` that best explains those ranges is the
 * minimum of the weighted sum of squares
 *
 * ```
 * S(p) = Σ_i w_i (d_i − |p − a_i|)²,        w_i = 1 / σ_i²
 * ```
 *
 * with `d_i` the measured distance, `a_i` the position of the access point and `σ_i` the standard
 * deviation reported with the range (taken as [MIN_RANGE_STD_METERS] when it is smaller, so that a
 * noise-free range has a finite weight). It is found by Gauss-Newton: with the residuals
 * `r_i = d_i − |p − a_i|` and the Jacobian of the predicted distances, whose row `i` is the unit
 * vector from the access point to the device `J_i = (p − a_i)ᵀ / |p − a_i|`, every iteration
 * solves the normal equations and moves the estimate
 *
 * ```
 * (Jᵀ W J) Δ = Jᵀ W r,        p ← p + α Δ
 * ```
 *
 * The step length `α` starts at 1 and is halved while the step would increase `S` (a full
 * Gauss-Newton step can overshoot when the residuals are large, as with the access point
 * offsets). The solve ends when the applied step `|α Δ|` is below [STEP_TOLERANCE_METERS], or
 * when no shorter step lowers `S`. There is no fix when that does not happen in
 * [MAX_ITERATIONS] iterations, when `Jᵀ W J` is singular or when the result is not finite. The
 * matrix is inverted with `com.irurueta.algebra.Utils.inverse` (an LU decomposition with partial
 * pivoting, which reports a singular matrix only when a pivot is exactly zero).
 *
 * - **2D** (the default): the unknowns are `x` and `y`; the height of the device is the given
 *   `deviceHeightMeters` above the floor, which enters the predicted distances (the access points
 *   are usually well above the device, so a horizontal distance cannot be used instead). At least
 *   3 access points are needed. The search starts at the horizontal centroid of the access points
 *   used.
 * - **3D**: the unknowns are `x`, `y` and the height. At least 4 access points are needed. The
 *   search starts at the horizontal centroid of the access points used and at
 *   `deviceHeightMeters`, not at the height of the centroid: access points are often installed at
 *   one height, and on their plane the height column of the Jacobian is exactly zero (the two
 *   mirror solutions above and below the plane are equally good), so starting there would make
 *   the first step singular. Starting below selects the solution below the access points. With
 *   coplanar access points the height stays poorly observable.
 *
 * **Covariance.** The reported covariance is that of the linearised least squares at the
 * solution, `(Jᵀ W J)⁻¹`. In 2D it fills the horizontal 2x2 block; the vertical variance is the
 * configurable `heightStdMeters²` (how well the assumed height is known) and the cross terms
 * between the horizontal axes and the height are zero.
 *
 * **Limit: the covariance is optimistic.** `(Jᵀ W J)⁻¹` propagates only the white noise that the
 * reported standard deviations describe. It ignores the constant offset of each access point, the
 * non-line-of-sight bias and the outliers of [RttErrorModel], which bias the fix without widening
 * the covariance, and in 2D also an error of the assumed height. When any of them is present the
 * real error is larger than reported and the NEES leaves its bounds, as it happens with a real
 * Wi-Fi fix. The covariance is also wrong by the square of [RttErrorModel.reportedStdFactor] when
 * that factor is not 1, and it is a first-order approximation: it degrades when the noise is not
 * small compared with the distances.
 *
 * **Times.** The timestamp of a fix is the mean of the measurement timestamps of the ranges used
 * (rounded to a nanosecond). It is delivered `latencySeconds` after the last of those ranges is
 * delivered, so a fix is never available before the ranges it is computed from.
 *
 * ## Synthetic fixes
 *
 * [synthetic] does not use ranges: a fix every [SyntheticFixSettings.periodSeconds], from `t = 0`
 * while the time is not past the duration of the trajectory, equal to the true position at that
 * instant plus the error described in [SyntheticFixSettings], delivered
 * [SyntheticFixSettings.latencySeconds] later. With a [FixAvailability] and a [MapOffset] the fix
 * of an instant is
 *
 * ```
 * p = offset(p_true) + e · (c + w)
 * R = diag(σ_c² + σ_w²) · (f · a)²
 * ```
 *
 * with `c` the correlated error, `w` the white one, `e` the [FixCondition.errorFactor], `a` the
 * [FixCondition.reportedAccuracyFactor] and `f` the [SyntheticFixSettings.reportedStdFactor]. No
 * fix is produced where the condition is not available. The offset is a bias that the covariance
 * does not include, and the truth of a fix stays the true position. With the default condition,
 * factor and offset the reported covariance is the true one of each fix; with a correlation time
 * the errors of consecutive fixes are correlated, which a covariance per fix cannot express.
 *
 * **Randomness.** Synthetic fixes use two `java.util.Random` of their own. The correlated error
 * uses one seeded with `seed`: the initial error of the three axes and then one innovation per axis
 * and fix, in the order x, y, height. The white error uses one seeded with a mix of `seed`
 * ([RttRangeSimulator.streamSeed]), in the same order, so it does not alter the sequence of the
 * first. Both draw for every instant, whatever the settings are and also where no fix is produced,
 * so the availability does not change the other fixes. [fromRanges] draws nothing: it is a
 * deterministic function of the ranges.
 */
object PositionFixSimulator {

    /** Default height of the device above the floor, in meters (a phone held in the hand). */
    const val DEFAULT_DEVICE_HEIGHT_METERS = 1.2

    /**
     * Default standard deviation reported for the height of a 2D fix, in meters.
     */
    const val DEFAULT_HEIGHT_STD_METERS = 0.1

    /** Maximum number of Gauss-Newton iterations of a fix. */
    const val MAX_ITERATIONS = 100

    /** Length of the Gauss-Newton step below which the solve has converged, in meters. */
    const val STEP_TOLERANCE_METERS = 1e-6

    /**
     * Smallest standard deviation of a range used to weight it, in meters. A smaller reported
     * value (0 for a noise-free range) is replaced by this one.
     */
    const val MIN_RANGE_STD_METERS = 1e-3

    /** Minimum number of access points of a 2D fix. */
    const val MIN_ACCESS_POINTS_2D = 3

    /** Minimum number of access points of a 3D fix. */
    const val MIN_ACCESS_POINTS_3D = 4

    /** Nanoseconds in one second. */
    private const val NANOS_PER_SECOND = 1.0e9

    /** Tolerance, in fixes, so that a duration that is a multiple of the period includes it. */
    private const val COUNT_EPSILON = 1e-9

    /** Name of the stream of the white error, mixed with the seed of the synthetic fixes. */
    private const val WHITE_STREAM_NAME = "white"

    /** Index of the stream of the white error. */
    private const val WHITE_STREAM = 1L

    /** Number of components of a position. */
    private const val COMPONENTS = 3

    /** Distance below which the direction to an access point is undefined, in meters. */
    private const val MIN_DISTANCE_METERS = 1e-9

    /** Maximum number of times a Gauss-Newton step is halved so that the cost does not grow. */
    private const val MAX_HALVINGS = 30

    /**
     * Computes position fixes from simulated ranges (see the description of the object for the
     * equations, the covariance and its limits).
     *
     * Ranges to access points that are not in [floorPlan] are ignored. A window with fewer access
     * points than needed, or whose solve does not converge, gives no fix.
     *
     * @param trajectory ground truth trajectory (ENU) the ranges were simulated from. It is only
     * used to fill the truth of each fix, not to compute it.
     * @param ranges ranges, in any order (for example the result of
     * [RttRangeSimulator.simulate]).
     * @param floorPlan plan with the map frame and the access points.
     * @param periodSeconds length of the windows, in seconds: at most one fix is computed per
     * window. Positive and at least one nanosecond.
     * @param latencySeconds time from the delivery of the last range used until the delivery of
     * the fix, in seconds. Not negative.
     * @param solve3D `true` to estimate the height as well (at least 4 access points); `false` to
     * estimate the horizontal position at the height [deviceHeightMeters] (at least 3).
     * @param deviceHeightMeters height of the device above the floor (map frame), in meters: the
     * assumed height in 2D and the initial height in 3D.
     * @param heightStdMeters standard deviation reported for the height of a 2D fix, in meters.
     * Positive, so that the covariance is invertible. Not used in 3D.
     * @return fixes ordered by time, at most one per window.
     * @throws IllegalArgumentException if [periodSeconds] is not finite and positive (or is below
     * a nanosecond), [latencySeconds] is negative or not finite, [deviceHeightMeters] is not
     * finite or [heightStdMeters] is not finite and positive.
     */
    fun fromRanges(
        trajectory: Trajectory,
        ranges: List<SimulatedRange>,
        floorPlan: FloorPlan,
        periodSeconds: Double,
        latencySeconds: Double = 0.0,
        solve3D: Boolean = false,
        deviceHeightMeters: Double = DEFAULT_DEVICE_HEIGHT_METERS,
        heightStdMeters: Double = DEFAULT_HEIGHT_STD_METERS
    ): List<SimulatedPositionFix> {
        require(periodSeconds.isFinite() && periodSeconds > 0.0) {
            "periodSeconds must be finite and positive"
        }
        val periodNs = (periodSeconds * NANOS_PER_SECOND).roundToLong()
        require(periodNs >= 1L) { "periodSeconds must be at least one nanosecond" }
        require(latencySeconds.isFinite() && latencySeconds >= 0.0) {
            "latencySeconds must be finite and not negative"
        }
        require(deviceHeightMeters.isFinite()) { "deviceHeightMeters must be finite" }
        require(heightStdMeters.isFinite() && heightStdMeters > 0.0) {
            "heightStdMeters must be finite and positive"
        }
        val latencyNs = (latencySeconds * NANOS_PER_SECOND).roundToLong()
        val minimum = if (solve3D) MIN_ACCESS_POINTS_3D else MIN_ACCESS_POINTS_2D

        val result = ArrayList<SimulatedPositionFix>()
        for (window in latestRangesPerWindow(ranges, floorPlan, periodNs).values) {
            // in the order of the plan, so the result does not depend on the order of the ranges
            val used = floorPlan.accessPoints.mapNotNull { accessPoint ->
                window[accessPoint.id]?.let { Observation(accessPoint, it) }
            }
            if (used.size < minimum) {
                continue
            }
            val solution =
                solve(used, solve3D, deviceHeightMeters, heightStdMeters) ?: continue
            val timestampNs = meanTimestampNs(used)
            result.add(
                SimulatedPositionFix(
                    timestampNs,
                    used.maxOf { it.range.deliveryTimestampNs } + latencyNs,
                    solution.position,
                    solution.covariance,
                    floorPlan.frame.floor,
                    truePositionMap(trajectory, floorPlan, timestampNs),
                    used.map { it.accessPoint.id }
                )
            )
        }
        return result
    }

    /**
     * Synthesises position fixes as the truth plus a Gauss-Markov error per axis (see the
     * description of the object and [SyntheticFixSettings]).
     *
     * @param trajectory ground truth trajectory (ENU).
     * @param floorPlan plan whose map frame the fixes are expressed in. Its access points are not
     * used.
     * @param settings period, standard deviations, correlation time, reported factor and latency
     * of the fixes.
     * @param seed seed of the random generators.
     * @param availability where and how well fixes are obtained.
     * @param offset offset of the coordinates of the fixes from the map frame.
     * @return fixes ordered by time, with no access point identifiers.
     */
    fun synthetic(
        trajectory: Trajectory,
        floorPlan: FloorPlan,
        settings: SyntheticFixSettings = SyntheticFixSettings(),
        seed: Long = 1,
        availability: FixAvailability = FixAvailability.ALWAYS,
        offset: MapOffset = MapOffset.NONE
    ): List<SimulatedPositionFix> {
        val period = settings.periodSeconds
        val count = (trajectory.durationSeconds / period + COUNT_EPSILON).toInt() + 1
        val latencyNs = (settings.latencySeconds * NANOS_PER_SECOND).roundToLong()
        val std = doubleArrayOf(
            settings.horizontalStdMeters,
            settings.horizontalStdMeters,
            settings.verticalStdMeters
        )
        val whiteStd = doubleArrayOf(
            settings.horizontalWhiteStdMeters,
            settings.horizontalWhiteStdMeters,
            settings.verticalWhiteStdMeters
        )
        val random = Random(seed)
        val whiteRandom =
            Random(RttRangeSimulator.streamSeed(seed, WHITE_STREAM_NAME, WHITE_STREAM))
        val correlated = DoubleArray(COMPONENTS)
        val white = DoubleArray(COMPONENTS)

        val result = ArrayList<SimulatedPositionFix>(count)
        for (k in 0 until count) {
            val t = min(k * period, trajectory.durationSeconds)
            for (i in 0 until COMPONENTS) {
                val w = random.nextGaussian()
                correlated[i] = if (k == 0) {
                    // stationary start: the error already has its standard deviation
                    std[i] * w
                } else {
                    RttRangeSimulator.gaussMarkovStep(
                        correlated[i], period, std[i], settings.correlationSeconds, w
                    )
                }
                white[i] = whiteStd[i] * whiteRandom.nextGaussian()
            }
            val truth = floorPlan.frame.enuToMap(trajectory.truthAt(t).positionEnu)
            val condition = availability.conditionAt(t, truth.copyOf())
            if (!condition.available) {
                continue
            }
            val reportedFactor = settings.reportedStdFactor * condition.reportedAccuracyFactor
            val covariance = DoubleArray(COMPONENTS * COMPONENTS)
            for (i in 0 until COMPONENTS) {
                covariance[i * COMPONENTS + i] =
                    (std[i] * std[i] + whiteStd[i] * whiteStd[i]) *
                            (reportedFactor * reportedFactor)
            }
            val shifted = offset.apply(truth)
            val timestampNs =
                SensorStreamSimulator.START_TIMESTAMP_NS + (t * NANOS_PER_SECOND).roundToLong()
            result.add(
                SimulatedPositionFix(
                    timestampNs,
                    timestampNs + latencyNs,
                    DoubleArray(COMPONENTS) {
                        shifted[it] + condition.errorFactor * (correlated[it] + white[it])
                    },
                    covariance,
                    floorPlan.frame.floor,
                    truth,
                    emptyList()
                )
            )
        }
        return result
    }

    /**
     * Groups the ranges by window of measurement time and keeps, in each window, the latest range
     * of every access point of the plan.
     *
     * @param ranges ranges, in any order.
     * @param floorPlan plan; ranges to other access points are dropped.
     * @param periodNs length of a window, in nanoseconds.
     * @return for each window index (in increasing order), the range kept per access point
     * identifier.
     */
    private fun latestRangesPerWindow(
        ranges: List<SimulatedRange>,
        floorPlan: FloorPlan,
        periodNs: Long
    ): TreeMap<Long, HashMap<String, SimulatedRange>> {
        val known = floorPlan.accessPoints.mapTo(HashSet()) { it.id }
        val windows = TreeMap<Long, HashMap<String, SimulatedRange>>()
        for (range in ranges) {
            if (range.accessPointId !in known) {
                continue
            }
            val index = Math.floorDiv(
                range.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS, periodNs
            )
            val window = windows.getOrPut(index) { HashMap() }
            val previous = window[range.accessPointId]
            if (previous == null || range.timestampNs >= previous.timestampNs) {
                window[range.accessPointId] = range
            }
        }
        return windows
    }

    /**
     * Solves one fix by weighted Gauss-Newton least squares with step halving.
     *
     * @param used ranges of the window with their access points.
     * @param solve3D `true` to estimate the height too.
     * @param deviceHeightMeters assumed (2D) or initial (3D) height above the floor, in meters.
     * @param heightStdMeters standard deviation reported for the height in 2D, in meters.
     * @return position and covariance, or `null` if the normal matrix is singular, the estimate
     * is not finite or the solve does not converge in [MAX_ITERATIONS] iterations.
     */
    private fun solve(
        used: List<Observation>,
        solve3D: Boolean,
        deviceHeightMeters: Double,
        heightStdMeters: Double
    ): Solution? {
        val unknowns = if (solve3D) COMPONENTS else COMPONENTS - 1
        val position = doubleArrayOf(
            used.sumOf { it.accessPoint.positionMap[0] } / used.size,
            used.sumOf { it.accessPoint.positionMap[1] } / used.size,
            deviceHeightMeters
        )
        val normal = Matrix(unknowns, unknowns)
        val gradient = DoubleArray(unknowns)

        var converged = false
        var iteration = 0
        var cost = cost(used, position)
        val step = DoubleArray(unknowns)
        val candidate = position.copyOf()
        while (!converged && iteration < MAX_ITERATIONS) {
            fillNormalEquations(used, position, normal, gradient)
            val inverse = invert(normal) ?: return null
            for (i in 0 until unknowns) {
                step[i] = 0.0
                for (j in 0 until unknowns) {
                    step[i] += inverse.getElementAt(i, j) * gradient[j]
                }
            }
            if (!step.all { it.isFinite() }) {
                return null
            }
            // step halving: a full Gauss-Newton step can overshoot when the residuals are large,
            // so it is shortened until the cost does not grow
            var scale = 1.0
            var candidateCost = Double.POSITIVE_INFINITY
            var halvings = 0
            while (halvings <= MAX_HALVINGS) {
                for (i in 0 until unknowns) {
                    candidate[i] = position[i] + scale * step[i]
                }
                candidateCost = cost(used, candidate)
                if (candidateCost <= cost) {
                    break
                }
                scale /= 2.0
                halvings++
            }
            if (candidateCost > cost) {
                // no shorter step lowers the cost: the estimate is at a minimum
                converged = true
            } else {
                var stepSquared = 0.0
                for (i in 0 until unknowns) {
                    val applied = candidate[i] - position[i]
                    stepSquared += applied * applied
                    position[i] = candidate[i]
                }
                cost = candidateCost
                converged = sqrt(stepSquared) < STEP_TOLERANCE_METERS
            }
            iteration++
        }
        if (!converged) {
            return null
        }

        // covariance of the linearised problem at the solution
        fillNormalEquations(used, position, normal, gradient)
        val inverse = invert(normal) ?: return null
        val covariance = DoubleArray(COMPONENTS * COMPONENTS)
        for (i in 0 until unknowns) {
            for (j in 0 until unknowns) {
                covariance[i * COMPONENTS + j] = inverse.getElementAt(i, j)
            }
        }
        if (!solve3D) {
            covariance[COMPONENTS * COMPONENTS - 1] = heightStdMeters * heightStdMeters
        }
        val valid = covariance.all { it.isFinite() } &&
                (0 until COMPONENTS).all { covariance[it * COMPONENTS + it] > 0.0 }
        return if (valid) Solution(position, covariance) else null
    }

    /**
     * Fills the normal equations of one Gauss-Newton iteration: `Jᵀ W J` and `Jᵀ W r`, with
     * `r_i = d_i − |p − a_i|`, `J_i = (p − a_i)ᵀ / |p − a_i|` and `w_i = 1 / σ_i²`. The number of
     * unknowns (2 or 3) is the size of [gradient]; the predicted distance always uses the three
     * components of [position].
     *
     * @param used ranges with their access points.
     * @param position current estimate `[x, y, height]`, in meters.
     * @param normal matrix that receives `Jᵀ W J`.
     * @param gradient array that receives `Jᵀ W r`.
     */
    private fun fillNormalEquations(
        used: List<Observation>,
        position: DoubleArray,
        normal: Matrix,
        gradient: DoubleArray
    ) {
        val unknowns = gradient.size
        val jtwj = DoubleArray(unknowns * unknowns)
        gradient.fill(0.0)
        val direction = DoubleArray(COMPONENTS)
        for (observation in used) {
            val accessPoint = observation.accessPoint.positionMap
            var squared = 0.0
            for (i in 0 until COMPONENTS) {
                direction[i] = position[i] - accessPoint[i]
                squared += direction[i] * direction[i]
            }
            val predicted = sqrt(squared)
            if (predicted < MIN_DISTANCE_METERS) {
                // on the access point the direction is undefined: the range gives no gradient
                continue
            }
            val std = max(observation.range.reportedStdMeters, MIN_RANGE_STD_METERS)
            val weight = 1.0 / (std * std)
            val residual = observation.range.distanceMeters - predicted
            for (i in 0 until unknowns) {
                val ji = direction[i] / predicted
                gradient[i] += weight * ji * residual
                for (j in 0 until unknowns) {
                    jtwj[i * unknowns + j] += weight * ji * direction[j] / predicted
                }
            }
        }
        for (i in 0 until unknowns) {
            for (j in 0 until unknowns) {
                normal.setElementAt(i, j, jtwj[i * unknowns + j])
            }
        }
    }

    /**
     * Computes the weighted sum of squared range residuals `S(p)` at a position.
     *
     * @param used ranges of the window with their access points.
     * @param position position `[x, y, height]` in the map frame, in meters.
     * @return the cost.
     */
    private fun cost(used: List<Observation>, position: DoubleArray): Double {
        var sum = 0.0
        for (observation in used) {
            val accessPoint = observation.accessPoint.positionMap
            var squared = 0.0
            for (i in 0 until COMPONENTS) {
                val d = position[i] - accessPoint[i]
                squared += d * d
            }
            val std = max(observation.range.reportedStdMeters, MIN_RANGE_STD_METERS)
            val residual = observation.range.distanceMeters - sqrt(squared)
            sum += residual * residual / (std * std)
        }
        return sum
    }

    /**
     * Inverts a square matrix with `com.irurueta.algebra.Utils.inverse`.
     *
     * @param matrix matrix to invert.
     * @return the inverse, or `null` if the matrix is singular or the decomposition fails.
     */
    private fun invert(matrix: Matrix): Matrix? = try {
        Utils.inverse(matrix)
    } catch (e: AlgebraException) {
        null
    }

    /**
     * Mean of the measurement timestamps of the ranges used, computed from the earliest one so
     * that the sum does not overflow.
     *
     * @param used ranges with their access points. Not empty.
     * @return mean timestamp, rounded to a nanosecond.
     */
    private fun meanTimestampNs(used: List<Observation>): Long {
        val first = used.minOf { it.range.timestampNs }
        val meanOffset = used.sumOf { (it.range.timestampNs - first).toDouble() } / used.size
        return first + meanOffset.roundToLong()
    }

    /**
     * True position of the device at a timestamp, in the map frame.
     *
     * @param trajectory ground truth trajectory (ENU).
     * @param floorPlan plan with the map frame.
     * @param timestampNs timestamp in the time base of the IMU samples, in nanoseconds.
     * @return `[x, y, height above the floor]` at the trajectory time of [timestampNs], clamped to
     * `[0, durationSeconds]`, in meters.
     */
    private fun truePositionMap(
        trajectory: Trajectory,
        floorPlan: FloorPlan,
        timestampNs: Long
    ): DoubleArray {
        val seconds =
            (timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND
        val t = min(max(seconds, 0.0), trajectory.durationSeconds)
        return floorPlan.frame.enuToMap(trajectory.truthAt(t).positionEnu)
    }

    /**
     * One range of a window together with the access point it was measured to.
     *
     * @property accessPoint access point of the range.
     * @property range range kept for the access point.
     */
    private class Observation(val accessPoint: AccessPoint, val range: SimulatedRange)

    /**
     * Result of a solve.
     *
     * @property position estimated position `[x, y, height above the floor]`, in meters.
     * @property covariance row-major 3x3 covariance of [position], in m².
     */
    private class Solution(val position: DoubleArray, val covariance: DoubleArray)
}
