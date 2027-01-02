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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Calibrates the constant term `c0` of a [StepLengthModel] and the boresight angle `ψ_bh` (from
 * the device heading to the walking direction) of a pedestrian with position fixes, for instance of
 * Wi-Fi (Groves §6.4 and §16.2.4).
 *
 * ## Model
 *
 * The steps, with the initial `c0` and along the device heading, draw a path `p`. The fixes `f_k`
 * see the same path from an unknown origin `o`, scaled because the steps are longer or shorter than
 * predicted and turned by the boresight. With north and east as the real and imaginary parts of a
 * complex number:
 *
 * ```
 * f_k = o + m p_k + noise,      m = s e^{i ψ_bh},      s = 1 + (c0 − c0_initial) / L
 * ```
 *
 * where `L` is the mean predicted step length. This is a linear regression, whose sums are updated
 * with each fix of weight `w = 1 / σ²` (`W`, `p̄` and `f̄` are the weight and the means before it):
 *
 * ```
 * g = w W / (W + w)
 * S_pp ← S_pp + g |p_k − p̄|²        S_pf ← S_pf + g conj(p_k − p̄) (f_k − f̄)
 * m̂ = S_pf / S_pp                    variance 1 / S_pp per component
 * ```
 *
 * The noise of the fixes enters linearly, so it averages out. The length of the displacement
 * between two fixes must not be used instead: noise always makes it longer, and an estimate of `c0`
 * made from it grows without limit. Nothing here comes from the velocity of the navigation filter
 * either, which the steps themselves set along the current estimates.
 *
 * ## Estimates
 *
 * `m̂` is combined with the initial values and variances by inverse variance weighting:
 *
 * ```
 * ψ_bh:  z = arg m̂,                              R = 1 / (S_pp |m̂|²)
 * c0:    z = c0_initial + (Re(m̂ e^{−i ψ_bh}) − 1) L,   R = L² / S_pp
 * ```
 *
 * `c0` is only estimated while the boresight is known ([isBoresightUsable]). Estimating both makes
 * `s` positively biased by about `1 / (2 S_pp)`, which vanishes as the fixes accumulate.
 *
 * ## Robustness
 *
 * - [interrupt] must be called when the person moved in a way that the steps do not describe (a step
 *   detected but not used). It starts a new origin and keeps what was learnt.
 * - The origin is forgotten with a time constant of [ORIGIN_MEMORY_SECONDS], because the error of
 *   the path of the steps grows with the distance.
 * - `S_pp` and `S_pf` are forgotten with the time constant [PedestrianSettings.calibrationMemorySeconds],
 *   so that a change in the way the device is held is followed.
 * - A fix further than `3.7 σ` (99.9 %) from the prediction of the regression is ignored, and after
 *   [MAXIMUM_REJECTED_FIXES] of them in a row a new origin starts and half of what was learnt is
 *   forgotten, so that a lasting change of the boresight widens the gate until it is accepted.
 *
 * The boresight is the angle between the heading *of the attitude source* and the walking
 * direction in the frame of the fixes, so a constant heading error of either is part of it. That is
 * the angle that the steps need, but it is only the physical one when the heading is right.
 *
 * If the local frame of the fixes moves (re-anchoring of a map), [transform] keeps what was learnt.
 *
 * Not thread safe; nothing is allocated after construction.
 *
 * @param settings settings of the pedestrian dead reckoning: what is estimated, the initial
 * values and the memory.
 * @param model step length model whose `c0` is calibrated.
 */
class PedestrianCalibrator(
    private val settings: PedestrianSettings,
    private val model: StepLengthModel
) {

    /** Current boresight angle, in rad, within (−π, π]. */
    var boresight = wrap(settings.boresight.initialAngle)
        private set

    /** Current variance of [boresight], in rad². */
    var boresightVariance = initialBoresightVariance
        private set

    /** Number of fixes used since the last [reset]. */
    var acceptedCount = 0
        private set

    /** Number of fixes ignored as outliers since the last [reset]. */
    var rejectedCount = 0
        private set

    /**
     * Whether the boresight can give the direction of the steps: it is fixed, or its standard
     * deviation is at most [BoresightSettings.maximumStandardDeviation].
     */
    val isBoresightUsable: Boolean
        get() = !settings.estimateBoresight ||
                sqrt(boresightVariance) <= settings.boresight.maximumStandardDeviation

    /** Whether anything is estimated; otherwise steps and fixes are ignored. */
    private val isEnabled = settings.estimateStepLength || settings.estimateBoresight
    /** Initial variance of the boresight, in rad². */
    private val initialBoresightVariance: Double
        get() = settings.boresight.initialStandardDeviation *
                settings.boresight.initialStandardDeviation

    /** North position `p` in the path of the steps since the origin, in meters. */
    private var pathNorth = 0.0
    /** East position `p` in the path of the steps since the origin, in meters. */
    private var pathEast = 0.0
    /** Number of steps since the last [reset]. */
    private var stepCount = 0L
    /** Sum of the predicted step lengths since the last [reset], in meters. */
    private var stepLengthSum = 0.0

    /** Weight `W` of the fixes since the origin, in 1/m²; 0 when there is none. */
    private var weight = 0.0
    /** North component of the mean `p̄` of the path at the fixes, in meters. */
    private var meanPathNorth = 0.0
    /** East component of the mean `p̄` of the path at the fixes, in meters. */
    private var meanPathEast = 0.0
    /** North component of the mean `f̄` of the fixes, in meters. */
    private var meanFixNorth = 0.0
    /** East component of the mean `f̄` of the fixes, in meters. */
    private var meanFixEast = 0.0

    /** Sum `S_pp` of the regression. */
    private var spp = 0.0
    /** Real part of the sum `S_pf` of the regression. */
    private var spfReal = 0.0
    /** Imaginary part of the sum `S_pf` of the regression. */
    private var spfImaginary = 0.0

    /** Whether a fix has been received, so that [lastFixNs] is valid. */
    private var hasFix = false
    /** Timestamp of the last fix, in nanoseconds. */
    private var lastFixNs = 0L
    /** Number of fixes rejected as outliers in a row. */
    private var rejectedInARow = 0

    /**
     * Adds a step.
     *
     * @param length length of the step with the current `c0` of the model, in meters.
     * @param headingNorth north component of the unit vector of the device heading.
     * @param headingEast east component of the unit vector of the device heading.
     */
    fun addStep(length: Double, headingNorth: Double, headingEast: Double) {
        if (!isEnabled) {
            return
        }
        val initial = length - model.c0 + model.settings.c0
        pathNorth += initial * headingNorth
        pathEast += initial * headingEast
        stepLengthSum += initial
        stepCount++
    }

    /**
     * Starts a new origin, because the person moved and the steps do not say how much.
     */
    fun interrupt() {
        pathNorth = 0.0
        pathEast = 0.0
        weight = 0.0
        rejectedInARow = 0
    }

    /**
     * Adds a position fix and updates the estimates. Fixes that the gate of the navigation filter
     * rejects must be given too: that gate depends on the position that the steps predict, so
     * leaving them out would keep only the fixes that agree with a wrong `c0`.
     *
     * @param north north position of the fix, in meters.
     * @param east east position of the fix, in meters.
     * @param variance variance per axis of the fix, in m².
     * @param timestampNs time of the fix, in nanoseconds.
     * @return true if the fix was used; false if nothing is estimated, it is an outlier, or it is
     * not valid.
     */
    fun addFix(north: Double, east: Double, variance: Double, timestampNs: Long): Boolean {
        if (!isEnabled || !north.isFinite() || !east.isFinite() ||
            !(variance > 0.0 && variance.isFinite())
        ) {
            return false
        }
        if (hasFix) {
            val elapsed = ((timestampNs - lastFixNs) * NANOS_TO_SECONDS).coerceAtLeast(0.0)
            val forget = exp(-elapsed / settings.calibrationMemorySeconds)
            spp *= forget
            spfReal *= forget
            spfImaginary *= forget
            weight *= exp(-elapsed / ORIGIN_MEMORY_SECONDS)
        }
        hasFix = true
        lastFixNs = timestampNs

        val w = 1.0 / variance
        if (weight > 0.0) {
            val pn = pathNorth - meanPathNorth
            val pe = pathEast - meanPathEast
            val fn = north - meanFixNorth
            val fe = east - meanFixEast
            if (isOutlier(pn, pe, fn, fe, variance)) {
                rejectedCount++
                if (++rejectedInARow >= MAXIMUM_REJECTED_FIXES) {
                    spp *= REJECTION_MEMORY
                    spfReal *= REJECTION_MEMORY
                    spfImaginary *= REJECTION_MEMORY
                    estimate()
                    interrupt()
                }
                return false
            }
            val g = w * weight / (weight + w)
            spp += g * (pn * pn + pe * pe)
            spfReal += g * (pn * fn + pe * fe)
            spfImaginary += g * (pn * fe - pe * fn)
        }
        rejectedInARow = 0
        val gain = w / (weight + w)
        if (weight == 0.0) {
            meanPathNorth = pathNorth
            meanPathEast = pathEast
            meanFixNorth = north
            meanFixEast = east
        } else {
            meanPathNorth += gain * (pathNorth - meanPathNorth)
            meanPathEast += gain * (pathEast - meanPathEast)
            meanFixNorth += gain * (north - meanFixNorth)
            meanFixEast += gain * (east - meanFixEast)
        }
        weight += w
        acceptedCount++
        estimate()
        return true
    }

    /**
     * Forgets everything: the boresight returns to the settings and the model to its initial `c0`.
     */
    fun reset() {
        model.reset()
        boresight = wrap(settings.boresight.initialAngle)
        boresightVariance = initialBoresightVariance
        acceptedCount = 0
        rejectedCount = 0
        stepCount = 0L
        stepLengthSum = 0.0
        spp = 0.0
        spfReal = 0.0
        spfImaginary = 0.0
        hasFix = false
        lastFixNs = 0L
        interrupt()
    }

    /**
     * Expresses the calibrator in a new local frame, related to the old one by the rigid transform
     * `p' = C p + t` of NED coordinates, where `C` is a pure tilt (no rotation about down). It is
     * used when the origin of the map moves, so that the fixes given afterwards in the new frame
     * agree with the ones already added.
     *
     * Only the mean `f̄` of the fixes is an absolute position, so it is the only state that changes:
     *
     * ```
     * f̄_N' = C00 f̄_N + C01 f̄_E + t_N
     * f̄_E' = C10 f̄_N + C11 f̄_E + t_E
     * ```
     *
     * The paths of the steps and their mean are displacements along the device heading, `S_pp`,
     * `S_pf` and the boresight are relative to them, and `c0` is a length. A pure tilt by `θ`
     * changes the horizontal part of a horizontal vector only at second order, `θ² / 2` (1.6e-8 for
     * 1.1 km), so all of them are kept. The calibrator stores no height: `f̄` is moved as a point at
     * down 0, which leaves out `C02 d` and `C12 d` for fixes at down `d`, at most `θ |d|` (2 cm for
     * `d` = 100 m at 1.1 km), far below the error of a fix.
     *
     * Nothing is allocated.
     *
     * @param rotation `C`, row-major 3x3 matrix (9 elements) from the old NED axes to the new ones.
     * @param translation `t`, NED position of the old origin in the new frame (3 elements), in
     * meters.
     */
    internal fun transform(rotation: DoubleArray, translation: DoubleArray) {
        val north = meanFixNorth
        val east = meanFixEast
        meanFixNorth = rotation[0] * north + rotation[1] * east + translation[0]
        meanFixEast = rotation[3] * north + rotation[4] * east + translation[1]
    }

    /**
     * Whether a fix is further from the prediction of the regression than the gate allows.
     *
     * @param pn north position in the path relative to its mean, in meters.
     * @param pe east position in the path relative to its mean, in meters.
     * @param fn north position of the fix relative to the mean of the fixes, in meters.
     * @param fe east position of the fix relative to the mean of the fixes, in meters.
     * @param variance variance per axis of the fix, in m².
     * @return true if the fix must be ignored.
     */
    private fun isOutlier(
        pn: Double,
        pe: Double,
        fn: Double,
        fe: Double,
        variance: Double
    ): Boolean {
        if (stepCount == 0L) {
            return false
        }
        val meanLength = stepLengthSum / stepCount
        val scale = 1.0 + (model.c0 - model.settings.c0) / meanLength
        val a = scale * cos(boresight)
        val b = scale * sin(boresight)
        val residualNorth = fn - (a * pn - b * pe)
        val residualEast = fe - (b * pn + a * pe)
        val relative = model.c0Variance / (meanLength * meanLength) +
                if (settings.estimateBoresight) boresightVariance else 0.0
        val s = variance + 1.0 / weight + (pn * pn + pe * pe) * relative
        return residualNorth * residualNorth + residualEast * residualEast > GATE * s
    }

    /**
     * Combines the regression with the initial values into the estimates of the boresight and `c0`.
     */
    private fun estimate() {
        if (!(spp > 0.0) || stepCount == 0L) {
            return
        }
        val real = spfReal / spp
        val imaginary = spfImaginary / spp
        if (settings.estimateBoresight) {
            val initial = settings.boresight.initialAngle
            val p = initialBoresightVariance
            // 1 / R = S_pp |m̂|²
            val gain = p / (p + 1.0 / (spp * (real * real + imaginary * imaginary)))
            boresight = wrap(initial + gain * wrap(atan2(imaginary, real) - initial))
            boresightVariance = (1.0 - gain) * p
        }
        if (settings.estimateStepLength && isBoresightUsable) {
            val meanLength = stepLengthSum / stepCount
            val scale = real * cos(boresight) + imaginary * sin(boresight)
            val initial = model.settings.c0
            val p = model.settings.c0Variance
            val gain = p / (p + meanLength * meanLength / spp)
            val c0 = initial + gain * (scale - 1.0) * meanLength
            model.setC0(
                c0.coerceIn(MINIMUM_C0, MAXIMUM_C0), ((1.0 - gain) * p).coerceAtLeast(MINIMUM_VARIANCE)
            )
        }
    }

    companion object {
        /** Time constant with which the origin of the path is forgotten, in seconds. */
        const val ORIGIN_MEMORY_SECONDS = 60.0

        /** Fixes ignored in a row after which a new origin starts. */
        const val MAXIMUM_REJECTED_FIXES = 3

        /** Smallest estimate of `c0`, in meters. */
        const val MINIMUM_C0 = 0.2

        /** Largest estimate of `c0`, in meters. */
        const val MAXIMUM_C0 = 1.2

        /** Chi-square quantile of 99.9 % with two degrees of freedom. */
        private const val GATE = 13.8155
        /** Fraction of the regression kept after [MAXIMUM_REJECTED_FIXES] rejections in a row. */
        private const val REJECTION_MEMORY = 0.5
        /** Smallest variance of `c0`, in m², which must be positive. */
        private const val MINIMUM_VARIANCE = 1e-12
        /** Nanoseconds to seconds. */
        private const val NANOS_TO_SECONDS = 1e-9

        /**
         * Wraps an angle to (−π, π].
         *
         * @param angle angle in rad.
         * @return equivalent angle within (−π, π].
         */
        fun wrap(angle: Double): Double {
            var a = angle
            if (a > PI || a <= -PI) {
                a -= 2.0 * PI * ceil((a - PI) / (2.0 * PI))
            }
            return a
        }
    }
}
