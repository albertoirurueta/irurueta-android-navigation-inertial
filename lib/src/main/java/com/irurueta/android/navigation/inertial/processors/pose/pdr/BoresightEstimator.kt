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
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * Estimates the boresight angle `ψ_bh` of a pedestrian: the angle about the vertical axis between
 * the device heading and the walking direction.
 *
 * It is a scalar Kalman filter, separate from the 15-state filter. Headings and courses are
 * measured clockwise from north, in rad. For each call the measurement is
 *
 * `z = wrap(atan2(vE, vN) − heading)`
 *
 * and the update, with `Δ` the heading change since the previous applied measurement, is
 *
 * `w = clamp(Δ / Δfull, 0, 1)`, `R = σz² / w²`, `K = P / (P + R)`,
 * `ψ_bh ← wrap(ψ_bh + K · wrap(z − ψ_bh))`, `P ← (1 − K) P`.
 *
 * A straight walk cannot separate the boresight from a heading offset, so a call is skipped when
 * `Δ` is below [BoresightSettings.minimumHeadingChange] (or the speed is below
 * [BoresightSettings.minimumSpeed]) and `P` stays at `σ0²` (initially π²) without turns. The
 * innovation is wrapped to (−π, π], so the estimate is correct across the ±π discontinuity. No
 * allocation is made per call.
 *
 * Not thread safe.
 *
 * @see BoresightSettings
 */
class BoresightEstimator {

    /**
     * Settings. Changing them resets the estimator.
     */
    var settings: BoresightSettings = BoresightSettings()
        set(value) {
            field = value
            reset()
        }

    /**
     * Current estimate of `ψ_bh`, in rad, within (−π, π].
     */
    var boresight: Double = 0.0
        private set

    /**
     * Current variance of `ψ_bh`, in rad².
     */
    var variance: Double = settings.initialStandardDeviation * settings.initialStandardDeviation
        private set

    /**
     * Number of applied measurements since the last reset.
     */
    var updateCount: Int = 0
        private set

    /**
     * Current standard deviation of `ψ_bh`, in rad.
     */
    val standardDeviation: Double
        get() = kotlin.math.sqrt(variance)

    private var referenceHeading = 0.0
    private var referenceTimestamp = 0L
    private var hasReference = false

    /**
     * Processes the horizontal velocity of the filter (or the displacement between two steps) at
     * a given device heading.
     *
     * @param timestampNanoseconds time of the sample, in nanoseconds.
     * @param heading device heading, in rad, clockwise from north.
     * @param north north component of the velocity or displacement.
     * @param east east component of the velocity or displacement.
     * @param speed horizontal speed in m/s used for the minimum speed test; if negative the
     * norm of ([north], [east]) is used.
     * @return true if a measurement was applied.
     */
    fun update(
        timestampNanoseconds: Long,
        heading: Double,
        north: Double,
        east: Double,
        speed: Double = -1.0
    ): Boolean {
        if (!heading.isFinite() || !north.isFinite() || !east.isFinite()) {
            return false
        }
        val s = if (speed >= 0.0) speed else hypot(north, east)
        if (s < settings.minimumSpeed || s <= 0.0) {
            return false
        }
        if (!hasReference) {
            setReference(timestampNanoseconds, heading)
            return false
        }
        val change = abs(wrap(heading - referenceHeading))
        if (change < settings.minimumHeadingChange) {
            return false
        }
        val weight = minOf(1.0, change / settings.fullInformationHeadingChange)
        val r = settings.measurementStandardDeviation * settings.measurementStandardDeviation /
                (weight * weight)
        val dt = (timestampNanoseconds - referenceTimestamp).coerceAtLeast(0L) * 1e-9
        val q = settings.processNoiseStandardDeviationPerSecond
        val p = variance + q * q * dt
        val z = wrap(atan2(east, north) - heading)
        val gain = p / (p + r)
        boresight = wrap(boresight + gain * wrap(z - boresight))
        variance = (1.0 - gain) * p
        updateCount++
        setReference(timestampNanoseconds, heading)
        return true
    }

    /**
     * Restores the initial estimate (0) and variance, and forgets the reference heading.
     */
    fun reset() {
        boresight = 0.0
        variance = settings.initialStandardDeviation * settings.initialStandardDeviation
        updateCount = 0
        hasReference = false
        referenceHeading = 0.0
        referenceTimestamp = 0L
    }

    private fun setReference(timestampNanoseconds: Long, heading: Double) {
        referenceHeading = heading
        referenceTimestamp = timestampNanoseconds
        hasReference = true
    }

    companion object {
        /**
         * Wraps an angle to (−π, π].
         *
         * @param angle angle in rad.
         * @return equivalent angle within (−π, π].
         */
        fun wrap(angle: Double): Double {
            var a = angle
            if (a > PI || a <= -PI) {
                a -= 2.0 * PI * Math.ceil((a - PI) / (2.0 * PI))
            }
            return a
        }
    }
}
