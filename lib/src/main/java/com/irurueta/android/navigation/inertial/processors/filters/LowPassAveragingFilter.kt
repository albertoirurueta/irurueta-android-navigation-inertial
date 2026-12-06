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

package com.irurueta.android.navigation.inertial.processors.filters

import com.irurueta.navigation.inertial.calibration.Triad
import com.irurueta.units.Measurement

/**
 * First order IIR (Infinite Impulse Response) low-pass filter.
 *
 * Each sample `x[k]` updates the previous output `y[k-1]` as
 *
 * ```
 * y[k] = b · y[k-1] + (1 - b) · x[k],    b = τ / (τ + dt[k])
 * ```
 *
 * where `τ` is `timeConstant` in seconds and `dt[k]` is the measured interval between the two
 * samples in seconds. This is the backward Euler discretisation of the continuous first order
 * low-pass filter `τ·dy/dt + y = x`, whose cutoff (-3 dB) frequency is
 *
 * ```
 * fc = 1 / (2π·τ)
 * ```
 *
 * in Hz. The cutoff is set by `τ` alone: because `b` is recomputed from `dt[k]` on every sample,
 * it does not change with the sensor rate. The discrete filter decays by `b` per sample, which
 * corresponds to an effective time constant `τ' = -dt / ln(b)`; `τ'` tends to `τ` when `dt ≪ τ`.
 *
 * For the default `τ` = 0.1 s the nominal cutoff is `1 / (2π·0.1)` ≈ 1.59 Hz. At 50 Hz
 * (`dt` = 0.02 s), `b = 0.1 / 0.12` ≈ 0.8333, `τ'` = `-0.02 / ln(0.8333)` ≈ 0.110 s and the
 * effective cutoff is about 1.45 Hz.
 *
 * The filter keeps no copy of its state: the `output` triad provided to [filter] is read as
 * `y[k-1]` and overwritten with `y[k]`, so the same instance must be provided on every call, and
 * its initial content is the initial state of the filter.
 *
 * Inside `AccelerometerGravityProcessor` this class only selects the exponential filter of that
 * processor and supplies its initial time constant; its own [filter] method is not called there.
 *
 * @param U type of unit of the filtered triad (for example `AccelerationUnit`).
 * @param M type of measurement of each coordinate of the triad (for example `Acceleration`).
 * @param T type of triad being filtered (usually an `AccelerationTriad`).
 * @param timeConstant time constant `τ` of the filter, in seconds. Defaults to
 * [AveragingFilter.DEFAULT_TIME_CONSTANT] (0.1 s).
 * @throws IllegalArgumentException if provided time constant is zero, negative or NaN.
 * @see AveragingFilter
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Averaging filters") of the
 * documentation site.
 */
class LowPassAveragingFilter<U : Enum<*>, M : Measurement<U>, T : Triad<U, M, T>>(
    timeConstant: Double = DEFAULT_TIME_CONSTANT
) : AveragingFilter<U, M, T>(timeConstant) {

    /**
     * Copy constructor: creates a filter with the time constant and previous timestamp of the
     * provided one. The filtered value is not copied, because it lives in the output triad.
     *
     * @param input filter instance to copy from.
     */
    constructor(input: LowPassAveragingFilter<U, M, T>) : this() {
        copyFrom(input)
    }

    /**
     * Copies the time constant and previous timestamp from provided filter into this instance.
     *
     * @param input filter instance to copy from.
     */
    fun copyFrom(input: LowPassAveragingFilter<U, M, T>) {
        super.copyFrom(input)
    }

    /**
     * Copies the time constant and previous timestamp from this instance to provided filter.
     *
     * @param output filter instance to copy to.
     */
    fun copyTo(output: LowPassAveragingFilter<U, M, T>) {
        super.copyTo(output)
    }

    /**
     * Applies `y[k] = b·y[k-1] + (1 - b)·x[k]` with `b = timeConstant / (timeConstant + dt)` to
     * each axis.
     *
     * @param input sample `x[k]` to be filtered.
     * @param output triad read as the previous output `y[k-1]` and overwritten with `y[k]`, with
     * the unit of [input]. The values are combined without unit conversion, so it must already be
     * expressed in the unit of [input].
     * @param intervalSeconds time elapsed since the previous sample, in seconds.
     * @return `true` if [output] was updated, `false` if [intervalSeconds] is not positive.
     */
    override fun process(input: T, output: T, intervalSeconds: Double): Boolean {
        if (intervalSeconds <= 0.0) {
            return false
        }

        val alpha = timeConstant / (timeConstant + intervalSeconds)
        val oneMinusAlpha = 1.0 - alpha

        val inputX = input.valueX
        val inputY = input.valueY
        val inputZ = input.valueZ

        val prevX = output.valueX
        val prevY = output.valueY
        val prevZ = output.valueZ

        val outputX = alpha * prevX + oneMinusAlpha * inputX
        val outputY = alpha * prevY + oneMinusAlpha * inputY
        val outputZ = alpha * prevZ + oneMinusAlpha * inputZ

        output.setValueCoordinatesAndUnit(outputX, outputY, outputZ, input.unit)

        return true
    }
}
