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
import kotlin.math.ceil

/**
 * FIR (Finite Impulse Response) moving average filter.
 *
 * The output is the mean, per axis, of the last `N` samples, where
 * `N = ceil(timeConstant / dt)` and `dt` is the interval between the last two samples in seconds.
 * The window length is recomputed on every sample, so the window always spans about
 * `timeConstant` seconds whatever the sensor rate. While fewer than `N` samples have been
 * received, the mean of the available ones is returned.
 *
 * For the default values at 50 Hz (`dt` = 0.02 s, `timeConstant` = 0.1 s) the window has 5
 * samples. A moving average has linear phase (a delay of half the window) and its first spectral
 * null at `1 / timeConstant` Hz.
 *
 * The filter keeps a copy of every sample in the window, so it allocates one triad per sample.
 *
 * @param U type of unit of the filtered triad (for example `AccelerationUnit`).
 * @param M type of measurement of each coordinate of the triad (for example `Acceleration`).
 * @param T type of triad being filtered (usually an `AccelerationTriad`).
 * @param timeConstant duration of the averaging window, in seconds. Defaults to
 * [AveragingFilter.DEFAULT_TIME_CONSTANT] (0.1 s).
 * @throws IllegalArgumentException if provided time constant is zero, negative or NaN.
 * @see AveragingFilter
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Averaging filters") of the
 * documentation site.
 */
class MeanAveragingFilter<U : Enum<*>, M : Measurement<U>, T : Triad<U, M, T>>(
    timeConstant: Double = DEFAULT_TIME_CONSTANT
) : AveragingFilter<U, M, T>(timeConstant) {

    /**
     * Last set of measurements within the FIR window length being averaged.
     */
    private val values = ArrayDeque<T>()

    /**
     * Copy constructor: creates a filter with the time constant, previous timestamp and a copy of
     * the samples of the window of the provided one.
     *
     * @param input filter instance to copy from.
     */
    constructor(input: MeanAveragingFilter<U, M, T>) : this() {
        copyFrom(input)
    }

    /**
     * Makes a deep copy from provided filter into this instance: time constant, previous
     * timestamp and a copy of each sample of its window. The two filters share no state afterwards.
     *
     * @param input filter instance to copy from.
     */
    fun copyFrom(input: MeanAveragingFilter<U, M, T>) {
        super.copyFrom(input)

        values.clear()
        for (value in input.values) {
            values.addLast(value.copy())
        }
    }

    /**
     * Makes a deep copy to provided filter from this instance: time constant, previous timestamp
     * and a copy of each sample of the window. The two filters share no state afterwards.
     *
     * @param output filter instance to copy to.
     */
    fun copyTo(output: MeanAveragingFilter<U, M, T>) {
        output.copyFrom(this)
    }

    /**
     * Resets this filter to its initial state: the previous timestamp is forgotten and the window
     * is emptied. The time constant is kept.
     */
    override fun reset() {
        super.reset()
        values.clear()
    }

    /**
     * Appends a copy of the sample to the window, drops the samples that exceed
     * `ceil(timeConstant / intervalSeconds)` and stores the mean of the remaining ones.
     *
     * @param input sample to be filtered.
     * @param output triad where the mean is stored, with the unit of [input]. Its previous content
     * is ignored. The stored samples are averaged without unit conversion, so every sample must
     * use the same unit.
     * @param intervalSeconds time elapsed since the previous sample, in seconds.
     * @return `true` if [output] was updated, `false` if [intervalSeconds] is not positive.
     */
    override fun process(input: T, output: T, intervalSeconds: Double): Boolean {
        if (intervalSeconds <= 0.0) {
            return false
        }

        val valueX = input.valueX
        val valueY = input.valueY
        val valueZ = input.valueZ

        val freq = 1.0 / intervalSeconds

        val filterWindow = ceil(freq * timeConstant).toInt()

        val value = input.copy()
        values.addLast(value)

        while (values.size > filterWindow) {
            values.removeFirst()
        }

        if (!values.isEmpty()) {
            computeMean(output, input.unit)
        } else {
            output.setValueCoordinatesAndUnit(valueX, valueY, valueZ, input.unit)
        }

        return true
    }

    /**
     * Computes mean values of samples within window.
     *
     * @param output measurement containing result of filtering.
     * @param unit output unit to be set
     */
    private fun computeMean(output: T, unit: U) {
        // reset to zero
        output.valueX = 0.0
        output.valueY = 0.0
        output.valueZ = 0.0

        // sum values
        for (value in values) {
            output.valueX += value.valueX
            output.valueY += value.valueY
            output.valueZ += value.valueZ
        }

        // divide by size of values array
        val size = values.size
        output.valueX /= size
        output.valueY /= size
        output.valueZ /= size
        output.unit = unit
    }
}