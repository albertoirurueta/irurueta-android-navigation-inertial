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
import com.irurueta.sorting.Sorter
import com.irurueta.units.Measurement
import kotlin.math.ceil
import kotlin.math.min

/**
 * Moving median filter.
 *
 * The output is the median, computed independently for each axis, of the last `N` samples, where
 * `N = ceil(timeConstant / dt)` and `dt` is the interval between the last two samples in seconds.
 * The window length is recomputed on every sample, so the window always spans about
 * `timeConstant` seconds whatever the sensor rate. The first filtered sample is returned
 * unchanged, because a single sample has no median to compute.
 *
 * For the default values at 50 Hz (`dt` = 0.02 s, `timeConstant` = 0.1 s) the window has 5
 * samples. Unlike a mean, the median rejects isolated spikes instead of spreading them over the
 * window, at the cost of sorting the window on every sample. It is a non-linear filter, so it has
 * no cutoff frequency.
 *
 * The filter keeps a copy of every sample in the window, so it allocates one triad per sample.
 *
 * @param U type of unit of the filtered triad (for example `AccelerationUnit`).
 * @param M type of measurement of each coordinate of the triad (for example `Acceleration`).
 * @param T type of triad being filtered (usually an `AccelerationTriad`).
 * @param timeConstant duration of the median window, in seconds. Defaults to
 * [AveragingFilter.DEFAULT_TIME_CONSTANT] (0.1 s).
 * @throws IllegalArgumentException if provided time constant is zero, negative or NaN.
 * @see AveragingFilter
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Averaging filters") of the
 * documentation site.
 */
class MedianAveragingFilter<U : Enum<*>, M : Measurement<U>, T : Triad<U, M, T>>(
    timeConstant: Double = DEFAULT_TIME_CONSTANT
) : AveragingFilter<U, M, T>(timeConstant) {

    /**
     * Last set of measurements within the FIR window length being averaged.
     */
    private val values = ArrayDeque<T>()

    /**
     * Sorter to compute median values.
     */
    private val sorter = Sorter.create<Double>()

    /**
     * Reused Array to contain values to be used for median computation.
     */
    private var windowedValues: DoubleArray? = null

    /**
     * Copy constructor: creates a filter with the time constant, previous timestamp and a copy of
     * the samples of the window of the provided one.
     *
     * @param input filter instance to copy from.
     */
    constructor(input: MedianAveragingFilter<U, M, T>) : this() {
        copyFrom(input)
    }

    /**
     * Makes a deep copy from provided filter into this instance: time constant, previous
     * timestamp and a copy of each sample of its window. The two filters share no state afterwards.
     *
     * @param input filter instance to copy from.
     */
    fun copyFrom(input: MedianAveragingFilter<U, M, T>) {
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
    fun copyTo(output: MedianAveragingFilter<U, M, T>) {
        output.copyFrom(this)
    }

    /**
     * Resets this filter to its initial state: the previous timestamp is forgotten and the window
     * is emptied. The time constant is kept.
     */
    override fun reset() {
        super.reset()
        values.clear()
        windowedValues = null
    }

    /**
     * Appends a copy of the sample to the window, drops the samples that exceed
     * `ceil(timeConstant / intervalSeconds)` and stores the per-axis median of the remaining ones.
     *
     * @param input sample to be filtered.
     * @param output triad where the median is stored, with the unit of [input]. Its previous
     * content is ignored. The stored samples are compared without unit conversion, so every sample
     * must use the same unit.
     * @param intervalSeconds time elapsed since the previous sample, in seconds.
     * @return `true` if [output] was updated, `false` if [intervalSeconds] is not positive.
     */
    override fun process(input: T, output: T, intervalSeconds: Double): Boolean {
        if (intervalSeconds <= 0.0) {
            return false
        }

        val freq = 1.0 / intervalSeconds

        val filterWindow = ceil(freq * timeConstant).toInt()

        var windowedValues = this.windowedValues
        if (windowedValues == null || windowedValues.size != filterWindow) {
            val valuesSize = min(filterWindow, values.size + 1)
            windowedValues = DoubleArray(valuesSize)
            this.windowedValues = windowedValues
        }

        val valueX = input.valueX
        val valueY = input.valueY
        val valueZ = input.valueZ

        val value = input.copy()
        values.addLast(value)

        while (values.size > filterWindow) {
            values.removeFirst()
        }

        if (values.size > 1) {
            computeMedian(output, input.unit)
        } else {
            output.setValueCoordinatesAndUnit(valueX, valueY, valueZ, input.unit)
        }

        return true
    }

    /**
     * Computes median values of samples within window.
     *
     * @param output measurement containing result of filtering.
     * @param unit output unit to be set
     */
    private fun computeMedian(output: T, unit: U) {
        val windowedValues = this.windowedValues ?: return

        // X coordinate
        for ((index, value) in values.withIndex()) {
            windowedValues[index] = value.valueX
        }
        output.valueX = sorter.median(windowedValues)

        // Y coordinate
        for ((index, value) in values.withIndex()) {
            windowedValues[index] = value.valueY
        }
        output.valueY = sorter.median(windowedValues)

        // Z coordinate
        for ((index, value) in values.withIndex()) {
            windowedValues[index] = value.valueZ
        }
        output.valueZ = sorter.median(windowedValues)

        output.unit = unit
    }
}