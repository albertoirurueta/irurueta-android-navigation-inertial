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

package com.irurueta.android.navigation.inertial.processors.attitude

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit
import com.irurueta.units.TimeConverter
import kotlin.math.exp
import kotlin.math.sqrt

/**
 * Collects accelerometer measurements and uses a low-pass filter to assume it is the gravity
 * component of specific force and converts it to NED coordinates system.
 *
 * When [averagingFilter] is a [LowPassAveragingFilter] (the default) the processor applies an
 * exponential low-pass filter whose gain is derived from the elapsed time between samples:
 * `alpha = 1 - exp(-dt / tau)`, `g = g + alpha * (a - g)`, so the result does not depend on the
 * sensor rate (50 - 500 Hz). The filter is initialised with the first sample (not with zero), so
 * the state starts at the first sample. As with any [AveragingFilter], the first sample only
 * initialises the filter and [process] returns false for it. Any other [AveragingFilter] is used as
 * provided.
 *
 * @property averagingFilter an averaging filter for accelerometer samples to obtain
 * sensed gravity component of specific force. When it is a [LowPassAveragingFilter], its
 * time constant initialises [tau].
 * @param location current device location.
 * @param adjustGravityNorm indicates whether gravity norm must be adjusted to either Earth
 * standard norm, or norm at provided location. If no location is provided, this should only be
 * enabled when device is close to sea level.
 * @param processorListener listener to notify new gravity measurements.
 */
class AccelerometerGravityProcessor(
    val averagingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> =
        LowPassAveragingFilter(DEFAULT_TAU),
    location: Location? = null,
    adjustGravityNorm: Boolean = true,
    processorListener: OnProcessedListener<AccelerometerSensorMeasurement>? = null
) : BaseGravityProcessor<AccelerometerSensorMeasurement>(
    location,
    adjustGravityNorm,
    processorListener
) {
    /**
     * Time constant, in seconds, of the exponential low-pass filter. Only used when
     * [averagingFilter] is a [LowPassAveragingFilter]. Default is 0.5 s unless the provided
     * filter specifies a different time constant.
     *
     * @throws IllegalArgumentException if provided value is zero, negative or NaN.
     */
    var tau: Double = (averagingFilter as? LowPassAveragingFilter)?.timeConstant ?: DEFAULT_TAU
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0)
            field = value
        }

    /**
     * Optional corrector removing systematic accelerometer errors (bias and scale
     * factor/cross-coupling, see [MeasurementCorrector]) from each sample before filtering.
     * When set, the raw sample (without the Android-reported bias compensation) is corrected
     * with the corrector parameters; when null (default) the sample is compensated with the
     * Android-reported bias only.
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null

    /**
     * Indicates whether the low-pass state has been initialised with a first sample.
     */
    private var lowPassInitialized = false

    /**
     * Timestamp of previous sample in nanoseconds, used by the low-pass filter.
     */
    private var previousTimestamp = 0L

    /**
     * Accelerometer measurement being reused and containing measurements converted into NED
     * coordinates system.
     */
    private val nedMeasurement = AccelerometerSensorMeasurement()

    /**
     * Acceleration triad to be reused containing input values for averaging filter.
     */
    private val filterInput = AccelerationTriad()

    /**
     * Processes an accelerometer sensor measurement collected by a collector or a syncer.
     * Notice that this processor will convert provided measurements to NED coordinates system if
     * needed, and results will always be returned in NED coordinates system.
     *
     * @param measurement measurement expressed in ENU or NED coordinates system to be processed.
     * @param timestamp optional timestamp that can be provided to override timestamp associated to
     * accelerometer measurement. If not set, the timestamp from measurement is used.
     * @return true if a new gravity is estimated, false otherwise.
     */
    override fun process(
        measurement: AccelerometerSensorMeasurement,
        timestamp: Long
    ): Boolean {
        measurement.toNed(nedMeasurement)
        val corrector = measurementCorrector
        if (corrector != null) {
            nedMeasurement.toRawTriad(filterInput)
            corrector.correctAcceleration(filterInput, filterInput)
        } else {
            nedMeasurement.toTriad(filterInput)
        }

        val norm = sqrt(
            filterInput.valueX * filterInput.valueX + filterInput.valueY * filterInput.valueY +
                    filterInput.valueZ * filterInput.valueZ
        )
        if (!norm.isFinite()) {
            return false
        }

        val filtered = if (averagingFilter is LowPassAveragingFilter) {
            lowPass(timestamp)
        } else {
            averagingFilter.filter(filterInput, triad, timestamp)
        }

        return filtered && finishProcessingAndNotify(measurement, timestamp, norm)
    }

    /**
     * Resets this processor and its filter state.
     */
    override fun reset() {
        super.reset()
        averagingFilter.reset()
        lowPassInitialized = false
        previousTimestamp = 0L
    }

    /**
     * Applies exponential low-pass filter to current input, storing result in [triad].
     *
     * @param timestamp timestamp of current sample in nanoseconds.
     * @return true if result is available, false for the first sample (which only initialises
     * the state) or if time did not advance.
     */
    private fun lowPass(timestamp: Long): Boolean {
        if (!lowPassInitialized) {
            triad.setValueCoordinatesAndUnit(
                filterInput.valueX,
                filterInput.valueY,
                filterInput.valueZ,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
            lowPassInitialized = true
            previousTimestamp = timestamp
            return false
        }

        val dt = TimeConverter.nanosecondToSecond((timestamp - previousTimestamp).toDouble())
        if (dt <= 0.0) {
            return false
        }
        previousTimestamp = timestamp

        val alpha = 1.0 - exp(-dt / tau)
        val x = triad.valueX
        val y = triad.valueY
        val z = triad.valueZ
        triad.setValueCoordinatesAndUnit(
            x + alpha * (filterInput.valueX - x),
            y + alpha * (filterInput.valueY - y),
            z + alpha * (filterInput.valueZ - z),
            AccelerationUnit.METERS_PER_SQUARED_SECOND
        )
        return true
    }

    companion object {
        /**
         * Default time constant of the low-pass filter in seconds.
         */
        const val DEFAULT_TAU = 0.5
    }
}