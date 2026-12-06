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
 * Estimates the gravity component of the specific force by low-pass filtering accelerometer
 * measurements, in the body frame with NED axes.
 *
 * The accelerometer measures the sum of the reaction to gravity and of the linear acceleration of
 * the device. Gravity changes slowly in the body frame (only when the device rotates) while hand
 * motion averages to zero, so a low-pass filter keeps the first. Each sample is first converted
 * to NED and compensated (with the bias Android reports, or with [measurementCorrector] when
 * set), then filtered, and finally validated, flagged and rescaled by [BaseGravityProcessor].
 *
 * When [averagingFilter] is a [LowPassAveragingFilter] (the default) the processor applies an
 * exponential low-pass filter whose gain is derived from the elapsed time between samples:
 * `alpha = 1 - exp(-dt / tau)`, `g = g + alpha * (a - g)`, so the result does not depend on the
 * sensor rate (50 - 500 Hz). The filter is initialised with the first sample (not with zero), so
 * the state starts at the first sample. As with any [AveragingFilter], the first sample only
 * initialises the filter and [process] returns false for it. Any other [AveragingFilter] is used as
 * provided.
 *
 * Limits: a sustained linear acceleration (longer than the time constant) is not removed and
 * tilts the estimate, and a larger time constant makes the estimate lag a rotation of the
 * device, since no gyroscope is used.
 *
 * @property averagingFilter filter applied to the compensated accelerometer samples. When it is
 * a [LowPassAveragingFilter] (default, with a time constant of [DEFAULT_TAU]) the exponential
 * filter of this processor is used instead of the filter object, which then only supplies the
 * initial value of [tau]. Any other filter is called on every sample and reset by [reset].
 * @param location current device location, used to compute the expected gravity norm, or `null`
 * to use standard gravity.
 * @param adjustGravityNorm whether the estimated vector is rescaled to the expected gravity norm
 * (that of [location], or standard gravity when there is none), keeping its direction. Without a
 * location this should only be enabled when the device is close to sea level.
 * @param processorListener listener notified, on the calling thread, of each new gravity
 * estimate, or `null` for none.
 * @see GravityProcessor
 * @see MeasurementCorrector
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Gravity from the
 * accelerometer") of the documentation site.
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
     * Time constant, in seconds, of the exponential low-pass filter (gain
     * `alpha = 1 - exp(-dt / tau)`). A larger value removes more linear acceleration and noise
     * but makes gravity lag a rotation of the device; the cutoff frequency is `1 / (2π·tau)`.
     * Only used when [averagingFilter] is a [LowPassAveragingFilter]. Default is 0.5 s
     * ([DEFAULT_TAU]) unless the provided filter specifies a different time constant. A change
     * takes effect on the next sample.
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
     * Android-reported bias only. The reference is volatile, so it can be replaced from another
     * thread; a corrector must not be modified while it is in use.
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
     * Processes an accelerometer measurement: converts it to NED if needed, compensates it,
     * low-pass filters it, validates the result, updates `gx`, `gy`, `gz`, `isReliable`,
     * `timestamp` and `accuracy`, and notifies the listener. The reliability flag is computed
     * from the norm of the compensated sample before filtering.
     *
     * @param measurement accelerometer measurement in meters per squared second (m/s^2), in ENU
     * (as collected) or NED coordinates, with the bias reported by Android when the sensor is
     * uncalibrated. It is not modified.
     * @param timestamp time of the sample in nanoseconds, used to derive the filter gain.
     * Defaults to the timestamp of the measurement; a synced collector may provide the common
     * timestamp instead.
     * @return `true` if gravity was updated and the listener notified; `false` for the first
     * sample (which only initialises the filter), for a sample whose timestamp does not advance,
     * and when the sample is not finite or the filtered norm is below 1e-3 m/s^2 (free fall). In
     * those cases the previous gravity is kept.
     */
    override fun process(
        measurement: AccelerometerSensorMeasurement,
        timestamp: Long
    ): Boolean {
        measurement.toNed(nedMeasurement)
        val corrector = measurementCorrector
        if (corrector != null) {
            corrector.correct(nedMeasurement, filterInput)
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
     * Resets this processor and its filter state, so that the next sample initialises the filter
     * again. [tau], the corrector, the location and the listener are kept.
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
         * Default time constant of the exponential low-pass filter, in seconds (0.5 s, a cutoff
         * of about 0.32 Hz).
         */
        const val DEFAULT_TAU = 0.5
    }
}