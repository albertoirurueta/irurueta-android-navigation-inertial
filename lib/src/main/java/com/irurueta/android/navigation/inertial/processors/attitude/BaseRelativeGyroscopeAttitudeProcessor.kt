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

import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.units.TimeConverter

/**
 * Base class to estimate the relative attitude of the device, with respect to its attitude at the
 * first sample, by integrating gyroscope measurements only.
 *
 * This class holds what every integration scheme needs: the conversion of each measurement to the
 * body frame with NED axes and its compensation ([updateTriad]), the time elapsed between
 * consecutive samples derived from their timestamps ([updateTimeInterval], [timeIntervalSeconds])
 * and the accumulated [attitude]. A subclass implements [process] with the integration step.
 *
 * The attitude is a body-to-reference Hamilton quaternion that starts at the identity, where the
 * reference frame is the body frame (NED axes) at the first sample after construction or [reset].
 * Its heading is therefore arbitrary, and it drifts with the residual gyroscope bias because
 * nothing corrects it. Instances are not thread-safe.
 *
 * @property processorListener listener notified, on the calling thread, of each new relative
 * attitude, or `null` for none.
 * @see RelativeGyroscopeAttitudeProcessor
 * @see "Gyroscope integration" page (gyroscope-integration.adoc) of the documentation site.
 */
abstract class BaseRelativeGyroscopeAttitudeProcessor(var processorListener: OnProcessedListener?) {

    /**
     * Timestamp of previous sample expressed in nanoseconds.
     */
    private var previousTimestamp: Long = -1L

    /**
     * Working attitude where a subclass accumulates the integration of all gyroscope samples
     * (body to initial body frame, NED axes). It is copied into [attitude] after each step.
     */
    protected val internalAttitude = Quaternion()

    /**
     * Reused measurement holding the last gyroscope sample converted to NED axes by
     * [updateTriad].
     */
    protected val nedMeasurement = GyroscopeSensorMeasurement()

    /**
     * Angular speed of the last sample after [updateTriad]: body frame with NED axes, radians per
     * second (rad/s), compensated with the bias Android reports or with [measurementCorrector].
     */
    protected val triad = AngularSpeedTriad()

    /**
     * Time elapsed between the last two gyroscope samples, in seconds, derived from their
     * timestamps. It is the step of the last integration. Zero until two samples have been
     * processed and after [reset].
     */
    var timeIntervalSeconds = 0.0
        private set

    /**
     * Optional corrector removing systematic gyroscope errors (bias, scale factor/cross-coupling,
     * see [MeasurementCorrector]) from each sample before integrating it.
     * When set and it has gyroscope parameters, the raw sample (without the Android-reported bias
     * compensation) is corrected with them; otherwise the sample is compensated with the
     * Android-reported bias only.
     * This processor does not receive accelerometer samples, so the g-dependent term `Gg·f` cannot
     * be removed. The calibrated bias is solved together with `Gg`, so when `Gg` is not zero the
     * calibration is not applied and the Android-reported bias is kept (see
     * [MeasurementCorrector.correct]). The reference is volatile, so it can be replaced from
     * another thread; a corrector must not be modified while it is in use.
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null

    /**
     * Last estimated relative attitude: Hamilton quaternion from the body frame to the body frame
     * at the first sample (both with NED axes). It is the identity until the second sample is
     * processed and after [reset]. The same instance is updated in place on every sample, so it
     * must be copied to keep a value across samples.
     */
    val attitude = Quaternion()

    /**
     * Integrates a gyroscope measurement into the accumulated [attitude] and notifies
     * [processorListener].
     *
     * @param measurement gyroscope measurement in radians per second (rad/s), in ENU (as
     * collected) or NED coordinates, with the bias reported by Android when the sensor is
     * uncalibrated. It is not modified.
     * @param timestamp time of the sample in nanoseconds, used to derive the integration step.
     * Defaults to the timestamp of the measurement; a synced collector may provide the common
     * timestamp instead.
     * @return `true` if a new relative attitude was estimated and notified; `false` for the first
     * sample, which only stores the timestamp and the angular speed.
     */
    abstract fun process(
        measurement: GyroscopeSensorMeasurement,
        timestamp: Long = measurement.timestamp
    ): Boolean

    /**
     * Resets this processor to its initial state: identity attitude and no previous timestamp, so
     * that the next sample is a first sample again and defines a new reference frame. The
     * corrector and the listener are kept.
     * Subclasses holding additional state must override this method and call the super
     * implementation.
     */
    open fun reset() {
        previousTimestamp = -1L
        timeIntervalSeconds = 0.0

        resetQuaternion(attitude)
        resetQuaternion(internalAttitude)
    }

    /**
     * Converts a gyroscope measurement to NED axes, compensates it (with [measurementCorrector]
     * when set, otherwise with the bias Android reports) and stores the result into [triad] in
     * radians per second.
     *
     * @param measurement gyroscope measurement in ENU or NED coordinates. It is not modified.
     */
    protected fun updateTriad(measurement: GyroscopeSensorMeasurement) {
        measurement.toNed(nedMeasurement)
        val corrector = measurementCorrector
        if (corrector != null) {
            corrector.correct(nedMeasurement, null, triad)
        } else {
            nedMeasurement.toTriad(triad)
        }
    }

    /**
     * Updates [timeIntervalSeconds] with the time elapsed since the previous sample and stores
     * the provided timestamp as the previous one.
     *
     * A sample is the first one when no previous timestamp is stored. A stored timestamp of zero
     * or less also counts as none, so a stream whose first timestamp is 0 loses one more sample.
     * The interval is not validated: a timestamp that does not advance gives a zero or negative
     * interval.
     *
     * @param timestamp time of the current sample in nanoseconds.
     * @return `true` if this is the first sample (no interval is available yet), `false`
     * otherwise.
     */
    protected fun updateTimeInterval(timestamp: Long): Boolean {
        val isFirst = previousTimestamp <= 0
        if (!isFirst) {
            val diff = timestamp - previousTimestamp
            timeIntervalSeconds = TimeConverter.nanosecondToSecond(diff.toDouble())
        }
        previousTimestamp = timestamp

        return isFirst
    }

    internal companion object {
        /**
         * Resets provided quaternion to the identity.
         *
         * @param q quaternion to be reset.
         */
        internal fun resetQuaternion(q: Quaternion) {
            q.a = 1.0
            q.b = 0.0
            q.c = 0.0
            q.d = 0.0
            q.normalize()
        }
    }

    /**
     * Listener notified each time a new relative attitude has been estimated.
     */
    fun interface OnProcessedListener {
        /**
         * Called, on the thread that called [process], when a new relative attitude is estimated.
         *
         * @param processor processor that raised this event.
         * @param attitude estimated attitude, from the body frame to the body frame at the first
         * sample (NED axes). The instance is reused by the processor, so it must be copied to be
         * kept after this call returns.
         * @param accuracy accuracy reported by Android for the gyroscope, or `null` when it is
         * unknown.
         */
        fun onProcessed(
            processor: BaseRelativeGyroscopeAttitudeProcessor,
            attitude: Quaternion,
            accuracy: SensorAccuracy?
        )
    }
}