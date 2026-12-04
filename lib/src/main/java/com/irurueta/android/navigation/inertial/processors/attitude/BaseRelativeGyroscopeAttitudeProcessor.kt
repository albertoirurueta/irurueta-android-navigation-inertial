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
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.units.TimeConverter

/**
 * Base class to estimate relative attitude of device respect to an arbitrary initial attitude using
 * gyroscope measurements only.
 *
 * @property processorListener listener to notify new relative attitudes.
 */
abstract class BaseRelativeGyroscopeAttitudeProcessor(var processorListener: OnProcessedListener?) {

    /**
     * Timestamp of previous sample expressed in nanoseconds.
     */
    private var previousTimestamp: Long = -1L

    /**
     * Instance to be reused which contains integrated attitude of all gyroscope samples.
     */
    protected val internalAttitude = Quaternion()

    /**
     * Measurement to be reused expressed in NED coordinates system.
     */
    protected val nedMeasurement = GyroscopeSensorMeasurement()

    /**
     * Triad to be reused
     */
    protected val triad = AngularSpeedTriad()

    /**
     * Zero specific force to be reused, since this processor only receives gyroscope samples.
     */
    private val zeroSpecificForce = AccelerationTriad()

    /**
     * Time interval expressed in seconds between consecutive gyroscope measurements
     */
    var timeIntervalSeconds = 0.0
        private set

    /**
     * Optional corrector removing systematic gyroscope errors (bias, scale factor/cross-coupling,
     * see [MeasurementCorrector]) from each sample before integrating it.
     * When set, the raw sample (without the Android-reported bias compensation) is corrected with
     * the corrector parameters; when null (default) the sample is compensated with the
     * Android-reported bias only.
     * This processor does not receive accelerometer samples, so the g-dependent bias term of the
     * corrector is evaluated with a zero specific force (i.e. it is ignored).
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null

    /**
     * Instance to be reused which contains integrated attitude of all gyroscope samples using NED
     * coordinates system.
     */
    val attitude = Quaternion()

    /**
     * Processes a gyroscope sensor measurement to integrate angular speed values to obtain
     * an accumulated attitude from an arbitrary attitude of origin.
     *
     * @param measurement gyroscope measurement expressed in ENU android coordinates system to be
     * processed
     * @param timestamp optional timestamp that can be provided to override timestamp associated to
     * gyroscope measurement. If not set, the timestamp from gyroscope measurement is used.
     * @return true if a new relative attitude is estimated, false otherwise.
     */
    abstract fun process(
        measurement: GyroscopeSensorMeasurement,
        timestamp: Long = measurement.timestamp
    ): Boolean

    /**
     * Resets this processor to its initial state.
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
     * Converts gyroscope measurement values to NED coordinates and stores the result into [triad].
     *
     * @param measurement a gyroscope measurement.
     */
    protected fun updateTriad(measurement: GyroscopeSensorMeasurement) {
        measurement.toNed(nedMeasurement)
        val corrector = measurementCorrector
        if (corrector != null) {
            nedMeasurement.toRawTriad(triad)
            corrector.correctAngularSpeed(triad, zeroSpecificForce, triad)
        } else {
            nedMeasurement.toTriad(triad)
        }
    }

    /**
     * Updates current time interval estimation between gyroscope measurements.
     *
     * @param timestamp optional timestamp that can be provided to override timestamp associated to
     * gyroscope measurement. If not set, the timestamp from gyroscope measurement is used.
     * @return true if it is the 1st measurement by the time interval estimator, false otherwise.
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
     * Interface to notify when a new relative attitude has been processed.
     */
    fun interface OnProcessedListener {
        /**
         * Called when a new relative attitude measurement is processed.
         *
         * @param processor processor that raised this event.
         * @param attitude estimated relative attitude.
         * @param accuracy gyroscope sensor accuracy.
         */
        fun onProcessed(
            processor: BaseRelativeGyroscopeAttitudeProcessor,
            attitude: Quaternion,
            accuracy: SensorAccuracy?
        )
    }
}