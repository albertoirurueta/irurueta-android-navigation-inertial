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

import android.hardware.SensorManager
import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.NEDGravity
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import com.irurueta.units.AccelerationUnit
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Base class for a gravity processor.
 * Collects accelerometer or gravity sensor measurements and process them and converts
 * them to NED coordinates.
 *
 * Samples whose norm is (almost) zero, as happens in free fall, cannot define a gravity direction.
 * They are discarded: the previous gravity is kept, [process] returns false and listeners are not
 * notified, so no NaN is ever propagated.
 *
 * Samples whose norm differs from the expected gravity norm by more than [accelerationGate]
 * (i.e. `| |a| - g | > gate`) are dominated by linear acceleration, so the sensed direction is not
 * the gravity direction. They are still processed, but [isReliable] is set to false so that
 * attitude fusion filters can reduce the weight of the accelerometer.
 *
 * At rest the accelerometer measures specific force, the reaction to gravity, which is `-g` on the
 * NED down axis (Groves, eq. 5.100), so the gravity direction is obtained from the (low-pass
 * filtered) measurement. Gravity sensors report the gravity vector directly.
 *
 * @property adjustGravityNorm indicates whether gravity norm must be adjusted to either Earth
 * standard norm, or norm at provided location. If no location is provided, this should only be
 * enabled when device is close to sea level.
 * @property processorListener listener to notify new gravity measurements.
 * @param location current device location.
 */
abstract class BaseGravityProcessor<T : SensorMeasurement<T>>(
    location: Location?,
    var adjustGravityNorm: Boolean,
    var processorListener: OnProcessedListener<T>?
) {

    /**
     * Current device location. Setting a new value invalidates the cached [expectedGravityNorm].
     * If the same instance is modified in place, it must be set again to refresh the cache.
     */
    var location: Location? = location
        set(value) {
            field = value
            cachedExpectedGravityNorm = Double.NaN
        }

    /**
     * Maximum allowed difference, expressed in meters per squared second (m/s^2), between the norm
     * of a sample and the expected gravity norm for the sample to be considered reliable.
     * Default value is 10 % of standard gravity.
     *
     * @throws IllegalArgumentException if provided value is negative or NaN.
     */
    var accelerationGate: Double = DEFAULT_ACCELERATION_GATE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0)
            field = value
        }

    /**
     * Indicates whether the last processed sample is reliable as a gravity measurement, that is,
     * its norm is within [accelerationGate] of [expectedGravityNorm].
     */
    var isReliable: Boolean = true
        private set

    /**
     * Cached expected gravity norm for current location. NaN when not computed.
     */
    private var cachedExpectedGravityNorm = Double.NaN

    /**
     * Gravity expressed in NED coordinates.
     */
    private val nedGravity = NEDGravity()

    /**
     * Position expressed in NED coordinates. Only used if location is provided.
     */
    private val nedPosition = NEDPosition()

    /**
     * Triad to be reused.
     */
    protected val triad = AccelerationTriad()

    /**
     * X-coordinates of last sensed gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    var gx: Double = 0.0
        private set

    /**
     * Y-coordinate of last sensed gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    var gy: Double = 0.0
        private set

    /**
     * Z-coordinate of last sensed gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    var gz: Double = 0.0
        private set

    /**
     * Gets a new triad containing gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    val gravity: AccelerationTriad
        get() = AccelerationTriad(gx, gy, gz)

    /**
     * Gets norm of current gravity.
     */
    val gravityNorm: Double
        get() = sqrt(gx * gx + gy * gy + gz * gz)

    /**
     * Gets NED position from provided location.
     *
     * @param result instance where converted location expressed in NED coordinates will be stored.
     * @return true if location is available and conversion is computed, false otherwise.
     */
    fun getNedPosition(result: NEDPosition): Boolean {
        val location = this.location
        return if (location != null) {
            location.toNEDPosition(result)
            true
        } else {
            false
        }
    }

    /**
     * Updates provided triad to contain gravity component of specific force expressed in NED
     * coordinates and in meters per squared second (m/s^2).
     *
     * @param result instance where gravity expressed in NED coordinates will be stored.
     */
    fun getGravity(result: AccelerationTriad) {
        result.setValueCoordinatesAndUnit(
            gx,
            gy,
            gz,
            AccelerationUnit.METERS_PER_SQUARED_SECOND
        )
    }

    /**
     * Time in nanoseconds at which the measurement was made. Each measurement will be monotonically
     * increasing using the same time base as [android.os.SystemClock.elapsedRealtimeNanos].
     */
    var timestamp: Long = 0L
        private set

    /**
     * Accuracy of last sensed gravity measurement.
     */
    var accuracy: SensorAccuracy? = null
        private set

    /**
     * Gets expected gravity norm at provided location.
     * If No location is provided, average gravity at sea level is returned instead.
     * This value will be used to adjust gravity norm if [adjustGravityNorm] is true.
     * It is computed once per location and cached.
     */
    val expectedGravityNorm: Double
        get() {
            if (cachedExpectedGravityNorm.isNaN()) {
                val location = this.location
                cachedExpectedGravityNorm = if (location != null) {
                    location.toNEDPosition(nedPosition)
                    NEDGravityEstimator.estimateGravity(nedPosition, nedGravity)
                    nedGravity.norm
                } else {
                    GRAVITY_EARTH
                }
            }
            return cachedExpectedGravityNorm
        }

    /**
     * Processes a gravity or accelerometer sensor measurement collected by a collector or a syncer.
     * Notice that this processor will convert provided measurements to NED coordinates system if
     * needed, and results will always be returned in NED coordinates system.
     *
     * @param measurement measurement expressed in ENU or NED coordinates system to be processed.
     * @param timestamp optional timestamp that can be provided to override timestamp associated to
     * accelerometer or gravity measurement. If not set, the timestamp from measurement is used.
     * @return true if a new gravity is estimated, false otherwise.
     */
    abstract fun process(measurement: T, timestamp: Long = measurement.timestamp): Boolean

    /**
     * Resets this processor to its initial values.
     * Subclasses holding filter state must override this method, call super and reset it.
     */
    open fun reset() {
        gx = 0.0
        gy = 0.0
        gz = 0.0
        timestamp = 0L
        accuracy = null
        isReliable = true
        triad.setValueCoordinatesAndUnit(0.0, 0.0, 0.0, AccelerationUnit.METERS_PER_SQUARED_SECOND)
    }

    /**
     * Adjusts norm (only if [adjustGravityNorm] is true and norm is not degenerate).
     */
    protected fun adjustNorm() {
        if (!adjustGravityNorm) {
            return
        }

        val norm = gravityNorm
        if (norm < MIN_NORM) {
            return
        }

        val factor = expectedGravityNorm / norm
        gx *= factor
        gy *= factor
        gz *= factor
    }

    /**
     * Finish processing and notify listeners.
     *
     * @param measurement measurement expressed in ENU or NED coordinates system to be processed.
     * @param timestamp optional timestamp that can be provided to override timestamp associated to
     * accelerometer or gravity measurement. If not set, the timestamp from measurement is used.
     * @param sampleNorm norm of the raw (unfiltered) sample, used to determine [isReliable].
     * @return true if gravity was updated and listeners notified, false if the sensed gravity
     * norm is degenerate (e.g. free fall) and the sample was discarded.
     */
    protected fun finishProcessingAndNotify(
        measurement: T,
        timestamp: Long,
        sampleNorm: Double
    ): Boolean {
        val x = triad.valueX
        val y = triad.valueY
        val z = triad.valueZ
        if (!(sqrt(x * x + y * y + z * z) >= MIN_NORM)) {
            return false
        }

        gx = x
        gy = y
        gz = z

        isReliable = abs(sampleNorm - expectedGravityNorm) <= accelerationGate

        adjustNorm()

        this.timestamp = timestamp
        accuracy = measurement.accuracy
        processorListener?.onProcessed(this, gx, gy, gz, this.timestamp, accuracy)
        return true
    }

    /**
     * Interface to notify when a new gravity measurement has been processed.
     */
    fun interface OnProcessedListener<T : SensorMeasurement<T>> {

        /**
         * Called when a new gravity measurement is processed.
         *
         * @param processor processor that raised this event.
         * @param gx x-coordinate of sensed gravity component of specific force expressed in NED
         * coordinates and meters per squared second (m/s^2).
         * @param gy y-coordinate of sensed gravity component of specific force expressed in NED
         * coordinates and meters per squared second (m/s^2).
         * @param gz z-coordinate of sensed gravity component of specific force expressed in NED
         * coordinates and meters per squared second (m/s^2).
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * will be monotonically increasing using the same time base as
         * [android.os.SystemClock.elapsedRealtimeNanos].
         * @param accuracy gravity or accelerometer sensor accuracy.
         */
        fun onProcessed(
            processor: BaseGravityProcessor<T>,
            gx: Double,
            gy: Double,
            gz: Double,
            timestamp: Long,
            accuracy: SensorAccuracy?
        )
    }

    private companion object {
        /**
         * Constant defining average acceleration due to gravity at Earth's sea level.
         * This is roughly 9.81 m/s^2.
         */
        const val GRAVITY_EARTH = SensorManager.GRAVITY_EARTH.toDouble()

        /**
         * Default acceleration gate: 10 % of standard gravity, in m/s^2.
         */
        const val DEFAULT_ACCELERATION_GATE = 0.1 * GRAVITY_EARTH

        /**
         * Norms below this value (m/s^2) are considered degenerate (free fall).
         */
        const val MIN_NORM = 1e-3
    }
}