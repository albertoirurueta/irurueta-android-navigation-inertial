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
 * Base class of the processors that estimate the gravity component of the specific force from
 * accelerometer or gravity sensor measurements.
 *
 * A subclass converts each measurement to the body frame with NED axes (x forward, y right,
 * z down), filters it if needed and leaves the result in [triad]; then
 * [finishProcessingAndNotify] validates it, sets [isReliable], optionally rescales it to
 * [expectedGravityNorm] ([adjustGravityNorm]) and publishes it in [gx], [gy], [gz], [timestamp]
 * and [accuracy]. The result feeds a [BaseLevelingProcessor] or an attitude fusion filter.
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
 * filtered) measurement. Gravity sensors report the gravity vector directly, with the same sign.
 *
 * Instances are not thread-safe.
 *
 * @param T type of sensor measurement being processed.
 * @property adjustGravityNorm whether the estimated vector is rescaled to [expectedGravityNorm],
 * keeping its direction. The rescaling does not change the leveling, only the published norm.
 * Without a location the expected norm is standard gravity, so this should only be enabled when
 * the device is close to sea level.
 * @property processorListener listener notified, on the calling thread, of each new gravity
 * estimate, or `null` for none.
 * @param location current device location, used to compute [expectedGravityNorm], or `null` to
 * use standard gravity.
 * @see GravityProcessor
 * @see AccelerometerGravityProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Validation, reliability
 * and norm") of the documentation site.
 */
abstract class BaseGravityProcessor<T : SensorMeasurement<T>>(
    location: Location?,
    var adjustGravityNorm: Boolean,
    var processorListener: OnProcessedListener<T>?
) {

    /**
     * Current device location (latitude, longitude and height are used), or `null` when it is
     * unknown, in which case [expectedGravityNorm] is standard gravity. Setting a new value
     * invalidates the cached [expectedGravityNorm]. If the same instance is modified in place, it
     * must be set again to refresh the cache.
     */
    var location: Location? = location
        set(value) {
            field = value
            cachedExpectedGravityNorm = Double.NaN
        }

    /**
     * Maximum allowed difference, expressed in meters per squared second (m/s^2), between the norm
     * of a sample and the expected gravity norm for the sample to be considered reliable.
     * A larger gate accepts more linear acceleration as reliable; zero marks every sample whose
     * norm is not exactly the expected one as unreliable. The gate only sets [isReliable]: an
     * unreliable sample is still processed and notified. Default value is 10 % of standard
     * gravity (about 0.98 m/s^2).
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
     * the norm of the unfiltered sample is within [accelerationGate] of [expectedGravityNorm].
     * It is `true` until the first sample is processed and after [reset].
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
     * Working triad, in the body frame with NED axes and in m/s^2, where a subclass leaves the
     * converted (and filtered) sample before calling [finishProcessingAndNotify]. A subclass that
     * filters may also keep its filter state here between samples.
     */
    protected val triad = AccelerationTriad()

    /**
     * X-coordinate of the last estimated gravity component of the specific force, in the body
     * frame with NED axes and in meters per squared second (m/s^2). It is the reaction to
     * gravity, so the vector is `(0, 0, -g)` when the device lies flat. Zero until the first
     * sample is processed and after [reset].
     */
    var gx: Double = 0.0
        private set

    /**
     * Y-coordinate of the last estimated gravity component of the specific force, in the body
     * frame with NED axes and in meters per squared second (m/s^2). It is the reaction to
     * gravity, so the vector is `(0, 0, -g)` when the device lies flat. Zero until the first
     * sample is processed and after [reset].
     */
    var gy: Double = 0.0
        private set

    /**
     * Z-coordinate of the last estimated gravity component of the specific force, in the body
     * frame with NED axes and in meters per squared second (m/s^2). It is the reaction to
     * gravity, so the vector is `(0, 0, -g)` when the device lies flat. Zero until the first
     * sample is processed and after [reset].
     */
    var gz: Double = 0.0
        private set

    /**
     * Last estimated gravity component of the specific force ([gx], [gy], [gz]) as a triad, in
     * the body frame with NED axes and in meters per squared second (m/s^2). A new instance is
     * allocated on every read; use [getGravity] on per-sample paths.
     */
    val gravity: AccelerationTriad
        get() = AccelerationTriad(gx, gy, gz)

    /**
     * Norm of the last estimated gravity vector ([gx], [gy], [gz]), in meters per squared second
     * (m/s^2). It equals [expectedGravityNorm] when [adjustGravityNorm] is `true`, and it is zero
     * until the first sample is processed.
     */
    val gravityNorm: Double
        get() = sqrt(gx * gx + gy * gy + gz * gz)

    /**
     * Converts [location] to a curvilinear position (latitude and longitude in radians, height in
     * meters) as used by the navigation classes of irurueta-navigation.
     *
     * @param result instance where the converted position is stored. It is not modified when
     * there is no location.
     * @return `true` if a location is available and [result] was updated, `false` otherwise.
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
     * Copies the last estimated gravity component of the specific force ([gx], [gy], [gz]) into
     * the provided triad, in the body frame with NED axes, without allocating.
     *
     * @param result instance where the gravity is stored. Its unit is set to meters per squared
     * second (m/s^2).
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
     * Time in nanoseconds of the last sample that updated the gravity estimate: the timestamp
     * provided to [process], which by default is the one of the measurement (monotonic, same time
     * base as [android.os.SystemClock.elapsedRealtimeNanos]). Zero until the first sample is
     * processed and after [reset].
     */
    var timestamp: Long = 0L
        private set

    /**
     * Accuracy reported by Android for the last measurement that updated the gravity estimate,
     * or `null` when it is unknown or no sample has been processed.
     */
    var accuracy: SensorAccuracy? = null
        private set

    /**
     * Expected norm of gravity, in meters per squared second (m/s^2).
     *
     * With a [location] it is the norm of the gravity given by the upstream `NEDGravityEstimator`
     * of irurueta-navigation-inertial at the latitude and height of the location (the Somigliana
     * model, Groves eq. 2.134, corrected for height). Without a location it is standard gravity
     * (`SensorManager.GRAVITY_EARTH`, 9.80665 m/s^2).
     *
     * It is the reference of the reliability gate ([accelerationGate]) and the norm the estimate
     * is rescaled to when [adjustGravityNorm] is `true`. It is computed once per location and
     * cached.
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
     * Processes a gravity or accelerometer measurement collected by a collector or a syncer:
     * converts it to NED if needed, validates it, updates [gx], [gy], [gz], [isReliable],
     * [timestamp] and [accuracy], and notifies [processorListener].
     *
     * @param measurement measurement in meters per squared second (m/s^2), in ENU (as collected)
     * or NED coordinates. It is not modified.
     * @param timestamp time of the sample in nanoseconds. Defaults to the timestamp of the
     * measurement; a synced collector may provide the common timestamp instead.
     * @return `true` if gravity was updated and the listener notified; `false` if the sample was
     * discarded (not finite or degenerate norm) or only initialised a filter, in which case the
     * previous gravity is kept and the listener is not called.
     */
    abstract fun process(measurement: T, timestamp: Long = measurement.timestamp): Boolean

    /**
     * Resets this processor to its initial values: zero gravity, zero timestamp, unknown accuracy
     * and [isReliable] `true`. The location, the settings and the listener are kept.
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
     * Rescales ([gx], [gy], [gz]) to [expectedGravityNorm], keeping the direction. It does nothing
     * when [adjustGravityNorm] is `false` or the norm is below 1e-3 m/s^2 (degenerate).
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
     * Publishes the vector a subclass left in [triad]: discards it when its norm is degenerate,
     * otherwise stores it in [gx], [gy], [gz], sets [isReliable] from [sampleNorm], rescales it
     * when [adjustGravityNorm] is `true`, stores [timestamp] and the accuracy of [measurement] and
     * notifies [processorListener].
     *
     * @param measurement measurement being processed; only its accuracy is read.
     * @param timestamp time of the sample in nanoseconds.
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
     * Listener notified each time a new gravity estimate is available.
     *
     * @param T type of sensor measurement processed by the notifying processor.
     */
    fun interface OnProcessedListener<T : SensorMeasurement<T>> {

        /**
         * Called, on the thread that called [process], when a new gravity estimate is available.
         * Discarded samples are not notified.
         *
         * @param processor processor that raised this event.
         * @param gx x-coordinate of the gravity component of the specific force, in the body
         * frame with NED axes and in meters per squared second (m/s^2).
         * @param gy y-coordinate of the gravity component of the specific force, in the body
         * frame with NED axes and in meters per squared second (m/s^2).
         * @param gz z-coordinate of the gravity component of the specific force, in the body
         * frame with NED axes and in meters per squared second (m/s^2).
         * @param timestamp time of the sample in nanoseconds, monotonically increasing and using
         * the same time base as [android.os.SystemClock.elapsedRealtimeNanos].
         * @param accuracy accuracy reported by Android for the gravity or accelerometer sensor,
         * or `null` when it is unknown.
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