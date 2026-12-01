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

package com.irurueta.android.navigation.inertial.processors.pose

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.NEDGravity
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.SpeedTriad
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import kotlin.math.sqrt

/**
 * Base class to estimate relative pose from an unknown location.
 * Device attitude is estimated by a [ComplementaryAttitudeProcessor] working in
 * [ComplementaryAttitudeProcessor.Mode.TILT_ONLY] mode (gravity/accelerometer and gyroscope, no
 * magnetometer), so that heading is arbitrary and only roll and pitch are observable.
 * Accelerometer and gyroscope are then taken into account to update device position.
 *
 * The gravity component of the specific force that is removed from the accelerometer measurement
 * is obtained by rotating the vertical axis of the estimated attitude to the body frame and
 * scaling it by the gravity norm (see [adjustGravityNorm]).
 *
 * The attitude filter (equations, parameters and limits) is documented in
 * [ComplementaryAttitudeProcessor]. Position is obtained by integrating the specific force rotated
 * to the navigation frame after compensating gravity (Groves, sections 5.2-5.4); an IMU alone
 * drifts quadratically with time, so the position is only meaningful for short intervals.
 *
 * @param initialSpeed initial device speed in body coordinates.
 * @param processorListener listener to notify new poses.
 */
abstract class BaseFusedRelativePoseProcessor(
    initialSpeed: SpeedTriad,
    processorListener: OnProcessedListener?
) : BaseRelativePoseProcessor(initialSpeed, processorListener) {

    /**
     * Attitude processor in charge of fusing accelerometer/gravity and gyroscope measurements to
     * estimate current device attitude.
     */
    protected val attitudeProcessor =
        ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)

    private val nedPosition = NEDPosition()

    private val nedGravity = NEDGravity()

    private var cachedExpectedGravityNorm = Double.NaN

    /**
     * X-coordinate of last estimated gravity component of specific force expressed in body axes
     * (NED convention) and in meters per squared second (m/s^2).
     */
    val gx: Double
        get() = gravity.valueX

    /**
     * Y-coordinate of last estimated gravity component of specific force expressed in body axes
     * (NED convention) and in meters per squared second (m/s^2).
     */
    val gy: Double
        get() = gravity.valueY

    /**
     * Z-coordinate of last estimated gravity component of specific force expressed in body axes
     * (NED convention) and in meters per squared second (m/s^2).
     */
    val gz: Double
        get() = gravity.valueZ

    /**
     * Updates provided triad to contain gravity component of specific force expressed in body axes
     * (NED convention) and in meters per squared second (m/s^2).
     *
     * @param result instance where gravity will be stored.
     */
    fun getGravity(result: AccelerationTriad) {
        gravity.copyTo(result)
    }

    /**
     * Numerical integration step used to integrate gyroscope measurements.
     */
    var stepType: ComplementaryAttitudeProcessor.StepType
        get() = attitudeProcessor.stepType
        set(value) {
            attitudeProcessor.stepType = value
        }

    /**
     * Time constant, expressed in seconds, of the gravity (tilt) correction of the attitude.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var tiltTimeConstant: Double
        get() = attitudeProcessor.tiltTimeConstant
        @Throws(IllegalArgumentException::class)
        set(value) {
            attitudeProcessor.tiltTimeConstant = value
        }

    /**
     * Maximum deviation, in m/s^2, between the norm of the measured specific force and the
     * expected gravity norm for the tilt correction to be applied.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var accelerationGate: Double
        get() = attitudeProcessor.accelerationGate
        @Throws(IllegalArgumentException::class)
        set(value) {
            attitudeProcessor.accelerationGate = value
        }

    /**
     * Gets or sets device location, used to obtain the expected gravity norm.
     */
    override var location: Location?
        get() = attitudeProcessor.location
        set(value) {
            attitudeProcessor.location = value
            cachedExpectedGravityNorm = Double.NaN
        }

    /**
     * Indicates whether gravity norm must be adjusted to either Earth standard norm, or norm at
     * provided location. If false, the norm of the last measured specific force is used instead.
     * If no location is provided, this should only be enabled when device is close to sea level.
     */
    override var adjustGravityNorm: Boolean = true

    /**
     * Resets internal parameters.
     */
    override fun reset() {
        super.reset()
        attitudeProcessor.reset()
    }

    /**
     * Processes measurements to estimate current attitude using accelerometer.
     *
     * @param syncedMeasurement accelerometer and gyroscope synced measurement.
     * @return true if new fused attitude is processed, false otherwise.
     */
    protected fun processAttitude(
        syncedMeasurement: AccelerometerAndGyroscopeSyncedSensorMeasurement
    ): Boolean {
        val measurement = syncedMeasurement.accelerometerMeasurement ?: return false
        val norm = sqrt(
            (measurement.ax * measurement.ax + measurement.ay * measurement.ay
                    + measurement.az * measurement.az).toDouble()
        )
        return if (attitudeProcessor.process(syncedMeasurement)) {
            updateAttitudeAndGravity(norm)
            true
        } else {
            false
        }
    }

    /**
     * Processes measurements to estimate current attitude using gravity.
     *
     * @param syncedMeasurement gravity and gyroscope synced measurement.
     * @return true if new fused attitude is processed, false otherwise.
     */
    protected fun processAttitude(
        syncedMeasurement: GravityAndGyroscopeSyncedSensorMeasurement
    ): Boolean {
        val measurement = syncedMeasurement.gravityMeasurement ?: return false
        val norm = sqrt(
            (measurement.gx * measurement.gx + measurement.gy * measurement.gy
                    + measurement.gz * measurement.gz).toDouble()
        )
        return if (attitudeProcessor.process(syncedMeasurement)) {
            updateAttitudeAndGravity(norm)
            true
        } else {
            false
        }
    }

    /**
     * Copies fused attitude and computes the gravity component of specific force in body axes,
     * which is minus the gravity norm times the down axis of the navigation frame expressed in the
     * body frame (third row of the body to navigation rotation matrix).
     *
     * @param measuredNorm norm of the last measured specific force.
     */
    private fun updateAttitudeAndGravity(measuredNorm: Double) {
        val q = attitudeProcessor.fusedAttitude
        q.copyTo(currentAttitude)

        val norm = if (adjustGravityNorm) expectedGravityNorm() else measuredNorm
        val a = q.a
        val b = q.b
        val c = q.c
        val d = q.d
        gravity.setValueCoordinates(
            -norm * 2.0 * (b * d - a * c),
            -norm * 2.0 * (c * d + a * b),
            -norm * (1.0 - 2.0 * (b * b + c * c))
        )
    }

    /**
     * Gets the gravity norm expected at the current location. When a location is set, gravity is
     * estimated at that location with [NEDGravityEstimator]. Otherwise the Earth standard gravity
     * is used. The result is cached until the location changes.
     *
     * @return expected gravity norm in meters per squared second (m/s^2).
     */
    private fun expectedGravityNorm(): Double {
        if (cachedExpectedGravityNorm.isNaN()) {
            val location = this.location
            cachedExpectedGravityNorm = if (location != null) {
                location.toNEDPosition(nedPosition)
                NEDGravityEstimator.estimateGravity(nedPosition, nedGravity)
                nedGravity.norm
            } else {
                ComplementaryAttitudeProcessor.GRAVITY_EARTH
            }
        }
        return cachedExpectedGravityNorm
    }
}
