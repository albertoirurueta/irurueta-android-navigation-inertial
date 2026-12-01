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
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import java.util.Date

/**
 * Base class to estimate absolute pose expressed in ECEF coordinates.
 * This class estimates device attitude by fusing gravity/accelerometer, gyroscope and magnetometer
 * measurements with a [ComplementaryAttitudeProcessor] working in
 * [ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING] mode.
 * Accelerometer and gyroscope are then taken into account to update device position.
 *
 * The attitude filter (equations, parameters and limits) is documented in
 * [ComplementaryAttitudeProcessor]. Position is obtained by integrating the specific force rotated
 * to the navigation frame after compensating gravity (Groves, sections 5.2-5.4); an IMU alone
 * drifts quadratically with time, so the position is only meaningful for short intervals.
 *
 * @param initialLocation initial device location.
 * @param initialVelocity initial velocity of device expressed in NED coordinates.
 * @param estimatePoseTransformation true to estimate 3D metric pose transformation.
 * @param processorListener listener to notify new poses.
 */
abstract class BaseFusedECEFAbsolutePoseProcessor(
    initialLocation: Location,
    initialVelocity: NEDVelocity,
    estimatePoseTransformation: Boolean,
    processorListener: OnProcessedListener?
) : BaseECEFAbsolutePoseProcessor(
    initialLocation,
    initialVelocity,
    estimatePoseTransformation,
    processorListener
) {
    /**
     * Attitude processor in charge of fusing accelerometer/gravity + gyroscope and magnetometer
     * measurements to estimate current device attitude.
     */
    protected val attitudeProcessor =
        ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING)

    /**
     * Timestamp being used when World Magnetic Model is evaluated to obtain current magnetic
     * declination. This is only taken into account if [useWorldMagneticModel] is true.
     * If not defined, current date is assumed.
     */
    var currentDate: Date?
        get() = attitudeProcessor.currentDate
        set(value) {
            attitudeProcessor.currentDate = value
        }

    /**
     * World magnetic model used to adjust attitude yaw angle by current magnetic declination.
     * If null, the default model is used if [useWorldMagneticModel] is true. If
     * [useWorldMagneticModel] is false, this is ignored.
     */
    var worldMagneticModel: WorldMagneticModel?
        get() = attitudeProcessor.worldMagneticModel
        set(value) {
            attitudeProcessor.worldMagneticModel = value
        }

    /**
     * Indicates whether world magnetic model is taken into account to adjust attitude yaw angle by
     * current magnetic declination based on current World Magnetic Model, location and timestamp.
     */
    var useWorldMagneticModel: Boolean
        get() = attitudeProcessor.useWorldMagneticModel
        set(value) {
            attitudeProcessor.useWorldMagneticModel = value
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
     * Time constant, expressed in seconds, of the magnetic heading correction of the attitude.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var headingTimeConstant: Double
        get() = attitudeProcessor.headingTimeConstant
        @Throws(IllegalArgumentException::class)
        set(value) {
            attitudeProcessor.headingTimeConstant = value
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
     * Relative tolerance of the magnetometer norm for the heading correction to be applied.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var magnetometerNormTolerance: Double
        get() = attitudeProcessor.magnetometerNormTolerance
        @Throws(IllegalArgumentException::class)
        set(value) {
            attitudeProcessor.magnetometerNormTolerance = value
        }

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
     * @param syncedMeasurement accelerometer, gyroscope and magnetometer synced measurement.
     * @return true if new fused absolute attitude is processed, false otherwise.
     */
    protected fun processAttitude(
        syncedMeasurement: AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
    ): Boolean {
        return if (attitudeProcessor.process(syncedMeasurement)) {
            attitudeProcessor.fusedAttitude.copyTo(currentAttitude)
            true
        } else {
            false
        }
    }

    /**
     * Processes measurements to estimate current attitude using gravity.
     *
     * @param syncedMeasurement gravity, gyroscope and magnetometer synced measurement.
     * @return true if new fused absolute attitude is processed, false otherwise.
     */
    protected fun processAttitude(
        syncedMeasurement: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
    ): Boolean {
        return if (attitudeProcessor.process(syncedMeasurement)) {
            attitudeProcessor.fusedAttitude.copyTo(currentAttitude)
            true
        } else {
            false
        }
    }

    /**
     * Processes pose by taking into account estimated current attitude, accelerometer and
     * gyroscope measurements to estimate new position and velocity from previous ones.
     *
     * @param accelerometerMeasurement accelerometer measurement.
     * @param gyroscopeMeasurement gyroscope measurement.
     * @param timestamp timestamp when all measurements are assumed to occur.
     * @param zuptScore Value between 0.0 and 1.0 that indicates the likeliness to apply a Zero
     * Velocity Update, where 0.0 indicates no likeliness and 1.0 indicates full likeliness of a
     * ZUPT. Likeliness, is used to weight velocity updates where a score of 1.0 resets velocity to
     * zero and a score of 0.0 keeps expected velocity update.
     * @return true if new pose is processed, false otherwise.
     */
    override fun processPose(
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement,
        timestamp: Long,
        zuptScore: Double
    ): Boolean {
        val result = super.processPose(
            accelerometerMeasurement,
            gyroscopeMeasurement,
            timestamp,
            zuptScore
        )
        val latitude = Math.toDegrees(currentNedFrame.latitude)
        val longitude = Math.toDegrees(currentNedFrame.longitude)
        val height = currentNedFrame.height
        val location = attitudeProcessor.location
        if (location != null) {
            location.latitude = latitude
            location.longitude = longitude
            location.altitude = height
            attitudeProcessor.location = location
        }
        return result
    }
}