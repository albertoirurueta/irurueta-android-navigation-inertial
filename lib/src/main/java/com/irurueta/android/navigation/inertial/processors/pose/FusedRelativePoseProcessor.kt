/*
 * Copyright (C) 2023 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGravityAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.pose.zupt.ZuptProcessorBuilder
import com.irurueta.android.navigation.inertial.processors.pose.zupt.ZuptSettings
import com.irurueta.navigation.inertial.calibration.SpeedTriad

/**
 * Estimates relative pose from an unknown location.
 * This class estimates device attitude by fusing gravity and gyroscope measurements.
 * Accelerometer and gyroscope are then taken into account to update device position.
 *
 * @param initialSpeed initial device speed in body coordinates.
 * @param processorListener listener to notify new poses.
 * @property zuptSettings settings for ZUPT (Zero Velocity Update) evaluation.
 */
class FusedRelativePoseProcessor(
    initialSpeed: SpeedTriad = SpeedTriad(),
    processorListener: OnProcessedListener? = null,
    val zuptSettings: ZuptSettings = ZuptSettings()
) : BaseFusedRelativePoseProcessor(
    initialSpeed,
    processorListener
) {
    /**
     * Synced measurement reused to feed the attitude processor without allocating.
     */
    private val attitudeMeasurement = GravityAndGyroscopeSyncedSensorMeasurement()

    /**
     * Computes scores to determine whether ZUPT (Zero Velocity Update) must be performed to reset
     * velocity.
     */
    private val zuptProcessor =
        ZuptProcessorBuilder<AccelerometerGravityAndGyroscopeSyncedSensorMeasurement>(
            zuptSettings
        ).build()

    /**
     * Processes provided synced measurement to estimate current attitude and position.
     *
     * @param syncedMeasurement synced measurement to be processed.
     * @return true if new pose is estimated, false otherwise.
     */
    fun process(syncedMeasurement: AccelerometerGravityAndGyroscopeSyncedSensorMeasurement): Boolean {
        val accelerometerMeasurement = syncedMeasurement.accelerometerMeasurement
        val gravityMeasurement = syncedMeasurement.gravityMeasurement
        val gyroscopeMeasurement = syncedMeasurement.gyroscopeMeasurement
        val timestamp = syncedMeasurement.timestamp
        return if (accelerometerMeasurement != null && gravityMeasurement != null
            && gyroscopeMeasurement != null
        ) {
            process(
                accelerometerMeasurement,
                gravityMeasurement,
                gyroscopeMeasurement,
                timestamp,
                zuptProcessor.process(syncedMeasurement)
            )
        } else {
            false
        }
    }

    /**
     * Processes provided measurements to estimate current attitude and position.
     *
     * @param accelerometerMeasurement accelerometer measurement.
     * @param gravityMeasurement gravity measurement.
     * @param gyroscopeMeasurement gyroscope measurement.
     * @param timestamp timestamp when all measurements are assumed to occur.
     * @param zuptScore Value between 0.0 and 1.0 that indicates the likeliness to apply a Zero
     * Velocity Update, where 0.0 indicates no likeliness and 1.0 indicates full likeliness of a
     * ZUPT. Likeliness, is used to weight velocity updates where a score of 1.0 resets velocity to
     * zero and a score of 0.0 keeps expected velocity update.
     * @return true if new pose is estimated, false otherwise.
     */
    private fun process(
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gravityMeasurement: GravitySensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement,
        timestamp: Long,
        zuptScore: Double
    ): Boolean {
        attitudeMeasurement.gravityMeasurement = gravityMeasurement
        attitudeMeasurement.gyroscopeMeasurement = gyroscopeMeasurement
        attitudeMeasurement.timestamp = timestamp
        return if (processAttitude(attitudeMeasurement)) {
            processPose(accelerometerMeasurement, timestamp, zuptScore)
        } else {
            false
        }
    }

    /**
     * Synced measurement reused to feed the attitude processor without allocating.
     */
    private val accelerometerAttitudeMeasurement = AccelerometerAndGyroscopeSyncedSensorMeasurement()

    /**
     * Computes scores to determine whether ZUPT (Zero Velocity Update) must be performed to reset
     * velocity.
     */
    private val accelerometerZuptProcessor =
        ZuptProcessorBuilder<AccelerometerAndGyroscopeSyncedSensorMeasurement>(zuptSettings).build()

    /**
     * Processes provided synced measurement to estimate current attitude and position.
     *
     * @param syncedMeasurement synced measurement to be processed.
     * @return true if new pose is estimated, false otherwise.
     */
    fun process(syncedMeasurement: AccelerometerAndGyroscopeSyncedSensorMeasurement): Boolean {
        val accelerometerMeasurement = syncedMeasurement.accelerometerMeasurement
        val gyroscopeMeasurement = syncedMeasurement.gyroscopeMeasurement
        val timestamp = syncedMeasurement.timestamp
        return if (accelerometerMeasurement != null && gyroscopeMeasurement != null
        ) {
            process(
                accelerometerMeasurement,
                gyroscopeMeasurement,
                timestamp,
                accelerometerZuptProcessor.process(syncedMeasurement)
            )
        } else {
            false
        }
    }

    /**
     * Processes provided measurements to estimate current attitude and position.
     *
     * @param accelerometerMeasurement accelerometer measurement.
     * @param gyroscopeMeasurement gyroscope measurement.
     * @param timestamp timestamp when all measurements are assumed to occur.
     * @param zuptScore Value between 0.0 and 1.0 that indicates the likeliness to apply a Zero
     * Velocity Update, where 0.0 indicates no likeliness and 1.0 indicates full likeliness of a
     * ZUPT. Likeliness, is used to weight velocity updates where a score of 1.0 resets velocity to
     * zero and a score of 0.0 keeps expected velocity update.
     * @return true if new pose is estimated, false otherwise.
     */
    private fun process(
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement,
        timestamp: Long,
        zuptScore: Double
    ): Boolean {
        accelerometerAttitudeMeasurement.accelerometerMeasurement = accelerometerMeasurement
        accelerometerAttitudeMeasurement.gyroscopeMeasurement = gyroscopeMeasurement
        accelerometerAttitudeMeasurement.timestamp = timestamp
        return if (processAttitude(accelerometerAttitudeMeasurement)) {
            processPose(accelerometerMeasurement, timestamp, zuptScore)
        } else {
            false
        }
    }
}