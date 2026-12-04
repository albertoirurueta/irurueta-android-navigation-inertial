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

package com.irurueta.android.navigation.inertial

import android.content.Context
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.geometry.Quaternion

/**
 * [ExperimentEngine] that runs one [LocalPoseEstimator] per [ExperimentVariant] at the same time,
 * with the complementary attitude source so the sensor types and the calibration of each variant
 * are what differs:
 *
 * - [ExperimentVariant.ANDROID_CALIBRATED]: calibrated accelerometer, gyroscope and magnetometer,
 * - [ExperimentVariant.ANDROID_UNCALIBRATED]: uncalibrated types, Android bias subtracted,
 * - [ExperimentVariant.LIBRARY_CALIBRATION]: uncalibrated types and the library calibration.
 *
 * @property context Android context used to access the sensors.
 */
class AndroidExperimentEngine(private val context: Context) : ExperimentEngine {

    /**
     * Estimators that started successfully in the current run, one per running variant. Empty
     * when the engine is stopped. Not synchronized: [start] and [stop] must be called from the
     * same thread.
     */
    private val estimators = ArrayList<LocalPoseEstimator>()

    /**
     * Starts the estimators of the given variants.
     *
     * @param variants variants to run.
     * @param calibration calibration of the library variant.
     * @param listener receives the poses on the sensor threads.
     * @return variants that could not start, with the reason.
     */
    override fun start(
        variants: Set<ExperimentVariant>,
        calibration: CalibrationResult?,
        listener: ExperimentEngine.Listener
    ): Map<ExperimentVariant, String> {
        stop()
        val failed = HashMap<ExperimentVariant, String>()
        for (variant in variants) {
            val attitude = DoubleArray(4)
            val position = DoubleArray(3)
            val quaternion = Quaternion()
            val calibrated = variant == ExperimentVariant.ANDROID_CALIBRATED
            val estimator = LocalPoseEstimator(
                context,
                sensorDelay = SensorDelay.FASTEST,
                attitudeSource = AttitudeSource.COMPLEMENTARY,
                accelerometerSensorType = if (calibrated) {
                    AccelerometerSensorType.ACCELEROMETER
                } else {
                    AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
                },
                gyroscopeSensorType = if (calibrated) {
                    GyroscopeSensorType.GYROSCOPE
                } else {
                    GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
                },
                magnetometerSensorType = if (calibrated) {
                    MagnetometerSensorType.MAGNETOMETER
                } else {
                    MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
                },
                poseAvailableListener = { _, timestamp, pose ->
                    pose.rotation.toQuaternion(quaternion)
                    attitude[0] = quaternion.a
                    attitude[1] = quaternion.b
                    attitude[2] = quaternion.c
                    attitude[3] = quaternion.d
                    val translation = pose.translation
                    position[0] = translation[0]
                    position[1] = translation[1]
                    position[2] = translation[2]
                    listener.onSample(variant, timestamp, attitude, position)
                }
            )
            if (variant == ExperimentVariant.LIBRARY_CALIBRATION) {
                estimator.calibration = calibration
            }
            if (estimator.start(SystemClock.elapsedRealtimeNanos())) {
                estimators.add(estimator)
            } else {
                failed[variant] = SENSOR_UNAVAILABLE
            }
        }
        return failed
    }

    /**
     * Stops every running estimator.
     */
    override fun stop() {
        estimators.forEach { it.stop() }
        estimators.clear()
    }

    /**
     * Constants of the engine.
     */
    private companion object {
        /**
         * Reason reported for a variant whose estimator could not start because one of its
         * sensors is not available on the device.
         */
        const val SENSOR_UNAVAILABLE = "sensor unavailable"
    }
}
