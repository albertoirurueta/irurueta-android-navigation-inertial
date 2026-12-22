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
 * all of them with the attitude source of the selected [ExperimentAttitudeFilter], so the sensor
 * types and the calibration of each variant are what differs:
 *
 * - [ExperimentVariant.ANDROID_CALIBRATED]: calibrated accelerometer, gyroscope and magnetometer,
 * - [ExperimentVariant.ANDROID_UNCALIBRATED]: uncalibrated types, Android bias subtracted,
 * - [ExperimentVariant.LIBRARY_CALIBRATION]: uncalibrated types and the library calibration,
 * - [ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE]: the same calibration without its noise
 *   profile, so the filters keep their default noise.
 *
 * @property createEstimator creates the estimator of one variant; replaced in tests.
 */
class AndroidExperimentEngine internal constructor(
    private val createEstimator: (
        attitudeSource: AttitudeSource,
        calibratedSensors: Boolean,
        listener: LocalPoseEstimator.OnPoseAvailableListener
    ) -> LocalPoseEstimator
) : ExperimentEngine {

    /**
     * Estimators that started successfully in the current run, one per running variant. Empty
     * when the engine is stopped. Not synchronized: [start] and [stop] must be called from the
     * same thread.
     */
    private val estimators = ArrayList<LocalPoseEstimator>()

    /**
     * Creates an engine that uses the sensors of the device.
     *
     * @param context Android context used to access the sensors.
     */
    constructor(context: Context) : this({ attitudeSource, calibratedSensors, listener ->
        createLocalPoseEstimator(context, attitudeSource, calibratedSensors, listener)
    })

    /**
     * Starts the estimators of the given variants.
     *
     * @param variants variants to run.
     * @param calibration calibration of the library variants.
     * @param attitudeFilter attitude filter of every variant.
     * @param listener receives the poses on the sensor threads.
     * @return variants that could not start, with the reason.
     */
    override fun start(
        variants: Set<ExperimentVariant>,
        calibration: CalibrationResult?,
        attitudeFilter: ExperimentAttitudeFilter,
        listener: ExperimentEngine.Listener
    ): Map<ExperimentVariant, String> {
        stop()
        val attitudeSource = when (attitudeFilter) {
            ExperimentAttitudeFilter.COMPLEMENTARY -> AttitudeSource.COMPLEMENTARY
            ExperimentAttitudeFilter.KALMAN -> AttitudeSource.KALMAN
        }
        val failed = HashMap<ExperimentVariant, String>()
        for (variant in variants) {
            val attitude = DoubleArray(4)
            val position = DoubleArray(3)
            val quaternion = Quaternion()
            val estimator = createEstimator(
                attitudeSource, variant == ExperimentVariant.ANDROID_CALIBRATED
            ) { _, timestamp, pose ->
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
            when (variant) {
                ExperimentVariant.LIBRARY_CALIBRATION -> estimator.calibration = calibration
                ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE ->
                    estimator.calibration = calibration?.copy(noise = null)

                ExperimentVariant.ANDROID_CALIBRATED,
                ExperimentVariant.ANDROID_UNCALIBRATED -> Unit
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
     * Constants and estimator creation of the engine.
     */
    internal companion object {
        /**
         * Reason reported for a variant whose estimator could not start because one of its
         * sensors is not available on the device.
         */
        private const val SENSOR_UNAVAILABLE = "sensor unavailable"

        /**
         * Creates the estimator of one variant.
         *
         * @param context Android context used to access the sensors.
         * @param attitudeSource attitude source of the estimator.
         * @param calibratedSensors true to use the calibrated Android sensor types, false to use
         * the uncalibrated ones.
         * @param listener receives the poses.
         * @return the estimator, not started.
         */
        fun createLocalPoseEstimator(
            context: Context,
            attitudeSource: AttitudeSource,
            calibratedSensors: Boolean,
            listener: LocalPoseEstimator.OnPoseAvailableListener
        ) = LocalPoseEstimator(
            context,
            sensorDelay = SensorDelay.FASTEST,
            attitudeSource = attitudeSource,
            accelerometerSensorType = if (calibratedSensors) {
                AccelerometerSensorType.ACCELEROMETER
            } else {
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            },
            gyroscopeSensorType = if (calibratedSensors) {
                GyroscopeSensorType.GYROSCOPE
            } else {
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            },
            magnetometerSensorType = if (calibratedSensors) {
                MagnetometerSensorType.MAGNETOMETER
            } else {
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            },
            poseAvailableListener = listener
        )
    }
}
