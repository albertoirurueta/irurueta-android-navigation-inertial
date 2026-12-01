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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit

/**
 * Estimates leveled absolute attitude using accelerometer and magnetometer sensors.
 * Roll and pitch Euler angles are leveled using accelerometer sensor.
 * Yaw angle is obtained from magnetometer once the leveling is estimated.
 *
 * @property processorListener listener to notify new leveled absolute attitudes.
 * @param accelerometerAveragingFilter averaging filter used to obtain the sensed gravity component
 * of specific force from accelerometer samples.
 */
class AccelerometerGeomagneticAttitudeProcessor(
    processorListener: OnProcessedListener<AccelerometerSensorMeasurement, AccelerometerAndMagnetometerSyncedSensorMeasurement>? = null,
    accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> =
        LowPassAveragingFilter()
) : BaseGeomagneticAttitudeProcessor<AccelerometerSensorMeasurement, AccelerometerAndMagnetometerSyncedSensorMeasurement>(
    processorListener
) {
    /**
     * Internal processor to estimate gravity from accelerometer sensor measurements.
     */
    override val gravityProcessor = AccelerometerGravityProcessor(accelerometerAveragingFilter)

    /**
     * Processes provided synced measurement to estimate fused leveled absolute attitude.
     *
     * @param syncedMeasurement synced measurement to be processed.
     * @return true if a new leveled absolute attitude is processed, false otherwise.
     */
    override fun process(
        syncedMeasurement: AccelerometerAndMagnetometerSyncedSensorMeasurement
    ): Boolean {
        val accelerometerMeasurement = syncedMeasurement.accelerometerMeasurement
        val magnetometerMeasurement = syncedMeasurement.magnetometerMeasurement
        return if (accelerometerMeasurement != null && magnetometerMeasurement != null) {
            process(accelerometerMeasurement, magnetometerMeasurement)
        } else {
            false
        }
    }
}