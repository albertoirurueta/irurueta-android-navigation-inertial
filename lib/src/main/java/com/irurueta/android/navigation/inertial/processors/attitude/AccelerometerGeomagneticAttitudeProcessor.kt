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
 * Estimates the absolute attitude of the device from the accelerometer and the magnetometer,
 * without gyroscope.
 *
 * Roll and pitch come from the gravity component of the specific force, obtained by low-pass
 * filtering the accelerometer (see [AccelerometerGravityProcessor]), and yaw from the
 * magnetometer, conditioned and tilt-compensated as described in
 * [BaseGeomagneticAttitudeProcessor]. The result is the body-to-navigation (NED) quaternion
 * `fusedAttitude`. Linear acceleration that the low-pass filter does not remove is read as tilt.
 *
 * @param processorListener listener notified, on the calling thread, of each new absolute
 * attitude, or `null` for none.
 * @param accelerometerAveragingFilter filter used to obtain the gravity component of the specific
 * force from the accelerometer samples. The default is a [LowPassAveragingFilter] with a time
 * constant of 0.1 s, which selects the exponential filter of [AccelerometerGravityProcessor]
 * with that time constant.
 * @see GeomagneticAttitudeProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc) of the documentation site.
 */
class AccelerometerGeomagneticAttitudeProcessor(
    processorListener: OnProcessedListener<AccelerometerSensorMeasurement, AccelerometerAndMagnetometerSyncedSensorMeasurement>? = null,
    accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> =
        LowPassAveragingFilter()
) : BaseGeomagneticAttitudeProcessor<AccelerometerSensorMeasurement, AccelerometerAndMagnetometerSyncedSensorMeasurement>(
    processorListener
) {
    /**
     * Internal processor that estimates gravity by low-pass filtering the accelerometer samples
     * with the filter provided at construction.
     */
    override val gravityProcessor = AccelerometerGravityProcessor(accelerometerAveragingFilter)

    /**
     * Processes a synced accelerometer and magnetometer measurement to estimate the absolute
     * attitude, updating `fusedAttitude` and notifying the listener.
     *
     * @param syncedMeasurement synced measurement with the accelerometer sample (m/s^2) and the
     * magnetometer sample (microtesla), in ENU (as collected) or NED coordinates.
     * @return `true` if a new attitude was estimated and notified; `false` if either sample is
     * missing, the gravity filter produced no estimate (its first sample, a timestamp that does
     * not advance, free fall) or no magnetometer sample has been accepted yet.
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