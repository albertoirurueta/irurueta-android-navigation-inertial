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

import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement

/**
 * Estimates the absolute attitude of the device from the Android gravity sensor and the
 * magnetometer, without gyroscope.
 *
 * Roll and pitch come from the direction of the gravity sensor measurement (which Android has
 * already filtered, see [GravityProcessor]) and yaw from the magnetometer, conditioned and
 * tilt-compensated as described in [BaseGeomagneticAttitudeProcessor]. The result is the
 * body-to-navigation (NED) quaternion `fusedAttitude`.
 *
 * @param processorListener listener notified, on the calling thread, of each new absolute
 * attitude, or `null` for none.
 * @see AccelerometerGeomagneticAttitudeProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc) of the documentation site.
 */
class GeomagneticAttitudeProcessor(
    processorListener: OnProcessedListener<GravitySensorMeasurement, GravityAndMagnetometerSyncedSensorMeasurement>? = null
) : BaseGeomagneticAttitudeProcessor<GravitySensorMeasurement, GravityAndMagnetometerSyncedSensorMeasurement>(
    processorListener
) {
    /**
     * Internal processor that converts gravity sensor measurements to NED and validates them.
     */
    override val gravityProcessor = GravityProcessor()

    /**
     * Processes a synced gravity and magnetometer measurement to estimate the absolute attitude,
     * updating `fusedAttitude` and notifying the listener.
     *
     * @param syncedMeasurement synced measurement with the gravity sample (m/s^2) and the
     * magnetometer sample (microtesla), in ENU (as collected) or NED coordinates.
     * @return `true` if a new attitude was estimated and notified; `false` if either sample is
     * missing, the gravity sample is degenerate or no magnetometer sample has been accepted yet.
     */
    override fun process(
        syncedMeasurement: GravityAndMagnetometerSyncedSensorMeasurement
    ): Boolean {
        val gravityMeasurement = syncedMeasurement.gravityMeasurement
        val magnetometerMeasurement = syncedMeasurement.magnetometerMeasurement
        return if (gravityMeasurement != null && magnetometerMeasurement != null) {
            process(gravityMeasurement, magnetometerMeasurement)
        } else {
            false
        }
    }
}