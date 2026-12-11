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

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import kotlin.math.sqrt

/**
 * Obtains the gravity component of the specific force from the measurements of the Android
 * gravity sensor (`Sensor.TYPE_GRAVITY`).
 *
 * The Android gravity sensor is already a fused and filtered estimate, so this processor does no
 * filtering: it converts each measurement from the Android convention (ENU) to the body frame with
 * NED axes and then applies the validation, reliability flag and norm adjustment of
 * [BaseGravityProcessor]. The sensor reports the vector with the same sign as the accelerometer
 * (`-g` on the NED down axis when the device lies flat), so no sign change is needed.
 *
 * @param location current device location, used to compute the expected gravity norm, or `null`
 * to use standard gravity.
 * @param adjustGravityNorm whether the estimated vector is rescaled to the expected gravity norm
 * (that of [location], or standard gravity when there is none), keeping its direction. Without a
 * location this should only be enabled when the device is close to sea level.
 * @param processorListener listener notified, on the calling thread, of each new gravity
 * estimate, or `null` for none.
 * @see AccelerometerGravityProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Validation, reliability
 * and norm") of the documentation site.
 */
class GravityProcessor(
    location: Location? = null,
    adjustGravityNorm: Boolean = true,
    processorListener: OnProcessedListener<GravitySensorMeasurement>? = null
) : BaseGravityProcessor<GravitySensorMeasurement>(
    location,
    adjustGravityNorm,
    processorListener
) {
    /**
     * Gravity measurement being reused and containing measurements converted into NED coordinates
     * system.
     */
    private val nedMeasurement = GravitySensorMeasurement()

    /**
     * Processes a gravity sensor measurement: converts it to NED if needed, validates it, updates
     * `gx`, `gy`, `gz`, `isReliable`, `timestamp` and `accuracy`, and notifies the listener.
     *
     * @param measurement gravity measurement in meters per squared second (m/s^2), in ENU (as
     * collected) or NED coordinates. It is not modified.
     * @param timestamp time of the sample in nanoseconds. Defaults to the timestamp of the
     * measurement; a synced collector may provide the common timestamp instead.
     * @return `true` if gravity was updated and the listener notified; `false` if the norm of the
     * sample is not a number or below 1e-3 m/s^2, in which case the previous gravity is kept.
     */
    override fun process(
        measurement: GravitySensorMeasurement,
        timestamp: Long
    ): Boolean {
        measurement.toNed(nedMeasurement)
        nedMeasurement.toTriad(triad)
        val norm = sqrt(
            triad.valueX * triad.valueX + triad.valueY * triad.valueY + triad.valueZ * triad.valueZ
        )
        return finishProcessingAndNotify(measurement, timestamp, norm)
    }
}