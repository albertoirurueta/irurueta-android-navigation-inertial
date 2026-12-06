/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.collectors.measurements

import android.hardware.Sensor

/**
 * Indicates the magnetometer types supported by this magnetometer sensor.
 *
 * The calibrated type has the hard iron offset estimated by Android already removed. The
 * uncalibrated type reports the raw magnetic field together with that estimated offset
 * (uncalibrated = calibrated + hard iron), which lets the library choose whether to compensate
 * it or to apply its own calibration.
 *
 * @property value numerical value representing magnetometer sensor type.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
enum class MagnetometerSensorType(val value: Int) {
    /**
     * Magnetometer.
     * Returns magnetic field measurements.
     */
    MAGNETOMETER(Sensor.TYPE_MAGNETIC_FIELD),

    /**
     * Uncalibrated magnetometer.
     * Returns magnetic field measurements without hard-iron bias correction.
     */
    MAGNETOMETER_UNCALIBRATED(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED);

    companion object {
        /**
         * Gets magnetometer sensor type based on provided numerical value.
         *
         * @param value numerical value representing magnetometer sensor type.
         * @return corresponding sensor type as an enum or null if value has no match.
         */
        fun from(value: Int): MagnetometerSensorType? {
            return entries.find { it.value == value }
        }
    }
}