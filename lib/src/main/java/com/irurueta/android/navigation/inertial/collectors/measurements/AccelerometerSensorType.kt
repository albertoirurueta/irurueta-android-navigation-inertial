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
 * Indicates the accelerometer types supported by this accelerometer sensor.
 *
 * The calibrated type has the bias estimated by Android already removed. The uncalibrated type
 * reports the raw specific force together with that estimated bias (uncalibrated = calibrated +
 * bias), which lets the library choose whether to compensate it or to apply its own calibration.
 *
 * @property value numerical value representing accelerometer sensor type.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
enum class AccelerometerSensorType(val value: Int) {
    /**
     * Accelerometer sensor.
     * Returns acceleration including gravity.
     */
    ACCELEROMETER(Sensor.TYPE_ACCELEROMETER),

    /**
     * Uncalibrated accelerometer sensor.
     * Returns acceleration including gravity but without bias correction.
     * This accelerometer is only available for SDK 26 or later.
     */
    ACCELEROMETER_UNCALIBRATED(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED);

    companion object {
        /**
         * Gets accelerometer sensor type based on provided numerical value.
         *
         * @param value numerical value representing accelerometer sensor type.
         * @return accelerometer sensor type as an enum or null if value has no match.
         */
        fun from(value: Int): AccelerometerSensorType? {
            return entries.find { it.value == value }
        }
    }
}