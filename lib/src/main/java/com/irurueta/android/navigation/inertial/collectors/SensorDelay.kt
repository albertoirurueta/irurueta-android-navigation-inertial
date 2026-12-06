/*
 * Copyright (C) 2021 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.collectors

import android.hardware.SensorManager

/**
 * Defines the delay of a sensor between samples, which selects its sampling rate.
 *
 * The values map to the `SensorManager.SENSOR_DELAY_*` constants. Android treats the delay as a
 * hint: the actual rate depends on the device and can be faster or slower than requested, so
 * algorithms must derive their time step from the timestamps of the measurements and never
 * assume a rate.
 *
 * @property value numerical value representing sensor delay.
 * @see "Sensor collectors" page (sensor-collectors.adoc) of the documentation site.
 */
enum class SensorDelay(val value: Int) {

    /**
     * Gets sensor data as fast as possible (up to about 500 Hz, depending on the device).
     * Rates above 200 Hz require the `HIGH_SAMPLING_RATE_SENSORS` permission on SDK 31 or later.
     */
    FASTEST(SensorManager.SENSOR_DELAY_FASTEST),

    /**
     * Gets sensor data at a rate suitable for games (a requested delay of 20 ms, about 50 Hz).
     */
    GAME(SensorManager.SENSOR_DELAY_GAME),

    /**
     * Gets sensor data at a rate suitable for the user interface (a requested delay of about
     * 67 ms, about 15 Hz).
     */
    UI(SensorManager.SENSOR_DELAY_UI),

    /**
     * Gets sensor data at default rate suitable for screen orientation changes (a requested
     * delay of 200 ms, about 5 Hz).
     */
    NORMAL(SensorManager.SENSOR_DELAY_NORMAL);

    companion object {
        /**
         * Gets sensor delay based on provided numerical value.
         *
         * @param value numerical value representing sensor delay.
         * @return sensor delay as an enum or null if value has no match.
         */
        fun from(value: Int): SensorDelay? {
            return entries.find { it.value == value }
        }
    }
}