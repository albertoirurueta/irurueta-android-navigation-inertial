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
 * Indicates the attitude type supported by a rotation sensor.
 * Both types are attitudes already fused by Android from the gyroscope and accelerometer; they
 * differ in whether the magnetometer is used to fix the heading.
 *
 * @property value numerical value representing attitude sensor type.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
enum class AttitudeSensorType(val value: Int) {
    /**
     * Absolute attitude.
     * This sensor requires a magnetometer and returns absolute device orientation respect to
     * Earth.
     */
    ABSOLUTE_ATTITUDE(Sensor.TYPE_ROTATION_VECTOR),

    /**
     * Relative attitude.
     * This sensor does not require a magnetometer and returns device orientation respect to
     * an arbitrary initial orientation that might drift over time.
     */
    RELATIVE_ATTITUDE(Sensor.TYPE_GAME_ROTATION_VECTOR);

    companion object {
        /**
         * Gets attitude sensor type based on provided numerical value.
         *
         * @param value numerical value representing attitude sensor type.
         * @return attitude sensor type as an enum or null if value has no match.
         */
        fun from(value: Int): AttitudeSensorType? {
            return entries.find { it.value == value }
        }
    }
}