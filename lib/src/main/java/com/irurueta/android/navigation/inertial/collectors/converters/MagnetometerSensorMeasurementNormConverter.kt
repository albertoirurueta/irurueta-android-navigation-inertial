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

package com.irurueta.android.navigation.inertial.collectors.converters

import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import kotlin.math.sqrt

/**
 * Converts a [com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement] into its norm value.
 * Any available sensor bias (hard iron) is subtracted from the measured field, since Android
 * defines uncalibrated = calibrated + bias.
 * The norm is expressed in micro-Teslas (µT) and does not depend on the
 * coordinate system of the measurement.
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
object MagnetometerSensorMeasurementNormConverter :
    SensorMeasurementNormConverter<MagnetometerSensorMeasurement> {

    /**
     * Converts provided sensor measurement into its norm value.
     *
     * @param input input measurement to be converted.
     * @return norm value.
     */
    override fun convert(input: MagnetometerSensorMeasurement): Double {
        val bx = input.bx.toDouble()
        val by = input.by.toDouble()
        val bz = input.bz.toDouble()
        val hardIronX = input.hardIronX?.toDouble()
        val hardIronY = input.hardIronY?.toDouble()
        val hardIronZ = input.hardIronZ?.toDouble()

        val x = if (hardIronX != null) bx - hardIronX else bx
        val y = if (hardIronY != null) by - hardIronY else by
        val z = if (hardIronZ != null) bz - hardIronZ else bz

        return sqrt(x * x + y * y + z * z)
    }
}