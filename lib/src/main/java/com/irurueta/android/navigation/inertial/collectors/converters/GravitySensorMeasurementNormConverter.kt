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

import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import kotlin.math.sqrt

/**
 * Converts [com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement] into its norm value.
 * The norm is `sqrt(gx² + gy² + gz²)`, in meters per squared second (m/s²); it does not depend
 * on the coordinate system. The gravity sensor has no bias fields, so nothing is compensated.
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
object GravitySensorMeasurementNormConverter :
    SensorMeasurementNormConverter<GravitySensorMeasurement> {

    /**
     * Converts provided sensor measurement into its norm value.
     *
     * @param input input measurement to be converted.
     * @return norm value.
     */
    override fun convert(input: GravitySensorMeasurement): Double {
        val gx = input.gx.toDouble()
        val gy = input.gy.toDouble()
        val gz = input.gz.toDouble()

        return sqrt(gx * gx + gy * gy + gz * gz)
    }
}