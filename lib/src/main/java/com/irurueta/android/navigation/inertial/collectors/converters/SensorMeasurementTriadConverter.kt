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

package com.irurueta.android.navigation.inertial.collectors.converters

import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.navigation.inertial.calibration.Triad

/**
 * Converts a [com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement] into a [com.irurueta.navigation.inertial.calibration.Triad] of measurements.
 * Conversion keeps into account any available sensor bias data, and preserves coordinates system.
 * The triad is expressed in the unit of the measurement. Implementations are stateless objects;
 * the variant taking an output instance does not allocate.
 *
 * @param SM a sensor measurement type.
 * @param T a triad type.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
interface SensorMeasurementTriadConverter<SM : SensorMeasurement<SM>,
        T : Triad<*, *, T>> {

    /**
     * Converts provided sensor measurement into a triad and stores the result
     * in the provided output instance.
     *
     * @param input input measurement to be converted.
     * @param output instance where converted measurement will be stored.
     */
    fun convert(input: SM, output: T)

    /**
     * Converts provided sensor measurement into a triad and returns a new
     * instance containing the result.
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted measurement.
     */
    fun convert(input: SM): T
}