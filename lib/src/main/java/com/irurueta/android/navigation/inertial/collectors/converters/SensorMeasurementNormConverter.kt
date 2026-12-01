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

/**
 * Converts a [com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement] into its norm value.
 * Conversion takes into account any available sensor bias data.
 *
 * @param T a sensor measurement type.
 */
interface SensorMeasurementNormConverter<T: SensorMeasurement<T>> {

    /**
     * Converts provided sensor measurement into its norm value.
     *
     * @param input input measurement to be converted.
     * @return norm value.
     */
    fun convert(input: T): Double
}