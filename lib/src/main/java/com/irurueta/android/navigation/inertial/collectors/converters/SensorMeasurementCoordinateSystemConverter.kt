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
 * Converts sensor measurements between NED (North-East-Down) and ENU (East-North-Up)
 * coordinates systems.
 * Both directions are the same operation (swap x and y, negate z) applied to the values and to
 * any bias fields, plus setting the coordinate system of the result. The `...OrThrow` variants
 * require the input to be in the opposite system; the plain variants copy an input that is
 * already in the requested system. Implementations are stateless objects.
 *
 * @param T type of sensor measurement being converted.
 * @see com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement for more information about sensor measurements.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
interface SensorMeasurementCoordinateSystemConverter<T: SensorMeasurement<T>> {

    /**
     * Converts provided sensor measurement to NED coordinates system and stores the result
     * in the provided output instance.
     *
     * @param input input measurement to be converted.
     * @param output instance where converted measurement will be stored.
     * @throws IllegalArgumentException if input measurements is not expressed in ENU coordinates
     * system.
     */
    @Throws(IllegalArgumentException::class)
    fun toNedOrThrow(input: T, output: T)

    /**
     * Converts provided sensor measurement to NED coordinates system and returns a new
     * instance containing the result.
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted measurement.
     * @throws IllegalArgumentException if input measurements is not expressed in ENU coordinates
     * system.
     */
    @Throws(IllegalArgumentException::class)
    fun toNedOrThrow(input: T) : T

    /**
     * Converts provided sensor measurement to ENU coordinates system and stores the result
     * in the provided output instance.
     *
     * @param input input measurement to be converted.
     * @param output instance where converted measurement will be stored.
     * @throws IllegalArgumentException if input measurements is not expressed in NED coordinates
     * system.
     */
    @Throws(IllegalArgumentException::class)
    fun toEnuOrThrow(input: T, output: T)

    /**
     * Converts provided sensor measurement to ENU coordinates system and returns a new
     * instance containing the result.
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted measurement.
     * @throws IllegalArgumentException if input measurements is not expressed in NED coordinates
     * system.
     */
    @Throws(IllegalArgumentException::class)
    fun toEnuOrThrow(input: T): T

    /**
     * Converts provided sensor measurement to NED coordinates system and stores the result
     * in the provided output instance.
     * If the measurement is already expressed in NED coordinates system, input measurement
     * is copied into output instance.
     *
     * @param input input measurement to be converted.
     * @param output instance where converted measurement will be stored.
     */
    fun toNed(input: T, output: T)

    /**
     * Converts provided sensor measurement to NED coordinates system and returns a new
     * instance containing the result.
     * If the measurement is already expressed in NED coordinates system, a copy of input
     * measurement is returned.
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted measurement.
     */
    fun toNed(input: T): T

    /**
     * Converts provided sensor measurement to ENU coordinates system and stores the result
     * in the provided output instance.
     * If the measurement is already expressed in ENU coordinates system, input measurement
     * is copied into output instance.
     *
     * @param input input measurement to be converted.
     * @param output instance where converted measurement will be stored.
     */
    fun toEnu(input: T, output: T)

    /**
     * Converts provided sensor measurement to ENU coordinates system and returns a new
     * instance containing the result.
     * If the measurement is already expressed in ENU coordinates system, a copy of input
     * measurement is returned.
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted measurement.
     */
    fun toEnu(input: T): T
}