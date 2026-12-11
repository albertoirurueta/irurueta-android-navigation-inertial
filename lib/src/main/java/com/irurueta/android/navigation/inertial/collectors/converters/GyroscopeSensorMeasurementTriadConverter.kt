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

import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.units.AngularSpeedUnit

/**
 * Converts a [com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement] into an [com.irurueta.navigation.inertial.calibration.AngularSpeedTriad].
 * Conversion keeps into account any available sensor bias data, and preserves coordinates system.
 * Android defines uncalibrated = calibrated + bias, so the compensated (calibrated) value is
 * obtained as compensated = uncalibrated - bias.
 * The triad is expressed in radians per second (rad/s). `convertRaw` keeps the reading as
 * reported by the sensor, without subtracting anything.
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
object GyroscopeSensorMeasurementTriadConverter :
    SensorMeasurementTriadConverter<GyroscopeSensorMeasurement, AngularSpeedTriad> {

    /**
     * Converts provided sensor measurement into a triad and stores the result
     * in the provided output instance.
     * Bias, if available, is subtracted from the measured values (compensated = uncalibrated -
     * bias).
     *
     * @param input input measurement to be converted.
     * @param output instance where converted measurement will be stored.
     */
    override fun convert(
        input: GyroscopeSensorMeasurement,
        output: AngularSpeedTriad
    ) {
        val wx = input.wx.toDouble()
        val wy = input.wy.toDouble()
        val wz = input.wz.toDouble()
        val bx = input.bx?.toDouble()
        val by = input.by?.toDouble()
        val bz = input.bz?.toDouble()

        val x = if (bx != null) wx - bx else wx
        val y = if (by != null) wy - by else wy
        val z = if (bz != null) wz - bz else wz
        output.setValueCoordinates(x, y, z)
        output.unit = AngularSpeedUnit.RADIANS_PER_SECOND
    }

    /**
     * Converts provided sensor measurement into a triad and returns a new
     * instance containing the result.
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted measurement.
     */
    override fun convert(input: GyroscopeSensorMeasurement): AngularSpeedTriad {
        val triad = AngularSpeedTriad()
        convert(input, triad)
        return triad
    }

    /**
     * Converts provided sensor measurement into a raw triad (ignoring any bias) and stores the
     * result in the provided output instance. Resulting unit is radians per second (rad/s).
     *
     * @param input input measurement to be converted.
     * @param output instance where converted raw measurement will be stored.
     */
    fun convertRaw(input: GyroscopeSensorMeasurement, output: AngularSpeedTriad) {
        output.setValueCoordinates(
            input.wx.toDouble(),
            input.wy.toDouble(),
            input.wz.toDouble()
        )
        output.unit = AngularSpeedUnit.RADIANS_PER_SECOND
    }

    /**
     * Converts provided sensor measurement into a raw triad (ignoring any bias) and returns a
     * new instance containing the result. Resulting unit is radians per second (rad/s).
     *
     * @param input input measurement to be converted.
     * @return a new instance containing converted raw measurement.
     */
    fun convertRaw(input: GyroscopeSensorMeasurement): AngularSpeedTriad {
        val triad = AngularSpeedTriad()
        convertRaw(input, triad)
        return triad
    }
}
