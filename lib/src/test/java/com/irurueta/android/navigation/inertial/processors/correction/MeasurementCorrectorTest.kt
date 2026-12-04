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

package com.irurueta.android.navigation.inertial.processors.correction

import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.units.AccelerationUnit
import com.irurueta.units.AngularSpeedUnit
import com.irurueta.units.MagneticFluxDensityUnit
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Test

class MeasurementCorrectorTest {

    @Test
    fun identityCorrectorLeavesValuesUnchanged() {
        val corrector = MeasurementCorrector()
        val f = AccelerationTriad(1.0, -2.0, 9.8)
        val fr = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        corrector.correctAcceleration(f, fr)
        assertTriad(fr.valueX, fr.valueY, fr.valueZ, 1.0, -2.0, 9.8)

        val w = AngularSpeedTriad(0.1, 0.2, -0.3)
        val wr = AngularSpeedTriad(AngularSpeedUnit.RADIANS_PER_SECOND)
        corrector.correctAngularSpeed(w, f, wr)
        assertTriad(wr.valueX, wr.valueY, wr.valueZ, 0.1, 0.2, -0.3)

        val m = MagneticFluxDensityTriad(20.0, -5.0, 40.0)
        val mr = MagneticFluxDensityTriad(MagneticFluxDensityUnit.TESLA)
        corrector.correctMagneticFlux(m, mr)
        assertTriad(mr.valueX, mr.valueY, mr.valueZ, 20.0, -5.0, 40.0)
    }

    @Test
    fun accelerationBiasAndMatrixMatchHandComputedValues() {
        val corrector = MeasurementCorrector()
        // Ma = [[2, 1, 0], [0, 4, 0], [0, 0, 5]], inverse = [[0.5, -0.125, 0], [0, 0.25, 0], [0, 0, 0.2]]
        corrector.setAccelerometer(1.0, 2.0, 3.0, doubleArrayOf(2.0, 1.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 5.0))
        val raw = AccelerationTriad(5.0, 6.0, 8.0)
        val result = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        corrector.correctAcceleration(raw, result)
        // raw - bias = (4, 4, 5)
        assertTriad(result.valueX, result.valueY, result.valueZ, 0.5 * 4 - 0.125 * 4, 1.0, 1.0)
    }

    @Test
    fun angularSpeedUsesBiasMatrixAndGDependentTerm() {
        val corrector = MeasurementCorrector()
        val gg = doubleArrayOf(0.01, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0)
        corrector.setGyroscope(0.1, 0.2, 0.3, doubleArrayOf(2.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 0.5), gg)
        val f = AccelerationTriad(10.0, 5.0, 9.0)
        val raw = AngularSpeedTriad(1.0, 2.0, 3.0)
        val result = AngularSpeedTriad(AngularSpeedUnit.RADIANS_PER_SECOND)
        corrector.correctAngularSpeed(raw, f, result)
        // Gg f = (0.1, 0.1, 0); raw - b - Gg f = (0.8, 1.7, 2.7)
        assertTriad(result.valueX, result.valueY, result.valueZ, 0.4, 0.425, 5.4)
    }

    @Test
    fun magneticFluxRespectsMicroteslaInputAndTeslaHardIron() {
        val corrector = MeasurementCorrector()
        corrector.setMagnetometer(10e-6, 0.0, -5e-6, doubleArrayOf(2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 4.0))
        val raw = MagneticFluxDensityTriad(
            MagneticFluxDensityUnit.MICROTESLA
        ).apply { setValueCoordinates(30.0, 7.0, 15.0) }
        val result = MagneticFluxDensityTriad(MagneticFluxDensityUnit.MICROTESLA)
        corrector.correctMagneticFlux(raw, result)
        assertTriad(result.valueX, result.valueY, result.valueZ, 10.0, 7.0, 5.0)

        val teslaResult = MagneticFluxDensityTriad(MagneticFluxDensityUnit.TESLA)
        corrector.correctMagneticFlux(raw, teslaResult)
        assertTriad(teslaResult.valueX, teslaResult.valueY, teslaResult.valueZ, 10e-6, 7e-6, 5e-6)
    }

    @Test
    fun accelerationInOtherUnitIsConvertedToSi() {
        val corrector = MeasurementCorrector()
        corrector.setAccelerometer(1.0, 0.0, 0.0, doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
        val raw = AccelerationTriad(AccelerationUnit.G, 1.0, 0.0, 0.0)
        val result = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        corrector.correctAcceleration(raw, result)
        assertEquals(9.80665 - 1.0, result.valueX, 1e-9)
    }

    @Test
    fun singularMatrixIsRejectedAndLeavesStateUntouched() {
        val corrector = MeasurementCorrector()
        val singular = doubleArrayOf(1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 0.0, 0.0, 1.0)
        assertThrows(IllegalArgumentException::class.java) {
            corrector.setAccelerometer(1.0, 1.0, 1.0, singular)
        }
        assertThrows(IllegalArgumentException::class.java) {
            corrector.setGyroscope(1.0, 1.0, 1.0, singular)
        }
        assertThrows(IllegalArgumentException::class.java) {
            corrector.setMagnetometer(1.0, 1.0, 1.0, singular)
        }
        assertThrows(IllegalArgumentException::class.java) {
            corrector.setMagnetometer(1.0, 1.0, 1.0, DoubleArray(9))
        }
        assertThrows(IllegalArgumentException::class.java) {
            corrector.setMagnetometer(1.0, 1.0, 1.0, DoubleArray(4))
        }
        val raw = AccelerationTriad(1.0, 2.0, 3.0)
        val result = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        corrector.correctAcceleration(raw, result)
        assertTriad(result.valueX, result.valueY, result.valueZ, 1.0, 2.0, 3.0)
    }

    @Test
    fun resetRestoresNeutralValues() {
        val corrector = MeasurementCorrector()
        val diag = doubleArrayOf(2.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 2.0)
        corrector.setAccelerometer(1.0, 1.0, 1.0, diag)
        corrector.setGyroscope(1.0, 1.0, 1.0, diag, DoubleArray(9) { 1.0 })
        corrector.setMagnetometer(1.0, 1.0, 1.0, diag)
        corrector.resetAccelerometer()
        corrector.resetGyroscope()
        corrector.resetMagnetometer()

        val f = AccelerationTriad(1.0, 2.0, 3.0)
        val fr = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        corrector.correctAcceleration(f, fr)
        assertTriad(fr.valueX, fr.valueY, fr.valueZ, 1.0, 2.0, 3.0)
        val w = AngularSpeedTriad(1.0, 2.0, 3.0)
        val wr = AngularSpeedTriad(AngularSpeedUnit.RADIANS_PER_SECOND)
        corrector.correctAngularSpeed(w, f, wr)
        assertTriad(wr.valueX, wr.valueY, wr.valueZ, 1.0, 2.0, 3.0)
        val m = MagneticFluxDensityTriad(1.0, 2.0, 3.0)
        val mr = MagneticFluxDensityTriad(MagneticFluxDensityUnit.TESLA)
        corrector.correctMagneticFlux(m, mr)
        assertTriad(mr.valueX, mr.valueY, mr.valueZ, 1.0, 2.0, 3.0)
    }

    @Test
    fun resultInstanceIsReusedAndInPlaceCorrectionIsSupported() {
        val corrector = MeasurementCorrector()
        corrector.setAccelerometer(1.0, 1.0, 1.0, doubleArrayOf(2.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 2.0))
        val raw = AccelerationTriad(3.0, 5.0, 7.0)
        val result = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        val unitBefore = result.unit
        repeat(3) { corrector.correctAcceleration(raw, result) }
        assertSame(unitBefore, result.unit)
        assertTriad(result.valueX, result.valueY, result.valueZ, 1.0, 2.0, 3.0)

        corrector.correctAcceleration(raw, raw)
        assertTriad(raw.valueX, raw.valueY, raw.valueZ, 1.0, 2.0, 3.0)
    }

    private fun assertTriad(x: Double, y: Double, z: Double, ex: Double, ey: Double, ez: Double) {
        assertEquals(ex, x, 1e-9 + 1e-9 * Math.abs(ex))
        assertEquals(ey, y, 1e-9 + 1e-9 * Math.abs(ey))
        assertEquals(ez, z, 1e-9 + 1e-9 * Math.abs(ez))
    }
}
