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

package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.algebra.Matrix
import com.irurueta.navigation.inertial.calibration.IMUErrors
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class ImuErrorModelTest {

    private fun matrix(vararg rowMajor: Double) = Matrix(3, 3).apply {
        for (i in 0 until 3) for (j in 0 until 3) setElementAt(i, j, rowMajor[i * 3 + j])
    }

    @Test
    fun magnetometerDisturbance_isOffByDefault() {
        val model = ImuErrorModel()

        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), model.magnetometerDisturbance, 0.0)
        assertFalse(model.isMagnetometerDisturbed(0.0))
        assertFalse(model.isMagnetometerDisturbed(10.0))
    }

    @Test
    fun isMagnetometerDisturbed_isTrueOnlyInTheHalfOpenWindow() {
        val model = ImuErrorModel(
            magnetometerDisturbance = doubleArrayOf(1.0, 2.0, 3.0),
            magnetometerDisturbanceStartSeconds = 2.0,
            magnetometerDisturbanceEndSeconds = 5.0
        )

        assertFalse(model.isMagnetometerDisturbed(1.999))
        assertTrue(model.isMagnetometerDisturbed(2.0))
        assertTrue(model.isMagnetometerDisturbed(4.999))
        assertFalse(model.isMagnetometerDisturbed(5.0))
    }

    @Test
    fun magnetometerDisturbance_whenInvalid_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(magnetometerDisturbance = doubleArrayOf(1.0, 2.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(magnetometerDisturbanceStartSeconds = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(magnetometerDisturbanceEndSeconds = -1.0)
        }
    }

    @Test
    fun fromImuErrors_convertsFrameAndNoise() {
        val errors = IMUErrors(
            doubleArrayOf(0.1, 0.2, 0.3),
            doubleArrayOf(0.01, 0.02, 0.03),
            matrix(1e-3, 2e-3, 3e-3, 4e-3, 5e-3, 6e-3, 7e-3, 8e-3, 9e-3),
            matrix(1e-4, 2e-4, 3e-4, 4e-4, 5e-4, 6e-4, 7e-4, 8e-4, 9e-4),
            0.002,
            0.0003
        )

        val model = ImuErrorModel.fromImuErrors(errors, 100)

        // device x = NED y, device y = NED x, device z = -NED z
        assertArrayEquals(doubleArrayOf(0.2, 0.1, -0.3), model.accelerometerBias, 0.0)
        assertArrayEquals(doubleArrayOf(0.02, 0.01, -0.03), model.gyroscopeBias, 0.0)
        assertArrayEquals(doubleArrayOf(5e-3, 1e-3, 9e-3), model.accelerometerScaleFactor, 0.0)
        assertArrayEquals(
            doubleArrayOf(0.0, 4e-3, -6e-3, 2e-3, 0.0, -3e-3, -8e-3, -7e-3, 0.0),
            model.accelerometerCrossCoupling, 0.0
        )
        assertArrayEquals(doubleArrayOf(5e-4, 1e-4, 9e-4), model.gyroscopeScaleFactor, 0.0)
        assertEquals(0.02, model.accelerometerNoiseStd, 1e-12)
        assertEquals(0.003, model.gyroscopeNoiseStd, 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), model.magnetometerBias, 0.0)
        assertEquals(0.0, model.gyroscopeBiasRandomWalk, 0.0)
    }

    @Test
    fun fromImuErrors_matchesPhysicalMeaningThroughTheSimulator() {
        // a bias on the NED body down axis must appear, negated, on the device z axis
        val errors = IMUErrors(
            doubleArrayOf(0.0, 0.0, 0.5), doubleArrayOf(0.0, 0.0, 0.0),
            Matrix(3, 3), Matrix(3, 3), 0.0, 0.0
        )

        val sample = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(0.1), 50, ImuErrorModel.fromImuErrors(errors, 50)
        ).first()

        assertEquals(SensorStreamSimulator.GRAVITY - 0.5, sample.accelerometer[2], 1e-12)
    }

    @Test
    fun fromImuErrors_whenUnsupportedTermsOrInvalidRate_throws() {
        val zero = doubleArrayOf(0.0, 0.0, 0.0)
        val plain = IMUErrors(zero, zero, Matrix(3, 3), Matrix(3, 3), 0.0, 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel.fromImuErrors(plain, 0)
        }
        val gDependent = IMUErrors(plain).apply {
            gyroGDependentBiases = Matrix(3, 3).apply { setElementAt(0, 1, 1e-3) }
        }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel.fromImuErrors(gDependent, 100)
        }
        val quantized = IMUErrors(plain).apply { accelerometerQuantizationLevel = 1e-2 }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel.fromImuErrors(quantized, 100)
        }
    }
}
