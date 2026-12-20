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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.log10
import kotlin.math.sqrt

/**
 * Tests of [PathLossModel]: equation, inverse, derivative and the log-normal error of the distance
 * that a Gaussian error of the power produces.
 */
class PathLossModelTest {

    @Test
    fun defaults_areTheDocumentedOnes() {
        val model = PathLossModel()

        assertEquals(20.0, model.transmittedPowerDbm, 0.0)
        assertEquals(2.0, model.pathLossExponent, 0.0)
        assertEquals(2.437e9, model.frequencyHz, 0.0)
    }

    @Test
    fun kdB_isTheFreeSpaceTermAtOneMeter() {
        val model = PathLossModel()

        val expected = 10.0 * log10(299_792_458.0 / (4.0 * PI * 2.437e9))
        assertEquals(expected, model.kdB, 1e-12)
        assertEquals(-20.1, model.kdB, 0.1)
    }

    @Test
    fun power_followsTheEquation() {
        val model = PathLossModel(transmittedPowerDbm = 15.0, pathLossExponent = 3.0)

        val expected = 3.0 * model.kdB + 15.0 - 30.0 * log10(7.0)
        assertEquals(expected, model.power(7.0), 1e-12)
        // at 1 m: n * kdB + Pt
        assertEquals(3.0 * model.kdB + 15.0, model.power(1.0), 1e-12)
    }

    @Test
    fun power_freeSpace_losesSixDbPerOctave() {
        val model = PathLossModel()

        assertEquals(20.0 * log10(2.0), model.power(5.0) - model.power(10.0), 1e-9)
    }

    @Test
    fun power_decreasesWithDistance() {
        val model = PathLossModel(pathLossExponent = 2.7)

        var previous = model.power(0.5)
        for (d in listOf(1.0, 2.0, 5.0, 20.0, 100.0)) {
            val power = model.power(d)
            assertTrue(power < previous)
            previous = power
        }
    }

    @Test
    fun distance_isTheInverseOfPower() {
        val model = PathLossModel(transmittedPowerDbm = 17.0, pathLossExponent = 2.4)

        for (d in listOf(0.3, 1.0, 4.5, 12.0, 80.0)) {
            assertEquals(d, model.distance(model.power(d)), d * 1e-12)
        }
        for (p in listOf(-30.0, -55.0, -80.0)) {
            assertEquals(p, model.power(model.distance(p)), 1e-9)
        }
    }

    @Test
    fun dPowerDDistance_matchesFiniteDifferences() {
        val model = PathLossModel(pathLossExponent = 3.1)

        for (d in listOf(0.5, 2.0, 10.0, 50.0)) {
            val h = d * 1e-6
            val numeric = (model.power(d + h) - model.power(d - h)) / (2.0 * h)
            assertEquals(numeric, model.dPowerDDistance(d), abs(numeric) * 1e-6)
            assertTrue(model.dPowerDDistance(d) < 0.0)
        }
    }

    @Test
    fun perturbed_addsTheErrors() {
        val model = PathLossModel(transmittedPowerDbm = 20.0, pathLossExponent = 2.0)

        val perturbed = model.perturbed(3.0, -0.5)

        assertEquals(23.0, perturbed.transmittedPowerDbm, 0.0)
        assertEquals(1.5, perturbed.pathLossExponent, 0.0)
        assertEquals(model.frequencyHz, perturbed.frequencyHz, 0.0)
    }

    @Test
    fun invalidArguments_throw() {
        val model = PathLossModel()
        assertThrows(IllegalArgumentException::class.java) {
            PathLossModel(transmittedPowerDbm = Double.NaN)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PathLossModel(pathLossExponent = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PathLossModel(pathLossExponent = Double.POSITIVE_INFINITY)
        }
        assertThrows(IllegalArgumentException::class.java) { PathLossModel(frequencyHz = -1.0) }
        assertThrows(IllegalArgumentException::class.java) { model.power(0.0) }
        assertThrows(IllegalArgumentException::class.java) { model.power(Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { model.dPowerDDistance(-1.0) }
        assertThrows(IllegalArgumentException::class.java) { model.distance(Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { model.perturbed(0.0, -2.0) }
    }

    @Test
    fun gaussianPowerError_givesLogNormalDistance() {
        // n = 2, sigma = 4 dB, 10 m: s = sigma ln(10) / (10 n), mean 10 e^(s^2/2) = 11.1 m and
        // standard deviation 10 sqrt((e^(s^2) - 1) e^(s^2)) = 5.4 m
        val model = PathLossModel()
        val sigma = 4.0
        val truth = 10.0
        val s = sigma * ln(10.0) / (10.0 * model.pathLossExponent)
        val expectedMean = truth * exp(s * s / 2.0)
        val expectedStd = truth * sqrt((exp(s * s) - 1.0) * exp(s * s))
        assertEquals(11.1, expectedMean, 0.05)
        assertEquals(5.4, expectedStd, 0.05)

        val random = Random(1)
        val power = model.power(truth)
        var sum = 0.0
        var sumSquares = 0.0
        for (i in 0 until DRAWS) {
            val d = model.distance(power + sigma * random.nextGaussian())
            sum += d
            sumSquares += d * d
        }
        val mean = sum / DRAWS
        val std = sqrt(sumSquares / DRAWS - mean * mean)

        assertEquals(expectedMean, mean, 0.05)
        assertEquals(expectedStd, std, 0.1)
    }

    private companion object {
        /** Number of Gaussian draws of the statistical test. */
        const val DRAWS = 400_000
    }
}
