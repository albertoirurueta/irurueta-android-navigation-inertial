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

package com.irurueta.android.navigation.inertial.processors.pose

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Checks that [AugmentedFilterReference] with its 15 states agrees with
 * [PoseErrorStateKalmanFilter], so that it is a valid oracle for the augmented states.
 */
class AugmentedFilterReferenceTest {

    @Test
    fun getTransition_whenResultHasWrongSize_throws() {
        val filter = PoseErrorStateKalmanFilter()
        assertThrows(IllegalArgumentException::class.java) {
            filter.getTransition(DoubleArray(10))
        }
    }

    @Test
    fun getTransition_beforePredict_isZero() {
        val filter = PoseErrorStateKalmanFilter()
        val phi = DoubleArray(225) { 1.0 }
        filter.getTransition(phi)
        assertArrayEquals(DoubleArray(225), phi, 0.0)
    }

    @Test
    fun getTransition_afterPredict_isIdentityPlusDynamics() {
        val filter = PoseErrorStateKalmanFilter()
        filter.predict(0.01, identity(), doubleArrayOf(0.0, 0.0, -9.81))
        val phi = DoubleArray(225)
        filter.getTransition(phi)
        for (i in 0 until 15) {
            assertEquals(1.0, phi[i * 15 + i], 0.0)
        }
        // δp' = δv
        assertEquals(0.01, phi[6 * 15 + 3], 1e-15)
        // δv_n' depends on the attitude error through the specific force
        assertEquals(-9.81 * 0.01 * -1.0, phi[4 * 15 + 0], 1e-12)
    }

    @Test
    fun reference_matchesFilterOverPredictionsAndUpdates() {
        val filter = PoseErrorStateKalmanFilter()
        val reference = AugmentedFilterReference(0)
        val p = DoubleArray(225)
        filter.getCovariance(p)
        reference.setCovariance(p)
        val phi = DoubleArray(225)
        val f = doubleArrayOf(0.3, -0.2, -9.81)
        val dt = 0.02
        val halfQ = DoubleArray(15)
        for (i in 0 until 3) {
            halfQ[i] = 0.5 * filter.gyroscopeNoisePsd * dt
            halfQ[3 + i] = 0.5 * filter.accelerometerNoisePsd * dt
            halfQ[9 + i] = 0.5 * filter.accelerometerBiasPsd * dt
            halfQ[12 + i] = 0.5 * filter.gyroscopeBiasPsd * dt
        }

        for (step in 0 until 50) {
            filter.predict(dt, identity(), f)
            filter.getTransition(phi)
            reference.predict(phi, halfQ)
            if (step % 10 == 9) {
                val v = doubleArrayOf(0.01 * step, -0.02, 0.005)
                val corrections = filter.updateZeroVelocity(v, 0.05)
                val expected = reference.update(3, doubleArrayOf(-v[0], -v[1], -v[2]), 0.05)
                assertArrayEquals(corrections, expected, 1e-9)
            }
        }

        filter.getCovariance(p)
        assertArrayEquals(p, reference.getCovariance(), 1e-12)
    }

    @Test
    fun clone_copiesPositionBlockAndKeepsItConstantWithoutDynamics() {
        val filter = PoseErrorStateKalmanFilter()
        val reference = AugmentedFilterReference(3)
        val p = DoubleArray(225)
        filter.getCovariance(p)
        reference.setCovariance(p)
        reference.clone(0)

        val full = reference.getCovariance()
        val size = 18
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(p[(6 + i) * 15 + 6 + j], full[(15 + i) * size + 15 + j], 0.0)
            }
        }
        val delta = reference.getDisplacementCovariance(6, 15)
        assertArrayEquals(DoubleArray(9), delta, 0.0)
        assertEquals(0.0, reference.getAugmentedVariance(0) - p[6 * 15 + 6], 0.0)
    }

    private fun identity(): DoubleArray =
        doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
}
