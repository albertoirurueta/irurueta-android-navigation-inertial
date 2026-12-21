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

import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.exp

/**
 * Tests of the slots of [RangeOffsetStates] keyed by (`sourceId`, profile) and of the dynamics of each profile
 * (issue #93).
 */
class RangeOffsetStatesProfileTest {

    @Test
    fun acquire_sameSourceAndDifferentProfiles_givesIndependentSlots() {
        val states = create()

        val rtt = states.acquire(ID, 0)
        val power = states.acquire(ID, 1)

        assertNotEquals(rtt, power)
        assertEquals(2, states.occupiedCount)
        assertEquals(rtt, states.findSlot(ID))
        assertEquals(rtt, states.findSlot(ID, 0))
        assertEquals(power, states.findSlot(ID, 1))
        assertEquals(-1, states.findSlot(ID, 2))
        assertEquals(rtt, states.acquire(ID, 0))
        assertEquals(power, states.acquire(ID, 1))
    }

    @Test
    fun priors_areKeyedByTheProfileToo() {
        val states = create()
        assertTrue(states.setPrior(ID, 1.5, 0.2, 0))
        assertTrue(states.setPrior(ID, -0.5, 0.4, 1))

        assertEquals(1.5, states.offsetOf(ID, 0), 0.0)
        assertEquals(-0.5, states.offsetOf(ID, 1), 0.0)
        assertEquals(0.04, states.varianceOf(ID, 0), 1e-12)
        assertEquals(0.16, states.varianceOf(ID, 1), 1e-12)
        assertEquals(0.0, states.offsetOf(ID, 2), 0.0)
        val slot = states.acquire(ID, 1)
        assertEquals(-0.5, states.offsetOf(ID, 1), 0.0)
        // replacing the prior of one profile re-initialises its slot only
        val other = states.acquire(ID, 0)
        assertTrue(states.setPrior(ID, 2.5, 0.3, 1))
        assertEquals(2.5, states.offsetOf(ID, 1), 0.0)
        assertEquals(1.5, states.offsetOf(ID, 0), 0.0)
        assertEquals(slot, states.findSlot(ID, 1))
        assertEquals(other, states.findSlot(ID, 0))
    }

    @Test
    fun getEstimate_reportsTheProfile() {
        val states = create()
        states.acquire(ID, 1)
        val estimate = RangeOffsetEstimate()

        assertTrue(states.getEstimate(ID, estimate, 1))
        assertEquals(1, estimate.profile)
        assertTrue(estimate.active)
        assertFalse(states.getEstimate(ID, estimate, 0))
        assertEquals(0, estimate.profile)
        assertFalse(estimate.active)
        assertFalse(states.getEstimate(ID, estimate))
    }

    @Test
    fun modelOf_usesTheModelOfTheProfileOrTheDefaultOne() {
        val states = create(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profileModels = listOf(RangeOffsetModel.GAUSS_MARKOV, RangeOffsetModel.NONE)
        )

        assertEquals(RangeOffsetModel.RANDOM_CONSTANT, states.modelOf(0))
        assertEquals(RangeOffsetModel.GAUSS_MARKOV, states.modelOf(1))
        assertEquals(RangeOffsetModel.RANDOM_CONSTANT, states.modelOf(2))
        assertEquals(RangeOffsetModel.RANDOM_CONSTANT, states.modelOf(3))
    }

    @Test
    fun propagate_eachSlotFollowsTheDynamicsOfItsProfile() {
        val tau = 4.0
        val noise = 0.02
        val states = create(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profileModels = listOf(RangeOffsetModel.GAUSS_MARKOV),
            processNoise = noise,
            timeConstant = tau
        )
        states.setPrior(ID, 2.0, 1.0, 0)
        states.setPrior(ID, 2.0, 1.0, 1)
        val constant = states.acquire(ID, 0)
        val markov = states.acquire(ID, 1)
        val dt = 0.05

        states.propagate(identity(), dt)

        val f = exp(-dt / tau)
        assertEquals(2.0, states.offsetOf(ID, 0), 0.0)
        assertEquals(2.0 * f, states.offsetOf(ID, 1), 1e-12)
        assertEquals(1.0 + noise * dt, states.getSigma(constant, constant), 1e-12)
        assertEquals(f * f + noise * tau * (1.0 - f * f) / 2.0, states.getSigma(markov, markov), 1e-12)
        assertEquals(0.0, states.getSigma(constant, markov), 0.0)
    }

    /** Creates four-slot offset states with the given default [model], per-profile models and dynamics. */
    private fun create(
        model: RangeOffsetModel = RangeOffsetModel.RANDOM_CONSTANT,
        profileModels: List<RangeOffsetModel> = emptyList(),
        processNoise: Double = 0.0,
        timeConstant: Double = 600.0
    ) = RangeOffsetStates(4, model, 1.0, processNoise, timeConstant, profileModels)

    /** Returns the 15 x 15 identity transition matrix in row-major order. */
    private fun identity(): DoubleArray {
        val phi = DoubleArray(225)
        for (i in 0 until 15) {
            phi[i * 15 + i] = 1.0
        }
        return phi
    }

    private companion object {
        /** Identifier of the access point used by the tests. */
        const val ID = 10
    }
}
