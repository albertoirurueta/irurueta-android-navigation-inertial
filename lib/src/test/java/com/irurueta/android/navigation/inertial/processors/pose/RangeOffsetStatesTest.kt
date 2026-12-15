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
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.exp
import kotlin.math.sqrt

/**
 * Tests of [RangeOffsetStates]: validation, slot assignment and recycling, priors, propagation of
 * both models and allocation. The joint update is checked against a dense reference in
 * [PoseErrorStateKalmanFilterRangeOffsetTest].
 */
class RangeOffsetStatesTest {

    @Test
    fun constructor_whenInvalidArguments_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) { create(maxSlots = 0) }
        assertThrows(IllegalArgumentException::class.java) { create(model = RangeOffsetModel.NONE) }
        assertThrows(IllegalArgumentException::class.java) { create(initialSd = 0.0) }
        assertThrows(IllegalArgumentException::class.java) { create(initialSd = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { create(processNoise = -1.0) }
        assertThrows(IllegalArgumentException::class.java) { create(timeConstant = 0.0) }
    }

    @Test
    fun constructor_whenValid_startsEmpty() {
        val states = create(maxSlots = 3)

        assertEquals(3, states.maxSlots)
        assertEquals(RangeOffsetModel.RANDOM_CONSTANT, states.model)
        assertEquals(0, states.occupiedCount)
        assertEquals(-1, states.findSlot(ID_A))
    }

    @Test
    fun acquire_assignsFreeSlotsAndReturnsTheSameSlotForTheSameSource() {
        val states = create(maxSlots = 3)

        val a = states.acquire(ID_A)
        val b = states.acquire(ID_B)

        assertNotEquals(a, b)
        assertEquals(a, states.acquire(ID_A))
        assertEquals(2, states.occupiedCount)
        assertEquals(a, states.findSlot(ID_A))
        assertEquals(1.0, states.getSigma(a, a), 0.0)
        assertEquals(0.0, states.offsetOf(ID_A), 0.0)
    }

    @Test
    fun acquire_whenAllSlotsAreUsed_recyclesTheLeastRecentlyUsed() {
        val states = create(maxSlots = 2)
        states.acquire(ID_A)
        states.acquire(ID_B)
        // A becomes the most recently used
        states.acquire(ID_A)

        val slotB = states.findSlot(ID_B)
        val c = states.acquire(ID_C)

        assertEquals(slotB, c)
        assertEquals(-1, states.findSlot(ID_B))
        assertTrue(states.findSlot(ID_A) >= 0)
        assertEquals(2, states.occupiedCount)
    }

    @Test
    fun acquire_whenRecycled_startsUncorrelatedFromThePriorOfTheNewSource() {
        val states = create(maxSlots = 1)
        states.setPrior(ID_C, 2.5, 0.25)
        states.acquire(ID_A)

        val slot = states.acquire(ID_C)

        assertEquals(0, slot)
        assertEquals(2.5, states.offsetOf(ID_C), 0.0)
        assertEquals(0.0625, states.getSigma(slot, slot), 1e-12)
        for (row in 0 until 15) {
            assertEquals(0.0, states.getCross(row, slot), 0.0)
        }
        val estimate = RangeOffsetEstimate()
        assertFalse(states.getEstimate(ID_A, estimate))
        assertFalse(estimate.active)
    }

    @Test
    fun setPrior_beforeAndAfterAssignment_initialisesTheSlot() {
        val states = create(maxSlots = 2)
        assertTrue(states.setPrior(ID_A, 1.5, 0.5))
        assertEquals(1.5, states.offsetOf(ID_A), 0.0)
        assertEquals(0.25, states.varianceOf(ID_A), 1e-12)
        assertEquals(0, states.occupiedCount)

        states.acquire(ID_A)
        val estimate = RangeOffsetEstimate()
        assertTrue(states.getEstimate(ID_A, estimate))
        assertEquals(ID_A, estimate.sourceId)
        assertEquals(1.5, estimate.offsetMeters, 0.0)
        assertEquals(0.5, estimate.offsetStandardDeviation, 1e-12)
        assertEquals(0, estimate.numUpdates)
        assertTrue(estimate.active)

        assertTrue(states.setPrior(ID_A, -1.0, 2.0))
        assertEquals(-1.0, states.offsetOf(ID_A), 0.0)
        assertEquals(4.0, states.getSigma(states.findSlot(ID_A), states.findSlot(ID_A)), 1e-12)
    }

    @Test
    fun setPrior_whenInvalidOrTableIsFull_returnsFalse() {
        val states = create()

        assertFalse(states.setPrior(ID_A, Double.NaN, 1.0))
        assertFalse(states.setPrior(ID_A, 0.0, 0.0))
        assertFalse(states.setPrior(ID_A, 0.0, Double.POSITIVE_INFINITY))
        for (id in 0 until RangeOffsetStates.MAX_PRIORS) {
            assertTrue(states.setPrior(id, 0.0, 1.0))
        }
        assertFalse(states.setPrior(1000, 0.0, 1.0))
        // an existing one can still be replaced
        assertTrue(states.setPrior(3, 1.0, 1.0))
        assertEquals(1.0, states.offsetOf(3), 0.0)
    }

    @Test
    fun offsetOfAndVarianceOf_withoutSlotOrPrior_useDefaults() {
        val states = create(initialSd = 3.0)

        assertEquals(0.0, states.offsetOf(ID_A), 0.0)
        assertEquals(9.0, states.varianceOf(ID_A), 1e-12)
        assertEquals(0, states.occupiedCount)
        assertEquals(0.0, states.rangeCross(-1, doubleArrayOf(1.0, 0.0, 0.0)), 0.0)
        assertEquals(0.0, states.getCross(6, -1), 0.0)
    }

    @Test
    fun getEstimate_withoutSlot_setsInactiveEstimate() {
        val states = create()
        val estimate = RangeOffsetEstimate()
        estimate.set(5, 1.0, 1.0, 3, true)

        assertFalse(states.getEstimate(ID_A, estimate))

        assertEquals(ID_A, estimate.sourceId)
        assertEquals(0.0, estimate.offsetMeters, 0.0)
        assertEquals(0, estimate.numUpdates)
        assertFalse(estimate.active)
    }

    @Test
    fun propagate_withRandomConstant_addsProcessNoiseAndKeepsTheOffset() {
        val states = create(processNoise = 1.0e-3)
        states.setPrior(ID_A, 1.5, 0.5)
        states.acquire(ID_A)
        val slot = states.findSlot(ID_A)

        repeat(100) { states.propagate(identity(), 0.01) }

        assertEquals(1.5, states.offsetOf(ID_A), 0.0)
        assertEquals(0.25 + 1.0e-3 * 1.0, states.getSigma(slot, slot), 1e-9)
    }

    @Test
    fun propagate_withGaussMarkov_decaysTheOffsetToItsSteadyState() {
        val tau = 4.0
        val noise = 0.02
        val states = create(
            model = RangeOffsetModel.GAUSS_MARKOV, processNoise = noise, timeConstant = tau
        )
        states.setPrior(ID_A, 2.0, 1.0)
        states.acquire(ID_A)
        val slot = states.findSlot(ID_A)
        val dt = 0.05

        states.propagate(identity(), dt)

        val f = exp(-dt / tau)
        assertEquals(2.0 * f, states.offsetOf(ID_A), 1e-12)
        assertEquals(f * f * 1.0 + noise * tau * (1.0 - f * f) / 2.0, states.getSigma(slot, slot), 1e-12)

        repeat(2000) { states.propagate(identity(), dt) }

        assertEquals(0.0, states.offsetOf(ID_A), 1e-6)
        assertEquals(noise * tau / 2.0, states.getSigma(slot, slot), 1e-6)
    }

    @Test
    fun propagate_withoutOccupiedSlots_doesNothing() {
        val states = create()

        states.propagate(identity(), 0.01)

        assertEquals(0, states.occupiedCount)
    }

    @Test
    fun invalidate_freesSlotsButKeepsPriors() {
        val states = create()
        states.setPrior(ID_A, 1.0, 0.5)
        states.acquire(ID_A)
        states.acquire(ID_B)

        states.invalidate()

        assertEquals(0, states.occupiedCount)
        assertEquals(-1, states.findSlot(ID_A))
        assertEquals(1.0, states.offsetOf(ID_A), 0.0)
        assertEquals(0, states.acquire(ID_B))
    }

    @Test
    fun updateRange_correctsAnOffsetThatIsCorrelatedWithThePosition() {
        val filterP = PoseErrorStateKalmanFilter(
            4.0e-8, 9.0e-6, 2.5e-7, 1.6e-9, 0.02, 0.05, 0.1, 0.2, 0.03
        )
        val states = create(maxSlots = 2)
        filterP.rangeOffsets = states
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        filterP.updateRange(0.5, unit, 0.04, false, ID_A)
        val first = RangeOffsetEstimate()
        states.getEstimate(ID_A, first)
        assertEquals(1, first.numUpdates)
        assertTrue(first.offsetMeters > 0.0)
        assertTrue(first.offsetStandardDeviation < 1.0)

        // a second access point observed afterwards shifts the first one through the position
        val before = first.offsetMeters
        filterP.updateRange(0.5, unit, 0.04, false, ID_B)
        states.getEstimate(ID_A, first)
        assertNotEquals(before, first.offsetMeters)
        assertEquals(1, first.numUpdates)
        assertTrue(sqrt(states.getSigma(0, 0)) < 1.0)
    }

    @Test
    fun methods_whenCalled_doNotAllocate() {
        val states = create(maxSlots = 3, model = RangeOffsetModel.GAUSS_MARKOV, processNoise = 1.0e-3)
        val phi = identity()
        val estimate = RangeOffsetEstimate()
        for (id in 0 until 3) {
            states.acquire(id)
        }
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            states.propagate(phi, 0.01)
            sink += states.acquire(7).toDouble()
            sink += states.findSlot(1).toDouble()
            sink += states.offsetOf(2) + states.varianceOf(3)
            states.getEstimate(7, estimate)
            sink += estimate.offsetMeters
        }

        assertEquals(reference, allocated)
        assertTrue(sink.isFinite())
    }

    private fun create(
        maxSlots: Int = 2,
        model: RangeOffsetModel = RangeOffsetModel.RANDOM_CONSTANT,
        initialSd: Double = 1.0,
        processNoise: Double = 0.0,
        timeConstant: Double = 600.0
    ) = RangeOffsetStates(maxSlots, model, initialSd, processNoise, timeConstant)

    private fun identity(): DoubleArray {
        val phi = DoubleArray(225)
        for (i in 0 until 15) {
            phi[i * 15 + i] = 1.0
        }
        return phi
    }

    private companion object {
        const val ID_A = 10
        const val ID_B = 20
        const val ID_C = 30
    }
}
