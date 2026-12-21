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

package com.irurueta.android.navigation.inertial.processors.external

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class ExternalMeasurementResultTest {

    @Test
    fun defaults() {
        val r = ExternalMeasurementResult()
        assertEquals(ExternalMeasurementKind.POSITION_FIX, r.kind)
        assertEquals(MeasurementStatus.REJECTED_NOT_READY, r.status)
        assertEquals(3, r.innovation.size)
        assertEquals(0, r.innovationSize)
        assertTrue(r.normalisedInnovationSquared.isNaN())
        assertFalse(r.updateApplied)
        assertEquals(0, r.profile)
    }

    @Test
    fun set_storesValues() {
        val r = ExternalMeasurementResult()
        r.set(ExternalMeasurementKind.RANGE, 2, 99L, MeasurementStatus.ACCEPTED, 0.4, 1, 2.5, true)
        assertEquals(ExternalMeasurementKind.RANGE, r.kind)
        assertEquals(2, r.sourceId)
        assertEquals(99L, r.timestampNs)
        assertEquals(MeasurementStatus.ACCEPTED, r.status)
        assertEquals(0.4, r.latencySeconds, 0.0)
        assertEquals(1, r.innovationSize)
        assertEquals(2.5, r.normalisedInnovationSquared, 0.0)
        assertTrue(r.updateApplied)
        assertEquals(0, r.profile)

        r.set(ExternalMeasurementKind.RANGE, 2, 99L, MeasurementStatus.ACCEPTED, 0.4, 1, 2.5, true, 3)
        assertEquals(3, r.profile)
    }

    @Test
    fun set_invalidInnovationSize_throws() {
        val r = ExternalMeasurementResult()
        assertThrows(IllegalArgumentException::class.java) {
            r.set(ExternalMeasurementKind.RANGE, 1, 1L, MeasurementStatus.ACCEPTED, 0.0, 4)
        }
        assertThrows(IllegalArgumentException::class.java) {
            r.set(ExternalMeasurementKind.RANGE, 1, 1L, MeasurementStatus.ACCEPTED, 0.0, -1)
        }
    }

    @Test
    fun copyFrom_copiesEverything() {
        val a = ExternalMeasurementResult()
        a.set(ExternalMeasurementKind.POSITION_FIX, 1, 5L, MeasurementStatus.REJECTED_STALE, 1.5, 2, profile = 2)
        a.innovation[0] = 1.0
        a.innovation[1] = 2.0
        val b = ExternalMeasurementResult()
        b.copyFrom(a)
        assertEquals(MeasurementStatus.REJECTED_STALE, b.status)
        assertEquals(2, b.innovationSize)
        assertEquals(1.5, b.latencySeconds, 0.0)
        assertArrayEquals(a.innovation, b.innovation, 0.0)
        assertEquals(2, b.profile)
    }

    @Test
    fun updater_andListener_canBeImplementedAsLambdas() {
        val updater = ExternalMeasurementUpdater { innovation, _, _, _ -> innovation[0] > 0.0 }
        val inn = doubleArrayOf(1.0, 0.0, 0.0)
        val m = RangeMeasurement()
        val state = ExternalHistoricState()
        val tf = ExternalFrameTransform()
        assertTrue(updater.update(inn, m, state, tf))
        var received: ExternalMeasurementResult? = null
        val listener = OnExternalMeasurementProcessedListener { received = it }
        val r = ExternalMeasurementResult()
        listener.onProcessed(r)
        assertSame(r, received)
    }

    @Test
    fun historicStateAndTransform_copyFromAndDefaults() {
        val s = ExternalHistoricState()
        s.timestampNs = 3L
        s.position[1] = 2.0
        s.velocity[2] = 4.0
        val c = ExternalHistoricState()
        c.copyFrom(s)
        assertEquals(3L, c.timestampNs)
        assertArrayEquals(s.position, c.position, 0.0)
        assertArrayEquals(s.velocity, c.velocity, 0.0)

        val t = ExternalFrameTransform()
        assertArrayEquals(
            doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
            t.rotation.toArray(false),
            0.0
        )
        t.translation[0] = 5.0
        t.rotation.setElementAt(0, 1, 0.5)
        val u = ExternalFrameTransform()
        val storage = u.rotation
        u.copyFrom(t)
        assertArrayEquals(t.translation, u.translation, 0.0)
        assertSame(storage, u.rotation)
        assertEquals(t.rotation, u.rotation)
    }
}
