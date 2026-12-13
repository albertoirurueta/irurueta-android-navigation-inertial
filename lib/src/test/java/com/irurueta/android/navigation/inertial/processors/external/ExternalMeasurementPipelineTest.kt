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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class ExternalMeasurementPipelineTest {

    @Test
    fun process_whenUpdaterMovesTheNominalState_shiftsTheHistoryByTheCorrection() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 11)
        val innovations = ArrayList<Double>()
        val updater = ExternalMeasurementUpdater { innovation, _, _, _ ->
            // closed loop: the whole innovation is removed from the nominal state
            current[0] += innovation[0]
            true
        }

        // two fixes of the same epoch at the true position (north 0), 50 ms old
        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        process(pipeline, timestamp(10), current, updater, innovations)

        assertEquals(2, innovations.size)
        assertEquals(-NORTH_ERROR, innovations[0], TOLERANCE)
        // the second one sees the corrected history, not the same error again
        assertEquals(0.0, innovations[1], TOLERANCE)
        assertEquals(0.0, current[0], TOLERANCE)
    }

    @Test
    fun process_whenUpdaterReportsItsCorrection_doesNotShiftTheHistoryTwice() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 11)
        val innovations = ArrayList<Double>()
        val updater = ExternalMeasurementUpdater { innovation, _, _, _ ->
            val correction = innovation[0]
            current[0] += correction
            // what the feedback of the processor does
            pipeline.shiftHistory(correction, 0.0, 0.0, 0.0, 0.0, 0.0)
            true
        }

        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        process(pipeline, timestamp(10), current, updater, innovations)

        assertEquals(-NORTH_ERROR, innovations[0], TOLERANCE)
        assertEquals(0.0, innovations[1], TOLERANCE)
    }

    @Test
    fun process_whenUpdaterDoesNotApply_keepsTheHistory() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 11)
        val innovations = ArrayList<Double>()
        val updater = ExternalMeasurementUpdater { _, _, _, _ -> false }

        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        process(pipeline, timestamp(10), current, updater, innovations)

        assertEquals(-NORTH_ERROR, innovations[0], TOLERANCE)
        assertEquals(-NORTH_ERROR, innovations[1], TOLERANCE)
    }

    @Test
    fun process_measurementOlderThanTheWindowButStillInTheRing_isRejectedAsStale() {
        // the ring holds 102 entries, that is 2 s at this sample interval, for a window of 0.2 s
        val settings = ExternalMeasurementSettings(
            historyWindowSeconds = 0.2,
            historyMinIntervalSeconds = 0.002
        )
        val pipeline = ExternalMeasurementPipeline(settings)
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 100)
        assertEquals(100, pipeline.history.size)
        val statuses = ArrayList<MeasurementStatus>()
        val listener = OnExternalMeasurementProcessedListener { statuses.add(it.status) }

        // 0.3 s old: stale; 0.2 s old: exactly at the limit of the window, accepted
        assertTrue(pipeline.enqueue(fix(timestamp(69))))
        assertTrue(pipeline.enqueue(fix(timestamp(79))))
        pipeline.process(timestamp(99), MapFrame(), MapAlignment(), null, null, listener)

        assertEquals(
            listOf(MeasurementStatus.REJECTED_STALE, MeasurementStatus.ACCEPTED),
            statuses
        )
        assertEquals(1L, pipeline.staleCount)
        assertEquals(1L, pipeline.processedCount)
    }

    @Test
    fun restartHistory_keepsQueuedMeasurementsAndCounters() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 11)
        val statuses = ArrayList<MeasurementStatus>()
        val listener = OnExternalMeasurementProcessedListener { statuses.add(it.status) }
        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        pipeline.process(timestamp(10), MapFrame(), MapAlignment(), null, null, listener)
        // held: it is newer than the last sample
        assertTrue(pipeline.enqueue(fix(timestamp(12))))

        pipeline.restartHistory()

        assertEquals(0, pipeline.history.size)
        assertEquals(1L, pipeline.processedCount)
        for (i in 11..13) {
            pipeline.record(timestamp(i), current[0], 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
        pipeline.process(timestamp(13), MapFrame(), MapAlignment(), null, null, listener)

        assertEquals(listOf(MeasurementStatus.ACCEPTED, MeasurementStatus.ACCEPTED), statuses)
        assertEquals(2L, pipeline.processedCount)
    }

    private fun nominalWithNorthError() = doubleArrayOf(NORTH_ERROR, 0.0, 0.0, 0.0, 0.0, 0.0)

    private fun recordConstant(
        pipeline: ExternalMeasurementPipeline,
        state: DoubleArray,
        count: Int
    ) {
        for (i in 0 until count) {
            pipeline.record(timestamp(i), state[0], 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
    }

    private fun process(
        pipeline: ExternalMeasurementPipeline,
        timestampNs: Long,
        current: DoubleArray,
        updater: ExternalMeasurementUpdater,
        innovations: ArrayList<Double>
    ) {
        pipeline.process(
            timestampNs,
            MapFrame(),
            MapAlignment(),
            null,
            updater,
            { innovations.add(it.innovation[0]) },
            { current.copyInto(it) }
        )
    }

    /** Position fix at the map origin, which is the true position with the identity alignment. */
    private fun fix(timestampNs: Long): PositionFixMeasurement {
        val measurement = PositionFixMeasurement()
        measurement.set(
            timestampNs, 1, 0.0, 0.0, 0.0,
            doubleArrayOf(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        )
        return measurement
    }

    private fun timestamp(index: Int) = START + index * INTERVAL

    private companion object {
        const val START = 1_000_000_000L

        const val INTERVAL = 10_000_000L

        const val NORTH_ERROR = 1.0

        const val TOLERANCE = 1e-12
    }
}
