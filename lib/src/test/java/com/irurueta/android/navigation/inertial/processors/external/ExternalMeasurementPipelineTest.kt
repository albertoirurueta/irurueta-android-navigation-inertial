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
    fun process_rangeToAPointWithoutHeight_usesTheHorizontalDistance() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        // device 3 m north of the start and 1.3 m above it (down is negative)
        for (i in 0 until 11) {
            pipeline.record(timestamp(i), 3.0, 0.0, -1.3, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
        val innovations = ArrayList<Double>()
        val listener = OnExternalMeasurementProcessedListener { innovations.add(it.innovation[0]) }
        val flat = RangeMeasurement()
        flat.set(timestamp(5), 1, 2.5, 0.1, 1.0, 0.0)
        val withHeight = RangeMeasurement()
        withHeight.set(timestamp(5), 2, 2.5, 0.1, 1.0, 0.0, 0.0)

        assertTrue(pipeline.enqueue(flat))
        assertTrue(pipeline.enqueue(withHeight))
        pipeline.process(timestamp(10), MapFrame(), MapAlignment(), null, null, listener)

        // 2 m horizontally from the point: the height of the device does not enter
        assertEquals(2.5 - 2.0, innovations[0], TOLERANCE)
        // with a height the distance is the 3D one
        assertEquals(2.5 - Math.hypot(2.0, 1.3), innovations[1], TOLERANCE)
    }

    @Test
    fun process_range_exposesUnitVectorDistanceAndVarianceToTheUpdater() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        // device 3 m north of the start, point 1 m north of it
        for (i in 0 until 11) {
            pipeline.record(timestamp(i), 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
        val range = RangeMeasurement()
        range.set(
            timestamp(5), 1, 2.5, 0.1, 1.0, 0.0, Double.NaN,
            covarianceMatrix(0.04, 0.0, 0.0, 0.0, 0.09, 0.0, 0.0, 0.0, 1.0)
        )
        assertTrue(pipeline.enqueue(range))
        assertTrue(java.lang.Double.isNaN(pipeline.rangeVariance))
        val seen = DoubleArray(5)

        pipeline.process(
            timestamp(10), MapFrame(), MapAlignment(),
            { it.initialize(0.0); true },
            { _, _, _, _ ->
                seen[0] = pipeline.rangeUnitNed[0]
                seen[1] = pipeline.rangeUnitNed[1]
                seen[2] = pipeline.rangeUnitNed[2]
                seen[3] = pipeline.rangeDistance
                seen[4] = pipeline.rangeVariance
                false
            },
            null
        )

        assertEquals(1.0, seen[0], TOLERANCE)
        assertEquals(0.0, seen[1], TOLERANCE)
        assertEquals(0.0, seen[2], TOLERANCE)
        assertEquals(2.0, seen[3], TOLERANCE)
        // sigma^2 + u' Sigma u, the point has 0.04 m^2 along the unit vector
        assertEquals(0.01 + 0.04, seen[4], TOLERANCE)
    }

    @Test
    fun process_measurementAfterTheLastKeptState_isInterpolatedUpToTheLastSample() {
        // 100 ms between kept states and a sample every 10 ms: most samples are decimated
        val settings = ExternalMeasurementSettings(historyMinIntervalSeconds = 0.1)
        val pipeline = ExternalMeasurementPipeline(settings)
        // 1 m/s north
        for (i in 0..15) {
            pipeline.record(timestamp(i), 0.01 * i, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
        val innovations = ArrayList<Double>()
        val listener = OnExternalMeasurementProcessedListener { innovations.add(it.innovation[0]) }
        // taken at sample 14, at the true position (north 0.14)
        val fix = PositionFixMeasurement()
        fix.set(
            timestamp(14), 1, 0.14, 0.0, 0.0,
            covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        )

        assertTrue(pipeline.enqueue(fix))
        pipeline.process(timestamp(15), MapFrame(), MapAlignment(), null, null, listener)

        // compared with the state at its own time, not with the last kept one (north 0.10)
        assertEquals(0.0, innovations.single(), 1e-9)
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
            covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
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
