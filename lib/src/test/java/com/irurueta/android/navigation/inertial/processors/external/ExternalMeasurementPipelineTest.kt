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

import com.irurueta.geometry.Quaternion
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

    @Test
    fun stateAt_beforeAnySample_isEmptyAndKeepsTheState() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val state = ExternalHistoricState()
        state.timestampNs = 7L
        state.position[0] = 5.0

        assertEquals(StateHistory.Status.EMPTY, pipeline.stateAt(timestamp(0), state))

        assertEquals(7L, state.timestampNs)
        assertEquals(5.0, state.position[0], 0.0)
    }

    @Test
    fun stateAt_insideTheWindow_interpolatesTheRecordedStates() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        // 1 m/s north
        for (i in 0..10) {
            pipeline.record(timestamp(i), 0.01 * i, 2.0, -1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
        val state = ExternalHistoricState()

        // at a sample, between two samples and at the last sample
        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(4), state))
        assertEquals(timestamp(4), state.timestampNs)
        assertEquals(0.04, state.position[0], TOLERANCE)
        assertEquals(2.0, state.position[1], TOLERANCE)
        assertEquals(-1.0, state.position[2], TOLERANCE)
        assertEquals(1.0, state.velocity[0], TOLERANCE)

        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(4) + INTERVAL / 2, state))
        assertEquals(0.045, state.position[0], TOLERANCE)

        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(10), state))
        assertEquals(0.10, state.position[0], TOLERANCE)
    }

    @Test
    fun stateAt_afterTheLastSample_isInFutureAndKeepsTheState() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 11)
        val state = ExternalHistoricState()
        state.position[0] = 5.0

        assertEquals(StateHistory.Status.IN_FUTURE, pipeline.stateAt(timestamp(10) + 1L, state))

        assertEquals(5.0, state.position[0], 0.0)
    }

    @Test
    fun stateAt_olderThanTheWindowButStillInTheRing_isTooOld() {
        // the ring holds 102 entries, that is 2 s at this sample interval, for a window of 0.2 s
        val settings = ExternalMeasurementSettings(
            historyWindowSeconds = 0.2,
            historyMinIntervalSeconds = 0.002
        )
        val pipeline = ExternalMeasurementPipeline(settings)
        recordConstant(pipeline, nominalWithNorthError(), 100)
        assertEquals(100, pipeline.history.size)
        val state = ExternalHistoricState()
        state.position[0] = 5.0

        // 0.3 s old and one nanosecond more than the window: too old, although the ring has them
        assertEquals(StateHistory.Status.TOO_OLD, pipeline.stateAt(timestamp(69), state))
        assertEquals(StateHistory.Status.TOO_OLD, pipeline.stateAt(timestamp(79) - 1L, state))
        assertEquals(5.0, state.position[0], 0.0)
        assertEquals(StateHistory.Status.OK, pipeline.history.interpolate(timestamp(69), state))

        // exactly at the limit of the window: available, as for a measurement
        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(79), state))
        assertEquals(NORTH_ERROR, state.position[0], TOLERANCE)
    }

    @Test
    fun stateAt_beforeTheOldestStoredState_isTooOld() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 3)

        // inside the window, but before the first sample
        assertEquals(
            StateHistory.Status.TOO_OLD,
            pipeline.stateAt(timestamp(0) - 1L, ExternalHistoricState())
        )
    }

    @Test
    fun stateAt_afterRestartHistoryOrReset_isEmptyUntilTheNextSample() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 11)
        val state = ExternalHistoricState()
        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(5), state))

        pipeline.restartHistory()

        assertEquals(StateHistory.Status.EMPTY, pipeline.stateAt(timestamp(5), state))
        pipeline.record(timestamp(11), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(11), state))
        // the states of before the restart are gone
        assertEquals(StateHistory.Status.TOO_OLD, pipeline.stateAt(timestamp(5), state))

        pipeline.reset()

        assertEquals(StateHistory.Status.EMPTY, pipeline.stateAt(timestamp(11), state))
        pipeline.record(timestamp(12), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(12), state))
    }

    @Test
    fun stateAt_afterShiftHistory_returnsTheCorrectedState() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 11)
        val state = ExternalHistoricState()

        pipeline.shiftHistory(-NORTH_ERROR, 0.5, 0.0, 0.0, 0.0, 0.0)

        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(5), state))
        assertEquals(0.0, state.position[0], TOLERANCE)
        assertEquals(0.5, state.position[1], TOLERANCE)
    }

    @Test
    fun stateAt_afterTransformHistory_returnsTheStateInTheNewFrame() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 11)
        val state = ExternalHistoricState()
        // quarter turn about the east axis, row-major
        val rotation = doubleArrayOf(0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0)

        pipeline.transformHistory(rotation, doubleArrayOf(10.0, 20.0, 30.0))

        assertEquals(StateHistory.Status.OK, pipeline.stateAt(timestamp(5), state))
        assertEquals(10.0, state.position[0], TOLERANCE)
        assertEquals(20.0, state.position[1], TOLERANCE)
        assertEquals(30.0 - NORTH_ERROR, state.position[2], TOLERANCE)
    }

    @Test
    fun recordAndStateAt_doNotAllocate() {
        val iterations = 5_000
        val state = ExternalHistoricState()
        val quaternion = Quaternion()

        // reference: what the same number of Quaternion setter calls allocates when another test
        // left the class instrumented by MockK (see StateHistoryTest), one interpolation per
        // successful query and two of them per iteration
        fun setters() {
            for (i in 0 until 2 * iterations) {
                quaternion.a = 1.0
                quaternion.b = 0.0
                quaternion.c = 0.0
                quaternion.d = 0.0
            }
        }

        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        var offset = 1

        fun run() {
            for (i in 0 until iterations) {
                val t = timestamp(offset + i)
                pipeline.record(t, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 1.0, 0.0, 0.0, 0.0)
                pipeline.stateAt(t - INTERVAL / 2, state)
                pipeline.stateAt(t, state)
                // rejected queries: in the future and older than the window
                pipeline.stateAt(t + 1L, state)
                pipeline.stateAt(t - 10 * NANOS_PER_SECOND, state)
            }
            offset += iterations
        }

        pipeline.record(timestamp(0), 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 1.0, 0.0, 0.0, 0.0)
        run()
        run()
        setters()
        setters()

        val reference = minAllocatedBytes { setters() }
        assertEquals(reference, minAllocatedBytes { run() })
        assertEquals(timestamp(offset - 1), state.timestampNs)
    }

    @Test
    fun process_globalFix_isResolvedAndTreatedAsAMapFix() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        val current = nominalWithNorthError()
        recordConstant(pipeline, current, 11)
        val order = ArrayList<Int>()
        val updated = ArrayList<Long>()
        val updater = ExternalMeasurementUpdater { _, measurement, _, _ ->
            // the instance is reused: keep the values
            assertTrue(measurement is PositionFixMeasurement)
            updated.add(measurement.timestampNs)
            order.add(measurement.sourceId)
            false
        }
        val statuses = ArrayList<MeasurementStatus>()
        val listener = OnExternalMeasurementProcessedListener {
            statuses.add(it.status)
            assertEquals(ExternalMeasurementKind.POSITION_FIX, it.kind)
        }
        val map = MapFrame()

        assertTrue(pipeline.enqueue(globalFix(timestamp(6), 2)))
        assertTrue(pipeline.enqueue(fix(timestamp(5))))
        assertTrue(pipeline.enqueue(fix(timestamp(7))))
        pipeline.process(
            timestamp(10), map, MapAlignment(), null, updater, listener, null,
            resolverAtOrigin(map)
        )

        assertEquals(listOf(1, 2, 1), order)
        assertEquals(listOf(timestamp(5), timestamp(6), timestamp(7)), updated)
        assertEquals(List(3) { MeasurementStatus.ACCEPTED }, statuses)
        assertEquals(3L, pipeline.processedCount)
        assertEquals(0L, pipeline.invalidCount)
    }

    @Test
    fun process_globalFixWithoutGeoReference_isRejected() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 11)
        val statuses = ArrayList<MeasurementStatus>()
        val sources = ArrayList<Int>()
        val listener = OnExternalMeasurementProcessedListener {
            statuses.add(it.status)
            sources.add(it.sourceId)
            assertEquals(false, it.updateApplied)
        }
        val updater = ExternalMeasurementUpdater { _, _, _, _ -> throw AssertionError("no update") }

        // a resolver that cannot resolve, and no resolver at all
        assertTrue(pipeline.enqueue(globalFix(timestamp(5), 2)))
        pipeline.process(
            timestamp(10), MapFrame(), MapAlignment(), null, updater, listener, null,
            { _, _ -> null }
        )
        assertTrue(pipeline.enqueue(globalFix(timestamp(5), 3)))
        pipeline.process(timestamp(10), MapFrame(), MapAlignment(), null, updater, listener)

        assertEquals(List(2) { MeasurementStatus.REJECTED_NO_GEO_REFERENCE }, statuses)
        assertEquals(listOf(2, 3), sources)
        assertEquals(2L, pipeline.invalidCount)
        assertEquals(0L, pipeline.processedCount)
    }

    @Test
    fun process_globalFixConvertedIntoAnInvalidFix_isRejectedAsInvalidAndKeepsTheFrame() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 11)
        val statuses = ArrayList<MeasurementStatus>()
        val innovations = ArrayList<Double>()
        val listener = OnExternalMeasurementProcessedListener {
            statuses.add(it.status)
            innovations.add(it.innovation[0])
        }
        val resolver = GlobalFixResolver { fix, result ->
            result.set(
                fix.timestampNs, fix.sourceId, Double.NaN, 0.0, Double.NaN,
                covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
            )
            MapFrame(yDown = true, floorHeightMeters = 5.0)
        }

        assertTrue(pipeline.enqueue(globalFix(timestamp(5), 2)))
        assertTrue(pipeline.enqueue(fix(timestamp(6))))
        pipeline.process(
            timestamp(10), MapFrame(), MapAlignment(), null, null, listener, null, resolver
        )

        assertEquals(
            listOf(MeasurementStatus.REJECTED_INVALID, MeasurementStatus.ACCEPTED),
            statuses
        )
        assertEquals(1L, pipeline.invalidCount)
        assertEquals(1L, pipeline.processedCount)
        assertEquals(-NORTH_ERROR, innovations[1], TOLERANCE)
    }

    @Test
    fun process_whenTheResolverChangesTheFrame_usesItForTheFollowingMeasurements() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, DoubleArray(6), 11)
        val eastInnovations = ArrayList<Double>()
        val listener = OnExternalMeasurementProcessedListener {
            eastInnovations.add(it.innovation[1])
        }
        // one meter along the map y axis: west with y up, east with y down
        val before = PositionFixMeasurement()
        before.set(
            timestamp(4), 1, 0.0, 1.0, 0.0,
            covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        )
        val after = PositionFixMeasurement()
        after.copyFrom(before)
        after.set(timestamp(6), 1, 0.0, 1.0, 0.0, before.covariance)

        assertTrue(pipeline.enqueue(before))
        assertTrue(pipeline.enqueue(globalFix(timestamp(5), 2)))
        assertTrue(pipeline.enqueue(after))
        pipeline.process(
            timestamp(10), MapFrame(), MapAlignment(), null, null, listener, null,
            resolverAtOrigin(MapFrame(yDown = true), y = 1.0)
        )

        assertEquals(-1.0, eastInnovations[0], TOLERANCE)
        assertEquals(1.0, eastInnovations[1], TOLERANCE)
        assertEquals(1.0, eastInnovations[2], TOLERANCE)
    }

    @Test
    fun process_staleGlobalFix_isNotResolved() {
        val settings = ExternalMeasurementSettings(
            historyWindowSeconds = 0.2,
            historyMinIntervalSeconds = 0.002
        )
        val pipeline = ExternalMeasurementPipeline(settings)
        recordConstant(pipeline, nominalWithNorthError(), 100)
        val statuses = ArrayList<MeasurementStatus>()

        assertTrue(pipeline.enqueue(globalFix(timestamp(10), 2)))
        pipeline.process(
            timestamp(99), MapFrame(), MapAlignment(), null, null,
            { statuses.add(it.status) }, null,
            { _, _ -> throw AssertionError("stale fixes are not resolved") }
        )

        assertEquals(listOf(MeasurementStatus.REJECTED_STALE), statuses)
        assertEquals(1L, pipeline.staleCount)
    }

    @Test
    fun process_positionFixes_reportTheirProfileWhenAcceptedAndRejected() {
        val pipeline = ExternalMeasurementPipeline(ExternalMeasurementSettings())
        recordConstant(pipeline, nominalWithNorthError(), 11)
        val profiles = ArrayList<Int>()
        val seen = ArrayList<Int>()
        val updater = ExternalMeasurementUpdater { _, measurement, _, _ ->
            seen.add((measurement as PositionFixMeasurement).profile)
            false
        }
        val listener = OnExternalMeasurementProcessedListener { profiles.add(it.profile) }
        val map = MapFrame()
        val resolver = GlobalFixResolver { fix, result ->
            resolverAtOrigin(map).resolve(fix, result).also { result.setProfile(fix.profile) }
        }

        val mapFix = fix(timestamp(5))
        mapFix.setProfile(2)
        val global = globalFix(timestamp(6), 2)
        global.setProfile(3)
        assertTrue(pipeline.enqueue(mapFix))
        assertTrue(pipeline.enqueue(global))
        pipeline.process(
            timestamp(10), map, MapAlignment(), null, updater, listener, null, resolver
        )
        // a global fix that cannot be resolved is rejected, with its profile
        assertTrue(pipeline.enqueue(global))
        pipeline.process(timestamp(10), map, MapAlignment(), null, updater, listener)

        assertEquals(listOf(2, 3), seen)
        assertEquals(listOf(2, 3, 3), profiles)
    }

    private fun globalFix(timestampNs: Long, sourceId: Int): GlobalPositionFixMeasurement {
        val measurement = GlobalPositionFixMeasurement()
        measurement.setGeodetic(
            timestampNs, sourceId, 0.7, 0.1,
            covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01), 10.0
        )
        return measurement
    }

    /** Resolver that places every global fix at (0, [y], 0) of [map]. */
    private fun resolverAtOrigin(map: MapFrame, y: Double = 0.0) = GlobalFixResolver { fix, result ->
        result.set(
            fix.timestampNs, fix.sourceId, 0.0, y, 0.0,
            covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        )
        map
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

        const val NANOS_PER_SECOND = 1_000_000_000L
    }
}
