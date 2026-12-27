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

package com.irurueta.android.navigation.inertial

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayOutputStream

class FusedLocationSessionTest {

    private class SubmittedRange(
        val timestampNs: Long,
        val range: Double,
        val std: Double,
        val x: Double,
        val y: Double,
        val height: Double,
        val sourceId: Int
    )

    private class SubmittedFix(val timestampNs: Long, val x: Double, val y: Double, val sourceId: Int)

    private class FakeEstimator : FusionEstimator {
        val ranges = ArrayList<SubmittedRange>()
        val fixes = ArrayList<SubmittedFix>()
        var startCount = 0
        var stopCount = 0
        var x = 1.0
        var y = 2.0
        override var poseListener: ((Long) -> Unit)? = null
        override var externalMeasurementListener: OnExternalMeasurementProcessedListener? = null
        override var headingAidingState = HeadingAidingState.ALIGNED
        override var droppedCount = 0L
        override var staleCount = 0L
        override var rejectedCount = 0
        override var skippedCount = 0

        override fun start(): Boolean {
            startCount++
            return true
        }

        override fun stop() {
            stopCount++
        }

        override fun submitPositionFix(
            timestampNs: Long,
            x: Double,
            y: Double,
            covariance: Matrix,
            sourceId: Int
        ): Boolean {
            fixes.add(SubmittedFix(timestampNs, x, y, sourceId))
            return true
        }

        override fun submitRange(
            timestampNs: Long,
            rangeMeters: Double,
            rangeStandardDeviation: Double,
            x: Double,
            y: Double,
            height: Double,
            locatedPointCovariance: Matrix?,
            sourceId: Int
        ): Boolean {
            ranges.add(SubmittedRange(timestampNs, rangeMeters, rangeStandardDeviation, x, y, height, sourceId))
            return true
        }

        override fun getMapPosition(result: DoubleArray) {
            result[0] = x
            result[1] = y
            result[2] = 0.0
        }

        override fun getMapPositionCovariance(result: DoubleArray): Boolean {
            result.fill(0.0)
            result[0] = 0.04
            result[4] = 0.09
            return true
        }

        override fun getMapHeading() = 0.5

        override fun getMapYawStandardDeviation() = 0.1
    }

    private val plan = FusedFloorPlan(
        accessPoints = listOf(
            FusedAccessPoint("a", 0.0, 0.0, 2.0),
            FusedAccessPoint("b", 10.0, 0.0, 2.0),
            FusedAccessPoint("c", 0.0, 10.0, 2.0)
        ),
        checkpoints = listOf(FusedCheckpoint("p1", 3.0, 4.0))
    )

    private val source = FakeRttRangingSource()
    private val estimators = ArrayList<FakeEstimator>()
    private var now = 5_000_000_000L

    private fun session(): FusedLocationSession {
        val s = FusedLocationSession(
            plan,
            source,
            { _, _ -> FakeEstimator().also { estimators.add(it) } },
            { now },
            { update -> update() }
        )
        s.options = FusedLocationOptions(deviceHeightMeters = 0.0)
        return s
    }

    private fun emitAll(t: Long) {
        // device at (3, 4, 0): AP at height 2 m
        val truth = doubleArrayOf(3.0, 4.0)
        val ranges = plan.accessPoints.map { ap ->
            val dx = truth[0] - ap.x
            val dy = truth[1] - ap.y
            val d = Math.sqrt(dx * dx + dy * dy + ap.z * ap.z)
            RttRange(ap.id, d, 0.1, t)
        }
        source.emit(*ranges.toTypedArray())
    }

    @Test
    fun ranges_reachEstimatorWithTimestampsAndIds() {
        val s = session()
        assertTrue(s.start())
        emitAll(1_000L)
        val e = estimators[0]
        assertEquals(3, e.ranges.size)
        assertEquals(listOf(1_000L, 1_000L, 1_000L), e.ranges.map { it.timestampNs })
        assertEquals(listOf(1, 2, 3), e.ranges.map { it.sourceId })
        assertEquals(10.0, e.ranges[1].x, 0.0)
        assertEquals(2.0, e.ranges[1].height, 0.0)
    }

    @Test
    fun rangesMode_submitsOneFixPerResultForTheAlignment() {
        // the estimator ignores every range until a fix aligns the map
        val s = session()
        assertEquals(FusionSource.RANGES, s.options.source)
        val out = ByteArrayOutputStream()
        s.setRecorder(SensorRecordingWriter(out, "model", 100))
        s.start()
        emitAll(1_000L)
        val fix = estimators[0].fixes.single()
        assertEquals(1_000L, fix.timestampNs)
        assertEquals(3.0, fix.x, 1e-6)
        assertEquals(4.0, fix.y, 1e-6)
        assertEquals(1, out.toString(Charsets.UTF_8.name()).lines().count { it.startsWith("POSITION_FIX,") })
    }

    @Test
    fun accessPointIdentifier_isComparedIgnoringCase() {
        val s = session()
        s.start()
        val id = plan.accessPoints[0].id
        source.emit(RttRange(id.uppercase(), 1.0, 0.1, 10L), RttRange(id.lowercase(), 1.0, 0.1, 11L))
        assertEquals(listOf(1, 1), estimators[0].ranges.map { it.sourceId })
    }

    @Test
    fun unknownAccessPoint_isIgnored() {
        val s = session()
        s.start()
        source.emit(RttRange("zzz", 1.0, 0.1, 10L))
        assertTrue(estimators[0].ranges.isEmpty())
    }

    @Test
    fun fixesMode_submitsOnlyFixesAndNotRanges() {
        val s = session()
        s.options = FusedLocationOptions(source = FusionSource.FIXES, deviceHeightMeters = 0.0)
        s.start()
        emitAll(2_000L)
        val e = estimators.last()
        assertTrue(e.ranges.isEmpty())
        assertEquals(1, e.fixes.size)
        assertEquals(2_000L, e.fixes[0].timestampNs)
        assertEquals(3.0, e.fixes[0].x, 1e-6)
        assertEquals(4.0, e.fixes[0].y, 1e-6)
        assertEquals(0, e.fixes[0].sourceId)
    }

    @Test
    fun modeSwitchWhileRunning_restartsEstimatorWithoutDoubleCounting() {
        val s = session()
        s.start()
        emitAll(1_000L)
        val first = estimators[0]
        s.options = FusedLocationOptions(source = FusionSource.FIXES, deviceHeightMeters = 0.0)
        assertEquals(1, first.stopCount)
        assertEquals(2, estimators.size)
        assertTrue(s.running)
        emitAll(2_000L)
        assertEquals(3, first.ranges.size)
        assertEquals(1, first.fixes.size)
        assertTrue(estimators[1].ranges.isEmpty())
        assertEquals(1, estimators[1].fixes.size)
    }

    @Test
    fun state_reportsWifiAndFusedPositionsAndHealth() {
        val s = session()
        s.start()
        emitAll(1_000L)
        val e = estimators[0]
        e.rejectedCount = 2
        e.skippedCount = 3
        e.staleCount = 4
        e.droppedCount = 5
        e.headingAidingState = HeadingAidingState.ALIGNED
        val result = ExternalMeasurementResult()
        result.set(ExternalMeasurementKind.RANGE, 1, 1_000L, MeasurementStatus.ACCEPTED, 0.0, 1, 1.5, true)
        e.externalMeasurementListener!!.onProcessed(result)
        now += 2_000_000_000L
        e.poseListener!!.invoke(10L)
        val st = s.state
        assertTrue(st.running)
        assertEquals(3.0, st.wifi.x, 1e-6)
        assertEquals(4.0, st.wifi.y, 1e-6)
        assertTrue(st.wifi.covarianceXx > 0.0)
        assertEquals(1.0, st.fused.x, 0.0)
        assertEquals(0.04, st.fused.covarianceXx, 0.0)
        assertEquals(0.09, st.fused.covarianceYy, 0.0)
        assertEquals(0.5, st.headingRad, 0.0)
        assertEquals(0.1, st.headingSigmaRad, 0.0)
        assertEquals(HeadingAidingState.ALIGNED, st.headingAidingState)
        assertEquals(FusionHealth(1L, 2L, 3L, 4L, 5L), st.health)
        assertEquals(1.5, st.lastRangeInnovation, 0.0)
        assertTrue(st.lastFixInnovation.isNaN())
        assertEquals(2.0, st.secondsSinceLastMeasurement, 1e-9)
        assertEquals(3L, st.rangeCount)
    }

    @Test
    fun markCheckpoint_scoresBothSourcesAndWritesLine() {
        val s = session()
        val out = ByteArrayOutputStream()
        s.setRecorder(SensorRecordingWriter(out, "model", 100))
        s.start()
        emitAll(1_000L)
        assertTrue(s.markCheckpoint("p1"))
        assertFalse(s.markCheckpoint("nope"))
        val st = s.state
        assertEquals(1, st.checkpointWifi.count)
        assertEquals(0.0, st.checkpointWifi.rms, 1e-5)
        assertEquals(1, st.checkpointFused.count)
        // fused is at (1, 2), checkpoint at (3, 4)
        assertEquals(Math.sqrt(8.0), st.checkpointFused.rms, 1e-9)
        assertTrue(out.toString(Charsets.UTF_8.name()).contains("CHECKPOINT,5000000000,p1"))
    }

    @Test
    fun markCheckpoint_whileUnaligned_doesNotShowNorScoreTheFusedPosition() {
        val s = session()
        s.start()
        estimators[0].headingAidingState = HeadingAidingState.UNALIGNED
        emitAll(1_000L)
        assertTrue(s.markCheckpoint("p1"))
        assertFalse(s.state.fused.isAvailable)
        assertEquals(1, s.state.checkpointWifi.count)
        assertEquals(0, s.state.checkpointFused.count)
    }

    @Test
    fun markCheckpoint_oldWifiPosition_isNotScored() {
        val s = session()
        s.start()
        emitAll(now)
        now += 10_000_000_001L
        assertTrue(s.markCheckpoint("p1"))
        assertEquals(0, s.state.checkpointWifi.count)
        assertEquals(1, s.state.checkpointFused.count)
    }

    @Test
    fun markCheckpoint_afterRangesThatCannotBeSolved_scoresTheLastRecentPosition() {
        // found on a phone: with only two access points answering, each range cleared the last position
        val s = session()
        s.start()
        emitAll(now)
        val e = estimators[0]
        val ap = plan.accessPoints[0]
        now += 4_000_000_000L
        source.emit(RttRange(ap.id, 5.0, 0.1, now))
        assertEquals(1, e.fixes.size)
        assertTrue(s.markCheckpoint("p1"))
        assertEquals(1, s.state.checkpointWifi.count)
        assertEquals(0.0, s.state.checkpointWifi.rms, 1e-5)
    }

    @Test
    fun wifiPosition_olderThanTenSeconds_isNotShown() {
        val s = session()
        s.start()
        emitAll(now)
        now += 10_000_000_001L
        estimators[0].poseListener!!.invoke(0L)
        assertFalse(s.state.wifi.isAvailable)
    }

    @Test
    fun startAlignment_isAtTheDeviceHeightUnlessTheAlignmentIsKnown() {
        val alignment = MapAlignment().set(1.0, 2.0, 0.5, 0.1)
        assertEquals(1.2, FusedLocationOptions().startAlignment().height, 0.0)
        val estimated = FusedLocationOptions(alignment = alignment, deviceHeightMeters = 1.4)
        assertEquals(1.4, estimated.startAlignment().height, 0.0)
        assertEquals(1.0, estimated.startAlignment().x, 0.0)
        assertEquals(0.5, estimated.copy(alignmentKnown = true).startAlignment().height, 0.0)
        assertEquals(0.5, alignment.height, 0.0)
    }

    @Test
    fun answeringCount_forgetsTheAccessPointsThatStopAnswering() {
        val s = session()
        s.start()
        emitAll(now)
        estimators[0].poseListener!!.invoke(0L)
        assertEquals(3, s.state.answeringCount)
        now += 3_000_000_001L
        estimators[0].poseListener!!.invoke(1_000_000_000L)
        assertEquals(0, s.state.answeringCount)
    }

    @Test
    fun poses_publishTheStateAtALimitedRate() {
        val s = session()
        s.start()
        var published = 0
        s.stateListener = { published++ }
        // one second at 200 Hz, both ends included, refreshed every 100 ms
        for (i in 0..200) {
            estimators[0].poseListener!!.invoke(i * 5_000_000L)
        }
        assertEquals(11, published)
        assertEquals(200.0, s.state.outputRateHz, 1.0)
    }

    @Test
    fun recording_writesAccessPointsRangesAndFixes() {
        val s = session()
        s.options = FusedLocationOptions(source = FusionSource.FIXES, deviceHeightMeters = 0.0)
        val out = ByteArrayOutputStream()
        s.setRecorder(SensorRecordingWriter(out, "model", 100))
        s.start()
        emitAll(1_000L)
        s.recordSensor("ACCELEROMETER", 500L, floatArrayOf(0f, 0f, 9.8f))
        val lines = out.toString(Charsets.UTF_8.name()).lines()
        assertEquals(3, lines.count { it.startsWith("ACCESS_POINT,") })
        assertEquals(3, lines.count { it.startsWith("RANGE,1000,5000000000,") })
        assertEquals(1, lines.count { it.startsWith("POSITION_FIX,1000,5000000000,0,") })
        assertEquals(1, lines.count { it.startsWith("ACCELEROMETER") || it.contains("ACCELEROMETER") })
        assertEquals(0L, s.recordingErrorCount)
    }

    @Test
    fun recording_writesTheOptionsWhenStartedAndWhenTheyChange() {
        val s = session()
        val out = ByteArrayOutputStream()
        s.setRecorder(SensorRecordingWriter(out, "model", 100))
        now += 1_000L
        s.options = FusedLocationOptions(pedestrian = false)
        val lines = out.toString(Charsets.UTF_8.name()).lines().filter { it.startsWith("OPTION,") }
        assertEquals(20, lines.size)
        assertTrue(lines.contains("OPTION,5000000000,pedestrian,true"))
        // the map frame of the plan, which a replay needs
        assertTrue(lines.contains("OPTION,5000000000,yDown,false"))
        assertTrue(lines.contains("OPTION,5000001000,yDown,false"))
        assertTrue(lines.contains("OPTION,5000000000,deviceHeightMeters,0.0"))
        assertTrue(lines.contains("OPTION,5000001000,pedestrian,false"))
        assertTrue(lines.contains("OPTION,5000001000,source,RANGES"))
        assertEquals(0L, s.recordingErrorCount)
    }

    @Test
    fun recording_nonIncreasingTimestampIsCountedNotThrown() {
        val s = session()
        s.setRecorder(SensorRecordingWriter(ByteArrayOutputStream(), "model", 100))
        s.start()
        emitAll(1_000L)
        emitAll(1_000L)
        // three ranges and their fix
        assertEquals(4L, s.recordingErrorCount)
        s.stop()
        assertEquals(4L, s.state.recordingErrorCount)
    }

    @Test
    fun reset_clearsStateAndRestartsEstimator() {
        val s = session()
        s.start()
        emitAll(1_000L)
        s.markCheckpoint("p1")
        estimators[0].poseListener!!.invoke(1L)
        s.reset()
        assertEquals(1, estimators[0].stopCount)
        assertEquals(2, estimators.size)
        val st = s.state
        assertTrue(st.running)
        assertEquals(0L, st.rangeCount)
        assertEquals(0, st.checkpointFused.count)
        assertFalse(st.wifi.isAvailable)
        assertTrue(st.secondsSinceLastMeasurement.isNaN())
        assertTrue(st.outputRateHz.isNaN())
    }

    @Test
    fun stop_stopsEverythingAndKeepsListenerOwnership() {
        val s = session()
        s.start()
        s.stop()
        assertFalse(s.running)
        assertFalse(source.started)
        assertEquals(1, estimators[0].stopCount)
        assertNotNull(source.listener)
        assertFalse(s.state.running)
    }
}
