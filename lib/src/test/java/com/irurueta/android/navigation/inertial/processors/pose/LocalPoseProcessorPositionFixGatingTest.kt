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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.sqrt

/**
 * Gate, inflation, rate limit per source (also for fixes delivered late) and re-initialisation
 * of the position fixes applied by the built-in updater of [LocalPoseProcessor].
 *
 * The device is at rest at the origin of the start frame with a known identity alignment (no
 * gyroscope is given, so the zero updates do not run): the true position is always zero, and a
 * fix at `n` metres north is an outlier of `n` metres. The position has a standard deviation of
 * 1 m and the fixes 0.5 m per axis, so the 99% gate of 2 degrees of freedom (`d² ≤ 9.21`) accepts
 * an offset of up to about 3 m.
 */
class LocalPoseProcessorPositionFixGatingTest {

    @Test
    fun fix_insideTheGate_isApplied() {
        val processor = processor()

        run(processor, 60, mapOf(51 to 0.5))

        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.inflatedFixCount)
        assertEquals(0, processor.skippedFixCount)
        assertEquals(0, processor.reinitialisationCount)
        assertTrue(north(processor) > 0.1)
        assertTrue(north(processor) < 0.5)
    }

    @Test
    fun fix_20MetresAway_isRejectedAndTheStateIsKept() {
        val processor = processor()

        run(processor, 200, mapOf(51 to 20.0))

        assertEquals(1, processor.rejectedFixCount)
        assertEquals(0, processor.inflatedFixCount)
        assertEquals(0, processor.reinitialisationCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun inflateAction_appliesTheOutlierWithASmallerCorrectionThanThePlainUpdate() {
        val processor = processor(PositionFixGateAction.INFLATE)
        run(processor, 50, emptyMap())
        val covariance = PositionCovariance()
        assertTrue(processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED))
        val variance = covariance.covariance[0]
        val plainCorrection = OUTLIER * variance / (variance + FIX_VARIANCE)

        run(processor, 60, mapOf(51 to OUTLIER), from = 50)

        assertEquals(1, processor.inflatedFixCount)
        assertEquals(0, processor.rejectedFixCount)
        assertTrue(north(processor) > 0.0)
        assertTrue(north(processor) < 0.5 * plainCorrection)
    }

    @Test
    fun minimumInterval_skipsACloseFixAndCountsIt() {
        val processor = processor(minInterval = 5.0)

        // applied at 1 s, skipped 1 s later, applied 6 s after the first one
        run(processor, 400, mapOf(51 to 0.1, 101 to 0.1, 351 to 0.1))

        assertEquals(1, processor.skippedFixCount)
        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)
        assertTrue(north(processor) > 0.0)
    }

    @Test
    fun minimumInterval_ofAFixThatWasSkipped_doesNotMoveThePosition() {
        val processor = processor(minInterval = 5.0)
        run(processor, 60, mapOf(51 to 0.1))
        val applied = north(processor)

        run(processor, 110, mapOf(101 to 0.1), from = 60)

        // the position follows the velocity the first fix gave it; the skipped one adds nothing
        val velocity = DoubleArray(3)
        processor.getVelocity(velocity)
        assertEquals(1, processor.skippedFixCount)
        assertEquals(applied + velocity[0] * 1.0, north(processor), 0.02)
    }

    @Test
    fun minimumInterval_ofAnotherSource_doesNotSkipTheFix() {
        val processor = processor(minInterval = 5.0)

        // two sources 1 s apart are both applied; the first one again 2 s after its own is not
        runFixes(
            processor, 200,
            mapOf(51 to Fix(0.1), 101 to Fix(0.1, OTHER_SOURCE), 151 to Fix(0.1))
        )

        assertEquals(1, processor.skippedFixCount)
        assertEquals(0, processor.rejectedFixCount)
    }

    @Test
    fun minimumInterval_withMoreSourcesThanRemembered_forgetsTheOneAppliedLongestAgo() {
        val processor = processor(minInterval = 5.0)
        val fixes = HashMap<Int, Fix>()
        for (source in 0..REMEMBERED_SOURCES) {
            fixes[51 + 5 * source] = Fix(0.0, source)
        }
        // the first source was forgotten when the ninth arrived, the ninth is remembered
        fixes[111] = Fix(0.0, 0)
        fixes[116] = Fix(0.0, REMEMBERED_SOURCES)

        runFixes(processor, 150, fixes)

        assertEquals(1, processor.skippedFixCount)
        assertEquals(0, processor.rejectedFixCount)
    }

    @Test
    fun lateFix_olderThanTheLastApplied_withNoMinimumInterval_isApplied() {
        val processor = processor()

        // the second fix is delivered 0.2 s after the first but was taken 0.8 s before it
        runFixes(processor, 120, mapOf(101 to Fix(0.0), 111 to Fix(1.0, timestampSample = 60)))

        assertEquals(0, processor.skippedFixCount)
        assertEquals(0, processor.rejectedFixCount)
        assertTrue(north(processor) > 0.2)
    }

    @Test
    fun lateFix_fartherThanTheMinimumIntervalFromTheLastApplied_isApplied() {
        val processor = processor(minInterval = 0.5)

        runFixes(processor, 120, mapOf(101 to Fix(0.0), 111 to Fix(1.0, timestampSample = 60)))

        assertEquals(0, processor.skippedFixCount)
        assertTrue(north(processor) > 0.2)
    }

    @Test
    fun lateFix_closerThanTheMinimumIntervalToTheLastApplied_isSkipped() {
        val processor = processor(minInterval = 5.0)

        runFixes(processor, 120, mapOf(101 to Fix(0.0), 111 to Fix(1.0, timestampSample = 60)))

        assertEquals(1, processor.skippedFixCount)
        assertEquals(0.0, north(processor), 0.05)
    }

    @Test
    fun lateFix_doesNotMoveTheTimeOfTheLastAppliedOneBackwards() {
        val processor = processor(minInterval = 1.5)

        // applied at 2.0 s, then a late one of 1.2 s; 3.0 s is 1.0 s after the latest applied
        runFixes(
            processor, 160,
            mapOf(101 to Fix(0.0), 111 to Fix(0.0, timestampSample = 20), 151 to Fix(0.0))
        )

        assertEquals(1, processor.skippedFixCount)
    }

    @Test
    fun inflateAction_doesNotCountTowardTheReinitialisation() {
        val processor = processor(PositionFixGateAction.INFLATE, reinitialisationCount = 2)

        run(processor, 200, mapOf(51 to OUTLIER, 101 to 3 * OUTLIER, 151 to 6 * OUTLIER))

        assertEquals(3, processor.inflatedFixCount)
        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)
    }

    @Test
    fun consecutiveOutliers_atAConstantOffset_reinitialiseWithoutLosingTheVelocity() {
        val processor = processor(reinitialisationCount = 3)
        val before = DoubleArray(3)
        val after = DoubleArray(3)

        run(processor, 151, mapOf(51 to OUTLIER, 101 to OUTLIER))
        assertTrue(processor.getVelocityStandardDeviations(before))
        run(processor, 152, mapOf(151 to OUTLIER), from = 151)

        // the innovation did not grow during the run: the velocity is not what moved the position,
        // and its standard deviation only grows by the process noise of one sample
        assertEquals(1, processor.reinitialisationCount)
        assertTrue(processor.getVelocityStandardDeviations(after))
        assertEquals(before[0], after[0], 0.03)
        assertEquals(before[1], after[1], 0.03)
    }

    @Test
    fun consecutiveOutliers_thatMoveAway_reinitialiseWithTheVelocityErrorThatExplainsThem() {
        val processor = processor(reinitialisationCount = 3)
        val before = DoubleArray(3)
        val after = DoubleArray(3)

        run(processor, 151, mapOf(51 to OUTLIER, 101 to 2 * OUTLIER))
        assertTrue(processor.getVelocityStandardDeviations(before))
        run(processor, 152, mapOf(151 to 3 * OUTLIER), from = 151)

        // the innovation grew 40 m in the 2 s between the first and the last fix of the run
        assertEquals(1, processor.reinitialisationCount)
        assertEquals(3 * OUTLIER, north(processor), 1e-6)
        assertTrue(processor.getVelocityStandardDeviations(after))
        val expected = 2 * OUTLIER / 2.0
        assertEquals(sqrt(before[0] * before[0] + expected * expected), after[0], 0.05)
        assertEquals(sqrt(before[1] * before[1] + expected * expected), after[1], 0.05)
        // a 2D fix does not replace the down axis
        assertEquals(before[2], after[2], 0.03)
    }

    @Test
    fun consecutiveOutliers_reinitialiseThePositionFromTheFix() {
        val processor = processor(reinitialisationCount = 3)
        val covariance = PositionCovariance()

        run(processor, 156, mapOf(51 to OUTLIER, 101 to OUTLIER, 151 to OUTLIER))

        assertEquals(2, processor.rejectedFixCount)
        assertEquals(1, processor.reinitialisationCount)
        assertEquals(OUTLIER, north(processor), 1e-6)
        assertTrue(processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED))
        // the position block is the noise of the fix: 0.25 m² plus a few samples of process noise
        assertEquals(FIX_VARIANCE, covariance.covariance[0], 0.05)
        assertEquals(FIX_VARIANCE, covariance.covariance[4], 0.05)
        assertEquals(0.0, covariance.covariance[1], 1e-6)
    }

    @Test
    fun consecutiveOutliers_withCountZero_neverReinitialise() {
        val processor = processor(reinitialisationCount = 0)
        val fixes = HashMap<Int, Double>()
        for (i in 1..5) {
            // far enough to stay outside the gate while the covariance grows without fixes
            fixes[50 * i + 1] = 5 * OUTLIER
        }

        run(processor, 300, fixes)

        assertEquals(5, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun fixInsideTheGate_resetsTheConsecutiveCount() {
        val processor = processor(reinitialisationCount = 3)

        run(
            processor, 300,
            mapOf(51 to OUTLIER, 101 to OUTLIER, 151 to 0.0, 201 to OUTLIER, 251 to OUTLIER)
        )

        assertEquals(4, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)
    }

    @Test
    fun fixesOfAnotherSource_thatAreApplied_endTheRunOfTheRejectedOne() {
        val processor = processor(reinitialisationCount = 3)

        // a source that is persistently wrong must not replace the position while another one
        // is applied and tracks it
        runFixes(
            processor, 156,
            mapOf(
                51 to Fix(OUTLIER),
                76 to Fix(0.0, OTHER_SOURCE),
                101 to Fix(OUTLIER),
                126 to Fix(0.0, OTHER_SOURCE),
                151 to Fix(OUTLIER)
            )
        )

        assertEquals(2, processor.appliedFixCount)
        assertEquals(3, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)
        assertEquals(0.0, north(processor), 0.5)
    }

    @Test
    fun rejectedFixesOfTwoSources_doNotAddUpToOneRun() {
        val processor = processor(reinitialisationCount = 3)

        runFixes(
            processor, 140,
            mapOf(
                51 to Fix(OUTLIER),
                76 to Fix(-OUTLIER, OTHER_SOURCE),
                101 to Fix(OUTLIER),
                126 to Fix(-OUTLIER, OTHER_SOURCE)
            )
        )

        assertEquals(4, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)

        // the third rejection of the first source completes its own run
        runFixes(processor, 156, mapOf(151 to Fix(OUTLIER)), from = 140)

        assertEquals(1, processor.reinitialisationCount)
        assertEquals(OUTLIER, north(processor), 1e-6)
    }

    @Test
    fun reinitialisation_endsTheRunOfEverySource() {
        val processor = processor(reinitialisationCount = 3)

        runFixes(
            processor, 300,
            mapOf(
                51 to Fix(OUTLIER, OTHER_SOURCE),
                61 to Fix(OUTLIER, OTHER_SOURCE),
                101 to Fix(OUTLIER),
                111 to Fix(OUTLIER),
                151 to Fix(OUTLIER),
                // would be the third of its run had it survived
                201 to Fix(-OUTLIER, OTHER_SOURCE)
            )
        )

        assertEquals(5, processor.rejectedFixCount)
        assertEquals(1, processor.reinitialisationCount)
    }

    @Test
    fun runsOfRejections_withMoreSourcesThanTracked_forgetTheOneRejectedLongestAgo() {
        val processor = processor(reinitialisationCount = 3)
        val fixes = HashMap<Int, Fix>()
        fixes[51] = Fix(OUTLIER, 0)
        fixes[56] = Fix(OUTLIER, 0)
        // the ninth source takes the place of the first one, which was rejected longest ago
        for (source in 1..REMEMBERED_SOURCES) {
            fixes[56 + 5 * source] = Fix(OUTLIER, source)
        }
        fixes[101] = Fix(OUTLIER, 0)

        runFixes(processor, 110, fixes)

        assertEquals(11, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)

        // the run of the ninth source was kept
        runFixes(
            processor, 130,
            mapOf(111 to Fix(OUTLIER, REMEMBERED_SOURCES), 121 to Fix(OUTLIER, REMEMBERED_SOURCES)),
            from = 110
        )

        assertEquals(1, processor.reinitialisationCount)
    }

    @Test
    fun fixWhileUnaligned_isNeverGated() {
        val processor = processor(
            minInterval = 5.0,
            reinitialisationCount = 1,
            headingAiding = HeadingAidingSettings()
        )

        run(processor, 200, mapOf(51 to OUTLIER, 101 to OUTLIER))

        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.inflatedFixCount)
        assertEquals(0, processor.skippedFixCount)
        assertEquals(0, processor.reinitialisationCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun updaterOfTheCaller_isNotGated() {
        val processor = processor(minInterval = 5.0, reinitialisationCount = 1)
        var calls = 0
        processor.externalMeasurementUpdater = ExternalMeasurementUpdater { _, _, _, _ ->
            calls++
            true
        }

        run(processor, 200, mapOf(51 to OUTLIER, 101 to OUTLIER))

        assertEquals(2, calls)
        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.inflatedFixCount)
        assertEquals(0, processor.skippedFixCount)
        assertEquals(0, processor.reinitialisationCount)
    }

    @Test
    fun reset_clearsTheCountersAndTheConsecutiveCount() {
        val processor = processor(minInterval = 0.5, reinitialisationCount = 3)
        run(processor, 200, mapOf(51 to 0.1, 61 to 0.1, 101 to OUTLIER, 151 to OUTLIER))
        assertEquals(2, processor.rejectedFixCount)
        assertEquals(1, processor.skippedFixCount)

        processor.reset()

        assertEquals(0, processor.rejectedFixCount)
        assertEquals(0, processor.inflatedFixCount)
        assertEquals(0, processor.skippedFixCount)
        assertEquals(0, processor.reinitialisationCount)

        // had the consecutive count survived, the second outlier would reinitialise
        run(processor, 200, mapOf(51 to OUTLIER, 101 to OUTLIER))
        assertEquals(2, processor.rejectedFixCount)
        assertEquals(0, processor.reinitialisationCount)
    }

    @Test
    fun reinitialisationListener_isNotifiedOnceWithTheChangeOfThePosition() {
        val processor = processor(reinitialisationCount = 3)
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events

        run(processor, 156, mapOf(51 to OUTLIER, 101 to OUTLIER, 151 to OUTLIER))

        assertEquals(1, events.positions.size)
        val event = events.positions.single()
        assertEquals(timestamp(151), event[0].toLong())
        assertEquals(SOURCE, event[1].toInt())
        assertEquals(0, event[2].toInt())
        assertEquals(OUTLIER, event[3].toDouble(), 1e-6)
        assertEquals(0.0, event[4].toDouble(), 1e-6)
        assertEquals(0.0, event[5].toDouble(), 0.0)
        assertTrue(events.ranges.isEmpty())
    }

    private fun processor(
        action: PositionFixGateAction = PositionFixGateAction.REJECT,
        minInterval: Double = 0.0,
        reinitialisationCount: Int = 5,
        headingAiding: HeadingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
    ) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(
            initialPositionStandardDeviation = 1.0,
            positionFixGateAction = action,
            positionFixReinitialisationCount = reinitialisationCount,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = minInterval
        ),
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = headingAiding
    )

    /**
     * Feeds the samples `from` (inclusive) to `to` (exclusive) of a device at rest. A fix of the
     * map `fixes[i]` metres north of the origin is submitted right before sample `i` with the
     * time of sample `i - 1`.
     */
    private fun run(
        processor: LocalPoseProcessor,
        to: Int,
        fixes: Map<Int, Double>,
        from: Int = 0
    ) = runFixes(processor, to, fixes.mapValues { Fix(it.value) }, from)

    /**
     * Same as [run] with the source of each fix and, for a fix delivered late, the sample whose
     * time it carries.
     */
    private fun runFixes(
        processor: LocalPoseProcessor,
        to: Int,
        fixes: Map<Int, Fix>,
        from: Int = 0
    ) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = AccelerometerSensorMeasurement(
            ax = 0.0f,
            ay = 0.0f,
            az = -LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.NED
        )
        val mapFrame = MapFrame()
        val covariance = covarianceMatrix(
            FIX_VARIANCE, 0.0, 0.0,
            0.0, FIX_VARIANCE, 0.0,
            0.0, 0.0, 1e-4
        )
        val position = DoubleArray(3)
        for (index in from until to) {
            val fix = fixes[index]
            if (fix != null) {
                mapFrame.localNedToMap(fix.north, 0.0, 0.0, processor.mapAlignment, position)
                val measurement = PositionFixMeasurement()
                measurement.set(
                    timestamp(fix.timestampSample ?: (index - 1)), fix.source, position[0],
                    position[1], Double.NaN, covariance
                )
                assertTrue(processor.enqueue(measurement))
            }
            processor.process(attitude, accelerometer, timestamp(index))
        }
    }

    private fun north(processor: LocalPoseProcessor): Double {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        return displacement[0]
    }

    private fun timestamp(index: Int) = START + index * INTERVAL

    /**
     * A fix to submit.
     *
     * @property north offset north of the origin, in metres.
     * @property source identifier of its source.
     * @property timestampSample sample whose time the fix carries, or `null` for the sample
     * before the one it is submitted at.
     */
    private class Fix(
        val north: Double,
        val source: Int = SOURCE,
        val timestampSample: Int? = null
    )

    private companion object {
        const val START = 1_000_000_000L
        const val INTERVAL = 20_000_000L
        const val SOURCE = 7
        const val OTHER_SOURCE = 8

        /**
         * Number of sources whose last applied fix the processor remembers, and whose run of
         * rejections it tracks.
         */
        const val REMEMBERED_SOURCES = 8
        const val FIX_VARIANCE = 0.25
        const val OUTLIER = 20.0
    }
}
