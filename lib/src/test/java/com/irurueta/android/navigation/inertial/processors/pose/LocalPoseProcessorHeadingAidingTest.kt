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
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition.HistoricCovarianceSource
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionVelocityConverter
import com.irurueta.navigation.inertial.RadiiOfCurvature
import com.irurueta.navigation.inertial.estimators.RadiiOfCurvatureEstimator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory
import java.util.Random
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Heading aiding of [LocalPoseProcessor] with a synthetic walk whose truth is known exactly.
 *
 * The walk ([Walk]) is fed with the identity attitude, so the local NED frame of the processor is
 * the true one and its heading is north: the unknown of every test is the pose of that frame in
 * the map (the true [MapAlignment]), from which the position fixes are made. Samples come at
 * 50 Hz and a fix every second, delivered 0.1 s after its time. The device walks north at 1.5 m/s,
 * so consecutive fixes are 1.5 m apart and the 8 m of the default
 * [HeadingAidingSettings.initDistanceMeters] are reached with the seventh fix (six chords, 9 m),
 * which is delivered at sample 355.
 *
 * Samples are given without a gyroscope measurement unless a test is about the zero updates, so
 * that the stationarity detector does not run and the only corrections are those of the fixes.
 */
class LocalPoseProcessorHeadingAidingTest {

    @Test
    fun constructor_withHeadingAidingButMissingRequiredSettings_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseProcessor(
                filterSettings = FIX_SETTINGS,
                headingAidingSettings = HeadingAidingSettings()
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseProcessor(
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = HeadingAidingSettings()
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseProcessor(headingAidingSettings = HeadingAidingSettings())
        }
    }

    @Test
    fun constructor_withHeadingAiding_startsUnalignedWithNoCorrection() {
        val settings = HeadingAidingSettings()
        val processor = aidedProcessor(settings)

        assertSame(settings, processor.headingAidingSettings)
        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertTrue(processor.mapYawStandardDeviation.isNaN())
        assertEquals(0.0, processor.headingCorrectionRad, 0.0)
    }

    @Test
    fun nullSettings_onAStreamWithRestsAndFixes_isBitIdenticalToAProcessorBuiltWithoutThem() {
        val walk = Walk()
        val alignment = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val without = LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = FIX_SETTINGS,
            externalSettings = ExternalMeasurementSettings()
        )
        val withNull = LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = FIX_SETTINGS,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = null
        )
        assertNull(without.headingAidingSettings)
        assertNull(withNull.headingAidingSettings)
        val fixes = fixes(walk, MapFrame(), alignment)
        val resultsWithout = collect(without)
        val resultsWithNull = collect(withNull)

        // the gyroscope is given, so the stationarity detector and the zero updates run too
        run(without, walk, fixes, gyroscope = true)
        run(withNull, walk, fixes, gyroscope = true)

        assertEquals(snapshot(without), snapshot(withNull))
        assertEquals(resultsWithout.size, resultsWithNull.size)
        assertTrue(resultsWithout.isNotEmpty())
        for (i in resultsWithout.indices) {
            assertEquals(
                resultsWithout[i].innovation.toList(),
                resultsWithNull[i].innovation.toList()
            )
            assertFalse(resultsWithNull[i].updateApplied)
        }
        assertEquals(HeadingAidingState.UNALIGNED, withNull.headingAidingState)
        assertTrue(withNull.mapYawStandardDeviation.isNaN())
        // the alignment is only an input: nothing wrote into it
        assertEquals(0.0, withNull.mapAlignment.yawRad, 0.0)
    }

    @Test
    fun walk_fromAnyYawAndAxisConvention_alignsAtTheSeventhFixWithinTheReportedSigma() {
        val walk = Walk()
        var seed = 11L
        for (yawDegrees in doubleArrayOf(0.0, 90.0, 179.0, -135.0)) {
            for (yDown in booleanArrayOf(false, true)) {
                val mapFrame = MapFrame(yDown = yDown)
                val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(yawDegrees))
                val processor = aidedProcessor()
                processor.mapFrame = mapFrame
                val fixes = fixes(walk, mapFrame, truth, seed = seed++)
                val results = collect(processor)
                var alignedAt = -1
                var fixesBefore = -1
                var headingVarianceBefore = 0.0
                val attitude = AttitudeCovariance()
                val mapPosition = DoubleArray(3)
                val trueMapPosition = DoubleArray(3)

                run(processor, walk, fixes, to = ALIGNED_AT + 1) { index ->
                    if (alignedAt < 0) {
                        if (processor.headingAidingState == HeadingAidingState.ALIGNED) {
                            alignedAt = index
                            fixesBefore = results.size
                        } else {
                            assertTrue(processor.mapYawStandardDeviation.isNaN())
                            assertTrue(processor.getFilterAttitudeCovariance(attitude))
                            headingVarianceBefore = attitude.covariance[HEADING_VARIANCE]
                        }
                    }
                }

                // six fixes (7.5 m) are not enough: the seventh gives 9 m and a small sigma
                assertEquals(ALIGNED_AT, alignedAt)
                assertEquals(FIXES_TO_ALIGN, fixesBefore)
                // no fix changed the nominal state, the one that aligned included
                assertTrue(results.none { it.updateApplied })
                val sigma = processor.mapYawStandardDeviation
                // the heading variance the filter had (one sample earlier) plus that of the fit
                assertEquals(hypot(sqrt(headingVarianceBefore), FIT_YAW_SIGMA), sigma, 1e-3)
                val yawError = wrap(processor.mapAlignment.yawRad - truth.yawRad)
                assertTrue(
                    "yaw $yawDegrees yDown $yDown: error $yawError sigma $sigma",
                    abs(yawError) <= 3.0 * sigma
                )
                processor.getMapPosition(mapPosition)
                mapFrame.localNedToMap(
                    walk.north[ALIGNED_AT], walk.east[ALIGNED_AT], 0.0, truth, trueMapPosition
                )
                val positionError = hypot(
                    mapPosition[0] - trueMapPosition[0], mapPosition[1] - trueMapPosition[1]
                )
                assertTrue(
                    "yaw $yawDegrees yDown $yDown: error $positionError",
                    positionError <= 3.0 * processor.positionStandardDeviation
                )
                // a 2D fix leaves the height of the alignment as it was
                assertEquals(0.0, processor.mapAlignment.height, 0.0)
                assertEquals(0.0, processor.headingCorrectionRad, 0.0)
            }
        }
    }

    @Test
    fun walk_withEnoughDistanceButATooUncertainYaw_staysUnaligned() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(90.0))
        // the walk is far longer than the distance, the predicted sigma never gets this small
        val processor = aidedProcessor(
            HeadingAidingSettings(maxInitialYawStandardDeviationRad = 1e-4)
        )
        val results = collect(processor)

        run(processor, walk, fixes(walk, MapFrame(), truth))

        assertUnaligned(processor, results)
    }

    @Test
    fun walk_withASmallYawSigmaButNotEnoughDistance_staysUnaligned() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(90.0))
        // the sigma of the fit is far below the default limit, the distance is never reached
        val processor = aidedProcessor(HeadingAidingSettings(initDistanceMeters = 1e3))
        val results = collect(processor)

        run(processor, walk, fixes(walk, MapFrame(), truth))

        assertUnaligned(processor, results)
    }

    @Test
    fun threeDimensionalFixes_setTheHeightOfTheAlignment() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, DEVICE_HEIGHT, Math.toRadians(30.0))
        val processor = aidedProcessor()

        run(processor, walk, fixes(walk, MapFrame(), truth, height = true), to = ALIGNED_AT + 1)

        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        // the device stays at the height of the start, where the fixes put it
        assertEquals(DEVICE_HEIGHT, processor.mapAlignment.height, 1e-4)
    }

    @Test
    fun fixAfterAlignment_changesTheHeadingCorrectionAndTheMapHeading() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val processor = aidedProcessor()
        val fixes = fixes(walk, MapFrame(), truth)
        val results = collect(processor)

        run(processor, walk, fixes, to = NEXT_FIX_AT)
        val estimatedYaw = processor.mapAlignment.yawRad
        val sigmaAtAlignment = processor.mapYawStandardDeviation
        val errorAtAlignment = abs(wrap(processor.getMapHeading() - truth.yawRad))

        // between the alignment and the next fix nothing turns the heading
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertEquals(0.0, processor.headingCorrectionRad, 0.0)
        assertEquals(wrap(estimatedYaw), processor.getMapHeading(), 1e-12)

        run(processor, walk, fixes, from = NEXT_FIX_AT, to = NEXT_FIX_AT + 1)
        val correction = processor.headingCorrectionRad

        assertTrue(results.last().updateApplied)
        assertNotEquals(0.0, correction, 0.0)
        // the device heads north in its local frame, turned by the correction
        assertEquals(wrap(estimatedYaw - correction), processor.getMapHeading(), 1e-12)
        // the alignment itself is written once
        assertEquals(estimatedYaw, processor.mapAlignment.yawRad, 0.0)

        run(processor, walk, fixes, from = NEXT_FIX_AT + 1)

        // the heading error is inside what is reported, and the heading is better known than
        // that of a processor that received no fix after the alignment
        val unaided = aidedProcessor()
        run(unaided, walk, fixes.filter { it.deliveryIndex <= ALIGNED_AT })
        assertEquals(HeadingAidingState.ALIGNED, unaided.headingAidingState)
        assertEquals(sigmaAtAlignment, hypot(INITIAL_ATTITUDE_SIGMA, FIT_YAW_SIGMA), 0.05)
        val sigma = processor.mapYawStandardDeviation
        val error = abs(wrap(processor.getMapHeading() - truth.yawRad))
        assertTrue(
            "sigma $sigma unaided ${unaided.mapYawStandardDeviation}",
            sigma < 0.75 * unaided.mapYawStandardDeviation
        )
        assertTrue("error $error sigma $sigma", error <= 3.0 * sigma)
        assertEquals(estimatedYaw, processor.mapAlignment.yawRad, 0.0)
        assertEquals(0, processor.filterFaultCount)
    }

    @Test
    fun yawErrorOfTheAlignment_withAccurateFixes_isCorrectedThroughTheAttitudeAfterTheTurn() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        for (yDown in booleanArrayOf(false, true)) {
            for (yawError in doubleArrayOf(LARGE_YAW_ERROR, -LARGE_YAW_ERROR)) {
                val mapFrame = MapFrame(yDown = yDown)
                val given = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, truth.yawRad + yawError)
                val processor = knownAlignmentProcessor(given)
                processor.mapFrame = mapFrame
                val fixes = fixes(walk, mapFrame, truth, sigma = ACCURATE_FIX_SIGMA)
                val mapPosition = DoubleArray(3)
                val trueMapPosition = DoubleArray(3)
                val last = walk.size - 1
                // the map heading of a device that heads north in its true local frame
                val trueHeading = mapFrame.localNedToMapHeading(0.0, truth)

                run(processor, walk, fixes)

                // the error of the yaw went to the attitude correction, with its sign: the
                // alignment is as given and the map heading is the true one
                assertEquals(truth.yawRad + yawError, given.yawRad, 0.0)
                assertEquals(yawError, processor.headingCorrectionRad, HEADING_TOLERANCE)
                val error = wrap(processor.getMapHeading() - trueHeading)
                assertEquals("yDown $yDown error $yawError", 0.0, error, HEADING_TOLERANCE)
                assertTrue(abs(error) <= 3.0 * processor.mapYawStandardDeviation)
                processor.getMapPosition(mapPosition)
                mapFrame.localNedToMap(
                    walk.north[last], walk.east[last], 0.0, truth, trueMapPosition
                )
                assertEquals(trueMapPosition[0], mapPosition[0], POSITION_TOLERANCE)
                assertEquals(trueMapPosition[1], mapPosition[1], POSITION_TOLERANCE)
                assertEquals(0, processor.filterFaultCount)
            }
        }
    }

    @Test
    fun ranges_areIgnoredByTheBuiltInUpdater() {
        val walk = Walk()
        val processor = knownAlignmentProcessor(MapAlignment())
        val results = collect(processor)
        run(processor, walk, emptyList(), to = 60)
        val before = snapshot(processor)
        val range = RangeMeasurement()
        range.set(timestamp(55), 3, 4.0, 0.1, 20.0, 0.0, 0.0)

        assertTrue(processor.enqueue(range))
        processor.processPendingMeasurements(timestamp(59))

        assertEquals(ExternalMeasurementKind.RANGE, results.single().kind)
        assertFalse(results.single().updateApplied)
        assertEquals(before, snapshot(processor))
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
    }

    @Test
    fun userUpdaterThatAppliesTheMeasurement_takesPrecedenceOverTheBuiltInOne() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(90.0))
        val processor = aidedProcessor()
        val fixes = fixes(walk, MapFrame(), truth)
        var calls = 0
        processor.externalMeasurementUpdater = ExternalMeasurementUpdater { _, _, _, _ ->
            calls++
            true
        }
        val results = collect(processor)

        run(processor, walk, fixes)

        assertEquals(fixes.size, calls)
        assertTrue(results.all { it.updateApplied })
        // the built-in updater never saw a fix: nothing was stored and nothing aligned
        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertEquals(0.0, processor.mapAlignment.yawRad, 0.0)
    }

    @Test
    fun userUpdaterThatDoesNotApplyTheMeasurement_leavesItToTheBuiltInOne() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(90.0))
        val processor = aidedProcessor()
        val fixes = fixes(walk, MapFrame(), truth)
        var calls = 0
        processor.externalMeasurementUpdater = ExternalMeasurementUpdater { _, _, _, _ ->
            calls++
            false
        }
        val results = collect(processor)

        run(processor, walk, fixes)

        assertEquals(fixes.size, calls)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        // every fix after the one that aligned was applied by the built-in updater
        assertEquals(fixes.size - FIXES_TO_ALIGN, results.count { it.updateApplied })
    }

    @Test
    fun alignedWithoutFixes_isLostAfterTheTimeoutAndAlignedAgainWithTheNextFix() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        val given = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, truth.yawRad + KNOWN_YAW_ERROR)
        val processor = knownAlignmentProcessor(
            given, HeadingAidingSettings(alignmentKnown = true, aidingTimeoutSeconds = 2.0)
        )
        // fixes at 4 s and later only: the first one arrives when the aiding is already lost
        val fixes = fixes(walk, MapFrame(), truth).filter { it.takenIndex >= 4 * FIX_PERIOD }
        val results = collect(processor)
        val timeout = 2 * FIX_PERIOD

        run(processor, walk, fixes, to = timeout + 1)
        // exactly the timeout after the first sample is not yet beyond it
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        val sigmaAligned = processor.mapYawStandardDeviation

        run(processor, walk, fixes, from = timeout + 1, to = timeout + 2)
        assertEquals(HeadingAidingState.LOST, processor.headingAidingState)

        val firstDelivery = fixes.first().deliveryIndex
        run(processor, walk, fixes, from = timeout + 2, to = firstDelivery)
        assertEquals(HeadingAidingState.LOST, processor.headingAidingState)
        // heading is a consider state: its variance only grows
        assertTrue(processor.mapYawStandardDeviation > sigmaAligned)
        assertTrue(results.isEmpty())

        // the fix that ends the loss corrects the position, not the heading
        run(processor, walk, fixes, from = firstDelivery, to = firstDelivery + 1)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertTrue(results.single().updateApplied)
        assertEquals(0.0, processor.headingCorrectionRad, 0.0)

        // the next one, already aligned, corrects the heading too
        val secondDelivery = fixes[1].deliveryIndex
        run(processor, walk, fixes, from = firstDelivery + 1, to = secondDelivery + 1)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertNotEquals(0.0, processor.headingCorrectionRad, 0.0)
    }

    @Test
    fun zeroUpdatesAtRest_applyNoRotationAboutTheDownAxisInAnyState() {
        val states = listOf(
            HeadingAidingState.UNALIGNED to HeadingAidingSettings(),
            HeadingAidingState.ALIGNED to HeadingAidingSettings(alignmentKnown = true),
            HeadingAidingState.LOST to HeadingAidingSettings(
                alignmentKnown = true, aidingTimeoutSeconds = 0.5
            )
        )
        for ((expectedState, settings) in states) {
            // a north acceleration correlates the heading error with the east velocity error,
            // and the east velocity is not zero when the rest begins: a gain on the heading
            // would turn it at the first zero update
            val processor = LocalPoseProcessor(
                initialVelocity = NEDVelocity(0.0, 0.05, 0.0),
                filterSettings = FIX_SETTINGS,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = settings
            )
            val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
            val gyroscope = gyroscope()
            val moving = accelerometer(0.4f, 0.0f)
            val resting = accelerometer(0.0f, 0.0f)
            val before = AttitudeCovariance()
            val after = AttitudeCovariance()
            val increment = Quaternion()
            var largestDown = 0.0
            var largestTilt = 0.0
            var stationarySamples = 0
            var correctionWhenRestBegan = Double.NaN

            for (index in 0 until REST_TEST_SAMPLES) {
                assertTrue(processor.getFilterAttitudeCovariance(before))
                if (index < MOTION_SAMPLES) {
                    // without gyroscope the detector does not run: no zero update while moving
                    processor.process(attitude, moving, timestamp(index))
                } else {
                    processor.process(attitude, resting, gyroscope, timestamp(index))
                }
                assertTrue(processor.getFilterAttitudeCovariance(after))
                if (processor.isStationary) {
                    if (stationarySamples == 0) {
                        correctionWhenRestBegan = processor.headingCorrectionRad
                        // what a heading gain would have used: speed left by the motion
                        assertTrue(speed(processor) > 0.0)
                    }
                    stationarySamples++
                    // rotation applied to the correction by this sample: after ⊗ before⁻¹ (the
                    // injected attitude is the identity, so the attitude is the correction)
                    Quaternion.product(
                        after.attitude, before.attitude.conjugateAndReturnNew(), increment
                    )
                    largestDown = maxOf(largestDown, abs(increment.d))
                    largestTilt = maxOf(largestTilt, abs(increment.b), abs(increment.c))
                }
            }
            assertEquals(expectedState, processor.headingAidingState)
            assertTrue("$expectedState: no rest detected", stationarySamples > FIX_PERIOD)
            // the zero updates did work: the tilt was corrected and the device was stopped
            assertTrue("$expectedState: tilt $largestTilt", largestTilt > 1e-4)
            assertTrue("$expectedState: speed ${speed(processor)}", speed(processor) < 0.01)
            // none of their rotations has a component about the down axis: what is left is the
            // product of two tilt corrections about different axes, of second order
            assertTrue(
                "$expectedState: down $largestDown tilt $largestTilt",
                largestDown <= largestTilt * largestTilt
            )
            val drift = abs(processor.headingCorrectionRad - correctionWhenRestBegan)
            assertTrue("$expectedState: heading moved $drift", drift <= largestTilt * largestTilt)
            assertTrue("$expectedState: heading moved $drift", drift < HEADING_REST_TOLERANCE)
        }
    }

    @Test
    fun alignmentKnown_startsAlignedAndAddsItsUncertaintyAtTheFirstSample() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        val given = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, truth.yawRad + KNOWN_YAW_ERROR)
        val settings = HeadingAidingSettings(alignmentKnown = true)
        val processor = knownAlignmentProcessor(given, settings)
        val fixes = fixes(walk, MapFrame(), truth)
        val results = collect(processor)
        val deviations = DoubleArray(3)

        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertEquals(INITIAL_ATTITUDE_SIGMA, processor.mapYawStandardDeviation, 1e-12)

        run(processor, walk, fixes, to = 1)

        assertEquals(
            hypot(INITIAL_ATTITUDE_SIGMA, settings.knownYawStandardDeviationRad),
            processor.mapYawStandardDeviation,
            1e-12
        )
        assertTrue(processor.getPositionStandardDeviations(deviations))
        val expected = hypot(
            PoseFilterSettings().initialPositionStandardDeviation,
            settings.knownPositionStandardDeviationMeters
        )
        assertEquals(expected, deviations[0], 1e-12)
        assertEquals(expected, deviations[1], 1e-12)
        assertEquals(PoseFilterSettings().initialPositionStandardDeviation, deviations[2], 1e-12)

        run(processor, walk, fixes, from = 1)

        // every fix is an update from the first one, and the alignment of the caller is kept
        assertEquals(fixes.size, results.size)
        assertTrue(results.all { it.updateApplied })
        assertSame(given, processor.mapAlignment)
        assertEquals(truth.yawRad + KNOWN_YAW_ERROR, given.yawRad, 0.0)
        assertEquals(TRUE_X, given.x, 0.0)
        // the heading error of the given alignment was corrected through the attitude
        val error = abs(wrap(processor.getMapHeading() - truth.yawRad))
        assertTrue("error $error", error <= 3.0 * processor.mapYawStandardDeviation)

        processor.reset()

        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertEquals(0.0, processor.headingCorrectionRad, 0.0)
        assertSame(given, processor.mapAlignment)
        assertEquals(truth.yawRad + KNOWN_YAW_ERROR, given.yawRad, 0.0)
    }

    @Test
    fun magneticHeading_withAGeoReference_alignsAtTheFirstFixWithTheTrueNorthYaw() {
        val walk = Walk()
        for (yDown in booleanArrayOf(false, true)) {
            val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, NORTH_ANGLE_DEGREES)
            val mapFrame = MapFrame(yDown = yDown, geoReference = geoReference)
            val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, geoReference.trueNorthYawRad)
            val settings = HeadingAidingSettings(useMagneticHeading = true)
            val processor = aidedProcessor(settings)
            processor.mapFrame = mapFrame
            val fixes = fixes(walk, mapFrame, truth)
            val first = fixes.first()
            val results = collect(processor)
            val position = DoubleArray(3)

            run(processor, walk, fixes, to = first.deliveryIndex)
            assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)

            run(processor, walk, fixes, from = first.deliveryIndex, to = first.deliveryIndex + 1)

            assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
            assertFalse(results.single().updateApplied)
            val alignment = processor.mapAlignment
            assertEquals(geoReference.trueNorthYawRad, alignment.yawRad, 0.0)
            // a = fix − R p̂: the position at the time of the fix falls on the fix
            mapFrame.localNedToMap(
                walk.north[first.takenIndex], walk.east[first.takenIndex], 0.0, alignment, position
            )
            assertEquals(first.measurement.x, position[0], 1e-6)
            assertEquals(first.measurement.y, position[1], 1e-6)
            assertEquals(
                hypot(INITIAL_ATTITUDE_SIGMA, settings.magneticHeadingStandardDeviationRad),
                processor.mapYawStandardDeviation,
                2e-3
            )

            run(processor, walk, fixes, from = first.deliveryIndex + 1)

            assertEquals(fixes.size - 1, results.count { it.updateApplied })
            assertEquals(geoReference.trueNorthYawRad, processor.mapAlignment.yawRad, 0.0)
        }
    }

    @Test
    fun magneticHeading_withoutAGeoReference_usesTheCoarseInitialisation() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-60.0))
        val processor = aidedProcessor(HeadingAidingSettings(useMagneticHeading = true))
        val fixes = fixes(walk, MapFrame(), truth)

        run(processor, walk, fixes, to = ALIGNED_AT)
        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)

        run(processor, walk, fixes, from = ALIGNED_AT, to = ALIGNED_AT + 1)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertEquals(truth.yawRad, processor.mapAlignment.yawRad, 0.5)
    }

    @Test
    fun estimateHeadingDrift_removesTheVerticalDriftOnlyWhileAligned() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        val changes = DoubleArray(2)
        val biases = DoubleArray(2)
        for ((slot, estimate) in booleanArrayOf(false, true).withIndex()) {
            val given = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, truth.yawRad + KNOWN_YAW_ERROR)
            val processor = knownAlignmentProcessor(
                given,
                HeadingAidingSettings(alignmentKnown = true, estimateHeadingDrift = estimate)
            )
            val fixes = fixes(walk, MapFrame(), truth)
            val bias = DoubleArray(3)

            // up to just after a fix, then the samples until the one before the next fix
            run(processor, walk, fixes, to = NEXT_FIX_AT + 1)
            val afterFix = processor.headingCorrectionRad
            processor.getGyroscopeBias(bias)
            run(processor, walk, fixes, from = NEXT_FIX_AT + 1, to = NEXT_FIX_AT + FIX_PERIOD)

            assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
            changes[slot] = processor.headingCorrectionRad - afterFix
            biases[slot] = bias[2]
        }
        // the fixes gave a vertical drift estimate in both cases
        assertTrue(abs(biases[0]) > 0.0)
        assertTrue(abs(biases[1]) > 0.0)
        // applied: the correction turns at −b_g,down between two fixes (the attitude is level)
        val elapsed = (FIX_PERIOD - 1) * INTERVAL_SECONDS
        // (the tilt of the correction brings in a little of the horizontal drift estimates)
        assertEquals(-biases[1] * elapsed, changes[1], 0.1 * abs(biases[1] * elapsed))
        // not applied: the correction stays, up to the second-order twist of the tilt drift
        assertTrue(
            "off ${changes[0]} on ${changes[1]}",
            abs(changes[0]) < 0.1 * abs(changes[1])
        )
    }

    @Test
    fun estimateHeadingDrift_whileLost_leavesTheVerticalDriftIn() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        val given = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, truth.yawRad + KNOWN_YAW_ERROR)
        val processor = knownAlignmentProcessor(
            given,
            HeadingAidingSettings(
                alignmentKnown = true, estimateHeadingDrift = true, aidingTimeoutSeconds = 2.0
            )
        )
        // only the fixes of the first 8 s: 2 s after the last one the aiding is lost
        val fixes = fixes(walk, MapFrame(), truth).filter { it.takenIndex <= 8 * FIX_PERIOD }
        val bias = DoubleArray(3)
        val lostAt = 10 * FIX_PERIOD + 1

        run(processor, walk, fixes, to = lostAt)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        run(processor, walk, fixes, from = lostAt, to = lostAt + 1)
        assertEquals(HeadingAidingState.LOST, processor.headingAidingState)
        val whenLost = processor.headingCorrectionRad
        processor.getGyroscopeBias(bias)
        assertTrue(abs(bias[2]) > 0.0)

        run(processor, walk, fixes, from = lostAt + 1, to = lostAt + FIX_PERIOD)

        val applied = abs(bias[2]) * (FIX_PERIOD - 1) * INTERVAL_SECONDS
        assertTrue(abs(processor.headingCorrectionRad - whenLost) < 0.1 * applied)
    }

    @Test
    fun reset_afterAnEstimatedAlignment_restoresTheAlignmentOfTheCallerAndAlignsAgain() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, DEVICE_HEIGHT, Math.toRadians(-135.0))
        val processor = aidedProcessor()
        val caller = MapAlignment().set(1.0, 2.0, 3.0, 0.4)
        processor.mapAlignment = caller
        val fixes = fixes(walk, MapFrame(), truth, height = true)

        run(processor, walk, fixes)

        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertSame(caller, processor.mapAlignment)
        assertEquals(truth.yawRad, caller.yawRad, 0.5)
        assertNotEquals(0.0, processor.headingCorrectionRad, 0.0)
        val estimatedYaw = caller.yawRad

        processor.reset()

        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertTrue(processor.mapYawStandardDeviation.isNaN())
        assertEquals(0.0, processor.headingCorrectionRad, 0.0)
        assertSame(caller, processor.mapAlignment)
        assertEquals(1.0, caller.x, 0.0)
        assertEquals(2.0, caller.y, 0.0)
        assertEquals(3.0, caller.height, 0.0)
        assertEquals(0.4, caller.yawRad, 0.0)

        // the stored fixes were discarded: the same walk aligns at the same fix, to the same yaw
        var alignedAt = -1
        run(processor, walk, fixes, to = ALIGNED_AT + 1) { index ->
            if (alignedAt < 0 && processor.headingAidingState == HeadingAidingState.ALIGNED) {
                alignedAt = index
            }
        }
        assertEquals(ALIGNED_AT, alignedAt)
        assertEquals(estimatedYaw, caller.yawRad, 1e-9)

        // a second reset without a new estimate keeps what the caller had
        processor.reset()
        processor.reset()
        assertEquals(0.4, caller.yawRad, 0.0)
    }

    @Test
    fun mapAlignment_assignedWhileUnaligned_restartsTheInitialisation() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val processor = aidedProcessor()
        val fixes = fixes(walk, MapFrame(), truth)
        val storedFixes = 5
        val assignedAt = storedFixes * FIX_PERIOD + FIX_LATENCY + 1
        // the seven fixes that align are now the ones after the assignment
        val alignedAt = ALIGNED_AT + storedFixes * FIX_PERIOD

        run(processor, walk, fixes, to = assignedAt)
        val assigned = MapAlignment().set(5.0, 6.0, 0.0, 1.0)
        processor.mapAlignment = assigned
        run(processor, walk, fixes, from = assignedAt, to = alignedAt)
        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertEquals(1.0, assigned.yawRad, 0.0)

        run(processor, walk, fixes, from = alignedAt, to = alignedAt + 1)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertEquals(truth.yawRad, assigned.yawRad, 0.5)

        // assigned after the estimate: it is the alignment of the caller, kept by a reset
        val replacement = MapAlignment().set(7.0, 8.0, 0.0, -2.0)
        processor.mapAlignment = replacement
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        processor.reset()
        assertSame(replacement, processor.mapAlignment)
        assertEquals(-2.0, replacement.yawRad, 0.0)
        assertEquals(7.0, replacement.x, 0.0)
    }

    @Test
    fun getMapPositionAt_isNotAlignedUntilTheAlignmentIsEstimatedAndAvailableAfter() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val processor = aidedProcessor()
        val fixes = fixes(walk, MapFrame(), truth)
        val result = HistoricMapPosition()
        result.timestampNs = -1L
        result.position.fill(-1.0)

        // nothing to query yet: not available comes before not aligned
        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            processor.getMapPositionAt(timestamp(0), result)
        )

        run(processor, walk, fixes, to = ALIGNED_AT)

        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        // whatever the time: in the history, after the last sample or before the first one
        for (time in longArrayOf(timestamp(ALIGNED_AT - 10), timestamp(ALIGNED_AT), START - 1L)) {
            assertEquals(
                HistoricPositionStatus.NOT_ALIGNED,
                processor.getMapPositionAt(time, result)
            )
        }
        assertEquals(-1L, result.timestampNs)
        assertTrue(result.position.all { it == -1.0 })
        assertEquals(HistoricCovarianceSource.NONE, result.covarianceSource)

        run(processor, walk, fixes, from = ALIGNED_AT, to = ALIGNED_AT + 1)

        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        val current = DoubleArray(3)
        processor.getMapPosition(current)
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(ALIGNED_AT), result)
        )
        assertEquals(current.toList(), result.position.toList())
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
        // a time of before the alignment is expressed with the alignment estimated later: it is
        // where the device was, within the error of the fit over fixes of 0.5 m
        val past = ALIGNED_AT - 40
        val expected = DoubleArray(3)
        MapFrame().localNedToMap(walk.north[past], walk.east[past], 0.0, truth, expected)
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(past), result)
        )
        assertEquals(expected[0], result.position[0], 1.5)
        assertEquals(expected[1], result.position[1], 1.5)
        assertEquals(HistoricPositionStatus.IN_FUTURE, processor.getMapPositionAt(timestamp(ALIGNED_AT) + 1L, result))

        // a reset loses the alignment and the history
        processor.reset()
        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            processor.getMapPositionAt(timestamp(ALIGNED_AT), result)
        )
    }

    @Test
    fun getMapPositionAt_withAKnownAlignment_isAvailableFromTheFirstSample() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val processor = knownAlignmentProcessor(truth)
        val result = HistoricMapPosition()

        run(processor, walk, emptyList(), to = 1)

        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(0), result)
        )
        assertEquals(TRUE_X, result.position[0], 1e-12)
        assertEquals(TRUE_Y, result.position[1], 1e-12)
    }

    @Test
    fun getMapPositionAt_afterAFixIsApplied_givesTheCorrectedPastPositionAndTheCurrentCovariance() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = FIX_SETTINGS,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapAlignment = truth
        val fixes = fixes(walk, MapFrame(), truth)
        val results = collect(processor)
        val applied = FIX_PERIOD + FIX_LATENCY
        val past = applied - 20
        val readThen = DoubleArray(3)
        val readBefore = DoubleArray(3)
        val readAfter = DoubleArray(3)
        val covarianceThen = PositionCovariance()
        val covarianceBefore = PositionCovariance()
        val covarianceAfter = PositionCovariance()
        val result = HistoricMapPosition()

        run(processor, walk, fixes, to = applied) { index ->
            if (index == past) {
                processor.getMapPosition(readThen)
                assertTrue(processor.getPositionCovariance(covarianceThen, PositionFrame.MAP))
            }
        }
        processor.getMapPosition(readBefore)
        assertTrue(processor.getPositionCovariance(covarianceBefore, PositionFrame.MAP))
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(past), result)
        )
        // nothing has corrected the state yet: the past position is the one read then
        assertEquals(readThen[0], result.position[0], 1e-12)
        assertEquals(readThen[1], result.position[1], 1e-12)

        // the sample that processes the first fix
        run(processor, walk, fixes, from = applied, to = applied + 1)
        processor.getMapPosition(readAfter)
        assertTrue(processor.getPositionCovariance(covarianceAfter, PositionFrame.MAP))

        assertTrue(results.single().updateApplied)
        // at the last sample the query gives the current position and the covariance left by the
        // update
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(applied), result)
        )
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
        assertEquals(readAfter.toList(), result.position.toList())
        for (k in 0 until 9) {
            assertEquals(covarianceAfter.covariance[k], result.covariance.covariance[k], 1e-15)
        }
        assertTrue(covarianceAfter.covariance[0] < covarianceBefore.covariance[0])

        // a past position is today's estimate: the correction moved it, it is not what was read
        // then; its covariance is the current one, not the one the filter had at its time
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(past), result)
        )
        val moved = hypot(result.position[0] - readThen[0], result.position[1] - readThen[1])
        assertTrue("moved $moved", moved > 1e-3)
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
        assertEquals(covarianceAfter.covariance.toList(), result.covariance.covariance.toList())
        assertTrue(result.covariance.covariance[0] < covarianceThen.covariance[0])
    }

    @Test
    fun adoptExternalMeasurements_startsTheHeadingAidingOfTheNewProcessorAgain() {
        val walk = Walk()
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val old = aidedProcessor()
        val fixes = fixes(walk, MapFrame(), truth)
        run(old, walk, fixes)
        assertEquals(HeadingAidingState.ALIGNED, old.headingAidingState)
        val replacement = aidedProcessor()

        replacement.adoptExternalMeasurements(old)

        assertEquals(HeadingAidingState.UNALIGNED, replacement.headingAidingState)
        assertEquals(0.0, replacement.mapAlignment.yawRad, 0.0)
        // it finds its own alignment from its own start
        run(replacement, walk, fixes, to = ALIGNED_AT + 1)
        assertEquals(HeadingAidingState.ALIGNED, replacement.headingAidingState)
    }

    @Test
    fun processing_withFixesWhileAligned_doesNotAllocateAfterWarmUp() {
        assertNoAllocation(HeadingAidingSettings(alignmentKnown = true), HeadingAidingState.ALIGNED)
    }

    @Test
    fun processing_withFixesWhileUnaligned_doesNotAllocateAfterWarmUp() {
        // the distance is never reached, so every fix is stored and fitted
        assertNoAllocation(
            HeadingAidingSettings(initDistanceMeters = 1e12), HeadingAidingState.UNALIGNED
        )
    }

    @Test
    fun geoReferencedFrames_withoutAGeoReferenceOrWhileUnaligned_areNotAvailable() {
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, NORTH_ANGLE_DEGREES)
        // aligned, but the map has no place on Earth
        val aligned = knownAlignmentProcessor(MapAlignment().set(TRUE_X, TRUE_Y, 0.0, 0.3))
        // a geo-referenced map, but the alignment is not known yet
        val unaligned = aidedProcessor()
        unaligned.mapFrame = MapFrame(geoReference = geoReference)
        // no heading aiding: the alignment is only an input
        val plain = LocalPoseProcessor(externalSettings = ExternalMeasurementSettings())
        plain.mapFrame = MapFrame(geoReference = geoReference)

        for (processor in listOf(aligned, unaligned, plain)) {
            val ned = NEDFrame()
            val ecef = ECEFFrame()

            assertFalse(processor.isGeoReferenced)
            assertFalse(processor.getNedFrame(ned))
            assertFalse(processor.getEcefFrame(ecef))
            assertEquals(NEDFrame(), ned)
            assertEquals(ECEFFrame(), ecef)
        }
    }

    @Test
    fun geoReferencedFrame_withTheMapXAxisAlongTrueNorth_isTheKnownTrueNorthFrame() {
        // the bearing of the map x axis is zero, so the truth needs no convention: x is true
        // north and y is west (right-handed map) or east (y down)
        for (yDown in booleanArrayOf(false, true)) {
            val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0)
            val mapFrame = MapFrame(yDown, FLOOR_HEIGHT, geoReference)
            // the local north of the filter is 30 degrees counter-clockwise from true north
            val yaw = Math.toRadians(30.0)
            val alignment = MapAlignment().set(TRUE_X, TRUE_Y, DEVICE_HEIGHT, yaw)
            val processor = knownAlignmentProcessor(alignment)
            processor.mapFrame = mapFrame
            val ned = NEDFrame()

            assertTrue(processor.isGeoReferenced)
            assertTrue(processor.getNedFrame(ned))
            assertTrue(processor.getEcefFrame(ECEFFrame()))

            val north = TRUE_X
            val east = if (yDown) TRUE_Y else -TRUE_Y
            val radii = RadiiOfCurvature()
            RadiiOfCurvatureEstimator.estimateRadiiOfCurvature(geoReference.latitudeRadians, radii)
            val originHeight = geoReference.heightMeters + FLOOR_HEIGHT
            assertEquals(
                geoReference.latitudeRadians + north / (radii.rn + originHeight),
                ned.latitude,
                GEODETIC_ANGLE_TOLERANCE
            )
            assertEquals(
                geoReference.longitudeRadians +
                        east / ((radii.re + originHeight) * cos(geoReference.latitudeRadians)),
                ned.longitude,
                GEODETIC_ANGLE_TOLERANCE
            )
            assertEquals(originHeight + DEVICE_HEIGHT, ned.height, GEODETIC_HEIGHT_TOLERANCE)
            // the device moves at SPEED along the local north and faces it (identity attitude):
            // both are 30 degrees counter-clockwise from true north, a heading of -30 degrees
            assertEquals(SPEED * cos(yaw), ned.vn, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(-SPEED * sin(yaw), ned.ve, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(0.0, ned.vd, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(-yaw, heading(ned), GEODETIC_HEADING_TOLERANCE)

            // another map frame is evaluated again
            val moved = MapGeoReference.fromDegrees(-33.9, 151.2, 5.0)
            processor.mapFrame = MapFrame(yDown, 0.0, moved)
            assertTrue(processor.getNedFrame(ned))
            assertEquals(moved.latitudeRadians, ned.latitude, 1e-5)
            assertEquals(moved.longitudeRadians, ned.longitude, 1e-5)
            assertEquals(5.0 + DEVICE_HEIGHT, ned.height, GEODETIC_HEIGHT_TOLERANCE)
        }
    }

    @Test
    fun geoReferencedFrame_afterAWalkWithARotatedMap_turnsByTheTrueNorthYawMinusTheAlignmentYaw() {
        val walk = Walk()
        for (yDown in booleanArrayOf(false, true)) {
            val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, NORTH_ANGLE_DEGREES)
            val mapFrame = MapFrame(yDown, FLOOR_HEIGHT, geoReference)
            val trueNorthYaw = geoReference.trueNorthYawRad
            val alignment =
                MapAlignment().set(TRUE_X, TRUE_Y, DEVICE_HEIGHT, trueNorthYaw + GEO_YAW_DIFFERENCE)
            val settings = HeadingAidingSettings(alignmentKnown = true, aidingTimeoutSeconds = 5.0)
            val processor = knownAlignmentProcessor(alignment, settings)
            processor.mapFrame = mapFrame
            val displacement = DoubleArray(3)
            val ecef = ECEFFrame()
            val ned = NEDFrame()

            // no fixes: only the inertial track, and the aiding is lost after 5 s
            run(processor, walk, emptyList())

            assertEquals(HeadingAidingState.LOST, processor.headingAidingState)
            assertTrue(processor.isGeoReferenced)
            assertTrue(processor.getEcefFrame(ecef))
            assertTrue(processor.getNedFrame(ned))
            processor.getNedDisplacement(displacement)
            assertEquals(walk.north.last(), displacement[0], 1e-6)
            assertEquals(walk.east.last(), displacement[1], 1e-6)

            // truth written out: the rotation from the local frame to the true-north one is
            // θ = α_T − α about down, and the start is at the alignment position in the map
            val theta = -GEO_YAW_DIFFERENCE
            val ySign = if (yDown) -1.0 else 1.0
            val north = displacement[0] * cos(theta) - displacement[1] * sin(theta) +
                    TRUE_X * cos(trueNorthYaw) + ySign * TRUE_Y * sin(trueNorthYaw)
            val east = displacement[0] * sin(theta) + displacement[1] * cos(theta) +
                    TRUE_X * sin(trueNorthYaw) - ySign * TRUE_Y * cos(trueNorthYaw)
            val down = displacement[2] - DEVICE_HEIGHT
            val origin = ECEFPosition()
            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(
                geoReference.latitudeRadians,
                geoReference.longitudeRadians,
                geoReference.heightMeters + FLOOR_HEIGHT,
                0.0,
                0.0,
                0.0,
                origin,
                ECEFVelocity()
            )
            val c = CoordinateTransformation.nedToEcefMatrix(
                geoReference.latitudeRadians, geoReference.longitudeRadians
            )
            fun toEcef(row: Int, n: Double, e: Double, d: Double) =
                c.getElementAt(row, 0) * n + c.getElementAt(row, 1) * e + c.getElementAt(row, 2) * d
            assertEquals(origin.x + toEcef(0, north, east, down), ecef.x, 1e-6)
            assertEquals(origin.y + toEcef(1, north, east, down), ecef.y, 1e-6)
            assertEquals(origin.z + toEcef(2, north, east, down), ecef.z, 1e-6)
            // the walk ends moving east at SPEED in the local frame, up to the rounding of the
            // accelerations of the turn, which are single precision
            val velocityNorth = -SPEED * sin(theta)
            val velocityEast = SPEED * cos(theta)
            assertEquals(toEcef(0, velocityNorth, velocityEast, 0.0), ecef.vx, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(toEcef(1, velocityNorth, velocityEast, 0.0), ecef.vy, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(toEcef(2, velocityNorth, velocityEast, 0.0), ecef.vz, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(velocityNorth, ned.vn, GEODETIC_VELOCITY_TOLERANCE)
            assertEquals(velocityEast, ned.ve, GEODETIC_VELOCITY_TOLERANCE)
            // the device faces the local north: true-north heading = 0 − (α − α_T)
            assertEquals(
                wrap(processor.headingCorrectionRad - GEO_YAW_DIFFERENCE),
                heading(ned),
                GEODETIC_HEADING_TOLERANCE
            )
            assertEquals(0.0, processor.headingCorrectionRad, 1e-9)
        }
    }

    @Test
    fun geoReferencedFrame_withTheMapXAxisPointingEast_putsADeviceOnTheXAxisToTheEast() {
        // x points east (bearing 90 degrees) and y north; the local frame of the filter is true
        // north, which for MapFrame is a yaw of +90 degrees (north is 90 degrees counter-clockwise
        // from x)
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, 90.0)
        val alignment = MapAlignment().set(TRUE_X, 0.0, 0.0, Math.PI / 2.0)
        val processor = knownAlignmentProcessor(alignment)
        processor.mapFrame = MapFrame(geoReference = geoReference)
        val ned = NEDFrame()

        assertTrue(processor.getNedFrame(ned))

        val radii = RadiiOfCurvature()
        RadiiOfCurvatureEstimator.estimateRadiiOfCurvature(geoReference.latitudeRadians, radii)
        assertEquals(geoReference.latitudeRadians, ned.latitude, GEODETIC_ANGLE_TOLERANCE)
        assertEquals(
            geoReference.longitudeRadians + TRUE_X /
                    ((radii.re + geoReference.heightMeters) * cos(geoReference.latitudeRadians)),
            ned.longitude,
            GEODETIC_ANGLE_TOLERANCE
        )
        // it moves and faces true north
        assertEquals(SPEED, ned.vn, GEODETIC_VELOCITY_TOLERANCE)
        assertEquals(0.0, ned.ve, GEODETIC_VELOCITY_TOLERANCE)
        assertEquals(0.0, heading(ned), GEODETIC_HEADING_TOLERANCE)
    }

    @Test
    fun geoReferencedFrame_isExactlyTheMapPositionAndVelocityConvertedByAGeodeticMapConverter() {
        for (yDown in booleanArrayOf(false, true)) {
            val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, NORTH_ANGLE_DEGREES)
            val mapFrame = MapFrame(yDown, FLOOR_HEIGHT, geoReference)
            val alignment = MapAlignment().set(TRUE_X, TRUE_Y, DEVICE_HEIGHT, Math.toRadians(30.0))
            val processor = knownAlignmentProcessor(alignment)
            processor.mapFrame = mapFrame
            val ecef = ECEFFrame()

            assertTrue(processor.getEcefFrame(ecef))

            // the processor has not moved: it is at the origin of its local frame with the
            // initial velocity
            val converter = GeodeticMapConverter(mapFrame)
            val point = DoubleArray(3)
            val expectedPosition = ECEFPosition()
            val expectedVelocity = ECEFVelocity()
            mapFrame.localNedToMap(0.0, 0.0, 0.0, alignment, point)
            converter.mapToEcef(point[0], point[1], point[2], expectedPosition)
            mapFrame.localNedToMapVector(SPEED, 0.0, 0.0, alignment, point)
            converter.mapToEcefVelocity(point[0], point[1], point[2], expectedVelocity)
            assertEquals(expectedPosition.x, ecef.x, 0.0)
            assertEquals(expectedPosition.y, ecef.y, 0.0)
            assertEquals(expectedPosition.z, ecef.z, 0.0)
            assertEquals(expectedVelocity.vx, ecef.vx, 0.0)
            assertEquals(expectedVelocity.vy, ecef.vy, 0.0)
            assertEquals(expectedVelocity.vz, ecef.vz, 0.0)
        }
    }

    @Test
    fun getEcefFrame_onceTheConverterOfTheMapFrameExists_doesNotAllocate() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, NORTH_ANGLE_DEGREES)
        val alignment = MapAlignment().set(TRUE_X, TRUE_Y, DEVICE_HEIGHT, Math.toRadians(30.0))
        val processor = knownAlignmentProcessor(alignment)
        processor.mapFrame = MapFrame(false, FLOOR_HEIGHT, geoReference)
        val ecef = ECEFFrame()
        var available = true
        val run = {
            repeat(1000) {
                available = processor.getEcefFrame(ecef) && available
            }
        }
        // the first call creates the converter; warm up, so that the measured windows run
        // compiled code
        repeat(5) { run() }

        assertEquals(0L, minAllocatedBytes { run() })
        assertTrue(available)
        assertTrue(ecef.x.isFinite() && ecef.vx.isFinite())
    }

    /**
     * Asserts that a processor with the given heading aiding settings allocates nothing per sample
     * and ends in the expected state, with fixes applied only when that state is aligned.
     *
     * One pass is [ALLOCATION_SAMPLES] samples at 500 Hz of a device that moves north at 1 m/s,
     * with a fix every [ALLOCATION_SAMPLES_PER_FIX] samples taken 3 samples (6 ms) before its
     * delivery. After a warm-up pass, the smallest number of bytes the thread allocates in three
     * passes must be zero. The test is skipped when the coverage agent is present.
     */
    private fun assertNoAllocation(settings: HeadingAidingSettings, expected: HeadingAidingState) {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
            filterSettings = FIX_SETTINGS,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = settings
        )
        var applied = 0
        var processed = 0
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            processed++
            if (it.updateApplied) {
                applied++
            }
        }
        val fix = PositionFixMeasurement()
        val covariance = covarianceMatrix(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = AccelerometerSensorMeasurement(
            ax = 0.0f,
            ay = 0.0f,
            az = G.toFloat(),
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.ENU
        )
        val bean = ManagementFactory.getThreadMXBean() as com.sun.management.ThreadMXBean
        val threadId = Thread.currentThread().id
        var index = 0

        // one pass is 10 s of samples at 500 Hz with a fix every 10 ms (5 samples)
        fun runTenSeconds() {
            for (i in 0 until ALLOCATION_SAMPLES) {
                val t = START + index * ALLOCATION_INTERVAL
                processor.process(attitude, accelerometer, t)
                if (index > 10 && index % ALLOCATION_SAMPLES_PER_FIX == 0) {
                    val takenIndex = index - 3
                    // 1 m/s north with the identity alignment: x is the north displacement
                    fix.set(
                        START + takenIndex * ALLOCATION_INTERVAL, 0,
                        takenIndex * ALLOCATION_INTERVAL * 1e-9, 0.0, 0.0, covariance
                    )
                    processor.enqueue(fix)
                }
                index++
            }
        }

        runTenSeconds()
        // the first reading of the counter allocates by itself
        bean.getThreadAllocatedBytes(threadId)
        // a one-off allocation of the JVM (compilation, class loading) may fall in a window: a
        // per-sample allocation would show in every one
        var smallest = Long.MAX_VALUE
        for (window in 0 until 3) {
            val before = bean.getThreadAllocatedBytes(threadId)
            runTenSeconds()
            smallest = minOf(smallest, bean.getThreadAllocatedBytes(threadId) - before)
        }

        assertEquals(0L, smallest)
        assertTrue(processed > 0)
        assertEquals(expected, processor.headingAidingState)
        assertEquals(expected == HeadingAidingState.ALIGNED, applied > 0)
    }

    /**
     * Asserts that the processor has not aligned: the state is unaligned, there is no yaw standard
     * deviation and no heading correction, fixes were processed but none was applied, and the map
     * alignment was not written.
     */
    private fun assertUnaligned(
        processor: LocalPoseProcessor,
        results: List<ExternalMeasurementResult>
    ) {
        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertTrue(processor.mapYawStandardDeviation.isNaN())
        assertEquals(0.0, processor.headingCorrectionRad, 0.0)
        assertTrue(results.isNotEmpty())
        assertTrue(results.none { it.updateApplied })
        // the alignment was not written
        assertEquals(0.0, processor.mapAlignment.x, 0.0)
        assertEquals(0.0, processor.mapAlignment.y, 0.0)
        assertEquals(0.0, processor.mapAlignment.yawRad, 0.0)
    }

    /**
     * Processor with the error-state filter, external measurements and the given heading aiding
     * settings, which starts moving north at [SPEED].
     */
    private fun aidedProcessor(
        settings: HeadingAidingSettings = HeadingAidingSettings()
    ) = LocalPoseProcessor(
        initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
        filterSettings = FIX_SETTINGS,
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = settings
    )

    /**
     * Processor of [aidedProcessor] with the given map alignment assigned by the caller. The
     * default settings declare the alignment as known, so the processor is aligned from the start.
     */
    private fun knownAlignmentProcessor(
        alignment: MapAlignment,
        settings: HeadingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
    ): LocalPoseProcessor {
        val processor = aidedProcessor(settings)
        processor.mapAlignment = alignment
        return processor
    }

    /**
     * Feeds the samples `from` (inclusive) to `to` (exclusive) of the walk, submitting each fix
     * right before the sample of its delivery.
     */
    private fun run(
        processor: LocalPoseProcessor,
        walk: Walk,
        fixes: List<Fix>,
        from: Int = 0,
        to: Int = walk.size,
        gyroscope: Boolean = false,
        afterSample: (Int) -> Unit = {}
    ) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val gyroscopeMeasurement = gyroscope()
        for (index in from until to) {
            for (fix in fixes) {
                if (fix.deliveryIndex == index) {
                    assertTrue(processor.enqueue(fix.measurement))
                }
            }
            val accelerometer =
                accelerometer(walk.accelerationNorth[index], walk.accelerationEast[index])
            if (gyroscope) {
                processor.process(attitude, accelerometer, gyroscopeMeasurement, timestamp(index))
            } else {
                processor.process(attitude, accelerometer, timestamp(index))
            }
            afterSample(index)
        }
    }

    /**
     * Position fixes of the walk, one every [FIX_PERIOD] samples from the first second, made of
     * the true position through the true alignment plus a seeded Gaussian error.
     */
    private fun fixes(
        walk: Walk,
        mapFrame: MapFrame,
        truth: MapAlignment,
        seed: Long = 7L,
        height: Boolean = false,
        sigma: Double = FIX_SIGMA
    ): List<Fix> {
        val random = Random(seed)
        val variance = sigma * sigma
        val covariance = covarianceMatrix(variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, 1e-4)
        val position = DoubleArray(3)
        val result = ArrayList<Fix>()
        var taken = FIX_PERIOD
        while (taken + FIX_LATENCY < walk.size) {
            mapFrame.localNedToMap(walk.north[taken], walk.east[taken], 0.0, truth, position)
            val measurement = PositionFixMeasurement()
            measurement.set(
                timestamp(taken),
                FIX_SOURCE,
                position[0] + sigma * random.nextGaussian(),
                position[1] + sigma * random.nextGaussian(),
                if (height) position[2] else Double.NaN,
                covariance
            )
            result.add(Fix(taken, taken + FIX_LATENCY, measurement))
            taken += FIX_PERIOD
        }
        return result
    }

    /**
     * Sets a listener on the processor that stores a copy of the result of every external
     * measurement it processes, and returns the list that receives the copies.
     */
    private fun collect(processor: LocalPoseProcessor): ArrayList<ExternalMeasurementResult> {
        val results = ArrayList<ExternalMeasurementResult>()
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            val copy = ExternalMeasurementResult()
            copy.copyFrom(it)
            results.add(copy)
        }
        return results
    }

    /**
     * Every output of a processor that a correction can change, for exact comparisons.
     */
    private fun snapshot(processor: LocalPoseProcessor): List<Double> {
        val values = ArrayList<Double>()
        val vector = DoubleArray(3)
        processor.getNedDisplacement(vector)
        values.addAll(vector.toList())
        processor.getVelocity(vector)
        values.addAll(vector.toList())
        processor.getAccelerometerBias(vector)
        values.addAll(vector.toList())
        processor.getGyroscopeBias(vector)
        values.addAll(vector.toList())
        processor.getMapPosition(vector)
        values.addAll(vector.toList())
        values.addAll(processor.poseTransformation.translation.toList())
        val rotation = processor.poseTransformation.rotation.toQuaternion()
        values.addAll(listOf(rotation.a, rotation.b, rotation.c, rotation.d))
        val position = PositionCovariance()
        if (processor.getPositionCovariance(position, PositionFrame.LOCAL_NED)) {
            values.addAll(position.covariance.toList())
        }
        val attitude = AttitudeCovariance()
        if (processor.getFilterAttitudeCovariance(attitude)) {
            values.addAll(attitude.covariance.toList())
        }
        values.add(processor.getMapHeading())
        values.add(processor.headingCorrectionRad)
        values.add(processor.positionStandardDeviation)
        values.add(processor.velocityStandardDeviation)
        values.add(processor.filterFaultCount.toDouble())
        values.add(if (processor.isStationary) 1.0 else 0.0)
        return values
    }

    /** Norm of the velocity of the processor, in m/s. */
    private fun speed(processor: LocalPoseProcessor): Double {
        val velocity = DoubleArray(3)
        processor.getVelocity(velocity)
        return sqrt(
            velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]
        )
    }

    /** Specific force of a level device (NED body axes) with a horizontal acceleration. */
    private fun accelerometer(north: Float, east: Float) = AccelerometerSensorMeasurement(
        ax = north,
        ay = east,
        az = -G.toFloat(),
        sensorType = AccelerometerSensorType.ACCELEROMETER,
        sensorCoordinateSystem = SensorCoordinateSystem.NED
    )

    /** Gyroscope of a device that does not rotate. */
    private fun gyroscope() = GyroscopeSensorMeasurement(
        wx = 0.0f,
        wy = 0.0f,
        wz = 0.0f,
        sensorType = GyroscopeSensorType.GYROSCOPE,
        sensorCoordinateSystem = SensorCoordinateSystem.NED
    )

    /** Heading of a geodetic NED frame: clockwise from north, from its body-to-NED matrix. */
    private fun heading(frame: NEDFrame): Double {
        val matrix = frame.coordinateTransformation.matrix
        return atan2(matrix.getElementAt(1, 0), matrix.getElementAt(0, 0))
    }

    /** Timestamp of the sample with the given index, in nanoseconds. */
    private fun timestamp(index: Int) = START + index * INTERVAL

    /** Wraps an angle to [-π, π], in radians. */
    private fun wrap(angle: Double) = atan2(sin(angle), cos(angle))

    /**
     * Truth of the walk in the local NED frame: north at [SPEED] for 12 s, a turn of 1 s with a
     * constant acceleration that ends heading east at the same speed, and east until 25 s. The
     * positions are integrated from the accelerations given to the processor with its own
     * trapezoidal rule, so they are what a processor without corrections computes.
     */
    private class Walk {
        /** Number of samples of the walk. */
        val size = WALK_SAMPLES

        /** North acceleration given to the processor at each sample, in m/s². */
        val accelerationNorth = FloatArray(size)

        /** East acceleration given to the processor at each sample, in m/s². */
        val accelerationEast = FloatArray(size)

        /** True north position at each sample, in meters from the start. */
        val north = DoubleArray(size)

        /** True east position at each sample, in meters from the start. */
        val east = DoubleArray(size)

        init {
            for (index in TURN_START until TURN_END) {
                accelerationNorth[index] = -SPEED.toFloat()
                accelerationEast[index] = SPEED.toFloat()
            }
            var velocityNorth = SPEED
            var velocityEast = 0.0
            val half = 0.5 * INTERVAL_SECONDS
            for (index in 1 until size) {
                val nextNorth = velocityNorth +
                        half * (accelerationNorth[index - 1] + accelerationNorth[index])
                val nextEast = velocityEast +
                        half * (accelerationEast[index - 1] + accelerationEast[index])
                north[index] = north[index - 1] + half * (velocityNorth + nextNorth)
                east[index] = east[index - 1] + half * (velocityEast + nextEast)
                velocityNorth = nextNorth
                velocityEast = nextEast
            }
        }
    }

    /**
     * A position fix with the indices of the samples at which it was taken and delivered.
     *
     * @property takenIndex index of the sample at whose time the fix was taken.
     * @property deliveryIndex index of the sample right before which the fix is submitted.
     * @property measurement the fix, in map coordinates, with the timestamp of [takenIndex].
     */
    private class Fix(
        val takenIndex: Int,
        val deliveryIndex: Int,
        val measurement: PositionFixMeasurement
    )

    private companion object {
        /**
         * Filter settings of these tests: the noise inflation and the rate limit of the position
         * fixes are disabled, so that every fix is applied with the covariance it reports (their
         * defaults are chosen for the walking scenarios of `PositionFixScenariosTest`).
         */
        val FIX_SETTINGS =
            PoseFilterSettings(positionFixNoiseInflation = 1.0, minPositionFixIntervalSeconds = 0.0)

        /** Gravity of the accelerometer samples, in m/s²: the standard gravity of the processor. */
        const val G = LocalPoseProcessor.STANDARD_GRAVITY

        /** Timestamp of the first sample, in nanoseconds. */
        const val START = 1_000_000_000L

        /** Sampling interval of the walk: 50 Hz. */
        const val INTERVAL = 20_000_000L

        /** Sampling interval of the walk ([INTERVAL]), in seconds. */
        const val INTERVAL_SECONDS = 0.02

        /** Speed of the walk, in m/s. */
        const val SPEED = 1.5

        /** 25 s of walk. */
        const val WALK_SAMPLES = 1251

        /** First sample of the turn: 12 s. */
        const val TURN_START = 600

        /** Sample at which the turn ends (exclusive): 13 s. */
        const val TURN_END = 650

        /** One fix every second. */
        const val FIX_PERIOD = 50

        /** A fix is delivered 0.1 s after its time. */
        const val FIX_LATENCY = 5

        /** Source identifier given to every position fix. */
        const val FIX_SOURCE = 7

        /** Standard deviation of a fix per horizontal axis, in meters. */
        const val FIX_SIGMA = 0.5

        /** Number of fixes the default settings need: six chords of 1.5 m exceed 8 m. */
        const val FIXES_TO_ALIGN = 7

        /** Sample at which the fix that aligns is delivered and processed. */
        const val ALIGNED_AT = FIXES_TO_ALIGN * FIX_PERIOD + FIX_LATENCY

        /** Sample at which the first fix after the alignment is delivered. */
        const val NEXT_FIX_AT = ALIGNED_AT + FIX_PERIOD

        /**
         * Yaw sigma of the fit over seven points 1.5 m apart on a line:
         * `σ / sqrt(1.5² · (9 + 4 + 1 + 0 + 1 + 4 + 9))`.
         */
        const val FIT_YAW_SIGMA = 0.06299407883487121

        /**
         * Initial standard deviation of each component of the attitude error with the default
         * filter settings, in radians (0.05). It is the heading uncertainty of the filter before
         * any fix, to which the yaw uncertainty of the alignment adds in quadrature.
         */
        const val INITIAL_ATTITUDE_SIGMA =
            PoseFilterSettings.DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION

        /** Map x coordinate of the start position in the true alignment, in meters. */
        const val TRUE_X = 12.0

        /** Map y coordinate of the start position in the true alignment, in meters. */
        const val TRUE_Y = -7.0

        /** Height of the start position above the map floor in the true alignment, in meters. */
        const val DEVICE_HEIGHT = 1.2

        /** Error of the yaw of an alignment given as known, in radians. */
        const val KNOWN_YAW_ERROR = 0.03

        /** Bearing of the map x axis of the rotated geo-referenced maps, in degrees. */
        const val NORTH_ANGLE_DEGREES = 40.0

        /** Height of the floor of the geo-referenced maps above their geo-reference, meters. */
        const val FLOOR_HEIGHT = 3.0

        /** Alignment yaw minus the yaw of true north in the rotated geo-referenced map, rad. */
        const val GEO_YAW_DIFFERENCE = 0.6

        /** Tolerance of a latitude or longitude, radians: about 6 mm on the ground. */
        const val GEODETIC_ANGLE_TOLERANCE = 1e-9

        /** Tolerance of a geodetic height, meters: the tangent plane leaves d²/2R. */
        const val GEODETIC_HEIGHT_TOLERANCE = 1e-3

        /** Tolerance of a velocity in a geodetic NED frame, m/s: meridian convergence. */
        const val GEODETIC_VELOCITY_TOLERANCE = 1e-4

        /** Tolerance of a heading in a geodetic NED frame, radians: meridian convergence. */
        const val GEODETIC_HEADING_TOLERANCE = 1e-4

        /** Error of the yaw of an alignment in the test of its correction, in radians. */
        const val LARGE_YAW_ERROR = 0.1

        /** Standard deviation of the fixes of the test of the correction of the yaw, in meters. */
        const val ACCURATE_FIX_SIGMA = 0.05

        /** Largest heading error accepted at the end of the walk with accurate fixes. */
        const val HEADING_TOLERANCE = 0.03

        /** Largest position error accepted at the end of the walk with accurate fixes. */
        const val POSITION_TOLERANCE = 0.3

        /** Index of the heading variance in a row-major 3x3 attitude covariance. */
        const val HEADING_VARIANCE = 8

        /** 0.5 s of acceleration and 4.5 s of rest. */
        const val REST_TEST_SAMPLES = 250

        /** Samples of the acceleration that precedes the rest. */
        const val MOTION_SAMPLES = 25

        /**
         * Largest change of the heading correction accepted over a rest, in radians: far below
         * any correction of a fix, and above the second-order twist of the tilt corrections.
         */
        const val HEADING_REST_TOLERANCE = 1e-6

        /** Sampling interval of the allocation test, in nanoseconds: 500 Hz. */
        const val ALLOCATION_INTERVAL = 2_000_000L

        /** Samples of one pass of the allocation test: 10 s at 500 Hz. */
        const val ALLOCATION_SAMPLES = 5_000

        /** Samples between two fixes of the allocation test: one fix every 10 ms. */
        const val ALLOCATION_SAMPLES_PER_FIX = 5
    }
}
