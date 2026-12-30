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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalCovarianceAxes
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory
import kotlin.math.abs

/**
 * Position fixes in global coordinates given to [LocalPoseProcessor], for a device at rest.
 */
class LocalPoseProcessorGlobalPositionTest {

    @Test
    fun constructor_createGeoReferenceWithoutHeadingAiding_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseProcessor(
                filterSettings = PoseFilterSettings(),
                externalSettings = ExternalMeasurementSettings(
                    createGeoReferenceFromFirstFix = true
                )
            )
        }
    }

    @Test
    fun enqueue_withoutExternalSettings_returnsFalse() {
        val processor = LocalPoseProcessor()
        val fix = GlobalPositionFixMeasurement()
        fix.setGeodetic(timestamp(0), 1, 0.5, 0.1, MAP_COVARIANCE, 10.0)

        assertFalse(processor.enqueue(fix))
        assertEquals(0L, processor.externalInvalidCount)
    }

    @Test
    fun enqueue_onAGeoReferencedMap_givesTheSameResultAsTheMapFix() {
        val frame = MapFrame(
            yDown = true,
            floorHeightMeters = 3.0,
            geoReference = MapGeoReference(LATITUDE, LONGITUDE, 500.0, 0.6)
        )
        val converter = GeodeticMapConverter(frame)
        val geodetic = NEDPosition()
        converter.mapToGeodetic(X, Y, HEIGHT, geodetic)
        val ecef = ECEFPosition()
        converter.mapToEcef(X, Y, HEIGHT, ecef)
        val nedCovariance = Matrix(3, 3).also {
            converter.rotateCovarianceMapToNed(MAP_COVARIANCE, it)
        }
        val ecefCovariance = Matrix(3, 3).also {
            converter.rotateCovarianceMapToEcef(MAP_COVARIANCE, it)
        }
        var created = 0

        val map = aligned(frame)
        run(map) {
            val fix = PositionFixMeasurement()
            fix.set(timestamp(it), 1, X, Y, HEIGHT, MAP_COVARIANCE)
            assertTrue(map.enqueue(fix))
        }
        val expected = position(map)

        val fix = GlobalPositionFixMeasurement()
        for (useEcef in listOf(false, true)) {
            val processor = aligned(frame)
            processor.onMapFrameCreated = { created++ }
            val results = collect(processor)
            run(processor) {
                if (useEcef) {
                    fix.setEcef(timestamp(it), 1, ecef, ecefCovariance)
                } else {
                    fix.setGeodetic(timestamp(it), 1, geodetic, nedCovariance)
                }
                assertTrue(processor.enqueue(fix))
            }

            assertTrue(results.any { it.updateApplied })
            assertArrayEquals(expected, position(processor), POSITION_TOLERANCE)
            assertSame(frame, processor.mapFrame)
        }
        assertEquals(0, created)
    }

    @Test
    fun enqueue_withoutGeoReferenceAndTheOption_createsTheMapFromTheFirstFix() {
        val processor = creating()
        val results = collect(processor)
        val frames = ArrayList<MapFrame>()
        processor.onMapFrameCreated = {
            assertSame(it, processor.mapFrame)
            frames.add(it)
        }
        val fix = GlobalPositionFixMeasurement()

        run(processor) {
            fix.setGeodetic(timestamp(it), 1, LATITUDE, LONGITUDE, MAP_COVARIANCE, 500.0)
            assertTrue(processor.enqueue(fix))
        }

        assertEquals(1, frames.size)
        val geoReference = checkNotNull(processor.mapFrame.geoReference)
        assertEquals(LATITUDE, geoReference.latitudeRadians, 0.0)
        assertEquals(LONGITUDE, geoReference.longitudeRadians, 0.0)
        assertEquals(500.0, geoReference.heightMeters, 0.0)
        assertTrue(results.all { it.status == MeasurementStatus.ACCEPTED })
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertTrue(processor.isGeoReferenced)
        assertEquals(Math.PI / 2.0, processor.mapAlignment.yawRad, 0.0)

        processor.reset()

        assertSame(frames[0], processor.mapFrame)
    }

    @Test
    fun enqueue_withTheOptionAndAFixThatCannotBeConverted_doesNotCreateTheMap() {
        val processor = creating()
        val initial = processor.mapFrame
        val results = collect(processor)
        val fix = GlobalPositionFixMeasurement()

        run(processor) {
            // a zero covariance is accepted along ECEF axes but not for a map fix
            fix.setEcef(timestamp(it), 1, 4517590.0, 157756.0, 4487348.0, Matrix(3, 3))
            assertTrue(processor.enqueue(fix))
        }

        assertSame(initial, processor.mapFrame)
        assertTrue(results.isNotEmpty())
        assertTrue(results.all { it.status == MeasurementStatus.REJECTED_INVALID })
    }

    @Test
    fun enqueue_withTheOptionAndAKnownAlignment_rejectsAndKeepsTheMapAndTheState() {
        assertCreationRefused(HeadingAidingSettings(alignmentKnown = true), HeadingAidingState.ALIGNED)
    }

    @Test
    fun enqueue_withTheOptionOnceTheAidingIsLost_rejectsAndKeepsTheMapAndTheState() {
        assertCreationRefused(
            HeadingAidingSettings(alignmentKnown = true, aidingTimeoutSeconds = 1.0),
            HeadingAidingState.LOST
        )
    }

    @Test
    fun enqueue_withoutGeoReferenceNorTheOption_rejectsAndKeepsTheState() {
        val reference = aligned(MapFrame())
        run(reference) {}
        val processor = aligned(MapFrame())
        val initial = processor.mapFrame
        val results = collect(processor)
        val fix = GlobalPositionFixMeasurement()

        run(processor) {
            fix.setGeodetic(timestamp(it), 1, LATITUDE, LONGITUDE, MAP_COVARIANCE, 500.0)
            assertTrue(processor.enqueue(fix))
        }

        assertSame(initial, processor.mapFrame)
        assertTrue(results.isNotEmpty())
        assertTrue(results.all { it.status == MeasurementStatus.REJECTED_NO_GEO_REFERENCE })
        assertEquals(results.size.toLong(), processor.externalInvalidCount)
        assertArrayEquals(position(reference), position(processor), 0.0)
    }

    @Test
    fun getGlobalPosition_beforeTheFirstSample_isNotAvailable() {
        val processor = aligned(referencedFrame())
        val result = untouched()

        assertEquals(GlobalPositionStatus.NOT_AVAILABLE, processor.getGlobalPosition(result))
        assertEquals(
            GlobalPositionStatus.NOT_AVAILABLE,
            processor.getGlobalPositionAt(timestamp(0), result)
        )
        assertUntouched(result)
    }

    @Test
    fun getGlobalPosition_withoutGeoReference_hasNoGeoReference() {
        val processor = aligned(MapFrame())
        run(processor) {}
        val result = untouched()

        assertEquals(GlobalPositionStatus.NO_GEO_REFERENCE, processor.getGlobalPosition(result))
        assertEquals(
            GlobalPositionStatus.NO_GEO_REFERENCE,
            processor.getGlobalPositionAt(timestamp(SAMPLES - 1), result)
        )
        assertUntouched(result)
    }

    @Test
    fun getGlobalPosition_whileUnaligned_isNotAligned() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings()
        )
        processor.mapFrame = referencedFrame()
        run(processor) {}
        val result = untouched()

        assertEquals(GlobalPositionStatus.NOT_ALIGNED, processor.getGlobalPosition(result))
        assertEquals(
            GlobalPositionStatus.NOT_ALIGNED,
            processor.getGlobalPositionAt(timestamp(SAMPLES - 1), result)
        )
        assertUntouched(result)
    }

    @Test
    fun getGlobalPositionAt_outsideTheHistory_isTooOldOrInTheFuture() {
        val processor = aligned(referencedFrame())
        run(processor) {}
        val result = untouched()

        assertEquals(
            GlobalPositionStatus.TOO_OLD,
            processor.getGlobalPositionAt(timestamp(-1000), result)
        )
        assertEquals(
            GlobalPositionStatus.IN_FUTURE,
            processor.getGlobalPositionAt(timestamp(SAMPLES), result)
        )
        assertUntouched(result)
    }

    @Test
    fun getGlobalPosition_agreesWithTheMapPositionAndCovariance() {
        val frame = referencedFrame()
        val processor = aligned(frame)
        feedFixes(processor)
        val converter = GeodeticMapConverter(frame)
        val result = GlobalPosition()

        assertEquals(GlobalPositionStatus.AVAILABLE, processor.getGlobalPosition(result))

        assertEquals(timestamp(SAMPLES - 1), result.timestampNs)
        assertSamePoint(converter, position(processor), result)
        val mapCovariance = PositionCovariance()
        assertTrue(processor.getPositionCovariance(mapCovariance, PositionFrame.MAP))
        assertSameCovariance(converter, mapCovariance, result)

        val last = GlobalPosition()
        assertEquals(
            GlobalPositionStatus.AVAILABLE,
            processor.getGlobalPositionAt(timestamp(SAMPLES - 1), last)
        )
        assertEquals(result.x, last.x, POSITION_TOLERANCE)
        assertEquals(result.y, last.y, POSITION_TOLERANCE)
        assertEquals(result.z, last.z, POSITION_TOLERANCE)
    }

    @Test
    fun getGlobalPositionAt_agreesWithTheMapPositionAtThatTime() {
        val frame = referencedFrame()
        val processor = aligned(frame)
        feedFixes(processor)
        val converter = GeodeticMapConverter(frame)
        // between two samples, before the last fix moved the position
        val timestampNs = timestamp(SAMPLES - 100) + 5_000_000L
        val map = HistoricMapPosition()
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestampNs, map)
        )
        val result = GlobalPosition()

        assertEquals(
            GlobalPositionStatus.AVAILABLE,
            processor.getGlobalPositionAt(timestampNs, result)
        )

        assertEquals(timestampNs, result.timestampNs)
        assertSamePoint(converter, map.position, result)
        assertSameCovariance(converter, map.covariance, result)
    }

    @Test
    fun getGlobalPosition_withoutFilterNorExternalSettings_hasNoCovariance() {
        val frame = referencedFrame()
        val processor = LocalPoseProcessor()
        processor.mapFrame = frame
        run(processor) {}
        val result = untouched()
        result.hasCovariance = true

        assertEquals(GlobalPositionStatus.AVAILABLE, processor.getGlobalPosition(result))

        assertFalse(result.hasCovariance)
        assertArrayEquals(DoubleArray(9), result.covarianceNed.covariance, 0.0)
        assertArrayEquals(DoubleArray(9), result.covarianceEcef.covariance, 0.0)
        assertSamePoint(GeodeticMapConverter(frame), position(processor), result)
        assertEquals(
            GlobalPositionStatus.NOT_AVAILABLE,
            processor.getGlobalPositionAt(timestamp(SAMPLES - 1), result)
        )
    }

    @Test
    fun processing_geodeticFixes_doesNotAllocateAfterTheFirstCall() {
        assertFixesDoNotAllocate(useEcef = false)
    }

    @Test
    fun processing_ecefFixes_doesNotAllocateAfterTheFirstCall() {
        assertFixesDoNotAllocate(useEcef = true)
    }

    @Test
    fun getGlobalPosition_doesNotAllocateAfterTheFirstCall() {
        assumeNoCoverageAgent()
        val withoutExternal = LocalPoseProcessor()
        withoutExternal.mapFrame = referencedFrame()
        val withoutFilter = LocalPoseProcessor(externalSettings = ExternalMeasurementSettings())
        withoutFilter.mapFrame = referencedFrame()
        val filtered = aligned(referencedFrame())
        for (processor in listOf(withoutExternal, withoutFilter, filtered)) {
            run(processor) {}
            val result = GlobalPosition()
            var available = 0
            var answered = 0

            fun query() {
                for (i in 0 until QUERIES_PER_WINDOW) {
                    if (processor.getGlobalPosition(result) == GlobalPositionStatus.AVAILABLE) {
                        available++
                    }
                    answered++
                }
            }

            query()

            assertEquals(0L, minAllocatedBytes { query() })
            assertEquals(answered, available)
            assertEquals(processor === filtered, result.hasCovariance)
        }
    }

    @Test
    fun getGlobalPositionAt_doesNotAllocateAfterTheFirstCall() {
        assumeNoCoverageAgent()
        val withoutFilter = LocalPoseProcessor(externalSettings = ExternalMeasurementSettings())
        withoutFilter.mapFrame = referencedFrame()
        val filtered = aligned(referencedFrame())
        for (processor in listOf(withoutFilter, filtered)) {
            run(processor) {}
            val result = GlobalPosition()
            var available = 0
            var tooOld = 0
            var inFuture = 0

            fun query() {
                for (i in 0 until QUERIES_PER_WINDOW) {
                    // on a sample and between two of them
                    val t = timestamp(SAMPLES - 2 - i % 40) + (i % 3) * 5_000_000L
                    if (processor.getGlobalPositionAt(t, result) ==
                        GlobalPositionStatus.AVAILABLE
                    ) {
                        available++
                    }
                    if (processor.getGlobalPositionAt(timestamp(-1000), result) ==
                        GlobalPositionStatus.TOO_OLD
                    ) {
                        tooOld++
                    }
                    if (processor.getGlobalPositionAt(timestamp(SAMPLES), result) ==
                        GlobalPositionStatus.IN_FUTURE
                    ) {
                        inFuture++
                    }
                }
            }

            query()

            assertEquals(0L, minAllocatedBytes { query() })
            assertTrue(available > 0)
            assertEquals(available, tooOld)
            assertEquals(available, inFuture)
            assertEquals(processor === filtered, result.hasCovariance)
        }
    }

    /**
     * Asserts that submitting and processing global fixes allocates nothing once the first fix of
     * each kind has been processed, with both kinds of covariance axes, for 3D and
     * horizontal-only fixes and with both overloads of the setter. Every fix of the measured
     * windows updates the filter.
     *
     * @param useEcef whether the fixes are given in ECEF instead of geodetic coordinates.
     */
    private fun assertFixesDoNotAllocate(useEcef: Boolean) {
        assumeNoCoverageAgent()
        for (axes in GlobalCovarianceAxes.entries) {
            for (horizontalOnly in listOf(false, true)) {
                assertFixesDoNotAllocate(useEcef, axes, horizontalOnly)
            }
        }
    }

    /**
     * Case of [assertFixesDoNotAllocate] for one kind of fix.
     *
     * @param useEcef whether the fixes are given in ECEF instead of geodetic coordinates.
     * @param axes axes of the covariance of the fixes.
     * @param horizontalOnly whether the fixes have no height.
     */
    private fun assertFixesDoNotAllocate(
        useEcef: Boolean,
        axes: GlobalCovarianceAxes,
        horizontalOnly: Boolean
    ) {
        val frame = referencedFrame()
        val processor = LocalPoseProcessor(
            // every fix is applied, however close to the previous one
            filterSettings = PoseFilterSettings(minPositionFixIntervalSeconds = 0.0),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = frame
        var applied = 0
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            if (it.updateApplied) {
                applied++
            }
        }
        // the device is at rest at the origin of the map
        val converter = GeodeticMapConverter(frame)
        val geodetic = NEDPosition().also { converter.mapToGeodetic(0.0, 0.0, 0.0, it) }
        val ecef = ECEFPosition().also { converter.mapToEcef(0.0, 0.0, 0.0, it) }
        val covariance = Matrix(3, 3).also {
            if (axes == GlobalCovarianceAxes.NED) {
                converter.rotateCovarianceMapToNed(MAP_COVARIANCE, it)
            } else {
                converter.rotateCovarianceMapToEcef(MAP_COVARIANCE, it)
            }
        }
        val fix = GlobalPositionFixMeasurement()
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = restingAccelerometer()
        var index = 0
        var submitted = 0

        fun runWindow() {
            for (i in 0 until SAMPLES_PER_WINDOW) {
                processor.process(attitude, accelerometer, timestamp(index))
                if (index % SAMPLES_PER_FIX == SAMPLES_PER_FIX - 1) {
                    // taken between two past samples
                    val t = timestamp(index - 2) + 5_000_000L
                    // alternates the overload of numbers and the one of a position object
                    val numbers = submitted % 2 == 0
                    if (useEcef && numbers) {
                        fix.setEcef(
                            t, 1, ecef.x, ecef.y, ecef.z, covariance, axes, horizontalOnly
                        )
                    } else if (useEcef) {
                        fix.setEcef(t, 1, ecef, covariance, axes, horizontalOnly)
                    } else if (horizontalOnly || numbers) {
                        fix.setGeodetic(
                            t,
                            1,
                            geodetic.latitude,
                            geodetic.longitude,
                            covariance,
                            if (horizontalOnly) Double.NaN else geodetic.height,
                            axes
                        )
                    } else {
                        fix.setGeodetic(t, 1, geodetic, covariance, axes)
                    }
                    if (processor.enqueue(fix)) {
                        submitted++
                    }
                }
                index++
            }
        }

        repeat(WARM_UP_WINDOWS) { runWindow() }
        val path = "ecef=$useEcef axes=$axes horizontalOnly=$horizontalOnly"
        val appliedBefore = applied
        val submittedBefore = submitted

        assertEquals(path, 0L, minAllocatedBytes { runWindow() })
        assertTrue(path, submitted > submittedBefore)
        assertEquals(path, submitted - submittedBefore, applied - appliedBefore)
    }

    /** Skips the test under the coverage agent, which instruments the code and allocates. */
    private fun assumeNoCoverageAgent() {
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
    }

    /**
     * Checks that a processor with the create option whose heading aiding is not unaligned rejects
     * global fixes, keeps its map and its alignment, and ends as a run without those fixes.
     *
     * @param settings heading aiding settings that leave the unaligned state.
     * @param expectedState state the aiding has when the fixes are processed.
     */
    private fun assertCreationRefused(
        settings: HeadingAidingSettings,
        expectedState: HeadingAidingState
    ) {
        val reference = creating(settings)
        run(reference) {}
        val processor = creating(settings)
        val initial = processor.mapFrame
        val results = collect(processor)
        var created = false
        processor.onMapFrameCreated = { created = true }
        val fix = GlobalPositionFixMeasurement()

        run(processor) {
            assertEquals(expectedState, processor.headingAidingState)
            fix.setGeodetic(timestamp(it), 1, LATITUDE, LONGITUDE, MAP_COVARIANCE, 500.0)
            assertTrue(processor.enqueue(fix))
        }

        assertFalse(created)
        assertSame(initial, processor.mapFrame)
        assertNull(processor.mapFrame.geoReference)
        assertTrue(results.isNotEmpty())
        assertTrue(results.all { it.status == MeasurementStatus.REJECTED_NO_GEO_REFERENCE })
        assertEquals(results.size.toLong(), processor.externalInvalidCount)
        assertEquals(0.0, processor.mapAlignment.yawRad, 0.0)
        assertArrayEquals(position(reference), position(processor), 0.0)
        assertEquals(
            GlobalPositionStatus.NO_GEO_REFERENCE,
            processor.getGlobalPosition(GlobalPosition())
        )
    }

    /** Geo-referenced map frame with the y axis down and the floor 3 m above the origin. */
    private fun referencedFrame() = MapFrame(
        yDown = true,
        floorHeightMeters = 3.0,
        geoReference = MapGeoReference(LATITUDE, LONGITUDE, 500.0, 0.6)
    )

    /** Feeds a device at rest with a map fix at ([X], [Y], [HEIGHT]) every [FIX_PERIOD] samples. */
    private fun feedFixes(processor: LocalPoseProcessor) {
        val fix = PositionFixMeasurement()
        run(processor) {
            fix.set(timestamp(it), 1, X, Y, HEIGHT, MAP_COVARIANCE)
            assertTrue(processor.enqueue(fix))
        }
    }

    /** Result marked so that [assertUntouched] can tell whether a query wrote into it. */
    private fun untouched() = GlobalPosition().also { it.timestampNs = -1L }

    /** Asserts that a result made by [untouched] still holds its marks. */
    private fun assertUntouched(result: GlobalPosition) {
        assertEquals(-1L, result.timestampNs)
        assertEquals(0.0, result.x, 0.0)
        assertFalse(result.hasCovariance)
    }

    /** Asserts that both global positions of [result] are the map position [expected]. */
    private fun assertSamePoint(
        converter: GeodeticMapConverter,
        expected: DoubleArray,
        result: GlobalPosition
    ) {
        val fromGeodetic = DoubleArray(3)
        converter.geodeticToMap(
            result.latitudeRadians,
            result.longitudeRadians,
            result.heightMeters,
            fromGeodetic
        )
        assertArrayEquals(expected, fromGeodetic, POSITION_TOLERANCE)
        val fromEcef = DoubleArray(3)
        converter.ecefToMap(result.x, result.y, result.z, fromEcef)
        assertArrayEquals(expected, fromEcef, POSITION_TOLERANCE)
    }

    /** Asserts that both global covariances of [result] are the rotated map covariance [map]. */
    private fun assertSameCovariance(
        converter: GeodeticMapConverter,
        map: PositionCovariance,
        result: GlobalPosition
    ) {
        assertTrue(result.hasCovariance)
        assertEquals(PositionFrame.LOCAL_NED, result.covarianceNed.frame)
        assertEquals(PositionFrame.ECEF, result.covarianceEcef.frame)
        val mapMatrix = Matrix(3, 3)
        map.getCovariance(mapMatrix)
        val expected = Matrix(3, 3)
        val actual = Matrix(3, 3)
        for (useEcef in listOf(false, true)) {
            if (useEcef) {
                converter.rotateCovarianceMapToEcef(mapMatrix, expected)
                result.covarianceEcef.getCovariance(actual)
            } else {
                converter.rotateCovarianceMapToNed(mapMatrix, expected)
                result.covarianceNed.getCovariance(actual)
            }
            val largest = (0 until 9).maxOf { abs(expected.getElementAtIndex(it)) }
            assertTrue(largest > 0.0)
            for (i in 0 until 9) {
                assertEquals(
                    expected.getElementAtIndex(i),
                    actual.getElementAtIndex(i),
                    RELATIVE_TOLERANCE * largest
                )
            }
        }
    }

    /** Processor with filter whose known alignment with [frame] needs no estimation. */
    private fun aligned(frame: MapFrame): LocalPoseProcessor {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = frame
        return processor
    }

    /** Processor that creates the geo-reference of its map from the first global fix. */
    private fun creating(
        settings: HeadingAidingSettings = HeadingAidingSettings(useMagneticHeading = true)
    ) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(),
        externalSettings = ExternalMeasurementSettings(createGeoReferenceFromFirstFix = true),
        headingAidingSettings = settings
    )

    /** Feeds a device at rest, submitting a fix every [FIX_PERIOD] samples. */
    private fun run(processor: LocalPoseProcessor, submit: (Int) -> Unit) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = restingAccelerometer()
        for (index in 0 until SAMPLES) {
            processor.process(attitude, accelerometer, timestamp(index))
            if (index % FIX_PERIOD == FIX_PERIOD - 1) {
                submit(index)
            }
        }
    }

    /** Accelerometer reading of a level device at rest, in NED. */
    private fun restingAccelerometer() = AccelerometerSensorMeasurement(
        ax = 0.0f,
        ay = 0.0f,
        az = -LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
        sensorType = AccelerometerSensorType.ACCELEROMETER,
        sensorCoordinateSystem = SensorCoordinateSystem.NED
    )

    /** Collects a copy of every result of the external measurements of [processor]. */
    private fun collect(processor: LocalPoseProcessor): ArrayList<ExternalMeasurementResult> {
        val results = ArrayList<ExternalMeasurementResult>()
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            val copy = ExternalMeasurementResult()
            copy.copyFrom(it)
            results.add(copy)
        }
        return results
    }

    /** Current map position `(x, y, height)` of [processor]. */
    private fun position(processor: LocalPoseProcessor): DoubleArray {
        val position = DoubleArray(3)
        processor.getMapPosition(position)
        return position
    }

    /** Timestamp of the sample [index], in nanoseconds, at 50 Hz. */
    private fun timestamp(index: Int) = 1_000_000_000L + index * 20_000_000L

    /** Constants of the tests. */
    private companion object {
        /** Latitude of the map origin, in radians. */
        val LATITUDE = Math.toRadians(45.0)

        /** Longitude of the map origin, in radians. */
        val LONGITUDE = Math.toRadians(2.0)

        /** Map x of the fixes, in meters. */
        const val X = 12.0

        /** Map y of the fixes, in meters. */
        const val Y = -7.0

        /** Height of the fixes above the floor, in meters. */
        const val HEIGHT = 1.2

        /** Samples of a run. */
        const val SAMPLES = 600

        /** Samples between two fixes of a run. */
        const val FIX_PERIOD = 150

        /** Tolerance of positions, in meters. */
        const val POSITION_TOLERANCE = 1e-3

        /** Tolerance of covariances, relative to their largest element. */
        const val RELATIVE_TOLERANCE = 1e-9

        /** Samples of one window in which allocations are measured. */
        const val SAMPLES_PER_WINDOW = 100

        /** Samples between two fixes of the allocation tests. */
        const val SAMPLES_PER_FIX = 5

        /** Windows run before measuring, long enough to pass the first stationary sample. */
        const val WARM_UP_WINDOWS = 5

        /** Queries of one window in which allocations are measured. */
        const val QUERIES_PER_WINDOW = 500

        /** Covariance of the fixes in the map axes, in m². */
        val MAP_COVARIANCE: Matrix =
            covarianceMatrix(4.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
    }
}
