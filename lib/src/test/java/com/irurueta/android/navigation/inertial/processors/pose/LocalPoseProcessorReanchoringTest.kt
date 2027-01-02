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
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurement
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.external.MapPlaneStatus
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/**
 * Re-anchoring of the map of [LocalPoseProcessor], for a device that moves north east at constant
 * velocity from the first sample, with a threshold of [THRESHOLD] meters.
 */
class LocalPoseProcessorReanchoringTest {

    @Test
    fun process_beyondTheThreshold_movesTheOriginAndNotifiesOncePerMove() {
        val processor = processor()
        val events = ArrayList<DoubleArray>()
        var previousTimestamp = 0L
        processor.reanchoringListener = listener { timestampNs, values ->
            assertTrue(timestampNs > previousTimestamp)
            previousTimestamp = timestampNs
            events.add(values)
        }

        run(processor, 0 until 200)

        assertTrue(events.size >= 3)
        assertEquals(events.size, processor.reanchoringCount)
        for (i in 1 until events.size) {
            // the previous origin of a move is the origin of the one before
            assertArrayEquals(
                events[i - 1].copyOfRange(0, 3), events[i].copyOfRange(3, 6), 0.0
            )
        }
        val reference = requireNotNull(processor.mapFrame.geoReference)
        assertEquals(events.last()[0], reference.latitudeRadians, 0.0)
        assertEquals(events.last()[1], reference.longitudeRadians, 0.0)
        // the height of the origin, and so the floor, does not change
        assertEquals(HEIGHT, reference.heightMeters, 0.0)
        val position = DoubleArray(3)
        processor.getMapPosition(position)
        assertTrue(Math.hypot(position[0], position[1]) <= THRESHOLD)
    }

    @Test
    fun process_reanchoring_keepsTheStateReadInGlobalCoordinates() {
        assertGloballyContinuous(processor(), explicitFloorHeight = null)
    }

    @Test
    fun process_reanchoringWithFloorPedestrianAndDistance_keepsTheStateReadInGlobalCoordinates() {
        val processor = processor(
            filterSettings = PoseFilterSettings(floorConstraintEnabled = true),
            pedestrianSettings = PedestrianSettings()
        )
        assertGloballyContinuous(processor, explicitFloorHeight = null)
    }

    @Test
    fun process_reanchoringWithAFloorHeightOfTheCaller_doesNotStepTheHeight() {
        val processor = processor(
            filterSettings = PoseFilterSettings(floorConstraintEnabled = true)
        )
        assertGloballyContinuous(processor, explicitFloorHeight = 0.0)
    }

    @Test
    fun process_farReanchoringWithAFloorHeightOfTheCaller_keepsTheHeightOfTheCaller() {
        for (threshold in FAR_THRESHOLDS) {
            val processor = farProcessor(threshold)
            val heightBefore = DoubleArray(3)
            val heightAfter = DoubleArray(3)
            processor.processorListener =
                LocalPoseProcessor.OnProcessedListener { _, _, _ ->
                    processor.getMapPosition(heightBefore)
                }
            processor.reanchoringListener = listener { _, _ ->
                processor.getMapPosition(heightAfter)
                // the plane was off the surface by more than the threshold of the detector
                assertTrue(abs(heightAfter[2] - heightBefore[2]) > 0.5)
            }

            run(processor, 0 until 8000)

            assertTrue(processor.reanchoringCount >= 2)
            assertEquals(0.0, processor.getFloorReferenceHeight(), 0.0)
            assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
            assertEquals(0.0, processor.suspendedSeconds, 0.0)
            assertEquals(0L, processor.rejectedFloorUpdateCount.toLong())
        }
    }

    @Test
    fun process_farReanchoringWithAFloorHeightOfTheCaller_movesTheHeightToIt() {
        val processor = farProcessor(FAR_THRESHOLDS[0])
        var index = 0
        while (processor.reanchoringCount == 0) {
            run(processor, index..index)
            index++
        }
        val position = DoubleArray(3)
        processor.getMapPosition(position)
        assertTrue(abs(position[2]) > 0.5)

        run(processor, index until index + 500)

        assertEquals(1, processor.reanchoringCount)
        processor.getMapPosition(position)
        assertEquals(0.0, position[2], 0.05)
    }

    @Test
    fun process_farReanchoringJustBeforeAStop_keepsTheFloorHeightOfTheCaller() {
        val processor = farProcessor(FAR_THRESHOLDS[0])
        var index = 0
        while (processor.reanchoringCount == 0) {
            run(processor, index..index)
            index++
        }

        // with a gyroscope the same readings are those of a device at rest
        val gyroscope = GyroscopeSensorMeasurement(
            wx = 0.0f,
            wy = 0.0f,
            wz = 0.0f,
            sensorType = GyroscopeSensorType.GYROSCOPE,
            sensorCoordinateSystem = SensorCoordinateSystem.NED
        )
        var stationary = false
        repeat(200) {
            processor.process(ATTITUDE, accelerometer(), gyroscope, timestamp(index++))
            stationary = stationary || processor.isStationary
        }
        run(processor, index until index + 200)

        assertTrue(stationary)
        assertEquals(0.0, processor.getFloorReferenceHeight(), 0.0)
        assertEquals(0.0, processor.suspendedSeconds, 0.0)
    }

    @Test
    fun process_reanchoringWithBothMarksSet_keepsTheDistance() {
        val processor = processor()
        run(processor, 0 until 5)
        assertTrue(processor.markDistanceStart())
        run(processor, 5 until 10)
        assertTrue(processor.markDistanceEnd())
        val before = DistanceEstimate()
        assertTrue(processor.getDistance(before))

        run(processor, 10 until 200)

        assertTrue(processor.reanchoringCount >= 3)
        val after = DistanceEstimate()
        assertTrue(processor.getDistance(after))
        assertTrue(before.distance3d > 1.0)
        assertEquals(before.distance3d, after.distance3d, POSITION_TOLERANCE)
    }

    @Test
    fun process_afterTheAidingIsLost_stillMovesTheOrigin() {
        val processor = processor(
            settings = HeadingAidingSettings(
                useMagneticHeading = true,
                aidingTimeoutSeconds = 1.0
            )
        )

        run(processor, 0 until 200)

        assertEquals(HeadingAidingState.LOST, processor.headingAidingState)
        assertTrue(processor.reanchoringCount >= 3)
    }

    @Test
    fun process_withoutAReanchoringDistance_neverMoves() {
        val processor = processor(threshold = null)

        run(processor, 0 until 200)

        assertEquals(0, processor.reanchoringCount)
        assertEquals(
            LATITUDE,
            requireNotNull(processor.mapFrame.geoReference).latitudeRadians,
            0.0
        )
    }

    @Test
    fun process_mapOfTheCaller_neverMoves() {
        val processor = processor()
        val frame = MapFrame(geoReference = MapGeoReference.eastNorth(LATITUDE, LONGITUDE, HEIGHT))
        processor.mapFrame = frame
        var events = 0
        processor.reanchoringListener = listener { _, _ -> events++ }

        run(processor, 0 until 200)

        assertSame(frame, processor.mapFrame)
        assertEquals(0, events)
        assertEquals(0, processor.reanchoringCount)
        assertEquals(LATITUDE, requireNotNull(frame.geoReference).latitudeRadians, 0.0)
    }

    @Test
    fun process_queuedMapFix_isConvertedToTheNewMap() {
        val processor = processor()
        val seen = ArrayList<DoubleArray>()
        processor.externalMeasurementUpdater = ExternalMeasurementUpdater { _, measurement: ExternalMeasurement, _, _ ->
            if (measurement.sourceId == QUEUED_SOURCE) {
                val fix = measurement as PositionFixMeasurement
                seen.add(doubleArrayOf(fix.x, fix.y, fix.height))
                true
            } else {
                false
            }
        }
        val expected = NEDPosition()
        var queued = false
        processor.processorListener = LocalPoseProcessor.OnProcessedListener { _, timestampNs, _ ->
            // the sample before a move: queue a fix that is processed after it
            val position = DoubleArray(3)
            processor.getMapPosition(position)
            if (!queued && Math.hypot(position[0], position[1]) > THRESHOLD) {
                queued = true
                GeodeticMapConverter(processor.mapFrame)
                    .mapToGeodetic(3.0, 4.0, 1.0, expected)
                val fix = PositionFixMeasurement()
                fix.set(timestampNs + 100_000_000L, QUEUED_SOURCE, 3.0, 4.0, 1.0, COVARIANCE)
                assertTrue(processor.enqueue(fix))
            }
        }

        run(processor, 0 until 30)

        assertEquals(1, processor.reanchoringCount)
        assertEquals(1, seen.size)
        val geodetic = NEDPosition()
        GeodeticMapConverter(processor.mapFrame)
            .mapToGeodetic(seen[0][0], seen[0][1], seen[0][2], geodetic)
        assertEquals(expected.latitude, geodetic.latitude, ANGLE_TOLERANCE)
        assertEquals(expected.longitude, geodetic.longitude, ANGLE_TOLERANCE)
        assertEquals(expected.height, geodetic.height, POSITION_TOLERANCE)
    }

    @Test
    fun reset_afterAMove_clearsTheCountKeepsTheMapAndMovesItAgain() {
        val processor = processor()
        run(processor, 0 until 30)
        assertEquals(1, processor.reanchoringCount)
        val moved = processor.mapFrame
        val latitude = requireNotNull(moved.geoReference).latitudeRadians

        processor.reset()

        assertEquals(0, processor.reanchoringCount)
        assertSame(moved, processor.mapFrame)
        assertEquals(latitude, requireNotNull(moved.geoReference).latitudeRadians, 0.0)
        // the alignment of the caller (identity, given before the map moved) is the same place
        val geodetic = NEDPosition()
        GeodeticMapConverter(moved).mapToGeodetic(
            processor.mapAlignment.x, processor.mapAlignment.y, 0.0, geodetic
        )
        assertEquals(LATITUDE, geodetic.latitude, 1e-9)
        assertEquals(LONGITUDE, geodetic.longitude, 1e-9)

        // a new run from the new map
        run(processor, 0 until 200, latitude, requireNotNull(moved.geoReference).longitudeRadians)

        assertTrue(processor.reanchoringCount >= 3)
        assertNotSame(LATITUDE, requireNotNull(processor.mapFrame.geoReference).latitudeRadians)
    }

    @Test
    fun reset_afterAMoveWithAKnownAlignment_returnsToThePlaceOfTheAlignment() {
        val source = processor()
        run(source, 0 until 10)
        val processor = processor(settings = HeadingAidingSettings(alignmentKnown = true))
        processor.mapFrame = source.mapFrame
        processor.mapAlignment = MapAlignment().set(3.0, 4.0, 1.0, 0.5)
        val converter = GeodeticMapConverter(source.mapFrame)
        val expected = NEDPosition()
        converter.mapToGeodetic(3.0, 4.0, 1.0, expected)
        val expectedNorth = DoubleArray(3)
        converter.mapToEcefVelocity(cos(0.5), sin(0.5), 0.0, expectedNorth)

        // the second run checks that the alignment put back is converted again
        repeat(2) {
            run(processor, 10 until 200)
            assertTrue(processor.reanchoringCount >= 3)
            assertEquals(0.0, processor.mapAlignment.x, 0.0)

            processor.reset()

            val alignment = processor.mapAlignment
            val moved = GeodeticMapConverter(processor.mapFrame)
            val geodetic = NEDPosition()
            moved.mapToGeodetic(alignment.x, alignment.y, alignment.height, geodetic)
            assertEquals(1.0, alignment.height, 0.0)
            assertEquals(expected.latitude, geodetic.latitude, 1e-9)
            assertEquals(expected.longitude, geodetic.longitude, 1e-9)
            val north = DoubleArray(3)
            moved.mapToEcefVelocity(cos(alignment.yawRad), sin(alignment.yawRad), 0.0, north)
            assertArrayEquals(expectedNorth, north, 1e-3)
        }
    }

    @Test
    fun mapAlignment_givenAfterAMove_isTheOneResetKeeps() {
        val source = processor()
        run(source, 0 until 10)
        val processor = processor(settings = HeadingAidingSettings(alignmentKnown = true))
        processor.mapFrame = source.mapFrame
        run(processor, 10 until 60)
        assertTrue(processor.reanchoringCount >= 1)

        processor.mapAlignment = MapAlignment().set(1.0, 2.0, 3.0, 0.1)
        processor.reset()

        assertEquals(1.0, processor.mapAlignment.x, 0.0)
        assertEquals(2.0, processor.mapAlignment.y, 0.0)
        assertEquals(3.0, processor.mapAlignment.height, 0.0)
        assertEquals(0.1, processor.mapAlignment.yawRad, 0.0)
    }

    @Test
    fun mapFrame_libraryMapOfAnotherProcessor_isMovedByTheNewOne() {
        val first = processor()
        run(first, 0 until 30)
        val second = processor()

        second.mapFrame = first.mapFrame
        val reference = requireNotNull(second.mapFrame.geoReference)
        run(second, 0 until 200, reference.latitudeRadians, reference.longitudeRadians)

        assertTrue(second.reanchoringCount >= 3)
    }

    @Test
    fun mapPlaneStatus_followsTheDistanceFromTheOriginOfAMapOfTheCaller() {
        val processor = processor(velocity = 100.0)
        assertEquals(MapPlaneStatus.NOT_AVAILABLE, processor.mapPlaneStatus)
        val frame = MapFrame(geoReference = MapGeoReference.eastNorth(LATITUDE, LONGITUDE, HEIGHT))
        processor.mapFrame = frame
        val accelerometer = accelerometer()

        processor.process(ATTITUDE, accelerometer, timestamp(0))
        // unaligned
        assertEquals(MapPlaneStatus.NOT_AVAILABLE, processor.mapPlaneStatus)

        run(processor, 1 until 400)
        // about 100 m/s north east for 8 s: 1120 m are passed after 7.9 s
        assertEquals(MapPlaneStatus.WITHIN_RANGE, statusAt(processor, frame, 1119.0))
        assertEquals(MapPlaneStatus.BEYOND_RANGE, statusAt(processor, frame, 1121.0))
        assertEquals(0, processor.reanchoringCount)

        processor.mapFrame = MapFrame()
        assertEquals(MapPlaneStatus.NOT_AVAILABLE, processor.mapPlaneStatus)
    }

    @Test
    fun process_reanchoring_allocatesNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val processor = processor(
            filterSettings = PoseFilterSettings(floorConstraintEnabled = true),
            pedestrianSettings = PedestrianSettings(),
            velocity = 100.0
        )
        // not through listener(): a Kotlin function type would box the timestamp
        var events = 0
        processor.reanchoringListener = object : OnReanchoringListener {
            override fun onReanchored(
                processor: LocalPoseProcessor,
                timestampNs: Long,
                latitudeRadians: Double,
                longitudeRadians: Double,
                heightMeters: Double,
                previousLatitudeRadians: Double,
                previousLongitudeRadians: Double,
                previousHeightMeters: Double
            ) {
                events++
            }
        }
        run(processor, 0 until 10)
        processor.markDistanceStart()
        val accelerometer = accelerometer()
        var index = 10
        val window = {
            for (i in 0 until 100) {
                processor.process(ATTITUDE, accelerometer, timestamp(index++))
            }
        }
        repeat(5) { window() }
        val before = events

        assertEquals(0L, minAllocatedBytes { window() })
        assertTrue(events - before > 100)
    }

    /**
     * Runs the processor and checks at every move that what is read in global coordinates does
     * not change across it.
     */
    private fun assertGloballyContinuous(
        processor: LocalPoseProcessor,
        explicitFloorHeight: Double?
    ) {
        val position = GlobalPosition()
        val past = GlobalPosition()
        val ecef = ECEFFrame()
        val distance = DistanceEstimate()
        var distanceBefore = 0.0
        var pastTimestamp = 0L
        var checked = 0
        processor.processorListener = LocalPoseProcessor.OnProcessedListener { _, timestampNs, _ ->
            // state of the sample in the map it was computed in
            if (processor.getGlobalPosition(position) == GlobalPositionStatus.AVAILABLE) {
                pastTimestamp = timestampNs - 200_000_000L
                processor.getGlobalPositionAt(pastTimestamp, past)
                processor.getEcefFrame(ecef)
                processor.getDistance(distance)
                distanceBefore = distance.distance3d
            }
        }
        processor.reanchoringListener = listener { _, _ ->
            val after = GlobalPosition()
            assertEquals(GlobalPositionStatus.AVAILABLE, processor.getGlobalPosition(after))
            assertSamePosition(position, after)
            val covariance = position.covarianceEcef.covariance
            val largest = covariance.maxOf { abs(it) }
            assertTrue(largest > 0.0)
            assertArrayEquals(covariance, after.covarianceEcef.covariance, 1e-6 * largest)

            if (past.timestampNs == pastTimestamp) {
                val pastAfter = GlobalPosition()
                processor.getGlobalPositionAt(pastTimestamp, pastAfter)
                assertSamePosition(past, pastAfter)
            }

            val ecefAfter = ECEFFrame()
            processor.getEcefFrame(ecefAfter)
            assertEquals(ecef.x, ecefAfter.x, POSITION_TOLERANCE)
            assertEquals(ecef.y, ecefAfter.y, POSITION_TOLERANCE)
            assertEquals(ecef.z, ecefAfter.z, POSITION_TOLERANCE)
            assertEquals(ecef.vx, ecefAfter.vx, 1e-6)
            assertEquals(ecef.vy, ecefAfter.vy, 1e-6)
            assertEquals(ecef.vz, ecefAfter.vz, 1e-6)

            val distanceAfter = DistanceEstimate()
            assertTrue(processor.getDistance(distanceAfter))
            assertEquals(distanceBefore, distanceAfter.distance3d, POSITION_TOLERANCE)
            checked++
        }

        run(processor, 0 until 5)
        explicitFloorHeight?.let { processor.setFloorReferenceHeight(it) }
        assertTrue(processor.markDistanceStart())
        run(processor, 5 until 200)

        assertTrue(checked >= 3)
    }

    /** Asserts that two global positions are equal in ECEF. */
    private fun assertSamePosition(expected: GlobalPosition, actual: GlobalPosition) {
        assertEquals(expected.x, actual.x, POSITION_TOLERANCE)
        assertEquals(expected.y, actual.y, POSITION_TOLERANCE)
        assertEquals(expected.z, actual.z, POSITION_TOLERANCE)
    }

    /** Status with the alignment moved so that the device is [distance] from the map origin. */
    private fun statusAt(
        processor: LocalPoseProcessor,
        frame: MapFrame,
        distance: Double
    ): MapPlaneStatus {
        val position = DoubleArray(3)
        processor.getMapPosition(position)
        assertSame(frame, processor.mapFrame)
        processor.mapAlignment.x += distance - position[0]
        processor.mapAlignment.y -= position[1]
        return processor.mapPlaneStatus
    }

    /** Processor of a level device moving north and east, re-anchoring beyond [threshold]. */
    private fun processor(
        threshold: Double? = THRESHOLD,
        filterSettings: PoseFilterSettings = PoseFilterSettings(),
        pedestrianSettings: PedestrianSettings? = null,
        settings: HeadingAidingSettings = HeadingAidingSettings(useMagneticHeading = true),
        velocity: Double = VELOCITY
    ) = LocalPoseProcessor(
        initialVelocity = NEDVelocity(velocity, velocity, 0.0),
        filterSettings = filterSettings,
        distanceSettings = DistanceSettings(),
        externalSettings = ExternalMeasurementSettings(
            createGeoReferenceFromFirstFix = true,
            reanchoringDistanceMeters = threshold
        ),
        headingAidingSettings = settings,
        pedestrianSettings = pedestrianSettings
    )

    /**
     * Processor of a fast device, with the floor height 0 given by the caller, that re-anchors
     * beyond [threshold], far enough for the plane to be off the surface by more than the
     * threshold of the detector of floor changes. The speed is moderate because the level turns
     * with the move, and at hundreds of meters per second that alone looks like a climb.
     */
    private fun farProcessor(threshold: Double): LocalPoseProcessor {
        val processor = processor(
            threshold = threshold,
            filterSettings = PoseFilterSettings(floorConstraintEnabled = true),
            velocity = FAR_VELOCITY
        )
        processor.setFloorReferenceHeight(0.0)
        return processor
    }

    /**
     * Feeds the samples of [indices] and, at the third one of a run that starts at 0, a global
     * fix at the given place, which creates or uses the map and aligns it.
     */
    private fun run(
        processor: LocalPoseProcessor,
        indices: IntRange,
        latitude: Double = LATITUDE,
        longitude: Double = LONGITUDE
    ) {
        val accelerometer = accelerometer()
        for (index in indices) {
            if (index == 2) {
                val fix = GlobalPositionFixMeasurement()
                fix.setGeodetic(
                    timestamp(index), 1, latitude, longitude, COVARIANCE, HEIGHT
                )
                assertTrue(processor.enqueue(fix))
            }
            processor.process(ATTITUDE, accelerometer, timestamp(index))
        }
    }

    /** Listener of re-anchorings that passes [block] the time and both origins. */
    private fun listener(block: (Long, DoubleArray) -> Unit): OnReanchoringListener {
        return object : OnReanchoringListener {
            override fun onReanchored(
                processor: LocalPoseProcessor,
                timestampNs: Long,
                latitudeRadians: Double,
                longitudeRadians: Double,
                heightMeters: Double,
                previousLatitudeRadians: Double,
                previousLongitudeRadians: Double,
                previousHeightMeters: Double
            ) {
                block(
                    timestampNs,
                    doubleArrayOf(
                        latitudeRadians,
                        longitudeRadians,
                        heightMeters,
                        previousLatitudeRadians,
                        previousLongitudeRadians,
                        previousHeightMeters
                    )
                )
            }
        }
    }

    /** Accelerometer reading of a level device without acceleration, in NED. */
    private fun accelerometer() = AccelerometerSensorMeasurement(
        ax = 0.0f,
        ay = 0.0f,
        az = -LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
        sensorType = AccelerometerSensorType.ACCELEROMETER,
        sensorCoordinateSystem = SensorCoordinateSystem.NED
    )

    /** Timestamp of sample [index] (50 Hz), in nanoseconds. */
    private fun timestamp(index: Int) = 1_000_000_000L + index * 20_000_000L

    /** Constants of the tests. */
    private companion object {
        /** Level attitude facing north. */
        val ATTITUDE = Quaternion(1.0, 0.0, 0.0, 0.0)
        /** Latitude of the first fix, in radians. */
        val LATITUDE = Math.toRadians(45.0)
        /** Longitude of the first fix, in radians. */
        val LONGITUDE = Math.toRadians(2.0)
        /** Height of the first fix above the ellipsoid, in meters. */
        const val HEIGHT = 500.0

        /** Threshold of the re-anchoring, in meters. */
        const val THRESHOLD = 10.0

        /** North and east velocity of the device that moves far, in m/s. */
        const val FAR_VELOCITY = 100.0

        /** Thresholds whose plane is about 1 m and 8 m off the surface at a move, in meters. */
        val FAR_THRESHOLDS = doubleArrayOf(3500.0, 10000.0)

        /** North and east velocity of the device, in m/s. */
        const val VELOCITY = 20.0

        /** Source identifier of the queued fix. */
        const val QUEUED_SOURCE = 7

        /** Tolerance of a position, below the 1 mm of the requirement, in meters. */
        const val POSITION_TOLERANCE = 1e-4
        /** Tolerance of angles, in radians. */
        const val ANGLE_TOLERANCE = 1e-11
        /** Covariance of the fixes, in m². */
        val COVARIANCE = covarianceMatrix(4.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
    }
}
