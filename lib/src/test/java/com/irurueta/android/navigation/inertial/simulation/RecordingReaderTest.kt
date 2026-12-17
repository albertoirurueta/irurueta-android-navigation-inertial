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
package com.irurueta.android.navigation.inertial.simulation

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.io.StringReader
import java.io.StringWriter

class RecordingReaderTest {

    @Test
    fun roundTrip_preservesEvents() {
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(1.0), 50, ImuErrorModel.TYPICAL_PHONE
        )
        val out = StringWriter()
        RecordingWriter(out, "Pixel, 8", 50).use {
            it.writeSamples(samples)
            it.flush()
        }

        val recording = read(out.toString())

        assertEquals(1, recording.formatVersion)
        assertEquals("Pixel  8", recording.deviceModel)
        assertEquals(50, recording.rateHz)
        assertEquals(samples.size * 4, recording.events.size)
        val first = recording.events[0]
        assertEquals(RecordedSensorType.ACCELEROMETER, first.sensorType)
        assertEquals(samples[0].timestampNs, first.timestampNs)
        assertArrayEquals(samples[0].accelerometer, first.values, 0.0)
        assertNull(first.bias)
        assertArrayEquals(samples[1].gyroscope, recording.events[7].values, 0.0)
    }

    @Test
    fun uncalibratedBiasColumns_areParsedAndWritten() {
        val out = StringWriter()
        val writer = RecordingWriter(out, "dev", 100)
        writer.write(
            RecordedEvent(
                RecordedSensorType.GYROSCOPE_UNCALIBRATED, 5L,
                doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(0.1, 0.2, 0.3)
            )
        )
        writer.close()

        val recording = read(out.toString())

        val event = recording.events[0]
        assertEquals(RecordedSensorType.GYROSCOPE_UNCALIBRATED, event.sensorType)
        assertArrayEquals(doubleArrayOf(0.1, 0.2, 0.3), event.bias!!, 0.0)
    }

    @Test
    fun writer_rejectsBiasOnCalibratedSensor() {
        val writer = RecordingWriter(StringWriter(), "dev", 100)

        assertThrows(IllegalArgumentException::class.java) {
            writer.write(
                RecordedEvent(
                    RecordedSensorType.GYROSCOPE, 5L,
                    doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(0.1, 0.2, 0.3)
                )
            )
        }
    }

    @Test
    fun versionMismatch_isRejected() {
        assertThrows(IllegalArgumentException::class.java) {
            read("format=2,device=x,rateHz=50\nACCELEROMETER,1,0,0,9.8\n")
        }
    }

    @Test
    fun malformedHeader_isRejected() {
        assertThrows(IllegalArgumentException::class.java) { read("") }
        assertThrows(IllegalArgumentException::class.java) { read("garbage\n") }
        assertThrows(IllegalArgumentException::class.java) { read("device=x,rateHz=50\n") }
        assertThrows(IllegalArgumentException::class.java) { read("format=1,device=x\n") }
        assertThrows(IllegalArgumentException::class.java) { read("format=a,rateHz=5\n") }
    }

    @Test
    fun malformedLines_areRejected() {
        val header = "format=1,device=x,rateHz=50\n"
        val bad = listOf(
            "ACCELEROMETER,1,0,0",
            "ACCELEROMETER,1,0,0,1,2",
            "UNKNOWN,1,0,0,1",
            "ACCELEROMETER,abc,0,0,1",
            "ACCELEROMETER,1,0,x,1",
            "ACCELEROMETER,1,0,NaN,1",
            "ACCELEROMETER,1,0,0,1,0,0,0"
        )
        for (line in bad) {
            assertThrows(line, IllegalArgumentException::class.java) { read(header + line + "\n") }
        }
    }

    @Test
    fun nonMonotonicTimestamps_areRejectedPerSensor() {
        val header = "format=1,device=x,rateHz=50\n"

        assertThrows(IllegalArgumentException::class.java) {
            read(header + "ACCELEROMETER,10,0,0,1\nACCELEROMETER,10,0,0,1\n")
        }
        // interleaved sensors with different clocks are fine as long as each increases
        val recording = read(
            header + "ACCELEROMETER,10,0,0,1\n\nGYROSCOPE,5,0,0,0\nACCELEROMETER,11,0,0,1\n"
        )
        assertEquals(3, recording.events.size)
    }

    @Test
    fun readFile_andMissingResource() {
        val file = File.createTempFile("recording", ".csv")
        try {
            file.writeText("format=1,device=x,rateHz=50\nGRAVITY,1,0,0,9.8\n")
            assertEquals(RecordedSensorType.GRAVITY, RecordingReader.read(file).events[0].sensorType)
        } finally {
            file.delete()
        }
        assertThrows(IllegalArgumentException::class.java) {
            RecordingReader.readResource("recordings/missing.csv")
        }
        assertNull(RecordedSensorType.fromId("nope"))
    }

    @Test
    fun replay_ofBundledRecording_matchesSimulatedStream() {
        val recording = RecordingReader.readResource("recordings/static_flat_sample.csv")
        val frames = RecordingReplay.toFrames(recording)
        val simulated = SensorStreamSimulator.simulate(Trajectories.staticFlat(3.0), 50)

        assertEquals(simulated.size, frames.size)
        for (i in simulated.indices) {
            val a = frames[i].toAccelerometerGyroscopeMagnetometer()
            val b = simulated[i].toSyncedAccelerometerGyroscopeMagnetometer()
            assertEquals(b.timestamp, a.timestamp)
            assertEquals(b.accelerometerMeasurement?.az, a.accelerometerMeasurement?.az)
            assertEquals(b.gyroscopeMeasurement?.wx, a.gyroscopeMeasurement?.wx)
            assertEquals(b.magnetometerMeasurement?.by, a.magnetometerMeasurement?.by)
        }
    }

    @Test
    fun replay_skipsGyroscopeEventsUntilAllSensorsSeen_andUsesGravityAndBias() {
        val text = "format=1,device=x,rateHz=50\n" +
                "GYROSCOPE,1,0,0,0\n" +
                "ACCELEROMETER_UNCALIBRATED,2,0,0,9.8,0.1,0.2,0.3\n" +
                "GYROSCOPE,3,0,0,0\n" +
                "MAGNETOMETER_UNCALIBRATED,4,1,2,3,0.5,0.5,0.5\n" +
                "GRAVITY,5,0,0,9.81\n" +
                "GYROSCOPE_UNCALIBRATED,6,0,0,1,0.01,0.02,0.03\n"

        val frames = RecordingReplay.toFrames(read(text))

        assertEquals(1, frames.size)
        val frame = frames[0]
        assertEquals(6L, frame.timestampNs)
        assertNotNull(frame.gravity)
        assertNotNull(frame.accelerometerBias)
        assertTrue(frame.toAccelerometerGyroscopeMagnetometer().timestamp == 6L)
        assertEquals(
            0.03f, frame.toGravityGyroscopeMagnetometer().gyroscopeMeasurement?.bz ?: 0.0f, 1e-6f
        )
    }

    @Test
    fun roundTrip_preservesImuAccessPointsRangesAndFixes() {
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(1.0), 50, ImuErrorModel.TYPICAL_PHONE
        )
        val plan = FloorPlans.office()
        val firstId = plan.accessPoints[0].id
        val secondId = plan.accessPoints[1].id
        val ranges = listOf(
            simulatedRange(firstId, START + 100L, START + 150L, 3.25, 0.3),
            // a range of another access point may be older than the previous line
            simulatedRange(secondId, START + 50L, START + 50L, -0.125, 0.0),
            simulatedRange(firstId, START + 200L, START + 260L, 1.0 / 3.0, 0.45)
        )
        val fixes = listOf(
            simulatedFix(START + 300L, START + 400L, doubleArrayOf(1.5, -2.25, 1.1 / 3.0), 0),
            simulatedFix(START + 500L, START + 500L, doubleArrayOf(4.0, 5.0, 1.2), -2)
        )
        val out = StringWriter()
        RecordingWriter(out, "sim", 50).use {
            it.writeFloorPlan(plan)
            it.writeSamples(samples)
            it.writeRanges(ranges)
            it.writeFixes(fixes)
            it.flush()
        }

        val recording = read(out.toString())

        assertEquals(1, recording.formatVersion)
        assertEquals(samples.size * 4, recording.events.size)
        assertEquals(samples[0].timestampNs, recording.events[0].timestampNs)
        assertArrayEquals(samples[0].accelerometer, recording.events[0].values, 0.0)

        assertEquals(plan.accessPoints.size, recording.accessPoints.size)
        for (i in plan.accessPoints.indices) {
            val expected = plan.accessPoints[i]
            val actual = recording.accessPoints[i]
            assertEquals(expected.id, actual.id)
            assertArrayEquals(expected.positionMap, actual.positionMap, 0.0)
            assertEquals(expected.positionStdMeters, actual.positionStdMeters, 0.0)
        }

        assertEquals(ranges.size, recording.ranges.size)
        for (i in ranges.indices) {
            val expected = ranges[i]
            val actual = recording.ranges[i]
            assertEquals(expected.accessPointId, actual.accessPointId)
            assertEquals(expected.timestampNs, actual.timestampNs)
            assertEquals(expected.deliveryTimestampNs, actual.deliveryTimestampNs)
            // the measured values are stored, not the truth
            assertEquals(expected.distanceMeters, actual.distanceMeters, 0.0)
            assertEquals(expected.reportedStdMeters, actual.stdMeters, 0.0)
        }

        assertEquals(fixes.size, recording.fixes.size)
        for (i in fixes.indices) {
            val expected = fixes[i]
            val actual = recording.fixes[i]
            assertEquals(expected.timestampNs, actual.timestampNs)
            assertEquals(expected.deliveryTimestampNs, actual.deliveryTimestampNs)
            assertEquals(expected.floor, actual.floor)
            assertArrayEquals(expected.positionMap, actual.positionMap, 0.0)
            assertArrayEquals(expected.covariance, actual.covariance, 0.0)
        }
    }

    @Test
    fun recordedValues_roundTripThroughTheirOwnWriteMethods() {
        val out = StringWriter()
        val writer = RecordingWriter(out, "dev", 100)
        writer.write(RecordedAccessPoint("ap 1", doubleArrayOf(1.0, 2.0, 2.5), 0.05))
        writer.write(RecordedRange("ap 1", 10L, 12L, 4.5, 0.2))
        writer.write(RecordedPositionFix(20L, 21L, 3, doubleArrayOf(1.0, 2.0, 3.0), COVARIANCE))
        writer.close()

        assertEquals(
            "format=1,device=dev,rateHz=100\n" +
                    "ACCESS_POINT,ap 1,1.0,2.0,2.5,0.05\n" +
                    "RANGE,10,12,ap 1,4.5,0.2\n" +
                    "POSITION_FIX,20,21,3,1.0,2.0,3.0,0.04,0.01,-0.002,0.09,0.003,0.25\n",
            out.toString()
        )
        val recording = read(out.toString())
        assertTrue(recording.events.isEmpty())
        assertEquals("ap 1", recording.accessPoints[0].id)
        assertArrayEquals(doubleArrayOf(1.0, 2.0, 2.5), recording.accessPoints[0].positionMap, 0.0)
        assertEquals(0.05, recording.accessPoints[0].positionStdMeters, 0.0)
        assertEquals("ap 1", recording.ranges[0].accessPointId)
        assertEquals(10L, recording.ranges[0].timestampNs)
        assertEquals(12L, recording.ranges[0].deliveryTimestampNs)
        assertEquals(4.5, recording.ranges[0].distanceMeters, 0.0)
        assertEquals(0.2, recording.ranges[0].stdMeters, 0.0)
        assertEquals(20L, recording.fixes[0].timestampNs)
        assertEquals(21L, recording.fixes[0].deliveryTimestampNs)
        assertEquals(3, recording.fixes[0].floor)
        assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0), recording.fixes[0].positionMap, 0.0)
        assertArrayEquals(COVARIANCE, recording.fixes[0].covariance, 0.0)
    }

    @Test
    fun checkpoints_roundTripThroughTheirOwnWriteMethod() {
        val out = StringWriter()
        val writer = RecordingWriter(out, "dev", 100)
        writer.write(RecordedCheckpoint(10L, "c 1"))
        writer.write(RecordedCheckpoint(10L, "c2"))
        writer.write(RecordedCheckpoint(30L, "c3"))
        writer.close()

        assertEquals(
            "format=1,device=dev,rateHz=100\nCHECKPOINT,10,c 1\nCHECKPOINT,10,c2\nCHECKPOINT,30,c3\n",
            out.toString()
        )
        val recording = read(out.toString())
        assertEquals(1, recording.formatVersion)
        assertEquals(3, recording.checkpoints.size)
        assertEquals(10L, recording.checkpoints[0].timestampNs)
        assertEquals("c 1", recording.checkpoints[0].id)
        assertEquals("c3", recording.checkpoints[2].id)
    }

    @Test
    fun appRecorderGoldenRecording_isByteIdenticalToTheFixtureWriterAndParsesBack() {
        // The same text is asserted against the app SensorRecordingWriter in its own test (app).
        val out = StringWriter()
        RecordingWriter(out, "Pixel,8", 100).use {
            it.write(RecordedEvent(RecordedSensorType.ACCELEROMETER, 5L, doubleArrayOf(0.5, -1.0, 9.81)))
            it.write(RecordedAccessPoint("ap 1", doubleArrayOf(1.0, 2.0, 2.5), 0.05))
            it.write(RecordedRange("ap 1", 10L, 12L, 4.5, 0.2))
            it.write(RecordedPositionFix(20L, 21L, 3, doubleArrayOf(1.0, 2.0, 3.0), COVARIANCE))
            it.write(RecordedCheckpoint(30L, "c1"))
            it.write(RecordedCheckpoint(30L, "c2"))
            it.write(RecordedOption(40L, "pedestrian", "true"))
        }

        assertEquals(APP_GOLDEN, out.toString())
        val recording = read(APP_GOLDEN)
        assertEquals("Pixel 8", recording.deviceModel)
        assertEquals(1, recording.events.size)
        assertEquals(1, recording.accessPoints.size)
        assertEquals(1, recording.ranges.size)
        assertEquals(1, recording.fixes.size)
        assertEquals(listOf("c1", "c2"), recording.checkpoints.map { it.id })
        assertEquals(1, recording.options.size)
        assertEquals(40L, recording.options[0].timestampNs)
        assertEquals("pedestrian", recording.options[0].name)
        assertEquals("true", recording.options[0].value)
        assertEquals("OPTION", RecordingReader.OPTION_ID)
        assertEquals("ACCESS_POINT", RecordingReader.ACCESS_POINT_ID)
        assertEquals("RANGE", RecordingReader.RANGE_ID)
        assertEquals("POSITION_FIX", RecordingReader.POSITION_FIX_ID)
        assertEquals("CHECKPOINT", RecordingReader.CHECKPOINT_ID)
        assertEquals(1, RecordingReader.SUPPORTED_FORMAT)
    }

    @Test
    fun options_invalidLines_areRejected() {
        assertThrows(IllegalArgumentException::class.java) { read(HEADER + "OPTION,20,a,1\nOPTION,10,b,2\n") }
        assertThrows(IllegalArgumentException::class.java) { read(HEADER + "OPTION,1,a\n") }
        assertThrows(IllegalArgumentException::class.java) { read(HEADER + "OPTION,1,,x\n") }
        assertEquals("", read(HEADER + "OPTION,1,a,\n").options[0].value)
    }

    @Test
    fun checkpoints_decreasingTimestamp_isRejected() {
        val e = assertThrows(IllegalArgumentException::class.java) {
            read(HEADER + "CHECKPOINT,20,a\nCHECKPOINT,10,b\n")
        }
        assertTrue(e.message!!.contains("line 3"))
    }

    @Test
    fun checkpoints_malformedLines_areRejected() {
        assertThrows(IllegalArgumentException::class.java) { read(HEADER + "CHECKPOINT,1\n") }
        assertThrows(IllegalArgumentException::class.java) { read(HEADER + "CHECKPOINT,x,a\n") }
        assertThrows(IllegalArgumentException::class.java) { read(HEADER + "CHECKPOINT,1,\n") }
        assertThrows(IllegalArgumentException::class.java) { RecordedCheckpoint(1L, "") }
        assertThrows(IllegalArgumentException::class.java) { RecordedCheckpoint(1L, "a,b") }
    }

    @Test
    fun checkpoints_areIndependentOfSensorEventsAndOtherRadioLines() {
        val recording = read(
            HEADER + "ACCELEROMETER,5,0,0,9\nCHECKPOINT,3,a\nRANGE,1,1,ap,2.0,0.1\n"
        )

        assertEquals(1, recording.events.size)
        assertEquals(1, recording.ranges.size)
        assertEquals(1, recording.checkpoints.size)
    }

    @Test
    fun recordingWithoutCheckpoints_hasNone() {
        assertTrue(read(HEADER).checkpoints.isEmpty())
    }

    @Test
    fun positionFix_covarianceIsReadFromTheUpperTriangle() {
        val recording = read(HEADER + "POSITION_FIX,1,1,0,0,0,0,1,2,3,4,5,6\n")

        assertArrayEquals(
            doubleArrayOf(1.0, 2.0, 3.0, 2.0, 4.0, 5.0, 3.0, 5.0, 6.0),
            recording.fixes[0].covariance,
            0.0
        )
    }

    @Test
    fun recordingWithoutRadioLines_hasEmptyLists() {
        val recording = read(HEADER + "ACCELEROMETER,1,0,0,9.8\nGYROSCOPE,1,0,0,0\n")

        assertEquals(2, recording.events.size)
        assertTrue(recording.ranges.isEmpty())
        assertTrue(recording.fixes.isEmpty())
        assertTrue(recording.accessPoints.isEmpty())

        val direct = Recording(1, "x", 50, emptyList())
        assertTrue(direct.ranges.isEmpty())
        assertTrue(direct.fixes.isEmpty())
        assertTrue(direct.accessPoints.isEmpty())
    }

    @Test
    fun bundledRecording_stillParsesWithoutRadioData() {
        val recording = RecordingReader.readResource("recordings/static_flat_sample.csv")

        assertEquals(RecordingReader.SUPPORTED_FORMAT, recording.formatVersion)
        assertTrue(recording.events.isNotEmpty())
        assertTrue(recording.ranges.isEmpty())
        assertTrue(recording.fixes.isEmpty())
        assertTrue(recording.accessPoints.isEmpty())
    }

    @Test
    fun rangeOfUnknownAccessPoint_isAccepted_andLineOrderIsFree() {
        val recording = read(
            HEADER +
                    "RANGE,10,10,unknown,2.5,0.1\n" +
                    "RANGE,11,15,late,2.5,0.1\n" +
                    "ACCESS_POINT,late,1,2,3,0\n"
        )

        assertEquals(2, recording.ranges.size)
        assertEquals("unknown", recording.ranges[0].accessPointId)
        assertEquals(1, recording.accessPoints.size)
        assertEquals("late", recording.accessPoints[0].id)
    }

    @Test
    fun radioLines_withWrongColumnCount_areRejected() {
        assertLineRejected("ACCESS_POINT,a,1,2,3", 2)
        assertLineRejected("ACCESS_POINT,a,1,2,3,0.1,7", 2)
        assertLineRejected("RANGE,1,1,a,2.0", 2)
        assertLineRejected("RANGE,1,1,a,2.0,0.1,7", 2)
        assertLineRejected("POSITION_FIX,1,1,0,0,0,0,1,0,0,1,0", 2)
        assertLineRejected("POSITION_FIX,1,1,0,0,0,0,1,0,0,1,0,1,7", 2)
        // the full 3x3 matrix is not the format
        assertLineRejected("POSITION_FIX,1,1,0,0,0,0,1,0,0,0,1,0,0,0,1", 2)
    }

    @Test
    fun radioLines_withInvalidNumbers_areRejected() {
        val bad = listOf(
            "ACCESS_POINT,a,NaN,2,3,0.1",
            "ACCESS_POINT,a,1,Infinity,3,0.1",
            "ACCESS_POINT,a,1,2,x,0.1",
            "ACCESS_POINT,a,1,2,3,NaN",
            "ACCESS_POINT,,1,2,3,0.1",
            "RANGE,abc,1,a,2.0,0.1",
            "RANGE,1,1.5,a,2.0,0.1",
            "RANGE,1,1,a,NaN,0.1",
            "RANGE,1,1,a,2.0,-Infinity",
            "RANGE,1,1,,2.0,0.1",
            "POSITION_FIX,x,1,0,0,0,0,1,0,0,1,0,1",
            "POSITION_FIX,1,x,0,0,0,0,1,0,0,1,0,1",
            "POSITION_FIX,1,1,0.5,0,0,0,1,0,0,1,0,1",
            "POSITION_FIX,1,1,0,NaN,0,0,1,0,0,1,0,1",
            "POSITION_FIX,1,1,0,0,0,0,1,0,0,1,0,Infinity"
        )
        for (line in bad) {
            assertLineRejected(line, 2)
        }
    }

    @Test
    fun negativeStandardDeviation_isRejected() {
        assertLineRejected("ACCESS_POINT,a,1,2,3,-0.1", 2)
        assertLineRejected("RANGE,1,1,a,2.0,-0.1", 2)
        // zero is a valid standard deviation
        val recording = read(HEADER + "ACCESS_POINT,a,1,2,3,0\nRANGE,1,1,a,2.0,0\n")
        assertEquals(0.0, recording.accessPoints[0].positionStdMeters, 0.0)
        assertEquals(0.0, recording.ranges[0].stdMeters, 0.0)
    }

    @Test
    fun deliveryBeforeMeasurement_isRejected() {
        assertLineRejected("RANGE,10,9,a,2.0,0.1", 2)
        assertLineRejected("POSITION_FIX,10,9,0,0,0,0,1,0,0,1,0,1", 2)
    }

    @Test
    fun nonMonotonicRangeTimestamps_areRejectedPerAccessPoint() {
        assertRejected(HEADER + "RANGE,10,10,a,2.0,0.1\nRANGE,10,11,a,2.0,0.1\n", 3)
        assertRejected(
            HEADER + "RANGE,10,10,a,2.0,0.1\nRANGE,5,5,b,2.0,0.1\n\nRANGE,9,20,a,2.0,0.1\n", 5
        )
        // each access point has its own clock check
        val recording = read(
            HEADER + "RANGE,10,10,a,2.0,0.1\nRANGE,5,5,b,2.0,0.1\nRANGE,11,11,a,2.0,0.1\n"
        )
        assertEquals(3, recording.ranges.size)
    }

    @Test
    fun nonMonotonicFixTimestamps_areRejected() {
        val fix = "POSITION_FIX,10,10,0,0,0,0,1,0,0,1,0,1\n"

        assertRejected(HEADER + fix + fix, 3)
        assertRejected(HEADER + fix + "POSITION_FIX,9,30,1,0,0,0,1,0,0,1,0,1\n", 3)
        assertEquals(
            2, read(HEADER + fix + "POSITION_FIX,11,11,0,0,0,0,1,0,0,1,0,1\n").fixes.size
        )
    }

    @Test
    fun duplicatedAccessPointId_isRejected() {
        assertRejected(HEADER + "ACCESS_POINT,a,1,2,3,0.1\nACCESS_POINT,a,4,5,6,0.1\n", 3)
    }

    @Test
    fun writer_rejectsIdWithComma() {
        val out = StringWriter()
        val writer = RecordingWriter(out, "dev", 100)
        val before = out.toString()

        assertThrows(IllegalArgumentException::class.java) {
            writer.write(RecordedAccessPoint("a,b", doubleArrayOf(1.0, 2.0, 3.0), 0.1))
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.write(RecordedRange("a,b", 1L, 1L, 2.0, 0.1))
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeRanges(listOf(simulatedRange("a,b", 1L, 1L, 2.0, 0.1)))
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeFloorPlan(
                FloorPlan(
                    MapFrame(doubleArrayOf(0.0, 0.0, 0.0)),
                    listOf(AccessPoint("a,b", doubleArrayOf(1.0, 2.0, 3.0)))
                )
            )
        }
        // nothing is written for a rejected value
        assertEquals(before, out.toString())
    }

    @Test
    fun recordedValues_rejectWrongArraySizes() {
        assertThrows(IllegalArgumentException::class.java) {
            RecordedAccessPoint("a", doubleArrayOf(1.0, 2.0), 0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            RecordedPositionFix(1L, 1L, 0, doubleArrayOf(1.0, 2.0), COVARIANCE)
        }
        assertThrows(IllegalArgumentException::class.java) {
            RecordedPositionFix(1L, 1L, 0, doubleArrayOf(1.0, 2.0, 3.0), DoubleArray(6))
        }
    }

    private fun read(text: String) = RecordingReader.read(StringReader(text))

    /**
     * Asserts that a recording made of the header and one line is rejected naming that line.
     */
    private fun assertLineRejected(line: String, lineNumber: Int) {
        assertRejected(HEADER + line + "\n", lineNumber)
    }

    /**
     * Asserts that a recording is rejected and that the message names the given line number.
     */
    private fun assertRejected(text: String, lineNumber: Int) {
        val error = assertThrows(text, IllegalArgumentException::class.java) { read(text) }
        val message = error.message ?: ""
        assertTrue("$text -> $message", message.startsWith("line $lineNumber:"))
    }

    /**
     * A simulated range whose truth fields differ from the measured ones, so a writer that stored
     * the truth would fail the round trip.
     */
    private fun simulatedRange(
        accessPointId: String,
        timestampNs: Long,
        deliveryTimestampNs: Long,
        distanceMeters: Double,
        reportedStdMeters: Double
    ) = SimulatedRange(
        accessPointId,
        timestampNs,
        deliveryTimestampNs,
        distanceMeters,
        reportedStdMeters,
        distanceMeters + 10.0,
        nonLineOfSight = true,
        outlier = true
    )

    /**
     * A simulated fix with a symmetric covariance and a true position that differs from the
     * estimated one.
     */
    private fun simulatedFix(
        timestampNs: Long,
        deliveryTimestampNs: Long,
        positionMap: DoubleArray,
        floor: Int
    ) = SimulatedPositionFix(
        timestampNs,
        deliveryTimestampNs,
        positionMap,
        COVARIANCE.copyOf(),
        floor,
        doubleArrayOf(positionMap[0] + 10.0, positionMap[1] + 10.0, positionMap[2] + 10.0),
        listOf("a", "b", "c")
    )

    private companion object {
        /** Header of the hand-written recordings. */
        const val HEADER = "format=1,device=x,rateHz=50\n"

        /** Time base of the simulated radio measurements, that of the IMU samples. */
        const val START = SensorStreamSimulator.START_TIMESTAMP_NS

        /** Text written by the app `SensorRecordingWriter` for the same events (golden string). */
        const val APP_GOLDEN = "format=1,device=Pixel 8,rateHz=100\n" +
                "ACCELEROMETER,5,0.5,-1.0,9.81\n" +
                "ACCESS_POINT,ap 1,1.0,2.0,2.5,0.05\n" +
                "RANGE,10,12,ap 1,4.5,0.2\n" +
                "POSITION_FIX,20,21,3,1.0,2.0,3.0,0.04,0.01,-0.002,0.09,0.003,0.25\n" +
                "CHECKPOINT,30,c1\n" +
                "CHECKPOINT,30,c2\n" +
                "OPTION,40,pedestrian,true\n"

        /** A symmetric row-major 3x3 covariance, in m². */
        val COVARIANCE = doubleArrayOf(
            0.04, 0.01, -0.002,
            0.01, 0.09, 0.003,
            -0.002, 0.003, 0.25
        )
    }
}
