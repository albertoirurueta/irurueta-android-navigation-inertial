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

    private fun read(text: String) = RecordingReader.read(StringReader(text))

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
        assertEquals(samples.size * 3, recording.events.size)
        val first = recording.events[0]
        assertEquals(RecordedSensorType.ACCELEROMETER, first.sensorType)
        assertEquals(samples[0].timestampNs, first.timestampNs)
        assertArrayEquals(samples[0].accelerometer, first.values, 0.0)
        assertNull(first.bias)
        assertArrayEquals(samples[1].gyroscope, recording.events[5].values, 0.0)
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
        assertTrue(frame.toAccelerometerGravityGyroscopeMagnetometer().timestamp == 6L)
        assertEquals(
            0.03f, frame.toGravityGyroscopeMagnetometer().gyroscopeMeasurement?.bz ?: 0.0f, 1e-6f
        )
    }
}
