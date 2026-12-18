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

import java.io.ByteArrayOutputStream
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

class SensorRecordingWriterTest {

    private fun lines(out: ByteArrayOutputStream) = out.toString("UTF-8").trimEnd().split("\n")

    @Test
    fun header_isWrittenOnConstruction() {
        val out = ByteArrayOutputStream()
        SensorRecordingWriter(out, "Pixel,7", 200)

        assertEquals(listOf("format=1,device=Pixel 7,rateHz=200"), lines(out))
    }

    @Test
    fun write_producesExpectedLineFormat() {
        val out = ByteArrayOutputStream()
        val writer = SensorRecordingWriter(out, "dev", 50)

        writer.write("ACCELEROMETER", 1000L, floatArrayOf(0.5f, -1.0f, 9.81f))
        writer.write("GYROSCOPE_UNCALIBRATED", 1000L, floatArrayOf(1f, 2f, 3f), floatArrayOf(0.1f, 0.2f, 0.3f))

        assertEquals(
            listOf(
                "format=1,device=dev,rateHz=50",
                "ACCELEROMETER,1000,0.5,-1.0,9.81",
                "GYROSCOPE_UNCALIBRATED,1000,1.0,2.0,3.0,0.1,0.2,0.3"
            ),
            lines(out)
        )
        assertEquals(2L, writer.count)
    }

    @Test
    fun write_timestampsMustIncreasePerSensorType() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)
        writer.write("ACCELEROMETER", 10L, floatArrayOf(0f, 0f, 0f))
        // other sensor types are independent
        writer.write("GYROSCOPE", 5L, floatArrayOf(0f, 0f, 0f))
        writer.write("ACCELEROMETER", 11L, floatArrayOf(0f, 0f, 0f))

        assertThrows(IllegalArgumentException::class.java) {
            writer.write("ACCELEROMETER", 11L, floatArrayOf(0f, 0f, 0f))
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.write("ACCELEROMETER", 3L, floatArrayOf(0f, 0f, 0f))
        }
        assertEquals(3L, writer.count)
    }

    @Test
    fun write_invalidSizes_throw() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)

        assertThrows(IllegalArgumentException::class.java) {
            writer.write("ACCELEROMETER", 1L, floatArrayOf(0f, 0f))
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.write("ACCELEROMETER", 1L, floatArrayOf(0f, 0f, 0f), floatArrayOf(0f))
        }
    }

    @Test
    fun radioLines_matchTheGoldenRecordingOfTheFixtureWriter() {
        val out = ByteArrayOutputStream()
        val writer = SensorRecordingWriter(out, "Pixel,8", 100)

        writer.write("ACCELEROMETER", 5L, floatArrayOf(0.5f, -1.0f, 9.81f))
        writer.writeAccessPoint("ap 1", doubleArrayOf(1.0, 2.0, 2.5), 0.05)
        writer.writeRange(10L, 12L, "ap 1", 4.5, 0.2)
        writer.writeFix(20L, 21L, 3, doubleArrayOf(1.0, 2.0, 3.0), COVARIANCE)
        writer.writeCheckpoint(30L, "c1")
        writer.writeCheckpoint(30L, "c2")
        writer.writeOption(40L, "pedestrian", "true")

        // The same text is asserted against the fixture writer in RecordingReaderTest (lib).
        assertEquals(GOLDEN, out.toString("UTF-8"))
        assertEquals(7L, writer.count)
    }

    @Test
    fun formatConstants_matchTheReaderFormat() {
        assertEquals(1, SensorRecordingWriter.FORMAT)
        assertEquals("ACCESS_POINT", SensorRecordingWriter.ACCESS_POINT_ID)
        assertEquals("RANGE", SensorRecordingWriter.RANGE_ID)
        assertEquals("POSITION_FIX", SensorRecordingWriter.POSITION_FIX_ID)
        assertEquals("CHECKPOINT", SensorRecordingWriter.CHECKPOINT_ID)
        assertEquals("OPTION", SensorRecordingWriter.OPTION_ID)
    }

    @Test
    fun writeOption_rejectsInvalidValuesAndDecreasingTimestamps() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)
        writer.writeOption(10L, "a", "1")
        writer.writeOption(10L, "b", "")

        assertThrows(IllegalArgumentException::class.java) { writer.writeOption(9L, "c", "1") }
        assertThrows(IllegalArgumentException::class.java) { writer.writeOption(11L, "", "1") }
        assertThrows(IllegalArgumentException::class.java) { writer.writeOption(11L, "c", "1,2") }
        assertEquals(2L, writer.count)
    }

    @Test
    fun writeAccessPoint_invalidArguments_throw() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)

        assertThrows(IllegalArgumentException::class.java) {
            writer.writeAccessPoint("", doubleArrayOf(0.0, 0.0, 0.0), 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeAccessPoint("a,b", doubleArrayOf(0.0, 0.0, 0.0), 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeAccessPoint("a", doubleArrayOf(0.0, 0.0), 0.0)
        }
        assertEquals(0L, writer.count)
    }

    @Test
    fun writeRange_timestampsMustIncreasePerAccessPoint() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)
        writer.writeRange(10L, 11L, "a", 1.0, 0.1)
        // other access points are independent
        writer.writeRange(5L, 6L, "b", 1.0, 0.1)
        writer.writeRange(11L, 12L, "a", 1.0, 0.1)

        assertThrows(IllegalArgumentException::class.java) {
            writer.writeRange(11L, 12L, "a", 1.0, 0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeRange(1L, 2L, "", 1.0, 0.1)
        }
        assertEquals(3L, writer.count)
    }

    @Test
    fun writeFix_invalidArguments_throw() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)
        writer.writeFix(10L, 11L, 0, doubleArrayOf(0.0, 0.0, 0.0), COVARIANCE)

        assertThrows(IllegalArgumentException::class.java) {
            writer.writeFix(10L, 11L, 0, doubleArrayOf(0.0, 0.0, 0.0), COVARIANCE)
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeFix(20L, 21L, 0, doubleArrayOf(0.0, 0.0), COVARIANCE)
        }
        assertThrows(IllegalArgumentException::class.java) {
            writer.writeFix(20L, 21L, 0, doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(1.0))
        }
        assertEquals(1L, writer.count)
    }

    @Test
    fun writeCheckpoint_allowsEqualButNotDecreasingTimestamps() {
        val writer = SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50)
        writer.writeCheckpoint(10L, "a")
        writer.writeCheckpoint(10L, "b")

        assertThrows(IllegalArgumentException::class.java) { writer.writeCheckpoint(9L, "c") }
        assertThrows(IllegalArgumentException::class.java) { writer.writeCheckpoint(11L, "") }
        assertThrows(IllegalArgumentException::class.java) { writer.writeCheckpoint(11L, "a,b") }
        assertEquals(2L, writer.count)
    }

    @Test
    fun close_flushesAndClosesStream() {
        var closed = false
        val out = object : ByteArrayOutputStream() {
            override fun close() {
                closed = true
            }
        }
        SensorRecordingWriter(out, "dev", 50).close()

        assertEquals(true, closed)
    }

    @Test
    fun flush_doesNotThrow() {
        SensorRecordingWriter(ByteArrayOutputStream(), "dev", 50).flush()
    }

    private companion object {
        /** A symmetric row-major 3x3 covariance, in m². */
        val COVARIANCE = doubleArrayOf(
            0.04, 0.01, -0.002,
            0.01, 0.09, 0.003,
            -0.002, 0.003, 0.25
        )

        const val GOLDEN = "format=1,device=Pixel 8,rateHz=100\n" +
                "ACCELEROMETER,5,0.5,-1.0,9.81\n" +
                "ACCESS_POINT,ap 1,1.0,2.0,2.5,0.05\n" +
                "RANGE,10,12,ap 1,4.5,0.2\n" +
                "POSITION_FIX,20,21,3,1.0,2.0,3.0,0.04,0.01,-0.002,0.09,0.003,0.25\n" +
                "CHECKPOINT,30,c1\n" +
                "CHECKPOINT,30,c2\n" +
                "OPTION,40,pedestrian,true\n"
    }
}
