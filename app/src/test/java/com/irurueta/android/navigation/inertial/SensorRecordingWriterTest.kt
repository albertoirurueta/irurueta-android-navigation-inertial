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
}
