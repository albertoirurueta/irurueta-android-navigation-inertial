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

import java.io.Writer

/**
 * Writes recordings in the format documented in [RecordingReader]. The sample app recorder mirrors
 * this implementation.
 *
 * The header is written on construction. Commas in [deviceModel] are replaced by spaces.
 *
 * @property writer destination of the text; closed by [close].
 * @param deviceModel device model text stored in the header.
 * @param rateHz nominal sampling rate stored in the header.
 */
class RecordingWriter(private val writer: Writer, deviceModel: String, rateHz: Int) : AutoCloseable {

    init {
        writer.write(
            "format=${RecordingReader.SUPPORTED_FORMAT},device=${deviceModel.replace(',', ' ')}," +
                    "rateHz=$rateHz\n"
        )
    }

    /**
     * Writes one event as a line.
     *
     * @param event event to write.
     * @throws IllegalArgumentException if the event carries bias on a sensor type without bias.
     */
    fun write(event: RecordedEvent) {
        require(event.bias == null || event.sensorType.hasBias) {
            "${event.sensorType.id} cannot carry bias columns"
        }
        val sb = StringBuilder()
        sb.append(event.sensorType.id).append(',').append(event.timestampNs)
        for (v in event.values) sb.append(',').append(v)
        event.bias?.let { for (v in it) sb.append(',').append(v) }
        sb.append('\n')
        writer.write(sb.toString())
    }

    /**
     * Writes every event of a simulated stream as calibrated accelerometer, magnetometer and gyroscope events
     * in that order per sample.
     *
     * @param samples simulated samples.
     */
    fun writeSamples(samples: List<SimulatedSample>) {
        for (s in samples) {
            write(RecordedEvent(RecordedSensorType.ACCELEROMETER, s.timestampNs, s.accelerometer))
            write(RecordedEvent(RecordedSensorType.MAGNETOMETER, s.timestampNs, s.magnetometer))
            write(RecordedEvent(RecordedSensorType.GRAVITY, s.timestampNs, s.gravity))
            write(RecordedEvent(RecordedSensorType.GYROSCOPE, s.timestampNs, s.gyroscope))
        }
    }

    /**
     * Flushes the underlying writer.
     */
    fun flush() = writer.flush()

    /**
     * Closes the underlying writer.
     */
    override fun close() = writer.close()
}
