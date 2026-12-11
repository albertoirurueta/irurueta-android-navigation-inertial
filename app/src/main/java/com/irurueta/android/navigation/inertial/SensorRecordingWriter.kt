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

import java.io.OutputStream

/**
 * Writes raw sensor events to a stream using the recording CSV format that the library test
 * fixture (`RecordingReader`) reads.
 *
 * Format (UTF-8): a header line `format=1,device=<model>,rateHz=<rate>` followed by one line per
 * event `sensorType,timestampNs,v0,v1,v2[,bias0,bias1,bias2]`. Sensor type identifiers are
 * `ACCELEROMETER`, `GYROSCOPE`, `MAGNETOMETER`, `GRAVITY` and `ROTATION_VECTOR` (plus the `_UNCALIBRATED`
 * variants, which carry bias columns). Units are m/s², rad/s and µT; timestamps are nanoseconds
 * and must be strictly increasing for each sensor type.
 *
 * This class is pure Kotlin so it can be used from a background thread and unit tested. It is
 * not thread safe: use it from a single thread.
 *
 * @param output destination stream; closed by [close].
 * @param deviceModel device model written in the header (commas are replaced by spaces).
 * @param rateHz nominal sampling rate written in the header.
 */
class SensorRecordingWriter(
    private val output: OutputStream,
    deviceModel: String,
    rateHz: Int
) : AutoCloseable {

    private val lastTimestamps = HashMap<String, Long>()

    /**
     * Number of events written so far.
     */
    @Volatile
    var count: Long = 0
        private set

    init {
        output.write(
            "format=$FORMAT,device=${deviceModel.replace(',', ' ')},rateHz=$rateHz\n"
                .toByteArray(Charsets.UTF_8)
        )
    }

    /**
     * Writes one event.
     *
     * @param sensorType sensor type identifier (e.g. `ACCELEROMETER`).
     * @param timestampNs event timestamp in nanoseconds.
     * @param values the 3 sensor values.
     * @param bias optional 3 bias values (uncalibrated sensors only).
     * @throws IllegalArgumentException if values or bias do not have 3 elements, or if the
     * timestamp is not strictly greater than the previous one of the same sensor type.
     */
    fun write(sensorType: String, timestampNs: Long, values: FloatArray, bias: FloatArray? = null) {
        require(values.size == 3) { "values must have 3 elements" }
        require(bias == null || bias.size == 3) { "bias must have 3 elements" }
        val last = lastTimestamps[sensorType]
        require(last == null || timestampNs > last) {
            "timestamps of $sensorType must be strictly increasing"
        }
        lastTimestamps[sensorType] = timestampNs

        val sb = StringBuilder()
        sb.append(sensorType).append(',').append(timestampNs)
        for (v in values) sb.append(',').append(v)
        if (bias != null) for (v in bias) sb.append(',').append(v)
        sb.append('\n')
        output.write(sb.toString().toByteArray(Charsets.UTF_8))
        count++
    }

    /**
     * Flushes the underlying stream.
     */
    fun flush() = output.flush()

    /**
     * Flushes and closes the underlying stream.
     */
    override fun close() {
        output.flush()
        output.close()
    }

    companion object {
        /**
         * Recording format version written in the header.
         */
        const val FORMAT = 1
    }
}
