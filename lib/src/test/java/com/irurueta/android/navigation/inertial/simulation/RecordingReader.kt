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

import java.io.BufferedReader
import java.io.File
import java.io.Reader

/**
 * Raw sensor types that can be stored in a recording.
 *
 * @property id identifier written in the first column of each recording line.
 * @property hasBias true if lines of this type may carry 3 extra bias columns.
 */
enum class RecordedSensorType(val id: String, val hasBias: Boolean) {
    /** Calibrated accelerometer, m/s². */
    ACCELEROMETER("ACCELEROMETER", false),

    /** Uncalibrated accelerometer, m/s², with estimated bias. */
    ACCELEROMETER_UNCALIBRATED("ACCELEROMETER_UNCALIBRATED", true),

    /** Gravity sensor, m/s². */
    GRAVITY("GRAVITY", false),

    /** Calibrated gyroscope, rad/s. */
    GYROSCOPE("GYROSCOPE", false),

    /** Uncalibrated gyroscope, rad/s, with estimated drift. */
    GYROSCOPE_UNCALIBRATED("GYROSCOPE_UNCALIBRATED", true),

    /** Calibrated magnetometer, µT. */
    MAGNETOMETER("MAGNETOMETER", false),

    /** Uncalibrated magnetometer, µT, with hard-iron estimate. */
    MAGNETOMETER_UNCALIBRATED("MAGNETOMETER_UNCALIBRATED", true),

    /**
     * Android rotation vector (`TYPE_ROTATION_VECTOR`): first 3 components `[x, y, z]` of the unit
     * quaternion `[x, y, z, w]` of the device attitude in ENU. `w` is `sqrt(1 - x² - y² - z²)`.
     */
    ROTATION_VECTOR("ROTATION_VECTOR", false);

    companion object {
        /**
         * Finds a type by its identifier.
         *
         * @param id identifier as written in a recording.
         * @return the type or null if unknown.
         */
        fun fromId(id: String): RecordedSensorType? = entries.firstOrNull { it.id == id }
    }
}

/**
 * One raw sensor event of a recording.
 *
 * @property sensorType sensor that produced the event.
 * @property timestampNs event timestamp in nanoseconds.
 * @property values sensor values `[v0, v1, v2]` in Android units and device frame.
 * @property bias optional bias values `[b0, b1, b2]` (uncalibrated sensors), or null.
 */
class RecordedEvent(
    val sensorType: RecordedSensorType,
    val timestampNs: Long,
    val values: DoubleArray,
    val bias: DoubleArray? = null
)

/**
 * A parsed recording.
 *
 * @property formatVersion format version found in the header.
 * @property deviceModel device model text of the header.
 * @property rateHz nominal sampling rate of the header, in Hz.
 * @property events events in file order.
 */
class Recording(
    val formatVersion: Int,
    val deviceModel: String,
    val rateHz: Int,
    val events: List<RecordedEvent>
)

/**
 * Parses recordings written by [RecordingWriter] or by the sample app recorder.
 *
 * Format (UTF-8 CSV): the first line is the header `format=1,device=<model>,rateHz=<rate>`; every
 * following non-empty line is `sensorType,timestampNs,v0,v1,v2[,bias0,bias1,bias2]`. Bias columns
 * are only valid for uncalibrated sensor types. Timestamps must be strictly increasing per sensor
 * type.
 */
object RecordingReader {

    /**
     * Format version understood by this reader.
     */
    const val SUPPORTED_FORMAT = 1

    /**
     * Parses a recording.
     *
     * @param reader source of the recording text.
     * @return parsed recording.
     * @throws IllegalArgumentException if the header is missing or malformed, the format version is
     * unsupported, a line is malformed or timestamps are not increasing per sensor.
     */
    fun read(reader: Reader): Recording {
        val lines = BufferedReader(reader).readLines()
        require(lines.isNotEmpty()) { "recording is empty" }
        val header = parseHeader(lines[0])
        val last = HashMap<RecordedSensorType, Long>()
        val events = ArrayList<RecordedEvent>(lines.size - 1)
        for (i in 1 until lines.size) {
            val line = lines[i].trim()
            if (line.isEmpty()) continue
            val event = parseEvent(line, i + 1)
            val previous = last[event.sensorType]
            require(previous == null || event.timestampNs > previous) {
                "line ${i + 1}: non-monotonic timestamp for ${event.sensorType.id}"
            }
            last[event.sensorType] = event.timestampNs
            events.add(event)
        }
        return Recording(header.first, header.second, header.third, events)
    }

    /**
     * Parses a recording stored in a file.
     *
     * @param file file to read.
     * @return parsed recording.
     * @throws IllegalArgumentException see [read].
     */
    fun read(file: File): Recording = file.reader(Charsets.UTF_8).use { read(it) }

    /**
     * Parses a recording stored as a classpath resource (for example
     * `recordings/static_flat_sample.csv`).
     *
     * @param resourcePath resource path.
     * @return parsed recording.
     * @throws IllegalArgumentException if the resource does not exist or is invalid.
     */
    fun readResource(resourcePath: String): Recording {
        val stream = RecordingReader::class.java.classLoader?.getResourceAsStream(resourcePath)
        requireNotNull(stream) { "resource not found: $resourcePath" }
        return stream.reader(Charsets.UTF_8).use { read(it) }
    }

    private fun parseHeader(line: String): Triple<Int, String, Int> {
        val fields = line.trim().split(',')
        val map = HashMap<String, String>()
        for (f in fields) {
            val idx = f.indexOf('=')
            require(idx > 0) { "malformed header: $line" }
            map[f.substring(0, idx).trim()] = f.substring(idx + 1).trim()
        }
        val version = map["format"]?.toIntOrNull()
        requireNotNull(version) { "header has no valid format version: $line" }
        require(version == SUPPORTED_FORMAT) { "unsupported format version $version" }
        val rate = map["rateHz"]?.toIntOrNull()
        requireNotNull(rate) { "header has no valid rateHz: $line" }
        return Triple(version, map["device"] ?: "", rate)
    }

    private fun parseEvent(line: String, lineNumber: Int): RecordedEvent {
        val fields = line.split(',').map { it.trim() }
        require(fields.size == 5 || fields.size == 8) {
            "line $lineNumber: expected 5 or 8 columns but found ${fields.size}"
        }
        val type = RecordedSensorType.fromId(fields[0])
        requireNotNull(type) { "line $lineNumber: unknown sensor type ${fields[0]}" }
        val timestamp = fields[1].toLongOrNull()
        requireNotNull(timestamp) { "line $lineNumber: invalid timestamp ${fields[1]}" }
        val numbers = DoubleArray(fields.size - 2) {
            val v = fields[it + 2].toDoubleOrNull()
            require(v != null && v.isFinite()) { "line $lineNumber: invalid value ${fields[it + 2]}" }
            v
        }
        require(numbers.size == 3 || type.hasBias) {
            "line $lineNumber: bias columns not allowed for ${type.id}"
        }
        return RecordedEvent(
            type,
            timestamp,
            numbers.copyOfRange(0, 3),
            if (numbers.size == 6) numbers.copyOfRange(3, 6) else null
        )
    }
}
