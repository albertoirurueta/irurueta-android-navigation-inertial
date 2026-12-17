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
 * A fused location run also writes, in the same time base as the sensor events, access points
 * (`ACCESS_POINT,id,x,y,z,positionStd`), Wi-Fi RTT ranges
 * (`RANGE,timestampNs,deliveryTimestampNs,accessPointId,distance,std`), position fixes
 * (`POSITION_FIX,timestampNs,deliveryTimestampNs,floor,x,y,z,c00,c01,c02,c11,c12,c22`, the upper
 * triangle of the 3x3 covariance by rows), checkpoint taps (`CHECKPOINT,timestampNs,id`) and the options the run
 * used (`OPTION,timestampNs,name,value`). The
 * format version stays 1. Numbers are written with `Double.toString`, exactly as the library test
 * fixture `RecordingWriter` does, so both writers produce the same bytes for the same events.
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
     * Number of lines written so far (sensor events and radio or checkpoint lines).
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
     * Writes one access point of the floor plan.
     *
     * @param id access point identifier; not empty and without commas.
     * @param positionMap position `[x, y, height]` in the map frame, in meters.
     * @param positionStdMeters standard deviation of each position component, in meters.
     * @throws IllegalArgumentException if [id] is empty or contains a comma, or [positionMap] does
     * not have 3 elements.
     */
    fun writeAccessPoint(id: String, positionMap: DoubleArray, positionStdMeters: Double) {
        requireId(id, "access point")
        require(positionMap.size == POSITION_SIZE) { "positionMap must have 3 elements" }
        val sb = StringBuilder()
        sb.append(ACCESS_POINT_ID).append(',').append(id)
        for (v in positionMap) sb.append(',').append(v)
        sb.append(',').append(positionStdMeters).append('\n')
        writeLine(sb)
    }

    /**
     * Writes one Wi-Fi RTT range.
     *
     * @param timestampNs time of the measurement, in nanoseconds.
     * @param deliveryTimestampNs time at which the application received the range, in nanoseconds.
     * @param accessPointId identifier of the access point; not empty and without commas.
     * @param distanceMeters measured distance, in meters.
     * @param stdMeters reported standard deviation of the distance, in meters.
     * @throws IllegalArgumentException if [accessPointId] is invalid or the timestamp is not
     * strictly greater than the previous range of the same access point.
     */
    fun writeRange(
        timestampNs: Long,
        deliveryTimestampNs: Long,
        accessPointId: String,
        distanceMeters: Double,
        stdMeters: Double
    ) {
        requireId(accessPointId, "access point")
        val key = "$RANGE_ID/$accessPointId"
        requireIncreasing(key, timestampNs, "ranges of access point $accessPointId")
        writeLine(
            StringBuilder().append(RANGE_ID).append(',').append(timestampNs).append(',')
                .append(deliveryTimestampNs).append(',').append(accessPointId).append(',')
                .append(distanceMeters).append(',').append(stdMeters).append('\n')
        )
    }

    /**
     * Writes one position fix.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param deliveryTimestampNs time at which the application received the fix, in nanoseconds.
     * @param floor integer index of the floor.
     * @param positionMap position `[x, y, z]` in the map frame, in meters.
     * @param covariance symmetric 3x3 covariance in m², row-major (9 elements); only the upper
     * triangle is written.
     * @throws IllegalArgumentException if an array has the wrong size or the timestamp is not
     * strictly greater than the previous fix.
     */
    fun writeFix(
        timestampNs: Long,
        deliveryTimestampNs: Long,
        floor: Int,
        positionMap: DoubleArray,
        covariance: DoubleArray
    ) {
        require(positionMap.size == POSITION_SIZE) { "positionMap must have 3 elements" }
        require(covariance.size == COVARIANCE_SIZE) { "covariance must have 9 elements" }
        requireIncreasing(POSITION_FIX_ID, timestampNs, "position fixes")
        val sb = StringBuilder()
        sb.append(POSITION_FIX_ID).append(',').append(timestampNs).append(',')
            .append(deliveryTimestampNs).append(',').append(floor)
        for (v in positionMap) sb.append(',').append(v)
        for (index in UPPER_TRIANGLE) sb.append(',').append(covariance[index])
        sb.append('\n')
        writeLine(sb)
    }

    /**
     * Writes one checkpoint tap.
     *
     * @param timestampNs time of the tap, in nanoseconds.
     * @param id identifier of the surveyed checkpoint; not empty and without commas.
     * @throws IllegalArgumentException if [id] is invalid or the timestamp is lower than that of
     * the previous checkpoint.
     */
    fun writeCheckpoint(timestampNs: Long, id: String) {
        requireId(id, "checkpoint")
        val last = lastTimestamps[CHECKPOINT_ID]
        require(last == null || timestampNs >= last) { "checkpoint timestamps must not decrease" }
        lastTimestamps[CHECKPOINT_ID] = timestampNs
        writeLine(
            StringBuilder().append(CHECKPOINT_ID).append(',').append(timestampNs).append(',')
                .append(id).append('\n')
        )
    }

    /**
     * Writes one option of the run, so that a replay can use the same settings.
     *
     * @param timestampNs time at which the option was set, in nanoseconds.
     * @param name name of the option; not empty and without commas.
     * @param value value of the option; without commas or line breaks.
     * @throws IllegalArgumentException if [name] or [value] is invalid or the timestamp is lower than that of
     * the previous option.
     */
    fun writeOption(timestampNs: Long, name: String, value: String) {
        requireId(name, "option")
        require(value.none { it == ',' || it == '\n' || it == '\r' }) { "invalid option value" }
        val last = lastTimestamps[OPTION_ID]
        require(last == null || timestampNs >= last) { "option timestamps must not decrease" }
        lastTimestamps[OPTION_ID] = timestampNs
        writeLine(
            StringBuilder().append(OPTION_ID).append(',').append(timestampNs).append(',').append(name)
                .append(',').append(value).append('\n')
        )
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

    private fun requireId(id: String, what: String) {
        require(id.isNotEmpty()) { "$what id cannot be empty" }
        require(!id.contains(',')) { "$what id cannot contain a comma: $id" }
    }

    private fun requireIncreasing(key: String, timestampNs: Long, what: String) {
        val last = lastTimestamps[key]
        require(last == null || timestampNs > last) { "timestamps of $what must be strictly increasing" }
        lastTimestamps[key] = timestampNs
    }

    private fun writeLine(line: StringBuilder) {
        output.write(line.toString().toByteArray(Charsets.UTF_8))
        count++
    }

    companion object {
        /**
         * Recording format version written in the header.
         */
        const val FORMAT = 1

        /**
         * Line type identifier of an access point.
         */
        const val ACCESS_POINT_ID = "ACCESS_POINT"

        /**
         * Line type identifier of a Wi-Fi RTT range.
         */
        const val RANGE_ID = "RANGE"

        /**
         * Line type identifier of a position fix.
         */
        const val POSITION_FIX_ID = "POSITION_FIX"

        /**
         * Line type identifier of a checkpoint tap.
         */
        const val CHECKPOINT_ID = "CHECKPOINT"

        /**
         * Line type identifier of an option of the run (`OPTION,timestampNs,name,value`).
         */
        const val OPTION_ID = "OPTION"

        private const val POSITION_SIZE = 3

        private const val COVARIANCE_SIZE = 9

        /** Row-major indices of the upper triangle of a 3x3 matrix. */
        private val UPPER_TRIANGLE = intArrayOf(0, 1, 2, 4, 5, 8)
    }
}
