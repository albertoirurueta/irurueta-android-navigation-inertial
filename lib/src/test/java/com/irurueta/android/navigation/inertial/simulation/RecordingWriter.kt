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
 * Besides sensor events it writes the radio lines of the format: access points, Wi-Fi RTT ranges
 * and position fixes, in meters and in the map frame of a floor plan. Numbers are written with
 * [Double.toString], which the reader parses back to the same value. The writer does not order the
 * lines nor check the rules between them (increasing timestamps, unique access point identifiers);
 * [RecordingReader] rejects a recording that breaks them.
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
     * Writes one Wi-Fi RTT range as the line
     * `RANGE,timestampNs,deliveryTimestampNs,accessPointId,distance,std` (nanoseconds and meters).
     *
     * @param range range to write.
     * @throws IllegalArgumentException if the access point identifier contains a comma, which is
     * the column separator.
     */
    fun write(range: RecordedRange) {
        requireNoComma(range.accessPointId)
        writer.write(
            "${RecordingReader.RANGE_ID},${range.timestampNs},${range.deliveryTimestampNs}," +
                    "${range.accessPointId},${range.distanceMeters},${range.stdMeters}\n"
        )
    }

    /**
     * Writes one position fix as the line
     * `POSITION_FIX,timestampNs,deliveryTimestampNs,floor,x,y,z,c00,c01,c02,c11,c12,c22`
     * (nanoseconds, meters and m², map frame).
     *
     * Only the upper triangle of the covariance is written (elements 0, 1, 2, 4, 5 and 8 of the
     * row-major matrix): the matrix is symmetric, and the lower triangle is not checked.
     *
     * @param fix fix to write.
     */
    fun write(fix: RecordedPositionFix) {
        val sb = StringBuilder()
        sb.append(RecordingReader.POSITION_FIX_ID).append(',').append(fix.timestampNs)
            .append(',').append(fix.deliveryTimestampNs).append(',').append(fix.floor)
        for (v in fix.positionMap) sb.append(',').append(v)
        for (index in UPPER_TRIANGLE) sb.append(',').append(fix.covariance[index])
        sb.append('\n')
        writer.write(sb.toString())
    }

    /**
     * Writes one access point as the line `ACCESS_POINT,id,x,y,z,positionStd` (meters, map frame).
     *
     * @param accessPoint access point to write.
     * @throws IllegalArgumentException if the identifier contains a comma, which is the column
     * separator.
     */
    fun write(accessPoint: RecordedAccessPoint) {
        requireNoComma(accessPoint.id)
        val sb = StringBuilder()
        sb.append(RecordingReader.ACCESS_POINT_ID).append(',').append(accessPoint.id)
        for (v in accessPoint.positionMap) sb.append(',').append(v)
        sb.append(',').append(accessPoint.positionStdMeters).append('\n')
        writer.write(sb.toString())
    }

    /**
     * Writes a checkpoint tap as `CHECKPOINT,timestampNs,id`.
     *
     * @param checkpoint checkpoint to write.
     */
    fun write(checkpoint: RecordedCheckpoint) {
        writer.write("${RecordingReader.CHECKPOINT_ID},${checkpoint.timestampNs},${checkpoint.id}\n")
    }

    /**
     * Writes an option of the run as `OPTION,timestampNs,name,value`.
     *
     * @param option option to write.
     */
    fun write(option: RecordedOption) {
        writer.write("${RecordingReader.OPTION_ID},${option.timestampNs},${option.name},${option.value}\n")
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
     * Writes every access point of a floor plan, in the order of the plan, with its position in
     * the map frame and its position standard deviation. The frame itself (origin, yaw, floor) is
     * not stored: ranges and fixes are replayed in map coordinates.
     *
     * @param floorPlan floor plan whose access points are written.
     * @throws IllegalArgumentException if an identifier contains a comma.
     */
    fun writeFloorPlan(floorPlan: FloorPlan) {
        for (ap in floorPlan.accessPoints) {
            write(RecordedAccessPoint(ap.id, ap.positionMap, ap.positionStdMeters))
        }
    }

    /**
     * Writes simulated ranges in list order, keeping what a device reports: the measured distance
     * and the reported standard deviation ([SimulatedRange.reportedStdMeters]). The ground truth
     * (true distance, non-line-of-sight and outlier flags) is not written.
     *
     * @param ranges simulated ranges.
     * @throws IllegalArgumentException if an access point identifier contains a comma.
     */
    fun writeRanges(ranges: List<SimulatedRange>) {
        for (r in ranges) {
            write(
                RecordedRange(
                    r.accessPointId,
                    r.timestampNs,
                    r.deliveryTimestampNs,
                    r.distanceMeters,
                    r.reportedStdMeters
                )
            )
        }
    }

    /**
     * Writes simulated position fixes in list order, keeping what a device reports: the estimated
     * position, its covariance and the floor. The ground truth (true position) and the access
     * points used are not written.
     *
     * @param fixes simulated fixes.
     */
    fun writeFixes(fixes: List<SimulatedPositionFix>) {
        for (f in fixes) {
            write(
                RecordedPositionFix(
                    f.timestampNs, f.deliveryTimestampNs, f.floor, f.positionMap, f.covariance
                )
            )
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

    private fun requireNoComma(id: String) {
        require(!id.contains(',')) { "access point id cannot contain a comma: $id" }
    }

    private companion object {
        /** Indices of the upper triangle of a row-major 3x3 matrix, by rows. */
        val UPPER_TRIANGLE = intArrayOf(0, 1, 2, 4, 5, 8)
    }
}
