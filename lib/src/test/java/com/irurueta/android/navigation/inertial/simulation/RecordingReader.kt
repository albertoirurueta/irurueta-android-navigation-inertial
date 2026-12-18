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
 * One Wi-Fi RTT range of a recording (a `RANGE` line): the distance measured from the device to an
 * access point. It holds only what a device reports, not the ground truth of a [SimulatedRange].
 *
 * Both times are in the time base of the sensor events of the recording, in nanoseconds:
 * [timestampNs] is when the distance was measured and [deliveryTimestampNs] is when the application
 * received it.
 *
 * @property accessPointId identifier of the access point. A recording may have no
 * [RecordedAccessPoint] with this identifier, because a device may not know where it is.
 * @property timestampNs time of the measurement, in nanoseconds.
 * @property deliveryTimestampNs time at which the application received the range, in nanoseconds;
 * not before [timestampNs].
 * @property distanceMeters measured distance, in meters. It can be negative (a short distance with
 * a negative error is not clipped).
 * @property stdMeters standard deviation reported for [distanceMeters], in meters; not negative.
 */
class RecordedRange(
    val accessPointId: String,
    val timestampNs: Long,
    val deliveryTimestampNs: Long,
    val distanceMeters: Double,
    val stdMeters: Double
)

/**
 * One absolute position fix of a recording (a `POSITION_FIX` line) in the map frame of a floor plan
 * ([MapFrame]). It holds only what a device reports, not the ground truth of a
 * [SimulatedPositionFix].
 *
 * Both times are in the time base of the sensor events of the recording, in nanoseconds.
 *
 * @property timestampNs time the fix refers to, in nanoseconds.
 * @property deliveryTimestampNs time at which the application received the fix, in nanoseconds; not
 * before [timestampNs].
 * @property floor index of the floor of the plan ([MapFrame.floor]).
 * @property positionMap position `[x, y, height above the floor]` in the map frame, in meters.
 * @property covariance covariance of [positionMap]: a row-major 3x3 matrix (9 elements, element
 * `(i, j)` at index `3 i + j`) in the map frame, in m². Only its upper triangle is stored in a
 * recording, so a fix that was read is exactly symmetric.
 * @throws IllegalArgumentException if [positionMap] does not have 3 elements or [covariance] does
 * not have 9.
 */
class RecordedPositionFix(
    val timestampNs: Long,
    val deliveryTimestampNs: Long,
    val floor: Int,
    val positionMap: DoubleArray,
    val covariance: DoubleArray
) {
    init {
        require(positionMap.size == POSITION_SIZE) { "positionMap must have 3 elements" }
        require(covariance.size == COVARIANCE_SIZE) { "covariance must have 9 elements" }
    }
}

/**
 * One access point of a recording (an `ACCESS_POINT` line): where a responder named by the
 * [RecordedRange]s is, which is needed to replay them. It mirrors [AccessPoint].
 *
 * @property id identifier of the access point, unique in a recording.
 * @property positionMap position `[x, y, height above the floor]` in the map frame, in meters.
 * @property positionStdMeters standard deviation of each component of [positionMap], in meters; not
 * negative.
 * @throws IllegalArgumentException if [positionMap] does not have 3 elements.
 */
class RecordedAccessPoint(
    val id: String,
    val positionMap: DoubleArray,
    val positionStdMeters: Double
) {
    init {
        require(positionMap.size == POSITION_SIZE) { "positionMap must have 3 elements" }
    }
}

/**
 * One checkpoint tap of a recording: the instant at which the person carrying the device marked a
 * surveyed point (ground truth) of the floor plan.
 *
 * @property timestampNs time of the tap in nanoseconds, in the time base of the sensor events.
 * @property id identifier of the surveyed checkpoint; not empty and without commas.
 */
class RecordedCheckpoint(val timestampNs: Long, val id: String) {
    init {
        require(id.isNotEmpty()) { "checkpoint id cannot be empty" }
        require(!id.contains(',')) { "checkpoint id cannot contain a comma: $id" }
    }
}

/**
 * One option of the run that a recording was made with, as the sample app writes it (the names of
 * `FusedLocationOptions.recordedValues` of the app). A change of options while recording writes them all again
 * with a later timestamp.
 *
 * @property timestampNs time at which the option was set, in nanoseconds, in the time base of the sensor events.
 * @property name name of the option; not empty and without commas.
 * @property value value of the option, as text.
 */
class RecordedOption(val timestampNs: Long, val name: String, val value: String) {
    init {
        require(name.isNotEmpty()) { "option name cannot be empty" }
        require(!name.contains(',') && !value.contains(',')) { "option name and value cannot contain commas" }
    }
}

/**
 * A parsed recording.
 *
 * @property formatVersion format version found in the header.
 * @property deviceModel device model text of the header.
 * @property rateHz nominal sampling rate of the header, in Hz.
 * @property events sensor events in file order.
 * @property ranges Wi-Fi RTT ranges in file order; empty if the recording has none.
 * @property fixes position fixes in file order; empty if the recording has none.
 * @property accessPoints access points in file order; empty if the recording has none.
 * @property checkpoints checkpoint taps in file order; empty if the recording has none.
 * @property options options of the run in file order; empty if the recording has none (recordings made before
 * they were written).
 */
class Recording(
    val formatVersion: Int,
    val deviceModel: String,
    val rateHz: Int,
    val events: List<RecordedEvent>,
    val ranges: List<RecordedRange> = emptyList(),
    val fixes: List<RecordedPositionFix> = emptyList(),
    val accessPoints: List<RecordedAccessPoint> = emptyList(),
    val checkpoints: List<RecordedCheckpoint> = emptyList(),
    val options: List<RecordedOption> = emptyList()
)

/**
 * Parses recordings written by [RecordingWriter] or by the sample app recorder.
 *
 * Format (UTF-8 CSV): the first line is the header `format=1,device=<model>,rateHz=<rate>`; every
 * following non-empty line is one record, and its first field says which:
 *
 * ```
 * sensorType,timestampNs,v0,v1,v2[,bias0,bias1,bias2]
 * ACCESS_POINT,id,x,y,z,positionStd
 * RANGE,timestampNs,deliveryTimestampNs,accessPointId,distance,std
 * POSITION_FIX,timestampNs,deliveryTimestampNs,floor,x,y,z,c00,c01,c02,c11,c12,c22
 * CHECKPOINT,timestampNs,id
 * OPTION,timestampNs,name,value
 * ```
 *
 * - *Sensor event* ([RecordedEvent]): `sensorType` is a [RecordedSensorType.id]; values are in
 *   Android units and device frame. Bias columns are only valid for uncalibrated sensor types.
 *   Timestamps must be strictly increasing per sensor type.
 * - *Access point* ([RecordedAccessPoint]): `x,y,z` is its position
 *   `[x, y, height above the floor]` in the map frame of the floor plan ([MapFrame]) and
 *   `positionStd` the standard deviation of each component, all in meters.
 * - *Range* ([RecordedRange]): `distance` and `std` are the measured distance to the access point
 *   and its reported standard deviation, in meters.
 * - *Position fix* ([RecordedPositionFix]): `floor` is the integer index of the floor, `x,y,z` the
 *   position in the map frame in meters, and `c00..c22` the upper triangle of its symmetric 3x3
 *   covariance in m², by rows; the reader mirrors it into the lower triangle.
 * - *Checkpoint* ([RecordedCheckpoint]): the tap of the person at a surveyed point; `id` names the
 *   checkpoint of the floor plan. Timestamps may repeat but must not decrease.
 * - *Option* ([RecordedOption]): one setting of the run the recording was made with. Timestamps may repeat but
 *   must not decrease.
 *
 * All timestamps are integer nanoseconds in one time base, that of the sensor events (for a
 * simulated recording, [SensorStreamSimulator.START_TIMESTAMP_NS] plus the trajectory time). A range
 * and a fix have two: when the quantity was measured and when the application received it.
 *
 * The three radio line types, the checkpoint line and the option line were added without changing the format version: each has its own
 * column count, and a recording without them is read as before, with empty lists.
 *
 * A radio line is rejected, with its line number in the message, if:
 * - its column count is not the one above (6, 6, 13 and 3 columns);
 * - a timestamp or the floor is not an integer, or a number is not finite;
 * - a standard deviation (`positionStd`, `std`) is negative;
 * - the delivery time is before the measurement time;
 * - the measurement time of a range is not strictly greater than that of the previous range of
 *   the same access point (ranges of different access points may interleave in any order);
 * - the measurement time of a fix is not strictly greater than that of the previous fix;
 * - the timestamp of a checkpoint is lower than that of the previous checkpoint, or its id is empty;
 * - an access point identifier is empty or repeats that of a previous `ACCESS_POINT` line.
 *
 * A range may name an access point that has no `ACCESS_POINT` line: a device may measure a range
 * to a responder whose position it does not know. The order of the line types is free, so an
 * access point may also be declared after its ranges.
 */
object RecordingReader {

    /**
     * Format version understood by this reader.
     */
    const val SUPPORTED_FORMAT = 1

    /**
     * First field of the line of an access point ([RecordedAccessPoint]).
     */
    const val ACCESS_POINT_ID = "ACCESS_POINT"

    /**
     * First field of the line of a Wi-Fi RTT range ([RecordedRange]).
     */
    const val RANGE_ID = "RANGE"

    /**
     * First field of the line of a position fix ([RecordedPositionFix]).
     */
    const val POSITION_FIX_ID = "POSITION_FIX"

    /**
     * Identifier of the line type of a checkpoint tap: `CHECKPOINT,timestampNs,id`.
     */
    const val CHECKPOINT_ID = "CHECKPOINT"

    /**
     * Identifier of the line type of an option of the run: `OPTION,timestampNs,name,value`.
     */
    const val OPTION_ID = "OPTION"

    /** Number of columns of an `ACCESS_POINT` line. */
    private const val ACCESS_POINT_COLUMNS = 6

    /** Number of columns of a `RANGE` line. */
    private const val RANGE_COLUMNS = 6

    /** Number of columns of a `POSITION_FIX` line. */
    private const val POSITION_FIX_COLUMNS = 13

    /** Number of columns of a `CHECKPOINT` line. */
    private const val CHECKPOINT_COLUMNS = 3

    /** Number of columns of an `OPTION` line. */
    private const val OPTION_COLUMNS = 4

    /**
     * Parses a recording.
     *
     * Each non-empty line after the header is dispatched on its first field: `ACCESS_POINT`,
     * `RANGE` and `POSITION_FIX` go to their own parsers and anything else is parsed as a sensor
     * event. The cross-line rules (increasing timestamps, unique access point identifiers) are
     * checked here, with the state kept per sensor type and per access point.
     *
     * @param reader source of the recording text.
     * @return parsed recording.
     * @throws IllegalArgumentException if the header is missing or malformed, the format version is
     * unsupported, or a line breaks one of the rules in the description of [RecordingReader]; the
     * message of a line error starts with its 1-based line number.
     */
    fun read(reader: Reader): Recording {
        val lines = BufferedReader(reader).readLines()
        require(lines.isNotEmpty()) { "recording is empty" }
        val header = parseHeader(lines[0])
        val last = HashMap<RecordedSensorType, Long>()
        val lastRange = HashMap<String, Long>()
        var lastFix: Long? = null
        val accessPointIds = HashSet<String>()
        val events = ArrayList<RecordedEvent>(lines.size - 1)
        val ranges = ArrayList<RecordedRange>()
        val fixes = ArrayList<RecordedPositionFix>()
        val accessPoints = ArrayList<RecordedAccessPoint>()
        val checkpoints = ArrayList<RecordedCheckpoint>()
        var lastCheckpoint: Long? = null
        val options = ArrayList<RecordedOption>()
        for (i in 1 until lines.size) {
            val line = lines[i].trim()
            if (line.isEmpty()) continue
            val lineNumber = i + 1
            val fields = line.split(',').map { it.trim() }
            when (fields[0]) {
                ACCESS_POINT_ID -> {
                    val accessPoint = parseAccessPoint(fields, lineNumber)
                    require(accessPointIds.add(accessPoint.id)) {
                        "line $lineNumber: duplicated access point ${accessPoint.id}"
                    }
                    accessPoints.add(accessPoint)
                }

                RANGE_ID -> {
                    val range = parseRange(fields, lineNumber)
                    val previous = lastRange[range.accessPointId]
                    require(previous == null || range.timestampNs > previous) {
                        "line $lineNumber: non-monotonic range timestamp for access point " +
                                range.accessPointId
                    }
                    lastRange[range.accessPointId] = range.timestampNs
                    ranges.add(range)
                }

                POSITION_FIX_ID -> {
                    val fix = parsePositionFix(fields, lineNumber)
                    val previous = lastFix
                    require(previous == null || fix.timestampNs > previous) {
                        "line $lineNumber: non-monotonic position fix timestamp"
                    }
                    lastFix = fix.timestampNs
                    fixes.add(fix)
                }

                CHECKPOINT_ID -> {
                    val checkpoint = parseCheckpoint(fields, lineNumber)
                    val previous = lastCheckpoint
                    require(previous == null || checkpoint.timestampNs >= previous) {
                        "line $lineNumber: decreasing checkpoint timestamp"
                    }
                    lastCheckpoint = checkpoint.timestampNs
                    checkpoints.add(checkpoint)
                }

                OPTION_ID -> {
                    requireColumns(fields, OPTION_COLUMNS, lineNumber)
                    require(fields[2].isNotEmpty()) { "line $lineNumber: empty option name" }
                    val option = RecordedOption(parseTimestamp(fields[1], lineNumber), fields[2], fields[3])
                    require(options.isEmpty() || option.timestampNs >= options.last().timestampNs) {
                        "line $lineNumber: decreasing option timestamp"
                    }
                    options.add(option)
                }

                else -> {
                    val event = parseEvent(fields, lineNumber)
                    val previous = last[event.sensorType]
                    require(previous == null || event.timestampNs > previous) {
                        "line $lineNumber: non-monotonic timestamp for ${event.sensorType.id}"
                    }
                    last[event.sensorType] = event.timestampNs
                    events.add(event)
                }
            }
        }
        return Recording(
            header.first, header.second, header.third, events, ranges, fixes, accessPoints,
            checkpoints, options
        )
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

    private fun parseEvent(fields: List<String>, lineNumber: Int): RecordedEvent {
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

    /**
     * Parses an `ACCESS_POINT,id,x,y,z,positionStd` line.
     */
    private fun parseAccessPoint(fields: List<String>, lineNumber: Int): RecordedAccessPoint {
        requireColumns(fields, ACCESS_POINT_COLUMNS, lineNumber)
        val id = fields[1]
        require(id.isNotEmpty()) { "line $lineNumber: empty access point id" }
        val position = DoubleArray(POSITION_SIZE) { parseNumber(fields[it + 2], lineNumber) }
        return RecordedAccessPoint(id, position, parseStd(fields[5], lineNumber))
    }

    /**
     * Parses a `RANGE,timestampNs,deliveryTimestampNs,accessPointId,distance,std` line.
     */
    private fun parseRange(fields: List<String>, lineNumber: Int): RecordedRange {
        requireColumns(fields, RANGE_COLUMNS, lineNumber)
        val timestamp = parseTimestamp(fields[1], lineNumber)
        val delivery = parseDelivery(fields[2], timestamp, lineNumber)
        val id = fields[3]
        require(id.isNotEmpty()) { "line $lineNumber: empty access point id" }
        return RecordedRange(
            id,
            timestamp,
            delivery,
            parseNumber(fields[4], lineNumber),
            parseStd(fields[5], lineNumber)
        )
    }

    /**
     * Parses a `POSITION_FIX,timestampNs,deliveryTimestampNs,floor,x,y,z,c00,c01,c02,c11,c12,c22`
     * line, mirroring the upper triangle of the covariance into a row-major 3x3 matrix.
     */
    private fun parsePositionFix(fields: List<String>, lineNumber: Int): RecordedPositionFix {
        requireColumns(fields, POSITION_FIX_COLUMNS, lineNumber)
        val timestamp = parseTimestamp(fields[1], lineNumber)
        val delivery = parseDelivery(fields[2], timestamp, lineNumber)
        val floor = fields[3].toIntOrNull()
        requireNotNull(floor) { "line $lineNumber: invalid floor ${fields[3]}" }
        val position = DoubleArray(POSITION_SIZE) { parseNumber(fields[it + 4], lineNumber) }
        val c = DoubleArray(UPPER_TRIANGLE_SIZE) { parseNumber(fields[it + 7], lineNumber) }
        val covariance = doubleArrayOf(
            c[0], c[1], c[2],
            c[1], c[3], c[4],
            c[2], c[4], c[5]
        )
        return RecordedPositionFix(timestamp, delivery, floor, position, covariance)
    }

    private fun parseCheckpoint(fields: List<String>, lineNumber: Int): RecordedCheckpoint {
        requireColumns(fields, CHECKPOINT_COLUMNS, lineNumber)
        val id = fields[2]
        require(id.isNotEmpty()) { "line $lineNumber: empty checkpoint id" }
        return RecordedCheckpoint(parseTimestamp(fields[1], lineNumber), id)
    }

    private fun requireColumns(fields: List<String>, expected: Int, lineNumber: Int) {
        require(fields.size == expected) {
            "line $lineNumber: expected $expected columns for ${fields[0]} but found ${fields.size}"
        }
    }

    private fun parseTimestamp(field: String, lineNumber: Int): Long {
        val timestamp = field.toLongOrNull()
        requireNotNull(timestamp) { "line $lineNumber: invalid timestamp $field" }
        return timestamp
    }

    private fun parseDelivery(field: String, timestampNs: Long, lineNumber: Int): Long {
        val delivery = parseTimestamp(field, lineNumber)
        require(delivery >= timestampNs) {
            "line $lineNumber: delivery time $delivery is before the measurement time $timestampNs"
        }
        return delivery
    }

    private fun parseNumber(field: String, lineNumber: Int): Double {
        val value = field.toDoubleOrNull()
        require(value != null && value.isFinite()) { "line $lineNumber: invalid value $field" }
        return value
    }

    private fun parseStd(field: String, lineNumber: Int): Double {
        val std = parseNumber(field, lineNumber)
        require(std >= 0.0) { "line $lineNumber: negative standard deviation $field" }
        return std
    }
}

/** Number of components of a position. */
private const val POSITION_SIZE = 3

/** Number of elements of a row-major 3x3 covariance matrix. */
private const val COVARIANCE_SIZE = 9

/** Number of elements of the upper triangle of a 3x3 matrix. */
private const val UPPER_TRIANGLE_SIZE = 6
