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

import com.irurueta.android.navigation.inertial.processors.external.MapFrame

/**
 * Reads and writes the text format of a [FusedFloorPlan].
 *
 * The file is UTF-8 text, one record per line, units in meters (the map frame):
 * ```
 * # comment (also blank lines are ignored)
 * yDown=false
 * floorHeight=0.0
 * AP,id,x,y,z[,sigma]
 * CHECKPOINT,id,x,y
 * ```
 * - Header lines `key=value`: `yDown` (`true` or `false`, default `false`) and `floorHeight`
 * (height of the floor above the geo-reference, default 0), both optional.
 * - `AP` has 4 or 5 columns after the tag (the optional sigma is the standard deviation of the
 * surveyed position); `CHECKPOINT` has exactly 3.
 * - Numbers use a dot as decimal separator and must be finite.
 *
 * Any error is reported with an [IllegalArgumentException] whose message starts with the 1-based
 * line number (`line N: ...`).
 */
object FusedFloorPlanParser {

    /** Header key of the direction of the map y axis. */
    private const val KEY_Y_DOWN = "yDown"
    /** Header key of the height of the floor. */
    private const val KEY_FLOOR_HEIGHT = "floorHeight"
    /** First column of an access point line. */
    private const val TAG_AP = "AP"
    /** First column of a checkpoint line. */
    private const val TAG_CHECKPOINT = "CHECKPOINT"

    /**
     * Parses the text of a plan.
     *
     * @param text content of the file.
     * @return parsed plan.
     * @throws IllegalArgumentException if a line is not valid (with its line number).
     */
    fun parse(text: String): FusedFloorPlan {
        var yDown = false
        var floorHeight = 0.0
        val aps = ArrayList<FusedAccessPoint>()
        val checkpoints = ArrayList<FusedCheckpoint>()
        val apIds = HashSet<String>()
        val checkpointIds = HashSet<String>()

        text.lineSequence().forEachIndexed { index, raw ->
            val lineNumber = index + 1
            val line = raw.trim()
            if (line.isEmpty() || line.startsWith("#")) {
                return@forEachIndexed
            }
            try {
                val columns = line.split(',').map { it.trim() }
                when {
                    columns[0] == TAG_AP -> {
                        require(columns.size == 6 || columns.size == 5) {
                            "AP needs 4 or 5 columns after the tag"
                        }
                        val ap = FusedAccessPoint(
                            columns[1],
                            number(columns[2]),
                            number(columns[3]),
                            number(columns[4]),
                            if (columns.size == 6) number(columns[5]) else null
                        )
                        require(apIds.add(ap.id)) { "duplicate access point id '${ap.id}'" }
                        aps.add(ap)
                    }
                    columns[0] == TAG_CHECKPOINT -> {
                        require(columns.size == 4) { "CHECKPOINT needs 3 columns after the tag" }
                        val cp = FusedCheckpoint(columns[1], number(columns[2]), number(columns[3]))
                        require(checkpointIds.add(cp.id)) { "duplicate checkpoint id '${cp.id}'" }
                        checkpoints.add(cp)
                    }
                    '=' in line -> {
                        val key = line.substringBefore('=').trim()
                        val value = line.substringAfter('=').trim()
                        when (key) {
                            KEY_Y_DOWN -> {
                                require(value == "true" || value == "false") {
                                    "yDown must be true or false"
                                }
                                yDown = value.toBoolean()
                            }
                            KEY_FLOOR_HEIGHT -> floorHeight = number(value)
                            else -> throw IllegalArgumentException("unknown key '$key'")
                        }
                    }
                    else -> throw IllegalArgumentException("unknown record '${columns[0]}'")
                }
            } catch (e: IllegalArgumentException) {
                throw IllegalArgumentException("line $lineNumber: ${e.message}", e)
            }
        }
        val frame = try {
            MapFrame(yDown, floorHeight)
        } catch (e: IllegalArgumentException) {
            throw IllegalArgumentException("line 1: ${e.message}", e)
        }
        return FusedFloorPlan(frame, aps, checkpoints)
    }

    /**
     * Writes a plan in the text format, so that [parse] returns an equivalent plan.
     *
     * @param plan plan to write.
     * @return text of the file.
     */
    fun serialize(plan: FusedFloorPlan): String {
        val sb = StringBuilder()
        sb.append(KEY_Y_DOWN).append('=').append(plan.mapFrame.yDown).append('\n')
        sb.append(KEY_FLOOR_HEIGHT).append('=').append(plan.mapFrame.floorHeightMeters).append('\n')
        for (ap in plan.accessPoints) {
            sb.append(TAG_AP).append(',').append(ap.id).append(',').append(ap.x).append(',')
                .append(ap.y).append(',').append(ap.z)
            ap.sigmaMeters?.let { sb.append(',').append(it) }
            sb.append('\n')
        }
        for (cp in plan.checkpoints) {
            sb.append(TAG_CHECKPOINT).append(',').append(cp.id).append(',').append(cp.x)
                .append(',').append(cp.y).append('\n')
        }
        return sb.toString()
    }

    /**
     * Parses a finite number.
     *
     * @param value text of the number, with a dot as decimal separator.
     * @return the number.
     * @throws IllegalArgumentException if it is not a finite number.
     */
    private fun number(value: String): Double {
        val result = value.toDoubleOrNull()
        require(result != null && result.isFinite()) { "invalid number '$value'" }
        return result
    }
}
