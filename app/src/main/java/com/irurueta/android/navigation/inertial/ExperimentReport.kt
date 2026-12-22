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

import java.time.Instant
import java.util.Locale

/**
 * Report of an experiment run, exportable as text or JSON through the share sheet. It is pure:
 * no Android classes, so the formats are unit-tested.
 *
 * @property device device information, including the battery temperature (warm-device proxy).
 * @property protocol protocol that was run.
 * @property variants metrics rows of the run.
 * @property calibrationTimestampMillis time of the library calibration used, or null when none.
 * @property attitudeFilter attitude filter of the variants of the run.
 */
class ExperimentReport(
    val device: DeviceInfo,
    val protocol: ExperimentProtocol,
    val variants: List<VariantMetricsState>,
    val calibrationTimestampMillis: Long? = null,
    val attitudeFilter: ExperimentAttitudeFilter = ExperimentAttitudeFilter.COMPLEMENTARY
) {

    /**
     * Formats the report as human readable text.
     *
     * @return one header block and one line per variant.
     */
    fun toText(): String = buildString {
        appendLine("Calibration experiment")
        appendLine("Device: ${device.model}")
        appendLine("Android: ${device.androidVersion}")
        appendLine("Timestamp: ${Instant.ofEpochMilli(device.timestampMillis)}")
        appendLine("Battery temperature: ${device.batteryTemperatureCelsius?.let { format(it) + " C" } ?: "unknown"}")
        appendLine("Protocol: ${protocol.name} (${format(protocol.durationSeconds)} s)")
        appendLine("Attitude filter: ${attitudeFilter.name}")
        appendLine(
            "Library calibration: " +
                    (calibrationTimestampMillis?.let { Instant.ofEpochMilli(it).toString() } ?: "none")
        )
        for (variant in variants) {
            append("- ${variant.name} [${variant.status.name}]")
            variant.attitudeDriftDegrees?.let { append(", attitude drift ${format(it)} deg") }
            variant.positionErrorMeters?.let { append(", position error ${format(it)} m") }
            variant.rotationErrorDegrees?.let { append(", rotation error ${format(it)} deg") }
            variant.error?.let { append(", error: $it") }
            appendLine()
        }
    }

    /**
     * Formats the report as a JSON object.
     *
     * @return JSON text with a `device`, a `protocol`, an `attitudeFilter` and a `variants` array.
     */
    fun toJson(): String = buildString {
        append("{\n")
        append("  \"device\": {\n")
        append("    \"model\": ${quote(device.model)},\n")
        append("    \"androidVersion\": ${quote(device.androidVersion)},\n")
        append("    \"timestamp\": ${quote(Instant.ofEpochMilli(device.timestampMillis).toString())},\n")
        append("    \"batteryTemperatureCelsius\": ${number(device.batteryTemperatureCelsius)}\n")
        append("  },\n")
        append("  \"protocol\": ${quote(protocol.name)},\n")
        append("  \"durationSeconds\": ${number(protocol.durationSeconds)},\n")
        append("  \"attitudeFilter\": ${quote(attitudeFilter.name)},\n")
        append("  \"calibrationTimestamp\": ${calibrationTimestampMillis?.let { quote(Instant.ofEpochMilli(it).toString()) } ?: "null"},\n")
        append("  \"variants\": [")
        variants.forEachIndexed { i, v ->
            append(if (i == 0) "\n" else ",\n")
            append("    {\"id\": ${quote(v.id)}, \"name\": ${quote(v.name)}, \"status\": ${quote(v.status.name)}, ")
            append("\"attitudeDriftDegrees\": ${number(v.attitudeDriftDegrees)}, ")
            append("\"positionErrorMeters\": ${number(v.positionErrorMeters)}, ")
            append("\"rotationErrorDegrees\": ${number(v.rotationErrorDegrees)}, ")
            append("\"error\": ${v.error?.let { quote(it) } ?: "null"}}")
        }
        append(if (variants.isEmpty()) "]\n" else "\n  ]\n")
        append("}\n")
    }

    /**
     * Formats a value of the text report with four decimals and a dot as decimal separator,
     * whatever the locale of the device.
     *
     * @param value value to format.
     * @return formatted value.
     */
    private fun format(value: Double): String = String.format(Locale.ROOT, "%.4f", value)

    /**
     * Formats an optional value as a JSON number.
     *
     * @param value value to format, or null when unknown.
     * @return the value, or the JSON literal `null` when it is null or not finite (JSON has no
     * NaN or infinity).
     */
    private fun number(value: Double?): String =
        if (value == null || !value.isFinite()) "null" else value.toString()

    /**
     * Formats a text as a JSON string: wraps it in double quotes and escapes quotes,
     * backslashes and control characters.
     *
     * @param value text to format.
     * @return JSON string literal, including the surrounding quotes.
     */
    private fun quote(value: String): String = buildString {
        append('"')
        for (c in value) {
            when {
                c == '"' -> append("\\\"")
                c == '\\' -> append("\\\\")
                c == '\n' -> append("\\n")
                c == '\r' -> append("\\r")
                c == '\t' -> append("\\t")
                c < ' ' -> append(String.format(Locale.ROOT, "\\u%04x", c.code))
                else -> append(c)
            }
        }
        append('"')
    }
}
