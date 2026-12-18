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

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import java.util.Locale

/**
 * Builds the lines of the fusion health readout.
 *
 * @param state state of the run.
 * @return lines of text: the heading and its aiding state, the counters, the last innovations, the
 * age of the last range and the output rate. A value that is not available is shown as `-`.
 */
fun fusionHealthLines(state: FusedLocationUiState): List<String> {
    val health = state.health
    return listOf(
        "Heading: ${degrees(state.headingRad)} ± ${degrees(state.headingSigmaRad)}  " +
            aidingLabel(state.headingAidingState),
        "Updates: ${health.accepted} accepted, ${health.rejected} rejected, ${health.skipped} skipped",
        "Queue: ${health.stale} stale, ${health.dropped} dropped",
        "Innovation (NIS): range ${number(state.lastRangeInnovation, 2)}, fix ${number(state.lastFixInnovation, 2)}",
        "Last range: ${number(state.secondsSinceLastMeasurement, 1)} s ago, ${state.rangeCount} received",
        "Output rate: ${number(state.outputRateHz, 0)} Hz"
    )
}

/**
 * Compact text readout of the health of the fusion: heading and aiding state, counters of accepted,
 * rejected, skipped, stale and dropped measurements, last normalised innovations, age of the last
 * range and output rate. It is exposed to accessibility as a single element with the lines as its
 * description.
 *
 * @param state state of the run.
 * @param modifier modifier of the column.
 */
@Composable
fun FusionHealthPanel(state: FusedLocationUiState, modifier: Modifier = Modifier) {
    val lines = fusionHealthLines(state)
    Column(
        modifier = modifier
            .fillMaxWidth()
            .semantics(mergeDescendants = true) {
                contentDescription = "Fusion health. " + lines.joinToString(". ")
            },
        verticalArrangement = Arrangement.spacedBy(2.dp)
    ) {
        Text(text = "Fusion health", style = MaterialTheme.typography.titleSmall)
        for (line in lines) {
            Text(text = line, style = MaterialTheme.typography.bodySmall)
        }
    }
}

/**
 * Formats an angle in radians as degrees.
 *
 * @param radians angle, `NaN` if not available.
 * @return text with one decimal and the degree sign, or `-`.
 */
private fun degrees(radians: Double): String =
    if (radians.isFinite()) String.format(Locale.US, "%.1f°", Math.toDegrees(radians)) else "-"

/**
 * Formats a number.
 *
 * @param value value, `NaN` if not available.
 * @param decimals number of decimals.
 * @return the text, or `-` when the value is not finite.
 */
private fun number(value: Double, decimals: Int): String =
    if (value.isFinite()) String.format(Locale.US, "%.${decimals}f", value) else "-"

/**
 * Text of a heading aiding state.
 *
 * @param state state of the aiding.
 * @return label shown next to the heading.
 */
private fun aidingLabel(state: HeadingAidingState): String = when (state) {
    HeadingAidingState.UNALIGNED -> "unaligned"
    HeadingAidingState.ALIGNED -> "aligned"
    HeadingAidingState.LOST -> "lost"
}
