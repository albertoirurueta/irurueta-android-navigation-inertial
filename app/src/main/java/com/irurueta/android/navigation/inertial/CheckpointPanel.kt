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
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import java.util.Locale

/**
 * Text of the error summary of one source.
 *
 * @param label name of the source.
 * @param summary summary of its checkpoint errors.
 * @return a line with the count, RMS, 95th percentile and maximum, in meters, or only the count
 * when no checkpoint was scored.
 */
fun checkpointSummaryText(label: String, summary: CheckpointSummary): String =
    if (summary.count == 0) {
        "$label: no checkpoints"
    } else {
        String.format(
            Locale.US, "%s: n=%d, RMS %.2f m, 95%% %.2f m, max %.2f m", label, summary.count,
            summary.rms, summary.percentile95, summary.maximum
        )
    }

/**
 * Checkpoint readout and the button that marks the next checkpoint. The user taps it when standing
 * at the surveyed point; the Wi-Fi only and fused positions at that moment are scored against it.
 *
 * @param nextCheckpointId identifier of the checkpoint the next tap marks, or `null` when every
 * checkpoint was marked or the plan has none.
 * @param state state of the run, which holds the error summaries.
 * @param enabled whether the button is enabled (the run is going).
 * @param onMark called when the button is pressed.
 * @param modifier modifier of the column.
 */
@Composable
fun CheckpointPanel(
    nextCheckpointId: String?,
    state: FusedLocationUiState,
    enabled: Boolean,
    onMark: () -> Unit,
    modifier: Modifier = Modifier
) {
    val wifi = checkpointSummaryText("Wi-Fi", state.checkpointWifi)
    val fused = checkpointSummaryText("Fused", state.checkpointFused)
    val label = if (nextCheckpointId != null) "Mark checkpoint $nextCheckpointId" else "No checkpoint to mark"
    Column(modifier = modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Text(text = "Checkpoints", style = MaterialTheme.typography.titleSmall)
        Button(
            onClick = onMark,
            enabled = enabled && nextCheckpointId != null,
            modifier = Modifier
                .fillMaxWidth()
                .defaultMinSize(minHeight = 48.dp)
                .semantics { contentDescription = label }
        ) {
            Text(text = label)
        }
        Column(
            modifier = Modifier.semantics(mergeDescendants = true) {
                contentDescription = "Checkpoint errors. $wifi. $fused"
            }
        ) {
            Text(text = wifi, style = MaterialTheme.typography.bodySmall)
            Text(text = fused, style = MaterialTheme.typography.bodySmall)
        }
    }
}
