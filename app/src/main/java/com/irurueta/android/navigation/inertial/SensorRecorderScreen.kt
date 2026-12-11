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
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.selection.selectableGroup
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp

/**
 * Phase of the sensor recorder screen.
 */
enum class RecorderPhase {
    /** Nothing recorded yet, controls enabled. */
    IDLE,

    /** Sensors are being recorded; controls disabled except Stop. */
    RECORDING,

    /** A recording finished; its file path is shown. */
    STOPPED
}

/**
 * State rendered by [SensorRecorderScreen].
 *
 * @property phase current phase.
 * @property rateHz selected sampling rate in Hz (one of [SensorRecorderActivity.RATES_HZ]).
 * @property fileName file name (without folder) of the recording.
 * @property sampleCount number of events written so far.
 * @property filePath absolute path of the output file, or null if there is none yet.
 * @property error reason why the last recording could not start, or null. Shown while idle.
 */
data class RecorderUiState(
    val phase: RecorderPhase = RecorderPhase.IDLE,
    val rateHz: Int = 200,
    val fileName: String = "",
    val sampleCount: Long = 0,
    val filePath: String? = null,
    val error: String? = null
)

/**
 * Stateless Compose content of the sensor recorder: rate selector, file name field, Start/Stop
 * button and a status text with the sample count and output path.
 *
 * @param state state to render.
 * @param onRateSelected called when the user picks a sampling rate.
 * @param onFileNameChange called when the user edits the file name.
 * @param onStartStop called when the user presses the Start/Stop button.
 */
@Composable
fun SensorRecorderScreen(
    state: RecorderUiState,
    onRateSelected: (Int) -> Unit,
    onFileNameChange: (String) -> Unit,
    onStartStop: () -> Unit
) {
    val recording = state.phase == RecorderPhase.RECORDING
    Surface(modifier = Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(16.dp)
        ) {
            Text(
                text = "Sensor recorder",
                style = MaterialTheme.typography.headlineSmall
            )
            Text(text = "Sampling rate")
            Column(Modifier.selectableGroup()) {
                for (rate in SensorRecorderActivity.RATES_HZ) {
                    Row(
                        modifier = Modifier
                            .fillMaxWidth()
                            .selectable(
                                selected = state.rateHz == rate,
                                enabled = !recording,
                                role = Role.RadioButton,
                                onClick = { onRateSelected(rate) }
                            )
                            .padding(vertical = 4.dp)
                    ) {
                        RadioButton(selected = state.rateHz == rate, onClick = null, enabled = !recording)
                        Text(text = "$rate Hz", modifier = Modifier.padding(start = 8.dp))
                    }
                }
            }
            OutlinedTextField(
                value = state.fileName,
                onValueChange = onFileNameChange,
                enabled = !recording,
                singleLine = true,
                label = { Text("File name") },
                modifier = Modifier
                    .fillMaxWidth()
                    .semantics { contentDescription = "Recording file name" }
            )
            Button(
                onClick = onStartStop,
                modifier = Modifier
                    .fillMaxWidth()
                    .semantics {
                        contentDescription =
                            if (recording) "Stop recording" else "Start recording"
                    }
            ) {
                Text(text = if (recording) "Stop" else "Start")
            }
            Text(
                text = statusText(state),
                modifier = Modifier.semantics { contentDescription = "Recording status" }
            )
        }
    }
}

/**
 * Builds the status text of a state.
 *
 * @param state state to describe.
 * @return text with the phase, sample count and output path when available.
 */
fun statusText(state: RecorderUiState): String = when (state.phase) {
    RecorderPhase.IDLE -> state.error?.let { "Cannot record: $it" } ?: "Ready to record"
    RecorderPhase.RECORDING -> "Recording: ${state.sampleCount} samples\n${state.filePath.orEmpty()}"
    RecorderPhase.STOPPED -> "Stopped: ${state.sampleCount} samples written\n${state.filePath.orEmpty()}"
}
