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
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.toggleable
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp

/**
 * State rendered by [FusedLocationScreen].
 *
 * @property plan floor plan in use, or `null` when none is loaded.
 * @property planName name of the plan shown to the user (file or `Sample plan`).
 * @property ui snapshot of the run.
 * @property trail trail of the fused position.
 * @property options options of the run; [FusedLocationOptions.calibration] non null means the
 * stored calibration is on.
 * @property calibrationAvailable true when the calibration experiment stored a result, which makes
 * the calibration switch visible.
 * @property rttSupported false when the device has no Wi-Fi RTT, so no range can be received.
 * @property permissionsGranted false while a permission needed for ranging is missing.
 * @property recording true while the run is recorded.
 * @property recordingPath absolute path of the recording, or `null`.
 * @property nextCheckpointId checkpoint the next tap marks, or `null`.
 * @property markedCheckpointIds checkpoints marked so far.
 * @property nearby access points of the last Wi-Fi scan, strongest first, or `null` if there has been none.
 * @property message message to show (a plan that could not be read, a recording that could not
 * start), or `null`.
 */
data class FusedLocationScreenState(
    val plan: FusedFloorPlan? = null,
    val planName: String = "",
    val ui: FusedLocationUiState = FusedLocationUiState(),
    val trail: List<MapPoint> = emptyList(),
    val options: FusedLocationOptions = FusedLocationOptions(),
    val calibrationAvailable: Boolean = false,
    val rttSupported: Boolean = true,
    val permissionsGranted: Boolean = true,
    val recording: Boolean = false,
    val recordingPath: String? = null,
    val nextCheckpointId: String? = null,
    val markedCheckpointIds: Set<String> = emptySet(),
    val nearby: List<NearbyAccessPoint>? = null,
    val message: String? = null
)

/**
 * Events of [FusedLocationScreen].
 *
 * @property onStartStop start or stop button.
 * @property onReset reset button.
 * @property onRecordToggle record button.
 * @property onMarkCheckpoint button that marks the next checkpoint.
 * @property onOptionsChange options changed by a switch.
 * @property onCalibrationChange calibration switch changed.
 * @property onUseSamplePlan sample plan button.
 * @property onOpenPlan open plan file button.
 */
data class FusedLocationScreenActions(
    val onStartStop: () -> Unit = {},
    val onReset: () -> Unit = {},
    val onRecordToggle: () -> Unit = {},
    val onMarkCheckpoint: () -> Unit = {},
    val onOptionsChange: (FusedLocationOptions) -> Unit = {},
    val onCalibrationChange: (Boolean) -> Unit = {},
    val onUseSamplePlan: () -> Unit = {},
    val onOpenPlan: () -> Unit = {}
)

/**
 * Stateless Compose content of the fused location screen: floor plan canvas with the Wi-Fi only and
 * fused positions, the options (plan file, Wi-Fi source, magnetometer, floor constraint, pedestrian
 * dead reckoning, stored calibration), the start/stop, record and reset buttons, the checkpoint
 * panel and the fusion health panel.
 *
 * @param state state to render.
 * @param actions events raised by the user.
 */
@Composable
fun FusedLocationScreen(state: FusedLocationScreenState, actions: FusedLocationScreenActions) {
    val running = state.ui.running
    Surface(modifier = Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
        Column(
            modifier = Modifier
                .verticalScroll(rememberScrollState())
                .padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            Text(text = "Fused location", style = MaterialTheme.typography.headlineSmall)
            Text(
                text = statusMessage(state),
                // room for the longest advice, so that the buttons below do not move under the finger
                minLines = STATUS_MIN_LINES,
                modifier = Modifier.semantics { contentDescription = "Fused location status" }
            )
            FloorPlanCanvas(
                plan = state.plan,
                state = state.ui,
                trail = state.trail,
                markedCheckpointIds = state.markedCheckpointIds,
                modifier = Modifier
                    .fillMaxWidth()
                    .height(CANVAS_HEIGHT_DP.dp)
            )
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(
                    onClick = actions.onStartStop,
                    modifier = Modifier
                        .defaultMinSize(minHeight = 48.dp)
                        .semantics { contentDescription = if (running) "Stop" else "Start" }
                ) {
                    Text(text = if (running) "Stop" else "Start")
                }
                OutlinedButton(
                    onClick = actions.onReset,
                    modifier = Modifier
                        .defaultMinSize(minHeight = 48.dp)
                        .semantics { contentDescription = "Reset" }
                ) {
                    Text(text = "Reset")
                }
                OutlinedButton(
                    onClick = actions.onRecordToggle,
                    modifier = Modifier
                        .defaultMinSize(minHeight = 48.dp)
                        .semantics {
                            contentDescription = if (state.recording) "Stop recording" else "Record"
                        }
                ) {
                    Text(text = if (state.recording) "Stop rec" else "Record")
                }
            }
            CheckpointPanel(
                nextCheckpointId = state.nextCheckpointId,
                state = state.ui,
                enabled = running,
                onMark = actions.onMarkCheckpoint
            )
            FusionHealthPanel(state = state.ui)
            OptionsSection(state, actions)
            if (state.rttSupported) {
                NearbyAccessPointsPanel(nearby = state.nearby)
            }
        }
    }
}

/**
 * Tells whether the display has to stay on: a run or a recording stops when the display turns off.
 *
 * @param state state of the screen.
 * @return `true` while running or recording.
 */
fun keepsScreenOn(state: FusedLocationScreenState): Boolean = state.ui.running || state.recording

/**
 * What a press of the record button does. Ranges and Wi-Fi positions arrive only while the run is
 * started, so a recording made with the run stopped would hold the inertial sensors alone and could
 * not be replayed as a fused run.
 */
enum class RecordAction {
    /** Starts the run and, once it is running, the recording. */
    START_RUN_AND_RECORD,

    /** Starts the recording of the run in progress. */
    RECORD,

    /** Stops the recording in progress. */
    STOP_RECORDING
}

/**
 * Decides what a press of the record button does.
 *
 * @param running `true` while the run is started.
 * @param recording `true` while a recording is in progress.
 * @return the action to take.
 */
fun recordAction(running: Boolean, recording: Boolean): RecordAction = when {
    recording -> RecordAction.STOP_RECORDING
    running -> RecordAction.RECORD
    else -> RecordAction.START_RUN_AND_RECORD
}

/**
 * Builds the status text.
 *
 * @param state state of the screen.
 * @return the message if there is one, else a sentence about the plan, the Wi-Fi hardware, the
 * permissions and what is missing to get a position (see [positionAdvice]), and the recording path while recording.
 */
fun statusMessage(state: FusedLocationScreenState): String {
    state.message?.let { return it }
    val builder = StringBuilder()
    builder.append(
        if (state.plan == null) {
            "No floor plan: use the sample plan or open a plan file"
        } else {
            "Plan: ${state.planName} (${state.plan.accessPoints.size} access points)"
        }
    )
    if (!state.rttSupported) {
        builder.append("\nThis device has no Wi-Fi RTT: no range can be received")
    } else if (!state.permissionsGranted) {
        builder.append("\nPermission needed to measure ranges")
    }
    if (state.plan != null && state.rttSupported) {
        positionAdvice(state.plan, state.nearby, state.ui)?.let { builder.append("\n").append(it) }
    }
    state.recordingPath?.let {
        builder.append(if (state.recording) "\nRecording: $it" else "\nRecorded: $it")
        if (state.ui.recordingErrorCount > 0L) {
            builder.append("\n${state.ui.recordingErrorCount} lines could not be written")
        }
    }
    return builder.toString()
}

/**
 * Plan buttons and option switches.
 *
 * @param state state of the screen.
 * @param actions events raised by the user.
 */
@Composable
private fun OptionsSection(state: FusedLocationScreenState, actions: FusedLocationScreenActions) {
    val options = state.options
    Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Text(text = "Options", style = MaterialTheme.typography.titleSmall)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedButton(
                onClick = actions.onUseSamplePlan,
                modifier = Modifier
                    .defaultMinSize(minHeight = 48.dp)
                    .semantics { contentDescription = "Use sample plan" }
            ) {
                Text(text = "Sample plan")
            }
            OutlinedButton(
                onClick = actions.onOpenPlan,
                modifier = Modifier
                    .defaultMinSize(minHeight = 48.dp)
                    .semantics { contentDescription = "Open plan file" }
            ) {
                Text(text = "Open plan file")
            }
        }
        OptionSwitch(
            "Submit ranges (off: Wi-Fi position fixes)", options.source == FusionSource.RANGES
        ) {
            actions.onOptionsChange(
                options.copy(source = if (it) FusionSource.RANGES else FusionSource.FIXES)
            )
        }
        OptionSwitch("Magnetometer", options.useMagnetometer) {
            actions.onOptionsChange(options.copy(useMagnetometer = it))
        }
        OptionSwitch("Floor constraint", options.floorConstraint) {
            actions.onOptionsChange(options.copy(floorConstraint = it))
        }
        OptionSwitch("Pedestrian dead reckoning", options.pedestrian) {
            actions.onOptionsChange(options.copy(pedestrian = it))
        }
        if (state.calibrationAvailable) {
            OptionSwitch("Use stored calibration", options.calibration != null) {
                actions.onCalibrationChange(it)
            }
        }
    }
}

/**
 * Row with a label and a switch, at least 48 dp high and toggleable by touching the whole row.
 *
 * @param label text of the option.
 * @param checked current value.
 * @param onChange called with the new value.
 */
@Composable
private fun OptionSwitch(label: String, checked: Boolean, onChange: (Boolean) -> Unit) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .defaultMinSize(minHeight = 48.dp)
            .toggleable(value = checked, role = Role.Switch, onValueChange = onChange),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        Text(text = label, modifier = Modifier.weight(1f))
        Switch(checked = checked, onCheckedChange = null)
    }
}

/** Lines reserved for the status text. */
private const val STATUS_MIN_LINES = 5

/** Height of the floor plan canvas, in dp. */
private const val CANVAS_HEIGHT_DP = 300
