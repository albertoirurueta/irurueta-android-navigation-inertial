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
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.wrapContentWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.selection.selectableGroup
import androidx.compose.material3.Button
import androidx.compose.material3.Icon
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.LiveRegionMode
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.heading
import androidx.compose.ui.semantics.liveRegion
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import com.irurueta.android.navigation.inertial.app.R

/**
 * Events emitted by [CalibrationExperimentScreen].
 *
 * @property onStartCalibration the user pressed Start calibration.
 * @property onStopCalibration the user pressed Stop calibration.
 * @property onSaveResult the user pressed Save result.
 * @property onRestoreResult the user pressed Restore result.
 * @property onProtocolSelected the user picked a protocol.
 * @property onStartExperiment the user pressed Start experiment.
 * @property onStopExperiment the user pressed Stop experiment.
 * @property onExportText the user pressed Share as text.
 * @property onExportJson the user pressed Share as JSON.
 */
data class CalibrationExperimentEvents(
    val onStartCalibration: () -> Unit = {},
    val onStopCalibration: () -> Unit = {},
    val onSaveResult: () -> Unit = {},
    val onRestoreResult: () -> Unit = {},
    val onProtocolSelected: (ExperimentProtocol) -> Unit = {},
    val onStartExperiment: () -> Unit = {},
    val onStopExperiment: () -> Unit = {},
    val onExportText: () -> Unit = {},
    val onExportJson: () -> Unit = {}
)

/**
 * Stateless Compose content of the calibration experiment.
 *
 * Screen › regions:
 *
 * - "Calibrate": start or stop the calibrator, its status text, the guidance and progress of the
 *   running calibration ([CalibrationProgress]), save and restore of the result,
 * - "Experiment": protocol selector, start or stop, elapsed time, share buttons and one
 *   [VariantMetricsRow] per variant. The rows are a lazy list keyed by variant id.
 *
 * @param state state to render.
 * @param events callbacks for the user actions.
 */
@Composable
fun CalibrationExperimentScreen(
    state: CalibrationExperimentUiState,
    events: CalibrationExperimentEvents = CalibrationExperimentEvents()
) {
    val calibrating = state.calibratorPhase == CalibratorPhase.RUNNING
    Surface(modifier = Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
        LazyColumn(
            modifier = Modifier.padding(horizontal = 16.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            item(key = "title", contentType = "heading") {
                Text(
                    text = stringResource(R.string.calibration_experiment_title),
                    style = MaterialTheme.typography.headlineSmall,
                    modifier = Modifier
                        .padding(top = 16.dp)
                        .semantics { heading() }
                )
            }
            item(key = "calibrate-title", contentType = "heading") {
                RegionTitle(R.string.calibrate_region_title, R.string.calibrate_region_description)
            }
            item(key = "calibrate-status", contentType = "text") {
                Text(
                    text = calibratorText(state),
                    modifier = Modifier.semantics { liveRegion = LiveRegionMode.Polite }
                )
            }
            if (calibrating) {
                item(key = "calibrate-progress", contentType = "progress") {
                    CalibrationProgress(state)
                }
            }
            item(key = "calibrate-controls", contentType = "controls") {
                Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    ActionButton(
                        text = stringResource(
                            if (calibrating) R.string.calibrator_stop else R.string.calibrator_start
                        ),
                        enabled = if (calibrating) {
                            state.calibrationStep != CalibrationStep.SOLVING
                        } else {
                            !state.running
                        },
                        primary = true,
                        onClick = if (calibrating) events.onStopCalibration else events.onStartCalibration
                    )
                    ActionButton(
                        text = stringResource(R.string.calibration_save),
                        enabled = state.hasResult,
                        onClick = events.onSaveResult
                    )
                    ActionButton(
                        text = stringResource(R.string.calibration_restore),
                        enabled = state.hasSavedResult,
                        onClick = events.onRestoreResult
                    )
                    state.storageError?.let { Text(text = it, color = MaterialTheme.colorScheme.error) }
                }
            }
            item(key = "experiment-title", contentType = "heading") {
                RegionTitle(R.string.experiment_region_title, R.string.experiment_region_description)
            }
            item(key = "experiment-protocol", contentType = "controls") {
                Column(Modifier.selectableGroup()) {
                    Text(text = stringResource(R.string.experiment_protocol_label))
                    for (protocol in ExperimentProtocol.entries) {
                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .heightIn(min = 48.dp)
                                .selectable(
                                    selected = state.protocol == protocol,
                                    enabled = !state.running,
                                    role = Role.RadioButton,
                                    onClick = { events.onProtocolSelected(protocol) }
                                ),
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            RadioButton(
                                selected = state.protocol == protocol,
                                onClick = null,
                                enabled = !state.running
                            )
                            Text(
                                text = stringResource(protocol.labelRes()),
                                modifier = Modifier.padding(start = 8.dp)
                            )
                        }
                    }
                }
            }
            item(key = "experiment-controls", contentType = "controls") {
                Column(verticalArrangement = Arrangement.spacedBy(12.dp)) {
                    ActionButton(
                        text = stringResource(
                            if (state.running) R.string.experiment_stop else R.string.experiment_start
                        ),
                        enabled = state.running || !calibrating,
                        primary = true,
                        onClick = if (state.running) events.onStopExperiment else events.onStartExperiment
                    )
                    if (state.running) {
                        Text(text = stringResource(R.string.experiment_elapsed_seconds, state.elapsedSeconds))
                    }
                    ActionButton(
                        text = stringResource(R.string.experiment_export_text),
                        enabled = state.canExport && !state.running,
                        onClick = events.onExportText
                    )
                    ActionButton(
                        text = stringResource(R.string.experiment_export_json),
                        enabled = state.canExport && !state.running,
                        onClick = events.onExportJson
                    )
                }
            }
            items(items = state.variants, key = { it.id }, contentType = { "variant" }) { variant ->
                VariantMetricsRow(state = variant)
            }
            item(key = "bottom", contentType = "spacer") {
                Spacer(Modifier.padding(bottom = 16.dp))
            }
        }
    }
}

/**
 * String resource of the label of a protocol.
 *
 * @return resource id.
 */
fun ExperimentProtocol.labelRes(): Int = when (this) {
    ExperimentProtocol.REST_ATTITUDE -> R.string.experiment_protocol_rest_attitude
    ExperimentProtocol.REST_POSE -> R.string.experiment_protocol_rest_pose
    ExperimentProtocol.MOVE -> R.string.experiment_protocol_move
}

/**
 * String resource of the display name of a variant.
 *
 * @return resource id.
 */
fun ExperimentVariant.labelRes(): Int = when (this) {
    ExperimentVariant.ANDROID_CALIBRATED -> R.string.variant_android_calibrated
    ExperimentVariant.ANDROID_UNCALIBRATED -> R.string.variant_android_uncalibrated
    ExperimentVariant.LIBRARY_CALIBRATION -> R.string.variant_library_calibration
}

/**
 * Text of the "Calibrate" region status for a state.
 *
 * @param state state to describe.
 * @return localized status text.
 */
@Composable
private fun calibratorText(state: CalibrationExperimentUiState): String = when (state.calibratorPhase) {
    CalibratorPhase.IDLE -> stringResource(R.string.calibrator_idle)
    CalibratorPhase.RUNNING -> stringResource(R.string.calibrator_running)
    CalibratorPhase.DONE -> stringResource(R.string.calibrator_done)
    CalibratorPhase.ERROR -> stringResource(R.string.calibrator_error, state.calibratorError.orEmpty())
}

/**
 * Guidance and progress of a running calibration, shown below the "Calibrate" status text while
 * the calibrator phase is [CalibratorPhase.RUNNING].
 *
 * What is shown depends on [CalibrationExperimentUiState.calibrationStep]:
 *
 * - [CalibrationStep.INITIALIZING]: a warning (icon and text, not colour alone) to keep the
 *   device completely still, and a determinate progress bar with the initialization percentage.
 *   Positions are not mentioned, because moving now makes initialization fail.
 * - [CalibrationStep.WAITING_FOR_POSITION]: initialization completed and the device must be
 *   moved into different orientations. It stays shown until the device first moves.
 * - [CalibrationStep.MOVING] and [CalibrationStep.STILL]: a chip with an icon and the state
 *   name, and what to do in that state. While moving right after a position was recorded
 *   ([CalibrationExperimentUiState.lastPositionRecorded]), the text says which position was
 *   recorded, because the library records a position when the device moves away from it.
 * - The Stop calibration button is disabled while solving, so the result cannot be discarded.
 * - [CalibrationStep.SOLVING]: that every position was recorded, with an indeterminate progress
 *   bar while the calibrator solves.
 *
 * Except while initializing, when the number of required positions is known a determinate
 * progress bar and the "Positions recorded: n of N" text are shown, plus a note when the last
 * still interval was too short to be counted. The whole block is a polite live region, so
 * accessibility services announce step changes and the count.
 *
 * @param state state of the screen; reads the calibration step, initialization progress,
 * positions found and required, and whether the last position was skipped.
 */
@Composable
private fun CalibrationProgress(state: CalibrationExperimentUiState) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .semantics { liveRegion = LiveRegionMode.Polite },
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        when (state.calibrationStep) {
            CalibrationStep.INITIALIZING -> InitializationProgress(state.initializationProgress)
            CalibrationStep.WAITING_FOR_POSITION -> Text(
                text = stringResource(R.string.calibration_step_initialized)
            )

            CalibrationStep.MOVING -> {
                StateChip(R.drawable.ic_calibration_moving, R.string.calibration_state_moving, moving = true)
                Text(
                    text = if (state.lastPositionRecorded) {
                        stringResource(R.string.calibration_position_recorded, state.measurementsFound)
                    } else {
                        stringResource(R.string.calibration_step_moving)
                    }
                )
            }

            CalibrationStep.STILL -> {
                StateChip(R.drawable.ic_calibration_still, R.string.calibration_state_still, moving = false)
                Text(text = stringResource(R.string.calibration_step_still))
            }

            CalibrationStep.SOLVING -> {
                Text(text = stringResource(R.string.calibration_step_solving))
                LinearProgressIndicator(modifier = Modifier.fillMaxWidth())
            }
        }
        if (state.calibrationStep != CalibrationStep.INITIALIZING) {
            PositionsProgress(state)
        }
    }
}

/**
 * Keep-still warning and determinate progress of the initialization at rest.
 *
 * @param progress fraction of the initialization completed, from 0 to 1.
 */
@Composable
private fun InitializationProgress(progress: Float) {
    val color = MaterialTheme.colorScheme.error
    Row(verticalAlignment = Alignment.CenterVertically) {
        Icon(
            painter = painterResource(R.drawable.ic_calibration_warning),
            contentDescription = null,
            tint = color,
            modifier = Modifier.size(24.dp)
        )
        Text(
            text = stringResource(R.string.calibration_step_initializing),
            color = color,
            style = MaterialTheme.typography.titleSmall,
            modifier = Modifier.padding(start = 8.dp)
        )
    }
    val fraction = progress.coerceIn(0f, 1f)
    val text = stringResource(R.string.calibration_initialization_progress, (fraction * 100f).toInt())
    Column(
        modifier = Modifier.semantics(mergeDescendants = true) {},
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Text(text = text)
        LinearProgressIndicator(progress = { fraction }, modifier = Modifier.fillMaxWidth())
    }
}

/**
 * Non-interactive chip naming whether the device is still or moving, with an icon so the state
 * does not rely on colour alone.
 *
 * @param iconRes drawable resource of the icon.
 * @param textRes string resource of the state name.
 * @param moving true to use the tertiary container colours, false for the secondary ones.
 */
@Composable
private fun StateChip(iconRes: Int, textRes: Int, moving: Boolean) {
    val container = if (moving) {
        MaterialTheme.colorScheme.tertiaryContainer
    } else {
        MaterialTheme.colorScheme.secondaryContainer
    }
    val content: Color = if (moving) {
        MaterialTheme.colorScheme.onTertiaryContainer
    } else {
        MaterialTheme.colorScheme.onSecondaryContainer
    }
    Surface(
        shape = MaterialTheme.shapes.small,
        color = container,
        contentColor = content,
        modifier = Modifier.wrapContentWidth()
    ) {
        Row(
            modifier = Modifier.padding(horizontal = 12.dp, vertical = 6.dp),
            verticalAlignment = Alignment.CenterVertically
        ) {
            Icon(
                painter = painterResource(iconRes),
                contentDescription = null,
                modifier = Modifier.size(18.dp)
            )
            Text(
                text = stringResource(textRes),
                style = MaterialTheme.typography.labelLarge,
                modifier = Modifier.padding(start = 8.dp)
            )
        }
    }
}

/**
 * Determinate progress of the recorded positions and the note about a skipped position. Shows
 * nothing about the count while the number of required positions is unknown (zero).
 *
 * @param state state of the screen; reads positions found and required and whether the last
 * position was skipped.
 */
@Composable
private fun PositionsProgress(state: CalibrationExperimentUiState) {
    val required = state.measurementsRequired
    if (required > 0) {
        val found = state.measurementsFound.coerceIn(0, required)
        Column(
            modifier = Modifier.semantics(mergeDescendants = true) {},
            verticalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            Text(text = stringResource(R.string.calibration_positions_progress, found, required))
            LinearProgressIndicator(
                progress = { found.toFloat() / required },
                modifier = Modifier.fillMaxWidth()
            )
        }
    }
    if (state.lastPositionSkipped) {
        Text(
            text = stringResource(R.string.calibration_position_skipped),
            color = MaterialTheme.colorScheme.error
        )
    }
}

/**
 * Title of a region of the screen, marked as a heading for accessibility services.
 *
 * @param titleRes string resource of the visible title.
 * @param descriptionRes string resource of the content description read by accessibility
 * services in place of the title.
 */
@Composable
private fun RegionTitle(titleRes: Int, descriptionRes: Int) {
    val description = stringResource(descriptionRes)
    Text(
        text = stringResource(titleRes),
        style = MaterialTheme.typography.titleMedium,
        modifier = Modifier
            .padding(top = 8.dp)
            .semantics {
                heading()
                contentDescription = description
            }
    )
}

/**
 * Full-width button with a minimum height of 48 dp (the minimum touch target).
 *
 * @param text label of the button.
 * @param enabled false to render the button disabled and ignore clicks.
 * @param onClick called when the user presses the button.
 * @param primary true to render a filled button for the main action of a region, false (the
 * default) to render an outlined one.
 */
@Composable
private fun ActionButton(
    text: String,
    enabled: Boolean,
    onClick: () -> Unit,
    primary: Boolean = false
) {
    val modifier = Modifier
        .fillMaxWidth()
        .heightIn(min = 48.dp)
    if (primary) {
        Button(onClick = onClick, enabled = enabled, modifier = modifier) { Text(text) }
    } else {
        OutlinedButton(onClick = onClick, enabled = enabled, modifier = modifier) { Text(text) }
    }
}
