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
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.selection.selectableGroup
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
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
 * - "Calibrate": start or stop the calibrator, its status text, save and restore of the result,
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
            item(key = "calibrate-controls", contentType = "controls") {
                Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    ActionButton(
                        text = stringResource(
                            if (calibrating) R.string.calibrator_stop else R.string.calibrator_start
                        ),
                        enabled = calibrating || !state.running,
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
