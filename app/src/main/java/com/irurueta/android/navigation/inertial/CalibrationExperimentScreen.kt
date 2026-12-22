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
import androidx.compose.foundation.layout.width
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
import androidx.compose.material3.OutlinedCard
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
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
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import java.text.DateFormat
import java.util.Date

/**
 * Events emitted by [CalibrationExperimentScreen].
 *
 * @property onStartCalibration the user pressed Start calibration.
 * @property onStopCalibration the user pressed Stop calibration.
 * @property onSaveResult the user pressed Save result.
 * @property onRestoreResult the user pressed Restore result.
 * @property onProtocolSelected the user picked a protocol.
 * @property onAttitudeFilterSelected the user picked an attitude filter.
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
    val onAttitudeFilterSelected: (ExperimentAttitudeFilter) -> Unit = {},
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
 * - "Experiment": protocol selector with the instruction of the selected protocol, attitude
 *   filter selector, start or stop, elapsed time, share buttons and one [VariantMetricsRow] per variant. The rows are a lazy list keyed by variant id.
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
            val summary = state.resultSummary
            if (summary != null && !calibrating) {
                item(key = "calibration-result", contentType = "result") {
                    CalibrationResultCard(summary, state.resultSaved)
                }
            }
            item(key = "experiment-title", contentType = "heading") {
                RegionTitle(R.string.experiment_region_title, R.string.experiment_region_description)
            }
            item(key = "experiment-protocol", contentType = "controls") {
                Column(Modifier.selectableGroup()) {
                    Text(text = stringResource(R.string.experiment_protocol_label))
                    for (protocol in ExperimentProtocol.entries) {
                        RadioOption(
                            textRes = protocol.labelRes(),
                            selected = state.protocol == protocol,
                            enabled = !state.running,
                            onClick = { events.onProtocolSelected(protocol) }
                        )
                    }
                }
            }
            item(key = "experiment-instruction", contentType = "text") {
                Text(
                    text = stringResource(state.protocol.instructionRes()),
                    modifier = Modifier.semantics { liveRegion = LiveRegionMode.Polite }
                )
            }
            item(key = "experiment-filter", contentType = "controls") {
                Column(Modifier.selectableGroup()) {
                    Text(text = stringResource(R.string.experiment_filter_label))
                    for (filter in ExperimentAttitudeFilter.entries) {
                        RadioOption(
                            textRes = filter.labelRes(),
                            selected = state.attitudeFilter == filter,
                            enabled = !state.running,
                            onClick = { events.onAttitudeFilterSelected(filter) }
                        )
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
 * One option of a single choice selector: a full-width row of at least 48 dp with a radio button
 * and its label, which together are one selectable node.
 *
 * @param textRes string resource of the label.
 * @param selected true when this option is the selected one.
 * @param enabled false to render the option disabled and ignore clicks.
 * @param onClick called when the user picks the option.
 */
@Composable
private fun RadioOption(textRes: Int, selected: Boolean, enabled: Boolean, onClick: () -> Unit) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .heightIn(min = 48.dp)
            .selectable(
                selected = selected,
                enabled = enabled,
                role = Role.RadioButton,
                onClick = onClick
            ),
        verticalAlignment = Alignment.CenterVertically
    ) {
        RadioButton(selected = selected, onClick = null, enabled = enabled)
        Text(text = stringResource(textRes), modifier = Modifier.padding(start = 8.dp))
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
    ExperimentProtocol.ROTATION -> R.string.experiment_protocol_rotation
    ExperimentProtocol.HALF_TURN -> R.string.experiment_protocol_half_turn
}

/**
 * String resource of the instruction of a protocol: what the user has to do during the run.
 *
 * @return resource id.
 */
fun ExperimentProtocol.instructionRes(): Int = when (this) {
    ExperimentProtocol.REST_ATTITUDE,
    ExperimentProtocol.REST_POSE -> R.string.experiment_instruction_rest

    ExperimentProtocol.MOVE -> R.string.experiment_instruction_move
    ExperimentProtocol.ROTATION -> R.string.experiment_instruction_rotation
    ExperimentProtocol.HALF_TURN -> R.string.experiment_instruction_half_turn
}

/**
 * String resource of the name of an attitude filter.
 *
 * @return resource id.
 */
fun ExperimentAttitudeFilter.labelRes(): Int = when (this) {
    ExperimentAttitudeFilter.COMPLEMENTARY -> R.string.attitude_source_complementary
    ExperimentAttitudeFilter.KALMAN -> R.string.attitude_source_kalman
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
    ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE ->
        R.string.variant_library_calibration_without_noise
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
 * Card with the calibration result in memory (solved or restored), shown below the calibrate
 * controls while the calibrator is not running: when it was solved, the device temperature,
 * whether it is the stored result (the one the 3DoF and 6DoF screens use), the accelerometer,
 * gyroscope and magnetometer blocks and whether it holds a noise profile. A block the result does
 * not have is replaced by a text saying that the sensor is not calibrated. Values are in device
 * axes, see [CalibrationResultSummary].
 *
 * @param summary result to show.
 * @param saved true when the result is the stored one.
 */
@Composable
private fun CalibrationResultCard(summary: CalibrationResultSummary, saved: Boolean) {
    val description = stringResource(R.string.calibration_result_description)
    val solvedAt = remember(summary.timestampMillis) {
        DateFormat.getDateTimeInstance(DateFormat.MEDIUM, DateFormat.SHORT)
            .format(Date(summary.timestampMillis))
    }
    OutlinedCard(modifier = Modifier.fillMaxWidth()) {
        Column(
            modifier = Modifier.padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            Text(
                text = stringResource(R.string.calibration_result_title),
                style = MaterialTheme.typography.titleSmall,
                modifier = Modifier.semantics {
                    heading()
                    contentDescription = description
                }
            )
            Text(text = stringResource(R.string.calibration_result_solved_at, solvedAt))
            Text(
                text = summary.temperatureCelsius?.let {
                    stringResource(R.string.calibration_result_temperature, it)
                } ?: stringResource(R.string.calibration_result_temperature_unknown)
            )
            Text(
                text = stringResource(
                    if (saved) R.string.calibration_result_saved else R.string.calibration_result_not_saved
                )
            )
            Text(
                text = stringResource(
                    if (summary.hasNoiseProfile) {
                        R.string.calibration_result_noise_measured
                    } else {
                        R.string.calibration_result_noise_not_measured
                    }
                )
            )
            AccelerometerBlock(summary.accelerometer)
            VectorBlock(
                values = summary.gyroscopeBias,
                title = R.string.calibration_result_gyroscope_bias_title,
                format = R.string.calibration_result_gyroscope_bias_value,
                absent = R.string.calibration_result_gyroscope_absent
            )
            VectorBlock(
                values = summary.magnetometerHardIron,
                title = R.string.calibration_result_hard_iron_title,
                format = R.string.calibration_result_hard_iron_value,
                absent = R.string.calibration_result_magnetometer_absent
            )
        }
    }
}

/**
 * Accelerometer part of [CalibrationResultCard]: the sensor type it applies to, the bias per
 * device axis in m/s², and the scale factor errors (diagonal) and cross-couplings (off the
 * diagonal) of `Ma - I` in units of 10⁻³.
 *
 * @param accelerometer block to show, or null when the result has none.
 */
@Composable
private fun AccelerometerBlock(accelerometer: AccelerometerSummary?) {
    if (accelerometer == null) {
        Text(
            text = stringResource(R.string.calibration_result_accelerometer_absent),
            modifier = Modifier.padding(top = 8.dp)
        )
        return
    }
    Text(
        text = stringResource(
            if (accelerometer.sensorType == AccelerometerSensorType.ACCELEROMETER) {
                R.string.calibration_result_sensor_calibrated
            } else {
                R.string.calibration_result_sensor_uncalibrated
            }
        ),
        modifier = Modifier.padding(top = 8.dp)
    )
    VectorBlock(
        values = accelerometer.bias,
        title = R.string.calibration_result_bias_title,
        format = R.string.calibration_result_bias_value,
        absent = R.string.calibration_result_accelerometer_absent
    )
    Text(
        text = stringResource(R.string.calibration_result_matrix_title),
        style = MaterialTheme.typography.labelLarge,
        modifier = Modifier.padding(top = 8.dp)
    )
    for ((row, axis) in AXES.withIndex()) {
        AxisValuesRow(
            label = axis,
            values = List(3) { accelerometer.scaleAndCrossCoupling[3 * row + it] * MILLI },
            format = R.string.calibration_result_matrix_value
        )
    }
}

/**
 * A titled vector of [CalibrationResultCard], with one value per device axis, or a text saying it
 * is absent.
 *
 * @param values the three values in device axes order, or null when the result has none.
 * @param title string resource of the title of the values.
 * @param format string resource formatting one value.
 * @param absent string resource shown when there are no values.
 */
@Composable
private fun VectorBlock(values: List<Double>?, title: Int, format: Int, absent: Int) {
    if (values == null) {
        Text(text = stringResource(absent), modifier = Modifier.padding(top = 8.dp))
        return
    }
    Text(
        text = stringResource(title),
        style = MaterialTheme.typography.labelLarge,
        modifier = Modifier.padding(top = 8.dp)
    )
    AxisValuesRow(label = null, values = values, format = format)
}

/**
 * One row of numbers of [CalibrationResultCard], laid out in equal columns so the values line
 * up and fit the width of a phone: an optional row label, then one column per device axis. When
 * there is no row label each value is prefixed with its axis (`x`, `y`, `z`).
 *
 * @param label row label (a device axis), or null to prefix each value with its axis.
 * @param values the three values, in device axes order.
 * @param format string resource formatting one value.
 */
@Composable
private fun AxisValuesRow(label: String?, values: List<Double>, format: Int) {
    Row(modifier = Modifier.fillMaxWidth()) {
        if (label != null) {
            Text(text = label, modifier = Modifier.width(24.dp))
        }
        for ((index, value) in values.withIndex()) {
            val number = stringResource(format, value)
            Text(
                text = if (label == null) "${AXES[index]} $number" else number,
                modifier = Modifier.weight(1f),
                textAlign = TextAlign.End,
                fontFamily = FontFamily.Monospace
            )
        }
    }
}

/**
 * Device axes, as the row labels of the scale and cross-coupling matrix of
 * [CalibrationResultCard].
 */
private val AXES = listOf("x", "y", "z")

/**
 * Factor that shows a dimensionless value in units of 10⁻³.
 */
private const val MILLI = 1000.0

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
