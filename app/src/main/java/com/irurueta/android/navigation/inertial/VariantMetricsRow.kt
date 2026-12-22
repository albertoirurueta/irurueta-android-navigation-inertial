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

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedCard
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import com.irurueta.android.navigation.inertial.app.R

/**
 * Component showing the metrics of one experiment variant: its name, the attitude drift, the
 * position error and the rotation error, each only when known.
 *
 * States ([VariantMetricsState.status]): [VariantStatus.DEFAULT] shows the metrics,
 * [VariantStatus.RUNNING] shows "Running" and the partial metrics, [VariantStatus.EMPTY] shows
 * "No data yet" and [VariantStatus.ERROR] shows the error. The whole row is one accessibility
 * node whose description reads the name followed by the content.
 *
 * @param state state to render.
 * @param modifier modifier of the row.
 */
@Composable
fun VariantMetricsRow(state: VariantMetricsState, modifier: Modifier = Modifier) {
    val lines = buildList {
        when (state.status) {
            VariantStatus.EMPTY -> add(stringResource(R.string.variant_empty))
            VariantStatus.ERROR -> add(stringResource(R.string.variant_error, state.error.orEmpty()))
            VariantStatus.RUNNING, VariantStatus.DEFAULT -> {
                if (state.status == VariantStatus.RUNNING) {
                    add(stringResource(R.string.variant_running))
                }
                state.attitudeDriftDegrees?.let {
                    add(stringResource(R.string.variant_attitude_drift_degrees, it))
                }
                state.positionErrorMeters?.let {
                    add(stringResource(R.string.variant_position_error_meters, it))
                }
                state.rotationErrorDegrees?.let {
                    add(stringResource(R.string.variant_rotation_error_degrees, it))
                }
            }
        }
    }
    val description = stringResource(
        R.string.variant_row_description, state.name, lines.joinToString(". ")
    )
    OutlinedCard(
        modifier = modifier
            .fillMaxWidth()
            .heightIn(min = 48.dp)
            .semantics(mergeDescendants = true) { contentDescription = description }
    ) {
        Column(modifier = Modifier.padding(12.dp)) {
            Text(text = state.name, style = MaterialTheme.typography.titleSmall)
            for (line in lines) {
                Text(
                    text = line,
                    style = MaterialTheme.typography.bodyMedium,
                    color = if (state.status == VariantStatus.ERROR) {
                        MaterialTheme.colorScheme.error
                    } else {
                        MaterialTheme.colorScheme.onSurface
                    }
                )
            }
        }
    }
}
