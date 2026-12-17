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
import androidx.compose.foundation.text.selection.SelectionContainer
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp

/** Most access points listed, the strongest ones: the list is not virtualized. */
const val MAX_NEARBY_LISTED = 20

/**
 * Text above the list of nearby access points.
 *
 * @param nearby access points of the last scan, or `null` if there has been none.
 * @return what was found, or why there is nothing to list.
 */
fun nearbySummary(nearby: List<NearbyAccessPoint>?): String = when {
    nearby == null -> "Press Start to allow the app to look for access points"
    nearby.isEmpty() -> "No access point found: check that Wi-Fi and location are on"
    else -> {
        val ranging = nearby.count { it.supportsRtt }
        if (ranging == 0) {
            "None of the ${nearby.size} access points in range supports Wi-Fi RTT: no position is possible here"
        } else {
            "$ranging of the ${nearby.size} access points in range support Wi-Fi RTT"
        }
    }
}

/**
 * Text of one access point.
 *
 * @param accessPoint access point.
 * @return its address, network name and signal strength.
 */
fun nearbyLine(accessPoint: NearbyAccessPoint): String =
    "${accessPoint.bssid}  ${accessPoint.ssid.ifEmpty { "(hidden)" }}  ${accessPoint.rssiDbm} dBm"

/**
 * List of the nearby access points that support Wi-Fi RTT, with the address that identifies each one in a
 * plan file. The text can be selected to copy it. The others are only counted, as they cannot be ranged.
 *
 * @param nearby access points of the last scan, strongest first, or `null` if there has been none.
 * @param modifier modifier of the column.
 */
@Composable
fun NearbyAccessPointsPanel(nearby: List<NearbyAccessPoint>?, modifier: Modifier = Modifier) {
    val ranging = nearby.orEmpty().filter { it.supportsRtt }
    Column(modifier = modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(2.dp)) {
        Text(text = "Nearby access points", style = MaterialTheme.typography.titleSmall)
        Text(text = nearbySummary(nearby), style = MaterialTheme.typography.bodySmall)
        SelectionContainer {
            Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                for (accessPoint in ranging.take(MAX_NEARBY_LISTED)) {
                    Text(text = nearbyLine(accessPoint), style = MaterialTheme.typography.bodySmall)
                }
            }
        }
        if (ranging.size > MAX_NEARBY_LISTED) {
            Text(
                text = "and ${ranging.size - MAX_NEARBY_LISTED} more",
                style = MaterialTheme.typography.bodySmall
            )
        }
    }
}
