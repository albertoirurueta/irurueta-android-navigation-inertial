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

/**
 * Wi-Fi access point seen in the last scan.
 *
 * @property bssid address of the access point, which is its identifier in a plan file.
 * @property ssid name of its network, empty when hidden.
 * @property rssiDbm received signal strength, in dBm.
 * @property supportsRtt `true` if it announces that it answers Wi-Fi RTT ranging (IEEE 802.11mc or 802.11az).
 */
data class NearbyAccessPoint(
    val bssid: String,
    val ssid: String,
    val rssiDbm: Int,
    val supportsRtt: Boolean
)

/**
 * How many access points of a plan can be ranged, from the last Wi-Fi scan.
 *
 * @property total access points of the plan.
 * @property inRange how many of them are in the scan.
 * @property ranging how many of those support Wi-Fi RTT.
 */
data class PlanCoverage(val total: Int, val inRange: Int, val ranging: Int) {

    companion object {
        /** Ranges that a Wi-Fi only position needs (see [WifiPositionSolver]). */
        const val MIN_ACCESS_POINTS = 3

        /**
         * Compares a plan with a scan. Identifiers are compared ignoring case.
         *
         * @param plan floor plan.
         * @param nearby access points of the last scan.
         * @return the coverage.
         */
        fun of(plan: FusedFloorPlan, nearby: List<NearbyAccessPoint>): PlanCoverage {
            val byId = nearby.associateBy { it.bssid.lowercase() }
            val found = plan.accessPoints.mapNotNull { byId[it.id.lowercase()] }
            return PlanCoverage(plan.accessPoints.size, found.size, found.count { it.supportsRtt })
        }
    }
}

/** Format of the address of an access point, such as `a4:b1:c2:00:11:22`. */
private val BSSID_FORMAT = Regex("([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}")

/**
 * Tells whether a plan can match real access points. The bundled sample plan cannot: its identifiers are
 * placeholders.
 *
 * @param plan floor plan.
 * @return `true` if any access point is identified by a Wi-Fi address.
 */
fun hasRealAccessPoints(plan: FusedFloorPlan): Boolean =
    plan.accessPoints.any { BSSID_FORMAT.matches(it.id) }

/**
 * Explains why a plan gives no position, or what is missing to get one.
 *
 * @param plan floor plan.
 * @param nearby access points of the last scan, or `null` if there has been none.
 * @param ui state of the run.
 * @return the explanation, or `null` when there is nothing to say.
 */
fun positionAdvice(plan: FusedFloorPlan, nearby: List<NearbyAccessPoint>?, ui: FusedLocationUiState): String? {
    if (!hasRealAccessPoints(plan)) {
        return "This plan is only an example: its access points are not real, so no position can appear. " +
            "Open a plan file with the addresses and positions of your access points."
    }
    if (ui.running && ui.wifi.isAvailable) {
        return if (ui.fused.isAvailable) null else "Walk several meters to align the map and get the fused position"
    }
    if (nearby == null) {
        return null
    }
    val coverage = PlanCoverage.of(plan, nearby)
    val summary = "Access points of the plan: ${coverage.inRange} of ${coverage.total} in range, " +
        "${coverage.ranging} with Wi-Fi RTT"
    return if (ui.running) {
        "$summary, ${ui.answeringCount} answering now. A position needs ${PlanCoverage.MIN_ACCESS_POINTS} answering: " +
            "move closer to them."
    } else if (coverage.ranging < PlanCoverage.MIN_ACCESS_POINTS) {
        "$summary. A position needs at least ${PlanCoverage.MIN_ACCESS_POINTS}."
    } else {
        summary
    }
}
