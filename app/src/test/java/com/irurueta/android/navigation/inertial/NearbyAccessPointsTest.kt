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

import android.net.wifi.ScanResult
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

@RunWith(RobolectricTestRunner::class)
class NearbyAccessPointsTest {

    private val plan = FusedLocationFixtures.plan(4)

    private val idle = FusedLocationUiState()

    @Test
    fun planCoverage_countsTheAccessPointsIgnoringCase() {
        val mixed = FusedFloorPlan(
            accessPoints = listOf(
                FusedAccessPoint("02:00:00:00:00:AA", 0.0, 0.0, 2.0),
                FusedAccessPoint("02:00:00:00:00:bb", 1.0, 0.0, 2.0),
                FusedAccessPoint("02:00:00:00:00:cc", 1.0, 1.0, 2.0)
            )
        )
        val nearby = listOf(
            NearbyAccessPoint("02:00:00:00:00:aa", "", -50, true),
            NearbyAccessPoint("02:00:00:00:00:bb", "", -50, false),
            NearbyAccessPoint("02:00:00:00:00:dd", "", -50, true)
        )
        assertEquals(PlanCoverage(3, 2, 1), PlanCoverage.of(mixed, nearby))
    }

    @Test
    fun hasRealAccessPoints_needsAWifiAddress() {
        assertTrue(hasRealAccessPoints(plan))
        assertFalse(hasRealAccessPoints(FusedFloorPlan()))
        assertFalse(hasRealAccessPoints(FusedFloorPlan(accessPoints = listOf(FusedAccessPoint("ap1", 0.0, 0.0, 2.0)))))
    }

    @Test
    fun positionAdvice_saysWhatIsMissing() {
        assertNull(positionAdvice(plan, null, idle))
        assertEquals(
            "Access points of the plan: 2 of 4 in range, 2 with Wi-Fi RTT. A position needs at least 3.",
            positionAdvice(plan, FusedLocationFixtures.nearby(2), idle)
        )
        assertEquals(
            "Access points of the plan: 3 of 4 in range, 3 with Wi-Fi RTT",
            positionAdvice(plan, FusedLocationFixtures.nearby(3), idle)
        )
        assertEquals(
            "Access points of the plan: 4 of 4 in range, 4 with Wi-Fi RTT, 2 answering now. " +
                "A position needs 3 answering: move closer to them.",
            positionAdvice(plan, FusedLocationFixtures.nearby(4), FusedLocationUiState(running = true, answeringCount = 2))
        )
        val wifiOnly = FusedLocationUiState(running = true, wifi = MapEstimate(1.0, 2.0))
        assertTrue(positionAdvice(plan, null, wifiOnly)!!.startsWith("Walk several meters"))
        assertNull(positionAdvice(plan, null, wifiOnly.copy(fused = MapEstimate(1.0, 2.0))))
    }

    @Test
    fun nearbySummary_explainsAnEmptyList() {
        assertTrue(nearbySummary(null).startsWith("Press Start"))
        assertTrue(nearbySummary(emptyList()).startsWith("No access point found"))
        assertTrue(
            nearbySummary(listOf(NearbyAccessPoint("a", "", -50, false))).endsWith("no position is possible here")
        )
        assertEquals("a  (hidden)  -50 dBm", nearbyLine(NearbyAccessPoint("a", "", -50, true)))
    }

    @Test
    @Suppress("DEPRECATION")
    fun scanResult_isConverted() {
        val result = ScanResult()
        result.BSSID = "02:00:00:00:00:01"
        result.SSID = "office"
        result.level = -61
        assertEquals(
            NearbyAccessPoint("02:00:00:00:00:01", "office", -61, false),
            WifiAccessPointScanner.toAccessPoint(result)
        )
    }
}
