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

import android.net.MacAddress
import android.net.wifi.rtt.RangingResult
import android.os.Build
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

/** It runs on Android 16 because `RangingResult.Builder` does not exist in the version of the other tests. */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [Build.VERSION_CODES.BAKLAVA])
class AndroidWifiRttBackendTest {

    @Test
    fun toRawResult_success_hasTheMeasurement() {
        val result = builder(RangingResult.STATUS_SUCCESS)
            .setDistanceMm(1500).setDistanceStdDevMm(20).setRangingTimestampMillis(2000L)
            .setNumAttemptedMeasurements(8).setNumSuccessfulMeasurements(7).build()

        assertEquals(RttRawResult(ADDRESS, true, 1500, 20, 2000L), AndroidWifiRttBackend.toRawResult(result))
    }

    @Test
    fun toRawResult_failure_doesNotReadTheMeasurement() {
        val result = builder(RangingResult.STATUS_FAIL).build()

        // the platform does not allow to read the values of a failed result
        assertThrows(IllegalStateException::class.java) { result.rangingTimestampMillis }
        assertEquals(RttRawResult(ADDRESS, false, 0, 0, 0L), AndroidWifiRttBackend.toRawResult(result))
    }

    @Test
    fun toRawResult_successWithoutMeasurements_isAFailure() {
        val none = builder(RangingResult.STATUS_SUCCESS)
            .setDistanceMm(900).setDistanceStdDevMm(20).setNumSuccessfulMeasurements(0).build()
        val zero = builder(RangingResult.STATUS_SUCCESS).setNumSuccessfulMeasurements(7).build()

        assertEquals(RttRawResult(ADDRESS, false, 0, 0, 0L), AndroidWifiRttBackend.toRawResult(none))
        assertEquals(RttRawResult(ADDRESS, false, 0, 0, 0L), AndroidWifiRttBackend.toRawResult(zero))
    }

    private fun builder(status: Int) =
        RangingResult.Builder().setStatus(status).setMacAddress(MacAddress.fromString(ADDRESS))

    private companion object {
        const val ADDRESS = "02:00:00:00:00:01"
    }
}
