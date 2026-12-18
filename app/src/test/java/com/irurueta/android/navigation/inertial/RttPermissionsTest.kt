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

import android.Manifest
import android.app.Application
import androidx.test.core.app.ApplicationProvider
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config
import java.util.concurrent.Executor

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class RttPermissionsTest {

    private val app: Application = ApplicationProvider.getApplicationContext()

    @Test
    fun required_includesNearbyDevicesOnTiramisu() {
        assertEquals(
            listOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.NEARBY_WIFI_DEVICES),
            RttPermissions.required().toList()
        )
    }

    @Test
    fun missingAndHasAll_followGrants() {
        assertFalse(RttPermissions.hasAll(app))
        assertEquals(2, RttPermissions.missing(app).size)
        shadowOf(app).grantPermissions(*RttPermissions.required())
        assertTrue(RttPermissions.hasAll(app))
        assertArrayEquals(emptyArray<String>(), RttPermissions.missing(app))
    }

    @Test
    fun isRttSupported_followsPackageManager() {
        shadowOf(app.packageManager).setSystemFeature(android.content.pm.PackageManager.FEATURE_WIFI_RTT, false)
        assertFalse(RttPermissions.isRttSupported(app))
        shadowOf(app.packageManager).setSystemFeature(android.content.pm.PackageManager.FEATURE_WIFI_RTT, true)
        assertTrue(RttPermissions.isRttSupported(app))
    }

    @Test
    fun backend_withoutManager_isUnavailableAndFails() {
        val backend = AndroidWifiRttBackend(app, null, null)
        assertFalse(backend.isAvailable)
        var failed = false
        backend.startRanging(listOf("a"), Executor { it.run() }, object : RttRangingBackend.Callback {
            override fun onResults(results: List<RttRawResult>) = Unit
            override fun onFailure(code: Int) {
                failed = true
            }
        })
        assertTrue(failed)
        var notified = 0
        backend.availabilityListener = { notified++ }
        backend.availabilityListener = null
        backend.release()
        backend.release()
        assertEquals(0, notified)
        assertTrue(AndroidWifiRttBackend.nowNs() >= 0)
    }

    @Test
    fun backend_create_buildsFromContext() {
        val backend = AndroidWifiRttBackend.create(app)
        assertTrue(backend.maxPeers >= 0)
        backend.release()
    }
}
