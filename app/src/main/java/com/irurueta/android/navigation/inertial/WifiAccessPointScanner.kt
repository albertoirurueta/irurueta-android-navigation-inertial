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

import android.annotation.SuppressLint
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.net.wifi.ScanResult
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Handler
import android.os.Looper

/**
 * Keeps the list of nearby Wi-Fi access points up to date while started, and by doing so keeps fresh the
 * scan that [AndroidWifiRttBackend] needs to range.
 *
 * It asks Android for a scan every [SCAN_PERIOD_MS], the most that Android allows an application in the
 * foreground (4 every 2 minutes), unless [canScan] says no, because ranging stops for seconds during a scan, and also reports the results of the scans of other applications. It must be
 * used from the main thread, and started only with the permissions of [RttPermissions].
 *
 * @param context any context.
 * @property canScan asked before each scan; `false` skips it.
 * @property listener receives the access points of each scan, strongest first, on the main thread.
 */
class WifiAccessPointScanner(
    context: Context,
    private val canScan: () -> Boolean = { true },
    private val listener: (List<NearbyAccessPoint>) -> Unit
) {

    /** Application context, so that the receiver does not hold the screen. */
    private val appContext = context.applicationContext

    /** Platform manager, or `null` if the device has no Wi-Fi. */
    private val wifiManager = appContext.getSystemService(WifiManager::class.java)

    /** Runs the periodic scans. */
    private val handler = Handler(Looper.getMainLooper())

    /** Asks for a scan and schedules the next one. */
    private val scan = object : Runnable {
        @Suppress("DEPRECATION")
        override fun run() {
            if (canScan()) {
                wifiManager?.startScan()
            }
            handler.postDelayed(this, SCAN_PERIOD_MS)
        }
    }

    /** Reports the results when a scan ends. */
    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context?, intent: Intent?) = report()
    }

    /** Whether the scanner is started. */
    private var started = false

    /**
     * Reports the last scan and starts scanning. Does nothing if already started.
     */
    fun start() {
        if (started) {
            return
        }
        started = true
        appContext.registerReceiver(receiver, IntentFilter(WifiManager.SCAN_RESULTS_AVAILABLE_ACTION))
        report()
        handler.post(scan)
    }

    /**
     * Stops scanning. Does nothing if not started.
     */
    fun stop() {
        if (!started) {
            return
        }
        started = false
        handler.removeCallbacks(scan)
        appContext.unregisterReceiver(receiver)
    }

    /** Gives the access points of the last scan to [listener]. */
    @SuppressLint("MissingPermission")
    private fun report() {
        val results = try {
            wifiManager?.scanResults.orEmpty()
        } catch (ignored: SecurityException) {
            // the permission was revoked: there is nothing to show
            emptyList()
        }
        listener(results.map { toAccessPoint(it) }.sortedByDescending { it.rssiDbm })
    }

    companion object {
        /** Time between scans, in milliseconds. */
        const val SCAN_PERIOD_MS = 30_000L

        /**
         * Converts a platform scan result.
         *
         * @param result scan result.
         * @return the access point.
         */
        @Suppress("DEPRECATION")
        fun toAccessPoint(result: ScanResult) = NearbyAccessPoint(
            result.BSSID.orEmpty(), result.SSID.orEmpty(), result.level, supportsRtt(result)
        )

        /**
         * Tells whether an access point announces Wi-Fi RTT, with any of the two standards.
         *
         * @param result scan result.
         * @return `true` if it can be ranged.
         */
        private fun supportsRtt(result: ScanResult): Boolean =
            result.is80211mcResponder ||
                (Build.VERSION.SDK_INT >= Build.VERSION_CODES.VANILLA_ICE_CREAM && result.is80211azNtbResponder)
    }
}
