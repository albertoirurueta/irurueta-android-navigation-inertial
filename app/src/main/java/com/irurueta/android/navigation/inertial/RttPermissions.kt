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
import android.content.Context
import android.content.pm.PackageManager
import android.os.Build

/**
 * Runtime permissions and hardware check needed by Wi-Fi RTT ranging.
 */
object RttPermissions {

    /**
     * Permissions to request at runtime: fine location and, since Android 13, nearby Wi-Fi devices.
     *
     * @return permission names.
     */
    fun required(): Array<String> =
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.NEARBY_WIFI_DEVICES)
        } else {
            arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
        }

    /**
     * Permissions of [required] that are not granted.
     *
     * @param context any context.
     * @return missing permission names; empty if all are granted.
     */
    fun missing(context: Context): Array<String> =
        required().filter {
            context.checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED
        }.toTypedArray()

    /**
     * True if every permission of [required] is granted.
     *
     * @param context any context.
     * @return true if nothing is missing.
     */
    fun hasAll(context: Context): Boolean = missing(context).isEmpty()

    /**
     * True if the device declares Wi-Fi RTT hardware support.
     *
     * @param context any context.
     * @return true if `android.hardware.wifi.rtt` is available.
     */
    fun isRttSupported(context: Context): Boolean =
        Build.VERSION.SDK_INT >= Build.VERSION_CODES.P &&
            context.packageManager.hasSystemFeature(PackageManager.FEATURE_WIFI_RTT)
}
