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

import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.os.BatteryManager
import android.os.Build

/**
 * Reads the device model, Android version and battery temperature.
 *
 * @property context Android context used to read the sticky battery broadcast.
 */
class DeviceInfoReader(private val context: Context) {

    /**
     * Battery temperature in degrees Celsius, a proxy of how warm the device is.
     *
     * @return temperature, or null when the battery does not report it.
     */
    fun batteryTemperatureCelsius(): Double? {
        val intent = context.registerReceiver(null, IntentFilter(Intent.ACTION_BATTERY_CHANGED))
        val tenths = intent?.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, Int.MIN_VALUE)
            ?: Int.MIN_VALUE
        return if (tenths == Int.MIN_VALUE) null else tenths / 10.0
    }

    /**
     * Reads the device information of a report.
     *
     * @return model, Android version, current time and battery temperature.
     */
    fun read(): DeviceInfo = DeviceInfo(
        model = Build.MODEL,
        androidVersion = "${Build.VERSION.RELEASE} (API ${Build.VERSION.SDK_INT})",
        timestampMillis = System.currentTimeMillis(),
        batteryTemperatureCelsius = batteryTemperatureCelsius()
    )
}
