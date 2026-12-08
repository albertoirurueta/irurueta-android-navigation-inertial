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
import androidx.core.content.edit

/**
 * Persisted options of the sample app that are shared by several screens.
 *
 * The "use magnetometer" switch of the 3DoF attitude screen and of the 6DoF pose screen share one
 * stored value, kept in the private [SharedPreferences][android.content.SharedPreferences] file
 * [FILE_NAME]. Its default is `true`: the magnetometer steers the heading. When it is `false` the
 * magnetometer is never requested and the heading is relative to the start.
 */
internal object SampleOptions {

    /** Name of the preferences file. */
    const val FILE_NAME = "sample_options"

    /** Key of the "use magnetometer" option. */
    const val KEY_USE_MAGNETOMETER = "use_magnetometer"

    /**
     * Reads the "use magnetometer" option.
     *
     * @param context context used to open the preferences.
     * @return stored value, `true` when none was stored.
     */
    fun useMagnetometer(context: Context): Boolean =
        context.getSharedPreferences(FILE_NAME, Context.MODE_PRIVATE)
            .getBoolean(KEY_USE_MAGNETOMETER, true)

    /**
     * Stores the "use magnetometer" option.
     *
     * @param context context used to open the preferences.
     * @param value value to store.
     */
    fun setUseMagnetometer(context: Context, value: Boolean) {
        context.getSharedPreferences(FILE_NAME, Context.MODE_PRIVATE)
            .edit { putBoolean(KEY_USE_MAGNETOMETER, value) }
    }
}
