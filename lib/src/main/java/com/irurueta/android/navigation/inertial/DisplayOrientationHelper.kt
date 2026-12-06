/*
 * Copyright (C) 2022 Alberto Irurueta Carro (alberto@irurueta.com)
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
import android.os.Build
import android.view.Surface
import android.view.WindowManager

/**
 * Obtains the rotation of the user interface (the display) with respect to the natural
 * orientation of the device screen.
 *
 * Android reports sensor values in the device frame, which is fixed to the hardware and does not
 * turn when the user interface rotates to landscape. The library therefore never applies the
 * display rotation: attitudes and poses always refer to the device frame. An application that
 * draws a result needs this rotation to build its view matrix so that the scene stays upright
 * on screen.
 *
 * The functions read the rotation of the display associated to the provided context each time
 * they are called (nothing is cached), so they follow configuration changes.
 *
 * @see "Conventions" page (conventions.adoc, section "Display rotation") of the documentation
 * site.
 */
object DisplayOrientationHelper {

    /**
     * Gets the rotation of the display with respect to the natural orientation of the device
     * screen, expressed in degrees.
     *
     * On SDK 30 or later the rotation is read from the display of the provided context (which
     * must therefore be associated to a display, such as an activity); on older versions it is
     * read from the default display of the window manager.
     *
     * @param context Android context used to obtain the display.
     * @return rotation expressed in degrees. Can be either 0.0, 90.0, 180.0 or 270.0 degrees
     * (`Surface.ROTATION_0` to `Surface.ROTATION_270`); 0.0 for any other value reported by the
     * platform.
     */
    @Suppress("DEPRECATION")
    fun getDisplayRotationDegrees(context: Context): Double {
        // Device orientation (portrait, landscape, etc)
        val rotation =  if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            context.display.rotation
        } else {
            val windowManager = context.getSystemService(
                Context.WINDOW_SERVICE
            ) as WindowManager

            windowManager.defaultDisplay.rotation
        }

        return when (rotation) {
            Surface.ROTATION_0 -> 0.0
            Surface.ROTATION_90 -> 90.0
            Surface.ROTATION_180 -> 180.0
            Surface.ROTATION_270 -> 270.0
            else -> 0.0
        }
    }

    /**
     * Gets the rotation of the display with respect to the natural orientation of the device
     * screen, expressed in radians.
     *
     * @param context Android context used to obtain the display.
     * @return rotation expressed in radians: 0, π/2, π or 3π/2.
     * @see [getDisplayRotationDegrees]
     */
    fun getDisplayRotationRadians(context: Context): Double {
        return Math.toRadians(getDisplayRotationDegrees(context))
    }
}