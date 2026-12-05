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

import android.app.Activity
import android.view.Surface

/**
 * Reads the rotation of the display content of a screen of the sample app.
 *
 * The rotation `ρ` is the counter-clockwise angle of the drawn content with respect to the
 * natural orientation of the device (0, π/2, π or 3π/2 radians for `Surface.ROTATION_0`, `_90`,
 * `_180` and `_270`). The 3DoF and 6DoF screens use it to turn the device axes, in which the
 * library reports the attitude and the pose, into the axes of what is drawn:
 * `PoseViewTransform.viewMatrix` applies `Rz(-ρ)` on the left of the view matrix.
 *
 * The value normally comes from the library's [DisplayOrientationHelper], which asks the display
 * associated with the context. Some environments do not associate an activity with a display and
 * throw [UnsupportedOperationException] there (Robolectric does, for an activity built with its
 * controller); in that case the rotation is read from the default display of the window manager
 * of the activity, which is the same display for a single-display device.
 */
internal object DisplayRotation {

    /**
     * Gets the rotation of the display content of the given screen.
     *
     * @param activity screen whose display is read.
     * @return counter-clockwise rotation of the content from the natural orientation, in radians:
     * 0, π/2, π or 3π/2.
     */
    fun radians(activity: Activity): Double {
        return try {
            DisplayOrientationHelper.getDisplayRotationRadians(activity)
        } catch (_: UnsupportedOperationException) {
            surfaceRotationToRadians(defaultDisplayRotation(activity))
        }
    }

    /**
     * Converts one of the `Surface.ROTATION_*` constants into radians.
     *
     * @param rotation `Surface.ROTATION_0`, `ROTATION_90`, `ROTATION_180` or `ROTATION_270`.
     * @return rotation in radians; 0 for any other value.
     */
    fun surfaceRotationToRadians(rotation: Int): Double {
        return when (rotation) {
            Surface.ROTATION_90 -> Math.PI / 2.0
            Surface.ROTATION_180 -> Math.PI
            Surface.ROTATION_270 -> 3.0 * Math.PI / 2.0
            else -> 0.0
        }
    }

    /**
     * Reads the rotation of the default display of the window manager of a screen.
     *
     * @param activity screen whose window manager is asked.
     * @return one of the `Surface.ROTATION_*` constants.
     */
    @Suppress("DEPRECATION")
    private fun defaultDisplayRotation(activity: Activity): Int {
        return activity.windowManager.defaultDisplay.rotation
    }
}
