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
import android.view.View
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat

/**
 * Keeps the content of a screen of the sample app clear of the status bar, the navigation bar, a
 * display cutout and the on-screen keyboard, and hides the system bars of the 3D screens.
 *
 * Why it is needed: the app targets SDK 37, so on Android 15 (API 35) and later the system draws
 * every window edge to edge, behind the system bars, and the opt-out attribute
 * (`windowOptOutEdgeToEdgeEnforcement`) is ignored since target SDK 36. Without inset handling the
 * status bar covers the top of every screen and the navigation bar covers the controls at the
 * bottom (issue #49). The theme has no action bar (`Theme.MaterialComponents.DayNight.NoActionBar`):
 * the app name is not repeated on every screen, and each Compose screen shows its own title.
 *
 * How it works: [apply] pads the content view of the activity (`android.R.id.content`, the parent
 * of the view set with `setContentView`) by the union of the system-bar, display-cutout and
 * keyboard (IME) insets it receives, and consumes them so that no child applies them again.
 *
 * - Below API 35 the decor view already fits the system windows, the dispatched insets are zero
 *   and the padding stays zero, so nothing changes on those devices.
 * - The keyboard inset keeps the file-name field of the sensor recorder visible while it is
 *   edited: when the keyboard is shown the bottom padding grows to its height (the larger of the
 *   keyboard and navigation bar insets, as the union of both types is used).
 * - [hideSystemBars] makes a screen immersive: the status and navigation bars are hidden, so
 *   their insets become zero and the content uses the whole screen (only a display cutout is
 *   still avoided). A swipe from an edge shows them for a moment over the content, which does
 *   not change the insets, so the content does not jump.
 * - Views that fill the screen (the OpenGL views of the attitude and pose screens) change size
 *   with the padding; their cameras are built from the actual view size, so the image is not
 *   distorted.
 *
 * Call [apply] once, right after `setContentView`, in `onCreate` of every screen, and
 * [hideSystemBars] as well on the attitude and pose screens.
 */
object SystemBarInsets {

    /**
     * Inset types the content is padded by: system bars (status and navigation bars), display
     * cutout and on-screen keyboard.
     */
    private val TYPES = WindowInsetsCompat.Type.systemBars() or
            WindowInsetsCompat.Type.displayCutout() or
            WindowInsetsCompat.Type.ime()

    /**
     * Makes the content view of an activity follow the system-bar, display-cutout and keyboard
     * insets, and requests the insets to be dispatched again so the padding is applied without
     * waiting for the next change.
     *
     * Every later dispatch (rotation, keyboard shown or hidden, bars shown or hidden) replaces
     * the padding with the new insets, and the insets are consumed, so the views inside the
     * content receive none. Calling it again replaces the previous listener. Must be called on
     * the main thread, after `setContentView`.
     *
     * @param activity activity whose content view is padded.
     */
    fun apply(activity: Activity) {
        val content = activity.findViewById<View>(android.R.id.content)
        ViewCompat.setOnApplyWindowInsetsListener(content) { view, insets ->
            val bars = insets.getInsets(TYPES)
            view.setPadding(bars.left, bars.top, bars.right, bars.bottom)
            WindowInsetsCompat.CONSUMED
        }
        ViewCompat.requestApplyInsets(content)
    }

    /**
     * Hides the status and navigation bars of an activity's window (immersive mode). They come
     * back for a moment, over the content, after a swipe from an edge of the screen
     * ([WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE]) and hide again by
     * themselves. Must be called on the main thread, after `setContentView`.
     *
     * @param activity activity whose system bars are hidden.
     */
    fun hideSystemBars(activity: Activity) {
        val window = activity.window
        WindowCompat.getInsetsController(window, window.decorView).apply {
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            hide(WindowInsetsCompat.Type.systemBars())
        }
    }
}
