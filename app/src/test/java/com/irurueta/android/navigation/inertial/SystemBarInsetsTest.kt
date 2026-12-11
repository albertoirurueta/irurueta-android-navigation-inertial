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
import android.os.Looper
import android.view.View
import androidx.core.graphics.Insets
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.irurueta.android.navigation.inertial.app.R
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf

/**
 * Tests of [SystemBarInsets], the helper that pads the content of every screen by the system-bar,
 * display-cutout and keyboard insets (issue #49).
 *
 * The Robolectric SDK is below API 35, so the window itself dispatches zero insets; each test
 * dispatches its own insets to the content view, as an edge-to-edge window on API 35+ would.
 * The attitude and pose screens are checked in their own `*ActivityTest`.
 */
@RunWith(RobolectricTestRunner::class)
class SystemBarInsetsTest {

    @Test
    fun apply_whenSystemBarInsetsDispatched_padsContentAndMovesFirstButtonBelowTopInset() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()
        val content = activity.findViewById<View>(android.R.id.content)

        dispatch(content, systemBars(Insets.of(0, TOP, 0, BOTTOM)))
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals(0, content.paddingLeft)
        assertEquals(TOP, content.paddingTop)
        assertEquals(0, content.paddingRight)
        assertEquals(BOTTOM, content.paddingBottom)
        val location = IntArray(2)
        activity.findViewById<View>(R.id.attitude_button).getLocationInWindow(location)
        assertTrue(location[1] >= TOP)
    }

    @Test
    fun apply_whenZeroInsetsDispatched_leavesNoPadding() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()
        val content = activity.findViewById<View>(android.R.id.content)
        dispatch(content, systemBars(Insets.of(0, TOP, 0, BOTTOM)))

        dispatch(content, systemBars(Insets.NONE))

        assertPadding(content, 0, 0, 0, 0)
    }

    @Test
    fun apply_whenLaunched_hasNoPaddingBelowApi35() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()
        shadowOf(Looper.getMainLooper()).idle()

        assertPadding(activity.findViewById(android.R.id.content), 0, 0, 0, 0)
    }

    @Test
    fun apply_whenCutoutAndKeyboardDispatched_padsByTheUnionOfAllTypes() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()
        val content = activity.findViewById<View>(android.R.id.content)
        val insets = WindowInsetsCompat.Builder()
            .setInsets(WindowInsetsCompat.Type.systemBars(), Insets.of(0, TOP, 0, BOTTOM))
            .setInsets(WindowInsetsCompat.Type.displayCutout(), Insets.of(CUTOUT, 0, 0, 0))
            .setInsets(WindowInsetsCompat.Type.ime(), Insets.of(0, 0, 0, KEYBOARD))
            .build()

        dispatch(content, insets)

        // the keyboard is taller than the navigation bar, so it decides the bottom padding
        assertPadding(content, CUTOUT, TOP, 0, KEYBOARD)
    }

    @Test
    fun apply_consumesTheInsets() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()
        val content = activity.findViewById<View>(android.R.id.content)

        val result = dispatch(content, systemBars(Insets.of(0, TOP, 0, BOTTOM)))

        assertTrue(result.isConsumed)
    }

    @Test
    fun sensorRecorderActivity_contentPaddingFollowsDispatchedInsets() {
        assertContentPaddingFollowsInsets(
            Robolectric.buildActivity(SensorRecorderActivity::class.java).setup().get()
        )
    }

    @Test
    fun calibrationExperimentActivity_contentPaddingFollowsDispatchedInsets() {
        assertContentPaddingFollowsInsets(
            Robolectric.buildActivity(CalibrationExperimentActivity::class.java).setup().get()
        )
    }

    /**
     * Checks that the content view of a launched screen is padded by dispatched system-bar
     * insets, and that the padding returns to zero with zero insets.
     *
     * @param activity launched screen.
     */
    @Test
    fun theme_hasNoActionBar() {
        val activity = Robolectric.buildActivity(MainActivity::class.java).setup().get()

        assertNull(activity.supportActionBar)
    }

    @Test
    fun hideSystemBars_onTheAttitudeAndPoseScreens_hidesTheBarsUntilASwipe() {
        for (screen in listOf(AttitudeActivity::class.java, LocalPoseEstimatorActivity::class.java)) {
            val activity = Robolectric.buildActivity(screen).create().get()
            val controller = WindowCompat.getInsetsController(activity.window, activity.window.decorView)

            assertEquals(
                screen.simpleName,
                WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE,
                controller.systemBarsBehavior
            )
        }
    }

    @Test
    fun hideSystemBars_isNotUsedOnTheOtherScreens() {
        for (screen in listOf(
            MainActivity::class.java,
            SensorRecorderActivity::class.java,
            CalibrationExperimentActivity::class.java
        )) {
            val activity = Robolectric.buildActivity(screen).create().get()
            val controller = WindowCompat.getInsetsController(activity.window, activity.window.decorView)

            assertNotEquals(
                screen.simpleName,
                WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE,
                controller.systemBarsBehavior
            )
        }
    }

    private fun assertContentPaddingFollowsInsets(activity: Activity) {
        val content = activity.findViewById<View>(android.R.id.content)

        dispatch(content, systemBars(Insets.of(SIDE, TOP, SIDE, BOTTOM)))
        assertPadding(content, SIDE, TOP, SIDE, BOTTOM)

        dispatch(content, systemBars(Insets.NONE))
        assertPadding(content, 0, 0, 0, 0)
    }

    /**
     * Checks the four paddings of a view.
     *
     * @param view checked view.
     * @param left expected left padding, in pixels.
     * @param top expected top padding, in pixels.
     * @param right expected right padding, in pixels.
     * @param bottom expected bottom padding, in pixels.
     */
    private fun assertPadding(view: View, left: Int, top: Int, right: Int, bottom: Int) {
        assertEquals(left, view.paddingLeft)
        assertEquals(top, view.paddingTop)
        assertEquals(right, view.paddingRight)
        assertEquals(bottom, view.paddingBottom)
    }

    /**
     * Dispatches window insets to a view, as the window does on a layout pass.
     *
     * @param view view receiving the insets.
     * @param insets dispatched insets.
     * @return the insets left after the view and its listener handled them.
     */
    private fun dispatch(view: View, insets: WindowInsetsCompat): WindowInsetsCompat =
        ViewCompat.dispatchApplyWindowInsets(view, insets)

    /**
     * Builds window insets with only system-bar insets.
     *
     * @param bars system-bar insets, in pixels.
     * @return the window insets.
     */
    private fun systemBars(bars: Insets): WindowInsetsCompat =
        WindowInsetsCompat.Builder()
            .setInsets(WindowInsetsCompat.Type.systemBars(), bars)
            .build()

    private companion object {
        /**
         * Top inset (status bar plus title bar), in pixels.
         */
        const val TOP = 120

        /**
         * Bottom inset (navigation bar), in pixels.
         */
        const val BOTTOM = 60

        /**
         * Side inset (navigation bar in landscape), in pixels.
         */
        const val SIDE = 30

        /**
         * Left display-cutout inset, in pixels.
         */
        const val CUTOUT = 40

        /**
         * Keyboard inset, in pixels.
         */
        const val KEYBOARD = 300
    }
}
