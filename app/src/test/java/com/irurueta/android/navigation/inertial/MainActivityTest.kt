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
import android.view.ViewGroup
import android.widget.Button
import android.widget.TextView
import com.irurueta.android.navigation.inertial.app.R
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.GraphicsMode

/**
 * Behaviour, screenshot and accessibility tests of [MainActivity], the launcher screen.
 *
 * The screen has a single visual state, `default` (the five buttons), captured in LTR/RTL and
 * light/dark as `.ui-screenshots/screen/MainActivity/default--<direction>--<theme>.png`.
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class MainActivityTest {

    @Test
    fun launch_showsOnlyTheFiveScreenButtons_inOrder() {
        val activity = launch()

        val buttons = buttons(activity)

        assertEquals(SCREENS.map { it.buttonId }, buttons.map { it.id })
        assertEquals(SCREENS.map { it.label }, buttons.map { it.text.toString() })
        for (button in buttons) {
            assertEquals(View.VISIBLE, button.visibility)
            assertTrue(button.isEnabled)
            assertTrue(button.isClickable)
        }
    }

    @Test
    fun launch_startsNoScreenByItself() {
        val activity = launch()

        assertNull(shadowOf(activity).nextStartedActivity)
    }

    @Test
    fun attitudeButton_startsAttitudeActivity() {
        assertStarts(R.id.attitude_button, AttitudeActivity::class.java)
    }

    @Test
    fun localPoseEstimatorButton_startsLocalPoseEstimatorActivity() {
        assertStarts(R.id.local_pose_estimator_button, LocalPoseEstimatorActivity::class.java)
    }

    @Test
    fun sensorRecorderButton_startsSensorRecorderActivity() {
        assertStarts(R.id.sensor_recorder_button, SensorRecorderActivity::class.java)
    }

    @Test
    fun calibrationExperimentButton_startsCalibrationExperimentActivity() {
        assertStarts(
            R.id.calibration_experiment_button,
            CalibrationExperimentActivity::class.java
        )
    }

    @Test
    fun fusedLocationButton_startsFusedLocationActivity() {
        assertStarts(R.id.fused_location_button, FusedLocationActivity::class.java)
    }

    @Test
    fun buttons_haveTouchTargetsOfAtLeast48dp() {
        val activity = launch()
        val minTouchTarget = MIN_TOUCH_TARGET_DP * activity.resources.displayMetrics.density

        for (button in buttons(activity)) {
            assertTrue(button.width >= minTouchTarget)
            assertTrue(button.height >= minTouchTarget)
        }
    }

    @Test
    fun capture_everyDirectionAndTheme() {
        for (rtl in listOf(false, true)) {
            for (dark in listOf(false, true)) {
                val activity = launch(rtl, dark)

                val file = UiScreenshots.capture(
                    activity.window.decorView, "screen", "MainActivity", DEFAULT,
                    if (rtl) "rtl" else "ltr", if (dark) "dark" else "light"
                )

                assertTrue(file.exists() && file.length() > 0)
                val expectedDirection =
                    if (rtl) View.LAYOUT_DIRECTION_RTL else View.LAYOUT_DIRECTION_LTR
                assertEquals(expectedDirection, activity.window.decorView.layoutDirection)
                assertEquals(SCREENS.size, buttons(activity).size)
            }
        }
    }

    @Test
    fun accessibility_report() {
        // report level: findings are printed, never failing
        val activity = launch()
        val minTouchTarget = MIN_TOUCH_TARGET_DP * activity.resources.displayMetrics.density
        var unnamed = 0
        var small = 0
        fun visit(view: View) {
            if (view.visibility != View.VISIBLE) return
            if (view.isClickable) {
                val named = !view.contentDescription.isNullOrBlank() ||
                        !(view as? TextView)?.text.isNullOrBlank()
                if (!named) unnamed++
                if (view.width < minTouchTarget || view.height < minTouchTarget) small++
            }
            if (view is ViewGroup) {
                for (i in 0 until view.childCount) visit(view.getChildAt(i))
            }
        }
        visit(activity.findViewById(android.R.id.content))
        println(
            "A11Y|MainActivity|$DEFAULT|clickable views without name=$unnamed" +
                    "|touch targets below 48dp=$small"
        )
    }

    /**
     * Launches the launcher screen up to the resumed and visible state.
     *
     * @param rtl `true` for a right-to-left layout.
     * @param dark `true` for the dark theme.
     * @return launched activity.
     */
    private fun launch(rtl: Boolean = false, dark: Boolean = false): MainActivity {
        RuntimeEnvironment.setQualifiers(
            (if (rtl) "+ldrtl" else "+ldltr") + (if (dark) "-night" else "-notnight")
        )
        return Robolectric.buildActivity(MainActivity::class.java).setup().get()
    }

    /**
     * Checks that pressing a button starts a screen, and only that screen, without extras.
     *
     * @param buttonId identifier of the pressed button.
     * @param screen activity expected to be started.
     */
    private fun assertStarts(buttonId: Int, screen: Class<out Activity>) {
        val activity = launch()

        assertTrue(activity.findViewById<View>(buttonId).performClick())

        val shadow = shadowOf(activity)
        val intent = shadow.nextStartedActivity
        assertNotNull(intent)
        assertEquals(screen.name, checkNotNull(intent.component).className)
        assertEquals(activity.packageName, checkNotNull(intent.component).packageName)
        assertNull(intent.extras)
        assertNull(shadow.nextStartedActivity)
    }

    /**
     * Buttons of the screen, in the order in which they are laid out.
     *
     * @param activity launched activity.
     * @return buttons found in the content view.
     */
    private fun buttons(activity: MainActivity): List<Button> {
        val result = mutableListOf<Button>()
        fun visit(view: View) {
            if (view is Button) result.add(view)
            if (view is ViewGroup) {
                for (i in 0 until view.childCount) visit(view.getChildAt(i))
            }
        }
        visit(activity.findViewById(android.R.id.content))
        return result
    }

    /**
     * One entry of the launcher.
     *
     * @property buttonId identifier of its button.
     * @property label text shown on its button.
     */
    private data class Screen(val buttonId: Int, val label: String)

    private companion object {
        const val DEFAULT = "default"
        const val MIN_TOUCH_TARGET_DP = 48
        val SCREENS = listOf(
            Screen(R.id.attitude_button, "3DoF Attitude"),
            Screen(R.id.local_pose_estimator_button, "Local Pose Estimator"),
            Screen(R.id.sensor_recorder_button, "Sensor Recorder"),
            Screen(R.id.calibration_experiment_button, "Calibration Experiment"),
            Screen(R.id.fused_location_button, "Fused Location")
        )
    }
}
