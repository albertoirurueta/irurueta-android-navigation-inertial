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
import android.app.Activity
import android.content.pm.PackageManager
import android.os.SystemClock
import android.view.View
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createEmptyComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.lifecycle.Lifecycle
import androidx.test.core.app.ActivityScenario
import androidx.test.espresso.Espresso.onView
import androidx.test.espresso.assertion.ViewAssertions.matches
import androidx.test.espresso.matcher.ViewMatchers.Visibility
import androidx.test.espresso.matcher.ViewMatchers.isCompletelyDisplayed
import androidx.test.espresso.matcher.ViewMatchers.isDisplayed
import androidx.test.espresso.matcher.ViewMatchers.withEffectiveVisibility
import androidx.test.espresso.matcher.ViewMatchers.withId
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import androidx.test.uiautomator.By
import androidx.test.uiautomator.UiDevice
import androidx.test.uiautomator.Until
import com.irurueta.android.navigation.inertial.app.R
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import java.util.regex.Pattern

/**
 * Instrumented smoke tests of the screens of the sample app.
 *
 * There is one test per screen. Each one launches the screen with an [ActivityScenario], checks
 * that a key view (Views screens, with Espresso) or node (Compose screens, with the Compose test
 * rule) is displayed, moves the screen to [Lifecycle.State.RESUMED], lets it run for
 * [SETTLE_MILLIS] with the real sensors, the real OpenGL surfaces and the real estimators, and
 * closes it. A crash of the application process during any of those steps fails the test, which
 * is what these tests are for: the Robolectric tests of the unit suite cover the behavior of each
 * screen, but not the device threading, sensors and rendering.
 *
 * The tests need a device or an emulator and are run with
 * `./gradlew :app:connectedDebugAndroidTest`. They do not grant any runtime permission.
 */
@RunWith(AndroidJUnit4::class)
class ScreensSmokeTest {

    /**
     * Compose test rule that does not launch any activity, so that each test launches its own
     * screen with an [ActivityScenario]. It is used to find the nodes of the Compose screens.
     */
    @get:Rule
    val composeRule = createEmptyComposeRule()

    /**
     * Acknowledges the system "Viewing full screen" confirmation before any screen is launched.
     *
     * The attitude and pose screens are immersive (they hide the system bars, see
     * [SystemBarInsets.hideSystemBars]). The first time an app hides the system bars, Android
     * shows that confirmation in its own window (`ImmersiveModeConfirmation`), which takes the
     * window focus until the user presses "Got it". Espresso waits for the activity window to have
     * focus, so on a fresh device or emulator (as in CI) both tests failed with
     * `RootViewWithoutFocusException`. Writing `confirmed` to the secure setting
     * `immersive_mode_confirmations` (allowed for the shell user) marks the confirmation as seen,
     * as a user would after the first launch; the app itself is unchanged.
     */
    @Before
    fun acknowledgeImmersiveModeConfirmation() {
        UiDevice.getInstance(InstrumentationRegistry.getInstrumentation())
            .executeShellCommand("settings put secure immersive_mode_confirmations confirmed")
    }

    /**
     * Closes any system window that holds the window focus before a screen is launched.
     *
     * Espresso waits up to 10 seconds for the activity window to have the window focus, and fails
     * with `RootViewWithoutFocusException` if another window keeps it. On a loaded CI emulator
     * that happened to the three tests that use Espresso in the same run: the system shows an
     * "isn't responding" dialog (for the launcher or the system UI) when the emulator is slow,
     * and that dialog takes the focus. The device is woken up and unlocked, the system dialogs are
     * asked to close and, if an "isn't responding" dialog is still there, its "Wait" button is
     * pressed, as a user would do.
     */
    @Before
    fun dismissSystemDialogs() {
        val device = UiDevice.getInstance(InstrumentationRegistry.getInstrumentation())
        device.wakeUp()
        device.executeShellCommand("wm dismiss-keyguard")
        device.executeShellCommand("am broadcast -a android.intent.action.CLOSE_SYSTEM_DIALOGS")
        val waitButton = device.wait(
            Until.findObject(By.res(ANR_WAIT_BUTTON_PATTERN)),
            SYSTEM_DIALOG_TIMEOUT_MILLIS
        )
        waitButton?.click()
        device.waitForIdle()
    }

    /**
     * The launcher screen shows the buttons that open the other four screens, and the first one
     * is completely displayed below the status bar.
     *
     * The second part reproduces issue #49 on API 35 and later, where the app (target SDK 37) is
     * drawn edge to edge: without the inset padding of [SystemBarInsets] the status bar covers the
     * top of the launcher. The theme has no action bar, and the top of the attitude button on
     * screen must be at or below the bottom of the status bar. Below API 35 the window already
     * fits the system windows and the check holds with or without the padding.
     */
    @Test
    fun mainActivity_whenLaunched_showsLauncherButtons() {
        ActivityScenario.launch(MainActivity::class.java).use { scenario ->
            onView(withId(R.id.attitude_button)).check(matches(isCompletelyDisplayed()))
            scenario.onActivity { activity ->
                assertNull(activity.supportActionBar)
                val statusBarTop = ViewCompat.getRootWindowInsets(activity.window.decorView)
                    ?.getInsets(WindowInsetsCompat.Type.statusBars())?.top ?: 0
                val location = IntArray(2)
                activity.findViewById<View>(R.id.attitude_button).getLocationOnScreen(location)
                assertTrue(
                    "The attitude button (top ${location[1]}) is covered by the status bar " +
                            "(bottom $statusBarTop)",
                    location[1] >= statusBarTop
                )
            }
            onView(withId(R.id.local_pose_estimator_button)).check(matches(isDisplayed()))
            onView(withId(R.id.sensor_recorder_button)).check(matches(isDisplayed()))
            onView(withId(R.id.calibration_experiment_button)).check(matches(isDisplayed()))

            resumeAndSettle(scenario)
        }
    }

    /**
     * The 3DoF screen shows the cube and the attitude source selector and keeps running while
     * the attitude is estimated from the real sensors.
     */
    @Test
    fun attitudeActivity_whenLaunched_showsCubeAndAttitudeSources() {
        ActivityScenario.launch(AttitudeActivity::class.java).use { scenario ->
            onView(withId(R.id.cube)).check(matches(isDisplayed()))
            onView(withId(R.id.attitude_source)).check(matches(isDisplayed()))
            onView(withId(R.id.sample_rate)).check(matches(isVisible()))

            resumeAndSettle(scenario)
        }
    }

    /**
     * The 6DoF screen works without the location permission: the test does not grant it and
     * dismisses the permission request the screen makes when it is created, and the scene and
     * the relative position fields are shown while the pose is estimated from the real sensors.
     *
     * When the permission was already granted on the device before the test (for example by
     * hand), no request is shown and the same views are checked.
     */
    @Test
    fun localPoseEstimatorActivity_withoutLocationPermission_showsSceneAndRelativePosition() {
        ActivityScenario.launch(LocalPoseEstimatorActivity::class.java).use { scenario ->
            dismissPermissionRequest(scenario)

            onView(withId(R.id.scene)).check(matches(isDisplayed()))
            onView(withId(R.id.x_pos)).check(matches(isVisible()))
            onView(withId(R.id.y_pos)).check(matches(isVisible()))
            onView(withId(R.id.z_pos)).check(matches(isVisible()))
            onView(withId(R.id.velocity)).check(matches(isVisible()))
            onView(withId(R.id.sample_rate)).check(matches(isVisible()))
            onView(withId(R.id.time_since_reset)).check(matches(isVisible()))
            onView(withId(R.id.render_mode)).check(matches(isDisplayed()))
            onView(withId(R.id.reset)).check(matches(isDisplayed()))

            resumeAndSettle(scenario)
        }
    }

    /**
     * The sensor recorder screen (Compose) shows its title and the control that starts a
     * recording.
     */
    @Test
    fun sensorRecorderActivity_whenLaunched_showsTitleAndStartButton() {
        ActivityScenario.launch(SensorRecorderActivity::class.java).use { scenario ->
            composeRule.onNodeWithText(SENSOR_RECORDER_TITLE).assertIsDisplayed()
            composeRule.onNodeWithText(SENSOR_RECORDER_START).assertIsDisplayed()

            resumeAndSettle(scenario)
        }
    }

    /**
     * The calibration experiment screen (Compose) shows its title.
     *
     * The screen requests the fine location permission when it is created (the magnetometer is
     * only calibrated with a known location). The test does not grant it and dismisses the
     * request, which covers the screen, before looking for the title.
     */
    @Test
    fun calibrationExperimentActivity_whenLaunched_showsTitle() {
        ActivityScenario.launch(CalibrationExperimentActivity::class.java).use { scenario ->
            dismissPermissionRequest(scenario)
            val title = InstrumentationRegistry.getInstrumentation().targetContext
                .getString(R.string.calibration_experiment_title)
            composeRule.onNodeWithText(title).assertIsDisplayed()

            resumeAndSettle(scenario)
        }
    }

    /**
     * Moves the screen to [Lifecycle.State.RESUMED], lets it run for [SETTLE_MILLIS] and checks
     * that it is still resumed and not finishing. The caller closes the scenario afterwards.
     *
     * @param A type of the activity under test.
     * @param scenario scenario of the launched screen.
     */
    private fun <A : Activity> resumeAndSettle(scenario: ActivityScenario<A>) {
        scenario.moveToState(Lifecycle.State.RESUMED)
        SystemClock.sleep(SETTLE_MILLIS)
        InstrumentationRegistry.getInstrumentation().waitForIdleSync()

        assertEquals(Lifecycle.State.RESUMED, scenario.state)
        scenario.onActivity { activity -> assertFalse(activity.isFinishing) }
    }

    /**
     * Denies the system permission request that covers the screen, if one is shown.
     *
     * The request belongs to another application (the permission controller), so it is driven
     * with UI Automator. When the fine location permission is already granted no request is made
     * and nothing is done. Otherwise this waits up to [PERMISSION_REQUEST_TIMEOUT_MILLIS] for the
     * deny button (the request can take several seconds to appear on a slow emulator), clicks it,
     * and waits up to the same time until the request is gone and the screen is resumed again,
     * failing with a clear message if it is not. When no request appears (the permission was
     * permanently denied) nothing is pressed.
     *
     * @param A type of the activity under test.
     * @param scenario scenario of the launched screen.
     */
    private fun <A : Activity> dismissPermissionRequest(scenario: ActivityScenario<A>) {
        val instrumentation = InstrumentationRegistry.getInstrumentation()
        if (instrumentation.targetContext.checkSelfPermission(
                Manifest.permission.ACCESS_FINE_LOCATION
            ) == PackageManager.PERMISSION_GRANTED
        ) {
            return
        }

        val device = UiDevice.getInstance(instrumentation)
        val denyButtonSelector = By.res(PERMISSION_DENY_BUTTON_PATTERN)
        val denyButton = device.wait(
            Until.findObject(denyButtonSelector),
            PERMISSION_REQUEST_TIMEOUT_MILLIS
        ) ?: return

        denyButton.click()
        val dismissed = waitUntil(PERMISSION_REQUEST_TIMEOUT_MILLIS) {
            !device.hasObject(denyButtonSelector) && scenario.state == Lifecycle.State.RESUMED
        }
        assertTrue("The screen was not resumed after denying the permission request", dismissed)
    }

    /**
     * Polls a condition every [POLL_MILLIS] until it holds or the timeout expires.
     *
     * @param timeoutMillis maximum time to wait, in milliseconds.
     * @param condition condition to wait for.
     * @return `true` when the condition held before the timeout, `false` otherwise.
     */
    private fun waitUntil(timeoutMillis: Long, condition: () -> Boolean): Boolean {
        val deadline = SystemClock.uptimeMillis() + timeoutMillis
        while (SystemClock.uptimeMillis() < deadline) {
            if (condition()) {
                return true
            }
            SystemClock.sleep(POLL_MILLIS)
        }
        return condition()
    }

    /**
     * Matches a view whose effective visibility is visible, whatever its size. Used for text
     * fields, which have no width until a value is written to them.
     *
     * @return the matcher.
     */
    private fun isVisible() = withEffectiveVisibility(Visibility.VISIBLE)

    private companion object {
        /**
         * Time each screen is left running in the resumed state, in milliseconds.
         */
        const val SETTLE_MILLIS = 1500L

        /**
         * Maximum time waited for the permission request to appear or to go away, in
         * milliseconds.
         */
        const val PERMISSION_REQUEST_TIMEOUT_MILLIS = 10000L

        /**
         * Interval between two checks of a polled condition, in milliseconds.
         */
        const val POLL_MILLIS = 100L

        /**
         * Resource name of the deny button of the system permission request. The package of the
         * permission controller differs between devices, so only the identifier is matched.
         *
         * Two screens request the fine location permission (the 6DoF screen and the calibration
         * experiment screen), so two tests deny it in the same run, in any order. The second
         * request of an application shows a different button, "Don't allow and don't ask again"
         * (`permission_deny_and_dont_ask_again_button`), which is matched too; after it the
         * system shows no more requests.
         */
        val PERMISSION_DENY_BUTTON_PATTERN: Pattern =
            Pattern.compile(".*:id/permission_deny(_and_dont_ask_again)?_button")

        /**
         * Resource name of the "Wait" button of the system dialog shown when an application is
         * not responding.
         */
        val ANR_WAIT_BUTTON_PATTERN: Pattern = Pattern.compile("android:id/aerr_wait")

        /**
         * Time given to a system dialog to show up before a screen is launched, in milliseconds.
         * It is spent by every test when there is no dialog, so it is short.
         */
        const val SYSTEM_DIALOG_TIMEOUT_MILLIS = 500L

        /**
         * Title of the sensor recorder screen, which is not a string resource.
         */
        const val SENSOR_RECORDER_TITLE = "Sensor recorder"

        /**
         * Label of the button that starts a recording, which is not a string resource.
         */
        const val SENSOR_RECORDER_START = "Start"
    }
}
