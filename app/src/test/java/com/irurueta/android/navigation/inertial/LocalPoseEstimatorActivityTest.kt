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

import android.location.Location
import android.os.Looper
import android.view.View
import android.view.ViewGroup
import android.widget.RadioButton
import android.widget.RadioGroup
import android.widget.TextView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.Shadows.shadowOf
import org.robolectric.android.controller.ActivityController
import org.robolectric.annotation.GraphicsMode

/**
 * Behaviour, screenshot and accessibility tests of [LocalPoseEstimatorActivity].
 *
 * Visual states: `relative` (no location: attitude and relative position only), `absolute`
 * (a location is available: latitude, longitude and height are also shown) and `stationary`
 * (the device is detected at rest; in the other two it is not). Each state is captured in LTR/RTL and light/dark as
 * `.ui-screenshots/screen/LocalPoseEstimatorActivity/<state>--<direction>--<theme>.png`.
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class LocalPoseEstimatorActivityTest {

    @Test
    fun launch_withoutLocation_showsRelativePoseOnlyAndStartsEstimator() {
        val activity = launch().get()

        assertNull(activity.location)
        val estimator = checkNotNull(activity.poseEstimator)
        assertNull(estimator.initialLocation)
        assertEquals(AttitudeSource.ROTATION_VECTOR, estimator.attitudeSource)
        assertEquals("Roll: 0.00 º", text(activity, R.id.roll))
        assertEquals("X: 0.00 m", text(activity, R.id.x_pos))
        assertEquals(View.GONE, activity.findViewById<View>(R.id.latitude).visibility)
        assertEquals(View.GONE, activity.findViewById<View>(R.id.longitude).visibility)
        assertEquals(View.GONE, activity.findViewById<View>(R.id.height).visibility)
        // no pose yet: not stationary and no position standard deviation
        assertTrue(estimator.isFilterEnabled)
        assertEquals("Stationary: no", text(activity, R.id.stationary))
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.stationary).visibility)
        assertEquals(
            View.GONE,
            activity.findViewById<View>(R.id.position_standard_deviation).visibility
        )
    }

    @Test
    fun selector_listsTheThreeSourcesWithRotationVectorSelected() {
        val activity = launch().get()

        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val options = (0 until group.childCount).map { (group.getChildAt(it) as RadioButton).text }

        assertEquals(listOf("Rotation vector", "Complementary", "Kalman"), options)
        assertEquals(R.id.attitude_source_rotation_vector, group.checkedRadioButtonId)
        assertEquals(AttitudeSource.ROTATION_VECTOR, activity.selectedAttitudeSource())
        val label = activity.findViewById<TextView>(R.id.attitude_source_label)
        assertEquals(R.id.attitude_source, label.labelFor)
    }

    @Test
    fun selector_whenSourceChanges_restartsEstimatorWithThatSource() {
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val first = checkNotNull(activity.poseEstimator)

        group.check(R.id.attitude_source_complementary)
        val second = checkNotNull(activity.poseEstimator)
        group.check(R.id.attitude_source_kalman)
        val third = checkNotNull(activity.poseEstimator)

        assertNotSame(first, second)
        assertNotSame(second, third)
        assertFalse(first.running)
        assertFalse(second.running)
        assertEquals(AttitudeSource.COMPLEMENTARY, second.attitudeSource)
        assertEquals(AttitudeSource.KALMAN, third.attitudeSource)
        assertEquals(AttitudeSource.KALMAN, activity.selectedAttitudeSource())
    }

    @Test
    fun onPoseAvailable_withoutLocation_updatesAttitudeAndRelativePosition() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, -2.5, 0.25))

        activity.onPoseAvailable(estimator, pose)
        // the notified instance is reused by the estimator: later changes must not be shown
        pose.translation = doubleArrayOf(9.0, 9.0, 9.0)
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals("X: 1.00 m", text(activity, R.id.x_pos))
        assertEquals("Y: -2.50 m", text(activity, R.id.y_pos))
        assertEquals("Z: 0.25 m", text(activity, R.id.z_pos))
        assertTrue(text(activity, R.id.roll).startsWith("Roll: "))
        assertTrue(text(activity, R.id.pitch).startsWith("Pitch: "))
        assertTrue(text(activity, R.id.yaw).startsWith("Yaw: "))
        assertEquals(View.GONE, activity.findViewById<View>(R.id.latitude).visibility)
    }

    @Test
    fun onPoseAvailable_showsStationaryFlagAndPositionStandardDeviationOfEstimator() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 2.0, 3.0))

        activity.onPoseAvailable(estimator, pose)
        shadowOf(Looper.getMainLooper()).idle()

        // no sample has been processed: the detector window is empty and the filter still has
        // its initial covariance
        assertFalse(estimator.isStationary)
        val standardDeviation = estimator.positionStandardDeviation
        assertFalse(standardDeviation.isNaN())
        assertEquals("Stationary: no", text(activity, R.id.stationary))
        assertEquals(
            activity.getString(R.string.position_standard_deviation_meters, standardDeviation),
            text(activity, R.id.position_standard_deviation)
        )
        assertEquals(
            View.VISIBLE,
            activity.findViewById<View>(R.id.position_standard_deviation).visibility
        )
    }

    @Test
    fun render_whenStationary_showsStationaryAndPositionStandardDeviation() {
        val activity = launch().get()

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                stationary = true,
                positionStandardDeviation = 0.0125
            )
        )

        assertEquals("Stationary: yes", text(activity, R.id.stationary))
        assertEquals(
            "Position standard deviation: 0.013 m",
            text(activity, R.id.position_standard_deviation)
        )
        assertEquals(
            View.VISIBLE,
            activity.findViewById<View>(R.id.position_standard_deviation).visibility
        )
    }

    @Test
    fun render_withoutPositionStandardDeviation_hidesItsField() {
        val activity = launch().get()
        activity.render(LocalPoseEstimatorActivity.PoseUiState(positionStandardDeviation = 1.5))

        activity.render(LocalPoseEstimatorActivity.PoseUiState(positionStandardDeviation = null))

        assertEquals("Stationary: no", text(activity, R.id.stationary))
        assertEquals(
            View.GONE,
            activity.findViewById<View>(R.id.position_standard_deviation).visibility
        )
    }

    @Test
    fun onPoseAvailable_fromReplacedEstimator_isIgnored() {
        val activity = launch().get()
        val stale = LocalPoseEstimator(activity)
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 2.0, 3.0))

        activity.onPoseAvailable(stale, pose)
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals("X: 0.00 m", text(activity, R.id.x_pos))
    }

    @Test
    fun onLocationAvailable_showsAbsolutePositionAndRestartsEstimatorWithLocation() {
        val activity = launch().get()
        val first = checkNotNull(activity.poseEstimator)

        activity.onLocationAvailable(location())

        val second = checkNotNull(activity.poseEstimator)
        assertNotSame(first, second)
        assertNotNull(second.initialLocation)
        assertEquals("Latitude: 41.380000 º", text(activity, R.id.latitude))
        assertEquals("Longitude: 2.170000 º", text(activity, R.id.longitude))
        assertEquals("Height: 20.00 m", text(activity, R.id.height))
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.latitude).visibility)
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.longitude).visibility)
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.height).visibility)
    }

    @Test
    fun onPoseAvailable_withLocation_showsLatitudeLongitudeAndHeightOfNedFrame() {
        val activity = launch().get()
        activity.onLocationAvailable(location())
        val estimator = checkNotNull(activity.poseEstimator)
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 2.0, 3.0))

        activity.onPoseAvailable(estimator, pose)
        shadowOf(Looper.getMainLooper()).idle()

        // no sample has been processed, so the NED frame is at the initial location
        assertEquals("X: 1.00 m", text(activity, R.id.x_pos))
        assertEquals("Latitude: 41.380000 º", text(activity, R.id.latitude))
        assertEquals("Longitude: 2.170000 º", text(activity, R.id.longitude))
        assertEquals("Height: 20.00 m", text(activity, R.id.height))
    }

    @Test
    fun onPause_stopsEstimator_andOnResumeStartsANewOne() {
        val controller = launch()
        val activity = controller.get()
        val first = checkNotNull(activity.poseEstimator)

        controller.pause()

        assertNull(activity.poseEstimator)
        assertFalse(first.running)

        controller.resume()

        assertNotSame(first, checkNotNull(activity.poseEstimator))
    }

    @Test
    fun onLocationAvailable_whilePaused_keepsLocationForNextResume() {
        val controller = launch()
        val activity = controller.get()
        controller.pause()

        activity.onLocationAvailable(location())

        assertNull(activity.poseEstimator)

        controller.resume()

        assertNotNull(checkNotNull(activity.poseEstimator).initialLocation)
    }

    @Test
    fun capture_everyStateDirectionAndTheme() {
        for (state in STATES) {
            for (rtl in listOf(false, true)) {
                for (dark in listOf(false, true)) {
                    val activity = launchState(state, rtl, dark)

                    val file = UiScreenshots.capture(
                        activity.window.decorView, "screen", "LocalPoseEstimatorActivity", state,
                        if (rtl) "rtl" else "ltr", if (dark) "dark" else "light"
                    )

                    assertTrue(file.exists() && file.length() > 0)
                    val expectedDirection =
                        if (rtl) View.LAYOUT_DIRECTION_RTL else View.LAYOUT_DIRECTION_LTR
                    assertEquals(expectedDirection, activity.window.decorView.layoutDirection)
                }
            }
        }
    }

    @Test
    fun accessibility_report() {
        // report level: findings are printed, never failing
        for (state in STATES) {
            val activity = launchState(state)
            val minTouchTarget = (MIN_TOUCH_TARGET_DP * activity.resources.displayMetrics.density)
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
            val cubeNamed = !activity.findViewById<View>(R.id.cube).contentDescription.isNullOrBlank()
            println(
                "A11Y|LocalPoseEstimatorActivity|$state|clickable views without name=$unnamed" +
                        "|touch targets below 48dp=$small|cube without description=${!cubeNamed}"
            )
        }
    }

    /**
     * Launches the screen up to the resumed and visible state, without a location and before
     * any pose is notified.
     *
     * @param rtl `true` for a right-to-left layout.
     * @param dark `true` for the dark theme.
     * @return controller of the launched activity.
     */
    private fun launch(
        rtl: Boolean = false,
        dark: Boolean = false
    ): ActivityController<LocalPoseEstimatorActivity> {
        RuntimeEnvironment.setQualifiers(
            (if (rtl) "+ldrtl" else "+ldltr") + (if (dark) "-night" else "-notnight")
        )
        return Robolectric.buildActivity(LocalPoseEstimatorActivity::class.java).setup()
    }

    /**
     * Launches the screen in one of its visual states, showing a typical pose.
     *
     * @param state visual state: [RELATIVE], [ABSOLUTE] or [STATIONARY].
     * @param rtl `true` for a right-to-left layout.
     * @param dark `true` for the dark theme.
     * @return launched activity.
     */
    private fun launchState(
        state: String,
        rtl: Boolean = false,
        dark: Boolean = false
    ): LocalPoseEstimatorActivity {
        val activity = launch(rtl, dark).get()
        if (state == ABSOLUTE) {
            activity.onLocationAvailable(location())
        }
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.12, -0.34, 0.05))
        activity.onPoseAvailable(checkNotNull(activity.poseEstimator), pose)
        shadowOf(Looper.getMainLooper()).idle()
        if (state == STATIONARY) {
            // the estimator has processed no sample, so the state at rest is rendered directly
            activity.render(
                LocalPoseEstimatorActivity.PoseUiState(
                    x = 0.12,
                    y = -0.34,
                    z = 0.05,
                    stationary = true,
                    positionStandardDeviation = 0.012
                )
            )
            // lay the new texts out before the capture
            shadowOf(Looper.getMainLooper()).idle()
        }
        return activity
    }

    private fun text(activity: LocalPoseEstimatorActivity, id: Int): String =
        activity.findViewById<TextView>(id).text.toString()

    private fun location(): Location = Location("test").apply {
        latitude = 41.38
        longitude = 2.17
        altitude = 20.0
    }

    private companion object {
        const val RELATIVE = "relative"
        const val ABSOLUTE = "absolute"
        const val STATIONARY = "stationary"
        val STATES = listOf(RELATIVE, ABSOLUTE, STATIONARY)
        const val MIN_TOUCH_TARGET_DP = 48
    }
}
