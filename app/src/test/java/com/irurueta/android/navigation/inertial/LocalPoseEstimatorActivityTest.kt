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

import android.graphics.Color
import android.location.Location
import android.os.Looper
import android.view.View
import android.view.ViewGroup
import android.widget.Button
import android.widget.RadioButton
import android.widget.RadioGroup
import android.widget.TextView
import androidx.appcompat.widget.SwitchCompat
import androidx.core.graphics.Insets
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import com.irurueta.android.gl.cube.CubeTextureView
import com.irurueta.android.glutils.CameraToOpenGlHelper
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.InhomogeneousPoint3D
import com.irurueta.geometry.Quaternion
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.Shadows.shadowOf
import org.robolectric.android.controller.ActivityController
import org.robolectric.annotation.GraphicsMode
import kotlin.math.hypot

/**
 * Behaviour, screenshot and accessibility tests of [LocalPoseEstimatorActivity].
 *
 * Visual states: `relative` (no location: attitude and relative position only), `absolute`
 * (a location is available: latitude, longitude and height are also shown), `stationary`
 * (the device is detected at rest; in the others it is not), `cube-mode` (the single-cube
 * renderer is selected instead of the scene), `calibration-available` (a calibration result
 * is stored, so the calibration switch is visible), `measure-started` (a distance segment is
 * open: running figures, Mark end enabled), `measure-resolved` and `measure-not-resolved` (both
 * points marked, the distance is or is not distinguishable from zero). Each state is captured in LTR/RTL and
 * light/dark as
 * `.ui-screenshots/screen/LocalPoseEstimatorActivity/<state>--<direction>--<theme>.png`. The two
 * OpenGL views have no surface under Robolectric and would paint the scene region white, so they
 * are hidden while capturing: the captures show the text and the controls over the dark window
 * background of the screen, which is also the clear colour of both renderers.
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class LocalPoseEstimatorActivityTest {

    @After
    fun tearDown() {
        // the stored calibration must not leak into the next test
        calibrationStore().clear()
        SampleOptions.setUseMagnetometer(RuntimeEnvironment.getApplication(), true)
    }

    @Test
    fun useMagnetometerSwitch_isOnByDefaultAndReachesTheEstimator() {
        val activity = launch().get()

        val switch = activity.findViewById<SwitchCompat>(R.id.use_magnetometer)
        assertTrue(switch.isChecked)
        assertEquals("Use magnetometer", switch.text.toString())
        assertEquals(View.VISIBLE, switch.visibility)
        assertTrue(checkNotNull(activity.poseEstimator).useMagnetometer)
        assertEquals(
            "Magnetometer: on (heading from magnetic field)",
            text(activity, R.id.magnetometer_status)
        )
    }

    @Test
    fun useMagnetometerSwitch_whenTurnedOff_persistsRestartsEstimatorAndShowsStatus() {
        val activity = launch().get()
        val first = checkNotNull(activity.poseEstimator)

        activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked = false

        val second = checkNotNull(activity.poseEstimator)
        assertNotSame(first, second)
        assertFalse(first.running)
        assertFalse(second.useMagnetometer)
        assertFalse(SampleOptions.useMagnetometer(activity))
        assertEquals(
            "Magnetometer: off (heading relative to start, drifts)",
            text(activity, R.id.magnetometer_status)
        )

        activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked = true

        assertTrue(checkNotNull(activity.poseEstimator).useMagnetometer)
        assertTrue(SampleOptions.useMagnetometer(activity))
    }

    @Test
    fun useMagnetometerSwitch_restoresPersistedValueOnLaunch() {
        SampleOptions.setUseMagnetometer(RuntimeEnvironment.getApplication(), false)

        val activity = launch().get()

        assertFalse(activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked)
        assertFalse(checkNotNull(activity.poseEstimator).useMagnetometer)
        assertEquals(
            "Magnetometer: off (heading relative to start, drifts)",
            text(activity, R.id.magnetometer_status)
        )
    }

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

        activity.onPoseAvailable(estimator, START_NANOS, pose)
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

        activity.onPoseAvailable(estimator, START_NANOS, pose)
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
    fun render_withUncertainty_showsMarginsEllipseAttitudeMarginsAndHeadingAccuracy() {
        val activity = launch().get()

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                positionMargins = listOf(0.0123, 0.0456, 0.0789),
                horizontalSemiAxes = listOf(0.05, 0.02),
                attitudeMarginsDegrees = listOf(0.51, 0.52, 1.5),
                headingAccuracyDegrees = 5.73
            )
        )

        assertEquals(
            "Position margin (95%): N ±0.012, E ±0.046, D ±0.079 m",
            text(activity, R.id.position_margins)
        )
        assertEquals(
            "Horizontal ellipse (95%): 0.050 × 0.020 m", text(activity, R.id.position_ellipse)
        )
        assertEquals(
            "Attitude margin (95%): roll ±0.51, pitch ±0.52, yaw ±1.50 º",
            text(activity, R.id.attitude_margins)
        )
        assertEquals("Heading accuracy: 5.73 º", text(activity, R.id.heading_accuracy))
        for (id in UNCERTAINTY_VIEWS) {
            assertEquals(View.VISIBLE, activity.findViewById<View>(id).visibility)
        }
    }

    @Test
    fun render_withoutUncertainty_hidesItsFields() {
        val activity = launch().get()
        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                positionMargins = listOf(0.01, 0.01, 0.01),
                horizontalSemiAxes = listOf(0.05, 0.02),
                attitudeMarginsDegrees = listOf(0.5, 0.5, 0.5),
                headingAccuracyDegrees = 5.0
            )
        )

        activity.render(LocalPoseEstimatorActivity.PoseUiState())

        for (id in UNCERTAINTY_VIEWS) {
            assertEquals(View.GONE, activity.findViewById<View>(id).visibility)
        }
    }

    @Test
    fun onPoseAvailable_fromReplacedEstimator_isIgnored() {
        val activity = launch().get()
        val stale = LocalPoseEstimator(activity)
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 2.0, 3.0))

        activity.onPoseAvailable(stale, START_NANOS, pose)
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

        activity.onPoseAvailable(estimator, START_NANOS, pose)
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
    fun launch_bothRenderersAreDark_andTheOverlayTextIsLight_inTheLightTheme() {
        val activity = launch().get()

        // the cube renderer clears to the scene background instead of the (light) window
        assertEquals(
            PoseSceneRenderer.CLEAR_COLOR_ARGB,
            activity.findViewById<CubeTextureView>(R.id.cube).clearColor
        )
        // the window is dark too, before the first frame of either renderer
        assertEquals(
            PoseSceneRenderer.CLEAR_COLOR_ARGB,
            (activity.window.decorView.background as android.graphics.drawable.ColorDrawable).color
        )
        // light text over the dark renderers, whatever the app theme
        val textColor = activity.findViewById<TextView>(R.id.roll).currentTextColor
        assertTrue(Color.luminance(textColor) > 0.5f)
        assertTrue(Color.luminance(PoseSceneRenderer.CLEAR_COLOR_ARGB) < 0.1f)
    }

    @Test
    fun launch_showsSceneByDefaultAndHidesCubeView() {
        val activity = launch().get()

        val group = activity.findViewById<RadioGroup>(R.id.render_mode)
        val options = (0 until group.childCount).map { (group.getChildAt(it) as RadioButton).text }
        assertEquals(listOf("Scene", "Cube"), options)
        assertEquals(R.id.render_mode_scene, group.checkedRadioButtonId)
        assertEquals(LocalPoseEstimatorActivity.RenderMode.SCENE, activity.selectedRenderMode())
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.scene).visibility)
        assertEquals(View.GONE, activity.findViewById<View>(R.id.cube).visibility)
        val label = activity.findViewById<TextView>(R.id.render_mode_label)
        assertEquals(R.id.render_mode, label.labelFor)
        // nothing to draw until the first pose
        assertNull(activity.firstPose)
        assertNull(activity.sceneState)
        assertNull(activity.cubeCamera)
        // diagnostics before the first pose
        assertEquals("Velocity: 0.00, 0.00, 0.00 m/s (speed 0.00 m/s)", text(activity, R.id.velocity))
        assertEquals("Sample rate: measuring", text(activity, R.id.sample_rate))
        assertEquals("Time since reset: 0.0 s", text(activity, R.id.time_since_reset))
    }

    @Test
    fun renderMode_whenSwitched_swapsVisibleViewAndKeepsEstimator() {
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.render_mode)
        val estimator = checkNotNull(activity.poseEstimator)
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.1, 0.2, 0.3))
        activity.onPoseAvailable(estimator, START_NANOS, pose)
        shadowOf(Looper.getMainLooper()).idle()
        val firstPose = checkNotNull(activity.firstPose)

        group.check(R.id.render_mode_cube)

        assertEquals(LocalPoseEstimatorActivity.RenderMode.CUBE, activity.selectedRenderMode())
        assertEquals(View.GONE, activity.findViewById<View>(R.id.scene).visibility)
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.cube).visibility)
        assertSame(estimator, activity.poseEstimator)
        assertSame(firstPose, activity.firstPose)
        assertNull(activity.sceneState)

        group.check(R.id.render_mode_scene)

        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.scene).visibility)
        assertEquals(View.GONE, activity.findViewById<View>(R.id.cube).visibility)
        assertSame(estimator, activity.poseEstimator)
        assertSame(firstPose, activity.firstPose)
        // the last pose is drawn again by the newly selected renderer, without a new pose
        val state = checkNotNull(activity.sceneState)
        assertArrayEquals(viewMatrix(activity, pose), sceneViewMatrix(state), FLOAT_TOLERANCE)
        assertNull(activity.cubeCamera)
    }

    @Test
    fun onPoseAvailable_firstPoseFixesAnchors_andLaterPoseDoesNotMoveThem() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        val first = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.1, 0.2, 0.3))

        activity.onPoseAvailable(estimator, START_NANOS, first)
        shadowOf(Looper.getMainLooper()).idle()

        val firstPose = checkNotNull(activity.firstPose)
        assertArrayEquals(first.translation, firstPose.translation, 0.0)
        val firstState = checkNotNull(activity.sceneState)
        assertEquals(LocalPoseEstimatorActivity.CUBE_COUNT, firstState.cubeCount)
        // identity attitude: the back of the device looks along -z of the start frame
        val d = SceneGeometry.CUBE_DISTANCE.toFloat()
        assertEquals(0.1f, firstState.cubeCenters[0], FLOAT_TOLERANCE)
        assertEquals(0.2f, firstState.cubeCenters[1], FLOAT_TOLERANCE)
        assertEquals(0.3f - d, firstState.cubeCenters[2], FLOAT_TOLERANCE)
        assertEquals((0.3 - SceneGeometry.FLOOR_DROP).toFloat(), firstState.floorZ, FLOAT_TOLERANCE)
        // seen from the first pose, the main cube is at the centre of the view, d meters ahead
        assertArrayEquals(
            floatArrayOf(0.0f, 0.0f, -d),
            transform(sceneViewMatrix(firstState), firstState.cubeCenters, 0),
            EYE_TOLERANCE
        )

        val later = EuclideanTransformation3D(
            Quaternion(0.2, -0.3, 0.9),
            doubleArrayOf(1.5, -0.7, 0.4)
        )
        activity.onPoseAvailable(estimator, START_NANOS + PERIOD_500_HZ_NANOS, later)
        shadowOf(Looper.getMainLooper()).idle()

        assertSame(firstPose, activity.firstPose)
        val laterState = checkNotNull(activity.sceneState)
        assertNotSame(firstState, laterState)
        assertArrayEquals(firstState.cubeCenters, laterState.cubeCenters, 0.0f)
        assertEquals(firstState.floorZ, laterState.floorZ, 0.0f)
        // the snapshot handed to the renderer earlier has not been modified
        assertArrayEquals(viewMatrix(activity, first), sceneViewMatrix(firstState), FLOAT_TOLERANCE)
    }

    @Test
    fun onPoseAvailable_replayedRotationThenTranslation_keepsMainCubeFixedWithExpectedViewMatrices() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        val poses = replayedPoses()
        val expectedCube = DoubleArray(PoseViewTransform.POINT_SIZE)
        PoseViewTransform.pointInFront(poses[0], SceneGeometry.CUBE_DISTANCE, expectedCube)

        var previous: PoseSceneState? = null
        for ((index, pose) in poses.withIndex()) {
            activity.onPoseAvailable(estimator, START_NANOS + index * PERIOD_500_HZ_NANOS, pose)
            shadowOf(Looper.getMainLooper()).idle()

            val state = checkNotNull(activity.sceneState)
            // one new snapshot per update, never the previous one modified in place
            assertNotSame(previous, state)
            assertArrayEquals(viewMatrix(activity, pose), sceneViewMatrix(state), FLOAT_TOLERANCE)
            // the main cube stays at the same world position
            for (i in 0 until PoseViewTransform.POINT_SIZE) {
                assertEquals(expectedCube[i].toFloat(), state.cubeCenters[i], FLOAT_TOLERANCE)
            }
            // and it is drawn where the inverse of the pose puts that world point
            val relative = EuclideanTransformation3D()
            PoseViewTransform.relativePose(pose, poses[0], relative)
            val eye = relative.transformAndReturnNew(
                InhomogeneousPoint3D(0.0, 0.0, -SceneGeometry.CUBE_DISTANCE)
            )
            if (activity.displayRotationRadians == 0.0) {
                assertArrayEquals(
                    floatArrayOf(eye.inhomX.toFloat(), eye.inhomY.toFloat(), eye.inhomZ.toFloat()),
                    transform(sceneViewMatrix(state), state.cubeCenters, 0),
                    EYE_TOLERANCE
                )
            }
            previous = state
        }
    }

    @Test
    fun onPoseAvailable_inCubeMode_buildsCameraEquivalentToViewMatrixAndPlacesCubeAtMainAnchor() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        activity.findViewById<RadioGroup>(R.id.render_mode).check(R.id.render_mode_cube)
        layoutNow(activity)
        val cubeView = activity.findViewById<CubeTextureView>(R.id.cube)
        assertTrue(cubeView.width > 0 && cubeView.height > 0)
        val poses = replayedPoses()
        val anchor = DoubleArray(PoseViewTransform.POINT_SIZE)
        PoseViewTransform.pointInFront(poses[0], SceneGeometry.CUBE_DISTANCE, anchor)

        var previous: Any? = null
        for ((index, pose) in poses.withIndex()) {
            activity.onPoseAvailable(estimator, START_NANOS + index * PERIOD_500_HZ_NANOS, pose)
            shadowOf(Looper.getMainLooper()).idle()

            val camera = checkNotNull(activity.cubeCamera)
            // one new camera per update
            assertNotSame(previous, camera)
            assertArrayEquals(
                viewMatrix(activity, pose),
                CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera),
                FLOAT_TOLERANCE
            )
            // the cube renderer translates by minus the cube position: it stays at the anchor
            assertEquals(SceneGeometry.CUBE_SIZE / 2f, cubeView.cubeSize, 0.0f)
            assertEquals(-anchor[0], cubeView.cubePosition.inhomX, DOUBLE_TOLERANCE)
            assertEquals(-anchor[1], cubeView.cubePosition.inhomY, DOUBLE_TOLERANCE)
            assertEquals(-anchor[2], cubeView.cubePosition.inhomZ, DOUBLE_TOLERANCE)
            // the scene renderer receives nothing while the cube is selected
            assertNull(activity.sceneState)
            previous = camera
        }
    }

    @Test
    fun computeCubeCenters_placesSideCubesOneMeterToEachSideAtTheSameHeight() {
        // device upright, back pointing to +y of the start frame: rotation of 90º about x
        val pose = EuclideanTransformation3D(
            Quaternion(Math.PI / 2.0, 0.0, 0.0),
            doubleArrayOf(1.0, 2.0, 3.0)
        )
        val main = DoubleArray(PoseViewTransform.POINT_SIZE)
        PoseViewTransform.pointInFront(pose, SceneGeometry.CUBE_DISTANCE, main)

        val centers = LocalPoseEstimatorActivity.computeCubeCenters(pose, 0.0)

        assertEquals(LocalPoseEstimatorActivity.CUBE_COUNT * PoseViewTransform.POINT_SIZE, centers.size)
        val offset = LocalPoseEstimatorActivity.SIDE_CUBE_OFFSET.toFloat()
        for (i in 0 until PoseViewTransform.POINT_SIZE) {
            assertEquals(main[i].toFloat(), centers[i], FLOAT_TOLERANCE)
        }
        // same height for the three cubes
        assertEquals(centers[2], centers[5], 0.0f)
        assertEquals(centers[2], centers[8], 0.0f)
        // left and right are symmetric about the main cube, each at the offset distance
        val leftX = centers[3] - centers[0]
        val leftY = centers[4] - centers[1]
        val rightX = centers[6] - centers[0]
        val rightY = centers[7] - centers[1]
        assertEquals(offset, hypot(leftX, leftY), FLOAT_TOLERANCE)
        assertEquals(offset, hypot(rightX, rightY), FLOAT_TOLERANCE)
        assertEquals(-leftX, rightX, FLOAT_TOLERANCE)
        assertEquals(-leftY, rightY, FLOAT_TOLERANCE)
        // perpendicular to the viewing direction
        val forwardX = (main[0] - 1.0).toFloat()
        val forwardY = (main[1] - 2.0).toFloat()
        assertEquals(0.0f, rightX * forwardX + rightY * forwardY, FLOAT_TOLERANCE)
        // and on screen the right cube is to the right (+x of the eye frame) of the main one
        val view = FloatArray(PoseViewTransform.MATRIX_SIZE)
        PoseViewTransform.viewMatrix(pose, 0.0, view)
        assertTrue(transform(view, centers, 2)[0] > 0.0f)
        assertTrue(transform(view, centers, 1)[0] < 0.0f)
    }

    @Test
    fun computeCubeCenters_whenLookingStraightDown_usesTheRightAxisOfTheScreen() {
        // identity attitude: the device lies flat and its back looks down, along -z
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.0, 0.0, 0.0))

        val centers = LocalPoseEstimatorActivity.computeCubeCenters(pose, 0.0)

        val d = SceneGeometry.CUBE_DISTANCE.toFloat()
        val offset = LocalPoseEstimatorActivity.SIDE_CUBE_OFFSET.toFloat()
        assertArrayEquals(
            floatArrayOf(0.0f, 0.0f, -d, -offset, 0.0f, -d, offset, 0.0f, -d),
            centers,
            FLOAT_TOLERANCE
        )
    }

    @Test
    fun reset_createsNewEstimatorAndClearsAnchorsAndTimeSinceReset() {
        val activity = launch().get()
        val first = checkNotNull(activity.poseEstimator)
        activity.onPoseAvailable(
            first, START_NANOS,
            EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.0, 0.0, 0.0))
        )
        shadowOf(Looper.getMainLooper()).idle()
        activity.onPoseAvailable(
            first, START_NANOS + 5 * RateLimiter.TEXT_INTERVAL_NANOS,
            EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 2.0, 3.0))
        )
        shadowOf(Looper.getMainLooper()).idle()
        assertEquals("Time since reset: 0.5 s", text(activity, R.id.time_since_reset))
        assertEquals("X: 1.00 m", text(activity, R.id.x_pos))
        assertNotNull(activity.firstPose)
        assertNotNull(activity.sceneState)
        val reset = activity.findViewById<View>(R.id.reset)
        assertEquals("Reset pose", (reset as TextView).text.toString())

        assertTrue(reset.performClick())

        val second = checkNotNull(activity.poseEstimator)
        assertNotSame(first, second)
        assertFalse(first.running)
        assertNull(activity.firstPose)
        assertNull(activity.sceneState)
        assertEquals("Time since reset: 0.0 s", text(activity, R.id.time_since_reset))
        assertEquals("X: 0.00 m", text(activity, R.id.x_pos))
        assertEquals("Sample rate: measuring", text(activity, R.id.sample_rate))

        // a pose of the replaced estimator is ignored
        activity.onPoseAvailable(
            first, START_NANOS + SECOND_NANOS,
            EuclideanTransformation3D(Quaternion(), doubleArrayOf(9.0, 9.0, 9.0))
        )
        shadowOf(Looper.getMainLooper()).idle()
        assertNull(activity.firstPose)

        // the new estimator starts afresh: new anchors and the time counts from its first pose
        val restart = EuclideanTransformation3D(Quaternion(), doubleArrayOf(4.0, 5.0, 6.0))
        activity.onPoseAvailable(second, START_NANOS + 2 * SECOND_NANOS, restart)
        shadowOf(Looper.getMainLooper()).idle()

        assertArrayEquals(restart.translation, checkNotNull(activity.firstPose).translation, 0.0)
        assertEquals(4.0f, checkNotNull(activity.sceneState).cubeCenters[0], FLOAT_TOLERANCE)
        assertEquals("Time since reset: 0.0 s", text(activity, R.id.time_since_reset))
        assertEquals("X: 4.00 m", text(activity, R.id.x_pos))
    }

    @Test
    fun onPoseAvailable_burstAt500Hz_refreshesTextEvery100msAndSceneOnEveryUpdate() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        // 1.1 s at 500 Hz; x grows 1 m per sample, so every sample would change the x text
        val samples = 551
        val samplesPerText = (RateLimiter.TEXT_INTERVAL_NANOS / PERIOD_500_HZ_NANOS).toInt()

        var textChanges = 0
        var lastText = text(activity, R.id.x_pos)
        var previous: PoseSceneState? = null
        for (i in 0 until samples) {
            val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0 + i, 0.0, 0.0))
            activity.onPoseAvailable(estimator, START_NANOS + i * PERIOD_500_HZ_NANOS, pose)
            shadowOf(Looper.getMainLooper()).idle()

            // every coalesced update reaches the scene
            val state = checkNotNull(activity.sceneState)
            assertNotSame(previous, state)
            assertArrayEquals(viewMatrix(activity, pose), sceneViewMatrix(state), FLOAT_TOLERANCE)
            previous = state

            // the text only changes on the samples the limiter grants: one every 100 ms
            val current = text(activity, R.id.x_pos)
            if (current != lastText) {
                textChanges++
                lastText = current
                assertEquals(0, i % samplesPerText)
            }
            val granted = i - i % samplesPerText
            assertEquals(
                activity.getString(R.string.x_pos_meters, 1.0 + granted),
                current
            )
        }

        assertEquals(50, samplesPerText)
        assertEquals((samples - 1) / samplesPerText + 1, textChanges)
        // the last refresh was at 1.1 s, after the first complete window of the meter
        assertEquals("Time since reset: 1.1 s", text(activity, R.id.time_since_reset))
        assertEquals("Sample rate: 500.0 Hz", text(activity, R.id.sample_rate))
    }

    @Test
    fun onPoseAvailable_whenUpdatesAreCoalesced_keepsGrantedTextAndDrawsLatestPose() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        val first = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 0.0, 0.0))
        val second = EuclideanTransformation3D(Quaternion(), doubleArrayOf(2.0, 0.0, 0.0))

        // both arrive before the main thread runs: only one update is executed
        activity.onPoseAvailable(estimator, START_NANOS, first)
        activity.onPoseAvailable(estimator, START_NANOS + PERIOD_500_HZ_NANOS, second)
        shadowOf(Looper.getMainLooper()).idle()

        // the text granted for the first pose is not lost, and the scene shows the latest pose
        assertEquals("X: 1.00 m", text(activity, R.id.x_pos))
        assertArrayEquals(
            viewMatrix(activity, second),
            sceneViewMatrix(checkNotNull(activity.sceneState)),
            FLOAT_TOLERANCE
        )
        assertArrayEquals(first.translation, checkNotNull(activity.firstPose).translation, 0.0)
    }

    @Test
    fun render_showsVelocitySpeedSampleRateAndTimeSinceReset() {
        val activity = launch().get()

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                sampleRateHz = 199.96,
                velocityX = 0.3,
                velocityY = -0.4,
                velocityZ = 1.2,
                speed = 1.3,
                secondsSinceReset = 12.34
            )
        )

        assertEquals(
            "Velocity: 0.30, -0.40, 1.20 m/s (speed 1.30 m/s)",
            text(activity, R.id.velocity)
        )
        assertEquals("Sample rate: 200.0 Hz", text(activity, R.id.sample_rate))
        assertEquals("Time since reset: 12.3 s", text(activity, R.id.time_since_reset))

        activity.render(LocalPoseEstimatorActivity.PoseUiState(sampleRateHz = null))

        assertEquals("Sample rate: measuring", text(activity, R.id.sample_rate))
    }

    @Test
    fun calibrationSwitch_withoutStoredResult_isHiddenAndEstimatorIsNotCalibrated() {
        val activity = launch().get()

        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        assertEquals(View.GONE, switch.visibility)
        assertFalse(switch.isChecked)
        assertNull(activity.storedCalibration)
        assertNull(checkNotNull(activity.poseEstimator).calibration)
    }

    @Test
    fun calibrationSwitch_withStoredResult_isVisibleAndSetsCalibrationOnNewEstimator() {
        calibrationStore().save(calibrationResult())
        val activity = launch().get()
        val first = checkNotNull(activity.poseEstimator)

        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        assertEquals(View.VISIBLE, switch.visibility)
        assertEquals("Use stored calibration", switch.text.toString())
        assertFalse(switch.isChecked)
        val stored = checkNotNull(activity.storedCalibration)
        // off by default: the estimator runs with the measurements as reported by Android
        assertNull(first.calibration)

        switch.isChecked = true

        val second = checkNotNull(activity.poseEstimator)
        assertNotSame(first, second)
        assertFalse(first.running)
        assertSame(stored, second.calibration)
        assertEquals(0.01, checkNotNull(stored.accelerometer).biasX, 0.0)

        switch.isChecked = false

        val third = checkNotNull(activity.poseEstimator)
        assertNotSame(second, third)
        assertNull(third.calibration)
    }

    @Test
    fun calibrationSwitch_whenResultIsRemovedWhilePaused_isHiddenAndUncheckedOnResume() {
        calibrationStore().save(calibrationResult())
        val controller = launch()
        val activity = controller.get()
        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        switch.isChecked = true
        assertNotNull(checkNotNull(activity.poseEstimator).calibration)

        controller.pause()
        calibrationStore().clear()
        controller.resume()

        assertEquals(View.GONE, switch.visibility)
        assertFalse(switch.isChecked)
        assertNull(activity.storedCalibration)
        assertNull(checkNotNull(activity.poseEstimator).calibration)
    }

    @Test
    fun calibrationSwitch_withUnreadableStoredResult_isHidden() {
        val file = calibrationStore().file
        checkNotNull(file.parentFile).mkdirs()
        file.writeText("not a calibration result")

        val activity = launch().get()

        assertEquals(View.GONE, activity.findViewById<View>(R.id.use_calibration).visibility)
        assertNull(activity.storedCalibration)
        assertNotNull(activity.poseEstimator)
    }

    @Test
    fun onResume_readsDisplayRotationOfTheScreen() {
        val activity = launch().get()

        assertEquals(
            DisplayRotation.radians(activity),
            activity.displayRotationRadians,
            0.0
        )
    }

    @Test
    fun content_paddingFollowsDispatchedSystemBarInsets() {
        val activity = launch().get()
        val content = activity.findViewById<View>(android.R.id.content)

        ViewCompat.dispatchApplyWindowInsets(
            content,
            WindowInsetsCompat.Builder()
                .setInsets(WindowInsetsCompat.Type.systemBars(), Insets.of(30, 120, 30, 60))
                .build()
        )

        assertEquals(
            listOf(30, 120, 30, 60),
            listOf(
                content.paddingLeft, content.paddingTop, content.paddingRight,
                content.paddingBottom
            )
        )
    }

    @Test
    fun measure_beforeAnyMark_showsDashesHintAndOnlyStartEnabled() {
        val activity = launch().get()

        assertTrue(activity.findViewById<Button>(R.id.measure_start).isEnabled)
        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertFalse(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        assertEquals(
            "Stand still at the first point and press Start.", text(activity, R.id.measure_hint)
        )
        assertEquals("Straight distance: —", text(activity, R.id.distance_straight))
        assertEquals("Horizontal distance: —", text(activity, R.id.distance_horizontal))
        assertEquals("Path length: —", text(activity, R.id.path_length))
        assertEquals("Horizontal path length: —", text(activity, R.id.path_length_horizontal))
        assertEquals("Distinguishable from zero: —", text(activity, R.id.distance_resolved))
        assertEquals("Duration: —", text(activity, R.id.distance_duration))
        assertEquals(
            "Measure distance (± margin at 95% confidence)", text(activity, R.id.measure_title)
        )
    }

    @Test
    fun measure_estimatorIsCreatedWithDistanceSettings() {
        val activity = launch().get()

        assertNotNull(checkNotNull(activity.poseEstimator).distanceSettings)
    }

    @Test
    fun measureStart_beforeTheFirstSample_staysIdle() {
        val activity = launch().get()

        activity.findViewById<Button>(R.id.measure_start).performClick()

        assertFalse(checkNotNull(activity.poseEstimator).getDistance(DistanceEstimate()))
        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertFalse(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        activity.findViewById<Button>(R.id.measure_end).performClick()
        activity.findViewById<Button>(R.id.measure_clear).performClick()
        assertEquals("Duration: —", text(activity, R.id.distance_duration))
    }

    @Test
    fun measureButtons_marksReachTheEstimatorAndEnableButtonsPerPhase() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        feed(estimator, 0, 10)

        activity.findViewById<Button>(R.id.measure_start).performClick()

        val result = DistanceEstimate()
        assertTrue(estimator.getDistance(result))
        assertFalse(result.isEndMarked)
        assertTrue(activity.findViewById<Button>(R.id.measure_start).isEnabled)
        assertTrue(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertTrue(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        assertEquals(
            "Move to the second point, stand still there and press Mark end.",
            text(activity, R.id.measure_hint)
        )

        feed(estimator, 10, 20)
        activity.findViewById<Button>(R.id.measure_end).performClick()

        assertTrue(estimator.getDistance(result))
        assertTrue(result.isEndMarked)
        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertTrue(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        assertEquals(
            "Done. Press Start to measure again or Clear to discard it.",
            text(activity, R.id.measure_hint)
        )
        assertTrue(text(activity, R.id.distance_straight).startsWith("Straight distance: 0.000"))
        assertTrue(text(activity, R.id.distance_duration).startsWith("Duration: "))

        activity.findViewById<Button>(R.id.measure_clear).performClick()

        assertFalse(estimator.getDistance(result))
        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertFalse(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        assertEquals("Straight distance: —", text(activity, R.id.distance_straight))
    }

    @Test
    fun measureButtons_afterRestart_arePerPhaseOfTheNewEstimator() {
        val activity = launch().get()
        feed(checkNotNull(activity.poseEstimator), 0, 10)
        activity.findViewById<Button>(R.id.measure_start).performClick()
        assertTrue(activity.findViewById<Button>(R.id.measure_end).isEnabled)

        activity.findViewById<Button>(R.id.reset).performClick()
        activity.render(LocalPoseEstimatorActivity.PoseUiState())

        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertFalse(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
    }

    @Test
    fun render_withStartOnly_showsRunningFiguresAndEnablesEndAndClear() {
        val activity = launch().get()

        activity.render(LocalPoseEstimatorActivity.PoseUiState(distance = readout(endMarked = false)))

        assertTrue(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertTrue(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        assertEquals(
            "Move to the second point, stand still there and press Mark end.",
            text(activity, R.id.measure_hint)
        )
        assertEquals("Straight distance: 1.234 ± 0.050 m", text(activity, R.id.distance_straight))
        assertEquals(
            "Horizontal distance: 1.200 ± 0.040 m", text(activity, R.id.distance_horizontal)
        )
        assertEquals("Path length: 1.500 ± 0.060 m", text(activity, R.id.path_length))
        assertEquals(
            "Horizontal path length: 1.400 ± 0.055 m", text(activity, R.id.path_length_horizontal)
        )
        assertEquals("Duration: 3.2 s", text(activity, R.id.distance_duration))
    }

    @Test
    fun render_withBothMarksResolved_showsResolvedAndDisablesEnd() {
        val activity = launch().get()

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                distance = readout(endMarked = true, resolved = true)
            )
        )

        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertTrue(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
        assertEquals("Distinguishable from zero: yes", text(activity, R.id.distance_resolved))
        assertEquals(
            "Done. Press Start to measure again or Clear to discard it.",
            text(activity, R.id.measure_hint)
        )
    }

    @Test
    fun render_withBothMarksNotResolved_showsNotResolved() {
        val activity = launch().get()

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                distance = readout(endMarked = true, resolved = false)
            )
        )

        assertEquals("Distinguishable from zero: no", text(activity, R.id.distance_resolved))
    }

    @Test
    fun render_withoutCovariance_showsValuesWithoutMargin() {
        val activity = launch().get()
        val value = LocalPoseEstimatorActivity.DistanceValue(0.5, null)

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                distance = readout(endMarked = true).copy(distance3d = value)
            )
        )

        assertEquals("Straight distance: 0.500 m", text(activity, R.id.distance_straight))
    }

    @Test
    fun render_withInvalidEstimate_showsDashesAndInvalidHint() {
        val activity = launch().get()

        activity.render(
            LocalPoseEstimatorActivity.PoseUiState(
                distance = readout(endMarked = true).copy(valid = false)
            )
        )

        assertEquals(
            "The estimate is not valid (filter fault). Press Clear and measure again.",
            text(activity, R.id.measure_hint)
        )
        assertEquals("Straight distance: —", text(activity, R.id.distance_straight))
        assertEquals("Distinguishable from zero: —", text(activity, R.id.distance_resolved))
        assertEquals("Duration: —", text(activity, R.id.distance_duration))
        assertTrue(activity.findViewById<Button>(R.id.measure_clear).isEnabled)
    }

    @Test
    fun render_afterTheDistanceIsCleared_returnsToIdle() {
        val activity = launch().get()
        activity.render(LocalPoseEstimatorActivity.PoseUiState(distance = readout(false)))

        activity.render(LocalPoseEstimatorActivity.PoseUiState())

        assertFalse(activity.findViewById<Button>(R.id.measure_end).isEnabled)
        assertEquals("Path length: —", text(activity, R.id.path_length))
    }

    @Test
    fun onPoseAvailable_withASegmentStarted_showsItsFiguresInTheNextTextUpdate() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.poseEstimator)
        feed(estimator, 0, 10)
        estimator.markDistanceStart()
        feed(estimator, 10, 30)
        shadowOf(Looper.getMainLooper()).idle()

        assertTrue(text(activity, R.id.distance_straight).startsWith("Straight distance: "))
        assertFalse(text(activity, R.id.distance_straight).endsWith("—"))
        assertTrue(activity.findViewById<Button>(R.id.measure_end).isEnabled)
    }

    @Test
    fun readouts_portraitAndLandscape_endAboveTheControlsAndScrollToTheMeasureRegion() {
        for (size in listOf("+w320dp-h470dp-port", "+w640dp-h360dp-land")) {
            RuntimeEnvironment.setQualifiers(size)
            for (state in STATES) {
                val activity = launchState(state)
                val readouts = activity.findViewById<View>(R.id.readouts)

                val controls = listOf(
                    R.id.attitude_source_label, R.id.attitude_source, R.id.use_magnetometer,
                    R.id.use_calibration, R.id.render_mode_label, R.id.render_mode, R.id.reset
                ).map { activity.findViewById<View>(it) }.filter { it.visibility == View.VISIBLE }
                for (control in controls) {
                    assertTrue("$size, $state", readouts.bottom <= control.top)
                }

                // every button can be scrolled into the visible area
                val minimum = MIN_TOUCH_TARGET_DP * activity.resources.displayMetrics.density
                assertTrue("$size, $state: ${readouts.height}", readouts.height >= minimum)
                showMeasureRegion(activity)
                val content = (readouts as ViewGroup).getChildAt(0)
                val measure = activity.findViewById<View>(R.id.measure_region)
                assertTrue("$size, $state", measure.bottom <= content.height)
                assertTrue("$size, $state", readouts.scrollY > 0)
                calibrationStore().clear()
            }
        }
    }

    @Test
    fun capture_everyStateDirectionAndTheme() {
        // size of a typical phone, so that the captures of the documentation are legible
        RuntimeEnvironment.setQualifiers("+w411dp-h891dp-port-hdpi")
        for (state in STATES) {
            for (rtl in listOf(false, true)) {
                for (dark in listOf(false, true)) {
                    val activity = launchState(state, rtl, dark)
                    val glViews = listOf<View>(
                        activity.findViewById(R.id.scene),
                        activity.findViewById(R.id.cube)
                    )
                    val visibilities = glViews.map { it.visibility }
                    glViews.forEach { it.visibility = View.INVISIBLE }

                    if (state.startsWith(MEASURE_PREFIX)) {
                        showMeasureRegion(activity)
                    }
                    // end the animations of the radio buttons and switches
                    activity.window.decorView.jumpDrawablesToCurrentState()
                    val file = UiScreenshots.capture(
                        activity.window.decorView, "screen", "LocalPoseEstimatorActivity", state,
                        if (rtl) "rtl" else "ltr", if (dark) "dark" else "light"
                    )
                    glViews.zip(visibilities).forEach { (view, visibility) -> view.visibility = visibility }

                    assertTrue(file.exists() && file.length() > 0)
                    val expectedDirection =
                        if (rtl) View.LAYOUT_DIRECTION_RTL else View.LAYOUT_DIRECTION_LTR
                    assertEquals(expectedDirection, activity.window.decorView.layoutDirection)
                    assertStateIsShown(activity, state)
                    // each launch starts from the stored state of its own visual state
                    calibrationStore().clear()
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
            val sceneNamed =
                !activity.findViewById<View>(R.id.scene).contentDescription.isNullOrBlank()
            println(
                "A11Y|LocalPoseEstimatorActivity|$state|clickable views without name=$unnamed" +
                        "|touch targets below 48dp=$small|cube without description=${!cubeNamed}" +
                        "|scene without description=${!sceneNamed}"
            )
            calibrationStore().clear()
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
     * Scrolls the readouts so that the measure region is visible.
     */
    private fun showMeasureRegion(activity: LocalPoseEstimatorActivity) {
        val top = activity.findViewById<View>(R.id.measure_region).top
        activity.findViewById<View>(R.id.readouts).scrollTo(0, top)
    }

    /**
     * Launches the screen in one of its visual states, showing a typical pose.
     *
     * @param state visual state: [RELATIVE], [ABSOLUTE], [STATIONARY], [CUBE_MODE],
     * [CALIBRATION_AVAILABLE], [MEASURE_STARTED], [MEASURE_RESOLVED] or [MEASURE_NOT_RESOLVED].
     * @param rtl `true` for a right-to-left layout.
     * @param dark `true` for the dark theme.
     * @return launched activity.
     */
    private fun launchState(
        state: String,
        rtl: Boolean = false,
        dark: Boolean = false
    ): LocalPoseEstimatorActivity {
        if (state == CALIBRATION_AVAILABLE) {
            // stored before the launch: the screen reads it when it is resumed
            calibrationStore().save(calibrationResult())
        }
        val activity = launch(rtl, dark).get()
        if (state == ABSOLUTE) {
            activity.onLocationAvailable(location())
        }
        if (state == CUBE_MODE) {
            activity.findViewById<RadioGroup>(R.id.render_mode).check(R.id.render_mode_cube)
        }
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.12, -0.34, 0.05))
        activity.onPoseAvailable(checkNotNull(activity.poseEstimator), START_NANOS, pose)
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
        if (state == MEASURE_STARTED || state == MEASURE_RESOLVED || state == MEASURE_NOT_RESOLVED) {
            // the estimator has processed no sample, so the segment is rendered directly
            activity.render(
                LocalPoseEstimatorActivity.PoseUiState(
                    x = 0.12,
                    y = -0.34,
                    z = 0.05,
                    distance = readout(
                        endMarked = state != MEASURE_STARTED,
                        resolved = state != MEASURE_NOT_RESOLVED
                    )
                )
            )
            shadowOf(Looper.getMainLooper()).idle()
        }
        return activity
    }

    /**
     * Checks that the controls that distinguish a visual state are in that state.
     *
     * @param activity launched activity.
     * @param state visual state.
     */
    private fun assertStateIsShown(activity: LocalPoseEstimatorActivity, state: String) {
        val cubeMode = state == CUBE_MODE
        assertEquals(
            if (cubeMode) View.GONE else View.VISIBLE,
            activity.findViewById<View>(R.id.scene).visibility
        )
        assertEquals(
            if (cubeMode) View.VISIBLE else View.GONE,
            activity.findViewById<View>(R.id.cube).visibility
        )
        assertEquals(
            if (state == CALIBRATION_AVAILABLE) View.VISIBLE else View.GONE,
            activity.findViewById<View>(R.id.use_calibration).visibility
        )
        if (state.startsWith("measure-")) {
            assertEquals(
                state == MEASURE_STARTED,
                activity.findViewById<View>(R.id.measure_end).isEnabled
            )
            assertTrue(activity.findViewById<View>(R.id.measure_clear).isEnabled)
        }
    }

    /**
     * Measures and lays out the window content right away, so that a view that has just become
     * visible has a size without waiting for a frame.
     *
     * @param activity launched activity.
     */
    private fun layoutNow(activity: LocalPoseEstimatorActivity) {
        val decor = activity.window.decorView
        val width = if (decor.width > 0) decor.width else FALLBACK_WIDTH
        val height = if (decor.height > 0) decor.height else FALLBACK_HEIGHT
        decor.measure(
            View.MeasureSpec.makeMeasureSpec(width, View.MeasureSpec.EXACTLY),
            View.MeasureSpec.makeMeasureSpec(height, View.MeasureSpec.EXACTLY)
        )
        decor.layout(0, 0, width, height)
    }

    /**
     * View matrix that irurueta-android-glutils derives from the camera of a scene snapshot: the
     * one the scene renderer draws with.
     *
     * @param state snapshot handed to the scene view.
     * @return new column-major 4x4 matrix.
     */
    private fun sceneViewMatrix(state: PoseSceneState): FloatArray =
        CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(state.camera)

    /**
     * Expected view matrix of a pose, `D(ρ) · T⁻¹`, with the display rotation of the activity.
     *
     * @param activity launched activity.
     * @param pose pose of the device, device to start frame.
     * @return new column-major 4x4 matrix.
     */
    private fun viewMatrix(
        activity: LocalPoseEstimatorActivity,
        pose: EuclideanTransformation3D
    ): FloatArray {
        val result = FloatArray(PoseViewTransform.MATRIX_SIZE)
        PoseViewTransform.viewMatrix(pose, activity.displayRotationRadians, result)
        return result
    }

    /**
     * Applies a column-major 4x4 rigid matrix to one of the points of an array of triplets.
     *
     * @param matrix column-major 4x4 matrix.
     * @param points consecutive (x, y, z) triplets.
     * @param index index of the point to transform.
     * @return new array with the transformed x, y, z.
     */
    private fun transform(matrix: FloatArray, points: FloatArray, index: Int): FloatArray {
        val x = points[3 * index]
        val y = points[3 * index + 1]
        val z = points[3 * index + 2]
        return FloatArray(3) { row ->
            matrix[row] * x + matrix[4 + row] * y + matrix[8 + row] * z + matrix[12 + row]
        }
    }

    /**
     * Sequence of poses replayed in the world-fixed tests: the start, then a rotation in place in
     * three steps, then a translation in three steps keeping the last attitude.
     *
     * @return poses, device to start frame, in meters.
     */
    private fun replayedPoses(): List<EuclideanTransformation3D> {
        val start = doubleArrayOf(0.1, -0.2, 0.3)
        // device upright (rotated 90º about x), then turning about the vertical and tilting
        val attitudes = listOf(
            Quaternion(Math.PI / 2.0, 0.0, 0.0),
            Quaternion(Math.PI / 2.0, 0.0, 0.3),
            Quaternion(Math.PI / 2.0 + 0.2, 0.1, 0.6),
            Quaternion(Math.PI / 2.0 - 0.3, -0.2, 1.0)
        )
        val translations = listOf(
            doubleArrayOf(0.4, -0.2, 0.3),
            doubleArrayOf(0.4, 0.5, 0.3),
            doubleArrayOf(-0.6, 0.5, 0.9)
        )
        return attitudes.map { EuclideanTransformation3D(it, start.copyOf()) } +
                translations.map { EuclideanTransformation3D(attitudes.last(), it) }
    }

    private fun calibrationStore(): CalibrationResultStore = CalibrationResultStore(
        CalibrationResultStore.defaultFile(RuntimeEnvironment.getApplication().filesDir)
    )

    private fun calibrationResult(): CalibrationResult = CalibrationResult(
        accelerometer = AccelerometerCalibration(0.01, -0.02, 0.03),
        timestampMillis = 1234L,
        temperatureCelsius = 30.5
    )

    private fun readout(
        endMarked: Boolean,
        resolved: Boolean = true
    ) = LocalPoseEstimatorActivity.DistanceReadout(
        endMarked = endMarked,
        valid = true,
        resolved = resolved,
        distance3d = LocalPoseEstimatorActivity.DistanceValue(1.234, 0.05),
        distanceHorizontal = LocalPoseEstimatorActivity.DistanceValue(1.2, 0.04),
        pathLength3d = LocalPoseEstimatorActivity.DistanceValue(1.5, 0.06),
        pathLengthHorizontal = LocalPoseEstimatorActivity.DistanceValue(1.4, 0.055),
        durationSeconds = 3.2
    )

    private fun feed(estimator: LocalPoseEstimator, from: Int, to: Int) {
        val field = LocalPoseEstimator::class.java.getDeclaredField("rotationVectorCollector")
        field.isAccessible = true
        val collector = field.get(estimator)
                as AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
        val listener = checkNotNull(collector.measurementListener)
        for (i in from until to) {
            val timestamp = START_NANOS + i * SAMPLE_INTERVAL_NANOS
            listener.onMeasurement(collector, measurement(timestamp))
        }
    }

    private fun measurement(timestamp: Long) =
        AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
            AttitudeSensorMeasurement(
                Quaternion(1.0, 0.0, 0.0, 0.0), null, timestamp, SensorAccuracy.HIGH
            ),
            AccelerometerSensorMeasurement(
                0.0f, 0.0f, GRAVITY,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, AccelerometerSensorType.ACCELEROMETER
            ),
            GyroscopeSensorMeasurement(
                0.0f, 0.0f, 0.0f,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, GyroscopeSensorType.GYROSCOPE
            ),
            timestamp
        )

    private fun text(activity: LocalPoseEstimatorActivity, id: Int): String =
        activity.findViewById<TextView>(id).text.toString()

    private fun location(): Location = Location("test").apply {
        latitude = 41.38
        longitude = 2.17
        altitude = 20.0
    }

    private companion object {
        val UNCERTAINTY_VIEWS = intArrayOf(
            R.id.position_margins, R.id.position_ellipse, R.id.attitude_margins,
            R.id.heading_accuracy
        )


        const val GRAVITY = 9.80665f
        const val SAMPLE_INTERVAL_NANOS = 20_000_000L
        const val RELATIVE = "relative"
        const val ABSOLUTE = "absolute"
        const val STATIONARY = "stationary"
        const val CUBE_MODE = "cube-mode"
        const val CALIBRATION_AVAILABLE = "calibration-available"
        const val MEASURE_STARTED = "measure-started"
        const val MEASURE_RESOLVED = "measure-resolved"
        const val MEASURE_NOT_RESOLVED = "measure-not-resolved"
        val STATES = listOf(
            RELATIVE, ABSOLUTE, STATIONARY, CUBE_MODE, CALIBRATION_AVAILABLE, MEASURE_STARTED,
            MEASURE_RESOLVED, MEASURE_NOT_RESOLVED
        )
        const val MEASURE_PREFIX = "measure"
        const val MIN_TOUCH_TARGET_DP = 48
        const val START_NANOS = 1_000_000_000L
        const val SECOND_NANOS = 1_000_000_000L
        const val PERIOD_500_HZ_NANOS = 2_000_000L
        const val FLOAT_TOLERANCE = 1e-5f
        const val EYE_TOLERANCE = 1e-4f
        const val DOUBLE_TOLERANCE = 1e-6
        const val FALLBACK_WIDTH = 1080
        const val FALLBACK_HEIGHT = 1920
    }
}
