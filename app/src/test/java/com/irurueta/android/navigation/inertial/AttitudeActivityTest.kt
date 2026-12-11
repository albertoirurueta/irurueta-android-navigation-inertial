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

import android.os.Looper
import android.view.View
import android.view.ViewGroup
import android.widget.RadioButton
import android.widget.RadioGroup
import android.widget.TextView
import androidx.appcompat.widget.SwitchCompat
import androidx.core.graphics.Insets
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import com.irurueta.android.gl.cube.CubeTextureView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.estimators.attitude.AttitudeEstimator
import com.irurueta.android.navigation.inertial.estimators.attitude.ComplementaryAttitudeEstimator
import com.irurueta.android.navigation.inertial.estimators.attitude.KalmanAbsoluteAttitudeEstimator
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.geometry.Quaternion
import org.junit.After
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
import org.robolectric.shadows.ShadowToast
import org.robolectric.android.controller.ActivityController
import org.robolectric.annotation.GraphicsMode
import kotlin.math.cos
import kotlin.math.sin

/**
 * Behaviour, screenshot and accessibility tests of [AttitudeActivity].
 *
 * Visual states: `rotation-vector` (the Android rotation vector is the source: no angle field),
 * `fused` (complementary or Kalman source: the angle to the rotation vector is shown) and
 * `calibration-available` (a calibration result is stored, so the calibration switch is visible;
 * captured with a fused source, which is when the switch is enabled). Each state is captured in
 * LTR/RTL and light/dark as
 * `.ui-screenshots/screen/AttitudeActivity/<state>--<direction>--<theme>.png`. The OpenGL view has
 * no surface under Robolectric, so the captures show the text and the controls over an empty cube
 * region.
 *
 * Accessibility level is `report` (see `.ui-quality.yml`): findings are printed as `A11Y|...`
 * lines and never fail the test.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class AttitudeActivityTest {

    @After
    fun tearDown() {
        // the stored calibration must not leak into the next test
        calibrationStore().clear()
        SampleOptions.setUseMagnetometer(RuntimeEnvironment.getApplication(), true)
    }

    @Test
    fun useMagnetometerSwitch_isOnByDefaultAndUsesTheRotationVector() {
        val activity = launch().get()

        val switch = activity.findViewById<SwitchCompat>(R.id.use_magnetometer)
        assertTrue(switch.isChecked)
        assertEquals("Use magnetometer", switch.text.toString())
        assertTrue(activity.magnetometerUsed())
        val estimator = activity.attitudeEstimator as AttitudeEstimator
        assertEquals(AttitudeSensorType.ABSOLUTE_ATTITUDE, estimator.attitudeSensorType)
    }

    @Test
    fun useMagnetometerSwitch_whenTurnedOff_persistsAndUsesTheGameRotationVector() {
        val activity = launch().get()
        val first = activity.attitudeEstimator as AttitudeEstimator

        activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked = false

        assertFalse(activity.magnetometerUsed())
        assertFalse(SampleOptions.useMagnetometer(activity))
        val second = activity.attitudeEstimator as AttitudeEstimator
        assertNotSame(first, second)
        assertFalse(first.running)
        assertEquals(AttitudeSensorType.RELATIVE_ATTITUDE, second.attitudeSensorType)

        activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked = true

        assertTrue(SampleOptions.useMagnetometer(activity))
        val third = activity.attitudeEstimator as AttitudeEstimator
        assertEquals(AttitudeSensorType.ABSOLUTE_ATTITUDE, third.attitudeSensorType)
    }

    @Test
    fun useMagnetometerSwitch_whenOff_fusedSourcesIgnoreMagnetometerAndCompareToGameRotationVector() {
        SampleOptions.setUseMagnetometer(RuntimeEnvironment.getApplication(), false)
        val activity = launch().get()
        assertFalse(activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked)
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)

        group.check(R.id.attitude_source_complementary)

        val complementary = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        assertEquals(ComplementaryAttitudeProcessor.Mode.TILT_ONLY, complementary.mode)
        assertEquals(
            AttitudeSensorType.RELATIVE_ATTITUDE,
            checkNotNull(activity.referenceEstimator).attitudeSensorType
        )
        assertEquals(
            "Tilt difference to game rotation vector: measuring",
            text(activity, R.id.angle_to_rotation_vector)
        )

        group.check(R.id.attitude_source_kalman)

        val kalman = activity.attitudeEstimator as KalmanAbsoluteAttitudeEstimator
        assertFalse(kalman.useMagnetometer)

        // turning it on again uses the magnetometer and the rotation vector
        activity.findViewById<SwitchCompat>(R.id.use_magnetometer).isChecked = true

        val kalmanOn = activity.attitudeEstimator as KalmanAbsoluteAttitudeEstimator
        assertTrue(kalmanOn.useMagnetometer)
        assertEquals(
            AttitudeSensorType.ABSOLUTE_ATTITUDE,
            checkNotNull(activity.referenceEstimator).attitudeSensorType
        )
        group.check(R.id.attitude_source_complementary)
        assertEquals(
            ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING,
            (activity.attitudeEstimator as ComplementaryAttitudeEstimator).mode
        )
    }

    @Test
    fun launch_usesRotationVectorSourceAndStartsItsEstimator() {
        val activity = launch().get()

        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val options = (0 until group.childCount).map { (group.getChildAt(it) as RadioButton).text }
        assertEquals(listOf("Rotation vector", "Complementary", "Kalman"), options)
        assertEquals(R.id.attitude_source_rotation_vector, group.checkedRadioButtonId)
        assertEquals(AttitudeActivity.Source.ROTATION_VECTOR, activity.selectedSource())
        val label = activity.findViewById<TextView>(R.id.attitude_source_label)
        assertEquals(R.id.attitude_source, label.labelFor)

        val estimator = activity.attitudeEstimator as AttitudeEstimator
        assertEquals(AttitudeSensorType.ABSOLUTE_ATTITUDE, estimator.attitudeSensorType)
        assertEquals(SensorDelay.GAME, estimator.sensorDelay)
        // the rotation vector needs no reference
        assertNull(activity.referenceEstimator)
        assertNull(activity.cubeRotation)

        assertEquals("Roll: 0.00 º", text(activity, R.id.roll))
        assertEquals("Pitch: 0.00 º", text(activity, R.id.pitch))
        assertEquals("Yaw: 0.00 º", text(activity, R.id.yaw))
        assertEquals("Sample rate: measuring", text(activity, R.id.sample_rate))
        assertEquals(View.GONE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
        assertEquals(
            View.GONE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )
    }

    @Test
    fun selector_whenSourceChanges_restartsWithTheEstimatorOfThatSource() {
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val first = activity.attitudeEstimator as AttitudeEstimator

        group.check(R.id.attitude_source_complementary)

        assertEquals(AttitudeActivity.Source.COMPLEMENTARY, activity.selectedSource())
        val second = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        assertEquals(SensorDelay.GAME, second.sensorDelay)
        assertFalse(first.running)
        // a fused source runs the rotation vector as its reference
        val secondReference = checkNotNull(activity.referenceEstimator)
        assertNotSame(first, secondReference)
        assertEquals(AttitudeSensorType.ABSOLUTE_ATTITUDE, secondReference.attitudeSensorType)
        assertEquals(SensorDelay.GAME, secondReference.sensorDelay)
        val angleView = activity.findViewById<View>(R.id.angle_to_rotation_vector)
        assertEquals(View.VISIBLE, angleView.visibility)
        assertEquals(
            "Angle to rotation vector: measuring",
            text(activity, R.id.angle_to_rotation_vector)
        )

        group.check(R.id.attitude_source_kalman)

        assertEquals(AttitudeActivity.Source.KALMAN, activity.selectedSource())
        val third = activity.attitudeEstimator as KalmanAbsoluteAttitudeEstimator
        assertEquals(SensorDelay.GAME, third.sensorDelay)
        assertFalse(second.running)
        assertFalse(secondReference.running)
        val thirdReference = checkNotNull(activity.referenceEstimator)
        assertNotSame(secondReference, thirdReference)
        assertEquals(View.VISIBLE, angleView.visibility)

        group.check(R.id.attitude_source_rotation_vector)

        val fourth = activity.attitudeEstimator as AttitudeEstimator
        assertNotSame(first, fourth)
        assertFalse(third.running)
        assertFalse(thirdReference.running)
        assertNull(activity.referenceEstimator)
        assertEquals(View.GONE, angleView.visibility)
    }

    @Test
    fun onPause_stopsEstimators_andOnResumeStartsNewOnes() {
        val controller = launch()
        val activity = controller.get()
        activity.findViewById<RadioGroup>(R.id.attitude_source)
            .check(R.id.attitude_source_complementary)
        val first = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        val firstReference = checkNotNull(activity.referenceEstimator)

        controller.pause()

        assertNull(activity.attitudeEstimator)
        assertNull(activity.referenceEstimator)
        assertFalse(first.running)
        assertFalse(firstReference.running)

        // a notification that arrives after the pause is ignored
        activity.onAttitudeAvailable(first, START_NANOS, Quaternion(0.1, 0.2, 0.3))
        shadowOf(Looper.getMainLooper()).idle()
        assertEquals("Roll: 0.00 º", text(activity, R.id.roll))
        assertNull(activity.cubeRotation)

        controller.resume()

        val second = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        assertNotSame(first, second)
        assertNotSame(firstReference, checkNotNull(activity.referenceEstimator))
    }

    @Test
    fun selector_whenChangedWhilePaused_startsThatSourceOnResume() {
        val controller = launch()
        val activity = controller.get()
        controller.pause()

        activity.findViewById<RadioGroup>(R.id.attitude_source).check(R.id.attitude_source_kalman)

        assertNull(activity.attitudeEstimator)
        assertEquals(
            View.VISIBLE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )

        controller.resume()

        assertTrue(activity.attitudeEstimator is KalmanAbsoluteAttitudeEstimator)
        assertNotNull(activity.referenceEstimator)
    }

    @Test
    fun onAttitudeAvailable_showsEulerAnglesHeadingAccuracyAndRotatesCube() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.attitudeEstimator)
        val attitude = Quaternion(0.1, -0.2, 0.3)
        val expected = Quaternion(attitude)

        activity.onAttitudeAvailable(estimator, START_NANOS, attitude, 0.1f)
        // the notified instance is reused by the estimator: later changes must not be shown
        attitude.setFromEulerAngles(1.0, 1.0, 1.0)
        shadowOf(Looper.getMainLooper()).idle()

        val angles = eulerDegrees(expected)
        assertEquals(activity.getString(R.string.roll_degrees, angles[0]), text(activity, R.id.roll))
        assertEquals(
            activity.getString(R.string.pitch_degrees, angles[1]),
            text(activity, R.id.pitch)
        )
        assertEquals(activity.getString(R.string.yaw_degrees, angles[2]), text(activity, R.id.yaw))
        assertEquals(Math.toDegrees(0.1), angles[0], ANGLE_TOLERANCE_DEGREES)
        assertEquals(Math.toDegrees(-0.2), angles[1], ANGLE_TOLERANCE_DEGREES)
        assertEquals(Math.toDegrees(0.3), angles[2], ANGLE_TOLERANCE_DEGREES)
        assertEquals("Heading accuracy: 5.73 º", text(activity, R.id.heading_accuracy))
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.heading_accuracy).visibility)

        val rotation = checkNotNull(activity.cubeRotation)
        assertSame(rotation, activity.findViewById<CubeTextureView>(R.id.cube).cubeRotation)
        assertSameRotation(
            AttitudeActivity.computeCubeRotation(
                expected,
                DisplayRotation.radians(activity)
            ),
            rotation
        )
    }

    @Test
    fun onAttitudeAvailable_withoutHeadingAccuracy_hidesItsField() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.attitudeEstimator)
        activity.onAttitudeAvailable(estimator, START_NANOS, Quaternion(), 0.1f)
        shadowOf(Looper.getMainLooper()).idle()
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.heading_accuracy).visibility)

        activity.onAttitudeAvailable(
            estimator,
            START_NANOS + RateLimiter.TEXT_INTERVAL_NANOS,
            Quaternion(),
            null
        )
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals(View.GONE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
    }

    @Test
    fun onAttitudeAvailable_fromReplacedEstimator_isIgnored() {
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val replaced = checkNotNull(activity.attitudeEstimator)
        group.check(R.id.attitude_source_complementary)
        val current = checkNotNull(activity.attitudeEstimator)
        val replacedReference = checkNotNull(activity.referenceEstimator)

        activity.onAttitudeAvailable(replaced, START_NANOS, Quaternion(0.1, 0.2, 0.3), 0.1f)
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals("Roll: 0.00 º", text(activity, R.id.roll))
        assertEquals(View.GONE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
        assertNull(activity.cubeRotation)

        // the reference of a replaced run is ignored too: the angle stays unknown
        group.check(R.id.attitude_source_kalman)
        val kalman = checkNotNull(activity.attitudeEstimator)
        assertNotSame(current, kalman)
        activity.onReferenceAttitudeAvailable(replacedReference, Quaternion(0.0, 0.0, 0.1))
        activity.onAttitudeAvailable(current, START_NANOS, Quaternion(0.1, 0.2, 0.3))
        activity.onAttitudeAvailable(kalman, START_NANOS, Quaternion(0.0, 0.0, 0.3))
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals(
            "Angle to rotation vector: measuring",
            text(activity, R.id.angle_to_rotation_vector)
        )
        // only the attitude of the current estimator is shown
        assertEquals(
            activity.getString(R.string.yaw_degrees, eulerDegrees(Quaternion(0.0, 0.0, 0.3))[2]),
            text(activity, R.id.yaw)
        )
        assertNotNull(activity.cubeRotation)
    }

    @Test
    fun cubeRotation_instanceGivenToTheRendererIsNotModifiedByLaterUpdates() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.attitudeEstimator)
        val cubeView = activity.findViewById<CubeTextureView>(R.id.cube)

        activity.onAttitudeAvailable(estimator, START_NANOS, Quaternion(0.1, -0.2, 0.3))
        shadowOf(Looper.getMainLooper()).idle()
        val first = cubeView.cubeRotation as Quaternion
        val firstValues = doubleArrayOf(first.a, first.b, first.c, first.d)

        activity.onAttitudeAvailable(
            estimator,
            START_NANOS + PERIOD_500_HZ_NANOS,
            Quaternion(-0.7, 0.4, 1.2)
        )
        shadowOf(Looper.getMainLooper()).idle()

        // the renderer got a new instance and the previous one kept its values
        val second = cubeView.cubeRotation as Quaternion
        assertNotSame(first, second)
        assertSame(second, activity.cubeRotation)
        assertEquals(firstValues[0], first.a, 0.0)
        assertEquals(firstValues[1], first.b, 0.0)
        assertEquals(firstValues[2], first.c, 0.0)
        assertEquals(firstValues[3], first.d, 0.0)
        assertTrue(
            AttitudeDiagnostics.angleBetweenRadians(first, second) > ROTATION_TOLERANCE_RADIANS
        )
    }

    @Test
    fun computeCubeRotation_returnsNewInstanceAndKeepsAttitude() {
        val attitude = Quaternion(0.1, -0.2, 0.3)
        val copy = Quaternion(attitude)

        val first = AttitudeActivity.computeCubeRotation(attitude, 0.0)
        val second = AttitudeActivity.computeCubeRotation(attitude, 0.0)

        assertNotSame(attitude, first)
        assertNotSame(first, second)
        assertSameRotation(first, second)
        assertEquals(copy.a, attitude.a, 0.0)
        assertEquals(copy.b, attitude.b, 0.0)
        assertEquals(copy.c, attitude.c, 0.0)
        assertEquals(copy.d, attitude.d, 0.0)
    }

    @Test
    fun computeCubeRotation_invertsAttitudeAndChangesNedAxesIntoEnuAxes() {
        // level and pointing north: the cube is not rotated
        assertSameRotation(Quaternion(), AttitudeActivity.computeCubeRotation(Quaternion(), 0.0))

        // yaw ψ about the down axis: the inverse is -ψ about down, that is +ψ about the up axis
        val yaw = 0.4
        assertSameRotation(
            Quaternion(cos(yaw / 2.0), 0.0, 0.0, sin(yaw / 2.0)),
            AttitudeActivity.computeCubeRotation(Quaternion(0.0, 0.0, yaw), 0.0)
        )

        // roll φ about the north axis (x in NED): the inverse is -φ about north, which is the y
        // axis in ENU
        val roll = 0.3
        assertSameRotation(
            Quaternion(cos(roll / 2.0), 0.0, -sin(roll / 2.0), 0.0),
            AttitudeActivity.computeCubeRotation(Quaternion(roll, 0.0, 0.0), 0.0)
        )
    }

    @Test
    fun computeCubeRotation_appliesDisplayRotationAboutTheScreenAxis() {
        val displayRotation = Math.PI / 2.0

        // with a level attitude only the display rotation remains
        assertSameRotation(
            Quaternion(cos(displayRotation / 2.0), 0.0, 0.0, sin(displayRotation / 2.0)),
            AttitudeActivity.computeCubeRotation(Quaternion(), displayRotation)
        )

        // and it is multiplied on the left of the rotation obtained without it
        val attitude = Quaternion(0.1, -0.2, 0.3)
        val display = Quaternion(cos(displayRotation / 2.0), 0.0, 0.0, sin(displayRotation / 2.0))
        val expected = Quaternion()
        Quaternion.product(
            display,
            AttitudeActivity.computeCubeRotation(attitude, 0.0),
            expected
        )
        assertSameRotation(
            expected,
            AttitudeActivity.computeCubeRotation(attitude, displayRotation)
        )
    }

    @Test
    fun angleToRotationVector_withFusedSource_showsAngleBetweenSelectedAndReference() {
        val activity = launch().get()
        activity.findViewById<RadioGroup>(R.id.attitude_source)
            .check(R.id.attitude_source_complementary)
        val estimator = checkNotNull(activity.attitudeEstimator)
        val reference = checkNotNull(activity.referenceEstimator)
        val referenceAttitude = Quaternion(0.0, 0.0, 0.1)

        // no reference attitude yet: the field is visible and the angle unknown
        activity.onAttitudeAvailable(estimator, START_NANOS, Quaternion(0.0, 0.0, 0.3))
        shadowOf(Looper.getMainLooper()).idle()
        assertEquals(
            View.VISIBLE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )
        assertEquals(
            "Angle to rotation vector: measuring",
            text(activity, R.id.angle_to_rotation_vector)
        )

        activity.onReferenceAttitudeAvailable(reference, referenceAttitude)
        // the notified instance is reused by the estimator: later changes must not be used
        referenceAttitude.setFromEulerAngles(1.0, 1.0, 1.0)
        activity.onAttitudeAvailable(
            estimator,
            START_NANOS + RateLimiter.TEXT_INTERVAL_NANOS,
            Quaternion(0.0, 0.0, 0.3)
        )
        shadowOf(Looper.getMainLooper()).idle()

        // yaw 0.3 rad against yaw 0.1 rad: 0.2 rad = 11.46 degrees
        assertEquals(
            "Angle to rotation vector: 11.46 º",
            text(activity, R.id.angle_to_rotation_vector)
        )
        // a fused source has no heading accuracy
        assertEquals(View.GONE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
    }

    @Test
    fun angleToRotationVector_withRotationVectorSource_isHidden() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.attitudeEstimator)

        activity.onAttitudeAvailable(estimator, START_NANOS, Quaternion(0.0, 0.0, 0.3), 0.1f)
        shadowOf(Looper.getMainLooper()).idle()

        assertNull(activity.referenceEstimator)
        assertEquals(
            View.GONE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )
    }

    @Test
    fun onAttitudeAvailable_burstAt500Hz_refreshesTextEvery100msAndCubeOnEveryUpdate() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.attitudeEstimator)
        // 1.1 s at 500 Hz; the yaw grows 0.001 rad (0.057º) per sample, so every sample would
        // change the yaw text
        val samples = 551
        val samplesPerText = (RateLimiter.TEXT_INTERVAL_NANOS / PERIOD_500_HZ_NANOS).toInt()

        var textChanges = 0
        var lastText = ""
        var previous: Quaternion? = null
        for (i in 0 until samples) {
            val attitude = Quaternion(0.0, 0.0, YAW_STEP_RADIANS * (i + 1))
            activity.onAttitudeAvailable(estimator, START_NANOS + i * PERIOD_500_HZ_NANOS, attitude)
            shadowOf(Looper.getMainLooper()).idle()

            // every coalesced update reaches the cube, each with a new instance
            val rotation = checkNotNull(activity.cubeRotation)
            assertNotSame(previous, rotation)
            assertSameRotation(
                AttitudeActivity.computeCubeRotation(
                    attitude,
                    DisplayRotation.radians(activity)
                ),
                rotation
            )
            previous = rotation

            // the text only changes on the samples the limiter grants: one every 100 ms
            val current = text(activity, R.id.yaw)
            if (current != lastText) {
                textChanges++
                lastText = current
                assertEquals(0, i % samplesPerText)
            }
            val granted = i - i % samplesPerText
            val grantedYaw = eulerDegrees(Quaternion(0.0, 0.0, YAW_STEP_RADIANS * (granted + 1)))[2]
            assertEquals(activity.getString(R.string.yaw_degrees, grantedYaw), current)
        }

        assertEquals(50, samplesPerText)
        assertEquals((samples - 1) / samplesPerText + 1, textChanges)
        // the last refresh was at 1.1 s, after the first complete window of the meter
        assertEquals("Sample rate: 500.0 Hz", text(activity, R.id.sample_rate))
    }

    @Test
    fun onAttitudeAvailable_whenUpdatesAreCoalesced_keepsGrantedTextAndDrawsLatestAttitude() {
        val activity = launch().get()
        val estimator = checkNotNull(activity.attitudeEstimator)
        val first = Quaternion(0.0, 0.0, 0.1)
        val second = Quaternion(0.0, 0.0, 0.2)

        // both arrive before the main thread runs: only one update is executed
        activity.onAttitudeAvailable(estimator, START_NANOS, first)
        activity.onAttitudeAvailable(estimator, START_NANOS + PERIOD_500_HZ_NANOS, second)
        shadowOf(Looper.getMainLooper()).idle()

        // the text granted for the first attitude is not lost, and the cube shows the latest one
        assertEquals(
            activity.getString(R.string.yaw_degrees, eulerDegrees(first)[2]),
            text(activity, R.id.yaw)
        )
        assertSameRotation(
            AttitudeActivity.computeCubeRotation(
                second,
                DisplayRotation.radians(activity)
            ),
            checkNotNull(activity.cubeRotation)
        )
    }

    @Test
    fun restart_clearsTextAndStartsTheSampleRateAndTextLimitAfresh() {
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val first = checkNotNull(activity.attitudeEstimator)
        activity.onAttitudeAvailable(first, START_NANOS, Quaternion(0.1, 0.2, 0.3), 0.1f)
        shadowOf(Looper.getMainLooper()).idle()
        assertNotNull(activity.cubeRotation)

        group.check(R.id.attitude_source_kalman)

        assertEquals("Roll: 0.00 º", text(activity, R.id.roll))
        assertEquals("Sample rate: measuring", text(activity, R.id.sample_rate))
        assertEquals(View.GONE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
        assertNull(activity.cubeRotation)

        // the new run grants its first text even with an earlier timestamp than the old run
        val second = checkNotNull(activity.attitudeEstimator)
        val attitude = Quaternion(0.0, 0.0, 0.2)
        activity.onAttitudeAvailable(second, START_NANOS - SECOND_NANOS, attitude)
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals(
            activity.getString(R.string.yaw_degrees, eulerDegrees(attitude)[2]),
            text(activity, R.id.yaw)
        )
    }

    @Test
    fun render_showsAllFieldsOfTheState() {
        val activity = launch().get()

        activity.render(
            AttitudeActivity.AttitudeUiState(
                rollDegrees = 1.234,
                pitchDegrees = -5.678,
                yawDegrees = 123.456,
                headingAccuracyDegrees = 7.5,
                sampleRateHz = 49.96,
                fused = true,
                angleToRotationVectorDegrees = 2.345
            )
        )

        assertEquals("Roll: 1.23 º", text(activity, R.id.roll))
        assertEquals("Pitch: -5.68 º", text(activity, R.id.pitch))
        assertEquals("Yaw: 123.46 º", text(activity, R.id.yaw))
        assertEquals("Heading accuracy: 7.50 º", text(activity, R.id.heading_accuracy))
        assertEquals("Sample rate: 50.0 Hz", text(activity, R.id.sample_rate))
        // 2.345 is not exactly representable, so the expected text is formatted the same way
        assertEquals(
            activity.getString(R.string.angle_to_rotation_vector_degrees, 2.345),
            text(activity, R.id.angle_to_rotation_vector)
        )
        assertEquals(View.VISIBLE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
        assertEquals(
            View.VISIBLE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )

        activity.render(AttitudeActivity.AttitudeUiState())

        assertEquals("Sample rate: measuring", text(activity, R.id.sample_rate))
        assertEquals(View.GONE, activity.findViewById<View>(R.id.heading_accuracy).visibility)
        assertEquals(
            View.GONE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )
    }

    @Test
    fun calibrationSwitch_withoutStoredResult_isHiddenAndEstimatorIsNotCalibrated() {
        val activity = launch().get()
        activity.findViewById<RadioGroup>(R.id.attitude_source)
            .check(R.id.attitude_source_complementary)

        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        assertEquals(View.GONE, switch.visibility)
        assertFalse(switch.isChecked)
        assertNull(activity.storedCalibration)
        assertNull((activity.attitudeEstimator as ComplementaryAttitudeEstimator).calibration)
    }

    @Test
    fun calibrationSwitch_withStoredResult_isVisibleAndEnabledOnlyForFusedSources() {
        calibrationStore().save(calibrationResult())
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)

        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        assertEquals(View.VISIBLE, switch.visibility)
        assertEquals("Use stored calibration", switch.text.toString())
        assertFalse(switch.isChecked)
        assertNotNull(activity.storedCalibration)
        // the Android rotation vector cannot take a calibration
        assertFalse(switch.isEnabled)

        group.check(R.id.attitude_source_complementary)
        assertTrue(switch.isEnabled)

        group.check(R.id.attitude_source_kalman)
        assertTrue(switch.isEnabled)

        group.check(R.id.attitude_source_rotation_vector)
        assertFalse(switch.isEnabled)
    }

    @Test
    fun calibrationSwitch_whenToggled_restartsFusedEstimatorWithOrWithoutCalibration() {
        calibrationStore().save(calibrationResult())
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        group.check(R.id.attitude_source_complementary)
        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        val stored = checkNotNull(activity.storedCalibration)
        val first = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        // off by default: the estimator runs with the measurements as reported by Android
        assertNull(first.calibration)

        switch.isChecked = true

        val second = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        assertNotSame(first, second)
        assertFalse(first.running)
        assertSame(stored, second.calibration)
        assertEquals(0.01, checkNotNull(stored.accelerometer).biasX, 0.0)

        // the switch stays on when the source changes, so the Kalman estimator is calibrated too
        group.check(R.id.attitude_source_kalman)

        assertTrue(switch.isChecked)
        val third = activity.attitudeEstimator as KalmanAbsoluteAttitudeEstimator
        assertSame(stored, third.calibration)

        switch.isChecked = false

        val fourth = activity.attitudeEstimator as KalmanAbsoluteAttitudeEstimator
        assertNotSame(third, fourth)
        assertNull(fourth.calibration)
    }

    @Test
    fun calibrationSwitch_whenResultCannotBeApplied_runsUncalibratedAndTurnsOff() {
        // solved with the calibrated accelerometer, while the estimators use the uncalibrated one
        calibrationStore().save(
            CalibrationResult(
                accelerometer = AccelerometerCalibration(
                    0.01,
                    -0.02,
                    0.03,
                    sensorType = AccelerometerSensorType.ACCELEROMETER
                ),
                timestampMillis = 1234L
            )
        )
        val activity = launch().get()
        activity.findViewById<RadioGroup>(R.id.attitude_source)
            .check(R.id.attitude_source_complementary)
        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        val first = checkNotNull(activity.attitudeEstimator)

        switch.isChecked = true

        val second = activity.attitudeEstimator as ComplementaryAttitudeEstimator
        assertNotSame(first, second)
        assertNull(second.calibration)
        assertFalse(switch.isChecked)
        assertEquals(View.VISIBLE, switch.visibility)
        assertEquals(
            "The stored calibration cannot be applied to these sensors",
            ShadowToast.getTextOfLatestToast()
        )
    }

    @Test
    fun calibrationSwitch_whenRotationVectorIsSelected_isTurnedOff() {
        calibrationStore().save(calibrationResult())
        val activity = launch().get()
        val group = activity.findViewById<RadioGroup>(R.id.attitude_source)
        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        group.check(R.id.attitude_source_complementary)
        switch.isChecked = true
        assertNotNull((activity.attitudeEstimator as ComplementaryAttitudeEstimator).calibration)

        group.check(R.id.attitude_source_rotation_vector)

        // a disabled switch left on would claim a calibration that is not applied
        assertFalse(switch.isEnabled)
        assertFalse(switch.isChecked)

        group.check(R.id.attitude_source_complementary)

        assertTrue(switch.isEnabled)
        assertFalse(switch.isChecked)
        assertNull((activity.attitudeEstimator as ComplementaryAttitudeEstimator).calibration)
    }

    @Test
    fun calibrationSwitch_whenResultIsRemovedWhilePaused_isHiddenAndUncheckedOnResume() {
        calibrationStore().save(calibrationResult())
        val controller = launch()
        val activity = controller.get()
        activity.findViewById<RadioGroup>(R.id.attitude_source)
            .check(R.id.attitude_source_complementary)
        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        switch.isChecked = true
        assertNotNull((activity.attitudeEstimator as ComplementaryAttitudeEstimator).calibration)

        controller.pause()
        calibrationStore().clear()
        controller.resume()

        assertEquals(View.GONE, switch.visibility)
        assertFalse(switch.isChecked)
        assertNull(activity.storedCalibration)
        assertNull((activity.attitudeEstimator as ComplementaryAttitudeEstimator).calibration)
    }

    @Test
    fun calibrationSwitch_withUnreadableStoredResult_isHidden() {
        val file = calibrationStore().file
        checkNotNull(file.parentFile).mkdirs()
        file.writeText("not a calibration result")

        val activity = launch().get()

        assertEquals(View.GONE, activity.findViewById<View>(R.id.use_calibration).visibility)
        assertNull(activity.storedCalibration)
        assertNotNull(activity.attitudeEstimator)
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
    fun capture_everyStateDirectionAndTheme() {
        for (state in STATES) {
            for (rtl in listOf(false, true)) {
                for (dark in listOf(false, true)) {
                    val activity = launchState(state, rtl, dark)

                    val file = UiScreenshots.capture(
                        activity.window.decorView, "screen", "AttitudeActivity", state,
                        if (rtl) "rtl" else "ltr", if (dark) "dark" else "light"
                    )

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
            println(
                "A11Y|AttitudeActivity|$state|clickable views without name=$unnamed" +
                        "|touch targets below 48dp=$small|cube without description=${!cubeNamed}"
            )
            calibrationStore().clear()
        }
    }

    /**
     * Launches the screen up to the resumed and visible state, with the rotation-vector source
     * and before any attitude is notified.
     *
     * @param rtl `true` for a right-to-left layout.
     * @param dark `true` for the dark theme.
     * @return controller of the launched activity.
     */
    private fun launch(
        rtl: Boolean = false,
        dark: Boolean = false
    ): ActivityController<AttitudeActivity> {
        RuntimeEnvironment.setQualifiers(
            (if (rtl) "+ldrtl" else "+ldltr") + (if (dark) "-night" else "-notnight")
        )
        return Robolectric.buildActivity(AttitudeActivity::class.java).setup()
    }

    /**
     * Launches the screen in one of its visual states, showing a typical attitude.
     *
     * @param state visual state: [ROTATION_VECTOR], [FUSED] or [CALIBRATION_AVAILABLE].
     * @param rtl `true` for a right-to-left layout.
     * @param dark `true` for the dark theme.
     * @return launched activity.
     */
    private fun launchState(
        state: String,
        rtl: Boolean = false,
        dark: Boolean = false
    ): AttitudeActivity {
        if (state == CALIBRATION_AVAILABLE) {
            // stored before the launch: the screen reads it when it is resumed
            calibrationStore().save(calibrationResult())
        }
        val activity = launch(rtl, dark).get()
        if (state != ROTATION_VECTOR) {
            activity.findViewById<RadioGroup>(R.id.attitude_source)
                .check(R.id.attitude_source_complementary)
        }
        if (state == CALIBRATION_AVAILABLE) {
            activity.findViewById<SwitchCompat>(R.id.use_calibration).isChecked = true
        }
        activity.referenceEstimator?.let {
            activity.onReferenceAttitudeAvailable(it, Quaternion(0.1, -0.2, 0.52))
        }
        activity.onAttitudeAvailable(
            checkNotNull(activity.attitudeEstimator),
            START_NANOS,
            Quaternion(0.12, -0.21, 0.5),
            if (state == ROTATION_VECTOR) 0.05f else null
        )
        // show the attitude and lay the new texts out before the capture
        shadowOf(Looper.getMainLooper()).idle()
        return activity
    }

    /**
     * Checks that the views that distinguish a visual state are in that state.
     *
     * @param activity launched activity.
     * @param state visual state.
     */
    private fun assertStateIsShown(activity: AttitudeActivity, state: String) {
        val fused = state != ROTATION_VECTOR
        assertEquals(
            if (fused) View.VISIBLE else View.GONE,
            activity.findViewById<View>(R.id.angle_to_rotation_vector).visibility
        )
        assertEquals(
            if (fused) View.GONE else View.VISIBLE,
            activity.findViewById<View>(R.id.heading_accuracy).visibility
        )
        val switch = activity.findViewById<SwitchCompat>(R.id.use_calibration)
        assertEquals(
            if (state == CALIBRATION_AVAILABLE) View.VISIBLE else View.GONE,
            switch.visibility
        )
        assertEquals(state == CALIBRATION_AVAILABLE, switch.isChecked)
    }

    /**
     * Checks that two quaternions are the same rotation (`q` and `-q` are the same one).
     *
     * @param expected expected rotation.
     * @param actual actual rotation.
     */
    private fun assertSameRotation(expected: Quaternion, actual: Quaternion) {
        assertEquals(
            0.0,
            AttitudeDiagnostics.angleBetweenRadians(expected, actual),
            ROTATION_TOLERANCE_RADIANS
        )
    }

    /**
     * Roll, pitch and yaw of an attitude, in degrees.
     *
     * @param attitude attitude. It is not modified.
     * @return new array with roll, pitch and yaw in degrees.
     */
    private fun eulerDegrees(attitude: Quaternion): DoubleArray {
        val angles = DoubleArray(Quaternion.N_ANGLES)
        attitude.toEulerAngles(angles)
        return DoubleArray(Quaternion.N_ANGLES) { Math.toDegrees(angles[it]) }
    }

    private fun calibrationStore(): CalibrationResultStore = CalibrationResultStore(
        CalibrationResultStore.defaultFile(RuntimeEnvironment.getApplication().filesDir)
    )

    private fun calibrationResult(): CalibrationResult = CalibrationResult(
        accelerometer = AccelerometerCalibration(0.01, -0.02, 0.03),
        timestampMillis = 1234L,
        temperatureCelsius = 30.5
    )

    @Test
    fun render_withMargins_showsEachAngleWithItsMargin() {
        val activity = launch().get()

        activity.render(
            AttitudeActivity.AttitudeUiState(
                rollDegrees = 1.0,
                pitchDegrees = -2.0,
                yawDegrees = 30.0,
                marginsDegrees = listOf(0.25, 0.5, 1.75)
            )
        )

        assertEquals("Roll: 1.00 ± 0.25 º", text(activity, R.id.roll))
        assertEquals("Pitch: -2.00 ± 0.50 º", text(activity, R.id.pitch))
        assertEquals("Yaw: 30.00 ± 1.75 º", text(activity, R.id.yaw))
    }

    @Test
    fun render_withoutMargins_showsPlainAngles() {
        val activity = launch().get()
        activity.render(
            AttitudeActivity.AttitudeUiState(marginsDegrees = listOf(0.25, 0.5, 1.75))
        )

        activity.render(AttitudeActivity.AttitudeUiState(rollDegrees = 1.0))

        assertEquals("Roll: 1.00 º", text(activity, R.id.roll))
    }

    private fun text(activity: AttitudeActivity, id: Int): String =
        activity.findViewById<TextView>(id).text.toString()

    private companion object {
        const val ROTATION_VECTOR = "rotation-vector"
        const val FUSED = "fused"
        const val CALIBRATION_AVAILABLE = "calibration-available"
        val STATES = listOf(ROTATION_VECTOR, FUSED, CALIBRATION_AVAILABLE)
        const val MIN_TOUCH_TARGET_DP = 48
        const val START_NANOS = 2_000_000_000L
        const val SECOND_NANOS = 1_000_000_000L
        const val PERIOD_500_HZ_NANOS = 2_000_000L
        const val YAW_STEP_RADIANS = 0.001
        const val ROTATION_TOLERANCE_RADIANS = 1e-6
        const val ANGLE_TOLERANCE_DEGREES = 1e-9
    }
}
