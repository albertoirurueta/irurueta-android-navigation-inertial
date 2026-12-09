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

import android.annotation.SuppressLint
import android.location.Location
import android.os.Bundle
import android.view.View
import android.widget.RadioGroup
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.appcompat.widget.AppCompatButton
import androidx.appcompat.widget.AppCompatTextView
import androidx.appcompat.widget.SwitchCompat
import com.irurueta.android.gl.cube.CubeTextureView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceKind
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.PinholeCamera
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDFrame
import java.io.IOException
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * Screen showing the 6DoF pose estimated by [LocalPoseEstimator] as a virtual scene fixed in the
 * world, plus the attitude, the position and diagnostics as text.
 *
 * Screen › regions:
 *
 * - scene region: one of two renderers covering the same area, chosen with the render-mode
 *   selector. [PoseSceneView] (default) draws a floor grid and three reference cubes;
 *   `CubeTextureView` draws a single cube. Both are seen from the estimated pose, so they appear
 *   fixed in space,
 * - diagnostics region: roll, pitch and yaw (degrees), x, y and z (meters, relative to the
 *   start), latitude, longitude and height (only when a location is available), whether the
 *   estimator detects the device at rest (which is when it corrects the drift with zero-velocity
 *   updates), the standard deviation of the position error estimated by its filter (meters; hidden
 *   when the estimator runs without the filter), the velocity and the speed (m/s), the sample rate
 *   (Hz) and the time since the pose was last reset (s),
 * - measure region: the Start, Mark end and Clear buttons of the distance between two points and
 *   its readout (straight-line distance and path length, in 3D and on the horizontal plane, each
 *   as `value ± margin` at the confidence of the estimator, whether the distance is
 *   distinguishable from zero and the duration of the segment), plus a hint that the device has
 *   to be held still at both points. The fields show `—` before the first mark. See
 *   [DistanceReadout],
 * - controls region: the attitude-source selector, the render-mode selector, the reset button and
 *   the calibration switch (only visible when the calibration experiment screen has stored a
 *   result). Choosing an attitude source, pressing reset or toggling the calibration stops the
 *   estimator and starts a new one, which resets the pose to the start; choosing a renderer does
 *   not.
 *
 * ## Frames and anchors
 *
 * The estimator reports the pose `T = [R | t]` that maps device coordinates into the start frame
 * (ENU-style axes, z up, meters). The scene is defined in that start frame. The first pose `T0`
 * notified after each start fixes, once, the anchors of the scene (see [computeCubeCenters]): the
 * main cube at `T0 · (0, 0, -d)`, that is `d` = [SceneGeometry.CUBE_DISTANCE] meters in front of
 * the back of the device, two more cubes at the same height [SIDE_CUBE_OFFSET] meters to each
 * side of it, and the floor [SceneGeometry.FLOOR_DROP] meters below the start position. Later
 * poses only change the view: the OpenGL view matrix is `V = D(ρ) · T⁻¹`
 * ([PoseViewTransform.viewMatrix]), where `ρ` is the rotation of the display, read once when the
 * screen is resumed (the screen is locked to the orientation it was opened in). Both renderers are
 * driven by that same matrix: the scene receives it directly and the cube view receives the
 * camera of [PoseCamera.createCamera], which yields the same matrix.
 *
 * ## Threading
 *
 * The estimator notifies on the sensor collector thread. There the pose is copied, the sample
 * rate is measured and, at most every [RateLimiter.TEXT_INTERVAL_NANOS], the values of the text
 * fields are computed. The copy is handed to the main thread through a [UiThreadCoalescer], which
 * keeps only the latest one. On the main thread every coalesced update builds one **new**
 * [PoseSceneState] or one **new** [PinholeCamera] and hands it to the renderer as a single
 * reference, so no frame is drawn with a partially updated rotation; the text is only set when a
 * new set of values is pending, about 10 times per second.
 *
 * The screen works without location permission: the estimator is started right away with the
 * location known at that moment (possibly none, which gives the relative pose only). When a
 * location arrives later the estimator is restarted with it.
 */
class LocalPoseEstimatorActivity : AppCompatActivity() {

    /**
     * Estimator currently in use, or `null` while the screen is not resumed.
     */
    internal val poseEstimator: LocalPoseEstimator?
        get() = session?.estimator

    /**
     * Location given to the estimator, or `null` when none is known (no permission or no fix).
     */
    internal var location: Location? = null
        private set

    /**
     * First pose notified by the current estimator (`T0`, device to start frame), from which the
     * anchors of the scene were computed, or `null` until the current estimator notifies a pose.
     * It must not be modified.
     */
    internal val firstPose: EuclideanTransformation3D?
        get() = session?.anchors?.firstPose

    /**
     * Snapshot last handed to the scene view, or `null` when the current estimator has not
     * produced one yet (no pose so far, or the cube renderer is selected). Main thread only.
     */
    internal var sceneState: PoseSceneState? = null
        private set

    /**
     * Camera last built for the cube view, or `null` when the current estimator has not produced
     * one yet (no pose so far, the scene renderer is selected or the cube view has no size yet).
     * Main thread only.
     */
    internal var cubeCamera: PinholeCamera? = null
        private set

    /**
     * Counter-clockwise rotation of the display content from its natural orientation, in radians,
     * read when the screen is resumed.
     */
    internal var displayRotationRadians = 0.0
        private set

    /**
     * Calibration result stored by the calibration experiment screen, read when the screen is
     * resumed, or `null` when nothing (or nothing readable) is stored.
     */
    internal var storedCalibration: CalibrationResult? = null
        private set

    /**
     * Estimator in use together with what belongs to its run (anchors, sample-rate meter, text
     * limiter), or `null` while the screen is not resumed. It is replaced as a whole on every
     * start, and read from the collector thread to discard notifications of a replaced estimator.
     */
    @Volatile
    private var session: PoseSession? = null

    /**
     * Coalesces the UI updates posted from the sensor collector thread, so that only the most
     * recent pose is rendered on the UI thread.
     */
    private val uiUpdates = UiThreadCoalescer()

    /**
     * View that renders the scene (floor grid and reference cubes) seen from the estimated pose.
     */
    private var sceneView: PoseSceneView? = null

    /**
     * View that renders the single cube. Its camera follows the estimated pose so that the cube
     * appears fixed in the virtual scene.
     */
    private var cubeView: CubeTextureView? = null

    /**
     * Text field that shows the roll angle of the pose, in degrees.
     */
    private var rollView: AppCompatTextView? = null

    /**
     * Text field that shows the pitch angle of the pose, in degrees.
     */
    private var pitchView: AppCompatTextView? = null

    /**
     * Text field that shows the yaw angle of the pose, in degrees.
     */
    private var yawView: AppCompatTextView? = null

    /**
     * Text field that shows the displacement along the x axis, in meters.
     */
    private var xPosView: AppCompatTextView? = null

    /**
     * Text field that shows the displacement along the y axis, in meters.
     */
    private var yPosView: AppCompatTextView? = null

    /**
     * Text field that shows the displacement along the z axis, in meters.
     */
    private var zPosView: AppCompatTextView? = null

    /**
     * Text field that shows the latitude, in degrees.
     */
    private var latitudeView: AppCompatTextView? = null

    /**
     * Text field that shows the longitude, in degrees.
     */
    private var longitudeView: AppCompatTextView? = null

    /**
     * Text field that shows the height, in meters.
     */
    private var heightView: AppCompatTextView? = null

    /**
     * Text field that shows whether the device is detected at rest.
     */
    private var stationaryView: AppCompatTextView? = null

    /**
     * Text field that shows the standard deviation of the position error, in meters.
     */
    private var positionStandardDeviationView: AppCompatTextView? = null

    /**
     * Text field that shows the 95% error margins of the position along north, east and down.
     */
    private var positionMarginsView: AppCompatTextView? = null

    /**
     * Text field that shows the semi-axes of the 95% horizontal error ellipse.
     */
    private var positionEllipseView: AppCompatTextView? = null

    /**
     * Text field that shows the 95% error margins of roll, pitch and yaw (Kalman source).
     */
    private var attitudeMarginsView: AppCompatTextView? = null

    /**
     * Text field that shows the heading accuracy reported by Android (rotation vector source).
     */
    private var headingAccuracyView: AppCompatTextView? = null

    /**
     * Text field that shows the three components of the velocity and the speed, in m/s.
     */
    private var velocityView: AppCompatTextView? = null

    /**
     * Text field that shows the rate at which poses are notified, in Hz.
     */
    private var sampleRateView: AppCompatTextView? = null

    /**
     * Text field that shows the time elapsed since the pose was last reset, in seconds.
     */
    private var timeSinceResetView: AppCompatTextView? = null

    /**
     * Text field with the hint of the step of the measurement.
     */
    private var measureHintView: AppCompatTextView? = null

    /**
     * Text field that shows the straight-line distance in 3D.
     */
    private var distanceStraightView: AppCompatTextView? = null

    /**
     * Text field that shows the straight-line distance on the horizontal plane.
     */
    private var distanceHorizontalView: AppCompatTextView? = null

    /**
     * Text field that shows the path length in 3D.
     */
    private var pathLengthView: AppCompatTextView? = null

    /**
     * Text field that shows the path length on the horizontal plane.
     */
    private var pathLengthHorizontalView: AppCompatTextView? = null

    /**
     * Text field that shows whether the distance is distinguishable from zero.
     */
    private var distanceResolvedView: AppCompatTextView? = null

    /**
     * Text field that shows the duration of the measured segment.
     */
    private var distanceDurationView: AppCompatTextView? = null

    /**
     * Text field with the title of the measure region, which names the confidence of the margins.
     */
    private var measureTitleView: AppCompatTextView? = null

    /**
     * Button that marks the start point of the measurement.
     */
    private var measureStartButton: AppCompatButton? = null

    /**
     * Button that marks the end point of the measurement.
     */
    private var measureEndButton: AppCompatButton? = null

    /**
     * Button that discards the measurement.
     */
    private var measureClearButton: AppCompatButton? = null

    /**
     * Group of radio buttons that selects the attitude source used by the estimator.
     */
    private var attitudeSourceGroup: RadioGroup? = null

    /**
     * Group of radio buttons that selects the renderer of the scene region.
     */
    private var renderModeGroup: RadioGroup? = null

    /**
     * Button that resets the pose by restarting the estimator.
     */
    private var resetButton: AppCompatButton? = null

    /**
     * Switch that applies the stored calibration to the estimator. Hidden when nothing is stored.
     */
    private var useCalibrationSwitch: SwitchCompat? = null

    /**
     * Switch that selects whether the magnetometer steers the heading. Persisted in
     * [SampleOptions].
     */
    private var useMagnetometerSwitch: SwitchCompat? = null

    /** Text field that shows whether the magnetometer is used. */
    private var magnetometerStatusView: AppCompatTextView? = null

    /** `true` between `onResume` and `onPause`, which is when the estimator runs. */
    private var resumed = false

    /**
     * `true` once the cube view has a drawing surface, which is when it accepts a camera. Main
     * thread only.
     */
    private var cubeSurfaceReady = false

    /**
     * `true` while the calibration switch is changed from code, so that its listener does not
     * restart the estimator.
     */
    private var updatingCalibrationSwitch = false

    /**
     * Service used to request the last known location, created on first use.
     */
    private var locationService: LocationService? = null

    /**
     * Requests the fine location permission and, once granted while the screen is resumed,
     * requests the location.
     */
    private val locationPermissionService = LocationPermissionService(this) { locationResult ->
        if (locationResult.finePermissionGranted && resumed) {
            requestLocation()
        }
    }

    /**
     * Inflates the layout, hides the status and navigation bars (immersive, see
     * [SystemBarInsets.hideSystemBars]; a swipe from an edge shows them for a moment), pads the
     * content by the remaining insets (a display cutout) so that nothing covers the diagnostics
     * and the controls, binds the views, connects the controls and requests the fine location permission when it has not been
     * granted yet.
     *
     * @param savedInstanceState previously saved state, or `null` when the activity is created
     * for the first time.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        setContentView(R.layout.activity_local_pose_estimator)
        SystemBarInsets.apply(this)
        SystemBarInsets.hideSystemBars(this)
        sceneView = findViewById(R.id.scene)
        cubeView = findViewById(R.id.cube)
        // same dark background as the scene renderer: the overlay text is white in both themes
        cubeView?.clearColor = PoseSceneRenderer.CLEAR_COLOR_ARGB
        rollView = findViewById(R.id.roll)
        pitchView = findViewById(R.id.pitch)
        yawView = findViewById(R.id.yaw)
        xPosView = findViewById(R.id.x_pos)
        yPosView = findViewById(R.id.y_pos)
        zPosView = findViewById(R.id.z_pos)
        latitudeView = findViewById(R.id.latitude)
        longitudeView = findViewById(R.id.longitude)
        heightView = findViewById(R.id.height)
        stationaryView = findViewById(R.id.stationary)
        positionStandardDeviationView = findViewById(R.id.position_standard_deviation)
        positionMarginsView = findViewById(R.id.position_margins)
        positionEllipseView = findViewById(R.id.position_ellipse)
        attitudeMarginsView = findViewById(R.id.attitude_margins)
        headingAccuracyView = findViewById(R.id.heading_accuracy)
        velocityView = findViewById(R.id.velocity)
        sampleRateView = findViewById(R.id.sample_rate)
        timeSinceResetView = findViewById(R.id.time_since_reset)
        measureTitleView = findViewById(R.id.measure_title)
        measureHintView = findViewById(R.id.measure_hint)
        distanceStraightView = findViewById(R.id.distance_straight)
        distanceHorizontalView = findViewById(R.id.distance_horizontal)
        pathLengthView = findViewById(R.id.path_length)
        pathLengthHorizontalView = findViewById(R.id.path_length_horizontal)
        distanceResolvedView = findViewById(R.id.distance_resolved)
        distanceDurationView = findViewById(R.id.distance_duration)
        measureStartButton = findViewById(R.id.measure_start)
        measureEndButton = findViewById(R.id.measure_end)
        measureClearButton = findViewById(R.id.measure_clear)
        attitudeSourceGroup = findViewById(R.id.attitude_source)
        renderModeGroup = findViewById(R.id.render_mode)
        resetButton = findViewById(R.id.reset)
        useCalibrationSwitch = findViewById(R.id.use_calibration)
        useMagnetometerSwitch = findViewById(R.id.use_magnetometer)
        magnetometerStatusView = findViewById(R.id.magnetometer_status)

        // set before the listener is attached, so that reading it does not store it again
        useMagnetometerSwitch?.isChecked = SampleOptions.useMagnetometer(this)
        showMagnetometerStatus()

        render(PoseUiState())

        attitudeSourceGroup?.setOnCheckedChangeListener { _, _ ->
            if (resumed) {
                restartEstimator()
            }
        }
        // the renderer changes without restarting the estimator: the pose goes on
        renderModeGroup?.setOnCheckedChangeListener { _, _ -> applyRenderMode() }
        measureStartButton?.setOnClickListener {
            session?.estimator?.markDistanceStart()
            refreshMeasure()
        }
        measureEndButton?.setOnClickListener {
            session?.estimator?.markDistanceEnd()
            refreshMeasure()
        }
        measureClearButton?.setOnClickListener {
            session?.estimator?.clearDistance()
            refreshMeasure()
        }
        resetButton?.setOnClickListener {
            if (resumed) {
                restartEstimator()
            }
        }
        useMagnetometerSwitch?.setOnCheckedChangeListener { _, checked ->
            SampleOptions.setUseMagnetometer(this, checked)
            showMagnetometerStatus()
            if (resumed) {
                restartEstimator()
            }
        }
        useCalibrationSwitch?.setOnCheckedChangeListener { _, _ ->
            if (resumed && !updatingCalibrationSwitch) {
                restartEstimator()
            }
        }

        cubeView?.onSurfaceChangedListener = object : CubeTextureView.OnSurfaceChangedListener {
            override fun onSurfaceChanged(width: Int, height: Int) {
                // notified by the renderer of the cube view, possibly on its GL thread
                runOnUiThread { onCubeSurfaceReady() }
            }
        }
        applyRenderMode()

        if (!locationPermissionService.hasFineLocationPermission()) {
            locationPermissionService.requestFineLocationPermission()
        }
    }

    /**
     * Reads the display rotation and the stored calibration, resumes the selected renderer and
     * starts the estimator right away, with or without a location. When no location is known yet
     * and the permission is granted, it requests the location.
     */
    override fun onResume() {
        super.onResume()
        // read once per resume: the screen is locked to the orientation it was opened in
        displayRotationRadians = DisplayRotation.radians(this)
        refreshStoredCalibration()
        resumed = true
        applyRenderMode()

        // the pose is estimated right away, with or without a location
        restartEstimator()
        if (location == null && locationPermissionService.hasFineLocationPermission()) {
            requestLocation()
        }
    }

    /**
     * Pauses both renderers, cancels any pending location request and stops the estimator.
     */
    override fun onPause() {
        super.onPause()
        resumed = false
        locationService?.cancelCurrentLocation()
        stopEstimator()
        sceneView?.onPause()
        cubeView?.onPause()
    }

    /**
     * Source of the attitude chosen in the selector.
     *
     * @return selected attitude source.
     */
    internal fun selectedAttitudeSource(): AttitudeSource {
        return when (attitudeSourceGroup?.checkedRadioButtonId) {
            R.id.attitude_source_complementary -> AttitudeSource.COMPLEMENTARY
            R.id.attitude_source_kalman -> AttitudeSource.KALMAN
            else -> AttitudeSource.ROTATION_VECTOR
        }
    }

    /**
     * Renderer chosen in the render-mode selector.
     *
     * @return selected renderer; the scene unless the cube is checked.
     */
    internal fun selectedRenderMode(): RenderMode {
        return if (renderModeGroup?.checkedRadioButtonId == R.id.render_mode_cube) {
            RenderMode.CUBE
        } else {
            RenderMode.SCENE
        }
    }

    /**
     * Receives the location of the device. It must be called on the main thread. The absolute
     * position fields become visible and, when the screen is resumed, the estimator is restarted
     * so that it uses the location.
     *
     * @param location location of the device.
     */
    internal fun onLocationAvailable(location: Location) {
        this.location = location
        render(initialState())
        if (resumed) {
            restartEstimator()
        }
    }

    /**
     * Handles a pose notified by the estimator. It runs on the collector thread: the sample rate
     * is measured, the first pose of the estimator fixes the anchors of the scene, the values to
     * show as text are computed here (where they are consistent with the notified pose) when the
     * text limiter grants it, and a copy of the pose is handed over to the main thread, keeping
     * only the latest update because the sensors run faster than the display.
     *
     * @param estimator estimator that notified the pose. Notifications of an estimator that is
     * no longer the current one are ignored.
     * @param timestamp time of the measurement in nanoseconds, monotonically increasing.
     * @param poseTransformation pose of the device relative to the start (device to start frame,
     * meters). The instance is reused by the estimator, so it is copied.
     */
    internal fun onPoseAvailable(
        estimator: LocalPoseEstimator,
        timestamp: Long,
        poseTransformation: EuclideanTransformation3D
    ) {
        val session = session
        if (session == null || estimator !== session.estimator) {
            return
        }

        session.meter.onSample(timestamp)
        val pose = poseTransformation.deepCopy()
        if (session.anchors == null) {
            // first pose of this estimator: it fixes the scene, once
            session.firstTimestampNanos = timestamp
            session.anchors = SceneAnchors(
                pose,
                computeCubeCenters(pose, displayRotationRadians),
                (pose.translationZ - SceneGeometry.FLOOR_DROP).toFloat()
            )
        }
        if (session.textLimiter.tryAcquire(timestamp)) {
            session.pendingText.set(buildState(session, timestamp, pose))
        }
        uiUpdates.post {
            if (session === this.session) {
                session.pendingText.getAndSet(null)?.let { render(it) }
                session.lastPose = pose
                renderPose(session, pose)
            }
        }
    }

    /**
     * Shows a set of values in the text fields. The latitude, longitude and height fields are
     * only visible when the state has an absolute position, and the position standard deviation
     * field only when the state has one.
     *
     * @param state values to show.
     */
    internal fun render(state: PoseUiState) {
        rollView?.text = getString(R.string.roll_degrees, state.rollDegrees)
        pitchView?.text = getString(R.string.pitch_degrees, state.pitchDegrees)
        yawView?.text = getString(R.string.yaw_degrees, state.yawDegrees)
        xPosView?.text = getString(R.string.x_pos_meters, state.x)
        yPosView?.text = getString(R.string.y_pos_meters, state.y)
        zPosView?.text = getString(R.string.z_pos_meters, state.z)
        renderOptional(latitudeView, R.string.latitude_degrees, state.latitudeDegrees)
        renderOptional(longitudeView, R.string.longitude_degrees, state.longitudeDegrees)
        renderOptional(heightView, R.string.height_meters, state.height)
        stationaryView?.setText(
            if (state.stationary) R.string.stationary_yes else R.string.stationary_no
        )
        renderOptional(
            positionStandardDeviationView,
            R.string.position_standard_deviation_meters,
            state.positionStandardDeviation
        )
        renderMargins(
            positionMarginsView, R.string.position_margins_meters, state.positionMargins
        )
        renderMargins(
            positionEllipseView, R.string.position_ellipse_meters, state.horizontalSemiAxes
        )
        renderMargins(
            attitudeMarginsView, R.string.attitude_margins_degrees, state.attitudeMarginsDegrees
        )
        renderOptional(
            headingAccuracyView, R.string.heading_accuracy_degrees, state.headingAccuracyDegrees
        )
        velocityView?.text = getString(
            R.string.velocity_meters_per_second,
            state.velocityX,
            state.velocityY,
            state.velocityZ,
            state.speed
        )
        val sampleRateHz = state.sampleRateHz
        sampleRateView?.text = if (sampleRateHz != null) {
            getString(R.string.sample_rate_hz, sampleRateHz)
        } else {
            getString(R.string.sample_rate_unknown)
        }
        timeSinceResetView?.text =
            getString(R.string.time_since_reset_seconds, state.secondsSinceReset)
        renderMeasure(state.distance)
    }

    /**
     * Shows the measure region: the buttons enabled for the phase (Start always, Mark end while
     * the segment is open, Clear once it was started), the hint of the step and the figures.
     * Without a readout (no start mark) the figures show `—`.
     *
     * @param readout figures of the segment, or `null` before the start mark.
     */
    private fun renderMeasure(readout: DistanceReadout?) {
        val confidence = session?.estimator?.errorMarginConfidence
            ?: ConfidenceFactor.DEFAULT_CONFIDENCE
        measureTitleView?.text =
            getString(R.string.measure_title, Math.round(confidence * PERCENT))
        measureStartButton?.isEnabled = true
        measureEndButton?.isEnabled = readout != null && !readout.endMarked
        measureClearButton?.isEnabled = readout != null
        measureHintView?.setText(
            when {
                readout == null -> R.string.measure_hint_idle
                !readout.valid -> R.string.measure_invalid
                readout.endMarked -> R.string.measure_hint_ended
                else -> R.string.measure_hint_started
            }
        )
        val shown = readout?.takeIf { it.valid }
        renderDistanceField(
            distanceStraightView, R.string.measure_label_distance_3d, shown?.distance3d
        )
        renderDistanceField(
            distanceHorizontalView, R.string.measure_label_distance_horizontal,
            shown?.distanceHorizontal
        )
        renderDistanceField(pathLengthView, R.string.measure_label_path_length_3d, shown?.pathLength3d)
        renderDistanceField(
            pathLengthHorizontalView, R.string.measure_label_path_length_horizontal,
            shown?.pathLengthHorizontal
        )
        distanceResolvedView?.setText(
            when {
                shown == null -> R.string.measure_resolved_none
                shown.resolved -> R.string.measure_resolved_yes
                else -> R.string.measure_resolved_no
            }
        )
        if (shown != null) {
            distanceDurationView?.text =
                getString(R.string.measure_duration_seconds, shown.durationSeconds)
        } else {
            distanceDurationView?.setText(R.string.measure_duration_none)
        }
    }

    /**
     * Shows one figure of the measure region as `label: value ± margin m`, without the margin
     * when the estimator has no covariance, or `label: —` without a value.
     *
     * @param view view to update.
     * @param label string resource with the name of the figure.
     * @param value value and margin, or `null` for none.
     */
    private fun renderDistanceField(view: AppCompatTextView?, label: Int, value: DistanceValue?) {
        val name = getString(label)
        view?.text = when {
            value == null -> getString(R.string.measure_empty, name)
            value.margin == null -> getString(R.string.measure_value_no_margin, name, value.value)
            else -> getString(R.string.measure_value, name, value.value, value.margin)
        }
    }

    /**
     * Reads the segment from the current estimator and shows it, right after a button was
     * pressed. Main thread only.
     */
    private fun refreshMeasure() {
        val estimator = session?.estimator
        renderMeasure(estimator?.let { readDistance(it, DistanceEstimate()) })
    }

    /**
     * Reads the segment of an estimator into an immutable readout.
     *
     * @param estimator estimator to read.
     * @param scratch instance used to read the estimate, reused between calls by the caller.
     * @return the readout, or `null` when there is no start mark.
     */
    private fun readDistance(
        estimator: LocalPoseEstimator,
        scratch: DistanceEstimate
    ): DistanceReadout? {
        if (!estimator.getDistance(scratch)) {
            return null
        }
        // a distance is a single quantity: the margin uses the factor of one axis
        val factor = estimator.errorMarginFactor
        fun value(kind: DistanceKind) = DistanceValue(
            scratch.getValue(kind),
            scratch.getMargin(kind, factor).takeUnless { it.isNaN() }
        )
        return DistanceReadout(
            endMarked = scratch.isEndMarked,
            valid = scratch.isValid,
            resolved = scratch.isResolved,
            distance3d = value(DistanceKind.DISTANCE_3D),
            distanceHorizontal = value(DistanceKind.DISTANCE_HORIZONTAL),
            pathLength3d = value(DistanceKind.PATH_LENGTH_3D),
            pathLengthHorizontal = value(DistanceKind.PATH_LENGTH_HORIZONTAL),
            durationSeconds = scratch.duration
        )
    }

    /**
     * Shows a group of values that may be missing: the view is hidden when there are none.
     *
     * @param view view to update.
     * @param format string resource with one floating point argument per value.
     * @param values values to show, or `null` to hide the view.
     */
    private fun renderMargins(view: AppCompatTextView?, format: Int, values: List<Double>?) {
        view?.visibility = if (values != null) View.VISIBLE else View.GONE
        if (values != null) {
            view?.text = getString(format, *values.toTypedArray())
        }
    }

    /**
     * Shows a value that may be missing: the view is hidden when there is no value.
     *
     * @param view view to update.
     * @param format string resource with one floating point argument.
     * @param value value to show, or `null` to hide the view.
     */
    private fun renderOptional(view: AppCompatTextView?, format: Int, value: Double?) {
        view?.visibility = if (value != null) View.VISIBLE else View.GONE
        if (value != null) {
            view?.text = getString(format, value)
        }
    }

    /**
     * Values shown before the estimator notifies its first pose: everything at zero, plus the
     * known location, if any.
     *
     * @return values to show.
     */
    private fun initialState(): PoseUiState {
        val location = location
        return PoseUiState(
            latitudeDegrees = location?.latitude,
            longitudeDegrees = location?.longitude,
            height = location?.altitude
        )
    }

    /**
     * Computes the values to show for a pose. Called on the collector thread, within the
     * notification of the estimator, so that the absolute frame, the velocity, the stationary
     * flag and the position standard deviation match the notified pose.
     *
     * The speed is the Euclidean norm of the velocity, `sqrt(vx² + vy² + vz²)`, and the time
     * since reset is the difference between the timestamp of this pose and the timestamp of the
     * first pose of the estimator.
     *
     * @param session run of the estimator that notified the pose.
     * @param timestamp time of the measurement in nanoseconds.
     * @param pose copy of the notified pose.
     * @return values to show.
     */
    private fun buildState(
        session: PoseSession,
        timestamp: Long,
        pose: EuclideanTransformation3D
    ): PoseUiState {
        val estimator = session.estimator

        // the pose uses ENU-style axes; roll, pitch and yaw are given with the NED convention
        val rotation = Quaternion()
        pose.rotation.toQuaternion(rotation)
        ENUtoNEDConverter.convert(rotation, rotation)
        val eulerAngles = DoubleArray(Quaternion.N_ANGLES)
        rotation.toEulerAngles(eulerAngles)

        val translation = pose.translation
        val velocity = DoubleArray(VELOCITY_SIZE)
        estimator.getVelocity(velocity)
        val nedFrame = NEDFrame()
        val absolute = estimator.getNedFrame(nedFrame)

        // margins are NaN-free: the getters return false when there is no filter or no Kalman
        val margins = DoubleArray(MARGINS_SIZE)
        val positionMargins =
            if (estimator.getPositionErrorMargins(margins, PositionFrame.LOCAL_NED)) {
                margins.toList()
            } else {
                null
            }
        val covariance = PositionCovariance()
        val horizontalSemiAxes =
            if (estimator.getPositionCovariance(covariance, PositionFrame.LOCAL_NED)) {
                UncertaintyReadout.horizontalSemiAxes(covariance, estimator.errorMarginFactor2d)
                    ?.toList()
            } else {
                null
            }
        val attitudeMarginsDegrees = if (estimator.getAttitudeErrorMargins(margins)) {
            List(MARGINS_SIZE) { Math.toDegrees(margins[it]) }
        } else {
            null
        }
        return PoseUiState(
            rollDegrees = Math.toDegrees(eulerAngles[0]),
            pitchDegrees = Math.toDegrees(eulerAngles[1]),
            yawDegrees = Math.toDegrees(eulerAngles[2]),
            x = translation[0],
            y = translation[1],
            z = translation[2],
            latitudeDegrees = if (absolute) Math.toDegrees(nedFrame.latitude) else null,
            longitudeDegrees = if (absolute) Math.toDegrees(nedFrame.longitude) else null,
            height = if (absolute) nedFrame.height else null,
            stationary = estimator.isStationary,
            // the estimator gives NaN when it runs without the filter
            positionStandardDeviation = estimator.positionStandardDeviation
                .takeUnless { it.isNaN() },
            positionMargins = positionMargins,
            horizontalSemiAxes = horizontalSemiAxes,
            attitudeMarginsDegrees = attitudeMarginsDegrees,
            distance = readDistance(estimator, session.distanceEstimate),
            // Android reports -1 when it cannot estimate it: hidden instead of shown as -57.3º
            headingAccuracyDegrees = UncertaintyReadout.headingAccuracyDegrees(
                estimator.headingAccuracy
            ),
            // the meter gives NaN until its first window is complete
            sampleRateHz = session.meter.rateHz.takeUnless { it.isNaN() },
            velocityX = velocity[0],
            velocityY = velocity[1],
            velocityZ = velocity[2],
            speed = sqrt(
                velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]
            ),
            secondsSinceReset = (timestamp - session.firstTimestampNanos) / NANOS_PER_SECOND
        )
    }

    /**
     * Draws the scene as seen from a pose with the selected renderer. Main thread only.
     *
     * - Scene: a new [PoseSceneState] with a new camera from [PoseCamera.createCamera] (the camera
     *   of the view matrix `V = D(ρ) · T⁻¹` of the pose) and the anchors of the run is handed to
     *   the scene view, once it has a size.
     * - Cube: a new camera from the same [PoseCamera.createCamera] is handed to the cube view,
     *   once it has a size and a surface. The cube size and position (the main anchor) are set
     *   once per run.
     *
     * In both cases the renderer receives a single new reference, never an object that is
     * modified afterwards.
     *
     * @param session run of the estimator that notified the pose.
     * @param pose copy of the notified pose (device to start frame). It is not modified.
     */
    private fun renderPose(session: PoseSession, pose: EuclideanTransformation3D) {
        val anchors = session.anchors ?: return
        when (selectedRenderMode()) {
            RenderMode.SCENE -> {
                val view = sceneView ?: return
                if (view.width <= 0 || view.height <= 0) {
                    // not laid out yet: the next pose draws it
                    return
                }
                // a new camera per update: once published it belongs to the GL thread
                val camera = PoseCamera.createCamera(
                    pose,
                    displayRotationRadians,
                    view.width,
                    view.height
                )
                val state = PoseSceneState(camera, anchors.cubeCenters, anchors.floorZ)
                sceneState = state
                view.setState(state)
            }

            RenderMode.CUBE -> {
                val view = cubeView ?: return
                if (!session.cubeConfigured) {
                    // the cube of gl-cube spans -1..1 before it is scaled by cubeSize, so its
                    // edge is twice cubeSize
                    view.cubeSize = SceneGeometry.CUBE_SIZE / 2f
                    view.cubePosition = PoseCamera.cubePosition(anchors.mainCube())
                    session.cubeConfigured = true
                }
                if (view.width <= 0 || view.height <= 0) {
                    // not laid out yet: the next pose or the surface notification draws it
                    return
                }
                val camera = PoseCamera.createCamera(
                    pose,
                    displayRotationRadians,
                    view.width,
                    view.height
                )
                cubeCamera = camera
                if (cubeSurfaceReady) {
                    view.camera = camera
                }
            }
        }
    }

    /**
     * Draws again the last pose of the current run, if any, with the selected renderer. Used when
     * the renderer changes or the cube view gets its surface, so that the view does not wait for
     * the next pose.
     */
    private fun renderLastPose() {
        val session = session ?: return
        val pose = session.lastPose ?: return
        renderPose(session, pose)
    }

    /**
     * Called on the main thread when the cube view has a (new) drawing surface: sets the near and
     * far planes of the scene and draws the last pose. Both are lost with the previous surface.
     */
    private fun onCubeSurfaceReady() {
        cubeSurfaceReady = true
        cubeView?.setNearFarPlanes(SceneGeometry.NEAR, SceneGeometry.FAR)
        renderLastPose()
    }

    /**
     * Shows the view of the selected renderer and hides the other one. While the screen is
     * resumed, the GL thread of the shown view is resumed and the one of the hidden view is
     * paused. The estimator is not touched, so the pose goes on.
     */
    private fun applyRenderMode() {
        val scene = selectedRenderMode() == RenderMode.SCENE
        sceneView?.visibility = if (scene) View.VISIBLE else View.GONE
        cubeView?.visibility = if (scene) View.GONE else View.VISIBLE
        if (resumed) {
            if (scene) {
                cubeView?.onPause()
                sceneView?.onResume()
            } else {
                sceneView?.onPause()
                cubeView?.onResume()
            }
        }
        // only the snapshot of the selected renderer is kept
        sceneState = null
        cubeCamera = null
        renderLastPose()
    }

    /**
     * Reads the calibration result stored by the calibration experiment screen and shows the
     * calibration switch only when there is one. A file that cannot be read or is not a valid
     * result counts as no result. When there is none, the switch is also unchecked.
     */
    private fun refreshStoredCalibration() {
        val store = CalibrationResultStore(CalibrationResultStore.defaultFile(filesDir))
        val result = try {
            store.restore()
        } catch (_: IOException) {
            null
        } catch (_: IllegalArgumentException) {
            null
        }
        storedCalibration = result
        useCalibrationSwitch?.visibility = if (result != null) View.VISIBLE else View.GONE
        if (result == null) {
            setCalibrationSwitchChecked(false)
        }
    }

    /**
     * Shows in the status text whether the magnetometer is used, as chosen in its switch.
     */
    private fun showMagnetometerStatus() {
        val used = useMagnetometerSwitch?.isChecked ?: true
        magnetometerStatusView?.setText(
            if (used) R.string.magnetometer_status_on else R.string.magnetometer_status_off
        )
    }

    /**
     * Changes the calibration switch from code, without restarting the estimator.
     *
     * @param checked new state of the switch.
     */
    private fun setCalibrationSwitchChecked(checked: Boolean) {
        updatingCalibrationSwitch = true
        useCalibrationSwitch?.isChecked = checked
        updatingCalibrationSwitch = false
    }

    /**
     * Stops the current estimator, if any, and starts a new one with the selected attitude
     * source, the location known at this moment and, when the calibration switch is on, the
     * stored calibration (set before the start). The pose starts again from the start: the first
     * pose, the anchors, the sample-rate meter and the text limiter belong to the run of the
     * estimator, so new ones are created, and the text fields go back to their initial values.
     *
     * If the stored calibration was solved with other sensor types than the ones the estimator
     * uses, it cannot be applied: the estimator runs without it and the switch is turned off.
     */
    private fun restartEstimator() {
        stopEstimator()

        val estimator = LocalPoseEstimator(
            this,
            initialLocation = location,
            sensorDelay = SensorDelay.FASTEST,
            attitudeSource = selectedAttitudeSource(),
            useMagnetometer = useMagnetometerSwitch?.isChecked ?: true,
            distanceSettings = DistanceSettings(),
            poseAvailableListener = { estimator, timestamp, poseTransformation ->
                onPoseAvailable(estimator, timestamp, poseTransformation)
            }
        )
        // the margins are only computed when asked for, at the rate of the text
        estimator.estimatePositionCovariance = true
        estimator.estimateAttitudeCovariance = true
        val calibration = storedCalibration
        if (calibration != null && useCalibrationSwitch?.isChecked == true) {
            try {
                estimator.calibration = calibration
            } catch (_: IllegalArgumentException) {
                setCalibrationSwitchChecked(false)
                Toast.makeText(this, R.string.calibration_not_applicable, Toast.LENGTH_LONG)
                    .show()
            }
        }
        render(initialState())
        session = PoseSession(estimator)
        estimator.start()
    }

    /**
     * Stops the current estimator, if any, discards the update it has pending and clears what
     * the renderers were showing for it.
     */
    private fun stopEstimator() {
        session?.estimator?.stop()
        session = null
        uiUpdates.cancel()
        sceneState = null
        cubeCamera = null
        sceneView?.setState(null)
    }

    /**
     * Obtains the location of the device: the last known one when there is one, otherwise a new
     * one is requested. Requires the fine location permission.
     */
    @SuppressLint("MissingPermission")
    private fun requestLocation() {
        val service = locationService ?: LocationService(this).also { locationService = it }
        val lastLocation = service.getLastKnownLocation()
        if (lastLocation != null) {
            onLocationAvailable(lastLocation)
        } else {
            // the listener may be called on any thread
            service.getCurrentLocation { currentLocation ->
                runOnUiThread { onLocationAvailable(currentLocation) }
            }
        }
    }

    /**
     * Constants of the screen and the computation of the anchors of its scene.
     */
    companion object {
        /**
         * Number of cubes of the scene: the main one in front of the first pose and one to each
         * side of it.
         */
        internal const val CUBE_COUNT = 3

        /**
         * Horizontal distance from the main cube to each of the two side cubes, in meters.
         */
        internal const val SIDE_CUBE_OFFSET = 1.0

        /**
         * Number of components of a position or of the roll, pitch and yaw margins.
         */
        private const val MARGINS_SIZE = 3

        /**
         * Number of components of a velocity.
         */
        private const val VELOCITY_SIZE = 3

        /**
         * Nanoseconds in one second, to convert timestamps into seconds.
         */
        private const val NANOS_PER_SECOND = 1e9

        /**
         * Factor from a confidence level in [0, 1] to percent.
         */
        private const val PERCENT = 100.0

        /**
         * Smallest length of a horizontal direction that is still normalized, relative to a unit
         * vector. Below it the direction is considered vertical.
         */
        private const val HORIZONTAL_EPSILON = 1e-6

        /**
         * Computes the centres of the cubes of the scene from the first pose `T0 = [R0 | t0]`
         * (device to start frame; the start frame has ENU-style axes with z up).
         *
         * - Main cube: `c = T0 · (0, 0, -d) = t0 - d · R0·ẑ` with `d` =
         *   [SceneGeometry.CUBE_DISTANCE], that is `d` meters along the direction the back of the
         *   device points to ([PoseViewTransform.pointInFront]), so it starts at the centre of
         *   the view.
         * - Side cubes: `c ∓ s · r` with `s` = [SIDE_CUBE_OFFSET], where `r` is the horizontal
         *   unit vector pointing to the right of the viewing direction `f = c - t0`:
         *   `r = f × ẑ / |f × ẑ| = (f_y, -f_x, 0) / hypot(f_x, f_y)`. Being horizontal, it keeps
         *   the side cubes at the height of the main one. When the device looks straight up or
         *   down `f × ẑ` vanishes; then `r` is the horizontal part of the screen's right axis,
         *   which is the first row of the rotation block of the view matrix `D(ρ) · T0⁻¹`
         *   ([PoseViewTransform.viewMatrix]) and is horizontal in that case.
         *
         * @param firstPose first pose notified by the estimator, device to start frame, in
         * meters. It is not modified.
         * @param displayRotationRadians counter-clockwise rotation `ρ` of the display content
         * from its natural orientation, in radians. Only used when the device looks straight up
         * or down.
         * @return new array with the centres in the start frame, in meters, as consecutive
         * (x, y, z) triplets: main cube, cube to the left, cube to the right
         * ([CUBE_COUNT] triplets).
         */
        internal fun computeCubeCenters(
            firstPose: EuclideanTransformation3D,
            displayRotationRadians: Double
        ): FloatArray {
            val main = DoubleArray(PoseViewTransform.POINT_SIZE)
            PoseViewTransform.pointInFront(firstPose, SceneGeometry.CUBE_DISTANCE, main)

            // right of the viewing direction f, in the horizontal plane: f × ẑ = (f_y, -f_x, 0)
            var rightX = main[1] - firstPose.translationY
            var rightY = -(main[0] - firstPose.translationX)
            var norm = hypot(rightX, rightY)
            if (norm < HORIZONTAL_EPSILON * SceneGeometry.CUBE_DISTANCE) {
                // looking straight up or down: use the right axis of the screen, which is the
                // first row of the rotation block of the (column-major) view matrix
                val viewMatrix = FloatArray(PoseViewTransform.MATRIX_SIZE)
                PoseViewTransform.viewMatrix(firstPose, displayRotationRadians, viewMatrix)
                rightX = viewMatrix[0].toDouble()
                rightY = viewMatrix[PoseViewTransform.MATRIX_SIZE / 4].toDouble()
                norm = hypot(rightX, rightY)
            }
            if (norm < HORIZONTAL_EPSILON) {
                // unreachable with a valid rotation; keeps the division defined
                rightX = 1.0
                rightY = 0.0
                norm = 1.0
            }
            val offsetX = SIDE_CUBE_OFFSET * rightX / norm
            val offsetY = SIDE_CUBE_OFFSET * rightY / norm

            return floatArrayOf(
                main[0].toFloat(), main[1].toFloat(), main[2].toFloat(),
                (main[0] - offsetX).toFloat(), (main[1] - offsetY).toFloat(), main[2].toFloat(),
                (main[0] + offsetX).toFloat(), (main[1] + offsetY).toFloat(), main[2].toFloat()
            )
        }
    }

    /**
     * Renderer of the scene region.
     */
    internal enum class RenderMode {
        /** [PoseSceneView]: a floor grid and three reference cubes. */
        SCENE,

        /** `CubeTextureView`: a single cube. */
        CUBE
    }

    /**
     * Values shown by the text fields.
     *
     * @property rollDegrees roll angle in degrees.
     * @property pitchDegrees pitch angle in degrees.
     * @property yawDegrees yaw angle in degrees, relative to the heading at the start.
     * @property x displacement from the start along the x axis of the start frame, in meters.
     * @property y displacement from the start along the y axis of the start frame, in meters.
     * @property z displacement from the start along the z (up) axis of the start frame, in
     * meters.
     * @property latitudeDegrees latitude in degrees, or `null` when no location is available.
     * @property longitudeDegrees longitude in degrees, or `null` when no location is available.
     * @property height height in meters, or `null` when no location is available.
     * @property stationary `true` when the estimator detected the device at rest at this pose,
     * which is when it applies zero-velocity updates.
     * @property positionStandardDeviation standard deviation of the position error estimated by
     * the filter of the estimator (root sum square of the three axes), in meters, or `null` when
     * there is none: before the first pose, or when the estimator runs without the filter.
     * @property positionMargins 95% error margins of the position along north, east and down of
     * the start frame, in meters, or `null` when the estimator has none (no filter).
     * @property horizontalSemiAxes semi-major and semi-minor axis of the 95% horizontal error
     * ellipse, in meters, or `null` when there is none.
     * @property attitudeMarginsDegrees 95% error margins of roll, pitch and yaw, in degrees, or
     * `null` when the attitude source is not the Kalman one (it has the only attitude covariance).
     * @property headingAccuracyDegrees heading accuracy reported by Android with the rotation
     * vector source, in degrees, or `null` when there is none.
     * @property sampleRateHz rate at which the estimator notifies poses, in Hz, measured over the
     * last complete second, or `null` while the first second is not complete.
     * @property velocityX velocity along the x axis of the start frame, in m/s.
     * @property velocityY velocity along the y axis of the start frame, in m/s.
     * @property velocityZ velocity along the z (up) axis of the start frame, in m/s.
     * @property speed norm of the velocity, in m/s.
     * @property secondsSinceReset time elapsed since the first pose of the current estimator,
     * that is since the pose was last reset, in seconds.
     * @property distance figures of the measured segment, or `null` before its start mark.
     */
    internal data class PoseUiState(
        val rollDegrees: Double = 0.0,
        val pitchDegrees: Double = 0.0,
        val yawDegrees: Double = 0.0,
        val x: Double = 0.0,
        val y: Double = 0.0,
        val z: Double = 0.0,
        val latitudeDegrees: Double? = null,
        val longitudeDegrees: Double? = null,
        val height: Double? = null,
        val stationary: Boolean = false,
        val positionStandardDeviation: Double? = null,
        val positionMargins: List<Double>? = null,
        val horizontalSemiAxes: List<Double>? = null,
        val attitudeMarginsDegrees: List<Double>? = null,
        val headingAccuracyDegrees: Double? = null,
        val sampleRateHz: Double? = null,
        val velocityX: Double = 0.0,
        val velocityY: Double = 0.0,
        val velocityZ: Double = 0.0,
        val speed: Double = 0.0,
        val secondsSinceReset: Double = 0.0,
        val distance: DistanceReadout? = null
    )

    /**
     * Value of one figure of a measured segment.
     *
     * @property value value, in meters.
     * @property margin error margin `k·σ` at the confidence of the estimator, in meters, or `null`
     * when the estimator has no covariance.
     */
    internal data class DistanceValue(val value: Double, val margin: Double?)

    /**
     * Figures of the measured segment, as read from the estimator.
     *
     * @property endMarked `true` once the end point has been marked.
     * @property valid `false` after a filter fault: the figures cannot be trusted.
     * @property resolved `true` when the straight-line distance is distinguishable from zero.
     * @property distance3d straight-line distance in 3D.
     * @property distanceHorizontal straight-line distance on the horizontal plane.
     * @property pathLength3d length of the path in 3D.
     * @property pathLengthHorizontal length of the path on the horizontal plane.
     * @property durationSeconds time from the start mark to the end mark (or to the last sample
     * while the end is not marked), in seconds.
     */
    internal data class DistanceReadout(
        val endMarked: Boolean,
        val valid: Boolean,
        val resolved: Boolean,
        val distance3d: DistanceValue,
        val distanceHorizontal: DistanceValue,
        val pathLength3d: DistanceValue,
        val pathLengthHorizontal: DistanceValue,
        val durationSeconds: Double
    )

    /**
     * Anchors of the scene, fixed by the first pose of an estimator. Immutable: nothing is
     * modified after construction, so it is shared between the collector and the main thread.
     *
     * The first pose is used as it comes: the attitude sources initialise from their first sample
     * (tilt from the accelerometer, heading from the magnetometer or the rotation vector), so it
     * is settled up to the noise of one sample. If the device is being accelerated at that moment
     * the tilt is wrong and the scene is anchored off; the reset button anchors it again.
     *
     * @property firstPose first pose `T0` notified by the estimator (device to start frame).
     * @property cubeCenters centres of the cubes in the start frame, in meters, as (x, y, z)
     * triplets with the main cube first (see [computeCubeCenters]).
     * @property floorZ height of the floor grid in the start frame, in meters:
     * `T0.z - SceneGeometry.FLOOR_DROP`.
     */
    private class SceneAnchors(
        val firstPose: EuclideanTransformation3D,
        val cubeCenters: FloatArray,
        val floorZ: Float
    ) {
        /**
         * Centre of the main cube, the anchor of the single cube of the cube view.
         *
         * @return new array with its x, y, z coordinates in the start frame, in meters.
         */
        fun mainCube(): DoubleArray = doubleArrayOf(
            cubeCenters[0].toDouble(),
            cubeCenters[1].toDouble(),
            cubeCenters[2].toDouble()
        )
    }

    /**
     * One run of an estimator, from its start until it is replaced, with everything that must
     * start afresh with it. A new instance is created per start, which is what resets the first
     * pose, the sample-rate meter and the text limiter, and makes a late notification of a
     * replaced estimator harmless.
     *
     * @property estimator estimator of this run.
     */
    private class PoseSession(val estimator: LocalPoseEstimator) {

        /**
         * Measures the rate of the notified poses. Collector thread only (its rate may be read
         * from any thread).
         */
        val meter = SampleRateMeter()

        /**
         * Grants the computation of the text values at most every
         * [RateLimiter.TEXT_INTERVAL_NANOS]. Collector thread only.
         */
        val textLimiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

        /**
         * Instance reused to read the distance of the segment, so that building the text values
         * does not allocate one per update. Collector thread only.
         */
        val distanceEstimate = DistanceEstimate()

        /**
         * Text values computed on the collector thread and not shown yet. The main thread takes
         * them on its next coalesced update, so a granted set is never lost when updates are
         * coalesced.
         */
        val pendingText = AtomicReference<PoseUiState?>(null)

        /**
         * Timestamp of the first pose of the run, in nanoseconds: the origin of the time since
         * reset. Collector thread only.
         */
        var firstTimestampNanos = 0L

        /**
         * Anchors fixed by the first pose of the run, or `null` until it arrives. Written once on
         * the collector thread and read on the main thread.
         */
        @Volatile
        var anchors: SceneAnchors? = null

        /**
         * Last pose handed to the main thread, or `null` when there is none. Main thread only.
         */
        var lastPose: EuclideanTransformation3D? = null

        /**
         * `true` once the size and the position of the cube of the cube view have been set for
         * this run. Main thread only.
         */
        var cubeConfigured = false
    }
}
