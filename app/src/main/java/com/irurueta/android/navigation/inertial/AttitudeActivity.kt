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

import android.os.Bundle
import android.view.View
import android.widget.RadioGroup
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.appcompat.widget.AppCompatTextView
import androidx.appcompat.widget.SwitchCompat
import com.irurueta.android.gl.cube.CubeRenderer
import com.irurueta.android.gl.cube.CubeTextureView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.estimators.attitude.AttitudeEstimator
import com.irurueta.android.navigation.inertial.estimators.attitude.ComplementaryAttitudeEstimator
import com.irurueta.android.navigation.inertial.estimators.attitude.KalmanAbsoluteAttitudeEstimator
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.geometry.PinholeCamera
import com.irurueta.geometry.PinholeCameraIntrinsicParameters
import com.irurueta.geometry.Point3D
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import java.io.IOException
import java.util.concurrent.atomic.AtomicReference

/**
 * Screen showing the 3DoF attitude (orientation) of the device as a rotating cube, plus the
 * attitude and diagnostics as text. It is the only attitude screen of the app: the estimator is
 * chosen on screen instead of having one screen per estimator.
 *
 * Screen › regions:
 *
 * - cube: `CubeTextureView` draws a cube that rotates against the device, so it looks fixed in
 *   the world while the device turns,
 * - diagnostics region: roll, pitch and yaw (degrees, NED convention), the heading accuracy
 *   reported by Android (degrees; only with the rotation-vector source and when Android gives
 *   one), the sample rate (Hz) and the angle between the shown attitude and the Android rotation
 *   vector (degrees; only with a fused source),
 * - controls region: the source selector and the calibration switch (only visible when the
 *   calibration experiment screen has stored a result). Choosing a source or toggling the
 *   calibration stops the estimators and starts new ones.
 *
 * ## Sources
 *
 * - [Source.ROTATION_VECTOR] (default): [AttitudeEstimator] with
 *   [AttitudeSensorType.ABSOLUTE_ATTITUDE], that is the attitude Android fuses itself,
 * - [Source.COMPLEMENTARY]: [ComplementaryAttitudeEstimator],
 * - [Source.KALMAN]: [KalmanAbsoluteAttitudeEstimator].
 *
 * All of them run with [SensorDelay.GAME] and their default settings. With a fused source
 * (complementary or Kalman) a second [AttitudeEstimator] runs at the same time as a reference,
 * and the screen shows the angle `θ = 2·acos(|q̂_selected · q̂_reference|)` between both
 * attitudes ([AttitudeDiagnostics.angleBetweenRadians]). The Android rotation vector is not
 * ground truth: the angle says how far the library is from Android, not which one is right.
 *
 * ## Magnetometer
 *
 * The "use magnetometer" switch (default on, persisted in [SampleOptions]) chooses whether the
 * heading is steered by the magnetometer. When it is off the rotation-vector source and the
 * reference use the game rotation vector ([AttitudeSensorType.RELATIVE_ATTITUDE]), the
 * complementary filter runs in `TILT_ONLY` mode and the Kalman filter with
 * `useMagnetometer = false`. Both headings then have unrelated arbitrary origins, so only the tilt is
 * compared ([AttitudeDiagnostics.tiltAngleBetweenRadians]) and the field is labelled as the tilt
 * difference to the game rotation vector.
 *
 * ## Calibration
 *
 * When the calibration switch is on, the stored [CalibrationResult] is set on the fused estimator
 * before it starts, so its raw samples are corrected with the library calibration instead of the
 * bias reported by Android. The Android rotation vector is computed by Android from its own
 * sensor compensation and cannot take a calibration, so the switch is disabled while that source
 * is selected, and the reference estimator is never calibrated.
 *
 * ## Frames and cube rotation
 *
 * The estimators report the attitude as a body-to-navigation quaternion `q` in NED coordinates.
 * The rotation given to the cube is `d(ρ) ⊗ C(q⁻¹)` (see [computeCubeRotation]): the inverse
 * turns the cube against the device, `C` changes from the NED axes of the library to the
 * ENU-style axes of OpenGL, and `d(ρ)` compensates the rotation `ρ` of the display content.
 *
 * ## Threading
 *
 * The estimators notify on their sensor collector threads (one for the selected estimator and
 * another one for the reference). There the attitude is copied into a new [Quaternion], the
 * sample rate is measured and, at most every [RateLimiter.TEXT_INTERVAL_NANOS], the values of the
 * text fields are computed. The copy is handed to the main thread through a [UiThreadCoalescer],
 * which keeps only the latest one. On the main thread every coalesced update computes the cube
 * rotation in a **new** [Quaternion] and assigns it to the cube view as its last step. The
 * renderer therefore only ever holds an instance that nobody modifies afterwards, so no frame is
 * drawn with a partially updated rotation; the text is only set when a new set of values is
 * pending, about 10 times per second.
 */
class AttitudeActivity : AppCompatActivity() {

    /**
     * Estimator of the selected source currently in use ([AttitudeEstimator],
     * [ComplementaryAttitudeEstimator] or [KalmanAbsoluteAttitudeEstimator]), or `null` while the
     * screen is not resumed.
     */
    internal val attitudeEstimator: Any?
        get() = session?.estimator

    /**
     * Estimator of the Android rotation vector that runs as the reference of a fused source, or
     * `null` when the selected source is the rotation vector itself or the screen is not resumed.
     */
    internal val referenceEstimator: AttitudeEstimator?
        get() = session?.reference

    /**
     * Rotation last handed to the cube view, or `null` when the current estimator has not
     * notified an attitude yet. The instance is never modified after being handed over. Main
     * thread only.
     */
    internal var cubeRotation: Quaternion? = null
        private set

    /**
     * Calibration result stored by the calibration experiment screen, read when the screen is
     * resumed, or `null` when nothing (or nothing readable) is stored.
     */
    internal var storedCalibration: CalibrationResult? = null
        private set

    /**
     * Estimators in use together with what belongs to their run (sample-rate meter, text
     * limiter, latest reference attitude), or `null` while the screen is not resumed. It is
     * replaced as a whole on every start, and read from the collector threads to discard
     * notifications of replaced estimators.
     */
    @Volatile
    private var session: AttitudeSession? = null

    /**
     * Coalesces the UI updates posted from the sensor collector thread, so that only the most
     * recent attitude is rendered on the UI thread.
     */
    private val uiUpdates = UiThreadCoalescer()

    /**
     * View that renders the cube rotated with the estimated attitude.
     */
    private var cubeView: CubeTextureView? = null

    /**
     * Text field that shows the roll angle, in degrees.
     */
    private var rollView: AppCompatTextView? = null

    /**
     * Text field that shows the pitch angle, in degrees.
     */
    private var pitchView: AppCompatTextView? = null

    /**
     * Text field that shows the yaw angle, in degrees.
     */
    private var yawView: AppCompatTextView? = null

    /**
     * Text field that shows the heading accuracy reported by Android, in degrees.
     */
    private var headingAccuracyView: AppCompatTextView? = null

    /**
     * Text field that shows the rate at which attitudes are notified, in Hz.
     */
    private var sampleRateView: AppCompatTextView? = null

    /**
     * Text field that shows the angle between the shown attitude and the Android rotation
     * vector, in degrees.
     */
    private var angleToRotationVectorView: AppCompatTextView? = null

    /**
     * Group of radio buttons that selects the source of the attitude.
     */
    private var sourceGroup: RadioGroup? = null

    /**
     * Switch that applies the stored calibration to the fused estimator. Hidden when nothing is
     * stored and disabled while the rotation-vector source is selected.
     */
    private var useCalibrationSwitch: SwitchCompat? = null

    /**
     * Switch that selects whether the magnetometer steers the heading. Persisted in
     * [SampleOptions]. When it is off the Android reference is the game rotation vector
     * ([AttitudeSensorType.RELATIVE_ATTITUDE]) instead of the rotation vector.
     */
    private var useMagnetometerSwitch: SwitchCompat? = null

    /** `true` between `onResume` and `onPause`, which is when the estimators run. */
    private var resumed = false

    /**
     * `true` while the calibration switch is changed from code, so that its listener does not
     * restart the estimators.
     */
    private var updatingCalibrationSwitch = false

    /**
     * Inflates the layout, hides the status and navigation bars (immersive, see
     * [SystemBarInsets.hideSystemBars]; a swipe from an edge shows them for a moment), pads the
     * content by the remaining insets (a display cutout) so that nothing covers the diagnostics
     * and the controls, binds the views and connects the controls.
     *
     * @param savedInstanceState previously saved state, or `null` when the activity is created
     * for the first time.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        setContentView(R.layout.activity_attitude)
        SystemBarInsets.apply(this)
        SystemBarInsets.hideSystemBars(this)
        cubeView = findViewById(R.id.cube)
        rollView = findViewById(R.id.roll)
        pitchView = findViewById(R.id.pitch)
        yawView = findViewById(R.id.yaw)
        headingAccuracyView = findViewById(R.id.heading_accuracy)
        sampleRateView = findViewById(R.id.sample_rate)
        angleToRotationVectorView = findViewById(R.id.angle_to_rotation_vector)
        sourceGroup = findViewById(R.id.attitude_source)
        useCalibrationSwitch = findViewById(R.id.use_calibration)
        useMagnetometerSwitch = findViewById(R.id.use_magnetometer)

        // set before the listener is attached, so that reading it does not store it again
        useMagnetometerSwitch?.isChecked = SampleOptions.useMagnetometer(this)

        render(initialState())

        sourceGroup?.setOnCheckedChangeListener { _, _ ->
            updateCalibrationSwitchEnabled()
            if (resumed) {
                restartEstimator()
            } else {
                render(initialState())
            }
        }
        useMagnetometerSwitch?.setOnCheckedChangeListener { _, checked ->
            SampleOptions.setUseMagnetometer(this, checked)
            if (resumed) {
                restartEstimator()
            } else {
                render(initialState())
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
    }

    /**
     * Reads the stored calibration, resumes the renderer and starts the estimator of the
     * selected source.
     */
    override fun onResume() {
        super.onResume()
        refreshStoredCalibration()
        resumed = true
        cubeView?.onResume()
        restartEstimator()
    }

    /**
     * Stops the estimators and pauses the renderer.
     */
    override fun onPause() {
        super.onPause()
        resumed = false
        stopEstimator()
        cubeView?.onPause()
    }

    /**
     * Source of the attitude chosen in the selector.
     *
     * @return selected source; the rotation vector unless another one is checked.
     */
    internal fun selectedSource(): Source {
        return when (sourceGroup?.checkedRadioButtonId) {
            R.id.attitude_source_complementary -> Source.COMPLEMENTARY
            R.id.attitude_source_kalman -> Source.KALMAN
            else -> Source.ROTATION_VECTOR
        }
    }

    /**
     * Handles an attitude notified by the estimator of the selected source. It runs on the
     * collector thread: the sample rate is measured, the attitude is copied into a new
     * [Quaternion], the values to show as text are computed when the text limiter grants it, and
     * the copy is handed over to the main thread, keeping only the latest update because the
     * sensors run faster than the display.
     *
     * @param estimator estimator that notified the attitude. Notifications of an estimator that
     * is no longer the current one are ignored.
     * @param timestamp time of the measurement in nanoseconds, monotonically increasing.
     * @param attitude attitude of the device, body to navigation in NED coordinates. The instance
     * is reused by the estimator, so it is copied.
     * @param headingAccuracy heading accuracy reported by Android, in radians, or `null` when
     * there is none (always the case with a fused source).
     */
    internal fun onAttitudeAvailable(
        estimator: Any,
        timestamp: Long,
        attitude: Quaternion,
        headingAccuracy: Float? = null
    ) {
        val session = session
        if (session == null || estimator !== session.estimator) {
            return
        }

        session.meter.onSample(timestamp)
        val copy = Quaternion(attitude)
        if (session.textLimiter.tryAcquire(timestamp)) {
            session.pendingText.set(buildState(session, copy, headingAccuracy))
        }
        uiUpdates.post {
            if (session === this.session) {
                session.pendingText.getAndSet(null)?.let { render(it) }
                renderCube(copy)
            }
        }
    }

    /**
     * Handles an attitude notified by the reference estimator (Android rotation vector) that
     * runs next to a fused source. It runs on the collector thread of that estimator: a copy of
     * the attitude is published for the selected estimator to compare against.
     *
     * @param estimator estimator that notified the attitude. Notifications of an estimator that
     * is no longer the current reference are ignored.
     * @param attitude attitude of the device, body to navigation in NED coordinates. The instance
     * is reused by the estimator, so it is copied.
     */
    internal fun onReferenceAttitudeAvailable(estimator: AttitudeEstimator, attitude: Quaternion) {
        val session = session
        if (session == null || estimator !== session.reference) {
            return
        }
        // a new instance per notification: once published it is never modified
        session.referenceAttitude = Quaternion(attitude)
    }

    /**
     * Shows a set of values in the text fields. Roll, pitch and yaw show their 95% margin when the
     * state has one. The heading accuracy field is only visible when
     * the state has one, and the field of the angle to the rotation vector only when the state
     * is the one of a fused source.
     *
     * @param state values to show.
     */
    internal fun render(state: AttitudeUiState) {
        val margins = state.marginsDegrees
        if (margins != null) {
            rollView?.text = getString(R.string.roll_degrees_margin, state.rollDegrees, margins[0])
            pitchView?.text =
                getString(R.string.pitch_degrees_margin, state.pitchDegrees, margins[1])
            yawView?.text = getString(R.string.yaw_degrees_margin, state.yawDegrees, margins[2])
        } else {
            rollView?.text = getString(R.string.roll_degrees, state.rollDegrees)
            pitchView?.text = getString(R.string.pitch_degrees, state.pitchDegrees)
            yawView?.text = getString(R.string.yaw_degrees, state.yawDegrees)
        }

        val headingAccuracyDegrees = state.headingAccuracyDegrees
        headingAccuracyView?.visibility =
            if (headingAccuracyDegrees != null) View.VISIBLE else View.GONE
        if (headingAccuracyDegrees != null) {
            headingAccuracyView?.text =
                getString(R.string.heading_accuracy_degrees, headingAccuracyDegrees)
        }

        val sampleRateHz = state.sampleRateHz
        sampleRateView?.text = if (sampleRateHz != null) {
            getString(R.string.sample_rate_hz, sampleRateHz)
        } else {
            getString(R.string.sample_rate_unknown)
        }

        angleToRotationVectorView?.visibility = if (state.fused) View.VISIBLE else View.GONE
        val angleDegrees = state.angleToRotationVectorDegrees
        val game = !magnetometerUsed()
        angleToRotationVectorView?.text = if (angleDegrees != null) {
            getString(
                if (game) {
                    R.string.angle_to_game_rotation_vector_degrees
                } else {
                    R.string.angle_to_rotation_vector_degrees
                },
                angleDegrees
            )
        } else {
            getString(
                if (game) {
                    R.string.angle_to_game_rotation_vector_unknown
                } else {
                    R.string.angle_to_rotation_vector_unknown
                }
            )
        }
    }

    /**
     * Whether the magnetometer is used, as chosen in its switch.
     *
     * @return `true` (default) when the magnetometer steers the heading.
     */
    internal fun magnetometerUsed(): Boolean = useMagnetometerSwitch?.isChecked ?: true

    /**
     * Values shown before the estimator notifies its first attitude: everything at zero or
     * unknown, with the field of the angle to the rotation vector shown for a fused source.
     *
     * @return values to show.
     */
    private fun initialState(): AttitudeUiState =
        AttitudeUiState(fused = selectedSource() != Source.ROTATION_VECTOR)

    /**
     * Computes the values to show for an attitude. Called on the collector thread of the selected
     * estimator.
     *
     * Roll, pitch and yaw are the Euler angles of the attitude in NED coordinates. With a fused
     * source the angle to the rotation vector is `θ = 2·acos(|q̂ · q̂_ref|)`, where `q_ref` is
     * the latest attitude published by the reference estimator; both estimators sample different
     * sensors on different threads, so the two attitudes are up to one sample period apart.
     *
     * @param session run of the estimator that notified the attitude.
     * @param attitude copy of the notified attitude. It is not modified.
     * @param headingAccuracy heading accuracy in radians, or `null` when there is none.
     * @return values to show.
     */
    private fun buildState(
        session: AttitudeSession,
        attitude: Quaternion,
        headingAccuracy: Float?
    ): AttitudeUiState {
        val eulerAngles = DoubleArray(Quaternion.N_ANGLES)
        attitude.toEulerAngles(eulerAngles)

        val fused = session.reference != null
        val referenceAttitude = session.referenceAttitude

        // only the Kalman filter has an attitude covariance; the margins are computed on request
        val kalman = session.estimator as? KalmanAbsoluteAttitudeEstimator
        val margins = DoubleArray(Quaternion.N_ANGLES)
        val marginsDegrees = if (kalman != null && kalman.getEulerAnglesErrorMargins(margins)) {
            List(Quaternion.N_ANGLES) { Math.toDegrees(margins[it]) }
        } else {
            null
        }
        val angleDegrees = if (fused && referenceAttitude != null) {
            // without magnetometer both headings have unrelated arbitrary origins, so only the
            // tilt is compared; NaN when either quaternion is not an attitude: shown as unknown
            val angle = if (session.tiltOnly) {
                AttitudeDiagnostics.tiltAngleBetweenRadians(attitude, referenceAttitude)
            } else {
                AttitudeDiagnostics.angleBetweenRadians(attitude, referenceAttitude)
            }
            Math.toDegrees(angle).takeUnless { it.isNaN() }
        } else {
            null
        }
        return AttitudeUiState(
            rollDegrees = Math.toDegrees(eulerAngles[0]),
            pitchDegrees = Math.toDegrees(eulerAngles[1]),
            yawDegrees = Math.toDegrees(eulerAngles[2]),
            // Android reports -1 when it cannot estimate it: hidden instead of shown as -57.3º
            headingAccuracyDegrees = UncertaintyReadout.headingAccuracyDegrees(headingAccuracy),
            marginsDegrees = marginsDegrees,
            // the meter gives NaN until its first window is complete
            sampleRateHz = session.meter.rateHz.takeUnless { it.isNaN() },
            fused = fused,
            angleToRotationVectorDegrees = angleDegrees
        )
    }

    /**
     * Rotates the cube with an attitude. Main thread only. The rotation is computed in a new
     * instance ([computeCubeRotation]) and only then handed to the cube view, as a single
     * reference that is not modified afterwards.
     *
     * The display rotation is read on every update because turning the device upside down
     * between both landscape orientations does not recreate the screen.
     *
     * @param attitude copy of the notified attitude. It is not modified.
     */
    private fun renderCube(attitude: Quaternion) {
        val rotation = computeCubeRotation(
            attitude,
            DisplayRotation.radians(this)
        )
        cubeRotation = rotation
        cubeView?.cubeRotation = rotation
    }

    /**
     * Called on the main thread when the cube view has a (new) drawing surface: sets the size of
     * the cube and the camera that looks at it, which need the size of the surface.
     */
    private fun onCubeSurfaceReady() {
        val view = cubeView ?: return
        view.cubeSize = CUBE_SIZE_FACTOR * CubeRenderer.DEFAULT_CUBE_SIZE
        view.camera = createCamera(view.width, view.height)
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
        updateCalibrationSwitchEnabled()
    }

    /**
     * Enables the calibration switch only for the fused sources: the Android rotation vector
     * cannot take a calibration. For that source the switch is also turned off, so that it never
     * shows on while no calibration is applied.
     */
    private fun updateCalibrationSwitchEnabled() {
        val applicable = selectedSource() != Source.ROTATION_VECTOR
        useCalibrationSwitch?.isEnabled = applicable
        if (!applicable) {
            // a disabled switch left on would claim a calibration that is not applied
            setCalibrationSwitchChecked(false)
        }
    }

    /**
     * Changes the calibration switch from code, without restarting the estimators.
     *
     * @param checked new state of the switch.
     */
    private fun setCalibrationSwitchChecked(checked: Boolean) {
        updatingCalibrationSwitch = true
        useCalibrationSwitch?.isChecked = checked
        updatingCalibrationSwitch = false
    }

    /**
     * Stops the current estimators, if any, and starts the one of the selected source, plus the
     * reference estimator when the source is a fused one. When the calibration switch is on, the
     * stored calibration is set on the fused estimator before it starts. The sample-rate meter,
     * the text limiter and the latest reference attitude belong to the run, so new ones are
     * created, and the text fields go back to their initial values.
     *
     * If the stored calibration was solved with other sensor types than the ones the estimator
     * uses, it cannot be applied: the estimator runs without it and the switch is turned off.
     */
    private fun restartEstimator() {
        stopEstimator()

        val calibration = storedCalibration.takeIf { useCalibrationSwitch?.isChecked == true }
        val newSession = when (selectedSource()) {
            Source.ROTATION_VECTOR -> {
                val estimator = createRotationVectorEstimator(::onAttitudeAvailable)
                AttitudeSession(estimator, null, { estimator.start() }, { estimator.stop() })
            }

            Source.COMPLEMENTARY -> {
                val estimator = ComplementaryAttitudeEstimator(
                    this,
                    sensorDelay = SensorDelay.GAME,
                    mode = if (magnetometerUsed()) {
                        ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
                    } else {
                        ComplementaryAttitudeProcessor.Mode.TILT_ONLY
                    },
                    attitudeAvailableListener = { estimator, attitude, timestamp, _, _, _, _ ->
                        onAttitudeAvailable(estimator, timestamp, attitude)
                    }
                )
                applyCalibration(calibration) { estimator.calibration = it }
                AttitudeSession(
                    estimator,
                    createReferenceEstimator(),
                    { estimator.start() },
                    { estimator.stop() },
                    tiltOnly = !magnetometerUsed()
                )
            }

            Source.KALMAN -> {
                val estimator = KalmanAbsoluteAttitudeEstimator(
                    this,
                    sensorDelay = SensorDelay.GAME,
                    useMagnetometer = magnetometerUsed(),
                    estimateCovariances = true,
                    attitudeAvailableListener = { estimator, attitude, timestamp,
                        _, _, _, _, _, _, _, _ ->
                        onAttitudeAvailable(estimator, timestamp, attitude)
                    }
                )
                applyCalibration(calibration) { estimator.calibration = it }
                AttitudeSession(
                    estimator,
                    createReferenceEstimator(),
                    { estimator.start() },
                    { estimator.stop() },
                    tiltOnly = !magnetometerUsed()
                )
            }
        }

        render(initialState())
        session = newSession
        // the reference first, so that its attitude is available as early as possible
        newSession.reference?.start()
        newSession.startEstimator()
    }

    /**
     * Sets the stored calibration on a fused estimator that has not started yet. If the estimator
     * rejects it (it was solved with other sensor types), the estimator stays uncalibrated and
     * the calibration switch is turned off.
     *
     * @param calibration calibration to apply, or `null` to apply none.
     * @param setter sets the calibration on the estimator; it may throw
     * [IllegalArgumentException].
     */
    private fun applyCalibration(
        calibration: CalibrationResult?,
        setter: (CalibrationResult) -> Unit
    ) {
        if (calibration == null) {
            return
        }
        try {
            setter(calibration)
        } catch (_: IllegalArgumentException) {
            setCalibrationSwitchChecked(false)
            Toast.makeText(this, R.string.calibration_not_applicable, Toast.LENGTH_LONG).show()
        }
    }

    /**
     * Creates the estimator of the Android rotation vector, used both as a source and as the
     * reference of the fused sources.
     *
     * @param listener receives the estimator, the timestamp in nanoseconds, the attitude (reused
     * by the estimator) and the heading accuracy in radians, if any, on the collector thread.
     * @return new estimator, not started.
     */
    private fun createRotationVectorEstimator(
        listener: (AttitudeEstimator, Long, Quaternion, Float?) -> Unit
    ): AttitudeEstimator = AttitudeEstimator(
        this,
        sensorDelay = SensorDelay.GAME,
        attitudeSensorType = if (magnetometerUsed()) {
            AttitudeSensorType.ABSOLUTE_ATTITUDE
        } else {
            AttitudeSensorType.RELATIVE_ATTITUDE
        },
        attitudeAvailableListener = { estimator, attitude, timestamp, headingAccuracy,
            _, _, _, _ ->
            listener(estimator, timestamp, attitude, headingAccuracy)
        }
    )

    /**
     * Creates the estimator of the Android rotation vector that runs as the reference of a fused
     * source.
     *
     * @return new estimator, not started.
     */
    private fun createReferenceEstimator(): AttitudeEstimator =
        createRotationVectorEstimator { estimator, _, attitude, _ ->
            onReferenceAttitudeAvailable(estimator, attitude)
        }

    /**
     * Stops the current estimators, if any, and discards the update they have pending. The cube
     * keeps the last rotation it was given.
     */
    private fun stopEstimator() {
        val session = session
        this.session = null
        session?.stopEstimator?.invoke()
        session?.reference?.stop()
        uiUpdates.cancel()
        cubeRotation = null
    }

    /**
     * Constants of the screen, the computation of the cube rotation and the camera of the cube.
     */
    companion object {
        /**
         * Size of the cube relative to the default size of the cube renderer.
         */
        private const val CUBE_SIZE_FACTOR = 0.5f

        /**
         * Horizontal focal length of the camera that looks at the cube, in pixels.
         */
        private const val HORIZONTAL_FOCAL_LENGTH = 2065.920810699463

        /**
         * Vertical focal length of the camera that looks at the cube, in pixels.
         */
        private const val VERTICAL_FOCAL_LENGTH = 2125.98623752594

        /**
         * Divisor that halves the size of the view, to place the principal point at its centre.
         */
        private const val HALF_DIVISOR = 2.0

        /**
         * Computes the rotation of the cube for an attitude, in a new instance.
         *
         * With `q` the attitude reported by the estimators (body to navigation, NED axes) and
         * `ρ` the counter-clockwise rotation of the display content from its natural orientation:
         *
         * ```
         * r = d(ρ) ⊗ C(q⁻¹)
         * ```
         *
         * 1. `q⁻¹`: the attitude is the orientation of the device, which is the point of view.
         *    For the cube to look fixed in the world it must turn the opposite way.
         * 2. `C(·)`: change between the NED axes of the library and the ENU-style axes used by
         *    OpenGL, `R_enu = C · R_ned · C` with `C` swapping x and y and negating z
         *    ([ENUtoNEDConverter.convert]).
         * 3. `d(ρ)`: rotation of `ρ` about the z axis of the screen, multiplied on the left
         *    because it is applied after the cube has been rotated, so the cube is drawn upright
         *    for the current orientation of the display.
         *
         * @param attitude attitude of the device, body to navigation in NED coordinates. It is
         * not modified.
         * @param displayRotationRadians counter-clockwise rotation `ρ` of the display content
         * from its natural orientation, in radians.
         * @return new quaternion with the rotation of the cube.
         */
        internal fun computeCubeRotation(
            attitude: Quaternion,
            displayRotationRadians: Double
        ): Quaternion {
            val rotation = Quaternion(attitude)
            rotation.inverse()
            ENUtoNEDConverter.convert(rotation, rotation)

            val displayOrientation = Quaternion()
            displayOrientation.setFromEulerAngles(0.0, 0.0, displayRotationRadians)
            Quaternion.product(displayOrientation, rotation, rotation)
            return rotation
        }

        /**
         * Creates the camera that looks at the cube: at the origin, without rotation, with the
         * principal point at the centre of the view.
         *
         * @param width width of the cube view in pixels.
         * @param height height of the cube view in pixels.
         * @return new camera.
         */
        private fun createCamera(width: Int, height: Int): PinholeCamera {
            val intrinsics = PinholeCameraIntrinsicParameters(
                HORIZONTAL_FOCAL_LENGTH,
                VERTICAL_FOCAL_LENGTH,
                width / HALF_DIVISOR,
                height / HALF_DIVISOR,
                0.0
            )
            return PinholeCamera(intrinsics, Rotation3D.create(), Point3D.create())
        }
    }

    /**
     * Source of the attitude shown by the screen.
     */
    internal enum class Source {
        /** [AttitudeEstimator]: the rotation vector fused by Android. */
        ROTATION_VECTOR,

        /** [ComplementaryAttitudeEstimator]: the complementary filter of the library. */
        COMPLEMENTARY,

        /** [KalmanAbsoluteAttitudeEstimator]: the error-state Kalman filter of the library. */
        KALMAN
    }

    /**
     * Values shown by the text fields.
     *
     * @property rollDegrees roll angle in degrees (NED convention).
     * @property pitchDegrees pitch angle in degrees (NED convention).
     * @property yawDegrees yaw angle in degrees (NED convention, from north towards east).
     * @property headingAccuracyDegrees heading accuracy reported by Android, in degrees, or
     * `null` when there is none: its field is hidden.
     * @property marginsDegrees 95% error margins of roll, pitch and yaw, in degrees, shown as
     * `angle ± margin`, or `null` when the source has none (only the Kalman one does).
     * @property sampleRateHz rate at which the estimator notifies attitudes, in Hz, measured over
     * the last complete second, or `null` while the first second is not complete.
     * @property fused `true` when the source is a fused one (complementary or Kalman), which is
     * when the field of the angle to the rotation vector is visible.
     * @property angleToRotationVectorDegrees angle between the shown attitude and the Android
     * rotation vector, in degrees in `[0, 180]`, or `null` when it is not known (yet). Only shown
     * when [fused] is `true`.
     */
    internal data class AttitudeUiState(
        val rollDegrees: Double = 0.0,
        val pitchDegrees: Double = 0.0,
        val yawDegrees: Double = 0.0,
        val headingAccuracyDegrees: Double? = null,
        val marginsDegrees: List<Double>? = null,
        val sampleRateHz: Double? = null,
        val fused: Boolean = false,
        val angleToRotationVectorDegrees: Double? = null
    )

    /**
     * One run of the estimators, from their start until they are replaced, with everything that
     * must start afresh with them. A new instance is created per start, which is what resets the
     * sample-rate meter, the text limiter and the reference attitude, and makes a late
     * notification of a replaced estimator harmless.
     *
     * @property estimator estimator of the selected source ([AttitudeEstimator],
     * [ComplementaryAttitudeEstimator] or [KalmanAbsoluteAttitudeEstimator]; they share no
     * common type).
     * @property reference estimator of the Android rotation vector running as the reference, or
     * `null` when the selected source is the rotation vector itself.
     * @property startEstimator starts [estimator].
     * @property stopEstimator stops [estimator].
     * @property tiltOnly `true` when the magnetometer is not used, so the selected estimator and
     * the game rotation vector have unrelated headings and only their tilt is compared
     * ([AttitudeDiagnostics.tiltAngleBetweenRadians]). Fixed for the run, so the collector thread
     * never reads the switch.
     */
    private class AttitudeSession(
        val estimator: Any,
        val reference: AttitudeEstimator?,
        val startEstimator: () -> Unit,
        val stopEstimator: () -> Unit,
        val tiltOnly: Boolean = false
    ) {

        /**
         * Measures the rate of the notified attitudes. Collector thread of the selected estimator
         * only (its rate may be read from any thread).
         */
        val meter = SampleRateMeter()

        /**
         * Grants the computation of the text values at most every
         * [RateLimiter.TEXT_INTERVAL_NANOS]. Collector thread of the selected estimator only.
         */
        val textLimiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

        /**
         * Text values computed on the collector thread and not shown yet. The main thread takes
         * them on its next coalesced update, so a granted set is never lost when updates are
         * coalesced.
         */
        val pendingText = AtomicReference<AttitudeUiState?>(null)

        /**
         * Latest attitude of the reference estimator, or `null` until it notifies one. Written on
         * the collector thread of the reference estimator, always with a new instance that is not
         * modified afterwards, and read on the collector thread of the selected estimator.
         */
        @Volatile
        var referenceAttitude: Quaternion? = null
    }
}
