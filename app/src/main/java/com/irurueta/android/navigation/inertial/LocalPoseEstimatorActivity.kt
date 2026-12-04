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
import androidx.appcompat.app.AppCompatActivity
import androidx.appcompat.widget.AppCompatTextView
import com.irurueta.android.gl.cube.CubeRenderer
import com.irurueta.android.gl.cube.CubeTextureView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.InhomogeneousPoint3D
import com.irurueta.geometry.PinholeCamera
import com.irurueta.geometry.PinholeCameraIntrinsicParameters
import com.irurueta.geometry.Point3D
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import com.irurueta.navigation.frames.NEDFrame

/**
 * Screen showing the 6DoF pose estimated by [LocalPoseEstimator] as a cube fixed in a virtual
 * scene, plus the attitude and the position as text.
 *
 * Screen › regions:
 *
 * - cube view: its camera follows the estimated pose, so the cube appears fixed in space,
 * - pose text fields: roll, pitch and yaw (degrees), x, y and z (meters, relative to the start)
 *   and, only when a location is available, latitude, longitude and height,
 * - drift fields: whether the estimator detects the device at rest (which is when it corrects
 *   the drift with zero-velocity updates) and the standard deviation of the position error
 *   estimated by its filter (meters; hidden when the estimator runs without the filter),
 * - attitude-source selector: choosing a source stops the estimator and starts a new one, which
 *   resets the pose to the start.
 *
 * The screen works without location permission: the estimator is started right away with the
 * location known at that moment (possibly none, which gives the relative pose only). When a
 * location arrives later the estimator is restarted with it.
 */
class LocalPoseEstimatorActivity : AppCompatActivity() {

    /**
     * Estimator currently in use, or `null` while the screen is not resumed. It is read from the
     * collector thread to discard notifications of an estimator that has been replaced.
     */
    @Volatile
    internal var poseEstimator: LocalPoseEstimator? = null
        private set

    /**
     * Location given to the estimator, or `null` when none is known (no permission or no fix).
     */
    internal var location: Location? = null
        private set

    /**
     * Coalesces the UI updates posted from the sensor collector thread, so that only the most
     * recent pose is rendered on the UI thread.
     */
    private val uiUpdates = UiThreadCoalescer()

    /**
     * View that renders the cube. Its camera follows the estimated pose so that the cube appears
     * fixed in the virtual scene.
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
     * Group of radio buttons that selects the attitude source used by the estimator.
     */
    private var attitudeSourceGroup: RadioGroup? = null

    /**
     * Camera that maps the pose estimated at the start to the initial view of the cube. The
     * estimated pose is applied on top of it.
     */
    private var initialCamera = PinholeCamera()

    /**
     * Camera of the cube view, moved on every estimated pose, or `null` until the cube view has a
     * surface.
     */
    private var camera: PinholeCamera? = null

    /** `true` between `onResume` and `onPause`, which is when the estimator runs. */
    private var resumed = false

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
     * Inflates the layout, binds the views, configures the cube view and requests the fine
     * location permission when it has not been granted yet.
     *
     * @param savedInstanceState previously saved state, or `null` when the activity is created
     * for the first time.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        setContentView(R.layout.activity_local_pose_estimator)
        cubeView = findViewById(R.id.cube)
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
        attitudeSourceGroup = findViewById(R.id.attitude_source)

        render(PoseUiState())

        attitudeSourceGroup?.setOnCheckedChangeListener { _, _ ->
            if (resumed) {
                restartEstimator()
            }
        }

        val cubeView = cubeView
        cubeView?.onSurfaceChangedListener = object : CubeTextureView.OnSurfaceChangedListener {
            override fun onSurfaceChanged(width: Int, height: Int) {
                cubeView.cubeSize = 0.5f * CubeRenderer.DEFAULT_CUBE_SIZE
                initialCamera = createCamera(cubeView, Quaternion())
                camera = createCamera(cubeView, Quaternion())
                cubeView.camera = camera
                cubeView.cubeSize = CUBE_SIZE
                cubeView.cubePosition = InhomogeneousPoint3D(0.0, 0.0, CUBE_DISTANCE)
            }
        }

        if (!locationPermissionService.hasFineLocationPermission()) {
            locationPermissionService.requestFineLocationPermission()
        }
    }

    /**
     * Resumes the cube view and starts the estimator right away, with or without a location. When
     * no location is known yet and the permission is granted, it requests the location.
     */
    override fun onResume() {
        super.onResume()
        resumed = true
        cubeView?.onResume()

        // the pose is estimated right away, with or without a location
        restartEstimator()
        if (location == null && locationPermissionService.hasFineLocationPermission()) {
            requestLocation()
        }
    }

    /**
     * Pauses the cube view, cancels any pending location request and stops the estimator.
     */
    override fun onPause() {
        super.onPause()
        resumed = false
        locationService?.cancelCurrentLocation()
        stopEstimator()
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
     * Receives the location of the device. It must be called on the main thread. The absolute
     * position fields become visible and, when the screen is resumed, the estimator is restarted
     * so that it uses the location.
     *
     * @param location location of the device.
     */
    internal fun onLocationAvailable(location: Location) {
        this.location = location
        render(
            PoseUiState(
                latitudeDegrees = location.latitude,
                longitudeDegrees = location.longitude,
                height = location.altitude
            )
        )
        if (resumed) {
            restartEstimator()
        }
    }

    /**
     * Handles a pose notified by the estimator. It runs on the collector thread: the values to
     * show are computed here, where they are consistent with the notified pose, and a copy is
     * handed over to the main thread, keeping only the latest update because the sensors run
     * faster than the display.
     *
     * @param estimator estimator that notified the pose. Notifications of an estimator that is
     * no longer the current one are ignored.
     * @param poseTransformation pose of the device relative to the start. The instance is reused
     * by the estimator, so it is copied.
     */
    internal fun onPoseAvailable(
        estimator: LocalPoseEstimator,
        poseTransformation: EuclideanTransformation3D
    ) {
        if (estimator !== poseEstimator) {
            return
        }

        val pose = poseTransformation.deepCopy()
        val state = buildState(estimator, pose)
        uiUpdates.post {
            if (estimator === poseEstimator) {
                render(state)
                updateCamera(pose)
            }
        }
    }

    /**
     * Shows a pose in the text fields. The latitude, longitude and height fields are only
     * visible when the state has an absolute position, and the position standard deviation field
     * only when the state has one.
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
     * Computes the values to show for a pose. Called on the collector thread, within the
     * notification of the estimator, so that the absolute frame, the stationary flag and the
     * position standard deviation match the notified pose.
     *
     * @param estimator estimator that notified the pose.
     * @param pose copy of the notified pose.
     * @return values to show.
     */
    private fun buildState(
        estimator: LocalPoseEstimator,
        pose: EuclideanTransformation3D
    ): PoseUiState {
        // the pose uses ENU-style axes; roll, pitch and yaw are given with the NED convention
        val rotation = Quaternion()
        pose.rotation.toQuaternion(rotation)
        ENUtoNEDConverter.convert(rotation, rotation)
        val eulerAngles = DoubleArray(Quaternion.N_ANGLES)
        rotation.toEulerAngles(eulerAngles)

        val translation = pose.translation
        val nedFrame = NEDFrame()
        val absolute = estimator.getNedFrame(nedFrame)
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
                .takeUnless { it.isNaN() }
        )
    }

    /**
     * Moves the camera of the cube view to the estimated pose, so that the cube stays fixed in
     * the virtual scene. Does nothing until the surface of the cube view is ready.
     *
     * @param pose copy of the notified pose. It is modified.
     */
    private fun updateCamera(pose: EuclideanTransformation3D) {
        val camera = camera ?: return
        pose.inverse()
        pose.transform(initialCamera, camera)
        cubeView?.camera = camera
    }

    /**
     * Stops the current estimator, if any, and starts a new one with the selected attitude
     * source and the location known at this moment. The pose starts again from the start.
     */
    private fun restartEstimator() {
        stopEstimator()

        val estimator = LocalPoseEstimator(
            this,
            initialLocation = location,
            sensorDelay = SensorDelay.FASTEST,
            attitudeSource = selectedAttitudeSource(),
            poseAvailableListener = { estimator, _, poseTransformation ->
                onPoseAvailable(estimator, poseTransformation)
            }
        )
        poseEstimator = estimator
        estimator.start()
    }

    /**
     * Stops the current estimator, if any, and discards the update it has pending.
     */
    private fun stopEstimator() {
        poseEstimator?.stop()
        poseEstimator = null
        uiUpdates.cancel()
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
     * Constants of the activity: the focal lengths of the virtual pinhole camera of the cube view,
     * the cube geometry and the helper that creates that camera.
     */
    companion object {
        /**
         * Horizontal focal length of the virtual pinhole camera of the cube view, in pixels.
         */
        private const val HORIZONTAL_FOCAL_LENGTH = 2065.920810699463

        /**
         * Vertical focal length of the virtual pinhole camera of the cube view, in pixels.
         */
        private const val VERTICAL_FOCAL_LENGTH = 2125.98623752594

        /**
         * Edge length of the cube, in scene units.
         */
        private const val CUBE_SIZE = 0.25f

        /**
         * Distance of the cube from the origin along the z axis, in scene units.
         */
        private const val CUBE_DISTANCE = 0.5

        /**
         * Creates a pinhole camera for the cube view, with its principal point at the center of the
         * view and the given attitude.
         *
         * @param view cube view whose size sets the principal point.
         * @param attitude attitude of the camera.
         * @return pinhole camera with the intrinsics of the cube view.
         */
        private fun createCamera(view: CubeTextureView, attitude: Rotation3D): PinholeCamera {
            val px = view.width / 2.0
            val py = view.height / 2.0

            val intrinsics = PinholeCameraIntrinsicParameters(
                HORIZONTAL_FOCAL_LENGTH,
                VERTICAL_FOCAL_LENGTH,
                px,
                py,
                0.0
            )

            return PinholeCamera(intrinsics, attitude, Point3D.create())
        }
    }

    /**
     * Values shown by the pose text fields.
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
        val positionStandardDeviation: Double? = null
    )
}
