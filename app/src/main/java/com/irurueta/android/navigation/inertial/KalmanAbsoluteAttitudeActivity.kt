/*
 * Copyright (C) 2023 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.Matrix
import android.annotation.SuppressLint
import android.location.Location
import android.os.Build
import android.os.Bundle
import android.view.View
import androidx.appcompat.app.AppCompatActivity
import androidx.appcompat.widget.AppCompatTextView
import androidx.appcompat.widget.SwitchCompat
import com.irurueta.android.gl.cube.CubeRenderer
import com.irurueta.android.gl.cube.CubeTextureView
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.estimators.attitude.KalmanAbsoluteAttitudeEstimator
import com.irurueta.geometry.PinholeCamera
import com.irurueta.geometry.PinholeCameraIntrinsicParameters
import com.irurueta.geometry.Point3D
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import kotlin.math.sqrt

class KalmanAbsoluteAttitudeActivity : AppCompatActivity() {
    private val uiUpdates = UiThreadCoalescer()

    private var cubeView: CubeTextureView? = null

    private var rollView: AppCompatTextView? = null

    private var pitchView: AppCompatTextView? = null

    private var yawView: AppCompatTextView? = null

    private var rollStandardDeviationView: AppCompatTextView? = null

    private var pitchStandardDeviationView: AppCompatTextView? = null

    private var yawStandardDeviationView: AppCompatTextView? = null

    private var covarianceTraceView: AppCompatTextView? = null

    private var gyroscopeBiasView: AppCompatTextView? = null

    private var accelerometerBiasView: AppCompatTextView? = null

    private var useMagnetometerSwitch: SwitchCompat? = null

    private var useMagnetometer = true

    private var rotation = Quaternion()

    private var initialAttitudeAvailable = false

    private var previousTimestamp = -1L

    private var initialCamera = PinholeCamera()

    private var camera: PinholeCamera? = null

    private var attitudeEstimator: KalmanAbsoluteAttitudeEstimator? = null

    private var hasLocationPermission = false

    private var location: Location? = null

    private val locationPermissionService = LocationPermissionService(this) { locationResult ->
        hasLocationPermission = locationResult.finePermissionGranted
        checkLocationAndStart()
    }

    private var locationService: LocationService? = null

    private var useWorldMagneticModel = false

    private var accelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED

    private var gyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED

    private var magnetometerSensorType =
        MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED

    private val displayOrientation = Quaternion()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val extras = intent.extras

        accelerometerSensorType = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            extras?.getSerializable(ACCELEROMETER_SENSOR_TYPE, AccelerometerSensorType::class.java)
                ?: AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
        } else {
            @Suppress("DEPRECATION")
            (extras?.getSerializable(ACCELEROMETER_SENSOR_TYPE) as AccelerometerSensorType?)
                ?: AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
        }

        gyroscopeSensorType = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            extras?.getSerializable(GYROSCOPE_SENSOR_TYPE, GyroscopeSensorType::class.java)
                ?: GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
        } else {
            @Suppress("DEPRECATION")
            (extras?.getSerializable(GYROSCOPE_SENSOR_TYPE) as GyroscopeSensorType?)
                ?: GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
        }

        magnetometerSensorType = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            extras?.getSerializable(MAGNETOMETER_SENSOR_TYPE, MagnetometerSensorType::class.java)
                ?: MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        } else {
            @Suppress("DEPRECATION")
            (extras?.getSerializable(MAGNETOMETER_SENSOR_TYPE) as MagnetometerSensorType?)
                ?: MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        }

        setContentView(com.irurueta.android.navigation.inertial.app.R.layout.activity_kalman_absolute_attitude_estimator)
        cubeView = findViewById(com.irurueta.android.navigation.inertial.app.R.id.cube)
        rollView = findViewById(com.irurueta.android.navigation.inertial.app.R.id.roll)
        pitchView = findViewById(com.irurueta.android.navigation.inertial.app.R.id.pitch)
        yawView = findViewById(com.irurueta.android.navigation.inertial.app.R.id.yaw)
        rollStandardDeviationView =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.roll_accuracy)
        pitchStandardDeviationView =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.pitch_accuracy)
        yawStandardDeviationView =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.yaw_accuracy)

        covarianceTraceView = findViewById(R.id.covariance_trace)
        gyroscopeBiasView = findViewById(R.id.gyroscope_bias)
        accelerometerBiasView = findViewById(R.id.accelerometer_bias)
        useMagnetometerSwitch = findViewById(R.id.use_magnetometer)
        useMagnetometer = savedInstanceState?.getBoolean(USE_MAGNETOMETER, true) ?: true
        useMagnetometerSwitch?.isChecked = useMagnetometer
        useMagnetometerSwitch?.setOnCheckedChangeListener { _, checked ->
            if (checked != useMagnetometer) {
                useMagnetometer = checked
                restartEstimator()
            }
        }

        val cubeView = cubeView ?: return
        cubeView.onSurfaceChangedListener = object : CubeTextureView.OnSurfaceChangedListener {
            override fun onSurfaceChanged(width: Int, height: Int) {
                cubeView.cubeSize = 0.5f * CubeRenderer.DEFAULT_CUBE_SIZE
                cubeView.cubeRotation = rotation
                camera = createCamera(cubeView)
                cubeView.camera = camera
            }
        }

        if (locationPermissionService.hasFineLocationPermission()) {
            hasLocationPermission = true
        } else {
            locationPermissionService.requestFineLocationPermission()
        }
    }

    override fun onSaveInstanceState(outState: Bundle) {
        super.onSaveInstanceState(outState)
        outState.putBoolean(USE_MAGNETOMETER, useMagnetometer)
    }

    override fun onResume() {
        super.onResume()
        cubeView?.onResume()
        checkLocationAndStart()
    }

    override fun onPause() {
        super.onPause()
        attitudeEstimator?.stop()
        cubeView?.onPause()
        initialAttitudeAvailable = false
        previousTimestamp = -1L
    }

    /**
     * The magnetometer option is fixed when the estimator is built, so changing it stops the
     * running estimator and builds a new one (the filter restarts from a new initial attitude).
     */
    private fun restartEstimator() {
        attitudeEstimator?.stop()
        attitudeEstimator = null
        initialAttitudeAvailable = false
        previousTimestamp = -1L
        checkLocationAndStart()
    }

    @SuppressLint("MissingPermission")
    private fun checkLocationAndStart() {
        if (!useMagnetometer) {
            // relative attitude needs neither the location permission nor a location fix
            buildEstimatorAndStart()
            return
        }
        if (!hasLocationPermission) {
            return
        }

        val location = this.location

        if (location != null) {
            buildEstimatorAndStart()
        } else {
            locationService = LocationService(this)
            val lastLocation = locationService?.getLastKnownLocation()
            if (lastLocation != null) {
                this.location = lastLocation
                buildEstimatorAndStart()
            } else {
                locationService?.getCurrentLocation { currentLocation ->
                    this@KalmanAbsoluteAttitudeActivity.location = currentLocation
                    buildEstimatorAndStart()
                }
            }
        }
    }

    private fun buildEstimatorAndStart() {
        // the location is only required for the magnetic reference; without magnetometer it is
        // used when available (local gravity) but it is not needed
        val location = this.location
        if (useMagnetometer && location == null) return
        if (attitudeEstimator?.running == true) return

        val refreshRate = if (Build.VERSION.SDK_INT > Build.VERSION_CODES.Q) {
            this.display?.mode?.refreshRate ?: FALLBACK_REFRESH_RATE
        } else {
            FALLBACK_REFRESH_RATE
        }
        val refreshIntervalNanos = (1.0f / refreshRate * 1e9).toLong()

        attitudeEstimator = KalmanAbsoluteAttitudeEstimator(
            this,
            location,
            sensorDelay = SensorDelay.GAME,
            useMagnetometer = useMagnetometer,
            accelerometerSensorType = accelerometerSensorType,
            gyroscopeSensorType = gyroscopeSensorType,
            magnetometerSensorType = magnetometerSensorType,
            estimateCoordinateTransformation = false,
            estimateEulerAngles = true,
            estimateCovariances = true,
            attitudeAvailableListener = { _, attitudeSource, timestamp, roll, pitch, yaw, _, _, covarianceSource, gyroscopeBiasSource, accelerometerBiasSource ->
                val attitude = Quaternion(attitudeSource)
                val covariance = covarianceSource?.let { Matrix(it) }
                // owned by the estimator, copy before leaving the collector thread
                val gyroscopeBias = DoubleArray(3) { gyroscopeBiasSource.getElementAtIndex(it) }
                val accelerometerBias =
                    DoubleArray(3) { accelerometerBiasSource.getElementAtIndex(it) }
                // Listeners run on the collector thread; marshal copies to the UI thread, keeping only
                // the latest update since sensors run faster than the display.
                uiUpdates.post {
                    if (!initialAttitudeAvailable) {
                        previousTimestamp = timestamp

                        initialAttitudeAvailable = true
                }

                // refresh only as much as display allows even though sensors might run at higher refresh rates
                if (timestamp - previousTimestamp >= refreshIntervalNanos) {
                    previousTimestamp = timestamp

                    attitude.toQuaternion(rotation)

                    rollView?.text = getString(
                        R.string.roll_degrees,
                        Math.toDegrees(roll ?: 0.0)
                    )
                    pitchView?.text = getString(
                        R.string.pitch_degrees,
                        Math.toDegrees(pitch ?: 0.0)
                    )
                    yawView?.text = getString(
                        R.string.yaw_degrees,
                        Math.toDegrees(yaw ?: 0.0)
                    )

                    if (covariance != null) {
                        val rollStd = Math.toDegrees(sqrt(covariance.getElementAt(0, 0)))
                        val pitchStd = Math.toDegrees(sqrt(covariance.getElementAt(1, 1)))
                        val yawStd = Math.toDegrees(sqrt(covariance.getElementAt(2, 2)))

                        rollStandardDeviationView?.text =
                            getString(
                                R.string.roll_accuracy_degrees,
                                rollStd
                            )
                        pitchStandardDeviationView?.text =
                            getString(
                                R.string.pitch_accuracy_degrees,
                                pitchStd
                            )
                        yawStandardDeviationView?.text =
                            getString(
                                R.string.yaw_accuracy_degrees,
                                yawStd
                            )
                        val trace = (0 until 3).sumOf { covariance.getElementAt(it, it) }
                        covarianceTraceView?.text = getString(
                            R.string.covariance_trace_degrees,
                            Math.toDegrees(Math.toDegrees(trace))
                        )
                        covarianceTraceView?.visibility = View.VISIBLE
                        rollStandardDeviationView?.visibility = View.VISIBLE
                        pitchStandardDeviationView?.visibility = View.VISIBLE
                        yawStandardDeviationView?.visibility = View.VISIBLE
                    } else {
                        covarianceTraceView?.visibility = View.INVISIBLE
                        rollStandardDeviationView?.visibility = View.INVISIBLE
                        pitchStandardDeviationView?.visibility = View.INVISIBLE
                        yawStandardDeviationView?.visibility = View.INVISIBLE
                    }

                    gyroscopeBiasView?.text = getString(
                        R.string.gyroscope_bias_values,
                        gyroscopeBias[0], gyroscopeBias[1], gyroscopeBias[2]
                    )
                    accelerometerBiasView?.text = getString(
                        R.string.accelerometer_bias_values,
                        accelerometerBias[0], accelerometerBias[1], accelerometerBias[2]
                    )

                    // rotation refers to pinhole camera point of view, to apply rotation to the cube
                    // its inverse must be used.
                    rotation.inverse()

                    // convert attitude from NED to ENU coordinate system to be displayed using OpenGL
                    ENUtoNEDConverter.convert(rotation, rotation)

                    // take into account display orientation
                    val displayRotationRadians =
                        DisplayOrientationHelper.getDisplayRotationRadians(this)
                    displayOrientation.setFromEulerAngles(0.0, 0.0, displayRotationRadians)
                    Quaternion.product(displayOrientation, rotation, rotation)

                    cubeView?.cubeRotation = rotation
                }
                }
            }
        )
        attitudeEstimator?.start()
    }

    companion object {
        const val ACCELEROMETER_SENSOR_TYPE = "accelerometerSensorType"

        const val GYROSCOPE_SENSOR_TYPE = "gyroscopeSensorType"

        const val MAGNETOMETER_SENSOR_TYPE = "magnetometerSensorType"

        private const val USE_MAGNETOMETER = "useMagnetometer"

        private const val HORIZONTAL_FOCAL_LENGTH = 2065.920810699463

        private const val VERTICAL_FOCAL_LENGTH = 2125.98623752594

        private const val FALLBACK_REFRESH_RATE = 60.0f

        private fun createCamera(view: CubeTextureView): PinholeCamera {
            val px = view.width / 2.0
            val py = view.height / 2.0

            val intrinsics = PinholeCameraIntrinsicParameters(
                HORIZONTAL_FOCAL_LENGTH,
                VERTICAL_FOCAL_LENGTH,
                px,
                py,
                0.0
            )

            return PinholeCamera(intrinsics, Rotation3D.create(), Point3D.create())
        }

    }
}