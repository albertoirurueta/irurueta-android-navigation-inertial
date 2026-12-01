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

import android.content.Intent
import android.os.Bundle
import androidx.appcompat.app.AppCompatActivity
import androidx.appcompat.widget.AppCompatButton
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType

class MainActivity : AppCompatActivity() {

    private var gravityLevelingButton: AppCompatButton? = null

    private var accelerometerLowPassFilterLevelingButton: AppCompatButton? = null

    private var accelerometerMeanFilterLevelingButton: AppCompatButton? = null

    private var accelerometerMedianFilterLevelingButton: AppCompatButton? = null

    private var accelerometerUncalibratedLowPassFilterLevelingButton: AppCompatButton? = null

    private var accelerometerUncalibratedMeanFilterLevelingButton: AppCompatButton? = null

    private var accelerometerUncalibratedMedianFilterLevelingButton: AppCompatButton? = null

    private var relativeGyroscopeAttitudeButton: AppCompatButton? = null

    private var relativeUncalibratedGyroscopeAttitudeButton: AppCompatButton? = null

    private var geomagneticAttitudeEstimatorButton: AppCompatButton? = null

    private var geomagneticAttitudeEstimatorAccelerometerLowPassFilterButton: AppCompatButton? =
        null

    private var geomagneticAttitudeEstimatorAccelerometerMeanFilterButton: AppCompatButton? =
        null

    private var geomagneticAttitudeEstimatorAccelerometerMedianFilterButton: AppCompatButton? =
        null

    private var geomagneticAttitudeEstimatorAccelerometerUncalibratedLowPassButton: AppCompatButton? =
        null

    private var geomagneticAttitudeEstimatorAccelerometerUncalibratedMeanFilterButton: AppCompatButton? =
        null

    private var geomagneticAttitudeEstimatorAccelerometerUncalibratedMedianFilterButton: AppCompatButton? =
        null

    private var geomagneticAttitudeEstimatorUncalibratedMagnetometerButton: AppCompatButton? = null

    private var geomagneticAttitudeEstimatorWorldMagneticModelButton: AppCompatButton? = null

    private var androidAbsoluteAttitudeEstimatorButton: AppCompatButton? = null

    private var androidRelativeAttitudeEstimatorButton: AppCompatButton? = null

    private var kalmanRelativeAttitudeEstimatorButton: AppCompatButton? = null

    private var kalmanAbsoluteAttitudeEstimatorButton: AppCompatButton? = null

    private var poseEstimatorButton: AppCompatButton? = null

    private var localPoseEstimatorButton: AppCompatButton? = null

    private var relativePoseEstimatorButton: AppCompatButton? = null

    private var complementaryGravityTiltAndHeadingButton: AppCompatButton? = null

    private var complementaryAccelerometerTiltAndHeadingButton: AppCompatButton? = null

    private var complementaryGravityTiltOnlyButton: AppCompatButton? = null

    private var complementaryAccelerometerTiltOnlyButton: AppCompatButton? = null

    private var complementaryWorldMagneticModelButton: AppCompatButton? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(com.irurueta.android.navigation.inertial.app.R.layout.activity_main)

        gravityLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.gravity_leveling_button)
        gravityLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, false)
            startActivity(intent)
        }

        accelerometerLowPassFilterLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.accelerometer_low_pass_filter_leveling_button)
        accelerometerLowPassFilterLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                LevelingEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                LevelingEstimatorActivity.AVERAGING_FILTER_TYPE,
                LevelingEstimatorActivity.LOW_PASS_AVERAGING_FILTER
            )
            startActivity(intent)
        }

        accelerometerMeanFilterLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.accelerometer_mean_filter_leveling_button)
        accelerometerMeanFilterLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                LevelingEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                LevelingEstimatorActivity.AVERAGING_FILTER_TYPE,
                LevelingEstimatorActivity.MEAN_AVERAGING_FILTER
            )
            startActivity(intent)
        }

        accelerometerMedianFilterLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.accelerometer_median_filter_leveling_button)
        accelerometerMedianFilterLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                LevelingEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                LevelingEstimatorActivity.AVERAGING_FILTER_TYPE,
                LevelingEstimatorActivity.MEDIAN_AVERAGING_FILTER
            )
            startActivity(intent)
        }

        accelerometerUncalibratedLowPassFilterLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.accelerometer_uncalibrated_low_pass_filter_leveling_button)
        accelerometerUncalibratedLowPassFilterLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                LevelingEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                LevelingEstimatorActivity.AVERAGING_FILTER_TYPE,
                LevelingEstimatorActivity.LOW_PASS_AVERAGING_FILTER
            )
            startActivity(intent)
        }

        accelerometerUncalibratedMeanFilterLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.accelerometer_uncalibrated_mean_filter_leveling_button)
        accelerometerUncalibratedMeanFilterLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                LevelingEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                LevelingEstimatorActivity.AVERAGING_FILTER_TYPE,
                LevelingEstimatorActivity.MEAN_AVERAGING_FILTER
            )
            startActivity(intent)
        }

        accelerometerUncalibratedMedianFilterLevelingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.accelerometer_uncalibrated_median_filter_leveling_button)
        accelerometerUncalibratedMedianFilterLevelingButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LevelingEstimatorActivity::class.java)
            intent.putExtra(LevelingEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                LevelingEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                LevelingEstimatorActivity.AVERAGING_FILTER_TYPE,
                LevelingEstimatorActivity.MEDIAN_AVERAGING_FILTER
            )
            startActivity(intent)
        }

        relativeGyroscopeAttitudeButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.relative_gyroscope_attitude_button)
        relativeGyroscopeAttitudeButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, RelativeGyroscopeAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                RelativeGyroscopeAttitudeEstimatorActivity.GYROSCOPE_SENSOR_TYPE,
                GyroscopeSensorType.GYROSCOPE
            )
            startActivity(intent)
        }

        relativeUncalibratedGyroscopeAttitudeButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.relative_uncalibrated_gyroscope_attitude_button)
        relativeUncalibratedGyroscopeAttitudeButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, RelativeGyroscopeAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                RelativeGyroscopeAttitudeEstimatorActivity.GYROSCOPE_SENSOR_TYPE,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_gravity_button)
        geomagneticAttitudeEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, false)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorAccelerometerLowPassFilterButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_accelerometer_low_pass_filter_button)
        geomagneticAttitudeEstimatorAccelerometerLowPassFilterButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.LOW_PASS_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorAccelerometerMeanFilterButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_accelerometer_mean_filter_button)
        geomagneticAttitudeEstimatorAccelerometerMeanFilterButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.MEAN_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorAccelerometerMedianFilterButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_accelerometer_median_filter_button)
        geomagneticAttitudeEstimatorAccelerometerMedianFilterButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.MEDIAN_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorAccelerometerUncalibratedLowPassButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_accelerometer_uncalibrated_low_pass_filter_button)
        geomagneticAttitudeEstimatorAccelerometerUncalibratedLowPassButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.LOW_PASS_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorAccelerometerUncalibratedMeanFilterButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_accelerometer_uncalibrated_mean_filter_button)
        geomagneticAttitudeEstimatorAccelerometerUncalibratedMeanFilterButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.MEAN_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorAccelerometerUncalibratedMedianFilterButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_accelerometer_uncalibrated_median_filter_button)
        geomagneticAttitudeEstimatorAccelerometerUncalibratedMedianFilterButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.MEDIAN_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorUncalibratedMagnetometerButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_uncalibrated_magnetometer_accurate_attitude_button)
        geomagneticAttitudeEstimatorUncalibratedMagnetometerButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.LOW_PASS_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
            startActivity(intent)
        }

        geomagneticAttitudeEstimatorWorldMagneticModelButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.geomagnetic_attitude_estimator_world_magnetic_model_button)
        geomagneticAttitudeEstimatorWorldMagneticModelButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, GeomagneticAttitudeEstimatorActivity::class.java)
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.ACCELEROMETER_AVERAGING_FILTER_TYPE,
                GeomagneticAttitudeEstimatorActivity.LOW_PASS_AVERAGING_FILTER
            )
            intent.putExtra(
                GeomagneticAttitudeEstimatorActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER
            )
            intent.putExtra(GeomagneticAttitudeEstimatorActivity.USE_WORLD_MAGNETIC_MODEL, true)
            startActivity(intent)
        }


        androidAbsoluteAttitudeEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.android_absolute_attitude_estimator_button)
        androidAbsoluteAttitudeEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, AttitudeEstimatorActivity::class.java)
            intent.putExtra(
                AttitudeEstimatorActivity.ATTITUDE_SENSOR_TYPE,
                AttitudeSensorType.ABSOLUTE_ATTITUDE
            )
            startActivity(intent)
        }

        androidRelativeAttitudeEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.android_relative_attitude_estimator_button)
        androidRelativeAttitudeEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, AttitudeEstimatorActivity::class.java)
            intent.putExtra(
                AttitudeEstimatorActivity.ATTITUDE_SENSOR_TYPE,
                AttitudeSensorType.RELATIVE_ATTITUDE
            )
            startActivity(intent)
        }

        kalmanRelativeAttitudeEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.kalman_relative_attitude_estimator_button)
        kalmanRelativeAttitudeEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, KalmanRelativeAttitudeActivity::class.java)
            intent.putExtra(
                KalmanRelativeAttitudeActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                KalmanRelativeAttitudeActivity.GYROSCOPE_SENSOR_TYPE,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
            startActivity(intent)
        }

        kalmanAbsoluteAttitudeEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.kalman_absolute_attitude_estimator_button)
        kalmanAbsoluteAttitudeEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, KalmanAbsoluteAttitudeActivity::class.java)
            intent.putExtra(
                KalmanAbsoluteAttitudeActivity.ACCELEROMETER_SENSOR_TYPE,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
            intent.putExtra(
                KalmanAbsoluteAttitudeActivity.GYROSCOPE_SENSOR_TYPE,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
            intent.putExtra(
                KalmanAbsoluteAttitudeActivity.MAGNETOMETER_SENSOR_TYPE,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
            startActivity(intent)
        }

        findViewById<AppCompatButton>(com.irurueta.android.navigation.inertial.app.R.id.sensor_recorder_button)
            ?.setOnClickListener {
                startActivity(Intent(this@MainActivity, SensorRecorderActivity::class.java))
            }

        complementaryGravityTiltAndHeadingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.complementary_gravity_tilt_and_heading_button)
        complementaryGravityTiltAndHeadingButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, ComplementaryAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.MODE,
                ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING.name
            )
            intent.putExtra(ComplementaryAttitudeEstimatorActivity.USE_ACCELEROMETER, false)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.USE_WORLD_MAGNETIC_MODEL,
                false
            )
            startActivity(intent)
        }

        complementaryAccelerometerTiltAndHeadingButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.complementary_accelerometer_tilt_and_heading_button)
        complementaryAccelerometerTiltAndHeadingButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, ComplementaryAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.MODE,
                ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING.name
            )
            intent.putExtra(ComplementaryAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.USE_WORLD_MAGNETIC_MODEL,
                false
            )
            startActivity(intent)
        }

        complementaryGravityTiltOnlyButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.complementary_gravity_tilt_only_button)
        complementaryGravityTiltOnlyButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, ComplementaryAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.MODE,
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY.name
            )
            intent.putExtra(ComplementaryAttitudeEstimatorActivity.USE_ACCELEROMETER, false)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.USE_WORLD_MAGNETIC_MODEL,
                false
            )
            startActivity(intent)
        }

        complementaryAccelerometerTiltOnlyButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.complementary_accelerometer_tilt_only_button)
        complementaryAccelerometerTiltOnlyButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, ComplementaryAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.MODE,
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY.name
            )
            intent.putExtra(ComplementaryAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.USE_WORLD_MAGNETIC_MODEL,
                false
            )
            startActivity(intent)
        }

        complementaryWorldMagneticModelButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.complementary_world_magnetic_model_button)
        complementaryWorldMagneticModelButton?.setOnClickListener {
            val intent =
                Intent(this@MainActivity, ComplementaryAttitudeEstimatorActivity::class.java)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.MODE,
                ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING.name
            )
            intent.putExtra(ComplementaryAttitudeEstimatorActivity.USE_ACCELEROMETER, true)
            intent.putExtra(
                ComplementaryAttitudeEstimatorActivity.USE_WORLD_MAGNETIC_MODEL,
                true
            )
            startActivity(intent)
        }

        poseEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.pose_estimator_button)
        poseEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, PoseEstimatorActivity::class.java)
            startActivity(intent)
        }

        localPoseEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.local_pose_estimator_button)
        localPoseEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, LocalPoseEstimatorActivity::class.java)
            startActivity(intent)
        }

        relativePoseEstimatorButton =
            findViewById(com.irurueta.android.navigation.inertial.app.R.id.relative_pose_estimator_button)
        relativePoseEstimatorButton?.setOnClickListener {
            val intent = Intent(this@MainActivity, RelativePoseEstimatorActivity::class.java)
            startActivity(intent)
        }
    }
}