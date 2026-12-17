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

import android.app.Activity
import android.content.Intent
import android.os.Bundle
import android.view.View
import androidx.appcompat.app.AppCompatActivity
import com.irurueta.android.navigation.inertial.app.R

/**
 * Launcher screen of the sample app. It shows one button per screen of the app and starts the
 * screen of the pressed button:
 *
 * - 3DoF attitude ([AttitudeActivity]): the orientation of the device as a rotating cube;
 * - 6DoF pose ([LocalPoseEstimatorActivity]): orientation and position as a cube fixed in a
 *   virtual scene;
 * - sensor recorder ([SensorRecorderActivity]): raw sensor samples written to files;
 * - calibration experiment ([CalibrationExperimentActivity]): measures whether a calibration
 *   improves the two results above;
 * - fused location ([FusedLocationActivity]): position on a floor plan from the inertial sensors and
 *   Wi-Fi RTT ranges.
 *
 * Every screen is started without intent extras: each one offers its own options (attitude source,
 * renderer, stored calibration) on screen. The launcher itself estimates nothing.
 */
class MainActivity : AppCompatActivity() {

    /**
     * Inflates the launcher layout, pads it by the system-bar insets (see [SystemBarInsets]) so
     * that the title bar does not cover the first button, and binds each button to the screen it
     * starts.
     *
     * @param savedInstanceState state saved by a previous instance, or `null`. The launcher keeps
     * no state of its own.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        SystemBarInsets.apply(this)

        bind(R.id.attitude_button, AttitudeActivity::class.java)
        bind(R.id.local_pose_estimator_button, LocalPoseEstimatorActivity::class.java)
        bind(R.id.sensor_recorder_button, SensorRecorderActivity::class.java)
        bind(R.id.calibration_experiment_button, CalibrationExperimentActivity::class.java)
        bind(R.id.fused_location_button, FusedLocationActivity::class.java)
    }

    /**
     * Makes a button start a screen when it is pressed.
     *
     * @param buttonId identifier of the button in the launcher layout.
     * @param screen activity started by the button.
     */
    private fun bind(buttonId: Int, screen: Class<out Activity>) {
        findViewById<View>(buttonId).setOnClickListener {
            startActivity(Intent(this, screen))
        }
    }
}
