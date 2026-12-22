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

import android.annotation.SuppressLint
import android.content.Intent
import android.location.Location
import android.os.Bundle
import androidx.appcompat.app.AppCompatActivity
import androidx.compose.material3.MaterialTheme
import androidx.compose.ui.platform.ComposeView
import com.irurueta.android.navigation.inertial.app.R

/**
 * Hosts [CalibrationExperimentScreen]: a device experiment that runs one calibrator, saves and
 * restores its result in the app storage (`filesDir/calibration/accelerometer.properties`),
 * compares Android calibrated sensors, uncalibrated sensors with Android bias and the library
 * calibration with and without its noise profile, and shares the metrics as text or JSON through the share sheet.
 *
 * All logic lives in [CalibrationExperimentViewModel]; this activity wires the Android sensors,
 * storage and share sheet, and stops everything in [onPause].
 *
 * The magnetometer can only be calibrated with the location of the device (see
 * [AndroidCalibrationRunner]), so the fine location permission is requested when it has not been
 * granted, and each calibration reads the last known location when it starts. Without the
 * permission, or without a known location, the calibration has no magnetometer block.
 */
class CalibrationExperimentActivity : AppCompatActivity() {

    /**
     * View model holding the logic and state of the screen, or null before [onCreate]. It lives
     * as long as this activity instance and is not retained across configuration changes.
     */
    private var viewModel: CalibrationExperimentViewModel? = null

    /**
     * Service used to read the last known location, created on first use.
     */
    private var locationService: LocationService? = null

    /**
     * Requests the fine location permission. Nothing is done when the answer arrives: the
     * location is read when a calibration starts.
     */
    private val locationPermissionService = LocationPermissionService(this) { }

    /**
     * Creates the view model, connects the Android sensors, storage and share sheet to it, sets
     * the Compose content of [CalibrationExperimentScreen] and pads it by the system-bar insets
     * (see [SystemBarInsets]) so that the title bar and the navigation bar do not cover it.
     *
     * @param savedInstanceState previous state, not used: the calibration result is restored from
     * storage on demand.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val deviceInfoReader = DeviceInfoReader(this)
        val model = CalibrationExperimentViewModel(
            calibrationRunner = AndroidCalibrationRunner(
                this,
                location = ::lastKnownLocation,
                temperatureCelsius = { deviceInfoReader.batteryTemperatureCelsius() }
            ),
            experimentEngine = AndroidExperimentEngine(this),
            store = CalibrationResultStore(CalibrationResultStore.defaultFile(filesDir)),
            messages = ExperimentMessages(
                sensorUnavailable = getString(R.string.experiment_sensor_unavailable),
                noCalibration = getString(R.string.experiment_no_calibration),
                noNoiseProfile = getString(R.string.experiment_no_noise_profile),
                noSavedResult = getString(R.string.experiment_no_saved_result),
                storageFailed = { getString(R.string.experiment_storage_failed, it) }
            ),
            variantName = { getString(it.labelRes()) },
            deviceInfo = { deviceInfoReader.read() },
            postToUi = { runOnUiThread(it) }
        )
        viewModel = model
        val events = CalibrationExperimentEvents(
            onStartCalibration = model::startCalibration,
            onStopCalibration = model::stopCalibration,
            onSaveResult = model::saveResult,
            onRestoreResult = model::restoreResult,
            onProtocolSelected = model::selectProtocol,
            onAttitudeFilterSelected = model::selectAttitudeFilter,
            onStartExperiment = model::startExperiment,
            onStopExperiment = model::stopExperiment,
            onExportText = { share(model.buildReport()?.toText()) },
            onExportJson = { share(model.buildReport()?.toJson()) }
        )
        setContentView(
            ComposeView(this).apply {
                setContent {
                    MaterialTheme {
                        CalibrationExperimentScreen(state = model.state, events = events)
                    }
                }
            }
        )
        SystemBarInsets.apply(this)

        if (!locationPermissionService.hasFineLocationPermission()) {
            locationPermissionService.requestFineLocationPermission()
        }
    }

    /**
     * Stops the calibrator and the experiment, so no sensor keeps running in the background.
     */
    override fun onPause() {
        viewModel?.stopCalibration()
        viewModel?.stopExperiment()
        super.onPause()
    }

    /**
     * Reads the last known location of the device, used by a calibration for the norms of gravity
     * and of the magnetic field.
     *
     * @return the location, or null without the fine location permission or when none is known.
     */
    @SuppressLint("MissingPermission")
    private fun lastKnownLocation(): Location? {
        if (!locationPermissionService.hasFineLocationPermission()) {
            return null
        }
        val service = locationService ?: LocationService(this).also { locationService = it }
        return service.getLastKnownLocation()
    }

    /**
     * Opens the system share sheet to send a report as plain text.
     *
     * @param content text to share (the report as text or JSON); nothing is shared when null,
     * which happens when there is no report to export.
     */
    private fun share(content: String?) {
        if (content == null) {
            return
        }
        val send = Intent(Intent.ACTION_SEND).apply {
            type = "text/plain"
            putExtra(Intent.EXTRA_TEXT, content)
        }
        startActivity(Intent.createChooser(send, getString(R.string.experiment_share_title)))
    }
}
