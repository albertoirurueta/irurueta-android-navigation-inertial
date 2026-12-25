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

import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.view.WindowManager
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.compose.foundation.isSystemInDarkTheme
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.platform.ComposeView
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import java.io.BufferedOutputStream
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit

/**
 * Sample screen of the fused location experiment: it estimates the position of a hand held phone
 * in a floor plan from the inertial sensors and Wi-Fi RTT ranges to access points of known
 * position, and shows it next to the Wi-Fi only position (see [FusedLocationSession]).
 *
 * The plan is the bundled sample plan (`floor_plan_sample.txt`) until the user opens another file
 * (see [FusedFloorPlanParser] for the format). Starting asks for the permissions of
 * [RttPermissions]; a device without Wi-Fi RTT still runs, with the inertial sensors alone and an
 * explanation on screen. While running, the screen can record the sensors, ranges, fixes and
 * checkpoints to `getExternalFilesDir(null)/recordings/<name>_fused.csv`, a file the library tests
 * replay. A recording exists only inside a run, because ranges arrive only while running: recording
 * with the run stopped starts the run first, and stopping the run stops the recording (see
 * [recordAction]).
 *
 * The run stops when the screen is paused, as the pose screen does. The state is read and written on
 * the main thread only; the session publishes on the main thread at a coalesced rate.
 */
class FusedLocationActivity : AppCompatActivity(), SensorEventListener {

    /**
     * State rendered by [FusedLocationScreen].
     */
    private var screenState by mutableStateOf(FusedLocationScreenState())

    /**
     * Session of the loaded plan, or `null` while there is no plan.
     */
    private var session: FusedLocationSession? = null

    /**
     * Executor of the callbacks of the RTT platform API and of the ranging retries.
     */
    private val rttExecutor: ScheduledExecutorService = Executors.newSingleThreadScheduledExecutor()

    /**
     * Looks for nearby access points while the screen is visible, or `null` on a device without Wi-Fi RTT.
     */
    private var scanner: WifiAccessPointScanner? = null

    /**
     * Trail of the fused position.
     */
    private val trail = PositionTrail()

    /**
     * Calibration stored by the calibration experiment screen, or `null`.
     */
    private var storedCalibration: CalibrationResult? = null

    /**
     * Index in the plan of the checkpoint the next tap marks.
     */
    private var nextCheckpoint = 0

    /**
     * Thread of the sensor recording, or `null` when not recording.
     */
    private var recorderThread: HandlerThread? = null

    /**
     * Writer of the recording in progress, or `null`.
     */
    private var recordingWriter: SensorRecordingWriter? = null

    /**
     * `true` while a recording waits for the run to start, which can need the answer to a permission
     * request.
     */
    private var recordWhenStarted = false

    /**
     * Requests the permissions that ranging needs and starts the run once they are answered.
     */
    private val permissionRequest =
        registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
            refreshPermissions()
            if (RttPermissions.hasAll(this)) {
                startSession()
            } else {
                recordWhenStarted = false
            }
        }

    /**
     * Reads the plan file chosen by the user.
     */
    private val planPicker =
        registerForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
            if (uri != null) {
                loadPlanFromUri(uri)
            }
        }

    /**
     * Sets the Compose content of [FusedLocationScreen], reads the stored calibration and loads the
     * sample plan.
     *
     * @param savedInstanceState previously saved state, not used: the screen starts stopped.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        storedCalibration = readStoredCalibration()
        screenState = screenState.copy(
            calibrationAvailable = storedCalibration != null,
            rttSupported = RttPermissions.isRttSupported(this),
            permissionsGranted = RttPermissions.hasAll(this)
        )
        if (RttPermissions.isRttSupported(this)) {
            scanner = WifiAccessPointScanner(this, { canScan() }) { screenState = screenState.copy(nearby = it) }
        }
        setContentView(
            ComposeView(this).apply {
                setContent {
                    MaterialTheme(
                        colorScheme = if (isSystemInDarkTheme()) darkColorScheme() else lightColorScheme()
                    ) {
                        FusedLocationScreen(screenState, actions())
                    }
                }
            }
        )
        SystemBarInsets.apply(this)
        loadSamplePlan()
    }

    /**
     * Looks for access points again, if the permissions are granted.
     */
    override fun onResume() {
        super.onResume()
        refreshPermissions()
    }

    /**
     * Stops the run and the recording, so that nothing keeps running in the background.
     */
    override fun onPause() {
        stopRecording()
        session?.stop()
        scanner?.stop()
        super.onPause()
    }

    /**
     * Releases the executor of the RTT callbacks.
     */
    override fun onDestroy() {
        session?.stop()
        rttExecutor.shutdown()
        super.onDestroy()
    }

    /**
     * Forwards a sensor event to the recording. It runs on the recorder thread.
     *
     * @param event sensor event delivered by Android.
     */
    override fun onSensorChanged(event: SensorEvent) {
        val type = SensorRecorderActivity.SENSOR_TYPES[event.sensor.type] ?: return
        session?.recordSensor(type, event.timestamp, event.values.copyOf(SENSOR_VALUES))
    }

    /**
     * Accuracy changes are not recorded, so nothing is done.
     *
     * @param sensor sensor whose accuracy changed.
     * @param accuracy new accuracy of the sensor.
     */
    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // not needed
    }

    /**
     * Builds the events of the screen, each one handled by this activity.
     *
     * @return the actions bound to this activity.
     */
    private fun actions() = FusedLocationScreenActions(
        onStartStop = { startStop() },
        onReset = { reset() },
        onRecordToggle = { toggleRecording() },
        onMarkCheckpoint = { markCheckpoint() },
        onOptionsChange = { changeOptions(it) },
        onCalibrationChange = {
            changeOptions(screenState.options.copy(calibration = if (it) storedCalibration else null))
        },
        onUseSamplePlan = { loadSamplePlan() },
        onOpenPlan = { planPicker.launch(arrayOf("*/*")) }
    )

    /**
     * Starts the run, asking for the missing permissions first, or stops it together with the
     * recording: a recording that went on without the run would have no ranges.
     */
    private fun startStop() {
        val current = session ?: return
        if (current.running) {
            stopRecording()
            current.stop()
            return
        }
        val missing = RttPermissions.missing(this)
        if (missing.isNotEmpty() && RttPermissions.isRttSupported(this)) {
            permissionRequest.launch(missing)
        } else {
            startSession()
        }
    }

    /**
     * Starts the session and reports an estimator that cannot start. Once started, it starts the
     * recording that was waiting for the run, if any.
     */
    private fun startSession() {
        val current = session ?: return
        val record = recordWhenStarted
        recordWhenStarted = false
        screenState = screenState.copy(message = null)
        if (!current.start()) {
            screenState = screenState.copy(message = "The estimator could not start: sensors are missing")
        } else if (record) {
            startRecording()
        }
    }

    /**
     * Handles the record button as [recordAction] tells: with the run stopped it starts the run and
     * records once it is running, so that no recording is left without ranges.
     */
    private fun toggleRecording() {
        val current = session ?: return
        when (recordAction(current.running, recordingWriter != null)) {
            RecordAction.STOP_RECORDING -> stopRecording()
            RecordAction.RECORD -> startRecording()
            RecordAction.START_RUN_AND_RECORD -> {
                recordWhenStarted = true
                startStop()
            }
        }
    }

    /**
     * Clears the run: positions, trail, counters and checkpoint progress.
     */
    private fun reset() {
        trail.clear()
        nextCheckpoint = 0
        session?.reset()
        screenState = screenState.copy(
            trail = emptyList(), markedCheckpointIds = emptySet(), nextCheckpointId = nextCheckpointId()
        )
    }

    /**
     * Marks the next checkpoint of the plan.
     */
    private fun markCheckpoint() {
        val plan = screenState.plan ?: return
        val checkpoint = plan.checkpoints.getOrNull(nextCheckpoint) ?: return
        if (session?.markCheckpoint(checkpoint.id) == true) {
            nextCheckpoint++
            screenState = screenState.copy(
                markedCheckpointIds = screenState.markedCheckpointIds + checkpoint.id,
                nextCheckpointId = nextCheckpointId()
            )
        }
    }

    /**
     * Applies new options to the screen and to the session (which restarts its estimator if running).
     *
     * @param options new options.
     */
    private fun changeOptions(options: FusedLocationOptions) {
        screenState = screenState.copy(options = options)
        session?.options = options
        // the session clears its state, with the errors of the checkpoints, when the options change
        trail.clear()
        nextCheckpoint = 0
        screenState = screenState.copy(
            trail = emptyList(), markedCheckpointIds = emptySet(), nextCheckpointId = nextCheckpointId()
        )
    }

    /**
     * Loads the bundled sample plan.
     */
    private fun loadSamplePlan() {
        try {
            val text = assets.open(SAMPLE_PLAN).bufferedReader().use { it.readText() }
            loadPlan(text, "Sample plan")
        } catch (e: IOException) {
            screenState = screenState.copy(message = "The sample plan could not be read")
        }
    }

    /**
     * Loads the plan file chosen by the user.
     *
     * @param uri document to read.
     */
    private fun loadPlanFromUri(uri: Uri) {
        try {
            val text = contentResolver.openInputStream(uri)?.bufferedReader()?.use { it.readText() }
            if (text == null) {
                screenState = screenState.copy(message = "The plan file could not be opened")
            } else {
                loadPlan(text, uri.lastPathSegment ?: "plan file")
            }
        } catch (e: IOException) {
            screenState = screenState.copy(message = "The plan file could not be read")
        }
    }

    /**
     * Parses a plan and replaces the session by one over it. A plan that is not valid is reported
     * and the current one is kept.
     *
     * @param text content of the plan file.
     * @param name name shown to the user.
     */
    private fun loadPlan(text: String, name: String) {
        val plan = try {
            FusedFloorPlanParser.parse(text)
        } catch (e: IllegalArgumentException) {
            screenState = screenState.copy(message = "Invalid plan: ${e.message}")
            return
        }
        stopRecording()
        session?.stop()
        session?.stateListener = null
        val source = createSource(plan)
        val created = FusedLocationSession(
            plan, source, LocalPoseFusionEstimator.Factory(this)
        )
        created.options = screenState.options
        created.stateListener = { onState(it) }
        session = created
        trail.clear()
        nextCheckpoint = 0
        screenState = screenState.copy(
            plan = plan, planName = name, ui = created.state, trail = emptyList(),
            markedCheckpointIds = emptySet(), nextCheckpointId = plan.checkpoints.firstOrNull()?.id, message = null
        )
    }

    /**
     * Creates the ranging source of a plan: Wi-Fi RTT when the device supports it, else one that
     * never delivers a range.
     *
     * @param plan plan whose access points are ranged.
     * @return the source.
     */
    private fun createSource(plan: FusedFloorPlan): RttRangingSource =
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P && RttPermissions.isRttSupported(this)) {
            AndroidRttRangingSource(
                AndroidWifiRttBackend.create(this), plan.accessPoints.map { it.id }, rttExecutor
            ) { task -> scheduleRangingRetry(task) }
        } else {
            NoRttRangingSource()
        }

    /**
     * Runs a ranging retry on [rttExecutor] after [RANGING_RETRY_MS].
     *
     * @param task retry to run.
     */
    private fun scheduleRangingRetry(task: () -> Unit) {
        try {
            rttExecutor.schedule(task, RANGING_RETRY_MS, TimeUnit.MILLISECONDS)
        } catch (ignored: RejectedExecutionException) {
            // the screen was destroyed while a request was being answered
        }
    }

    /**
     * Receives the state published by the session.
     *
     * @param ui new state.
     */
    private fun onState(ui: FusedLocationUiState) {
        if (ui.running) {
            trail.add(ui.fused.x, ui.fused.y)
        }
        screenState = screenState.copy(ui = ui, trail = trail.snapshot())
        updateKeepScreenOn()
    }

    /**
     * Keeps the display on while the screen runs or records (see [keepsScreenOn]): when the display
     * turns off the screen is paused, which stops both.
     */
    private fun updateKeepScreenOn() {
        if (keepsScreenOn(screenState)) {
            window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        } else {
            window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        }
    }

    /**
     * Starts recording sensors, ranges, fixes and checkpoints to a new file. A name or storage that
     * is not valid is reported and nothing starts.
     */
    private fun startRecording() {
        val current = session ?: return
        val sensorManager = getSystemService(SENSOR_SERVICE) as SensorManager
        val file: File
        val writer: SensorRecordingWriter
        try {
            file = SensorRecordingFiles.resolve(
                getExternalFilesDir(null)?.let { File(it, "recordings") },
                "", defaultFileName(), SensorRecordingFiles.FUSED_SUFFIX
            )
            writer = SensorRecordingWriter(
                BufferedOutputStream(FileOutputStream(file)), Build.MODEL, RECORDING_RATE_HZ
            )
        } catch (e: IllegalArgumentException) {
            screenState = screenState.copy(message = "Cannot record: ${e.message}")
            return
        } catch (e: IOException) {
            screenState = screenState.copy(message = "Cannot record: ${e.message}")
            return
        }
        val thread = HandlerThread("fused-recorder").apply { start() }
        recorderThread = thread
        recordingWriter = writer
        current.setRecorder(writer)
        val handler = Handler(thread.looper)
        val periodUs = MICROS_PER_SECOND / RECORDING_RATE_HZ
        for (type in SensorRecorderActivity.SENSOR_TYPES.keys) {
            sensorManager.getDefaultSensor(type)?.let {
                sensorManager.registerListener(this, it, periodUs, handler)
            }
        }
        screenState = screenState.copy(recording = true, recordingPath = file.absolutePath, message = null)
        updateKeepScreenOn()
    }

    /**
     * Stops the recording, if any: unregisters the sensors, detaches the writer from the session and
     * closes the file on the recorder thread, never on the main thread.
     */
    private fun stopRecording() {
        val writer = recordingWriter ?: return
        val thread = recorderThread
        (getSystemService(SENSOR_SERVICE) as SensorManager).unregisterListener(this)
        session?.setRecorder(null)
        recordingWriter = null
        recorderThread = null
        if (thread != null) {
            Handler(thread.looper).post {
                try {
                    writer.close()
                } catch (ignored: IOException) {
                    // the file is left as written
                }
                thread.quitSafely()
            }
        }
        screenState = screenState.copy(recording = false)
        updateKeepScreenOn()
    }

    /**
     * Reads the calibration stored by the calibration experiment screen.
     *
     * @return the result, or `null` if there is none or it cannot be read.
     */
    private fun readStoredCalibration(): CalibrationResult? = try {
        CalibrationResultStore(CalibrationResultStore.defaultFile(filesDir)).restore()
    } catch (e: IOException) {
        null
    } catch (e: IllegalArgumentException) {
        null
    }

    /**
     * Updates the permission flag and, with the permissions, looks for access points.
     */
    private fun refreshPermissions() {
        val granted = RttPermissions.hasAll(this)
        screenState = screenState.copy(permissionsGranted = granted)
        if (granted) {
            scanner?.start()
        }
    }

    /**
     * Tells whether a Wi-Fi scan is worth the ranges lost during it: not while enough access points answer
     * to give a position.
     *
     * @return `true` to scan.
     */
    private fun canScan(): Boolean =
        !screenState.ui.running || screenState.ui.answeringCount < PlanCoverage.MIN_ACCESS_POINTS

    /**
     * Identifier of the checkpoint the next tap marks.
     *
     * @return the identifier, or `null` when all are marked or there is no plan.
     */
    private fun nextCheckpointId(): String? =
        screenState.plan?.checkpoints?.getOrNull(nextCheckpoint)?.id

    /**
     * Builds the default name of a recording from the local time.
     *
     * @return name with the `.csv` extension.
     */
    private fun defaultFileName() =
        SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date()) + SensorRecordingFiles.EXTENSION

    /**
     * Ranging source of a device without Wi-Fi RTT: it never delivers a range.
     */
    private class NoRttRangingSource : RttRangingSource {
        override var listener: RttRangingSource.Listener? = null

        override fun start() {
            // nothing to start
        }

        override fun stop() {
            // nothing to stop
        }
    }

    private companion object {
        /** Name of the bundled plan in the assets. */
        const val SAMPLE_PLAN = "floor_plan_sample.txt"

        /** Delay before ranging again after a request without any valid range, in milliseconds. */
        const val RANGING_RETRY_MS = 1_000L

        /** Rate the recorded sensors are asked for, in Hz. */
        const val RECORDING_RATE_HZ = 200

        /** Microseconds in a second. */
        const val MICROS_PER_SECOND = 1_000_000

        /** Values copied from each sensor event. */
        const val SENSOR_VALUES = 3
    }
}
