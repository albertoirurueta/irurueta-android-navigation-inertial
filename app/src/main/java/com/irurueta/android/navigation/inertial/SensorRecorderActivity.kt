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

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.os.Looper
import androidx.appcompat.app.AppCompatActivity
import androidx.compose.material3.MaterialTheme
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.platform.ComposeView
import java.io.BufferedOutputStream
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Sample screen that records the raw accelerometer, gyroscope, magnetometer, gravity and Android rotation vector
 * streams to a CSV file (see [SensorRecordingWriter]) so they can be replayed in the library tests.
 *
 * Sensor callbacks are delivered on a dedicated background thread, which also writes the file,
 * so the main thread never does I/O. The file is flushed on stop and in [onPause] (which also
 * stops an ongoing recording). Output goes to `getExternalFilesDir(null)/recordings/`.
 *
 * It records sensor lines only and its behaviour does not change: Wi-Fi ranges, fixes and
 * checkpoints are recorded by the fused location screen, which uses the same
 * [SensorRecordingFiles] naming with [SensorRecordingFiles.FUSED_SUFFIX].
 */
class SensorRecorderActivity : AppCompatActivity(), SensorEventListener {

    /**
     * State rendered by [SensorRecorderScreen]: phase, selected rate, file name, sample count and
     * the error of a recording that could not start. Read and written on the main thread only.
     */
    private var state by mutableStateOf(RecorderUiState())

    /**
     * Background thread that receives the sensor events and writes the file, or `null` when no
     * recording is running. It is quit by [stop] once the writer is closed.
     */
    private var thread: HandlerThread? = null

    /**
     * Handler bound to [thread], used to register the sensor listeners and to post the events
     * that flush and close the file, or `null` when no recording is running.
     */
    private var handler: Handler? = null

    /**
     * Writer of the recording in progress, or `null` when the screen is not recording. Set by
     * [start] and cleared by [stop] on the main thread, and read on the recorder thread to drop
     * the events that arrive after a stop.
     */
    // written on the main thread, read on the recorder thread
    @Volatile
    private var writer: SensorRecordingWriter? = null

    /**
     * Handler bound to the main looper, used to refresh the sample count shown on screen every
     * [STATUS_PERIOD_MS] while recording.
     */
    private val mainHandler = Handler(Looper.getMainLooper())

    /**
     * Sets the Compose content of [SensorRecorderScreen] with a default file name and pads it by
     * the system-bar and keyboard insets (see [SystemBarInsets]) so that the title bar, the
     * navigation bar and the keyboard do not cover it, in particular the file-name field while
     * it is edited.
     *
     * @param savedInstanceState previously saved state, not used: the screen starts idle with a
     * new default file name.
     */
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        state = state.copy(fileName = defaultFileName())
        setContentView(
            ComposeView(this).apply {
                setContent {
                    MaterialTheme {
                        SensorRecorderScreen(
                            state = state,
                            onRateSelected = { state = state.copy(rateHz = it) },
                            onFileNameChange = { state = state.copy(fileName = it) },
                            onStartStop = { if (writer == null) start() else stop() }
                        )
                    }
                }
            }
        )
        SystemBarInsets.apply(this)
    }

    /**
     * Stops an ongoing recording, so that the file is flushed and closed when the screen is
     * paused.
     */
    override fun onPause() {
        stop()
        super.onPause()
    }

    /**
     * Starts a recording: resolves the output file in `recordings/` from the typed name (the
     * default name is used when it is blank), opens its writer, starts the recorder thread and
     * registers a listener for each available sensor of [SENSOR_TYPES] at the selected rate. The
     * rate is converted into a sampling period in microseconds, which is what Android expects.
     *
     * When the name is not valid (a path separator, control characters) or the file cannot be
     * created, nothing is started: the screen stays idle and shows the reason as its error.
     */
    private fun start() {
        val sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager
        val rate = state.rateHz
        val file: File
        val newWriter: SensorRecordingWriter
        try {
            file = SensorRecordingFiles.resolve(
                getExternalFilesDir(null)?.let { File(it, "recordings") },
                state.fileName,
                defaultFileName()
            )
            newWriter = SensorRecordingWriter(
                BufferedOutputStream(FileOutputStream(file)), Build.MODEL, rate
            )
        } catch (e: IllegalArgumentException) {
            state = state.copy(phase = RecorderPhase.IDLE, error = e.message)
            return
        } catch (e: IOException) {
            state = state.copy(phase = RecorderPhase.IDLE, error = e.message)
            return
        }
        val newThread = HandlerThread("sensor-recorder").apply { start() }
        val newHandler = Handler(newThread.looper)
        writer = newWriter
        thread = newThread
        handler = newHandler
        state = state.copy(
            phase = RecorderPhase.RECORDING, sampleCount = 0, filePath = file.absolutePath,
            error = null
        )

        val periodUs = 1_000_000 / rate
        for (type in SENSOR_TYPES.keys) {
            sensorManager.getDefaultSensor(type)?.let {
                sensorManager.registerListener(this, it, periodUs, newHandler)
            }
        }
        scheduleStatusUpdate()
    }

    /**
     * Stops the recording, if any: unregisters the sensor listeners and, on the recorder thread
     * and after the events already queued, flushes and closes the file, then quits that thread.
     * The final sample count is shown once the file is closed. Does nothing when not recording.
     */
    private fun stop() {
        val currentWriter = writer ?: return
        val currentThread = thread
        val sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager
        sensorManager.unregisterListener(this)
        writer = null
        mainHandler.removeCallbacksAndMessages(null)
        // flush and close on the recorder thread, after pending events, never on the main thread
        handler?.post {
            val count = currentWriter.count
            currentWriter.close()
            currentThread?.quitSafely()
            mainHandler.post { state = state.copy(sampleCount = count) }
        }
        handler = null
        thread = null
        state = state.copy(phase = RecorderPhase.STOPPED)
    }

    /**
     * Posts the next refresh of the sample count shown on screen, every [STATUS_PERIOD_MS], for as
     * long as a recording is running. The chain ends when [stop] clears the writer.
     */
    private fun scheduleStatusUpdate() {
        mainHandler.postDelayed({
            writer?.let {
                state = state.copy(sampleCount = it.count)
                scheduleStatusUpdate()
            }
        }, STATUS_PERIOD_MS)
    }

    /**
     * Writes a sensor event to the file. It runs on the recorder thread. Only the sensors of
     * [SENSOR_TYPES] are written, under their label in the file; the first three values of the
     * event are copied, as the accelerometer, gyroscope, magnetometer and gravity have three
     * components and the rotation vector is recorded with its first three components. An event
     * whose timestamp does not increase is dropped.
     *
     * @param event sensor event delivered by Android.
     */
    override fun onSensorChanged(event: SensorEvent) {
        val currentWriter = writer ?: return
        val type = SENSOR_TYPES[event.sensor.type] ?: return
        try {
            currentWriter.write(type, event.timestamp, event.values.copyOf(3))
        } catch (ignored: IllegalArgumentException) {
            // non increasing timestamp: drop the event
        }
    }

    /**
     * Accuracy changes are not recorded, so nothing is done.
     *
     * @param sensor sensor whose accuracy changed.
     * @param accuracy new accuracy of the sensor, as defined by [SensorManager].
     */
    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // not needed
    }

    /**
     * Builds the default name of a recording from the current local time, as `yyyyMMdd-HHmmss.csv`.
     *
     * @return default file name, without folder.
     */
    private fun defaultFileName() =
        SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date()) + ".csv"

    companion object {
        /**
         * Selectable sampling rates in Hz.
         */
        val RATES_HZ = intArrayOf(50, 100, 200, 500)

        /**
         * Period, in milliseconds, of the refresh of the sample count while recording.
         */
        private const val STATUS_PERIOD_MS = 500L

        /**
         * Sensor types recorded, mapped to the label each one has in the file. Shared with the
         * fused location screen, which records the same sensors.
         */
        internal val SENSOR_TYPES = mapOf(
            Sensor.TYPE_ACCELEROMETER to "ACCELEROMETER",
            Sensor.TYPE_GYROSCOPE to "GYROSCOPE",
            Sensor.TYPE_MAGNETIC_FIELD to "MAGNETOMETER",
            Sensor.TYPE_GRAVITY to "GRAVITY",
            Sensor.TYPE_ROTATION_VECTOR to "ROTATION_VECTOR"
        )
    }
}
