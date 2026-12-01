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
 */
class SensorRecorderActivity : AppCompatActivity(), SensorEventListener {

    private var state by mutableStateOf(RecorderUiState())

    private var thread: HandlerThread? = null
    private var handler: Handler? = null
    // written on the main thread, read on the recorder thread
    @Volatile
    private var writer: SensorRecordingWriter? = null
    private val mainHandler = Handler(Looper.getMainLooper())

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
    }

    override fun onPause() {
        stop()
        super.onPause()
    }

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

    private fun scheduleStatusUpdate() {
        mainHandler.postDelayed({
            writer?.let {
                state = state.copy(sampleCount = it.count)
                scheduleStatusUpdate()
            }
        }, STATUS_PERIOD_MS)
    }

    override fun onSensorChanged(event: SensorEvent) {
        val currentWriter = writer ?: return
        val type = SENSOR_TYPES[event.sensor.type] ?: return
        try {
            currentWriter.write(type, event.timestamp, event.values.copyOf(3))
        } catch (ignored: IllegalArgumentException) {
            // non increasing timestamp: drop the event
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // not needed
    }

    private fun defaultFileName() =
        SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date()) + ".csv"

    companion object {
        /**
         * Selectable sampling rates in Hz.
         */
        val RATES_HZ = intArrayOf(50, 100, 200, 500)

        private const val STATUS_PERIOD_MS = 500L

        private val SENSOR_TYPES = mapOf(
            Sensor.TYPE_ACCELEROMETER to "ACCELEROMETER",
            Sensor.TYPE_GYROSCOPE to "GYROSCOPE",
            Sensor.TYPE_MAGNETIC_FIELD to "MAGNETOMETER",
            Sensor.TYPE_GRAVITY to "GRAVITY",
            Sensor.TYPE_ROTATION_VECTOR to "ROTATION_VECTOR"
        )
    }
}
