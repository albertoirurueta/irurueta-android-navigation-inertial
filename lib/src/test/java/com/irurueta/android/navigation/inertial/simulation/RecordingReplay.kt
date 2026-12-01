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
package com.irurueta.android.navigation.inertial.simulation

/**
 * Turns a [Recording] into [SensorFrame] instances, which are converted to synced measurements
 * with the same helpers used for simulated samples, so a device recording and a simulated stream
 * are consumed by identical test code.
 *
 * A frame is emitted for every gyroscope event (the highest-rate and driving sensor), combining it
 * with the latest accelerometer, magnetometer and (when recorded) gravity and rotation vector
 * events seen so far.
 * Events are used as-is (no interpolation). Frames are only emitted once an accelerometer and a
 * magnetometer event have been seen.
 */
object RecordingReplay {

    /**
     * Builds the frames of a recording.
     *
     * @param recording parsed recording.
     * @return frames in time order, one per gyroscope event.
     */
    fun toFrames(recording: Recording): List<SensorFrame> {
        var accelerometer: RecordedEvent? = null
        var magnetometer: RecordedEvent? = null
        var gravity: RecordedEvent? = null
        var rotationVector: RecordedEvent? = null
        val frames = ArrayList<SensorFrame>()
        for (event in recording.events) {
            when (event.sensorType) {
                RecordedSensorType.ACCELEROMETER,
                RecordedSensorType.ACCELEROMETER_UNCALIBRATED -> accelerometer = event

                RecordedSensorType.MAGNETOMETER,
                RecordedSensorType.MAGNETOMETER_UNCALIBRATED -> magnetometer = event

                RecordedSensorType.GRAVITY -> gravity = event

                RecordedSensorType.ROTATION_VECTOR -> rotationVector = event

                RecordedSensorType.GYROSCOPE,
                RecordedSensorType.GYROSCOPE_UNCALIBRATED -> {
                    val acc = accelerometer
                    val mag = magnetometer
                    if (acc != null && mag != null) {
                        frames.add(
                            SensorFrame(
                                event.timestampNs,
                                acc.values,
                                event.values,
                                mag.values,
                                gravity?.values,
                                acc.bias,
                                event.bias,
                                mag.bias,
                                rotationVector?.values
                            )
                        )
                    }
                }
            }
        }
        return frames
    }
}
