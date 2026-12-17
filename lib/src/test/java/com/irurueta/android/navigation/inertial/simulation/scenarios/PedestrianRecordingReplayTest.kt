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
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.simulation.RecordedEvent
import com.irurueta.android.navigation.inertial.simulation.RecordedSensorType
import com.irurueta.android.navigation.inertial.simulation.Recording
import com.irurueta.android.navigation.inertial.simulation.RecordingReader
import com.irurueta.android.navigation.inertial.simulation.RecordingReplay
import com.irurueta.android.navigation.inertial.simulation.RecordingWriter
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.geometry.Quaternion
import java.io.File
import java.io.StringReader
import java.io.StringWriter
import java.util.logging.Logger
import kotlin.math.hypot
import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Replays walking recordings made on a device with the sample app `SensorRecorderActivity`
 * through [LocalPoseProcessor] with [PedestrianSettings] (issue #62): the step count and the
 * distance of a measured line, and the closure of a loop.
 *
 * **Not measured on a device.** The repository holds no pedestrian recording, so the two device
 * tests are skipped (JUnit assumption) and the unit suite does not depend on them. A recording is
 * looked up, in this order, in the file named by a system property or an environment variable
 * and, failing that, in a classpath resource under `recordings/`:
 *
 * |Replay |Property / environment variable |Resource |
 * |---|---|---|
 * |line of [LINE_METERS] m |`PDR_LINE_RECORDING` |`recordings/pdr-line-20m.csv` |
 * |loop that ends where it started |`PDR_LOOP_RECORDING` |`recordings/pdr-loop.csv` |
 *
 * ## How to record
 *
 * - **Line**: mark a straight line of exactly 20 m, hold the phone in front of you as to read
 *   it, stand still for about 3 s, walk the line at a normal pace and stand still again. The
 *   recording must hold the accelerometer, gyroscope and magnetometer, and preferably the rotation
 *   vector (used as the attitude source; otherwise the Kalman attitude with the magnetometer).
 * - **Loop**: the same but a closed path (for example around a block) that ends at the start
 *   point.
 *
 * ## Checks
 *
 * Tolerances are stated here and were not tuned: the step count must lie between
 * [MIN_STEP_LENGTH_METERS] and [MAX_STEP_LENGTH_METERS] meters per step of the distance walked
 * (the plausible adult range, so a step is not missed by half or counted twice), the distance of
 * the line within [LINE_TOLERANCE] of 20 m, and the loop closure (distance between the end and the
 * start over the path length) at most [LOOP_CLOSURE_TOLERANCE]. The figures are logged with the
 * prefix `PDR_DEVICE|`.
 *
 * The same replay runs over a simulated walk written and parsed through the recording format
 * ([simulatedLine_replay_countsStepsAndMeasuresDistance]) so that it is exercised without a
 * device.
 */
@RunWith(RobolectricTestRunner::class)
class PedestrianRecordingReplayTest {

    @Test
    fun deviceLine_replay_countsStepsAndMeasuresTheDistance() {
        val recording = deviceRecording(LINE_PROPERTY, LINE_RESOURCE)

        val result = replay(RecordingReplay.toFrames(recording))

        LOGGER.info(result.line("line"))
        assertTrue("no step counted", result.steps > 0)
        val stepLength = LINE_METERS / result.steps
        assertTrue(
            "step length $stepLength m",
            stepLength in MIN_STEP_LENGTH_METERS..MAX_STEP_LENGTH_METERS
        )
        assertEquals(LINE_METERS, result.finalDistance, LINE_METERS * LINE_TOLERANCE)
    }

    @Test
    fun deviceLoop_replay_closesTheLoop() {
        val recording = deviceRecording(LOOP_PROPERTY, LOOP_RESOURCE)

        val result = replay(RecordingReplay.toFrames(recording))

        LOGGER.info(result.line("loop"))
        assertTrue("no step counted", result.steps > 0)
        assertTrue("path ${result.path} m", result.path > 0.0)
        val closure = result.finalDistance / result.path
        assertTrue("closure $closure", closure <= LOOP_CLOSURE_TOLERANCE)
    }

    @Test
    fun simulatedLine_replay_countsStepsAndMeasuresDistance() {
        val data = PedestrianScenarioSupport.scenario(SIMULATED_RATE_HZ, 1L, 0.0)
        val samples = data.samples.filter {
            (it.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * 1e-9 <= SIMULATED_SECONDS
        }
        val trueSeconds = (samples.last().timestampNs -
                SensorStreamSimulator.START_TIMESTAMP_NS) * 1e-9
        val trueDistance = data.trajectory.distanceWalkedAt(trueSeconds)
        val trueSteps = data.trajectory.stepTimesSeconds().count { it <= trueSeconds }
        val text = StringWriter()
        RecordingWriter(text, "simulated", SIMULATED_RATE_HZ).use { writer ->
            for (s in samples) {
                val q = s.truth.attitude
                val sign = if (q.a < 0.0) -1.0 else 1.0
                writer.write(
                    RecordedEvent(
                        RecordedSensorType.ROTATION_VECTOR, s.timestampNs,
                        doubleArrayOf(sign * q.b, sign * q.c, sign * q.d)
                    )
                )
                writer.writeSamples(listOf(s))
            }
        }
        val recording = RecordingReader.read(StringReader(text.toString()))

        val result = replay(RecordingReplay.toFrames(recording))

        LOGGER.info(result.line("simulated line") +
                "|true distance %.2f m|true steps $trueSteps".format(trueDistance))
        assertTrue("steps ${result.steps} true $trueSteps", result.steps > 0)
        assertEquals(trueSteps.toDouble(), result.steps.toDouble(), trueSteps * SIMULATED_STEP_TOLERANCE)
        assertEquals(trueDistance, result.finalDistance, trueDistance * LINE_TOLERANCE)
    }

    private fun deviceRecording(property: String, resource: String): Recording {
        val file = findRecording(property, resource)
        assumeTrue(
            "no device recording (not measured on a device): set $property or add $resource " +
                    "to the test resources",
            file != null
        )
        return RecordingReader.read(checkNotNull(file))
    }

    private fun findRecording(property: String, resource: String): File? {
        val path = System.getProperty(property) ?: System.getenv(property)
        if (path != null) {
            val file = File(path)
            return if (file.isFile) file else null
        }
        val url = PedestrianRecordingReplayTest::class.java.classLoader?.getResource(resource)
        return url?.let { File(it.toURI()) }
    }

    /**
     * Replays the frames through a processor with the pedestrian dead reckoning, with the
     * rotation vector as attitude when the recording has it and the Kalman attitude otherwise.
     */
    private fun replay(frames: List<SensorFrame>): Result {
        assertTrue("recording has no complete frame", frames.isNotEmpty())
        val attitude = attitudeSource(frames.any { it.rotationVector != null })
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            pedestrianSettings = PedestrianSettings()
        )
        val displacement = DoubleArray(3)
        var path = 0.0
        var previousNorth = 0.0
        var previousEast = 0.0
        var started = false
        for (frame in frames) {
            val q = attitude(frame) ?: continue
            val measurement = frame.toAccelerometerGyroscope()
            processor.process(
                q,
                checkNotNull(measurement.accelerometerMeasurement),
                checkNotNull(measurement.gyroscopeMeasurement),
                frame.timestampNs
            )
            processor.getNedDisplacement(displacement)
            if (started) {
                path += hypot(displacement[0] - previousNorth, displacement[1] - previousEast)
            }
            started = true
            previousNorth = displacement[0]
            previousEast = displacement[1]
        }
        assertTrue("no pose", started)
        assertTrue("non finite position", displacement.all { it.isFinite() })
        return Result(
            processor.stepCount,
            hypot(displacement[0], displacement[1]),
            path,
            processor.pedestrianUpdateCount
        )
    }

    private fun attitudeSource(hasRotationVector: Boolean): (SensorFrame) -> Quaternion? {
        if (hasRotationVector) {
            return { frame ->
                frame.rotationVector?.let { ENUtoNEDConverter.convertAndReturnNew(toQuaternion(it)) }
            }
        }
        val kalman = KalmanAbsoluteAttitudeProcessor(
            useMagnetometer = true,
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false
        )
        kalman.useWorldMagneticModel = false
        return { frame ->
            if (kalman.process(frame.toAccelerometerGyroscopeMagnetometer())) {
                Quaternion(kalman.bodyAttitude)
            } else {
                null
            }
        }
    }

    private fun toQuaternion(rv: DoubleArray): Quaternion {
        val w2 = 1.0 - rv[0] * rv[0] - rv[1] * rv[1] - rv[2] * rv[2]
        val w = if (w2 > 0.0) sqrt(w2) else 0.0
        val q = Quaternion(w, rv[0], rv[1], rv[2])
        q.normalize()
        return q
    }

    /**
     * Outcome of a replay.
     *
     * @property steps steps counted as walking.
     * @property finalDistance horizontal distance between the end and the start, in meters.
     * @property path length of the estimated horizontal path, in meters.
     * @property updates pedestrian updates applied to the filter.
     */
    private class Result(
        val steps: Int,
        val finalDistance: Double,
        val path: Double,
        val updates: Int
    ) {
        fun line(name: String) =
            "PDR_DEVICE|$name|steps $steps|final distance %.2f m|path %.2f m|updates $updates".format(
                finalDistance, path
            )
    }

    private companion object {
        val LOGGER: Logger = Logger.getLogger(PedestrianRecordingReplayTest::class.java.name)

        const val LINE_PROPERTY = "PDR_LINE_RECORDING"
        const val LINE_RESOURCE = "recordings/pdr-line-20m.csv"
        const val LOOP_PROPERTY = "PDR_LOOP_RECORDING"
        const val LOOP_RESOURCE = "recordings/pdr-loop.csv"
        const val LINE_METERS = 20.0
        const val LINE_TOLERANCE = 0.2
        const val LOOP_CLOSURE_TOLERANCE = 0.15
        const val MIN_STEP_LENGTH_METERS = 0.4
        const val MAX_STEP_LENGTH_METERS = 1.0
        const val SIMULATED_RATE_HZ = 50
        const val SIMULATED_SECONDS = 10.0
        const val SIMULATED_STEP_TOLERANCE = 0.3
    }
}
