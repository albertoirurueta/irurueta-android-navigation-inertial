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
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.RecordingReader
import com.irurueta.android.navigation.inertial.simulation.RecordingReplay
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.geometry.Quaternion
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.RecordedEvent
import com.irurueta.android.navigation.inertial.simulation.RecordedSensorType
import com.irurueta.android.navigation.inertial.simulation.Recording
import com.irurueta.android.navigation.inertial.simulation.RecordingWriter
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import java.io.File
import java.io.StringReader
import java.io.StringWriter
import kotlin.math.sqrt
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeNotNull
import org.junit.Assume.assumeTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Device validation of [ComplementaryAttitudeProcessor] against the Android rotation vector, using
 * a recording made with the sample app `SensorRecorderActivity` (see the "Complementary attitude"
 * documentation page, section "Device validation procedure").
 *
 * The test is skipped (JUnit assumption) when no recording is available, so the regular unit suite
 * does not depend on it. The recording is looked up, in this order, in:
 *
 * 1. the file named by the system property or environment variable `ATTITUDE_RECORDING`,
 * 2. the classpath resource `recordings/device_attitude.csv` (`lib/src/test/resources`).
 *
 * The recording must contain a rotation vector stream. It must start with at least 60 s at rest;
 * optionally a step rotation follows. Checks (loose on purpose, the device is the ground truth
 * only up to the rotation vector error): the output is finite, the attitude after the 10 s warm-up
 * stays within [MAX_MEAN_ERROR_DEG] of the rotation vector on average, and the at-rest noise (the
 * standard deviation of the angle to the attitude at the end of the warm-up, between 10 s and 60 s)
 * is not larger than 1.5 times the noise of the rotation vector plus [NOISE_SLACK_DEG].
 */
@RunWith(RobolectricTestRunner::class)
class DeviceRecordingReplayTest {

    private fun findRecording(): File? {
        val path = System.getProperty(PROPERTY) ?: System.getenv(PROPERTY)
        if (path != null) {
            val file = File(path)
            return if (file.isFile) file else null
        }
        val url = DeviceRecordingReplayTest::class.java.classLoader?.getResource(RESOURCE)
        return url?.let { File(it.toURI()) }
    }

    private fun toQuaternion(rv: DoubleArray): Quaternion {
        val w2 = 1.0 - rv[0] * rv[0] - rv[1] * rv[1] - rv[2] * rv[2]
        val w = if (w2 > 0.0) sqrt(w2) else 0.0
        val q = Quaternion(w, rv[0], rv[1], rv[2])
        q.normalize()
        return q
    }

    @Test
    fun complementaryAttitude_matchesAndroidRotationVectorOnDeviceRecording() {
        val file = findRecording()
        assumeNotNull(file)
        validate(RecordingReader.read(file!!))
    }

    /**
     * Same validation over a simulated 70 s static recording written and parsed through the
     * recording format, so the replay logic is exercised even without a device recording. The
     * rotation vector is the ground truth of the simulation.
     */
    @Test
    fun validate_simulatedRecordingWithRotationVector_passes() {
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(70.0), 50, ImuErrorModel.TYPICAL_PHONE
        )
        val text = StringWriter()
        RecordingWriter(text, "simulated", 50).use { writer ->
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
        validate(RecordingReader.read(StringReader(text.toString())))
    }

    private fun validate(recording: Recording) {
        val frames: List<SensorFrame> = RecordingReplay.toFrames(recording).filter { it.rotationVector != null }
        assumeTrue("recording has no rotation vector stream", frames.isNotEmpty())

        val processor = ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING)
        val t0 = frames.first().timestampNs
        val estimates = ArrayList<Quaternion>()
        val references = ArrayList<Quaternion>()
        val times = ArrayList<Double>()
        for (frame in frames) {
            if (!processor.process(frame.toAccelerometerGyroscopeMagnetometer())) continue
            val enu = Quaternion()
            ENUtoNEDConverter.convert(processor.fusedAttitude, enu)
            estimates.add(enu)
            references.add(toQuaternion(frame.rotationVector!!))
            times.add((frame.timestampNs - t0) * 1e-9)
        }
        assertTrue("no estimates", estimates.isNotEmpty())

        val warmUp = times.indexOfFirst { it >= WARM_UP_S }
        assertTrue("recording shorter than the warm-up", warmUp >= 0)
        val errors = DoubleArray(estimates.size - warmUp) {
            Metrics.attitudeErrorRad(estimates[warmUp + it], references[warmUp + it])
        }
        for (e in errors) assertTrue("non finite error", e.isFinite())
        val meanErrorDeg = Math.toDegrees(errors.average())

        val end = times.indexOfLast { it <= AT_REST_S }.coerceAtLeast(warmUp + 1)
        val complementaryNoise = Math.toDegrees(
            Metrics.noiseAtRest(DoubleArray(end - warmUp) {
                Metrics.attitudeErrorRad(estimates[warmUp + it], estimates[warmUp])
            })
        )
        val referenceNoise = Math.toDegrees(
            Metrics.noiseAtRest(DoubleArray(end - warmUp) {
                Metrics.attitudeErrorRad(references[warmUp + it], references[warmUp])
            })
        )
        println(
            "Device ${recording.deviceModel}: mean error vs rotation vector $meanErrorDeg deg, " +
                    "noise at rest complementary $complementaryNoise deg, rotation vector $referenceNoise deg"
        )
        assertTrue("mean error $meanErrorDeg deg", meanErrorDeg < MAX_MEAN_ERROR_DEG)
        assertTrue(
            "noise $complementaryNoise deg vs rotation vector $referenceNoise deg",
            complementaryNoise <= 1.5 * referenceNoise + NOISE_SLACK_DEG
        )
    }

    private companion object {
        const val PROPERTY = "ATTITUDE_RECORDING"
        const val RESOURCE = "recordings/device_attitude.csv"
        const val WARM_UP_S = 10.0
        const val AT_REST_S = 60.0
        const val MAX_MEAN_ERROR_DEG = 15.0
        const val NOISE_SLACK_DEG = 0.05
    }
}
