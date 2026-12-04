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
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.RecordedEvent
import com.irurueta.android.navigation.inertial.simulation.RecordedSensorType
import com.irurueta.android.navigation.inertial.simulation.Recording
import com.irurueta.android.navigation.inertial.simulation.RecordingReader
import com.irurueta.android.navigation.inertial.simulation.RecordingReplay
import com.irurueta.android.navigation.inertial.simulation.RecordingWriter
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.TruthState
import com.irurueta.geometry.Quaternion
import java.io.File
import java.io.StringReader
import java.io.StringWriter
import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Replays recordings made on a device with the sample app `SensorRecorderActivity` through the
 * library, to obtain figures that a simulation cannot give.
 *
 * Every test that needs a device recording is skipped (JUnit assumption) when the recording is
 * not available, so the regular unit suite does not depend on it. Today the repository holds no
 * device recording, hence those tests are skipped. Each recording is looked up, in this order, in:
 *
 * 1. the file named by a system property or, failing that, an environment variable,
 * 2. a classpath resource under `recordings/` (`lib/src/test/resources/recordings`).
 *
 * |Replay |Property / environment variable |Resource |
 * |---|---|---|
 * |attitude against the rotation vector |`ATTITUDE_RECORDING` |`recordings/device_attitude.csv` |
 * |6DoF pose at rest |`POSE_REST_RECORDING` |`recordings/device_pose_rest.csv` |
 * |6DoF pose, move and stop |`POSE_MOVE_AND_STOP_RECORDING` |`recordings/device_pose_move_and_stop.csv` |
 *
 * When the property or variable is set but does not name a file, the test is skipped as well (the
 * resource is not used as a fallback).
 *
 * ## Attitude replay
 *
 * Device validation of [ComplementaryAttitudeProcessor] against the Android rotation vector (see
 * the "Complementary attitude" documentation page, section "Device validation procedure").
 *
 * The recording must contain a rotation vector stream. It must start with at least 60 s at rest;
 * optionally a step rotation follows. Checks (loose on purpose, the device is the ground truth
 * only up to the rotation vector error): the output is finite, the attitude after the 10 s warm-up
 * stays within [MAX_MEAN_ERROR_DEG] of the rotation vector on average, and the at-rest noise (the
 * standard deviation of the angle to the attitude at the end of the warm-up, between 10 s and 60 s)
 * is not larger than 1.5 times the noise of the rotation vector plus [NOISE_SLACK_DEG].
 *
 * ## Pose replays
 *
 * Two recordings give the drift of the 6DoF pose ([LocalPoseProcessor]) on a real device:
 *
 * - **Rest** (`device_pose_rest.csv`): the phone lies on a table, untouched, for about 60 s.
 *   Start the recording with the phone already on the table. The true displacement is zero, so
 *   the distance of the estimated position from the start position is the drift. The test prints
 *   the final and the maximum drift.
 * - **Move and stop** (`device_pose_move_and_stop.csv`): about 30 s in total. Hold the phone
 *   still for about 5 s, move it about 0.5 m in a straight line, then keep it still (in the hand
 *   or put down) until the end. The stop must last at least the final [SETTLE_WINDOW_S] seconds.
 *   The test prints the position change over the last [SETTLE_WINDOW_S] seconds (which should be
 *   zero: the phone no longer moves, so any change is drift) and the distance travelled (final
 *   and maximum distance from the start position, to compare with the 0.5 m really moved).
 *
 * A recording has no ground-truth attitude, so the attitude given to [LocalPoseProcessor] comes
 * from an attitude source of the library run over the same recording, each configured as
 * `LocalPoseEstimator` configures it without a location:
 *
 * - `rotation-vector`: the recorded Android rotation vector converted to NED. Only when the
 *   recording has that stream.
 * - `complementary`: [ComplementaryAttitudeProcessor] in
 *   [ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING] mode with its defaults.
 * - `kalman`: [KalmanAbsoluteAttitudeProcessor] with the magnetometer, its default noise and no
 *   world magnetic model.
 *
 * The pose starts at the first sample for which the source has an attitude. Every source is
 * replayed twice: with the drift filter (`filter=on`, default [PoseFilterSettings] and default
 * [StationarityDetectorSettings]) and as the plain mechanisation (`filter=off`, no filter
 * settings), so that the figures show what the filter gains. The zero position-displacement
 * update is off (its default). Accelerometer and gyroscope are used as recorded: the bias columns of uncalibrated
 * sensors are subtracted by the processors.
 *
 * One line is printed per source and filter mode, starting with `DEVICE_POSE|`, with the device
 * model and nominal rate of the recording header, the number of samples, the duration, the
 * figures above, the share of samples detected as stationary and the final
 * [LocalPoseProcessor.positionStandardDeviation]. These lines are the figures to copy into the
 * documentation.
 *
 * No drift threshold is asserted on a device recording: none has been measured yet, so any bound
 * would be invented. The only assertions are sanity checks: every source produced a pose for
 * the samples it had an attitude for, every position is finite and time advances; the
 * move-and-stop recording must also be longer than [SETTLE_WINDOW_S]. Drift bounds are asserted
 * on simulated streams in `PoseScenariosTest`.
 *
 * The same replays also run over simulated recordings written and parsed through the recording
 * format, so the replay and its figures are exercised without a device.
 */
@RunWith(RobolectricTestRunner::class)
class DeviceRecordingReplayTest {

    @Test
    fun complementaryAttitude_matchesAndroidRotationVectorOnDeviceRecording() {
        validate(deviceRecording(PROPERTY, RESOURCE))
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
        validate(simulatedRecording(samples, 50))
    }

    /**
     * Drift of the 6DoF pose with the phone resting on a table for about 60 s. Skipped when there
     * is no recording (`POSE_REST_RECORDING` or `recordings/device_pose_rest.csv`). Prints the
     * final and maximum drift from the start position; see the class documentation.
     */
    @Test
    fun localPose_restOnDeviceRecording_reportsDrift() {
        reportRest(deviceRecording(REST_PROPERTY, REST_RESOURCE))
    }

    /**
     * Settling of the 6DoF pose after a hand-held move of about 0.5 m followed by a stop, about
     * 30 s in total. Skipped when there is no recording (`POSE_MOVE_AND_STOP_RECORDING` or
     * `recordings/device_pose_move_and_stop.csv`). Prints the position change over the last
     * [SETTLE_WINDOW_S] seconds and the distance travelled; see the class documentation.
     */
    @Test
    fun localPose_moveAndStopOnDeviceRecording_reportsSettling() {
        reportMoveAndStop(deviceRecording(MOVE_AND_STOP_PROPERTY, MOVE_AND_STOP_RESOURCE))
    }

    /**
     * Rest replay over a simulated 60 s static recording with the errors of a typical phone. It
     * exercises the replay without a device: every source is replayed with and without the
     * filter over all the frames, and with the filter the device is detected as stationary and
     * the drift stays below the one of the plain mechanisation.
     */
    @Test
    fun reportRest_simulatedRecording_reportsEverySourceAndFilterBoundsDrift() {
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(SIMULATED_REST_S), SIMULATED_RATE_HZ,
            ImuErrorModel.TYPICAL_PHONE
        )
        val recording = simulatedRecording(samples, SIMULATED_RATE_HZ)

        val tracks = reportRest(recording)

        assertEquals(SOURCES.size * 2, tracks.size)
        for (source in SOURCES) {
            val filtered = tracks.first { it.source == source && it.filtered }
            val unfiltered = tracks.first { it.source == source && !it.filtered }
            assertEquals(source, samples.size, filtered.size)
            assertEquals(source, samples.size, unfiltered.size)
            assertEquals(source, SIMULATED_REST_S, filtered.durationSeconds, 1e-6)
            assertTrue(
                "$source: stationary share ${filtered.stationaryShare}",
                filtered.stationaryShare > 0.5
            )
            assertEquals(source, 0.0, unfiltered.stationaryShare, 0.0)
            assertTrue(source, filtered.positionStandardDeviation.isFinite())
            assertTrue(source, unfiltered.positionStandardDeviation.isNaN())
            assertTrue(
                "$source: drift ${filtered.maxDistance} m with the filter, " +
                        "${unfiltered.maxDistance} m without",
                filtered.maxDistance < unfiltered.maxDistance
            )
        }
    }

    /**
     * Move-and-stop replay over a simulated recording with error-free sensors: 5 s at rest, a
     * 0.5 m move along east in 2 s, then rest until 30 s. It exercises the replay and its figures
     * without a device. The recorded rotation vector is the true attitude, so with that source
     * the distance travelled must be the 0.5 m of the trajectory and the position must not change
     * once the device has stopped.
     */
    @Test
    fun reportMoveAndStop_simulatedRecording_reportsDistanceAndSettling() {
        val samples = SensorStreamSimulator.simulate(moveAndStop(), SIMULATED_RATE_HZ)
        val recording = simulatedRecording(samples, SIMULATED_RATE_HZ)

        val tracks = reportMoveAndStop(recording)

        assertEquals(SOURCES.size * 2, tracks.size)
        for (track in tracks) {
            assertEquals(track.source, samples.size, track.size)
            assertEquals(track.source, SIMULATED_MOVE_AND_STOP_S, track.durationSeconds, 1e-6)
        }
        for (track in tracks.filter { it.source == ROTATION_VECTOR }) {
            val label = "${track.source}, filtered ${track.filtered}"
            assertEquals(label, MOVE_DISTANCE_M, track.finalDistance, SIMULATED_TOLERANCE_M)
            assertEquals(label, MOVE_DISTANCE_M, track.maxDistance, SIMULATED_TOLERANCE_M)
            assertEquals(
                label, 0.0, track.maxChangeOverLast(SETTLE_WINDOW_S), SIMULATED_TOLERANCE_M
            )
        }
    }

    /**
     * Finds and parses a device recording, or skips the calling test when there is none.
     */
    private fun deviceRecording(property: String, resource: String): Recording {
        val file = findRecording(property, resource)
        assumeTrue(
            "no device recording: set $property or add $resource to the test resources",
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
        val url = DeviceRecordingReplayTest::class.java.classLoader?.getResource(resource)
        return url?.let { File(it.toURI()) }
    }

    /**
     * Writes a simulated stream, with its true attitude as rotation vector, in the recording
     * format and parses it back.
     */
    private fun simulatedRecording(samples: List<SimulatedSample>, rateHz: Int): Recording {
        val text = StringWriter()
        RecordingWriter(text, "simulated", rateHz).use { writer ->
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
        return RecordingReader.read(StringReader(text.toString()))
    }

    /**
     * Rest, then a move of [MOVE_DISTANCE_M] along east with a minimum-jerk profile
     * `p(u) = A (10u³ − 15u⁴ + 6u⁵)`, `u = (t − t0) / T`, then rest. Velocity and acceleration
     * are zero at both ends of the move. Attitude is constant (flat).
     */
    private fun moveAndStop(): Trajectory = object : Trajectory {
        override val durationSeconds = SIMULATED_MOVE_AND_STOP_S

        override fun truthAt(t: Double): TruthState {
            val u = progress(t)
            val u2 = u * u
            return TruthState(
                Quaternion(1.0, 0.0, 0.0, 0.0),
                doubleArrayOf(
                    MOVE_DISTANCE_M * u2 * u * (10.0 - 15.0 * u + 6.0 * u2), 0.0, 0.0
                ),
                doubleArrayOf(
                    MOVE_DISTANCE_M * u2 * (30.0 - 60.0 * u + 30.0 * u2) / MOVE_DURATION_S,
                    0.0,
                    0.0
                )
            )
        }

        override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

        override fun accelerationEnu(t: Double): DoubleArray {
            val u = progress(t)
            return doubleArrayOf(
                MOVE_DISTANCE_M * u * (60.0 - 180.0 * u + 120.0 * u * u) /
                        (MOVE_DURATION_S * MOVE_DURATION_S),
                0.0,
                0.0
            )
        }

        private fun progress(t: Double) = ((t - MOVE_START_S) / MOVE_DURATION_S).coerceIn(0.0, 1.0)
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

    /**
     * Replays a rest recording with every source and filter mode, prints the final and maximum
     * drift from the start position and applies the sanity checks.
     */
    private fun reportRest(recording: Recording): List<PoseTrack> {
        val tracks = replayPose(recording)
        for (track in tracks) {
            println(
                "%s|final drift=%.4f m|max drift=%.4f m%s".format(
                    prefix("rest", recording, track), track.finalDistance, track.maxDistance,
                    suffix(track)
                )
            )
        }
        return tracks
    }

    /**
     * Replays a move-and-stop recording with every source and filter mode, prints the position
     * change over the last [SETTLE_WINDOW_S] seconds (between its ends, and the largest one from
     * its start) and the distance travelled, and applies the sanity checks.
     */
    private fun reportMoveAndStop(recording: Recording): List<PoseTrack> {
        val tracks = replayPose(recording)
        for (track in tracks) {
            assertTrue(
                "recording lasts ${track.durationSeconds} s, not longer than $SETTLE_WINDOW_S s",
                track.durationSeconds > SETTLE_WINDOW_S
            )
            println(
                ("%s|change over last %.0f s=%.4f m|max change over last %.0f s=%.4f m" +
                        "|final distance from start=%.4f m|max distance from start=%.4f m%s").format(
                    prefix("move-and-stop", recording, track),
                    SETTLE_WINDOW_S, track.changeOverLast(SETTLE_WINDOW_S),
                    SETTLE_WINDOW_S, track.maxChangeOverLast(SETTLE_WINDOW_S),
                    track.finalDistance, track.maxDistance, suffix(track)
                )
            )
        }
        return tracks
    }

    private fun prefix(scenario: String, recording: Recording, track: PoseTrack) =
        "DEVICE_POSE|%s|%s|%d Hz|%s|filter=%s|n=%d|duration=%.2f s".format(
            scenario, recording.deviceModel, recording.rateHz, track.source,
            if (track.filtered) "on" else "off", track.size, track.durationSeconds
        )

    private fun suffix(track: PoseTrack) =
        "|stationary=%.1f %%|position std=%.4f m".format(
            100.0 * track.stationaryShare, track.positionStandardDeviation
        )

    /**
     * Replays a recording through [LocalPoseProcessor] once per attitude source and filter mode
     * (see the class documentation) and checks that every track is usable.
     */
    private fun replayPose(recording: Recording): List<PoseTrack> {
        val frames = RecordingReplay.toFrames(recording)
        assertTrue("recording has no complete frame", frames.isNotEmpty())
        val tracks = ArrayList<PoseTrack>()
        for (source in SOURCES) {
            if (source == ROTATION_VECTOR && frames.none { it.rotationVector != null }) continue
            for (filtered in booleanArrayOf(true, false)) {
                val track = replayPose(frames, source, filtered)
                assertTrue("$source: no pose", track.size > 1)
                assertTrue("$source: non finite position", track.isFinite())
                assertTrue("$source: time does not advance", track.durationSeconds > 0.0)
                tracks.add(track)
            }
        }
        return tracks
    }

    private fun replayPose(frames: List<SensorFrame>, source: String, filtered: Boolean): PoseTrack {
        val attitude = attitudeSource(source)
        val settings = if (filtered) {
            PoseFilterSettings(zeroPositionDisplacementUpdateEnabled = false)
        } else {
            null
        }
        val processor = LocalPoseProcessor(
            filterSettings = settings,
            stationarityDetectorSettings = StationarityDetectorSettings()
        )
        val track = PoseTrack(source, filtered)
        val displacement = DoubleArray(3)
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
            track.add(frame.timestampNs, displacement, processor.isStationary)
        }
        track.positionStandardDeviation = processor.positionStandardDeviation
        return track
    }

    /**
     * Builds a new attitude source returning the body-to-NED attitude of a frame, or `null` when
     * it has none yet. Sources are configured as `LocalPoseEstimator` does without a location.
     */
    private fun attitudeSource(name: String): (SensorFrame) -> Quaternion? {
        if (name == ROTATION_VECTOR) {
            return { frame ->
                frame.rotationVector?.let { ENUtoNEDConverter.convertAndReturnNew(toQuaternion(it)) }
            }
        }
        if (name == KALMAN) {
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
        val complementary =
            ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING)
        return { frame ->
            if (complementary.process(frame.toAccelerometerGyroscopeMagnetometer())) {
                Quaternion(complementary.fusedAttitude)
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
     * Positions of one replay: the displacement from the start position in the local navigation
     * frame (NED, meters) after every sample, with its time.
     */
    private class PoseTrack(val source: String, val filtered: Boolean) {
        var positionStandardDeviation = Double.NaN

        private val timesNs = ArrayList<Long>()
        private val positions = ArrayList<DoubleArray>()
        private var stationaryCount = 0

        val size: Int
            get() = positions.size

        val durationSeconds: Double
            get() = (timesNs.last() - timesNs.first()) * 1e-9

        val stationaryShare: Double
            get() = stationaryCount.toDouble() / positions.size

        /** Distance from the start position at the end, in meters. */
        val finalDistance: Double
            get() = Metrics.positionError(positions.last(), ORIGIN)

        /** Largest distance from the start position, in meters. */
        val maxDistance: Double
            get() = positions.maxOf { Metrics.positionError(it, ORIGIN) }

        fun add(timestampNs: Long, displacement: DoubleArray, stationary: Boolean) {
            timesNs.add(timestampNs)
            positions.add(displacement.copyOf())
            if (stationary) stationaryCount++
        }

        fun isFinite(): Boolean = positions.all { p -> p.all { it.isFinite() } } &&
                timesNs.zipWithNext().all { (a, b) -> b > a }

        /** Distance between the positions at the start and at the end of the last [seconds]. */
        fun changeOverLast(seconds: Double): Double =
            Metrics.positionError(positions.last(), positions[windowStart(seconds)])

        /** Largest distance, during the last [seconds], from the position at their start. */
        fun maxChangeOverLast(seconds: Double): Double {
            val start = windowStart(seconds)
            return (start until positions.size).maxOf {
                Metrics.positionError(positions[it], positions[start])
            }
        }

        private fun windowStart(seconds: Double): Int {
            val from = timesNs.last() - (seconds * 1e9).toLong()
            return timesNs.indexOfFirst { it >= from }
        }

        private companion object {
            val ORIGIN = DoubleArray(3)
        }
    }

    private companion object {
        const val PROPERTY = "ATTITUDE_RECORDING"
        const val RESOURCE = "recordings/device_attitude.csv"
        const val REST_PROPERTY = "POSE_REST_RECORDING"
        const val REST_RESOURCE = "recordings/device_pose_rest.csv"
        const val MOVE_AND_STOP_PROPERTY = "POSE_MOVE_AND_STOP_RECORDING"
        const val MOVE_AND_STOP_RESOURCE = "recordings/device_pose_move_and_stop.csv"
        const val WARM_UP_S = 10.0
        const val AT_REST_S = 60.0
        const val MAX_MEAN_ERROR_DEG = 15.0
        const val NOISE_SLACK_DEG = 0.05

        /** Final part of the move-and-stop recording during which the device no longer moves. */
        const val SETTLE_WINDOW_S = 10.0

        const val ROTATION_VECTOR = "rotation-vector"
        const val COMPLEMENTARY = "complementary"
        const val KALMAN = "kalman"
        val SOURCES = listOf(ROTATION_VECTOR, COMPLEMENTARY, KALMAN)

        const val SIMULATED_RATE_HZ = 50
        const val SIMULATED_REST_S = 60.0
        const val SIMULATED_MOVE_AND_STOP_S = 30.0
        const val MOVE_START_S = 5.0
        const val MOVE_DURATION_S = 2.0
        const val MOVE_DISTANCE_M = 0.5

        /** Tolerance of the simulated move-and-stop figures with the true attitude. */
        const val SIMULATED_TOLERANCE_M = 0.01
    }
}
