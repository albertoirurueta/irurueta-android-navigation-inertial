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

import android.location.Location
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscopeMagnetometer
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Ground-truth pose scenarios for [LocalPoseProcessor] at 50, 200 and 500 Hz, 10 s each, from five
 * start attitudes: flat, upright portrait, yaw 90°, upright + yaw 90° and
 * [ScenarioSupport.distinctStart].
 *
 * Three trajectories are run: static, translation along east and back, and a translation on the
 * three axes while the device rotates. The estimated displacement is compared with the truth at
 * every sample in two frames: the local NED frame fixed at the start
 * ([LocalPoseProcessor.getNedDisplacement]) and the gravity-aligned start frame of
 * [LocalPoseProcessor.poseTransformation], whose heading is the heading of the device at the
 * first sample. Velocity is compared in the start frame.
 *
 * Three attitude sources feed the processor:
 *
 * - **True attitude** (`sample.truth.attitude` converted to body-to-NED). It isolates the pose
 *   mechanisation: the position error must stay below 1 cm at every sample and at 10 s, for every
 *   start attitude and rate.
 * - **[ComplementaryAttitudeProcessor]** in `TILT_AND_HEADING` mode, fed with the ideal
 *   accelerometer, gyroscope and magnetometer, as the estimator feeds it. 1 cm is asserted where
 *   it holds; elsewhere the measured bound is asserted, and it is a limit of the attitude source.
 * - **[KalmanAbsoluteAttitudeProcessor]** with magnetometer, through its body-to-NED
 *   `bodyAttitude`, in the same way (static and translation-and-return scenarios).
 *
 * The same complementary and Kalman scenarios are run without magnetometer (#50):
 * `ComplementaryAttitudeProcessor` in `TILT_ONLY` mode and `KalmanAbsoluteAttitudeProcessor` with
 * `useMagnetometer = false`, both through the accelerometer + gyroscope `process` overload. At
 * rest they meet the same 1 cm bound. In the translation scenarios they do NOT meet the bounds of
 * the magnetometer versions (the position error is 4 to 8 times larger: 8.0, 10.5 and 16.8 m
 * instead of 1.97, 1.29 and 3.64 m): that is recorded as `@Ignore`d tests asserting the correct
 * bounds, next to tests asserting the measured ones. Their heading is arbitrary, so
 * [AttitudeRunner] aligns it to the truth at the first estimate; the comparison therefore checks
 * the tilt and the pose mechanisation, while heading drift is the subject of
 * [NoMagnetometerScenariosTest].
 *
 * A restart scenario checks that [LocalPoseProcessor.reset] begins again from the configured
 * initial location after the position has drifted.
 *
 * Every run prints one `POSE|...` table line.
 *
 * These scenarios use ideal sensors and the pure mechanisation (no filter). The drift with
 * consumer-grade sensor errors, with and without the error-state filter and its zero-velocity
 * updates (#17), is covered by [PoseDriftScenariosTest].
 */
@RunWith(RobolectricTestRunner::class)
class PoseScenariosTest {

    @Test
    fun trueAttitude_static_positionAndSpeedStayBelowOneCentimeter() {
        checkAll("static", TRUE_ATTITUDE, POSITION_TOLERANCE, SPEED_TOLERANCE) { start ->
            Trajectories.staticAt(start, DURATION_SECONDS)
        }
    }

    @Test
    fun trueAttitude_translationAndReturn_positionErrorStaysBelowOneCentimeter() {
        checkAll("translationAndReturn", TRUE_ATTITUDE, POSITION_TOLERANCE, SPEED_TOLERANCE) {
            translationAndReturn(it)
        }
    }

    @Test
    fun trueAttitude_translationWithRotation_positionErrorStaysBelowOneCentimeter() {
        checkAll("translationWithRotation", TRUE_ATTITUDE, POSITION_TOLERANCE, SPEED_TOLERANCE) {
            translationWithRotation(it)
        }
    }

    @Test
    fun trueAttitude_flatStarts_startFrameMatchesInitialDeviceAxes() {
        // Independent check of the start frame: for a device lying flat the start frame is the
        // initial device frame, so the published translation must be the true displacement
        // expressed in the device axes of the first sample, whatever the yaw.
        for (yawDegrees in doubleArrayOf(0.0, 90.0, 200.0)) {
            val start = ScenarioSupport.axisAngle(UP, Math.toRadians(yawDegrees))
            val samples = SensorStreamSimulator.simulate(translationAndReturn(start), 200)
            val processor = LocalPoseProcessor()
            for (sample in samples) {
                processor.process(
                    ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude),
                    accelerometer(sample),
                    sample.timestampNs
                )
                val expected = SensorStreamSimulator.rotateToDevice(start, sample.truth.positionEnu)
                val error =
                    Metrics.positionError(processor.poseTransformation.translation, expected)
                assertTrue(
                    "yaw $yawDegrees: start frame error $error m", error < POSITION_TOLERANCE
                )
            }
        }
    }

    @Test
    fun complementary_static_positionAndSpeedStayBelowOneCentimeter() {
        checkAll("static", COMPLEMENTARY, POSITION_TOLERANCE, SPEED_TOLERANCE) { start ->
            Trajectories.staticAt(start, DURATION_SECONDS)
        }
    }

    @Test
    fun complementary_translationAndReturn_positionErrorStaysBelowMeasuredBound() {
        // 1 cm does not hold here because of the attitude source, not of the pose mechanisation:
        // see the comment of the bounds
        checkAll(
            "translationAndReturn",
            COMPLEMENTARY,
            COMPLEMENTARY_TRANSLATION_POSITION_BOUND,
            COMPLEMENTARY_TRANSLATION_VELOCITY_BOUND
        ) { translationAndReturn(it) }
    }

    @Test
    fun complementary_translationWithRotation_positionErrorStaysBelowMeasuredBound() {
        // 1 cm does not hold here because of the attitude source, not of the pose mechanisation:
        // see the comment of the bounds
        checkAll(
            "translationWithRotation",
            COMPLEMENTARY,
            COMPLEMENTARY_ROTATION_POSITION_BOUND,
            COMPLEMENTARY_ROTATION_VELOCITY_BOUND
        ) { translationWithRotation(it) }
    }

    @Test
    fun kalman_static_positionAndSpeedStayBelowOneCentimeter() {
        // also guards the attitude convention: with the inverse (NED-to-body) attitude the
        // upright start would not cancel gravity
        checkAll("static", KALMAN, POSITION_TOLERANCE, SPEED_TOLERANCE) {
            Trajectories.staticAt(it, DURATION_SECONDS)
        }
    }

    @Test
    fun kalman_translationAndReturn_positionErrorStaysBelowMeasuredBound() {
        // 1 cm does not hold here because of the attitude source: see the comment of the bounds
        checkAll(
            "translationAndReturn",
            KALMAN,
            KALMAN_TRANSLATION_POSITION_BOUND,
            KALMAN_TRANSLATION_VELOCITY_BOUND
        ) { translationAndReturn(it) }
    }

    @Test
    fun complementaryTiltOnly_static_positionAndSpeedStayBelowOneCentimeter() {
        checkAll("static", COMPLEMENTARY_TILT_ONLY, POSITION_TOLERANCE, SPEED_TOLERANCE) { start ->
            Trajectories.staticAt(start, DURATION_SECONDS)
        }
    }

    /**
     * Known limit without magnetometer (#50), not met today: asserts the bound of the version with
     * magnetometer. Measured 7.99 to 8.01 m (maximum, reached at 10 s).
     */
    @Ignore(
        "Known limit (#50): without magnetometer the complementary tilt-only source reads the " +
                "linear acceleration of the translation as tilt with no magnetic reference to " +
                "limit it: 8.0 m instead of the 1.97 m of the version with magnetometer"
    )
    @Test
    fun complementaryTiltOnly_translationAndReturn_positionErrorStaysBelowBoundWithMagnetometer() {
        checkAll(
            "translationAndReturn",
            COMPLEMENTARY_TILT_ONLY,
            COMPLEMENTARY_TRANSLATION_POSITION_BOUND,
            COMPLEMENTARY_TRANSLATION_VELOCITY_BOUND
        ) { translationAndReturn(it) }
    }

    @Test
    fun complementaryTiltOnly_translationAndReturn_positionErrorStaysBelowMeasuredBound() {
        checkAll(
            "translationAndReturn",
            COMPLEMENTARY_TILT_ONLY,
            TILT_ONLY_TRANSLATION_POSITION_BOUND,
            TILT_ONLY_TRANSLATION_VELOCITY_BOUND
        ) { translationAndReturn(it) }
    }

    /**
     * Known limit without magnetometer (#50), not met today: asserts the bound of the version with
     * magnetometer. Measured 16.7 to 16.8 m (maximum, reached at 10 s).
     */
    @Ignore(
        "Known limit (#50): without magnetometer the complementary tilt-only source reads the " +
                "linear acceleration of the translation as tilt with no magnetic reference to " +
                "limit it: 16.8 m instead of the 3.64 m of the version with magnetometer"
    )
    @Test
    fun complementaryTiltOnly_translationWithRotation_positionErrorStaysBelowBoundWithMagnetometer() {
        checkAll(
            "translationWithRotation",
            COMPLEMENTARY_TILT_ONLY,
            COMPLEMENTARY_ROTATION_POSITION_BOUND,
            COMPLEMENTARY_ROTATION_VELOCITY_BOUND
        ) { translationWithRotation(it) }
    }

    @Test
    fun complementaryTiltOnly_translationWithRotation_positionErrorStaysBelowMeasuredBound() {
        checkAll(
            "translationWithRotation",
            COMPLEMENTARY_TILT_ONLY,
            TILT_ONLY_ROTATION_POSITION_BOUND,
            TILT_ONLY_ROTATION_VELOCITY_BOUND
        ) { translationWithRotation(it) }
    }

    @Test
    fun kalmanWithoutMagnetometer_static_positionAndSpeedStayBelowOneCentimeter() {
        checkAll("static", KALMAN_NO_MAGNETOMETER, POSITION_TOLERANCE, SPEED_TOLERANCE) {
            Trajectories.staticAt(it, DURATION_SECONDS)
        }
    }

    /**
     * Known limit without magnetometer (#50), not met today: asserts the bound of the version with
     * magnetometer. Measured 10.46 to 10.48 m (maximum, reached at 10 s).
     */
    @Ignore(
        "Known limit (#50): without magnetometer the Kalman source reads the linear " +
                "acceleration of the translation as tilt with no magnetic reference to limit " +
                "it: 10.5 m instead of the 1.29 m of the version with magnetometer"
    )
    @Test
    fun kalmanWithoutMagnetometer_translationAndReturn_positionErrorStaysBelowBoundWithMagnetometer() {
        checkAll(
            "translationAndReturn",
            KALMAN_NO_MAGNETOMETER,
            KALMAN_TRANSLATION_POSITION_BOUND,
            KALMAN_TRANSLATION_VELOCITY_BOUND
        ) { translationAndReturn(it) }
    }

    @Test
    fun kalmanWithoutMagnetometer_translationAndReturn_positionErrorStaysBelowMeasuredBound() {
        checkAll(
            "translationAndReturn",
            KALMAN_NO_MAGNETOMETER,
            KALMAN_NO_MAGNETOMETER_TRANSLATION_POSITION_BOUND,
            KALMAN_NO_MAGNETOMETER_TRANSLATION_VELOCITY_BOUND
        ) { translationAndReturn(it) }
    }

    @Test
    fun reset_afterDrift_restartsFromInitialLocation() {
        val location = Location("simulation").apply {
            latitude = LATITUDE_DEGREES
            longitude = LONGITUDE_DEGREES
            altitude = HEIGHT_METERS
        }
        val processor = LocalPoseProcessor(location)
        val displacement = DoubleArray(3)
        val frame = NEDFrame()

        // an accelerometer bias makes the position drift quadratically with time
        val biased = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(RESTART_DRIFT_SECONDS),
            200,
            ImuErrorModel(accelerometerBias = doubleArrayOf(0.2, -0.1, 0.1))
        )
        for (sample in biased) {
            processor.process(
                ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude),
                accelerometer(sample),
                sample.timestampNs
            )
        }
        processor.getNedDisplacement(displacement)
        val drift = Metrics.positionError(displacement, DoubleArray(3))
        assertTrue("position did not drift: $drift m", drift > RESTART_MIN_DRIFT_METERS)
        assertTrue(processor.getNedFrame(frame))
        assertTrue(
            "frame did not move: ${frame.height} m",
            Math.abs(frame.height - HEIGHT_METERS) > LOCATION_HEIGHT_TOLERANCE
        )

        processor.reset()

        assertStartsAtInitialLocation("after reset", processor)

        // a static stream, whose timestamps start again below the last one processed
        val static = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 200)
        assertFalse(
            processor.process(
                ENUtoNEDConverter.convertAndReturnNew(static[0].truth.attitude),
                accelerometer(static[0]),
                static[0].timestampNs
            )
        )
        assertStartsAtInitialLocation("first sample after reset", processor)

        assertTrue(
            processor.process(
                ENUtoNEDConverter.convertAndReturnNew(static[1].truth.attitude),
                accelerometer(static[1]),
                static[1].timestampNs
            )
        )
        // one sample later only the mismatch between the WGS84 gravity at the location and the
        // standard gravity of the simulator has been integrated: far below a millimeter
        processor.getNedDisplacement(displacement)
        assertTrue(Metrics.positionError(displacement, DoubleArray(3)) < 1e-3)
    }

    private fun translationAndReturn(start: Quaternion): Trajectory =
        Trajectories.slowTranslationAndReturn(1.0, DURATION_SECONDS, start)

    private fun translationWithRotation(start: Quaternion): Trajectory =
        Trajectories.translationWithRotation(
            amplitudesMeters = doubleArrayOf(1.0, 0.5, 0.25),
            periodsSeconds = doubleArrayOf(10.0, 5.0, 2.5),
            axis = doubleArrayOf(1.0, 2.0, 3.0),
            rateRadPerSec = 0.5,
            start = start,
            duration = DURATION_SECONDS
        )

    /**
     * Runs a scenario for every start attitude and rate, prints its table lines and asserts the
     * bounds on the position error (in both frames) and on the velocity error.
     */
    private fun checkAll(
        scenario: String,
        source: String,
        positionBound: Double,
        velocityBound: Double,
        trajectory: (Quaternion) -> Trajectory
    ) {
        for ((startName, start) in startAttitudes()) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val samples = SensorStreamSimulator.simulate(trajectory(start), rate)
                val run = run(samples, attitudeSource(source))
                println(
                    ("POSE|%s|%s|%d Hz|%s|n=%d|position error max=%.6f m" +
                            "|final position error=%.6f m|start frame error max=%.6f m" +
                            "|final start frame error=%.6f m|velocity error max=%.6f m/s" +
                            "|final speed=%.6f m/s").format(
                        scenario, startName, rate, source, run.count, run.maxNedError,
                        run.finalNedError, run.maxStartError, run.finalStartError,
                        run.maxVelocityError, run.finalSpeed
                    )
                )
                val label = "$scenario, $startName, $rate Hz, $source"
                assertEquals("$label: sample count", samples.size, run.count)
                assertEquals(
                    "$label: duration", DURATION_SECONDS, run.elapsedSeconds, 1e-6
                )
                assertTrue(
                    "$label: position error ${run.maxNedError} m in local NED",
                    run.maxNedError < positionBound
                )
                assertTrue(
                    "$label: position error ${run.maxStartError} m in the start frame",
                    run.maxStartError < positionBound
                )
                assertTrue(
                    "$label: velocity error ${run.maxVelocityError} m/s",
                    run.maxVelocityError < velocityBound
                )
            }
        }
    }

    /**
     * Feeds a stream to a new [LocalPoseProcessor] using the attitude of [source] and compares the
     * displacement and velocity with the truth after every sample.
     *
     * The pose starts at the first sample for which the source has an attitude; the truth is
     * taken relative to that sample, and its velocity is the initial velocity of the processor.
     */
    private fun run(
        samples: List<SimulatedSample>,
        source: (SimulatedSample) -> Quaternion?
    ): PoseRun {
        val result = PoseRun()
        var processor: LocalPoseProcessor? = null
        var startFrame: StartFrame? = null
        val estimatedNed = DoubleArray(3)
        val estimatedVelocity = DoubleArray(3)
        for (sample in samples) {
            val attitude = source(sample) ?: continue
            val truth = sample.truth
            val frame = startFrame
                ?: StartFrame(truth.attitude, truth.positionEnu, sample.timestampNs)
                    .also { startFrame = it }
            val current = processor ?: LocalPoseProcessor(
                initialVelocity = NEDVelocity(
                    truth.velocityEnu[1], truth.velocityEnu[0], -truth.velocityEnu[2]
                )
            ).also { processor = it }

            current.process(attitude, accelerometer(sample), sample.timestampNs)

            val truthNed = frame.nedDisplacement(truth.positionEnu)
            current.getNedDisplacement(estimatedNed)
            result.finalNedError = Metrics.positionError(estimatedNed, truthNed)
            result.maxNedError = maxOf(result.maxNedError, result.finalNedError)

            result.finalStartError = Metrics.positionError(
                current.poseTransformation.translation, frame.toStartFrame(truthNed)
            )
            result.maxStartError = maxOf(result.maxStartError, result.finalStartError)

            current.getVelocity(estimatedVelocity)
            val truthVelocity = frame.toStartFrame(
                doubleArrayOf(truth.velocityEnu[1], truth.velocityEnu[0], -truth.velocityEnu[2])
            )
            result.maxVelocityError = maxOf(
                result.maxVelocityError, Metrics.positionError(estimatedVelocity, truthVelocity)
            )
            result.finalSpeed = Metrics.positionError(estimatedVelocity, DoubleArray(3))
            result.elapsedSeconds = (sample.timestampNs - frame.timestampNs) * 1e-9
            result.count++
        }
        return result
    }

    /**
     * Builds a new attitude source returning the body-to-NED attitude of a sample, or `null`
     * when it has none yet.
     */
    private fun attitudeSource(name: String): (SimulatedSample) -> Quaternion? {
        if (name == TRUE_ATTITUDE) {
            return { sample -> ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude) }
        }
        if (name == COMPLEMENTARY_TILT_ONLY) {
            // aligned to the truth heading at the first estimate, since without magnetometer the
            // heading of the filter is arbitrary
            val adapter = AttitudeRunner.complementary(
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY, useAccelerometer = true
            )
            return { sample ->
                adapter.process(sample)?.let { ENUtoNEDConverter.convertAndReturnNew(it) }
            }
        }
        if (name == KALMAN_NO_MAGNETOMETER) {
            val adapter = AttitudeRunner.kalmanRelative()
            return { sample ->
                adapter.process(sample)?.let { ENUtoNEDConverter.convertAndReturnNew(it) }
            }
        }
        if (name == KALMAN) {
            val kalman = KalmanAbsoluteAttitudeProcessor(
                computeExternalAcceleration = false,
                computeEulerAngles = false,
                computeCovariances = false,
                computeEulerAnglesCovariance = false
            )
            kalman.useWorldMagneticModel = false
            return { sample ->
                if (kalman.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())) {
                    // bodyAttitude is body-to-NED, as LocalPoseEstimator uses it
                    Quaternion(kalman.bodyAttitude)
                } else {
                    null
                }
            }
        }
        val processor =
            ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING)
        return { sample ->
            if (processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())) {
                Quaternion(processor.fusedAttitude)
            } else {
                null
            }
        }
    }

    private fun accelerometer(sample: SimulatedSample) =
        checkNotNull(sample.toSyncedAccelerometerGyroscope().accelerometerMeasurement)

    private fun startAttitudes(): List<Pair<String, Quaternion>> {
        val upright = ScenarioSupport.axisAngle(doubleArrayOf(1.0, 0.0, 0.0), Math.PI / 2.0)
        val yaw = ScenarioSupport.axisAngle(UP, Math.PI / 2.0)
        return listOf(
            "flat" to Quaternion(1.0, 0.0, 0.0, 0.0),
            "upright" to upright,
            "yaw90" to yaw,
            "upright+yaw90" to ScenarioSupport.multiply(yaw, upright),
            "distinct" to ScenarioSupport.distinctStart()
        )
    }

    private fun assertStartsAtInitialLocation(label: String, processor: LocalPoseProcessor) {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        for (i in displacement.indices) {
            assertEquals("$label: displacement", 0.0, displacement[i], 0.0)
            assertEquals(
                "$label: translation", 0.0, processor.poseTransformation.translation[i], 0.0
            )
        }

        val frame = NEDFrame()
        assertTrue(processor.getNedFrame(frame))
        assertEquals(
            "$label: latitude", Math.toRadians(LATITUDE_DEGREES), frame.latitude,
            LOCATION_ANGLE_TOLERANCE
        )
        assertEquals(
            "$label: longitude", Math.toRadians(LONGITUDE_DEGREES), frame.longitude,
            LOCATION_ANGLE_TOLERANCE
        )
        assertEquals("$label: height", HEIGHT_METERS, frame.height, LOCATION_HEIGHT_TOLERANCE)
    }

    /**
     * Outcome of one run: errors against the truth, in meters and m/s.
     */
    private class PoseRun {
        var count = 0
        var elapsedSeconds = 0.0
        var maxNedError = 0.0
        var finalNedError = 0.0
        var maxStartError = 0.0
        var finalStartError = 0.0
        var maxVelocityError = 0.0
        var finalSpeed = 0.0
    }

    /**
     * True start frame of a run: origin at the true position of the first sample and heading equal
     * to the true heading of the device at that sample, i.e. the twist about the down axis of the
     * true body-to-NED attitude `(a, b, c, d)`: `q_h = (a, 0, 0, d) / sqrt(a² + d²)`.
     */
    private class StartFrame(
        attitudeEnu: Quaternion,
        originEnu: DoubleArray,
        val timestampNs: Long
    ) {
        private val origin = originEnu.copyOf()
        private val cosHeading: Double
        private val sinHeading: Double

        init {
            val ned = ENUtoNEDConverter.convertAndReturnNew(attitudeEnu)
            ned.normalize()
            val squaredNorm = ned.a * ned.a + ned.d * ned.d
            check(squaredNorm > 1e-6) { "start attitude is face down: heading is undefined" }
            cosHeading = (ned.a * ned.a - ned.d * ned.d) / squaredNorm
            sinHeading = 2.0 * ned.a * ned.d / squaredNorm
        }

        /** True displacement from the origin in local NED axes. */
        fun nedDisplacement(positionEnu: DoubleArray) = doubleArrayOf(
            positionEnu[1] - origin[1], positionEnu[0] - origin[0], -(positionEnu[2] - origin[2])
        )

        /** Rotates a NED vector into the start frame (`R(q_h)ᵀ v`) with ENU-style axes. */
        fun toStartFrame(ned: DoubleArray): DoubleArray {
            val forward = cosHeading * ned[0] + sinHeading * ned[1]
            val right = -sinHeading * ned[0] + cosHeading * ned[1]
            return doubleArrayOf(right, forward, -ned[2])
        }
    }

    private companion object {
        /** Duration of every scenario, in seconds. */
        const val DURATION_SECONDS = 10.0

        /** Acceptance bound of the position error, in meters. */
        const val POSITION_TOLERANCE = 0.01

        /** Acceptance bound of the velocity error (speed at rest), in m/s. */
        const val SPEED_TOLERANCE = 0.01

        const val TRUE_ATTITUDE = "trueAttitude"

        const val COMPLEMENTARY = "complementary"

        const val KALMAN = "kalman"

        const val COMPLEMENTARY_TILT_ONLY = "complementaryTiltOnly"

        const val KALMAN_NO_MAGNETOMETER = "kalmanNoMagnetometer"

        // Measured bounds of the Kalman attitude source (KalmanAbsoluteAttitudeProcessor with
        // magnetometer and default noise parameters) on ideal data, plus a margin of about 10 %.
        // Static: 0.008 mm, so the 1 cm criterion holds. During the translation the filter, like
        // the complementary one, takes part of the linear acceleration for a tilt change.

        /** Translation and return: measured 1.28 to 1.29 m (maximum). */
        const val KALMAN_TRANSLATION_POSITION_BOUND = 1.45

        /** Translation and return: measured 0.640 to 0.648 m/s. */
        const val KALMAN_TRANSLATION_VELOCITY_BOUND = 0.72

        // Measured bounds of the complementary attitude source on ideal data (worst case over the
        // five start attitudes and the three rates, plus a margin of about 10 %). The pose
        // mechanisation is not the cause: with the true attitude the same trajectories stay below
        // 0.2 mm. The cause is the attitude source: ComplementaryAttitudeProcessor corrects its
        // tilt towards the accelerometer direction, which during a translation is gravity plus
        // the linear acceleration (0.2 to 0.8 m/s² in these trajectories, below its acceleration
        // gate of 10 % of gravity), so the estimated tilt follows the acceleration, a fraction of
        // gravity leaks into the horizontal acceleration and it is integrated twice.

        /** Translation and return: measured 1.97 to 1.99 m (maximum), 1.86 to 1.88 m at 10 s. */
        const val COMPLEMENTARY_TRANSLATION_POSITION_BOUND = 2.2

        /** Translation and return: measured 0.455 to 0.457 m/s. */
        const val COMPLEMENTARY_TRANSLATION_VELOCITY_BOUND = 0.5

        /** Translation with rotation: measured 3.64 to 3.68 m (maximum, reached at 10 s). */
        const val COMPLEMENTARY_ROTATION_POSITION_BOUND = 4.0

        /** Translation with rotation: measured 0.618 to 0.629 m/s. */
        const val COMPLEMENTARY_ROTATION_VELOCITY_BOUND = 0.7

        // Measured bounds without magnetometer (#50, worst case over the five start attitudes and
        // the three rates, plus a margin of about 10 %). The tilt error is similar to the one with
        // magnetometer (about 2 to 2.5 degrees at most), but without the magnetic reference its
        // mean does not average out, so the position error is 4 to 8 times larger. The correct
        // (magnetometer) bounds are asserted by the ignored tests.

        /** Complementary tilt-only, translation and return: measured 7.99 to 8.01 m. */
        const val TILT_ONLY_TRANSLATION_POSITION_BOUND = 8.8

        /** Complementary tilt-only, translation and return: measured 1.922 to 1.923 m/s. */
        const val TILT_ONLY_TRANSLATION_VELOCITY_BOUND = 2.1

        /** Complementary tilt-only, translation with rotation: measured 16.7 to 16.8 m. */
        const val TILT_ONLY_ROTATION_POSITION_BOUND = 18.5

        /** Complementary tilt-only, translation with rotation: measured 3.887 to 3.889 m/s. */
        const val TILT_ONLY_ROTATION_VELOCITY_BOUND = 4.3

        /** Kalman without magnetometer, translation and return: measured 10.46 to 10.48 m. */
        const val KALMAN_NO_MAGNETOMETER_TRANSLATION_POSITION_BOUND = 11.6

        /** Kalman without magnetometer, translation and return: measured 2.59 to 2.60 m/s. */
        const val KALMAN_NO_MAGNETOMETER_TRANSLATION_VELOCITY_BOUND = 2.9

        const val LATITUDE_DEGREES = 40.0
        const val LONGITUDE_DEGREES = -3.0
        const val HEIGHT_METERS = 600.0

        /** Tolerance of the latitude and longitude of the restart scenario, in radians (< 1 mm). */
        const val LOCATION_ANGLE_TOLERANCE = 1e-10

        /** Tolerance of the height of the restart scenario, in meters. */
        const val LOCATION_HEIGHT_TOLERANCE = 1e-6

        /** Time the biased stream of the restart scenario runs, in seconds. */
        const val RESTART_DRIFT_SECONDS = 5.0

        /** Minimum drift, in meters, the restart scenario requires before resetting. */
        const val RESTART_MIN_DRIFT_METERS = 1.0

        /** ENU up axis. */
        val UP = doubleArrayOf(0.0, 0.0, 1.0)
    }
}
