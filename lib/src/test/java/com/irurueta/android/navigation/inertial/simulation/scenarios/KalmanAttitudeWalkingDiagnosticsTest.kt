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
import com.irurueta.android.navigation.inertial.processors.attitude.ProcessNoiseCovarianceMethod
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FixNoise
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import java.util.logging.Logger
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Diagnostics of the divergence of the Kalman attitude walk at 50 Hz (#99): in
 * [WalkingWifiScenario.standard] (`TYPICAL_PHONE`, seeds 1 to 10, fixes of 4 m every 3 s) the
 * heading aiding of `LocalPoseProcessor` with the [KalmanAbsoluteAttitudeProcessor] and the step
 * model of #62 ends 60 s with a mean position error of 47 m at 50 Hz against 2 to 3 m at 200 and
 * 500 Hz (#81).
 *
 * Nothing here is a known-bug test: the tests only check that the figures exist and are finite,
 * and print them (prefix `HEADING|diag|`) so that the cause can be read from the log. Nothing in
 * production code changes and no figure is tuned.
 *
 * ## What is measured
 *
 * Every run uses the configuration of the target test of #81
 * (`HeadingAidingScenariosTest.convergence_stepModel_kalmanAttitude_positionErrorIsNotAboveTheOneWithoutTheStepModel`):
 * the fixes of [FixNoise.INDEPENDENT], the heading aiding with its defaults, a practically open
 * gate of the position fixes ([PoseFilterSettings.positionFixGateConfidence]), no re-initialisation,
 * no inflation and no rate limit, and, when the step model is on, [StepLengthSettings.DEFAULT_C0].
 * One row per second of the walk has: the horizontal error of the position of the processor
 * since the start (`track`, in the true NED frame, so it exists before the map alignment), the
 * error of the position in the map (`map`, `NaN` until aligned), the error of the horizontal speed,
 * the tilt error of the attitude source (the angle between the down axes of the estimated and the
 * true attitudes), its heading error, and the step updates applied and rejected so far.
 *
 * A seed has diverged when its track error is above 3 times the mean over the seeds of the same
 * variant at 200 Hz at the same second (and above 1 m).
 *
 * ## Variants (the substitution experiments)
 *
 * The attitude injected in the processor is replaced, never the processor: the true attitude,
 * the Kalman attitude, the true tilt with the Kalman heading and the reverse, the Kalman filter
 * with the accelerometer covariance of 4 times larger (what the rate scaling of
 * [KalmanAbsoluteAttitudeProcessor] gives at 200 Hz), without the norm gate of the specific force
 * ([KalmanAbsoluteAttitudeProcessor.accelerationGate]), both, and without the accelerometer
 * correction. The gate of the step velocity update is also opened.
 *
 * ## Findings (seeds 1 to 10, `TYPICAL_PHONE`, start yaw 0, simulation only)
 *
 * - **Reproduced.** Mean map error at 60 s with the Kalman attitude: 33.79 m without and 47.15 m
 *   with the step model at 50 Hz (largest 106.23 m, 77 step updates applied and 17 rejected per
 *   run), 4.14 / 2.38 m at 200 Hz and 5.74 / 2.85 m at 500 Hz (94 applied, none rejected). The start
 *   yaw does not change them. With the true attitude 50 Hz is as good as the others (3.63 / 2.11 m).
 * - **Which seeds and when.** Every seed is affected, by about the same amount (28 to 106 m with the step
 *   model; seeds 1, 6 and 8, 75 to 106 m, are the worst). The position leaves the 3 times the
 *   mean of 200 Hz bound at 53 to 56 s with the step model (without it at 54 to 59 s, one seed at 30 s).
 *   The first step update is rejected at 48.1 to 51.8 s, with 1.7 to 6.6 m of track error, and the
 *   speed error grows 1 to 3 s before it (0.28 to 1.1 m/s at 48 to 51 s in seed 2): rejections are
 *   a symptom that then locks the filter out (the speed error reaches 4 to 8 m/s, no re-initialisation
 *   in this configuration). Opening the gate of the step update leaves 21.9 m and 5.2 rejections: the
 *   rejections amplify the error but are not its origin.
 * - **The tilt is wrong long before.** The Kalman attitude alone (no pose processor) has a tilt error above
 *   2 degrees from 11.5 s in every seed at 50 Hz (mean over the walk 3.93 deg, up to 9.2 deg
 *   at 35 to 40 s; at the first rejected update 2.9 to 6.3 deg), against a mean of 0.81 deg and a maximum of
 *   1.7 deg at 200 Hz and 1.10 / 2.0 deg at 500 Hz. The mean absolute heading error of the attitude is up to 10.2 deg at 50 Hz
 *   and up to 5.7 / 6.5 deg at 200 / 500 Hz (a smaller difference).
 * - **Substitutions at 50 Hz (mean map error at 60 s with the step model).** True attitude 2.11 m. True
 *   tilt with the Kalman heading 2.11 m (the divergence disappears). Kalman tilt with the true heading
 *   46.91 m (it stays). So the tilt of the attitude source is the cause, not its heading. The accelerometer
 *   covariance 4 times larger (as the rate scaling gives at 200 Hz) gives 40.43 m (mean tilt 2.96 deg), the
 *   norm gate of the specific force disabled 47.10 m, both 40.25 m, the accelerometer correction disabled
 *   1298 m, the gate of the step update open 21.92 m. No substitution removes the divergence.
 * - **Not the filter gains.** With sensors without errors (`ImuErrorModel.NONE`) the mean tilt of the Kalman
 *   attitude is already 3.65 deg at 50 Hz, 1.72 deg at 100 Hz and 0.38 deg at 200 Hz; with `TYPICAL_PHONE` it is
 *   3.95, 1.90 and 0.81 deg. Doubling the accelerometer deviation gives 2.98 / 1.43 / 0.79 deg, a gyroscope
 *   noise PSD 10 times larger 3.45 / 1.64 / 0.77 deg and `ProcessNoiseCovarianceMethod.BETTER` changes nothing
 *   (seeds 1 to 3). The error depends on the sample interval of the walk (gait acceleration read as tilt
 *   and the gyroscope sampled every 20 ms), not on the noise, and no setting tried brings 50 Hz near 200 Hz.
 *
 * ## Decision of Task 2.3 (#99): document the limit, no production change
 *
 * The decision rule asks for a production fix only if a rate dependent gain or gate of the attitude filter is
 * the cause and a change keeps the figures at 200 and 500 Hz. The tilt of the attitude is the cause, but it
 * is not a gain or a gate: it is present with ideal sensors, it is not removed by the covariance scaled as at
 * 200 Hz (47.15 to 40.43 m), by the norm gate or by the noise settings tried, and the rejections are a
 * symptom. So the limit is documented, with 200 Hz as the lowest rate measured to work (100 Hz has a tilt of
 * 1.9 deg, about 2.4 times the one at 200 Hz, and its position error was not measured).
 */
@RunWith(RobolectricTestRunner::class)
class KalmanAttitudeWalkingDiagnosticsTest {

    @Test
    fun walk_perSecondSeries_logsEverySecondOfTheKalmanAttitudeWithAndWithoutTheStepModel() {
        val data = campaign()
        var rows = 0
        for (rate in RATES) {
            for (variant in SERIES_VARIANTS) {
                for (seed in SEEDS) {
                    val log = data.run(rate, variant, seed)
                    for (row in log.rows) {
                        LOGGER.info(
                            ("HEADING|diag|series|%s|%d Hz|seed %d|t=%d s|track=%.3f m|map=%.3f m|" +
                                    "speed error=%.3f m/s|tilt=%.3f deg|heading=%.3f deg|updates=%d|rejected=%d").format(
                                variant.label, rate, seed, row.second, row.trackError, row.mapError,
                                row.speedError, row.tiltDeg, row.headingDeg, row.updates, row.rejected
                            )
                        )
                        assertTrue(row.trackError.isFinite())
                        assertTrue(row.tiltDeg.isFinite())
                        assertTrue(row.headingDeg.isFinite())
                        rows++
                    }
                }
            }
        }

        assertTrue(rows > 0)
    }

    @Test
    fun walk_divergence_logsWhichSeedsDivergeAndTheTimeOfTheFirstEvents() {
        val data = campaign()
        for (variant in SERIES_VARIANTS) {
            val reference = data.referenceTrack(variant)
            for (rate in RATES) {
                val errors = SEEDS.map { data.run(rate, variant, it).endMapError }
                val diverged = ArrayList<Long>()
                for (seed in SEEDS) {
                    val log = data.run(rate, variant, seed)
                    val divergence = log.rows.firstOrNull {
                        it.trackError > max(DIVERGENCE_FACTOR * reference[it.second], DIVERGENCE_FLOOR)
                    }
                    if (divergence != null) {
                        diverged.add(seed)
                    }
                    LOGGER.info(
                        ("HEADING|diag|seed|%s|%d Hz|seed %d|end map error=%.2f m|end track error=%.2f m|" +
                                "first divergence=%s s|first rejected update=%s s|first tilt>%.0f deg=%s s|" +
                                "tilt at first rejected=%.2f deg|heading at first rejected=%.2f deg|" +
                                "track at first rejected=%.2f m|aligned at=%s s|updates=%d|rejected=%d|steps=%d").format(
                            variant.label, rate, seed, log.endMapError, log.endTrackError,
                            time(divergence?.second?.toDouble()), time(log.firstRejectedSeconds),
                            TILT_THRESHOLD_DEG, time(log.firstTiltSeconds), log.tiltAtFirstRejectedDeg,
                            log.headingAtFirstRejectedDeg, log.trackAtFirstRejected, time(log.alignedSeconds),
                            log.updates, log.rejected, log.steps
                        )
                    )
                }
                LOGGER.info(
                    ("HEADING|diag|summary|%s|%d Hz|mean end map error=%.2f m|max=%.2f m|diverged seeds=%s|" +
                            "mean updates=%.1f|mean rejected=%.1f").format(
                        variant.label, rate, errors.average(), errors.max(), diverged,
                        SEEDS.map { data.run(rate, variant, it).updates }.average(),
                        SEEDS.map { data.run(rate, variant, it).rejected }.average()
                    )
                )
                assertTrue(errors.all { it.isFinite() })
            }
        }
    }

    @Test
    fun walk_startYaws_reproducesTheFiguresOfTheTargetTestOfTheStepModel() {
        val data = campaign()
        for (rate in RATES) {
            for (variant in listOf(Variant.KALMAN_OFF, Variant.KALMAN_ON)) {
                val perYaw = YAWS_DEG.map { yaw ->
                    SEEDS.map { data.yawRun(rate, variant, yaw, it) }
                }
                for ((index, runs) in perYaw.withIndex()) {
                    LOGGER.info(
                        ("HEADING|diag|yaws|%s|%d Hz|start yaw=%.0f deg|mean error at 60 s=%.2f m|max=%.2f m|" +
                                "updates=%.1f rejected=%.1f").format(
                            variant.label, rate, YAWS_DEG[index], runs.map { it.endMapError }.average(),
                            runs.maxOf { it.endMapError }, runs.map { it.updates }.average(),
                            runs.map { it.rejected }.average()
                        )
                    )
                }
                val all = perYaw.flatten()
                LOGGER.info(
                    "HEADING|diag|yaws|%s|%d Hz|all yaws: mean error at 60 s=%.2f m|max=%.2f m".format(
                        variant.label, rate, all.map { it.endMapError }.average(), all.maxOf { it.endMapError }
                    )
                )
                assertTrue(all.all { it.endMapError.isFinite() })
            }
        }
    }

    @Test
    fun attitudeOnly_tiltAndHeadingOfTheKalmanAttitude_areLoggedPerRate() {
        val data = campaign()
        for (rate in RATES) {
            for (second in 0..WALK_SECONDS step ATTITUDE_LOG_STEP_SECONDS) {
                val tilts = SEEDS.map { data.attitudeSeries(rate, it).tiltDeg[second] }
                val headings = SEEDS.map { abs(data.attitudeSeries(rate, it).headingDeg[second]) }
                val totals = SEEDS.map { data.attitudeSeries(rate, it).totalDeg[second] }
                LOGGER.info(
                    ("HEADING|diag|attitude|%d Hz|t=%d s|tilt mean=%.3f max=%.3f deg|abs heading mean=%.3f max=%.3f deg|" +
                            "total (Metrics.attitudeErrorRad) mean=%.3f deg").format(
                        rate, second, tilts.average(), tilts.max(), headings.average(), headings.max(),
                        totals.average()
                    )
                )
                assertTrue(tilts.all { it.isFinite() })
            }
            for (seed in SEEDS) {
                val series = data.attitudeSeries(rate, seed)
                LOGGER.info(
                    ("HEADING|diag|attitude|%d Hz|seed %d|first tilt>%.0f deg=%s s|max tilt=%.3f deg|" +
                            "mean tilt=%.3f deg|rms tilt=%.3f deg").format(
                        rate, seed, TILT_THRESHOLD_DEG, time(series.firstTiltSeconds), series.maxTiltDeg,
                        series.meanTiltDeg, series.rmsTiltDeg
                    )
                )
                assertTrue(series.maxTiltDeg.isFinite())
            }
        }
    }

    @Test
    fun substitutions_removeOneErrorSourceAtATime_logTheMeanErrorAtTheEndOfTheWalk() {
        val data = campaign()
        for (rate in RATES) {
            for (variant in Variant.values()) {
                val logs = SEEDS.map { data.run(rate, variant, it) }
                val reference = data.referenceTrack(variant)
                val diverged = SEEDS.filter { seed ->
                    data.run(rate, variant, seed).rows.any {
                        it.trackError > max(DIVERGENCE_FACTOR * reference[it.second], DIVERGENCE_FLOOR)
                    }
                }
                LOGGER.info(
                    ("HEADING|diag|substitution|%s|%d Hz|mean end map error=%.2f m|max=%.2f m|" +
                            "mean end track error=%.2f m|mean updates=%.1f|mean rejected=%.1f|mean tilt=%.3f deg|" +
                            "diverged seeds=%s").format(
                        variant.label, rate, logs.map { it.endMapError }.average(),
                        logs.maxOf { it.endMapError }, logs.map { it.endTrackError }.average(),
                        logs.map { it.updates }.average(), logs.map { it.rejected }.average(),
                        logs.map { it.meanTiltDeg }.average(), diverged
                    )
                )
                assertTrue(logs.all { it.endMapError.isFinite() })
            }
        }
    }

    @Test
    fun attitudeOnly_sensitivityOfTheTiltToTheRateAndToTheFilterSettings_isLogged() {
        val settings = listOf(
            "default" to { KalmanAbsoluteAttitudeProcessor(useMagnetometer = true) },
            "accelerometer deviation x0.5" to {
                KalmanAbsoluteAttitudeProcessor(
                    useMagnetometer = true,
                    accelerometerNoiseStandardDeviation =
                        KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION * 0.5
                )
            },
            "accelerometer deviation x2" to {
                KalmanAbsoluteAttitudeProcessor(
                    useMagnetometer = true,
                    accelerometerNoiseStandardDeviation =
                        KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION * 2.0
                )
            },
            "gyroscope noise PSD x10" to {
                KalmanAbsoluteAttitudeProcessor(
                    useMagnetometer = true,
                    gyroscopeNoisePsd = KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD * 10.0
                )
            },
            "gyroscope noise PSD x0.1" to {
                KalmanAbsoluteAttitudeProcessor(
                    useMagnetometer = true,
                    gyroscopeNoisePsd = KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD * 0.1
                )
            },
            "process noise BETTER" to {
                KalmanAbsoluteAttitudeProcessor(
                    useMagnetometer = true,
                    processNoiseCovarianceMethod = ProcessNoiseCovarianceMethod.BETTER
                )
            },
            "no accelerometer correction" to {
                KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            }
        )
        for (ideal in booleanArrayOf(false, true)) {
            for (rate in SENSITIVITY_RATES) {
                for ((label, factory) in settings) {
                    val means = ArrayList<Double>()
                    val maxima = ArrayList<Double>()
                    for (seed in SENSITIVITY_SEEDS) {
                        val streams = HeadingAidingFixture.streams(rate, seed, idealSensors = ideal)
                        val truth = streams.attitudes(Source.TRUE)
                        val kalman = kalmanAttitudes(
                            streams, factory(), disableAfterFirst = label == "no accelerometer correction"
                        )
                        var sum = 0.0
                        var count = 0
                        var maximum = 0.0
                        for (i in kalman.indices) {
                            val k = kalman[i] ?: continue
                            val tilt = tiltDeg(k, checkNotNull(truth[i]))
                            sum += tilt
                            count++
                            maximum = max(maximum, tilt)
                        }
                        means.add(sum / count)
                        maxima.add(maximum)
                    }
                    LOGGER.info(
                        "HEADING|diag|sensitivity|%s sensors|%d Hz|%s|mean tilt=%.3f deg|max tilt=%.3f deg".format(
                            if (ideal) "ideal" else "TYPICAL_PHONE", rate, label, means.average(), maxima.max()
                        )
                    )
                    assertTrue(means.all { it.isFinite() })
                }
            }
        }
    }

    @Test
    fun walk_variants_haveOneRunPerRateAndSeed() {
        val data = campaign()

        for (rate in RATES) {
            for (variant in Variant.values()) {
                for (seed in SEEDS) {
                    assertTrue(data.run(rate, variant, seed).rows.size >= WALK_SECONDS)
                }
            }
        }
    }

    /** Formats a time in seconds, or `none` when it did not happen. */
    private fun time(seconds: Double?): String =
        if (seconds == null || seconds.isNaN()) "none" else "%.2f".format(seconds)

    /** Attitude source injected in the processor. */
    private enum class AttitudeKind {
        /** The true attitude. */
        TRUE,

        /** [KalmanAbsoluteAttitudeProcessor] with its defaults. */
        KALMAN,

        /** True tilt (roll and pitch) with the heading of the Kalman attitude. */
        TRUE_TILT_KALMAN_HEADING,

        /** Tilt of the Kalman attitude with the true heading. */
        KALMAN_TILT_TRUE_HEADING,

        /** Kalman attitude with the accelerometer noise deviation doubled (covariance 4 times larger). */
        KALMAN_COVARIANCE_AS_200_HZ,

        /** Kalman attitude without the norm gate of the specific force. */
        KALMAN_NO_NORM_GATE,

        /** Both of the above. */
        KALMAN_COVARIANCE_AS_200_HZ_NO_NORM_GATE,

        /** Kalman attitude whose accelerometer correction is disabled after the first sample. */
        KALMAN_NO_ACCELEROMETER_CORRECTION
    }

    /**
     * A combination of attitude source and settings of the processor.
     *
     * @property label name in the log.
     * @property kind attitude source.
     * @property stepModel `true` to enable the step model with the default step length.
     * @property stepGateOpen `true` to open the innovation gate of the step velocity update.
     */
    private enum class Variant(
        val label: String,
        val kind: AttitudeKind,
        val stepModel: Boolean,
        val stepGateOpen: Boolean = false
    ) {
        KALMAN_OFF("kalman|step model off", AttitudeKind.KALMAN, false),
        KALMAN_ON("kalman|step model on", AttitudeKind.KALMAN, true),
        TRUE_OFF("true|step model off", AttitudeKind.TRUE, false),
        TRUE_ON("true|step model on", AttitudeKind.TRUE, true),
        TRUE_TILT_KALMAN_HEADING_ON("true tilt + kalman heading|step model on", AttitudeKind.TRUE_TILT_KALMAN_HEADING, true),
        KALMAN_TILT_TRUE_HEADING_ON("kalman tilt + true heading|step model on", AttitudeKind.KALMAN_TILT_TRUE_HEADING, true),
        KALMAN_COVARIANCE_AS_200_HZ_ON("kalman accelerometer covariance x4|step model on", AttitudeKind.KALMAN_COVARIANCE_AS_200_HZ, true),
        KALMAN_NO_NORM_GATE_ON("kalman no norm gate|step model on", AttitudeKind.KALMAN_NO_NORM_GATE, true),
        KALMAN_COVARIANCE_AS_200_HZ_NO_NORM_GATE_ON(
            "kalman covariance x4 and no norm gate|step model on",
            AttitudeKind.KALMAN_COVARIANCE_AS_200_HZ_NO_NORM_GATE, true
        ),
        KALMAN_NO_ACCELEROMETER_CORRECTION_ON(
            "kalman no accelerometer correction|step model on",
            AttitudeKind.KALMAN_NO_ACCELEROMETER_CORRECTION, true
        ),
        KALMAN_STEP_GATE_OPEN_ON("kalman|step model on, step gate open", AttitudeKind.KALMAN, true, true)
    }

    /**
     * Metrics of one second of a run.
     *
     * @property second whole second from the start of the scenario.
     * @property trackError horizontal error of the displacement since the start, in meters.
     * @property mapError horizontal error of the position in the map, in meters; `NaN` unaligned.
     * @property speedError error of the horizontal speed, in m/s.
     * @property tiltDeg tilt error of the attitude source, in degrees.
     * @property headingDeg heading error of the attitude source, in degrees.
     * @property updates step updates applied so far.
     * @property rejected step updates rejected so far.
     */
    private class Row(
        val second: Int,
        val trackError: Double,
        val mapError: Double,
        val speedError: Double,
        val tiltDeg: Double,
        val headingDeg: Double,
        val updates: Int,
        val rejected: Int
    )

    /** Everything one run of the processor reports. */
    private class RunLog {
        /** One row per second. */
        val rows = ArrayList<Row>()

        /** Horizontal error of the map position at the last sample, in meters. */
        var endMapError = Double.NaN

        /** Horizontal error of the displacement at the last sample, in meters. */
        var endTrackError = Double.NaN

        /** Step updates applied at the end. */
        var updates = 0

        /** Step updates rejected at the end. */
        var rejected = 0

        /** Steps counted at the end. */
        var steps = 0

        /** Time of the first sample with the state aligned, in seconds; `NaN` if never. */
        var alignedSeconds = Double.NaN

        /** Time of the first rejected step update, in seconds; `NaN` if none. */
        var firstRejectedSeconds = Double.NaN

        /** Time of the first tilt error above [TILT_THRESHOLD_DEG], in seconds; `NaN` if none. */
        var firstTiltSeconds = Double.NaN

        /** Tilt error at the first rejected step update, in degrees; `NaN` if none. */
        var tiltAtFirstRejectedDeg = Double.NaN

        /** Heading error at the first rejected step update, in degrees; `NaN` if none. */
        var headingAtFirstRejectedDeg = Double.NaN

        /** Track error at the first rejected step update, in meters; `NaN` if none. */
        var trackAtFirstRejected = Double.NaN

        /** Mean tilt error over the samples of the walk, in degrees. */
        var meanTiltDeg = Double.NaN
    }

    /**
     * Errors of the Kalman attitude with its defaults at each second, no pose processor.
     *
     * @property tiltDeg tilt error at each second 0 to [WALK_SECONDS].
     * @property headingDeg heading error at each second.
     * @property totalDeg angle of the rotation between the attitudes (`Metrics.attitudeErrorRad`).
     */
    private class AttitudeSeries(
        val tiltDeg: DoubleArray,
        val headingDeg: DoubleArray,
        val totalDeg: DoubleArray
    ) {
        /** Time of the first tilt error above [TILT_THRESHOLD_DEG], in seconds; `NaN` if none. */
        var firstTiltSeconds = Double.NaN

        /** Largest tilt error, in degrees. */
        var maxTiltDeg = 0.0

        /** Mean tilt error, in degrees. */
        var meanTiltDeg = 0.0

        /** Root mean square of the tilt error, in degrees. */
        var rmsTiltDeg = 0.0
    }

    /**
     * Results of the campaign: every variant at every rate and seed.
     *
     * @property logs run of each variant, rate and seed (start yaw 0).
     * @property yawLogs end of the runs of the Kalman variants with the other start yaws.
     * @property series attitude only series of each rate and seed.
     */
    private class Campaign(
        private val logs: Map<String, RunLog>,
        private val yawLogs: Map<String, RunLog>,
        private val series: Map<String, AttitudeSeries>
    ) {
        /** Run of a variant at a rate and seed, start yaw 0. */
        fun run(rate: Int, variant: Variant, seed: Long): RunLog =
            checkNotNull(logs["${variant.name}|$rate|$seed"])

        /** Run of a Kalman variant with a start yaw. */
        fun yawRun(rate: Int, variant: Variant, yawDeg: Double, seed: Long): RunLog =
            if (yawDeg == YAWS_DEG.first()) {
                run(rate, variant, seed)
            } else {
                checkNotNull(yawLogs["${variant.name}|$rate|$yawDeg|$seed"])
            }

        /** Attitude only series of a rate and seed. */
        fun attitudeSeries(rate: Int, seed: Long): AttitudeSeries = checkNotNull(series["$rate|$seed"])

        /**
         * Mean over the seeds at the lowest of the rates at which the divergence is not seen
         * ([REFERENCE_RATE]) of the track error of a variant, at each second.
         */
        fun referenceTrack(variant: Variant): DoubleArray = DoubleArray(WALK_SECONDS + 1) { second ->
            SEEDS.mapNotNull { seed ->
                run(REFERENCE_RATE, variant, seed).rows.firstOrNull { it.second == second }?.trackError
            }.average()
        }
    }

    companion object {
        /** Sampling rates, in Hz. */
        private val RATES = ScenarioSupport.RATES_HZ

        /** Seeds of the scenario. */
        private val SEEDS = 1L..10L

        /** Start yaws of the injected attitude of the target test, in degrees. */
        private val YAWS_DEG = doubleArrayOf(0.0, 90.0, 179.0, -135.0)

        /** Variants whose per second series are logged. */
        private val SERIES_VARIANTS = listOf(Variant.KALMAN_OFF, Variant.KALMAN_ON)

        /** Length of the walk, in seconds. */
        private const val WALK_SECONDS = 60

        /** Rate at which the divergence is not seen, whose mean error is the reference, in Hz. */
        private const val REFERENCE_RATE = 200

        /** Factor over the reference error from which a seed has diverged. */
        private const val DIVERGENCE_FACTOR = 3.0

        /** Track error below which a seed has not diverged, in meters. */
        private const val DIVERGENCE_FLOOR = 1.0

        /** Tilt error that marks the attitude as wrong, in degrees. */
        private const val TILT_THRESHOLD_DEG = 2.0

        /** Rates of the sensitivity of the tilt, in Hz. */
        private val SENSITIVITY_RATES = intArrayOf(50, 100, 200)

        /** Seeds of the sensitivity of the tilt. */
        private val SENSITIVITY_SEEDS = 1L..3L

        /** Step, in seconds, of the log of the attitude only means. */
        private const val ATTITUDE_LOG_STEP_SECONDS = 5

        /** Value of the confidence of the gates that are practically open. */
        private const val OPEN_GATE = 0.999999999

        /** Factor of the accelerometer noise deviation of the covariance that is 4 times larger. */
        private const val DEVIATION_SCALE_AS_200_HZ = 2.0

        /** Value of the norm gate of the specific force that never rejects, in m/s². */
        private const val NO_NORM_GATE = 1e3

        /** Maximum number of threads of the campaign. */
        private const val MAX_THREADS = 4

        /** Radians to degrees. */
        private const val DEG = 180.0 / Math.PI

        private val LOGGER = Logger.getLogger(KalmanAttitudeWalkingDiagnosticsTest::class.java.name)

        @Volatile
        private var cached: Campaign? = null

        /** Runs every variant, rate and seed once for all the tests of the class. */
        @Synchronized
        private fun campaign(): Campaign {
            cached?.let { return it }
            val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
            val executor = Executors.newFixedThreadPool(threads)
            try {
                val futures = RATES.flatMap { rate ->
                    SEEDS.map { seed ->
                        executor.submit(Callable { task(rate, seed) })
                    }
                }
                val logs = HashMap<String, RunLog>()
                val yawLogs = HashMap<String, RunLog>()
                val series = HashMap<String, AttitudeSeries>()
                for (future in futures) {
                    val result = future.get()
                    logs.putAll(result.logs)
                    yawLogs.putAll(result.yawLogs)
                    series.putAll(result.series)
                }
                return Campaign(logs, yawLogs, series).also { cached = it }
            } finally {
                executor.shutdown()
            }
        }

        /** Result of the runs of one rate and seed. */
        private class TaskResult(
            val logs: Map<String, RunLog>,
            val yawLogs: Map<String, RunLog>,
            val series: Map<String, AttitudeSeries>
        )

        /** Runs every variant on the streams of a rate and seed. */
        private fun task(rate: Int, seed: Long): TaskResult {
            val streams = HeadingAidingFixture.streams(rate, seed, idealSensors = false)
            val truth = streams.attitudes(Source.TRUE)
            val kalman = streams.attitudes(Source.KALMAN)
            val attitudes = HashMap<AttitudeKind, List<Quaternion?>>()
            for (kind in AttitudeKind.values()) {
                attitudes[kind] = when (kind) {
                    AttitudeKind.TRUE -> truth
                    AttitudeKind.KALMAN -> kalman
                    AttitudeKind.TRUE_TILT_KALMAN_HEADING -> hybrid(truth, kalman)
                    AttitudeKind.KALMAN_TILT_TRUE_HEADING -> hybrid(kalman, truth)
                    AttitudeKind.KALMAN_COVARIANCE_AS_200_HZ -> kalmanAttitudes(
                        streams, KalmanAbsoluteAttitudeProcessor(
                            useMagnetometer = true,
                            accelerometerNoiseStandardDeviation =
                                KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION *
                                        DEVIATION_SCALE_AS_200_HZ
                        )
                    )
                    AttitudeKind.KALMAN_NO_NORM_GATE -> kalmanAttitudes(
                        streams, KalmanAbsoluteAttitudeProcessor(useMagnetometer = true).also {
                            it.accelerationGate = NO_NORM_GATE
                        }
                    )
                    AttitudeKind.KALMAN_COVARIANCE_AS_200_HZ_NO_NORM_GATE -> kalmanAttitudes(
                        streams, KalmanAbsoluteAttitudeProcessor(
                            useMagnetometer = true,
                            accelerometerNoiseStandardDeviation =
                                KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION *
                                        DEVIATION_SCALE_AS_200_HZ
                        ).also { it.accelerationGate = NO_NORM_GATE }
                    )
                    AttitudeKind.KALMAN_NO_ACCELEROMETER_CORRECTION -> kalmanAttitudes(
                        streams, KalmanAbsoluteAttitudeProcessor(useMagnetometer = true), disableAfterFirst = true
                    )
                }
            }
            val logs = HashMap<String, RunLog>()
            for (variant in Variant.values()) {
                logs["${variant.name}|$rate|$seed"] =
                    walk(streams, checkNotNull(attitudes[variant.kind]), truth, variant, 0.0)
            }
            val yawLogs = HashMap<String, RunLog>()
            for (variant in listOf(Variant.KALMAN_OFF, Variant.KALMAN_ON)) {
                for (yaw in YAWS_DEG.drop(1)) {
                    yawLogs["${variant.name}|$rate|$yaw|$seed"] = walk(streams, kalman, truth, variant, yaw)
                }
            }
            return TaskResult(logs, yawLogs, mapOf("$rate|$seed" to attitudeSeries(streams, kalman, truth)))
        }

        /**
         * Attitude of the Kalman filter at each sample, body to NED.
         *
         * @param streams streams of a rate and seed.
         * @param processor filter to run; the magnetometer must be enabled.
         * @param disableAfterFirst `true` to disable the accelerometer correction after the first sample.
         */
        private fun kalmanAttitudes(
            streams: Streams,
            processor: KalmanAbsoluteAttitudeProcessor,
            disableAfterFirst: Boolean = false
        ): List<Quaternion?> {
            val adapter = AttitudeRunner.kalmanAbsolute(processor)
            val result = ArrayList<Quaternion?>(streams.simulatedSamples.size)
            for (sample: SimulatedSample in streams.simulatedSamples) {
                val enu = adapter.process(sample)
                if (disableAfterFirst && enu != null) {
                    processor.isAccelerometerCorrectionEnabled = false
                }
                result.add(enu?.let { ENUtoNEDConverter.convertAndReturnNew(it) })
            }
            return result
        }

        /**
         * Attitude with the roll and pitch of one source and the heading of another: the tilt
         * source turned about down by the difference of the headings.
         */
        private fun hybrid(tiltSource: List<Quaternion?>, headingSource: List<Quaternion?>): List<Quaternion?> =
            tiltSource.indices.map { i ->
                val t = tiltSource[i]
                val h = headingSource[i]
                if (t == null || h == null) {
                    null
                } else {
                    val result = Quaternion()
                    HeadingOffsets.rotateAboutDown(t, Metrics.angleDifferenceRad(heading(h), heading(t)), result)
                    result
                }
            }

        /** Heading of a body-to-NED attitude: twist about down, in radians. */
        private fun heading(q: Quaternion): Double = atan2(2.0 * q.a * q.d, q.a * q.a - q.d * q.d)

        /** Angle between the down axes of two body-to-NED attitudes, in degrees. */
        private fun tiltDeg(estimated: Quaternion, truth: Quaternion): Double {
            val e = down(estimated)
            val t = down(truth)
            val cross = doubleArrayOf(
                e[1] * t[2] - e[2] * t[1], e[2] * t[0] - e[0] * t[2], e[0] * t[1] - e[1] * t[0]
            )
            val dot = e[0] * t[0] + e[1] * t[1] + e[2] * t[2]
            return atan2(sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]), dot) * DEG
        }

        /** Down axis of the navigation frame expressed in the body (third row of the rotation), unit length. */
        private fun down(q: Quaternion): DoubleArray {
            val a = q.a
            val b = q.b
            val c = q.c
            val d = q.d
            val x = 2.0 * (b * d - a * c)
            val y = 2.0 * (c * d + a * b)
            val z = a * a - b * b - c * c + d * d
            val norm = sqrt(x * x + y * y + z * z)
            return doubleArrayOf(x / norm, y / norm, z / norm)
        }

        /** Errors of the attitude of the Kalman filter against the truth at each second, no pose processor. */
        private fun attitudeSeries(streams: Streams, kalman: List<Quaternion?>, truth: List<Quaternion?>): AttitudeSeries {
            val series = AttitudeSeries(
                DoubleArray(WALK_SECONDS + 1), DoubleArray(WALK_SECONDS + 1), DoubleArray(WALK_SECONDS + 1)
            )
            var nextSecond = 0
            var sum = 0.0
            var sumSquares = 0.0
            var count = 0
            for (i in kalman.indices) {
                val k = kalman[i] ?: continue
                val t = checkNotNull(truth[i])
                val tilt = tiltDeg(k, t)
                val time = streams.times[i]
                if (series.firstTiltSeconds.isNaN() && tilt > TILT_THRESHOLD_DEG) {
                    series.firstTiltSeconds = time
                }
                series.maxTiltDeg = max(series.maxTiltDeg, tilt)
                sum += tilt
                sumSquares += tilt * tilt
                count++
                if (time >= nextSecond && nextSecond <= WALK_SECONDS) {
                    series.tiltDeg[nextSecond] = tilt
                    series.headingDeg[nextSecond] = Metrics.angleDifferenceRad(heading(k), heading(t)) * DEG
                    series.totalDeg[nextSecond] = Metrics.attitudeErrorRad(k, t) * DEG
                    nextSecond++
                }
            }
            series.meanTiltDeg = sum / count
            series.rmsTiltDeg = sqrt(sumSquares / count)
            return series
        }

        /**
         * Feeds one realisation of the walk to a new processor, as the target test of #81 does.
         *
         * @param streams streams of a rate and seed.
         * @param attitudes attitude source, body to NED.
         * @param truth true attitude, body to NED.
         * @param variant combination to run.
         * @param yawDeg yaw offset of the injected attitude at the start, in degrees.
         */
        private fun walk(
            streams: Streams,
            attitudes: List<Quaternion?>,
            truth: List<Quaternion?>,
            variant: Variant,
            yawDeg: Double
        ): RunLog {
            val fixes = streams.fixes(FixNoise.INDEPENDENT)
            val first = attitudes.indexOfFirst { it != null }
            val yaw = Math.toRadians(yawDeg)
            val vn = streams.startVelocityNed[0]
            val ve = streams.startVelocityNed[1]
            val processor = LocalPoseProcessor(
                initialVelocity = NEDVelocity(
                    vn * cos(yaw) - ve * sin(yaw), vn * sin(yaw) + ve * cos(yaw), streams.startVelocityNed[2]
                ),
                filterSettings = PoseFilterSettings(
                    positionFixGateConfidence = OPEN_GATE,
                    positionFixReinitialisationCount = 0,
                    positionFixNoiseInflation = 1.0,
                    minPositionFixIntervalSeconds = 0.0
                ),
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = HeadingAidingSettings(),
                pedestrianSettings = if (variant.stepModel) {
                    if (variant.stepGateOpen) {
                        PedestrianSettings(
                            stepLength = StepLengthSettings(c0 = StepLengthSettings.DEFAULT_C0),
                            gateConfidence = OPEN_GATE
                        )
                    } else {
                        PedestrianSettings(stepLength = StepLengthSettings(c0 = StepLengthSettings.DEFAULT_C0))
                    }
                } else {
                    null
                }
            )
            processor.mapFrame = MapFrame(geoReference = null)

            val log = RunLog()
            val injected = Quaternion()
            val position = DoubleArray(3)
            val velocity = DoubleArray(3)
            var nextFix = 0
            var nextSecond = 0
            var tiltSum = 0.0
            var tiltCount = 0
            var previousRejected = 0
            var trackError = Double.NaN
            val last = attitudes.size - 1

            for (i in first..last) {
                val attitude = attitudes[i] ?: continue
                val time = streams.times[i]
                while (nextFix < fixes.size && fixes[nextFix].deliveryNs <= streams.timestamps[i]) {
                    if (i > first) {
                        assertTrue("fix not queued at $time s", processor.enqueue(fixes[nextFix].measurement))
                    }
                    nextFix++
                }
                HeadingOffsets.rotateAboutDown(attitude, yaw, injected)
                processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

                val tilt = tiltDeg(attitude, checkNotNull(truth[i]))
                tiltSum += tilt
                tiltCount++
                processor.getNedDisplacement(position)
                val north = position[0] * cos(yaw) + position[1] * sin(yaw)
                val east = -position[0] * sin(yaw) + position[1] * cos(yaw)
                trackError = hypot(
                    north - (streams.trueMapY[i] - streams.trueMapY[first]),
                    east - (streams.trueMapX[i] - streams.trueMapX[first])
                )
                val aligned = processor.headingAidingState != HeadingAidingState.UNALIGNED
                if (aligned && log.alignedSeconds.isNaN()) {
                    log.alignedSeconds = time
                }
                if (log.firstTiltSeconds.isNaN() && tilt > TILT_THRESHOLD_DEG) {
                    log.firstTiltSeconds = time
                }
                val rejected = processor.rejectedPedestrianUpdateCount
                if (rejected > previousRejected && log.firstRejectedSeconds.isNaN()) {
                    log.firstRejectedSeconds = time
                    log.tiltAtFirstRejectedDeg = tilt
                    log.headingAtFirstRejectedDeg =
                        Metrics.angleDifferenceRad(heading(attitude), heading(checkNotNull(truth[i]))) * DEG
                    log.trackAtFirstRejected = trackError
                }
                previousRejected = rejected

                if (time >= nextSecond && nextSecond <= WALK_SECONDS) {
                    processor.getVelocity(velocity)
                    val truthVelocity = streams.simulatedSamples[i].truth.velocityEnu
                    val mapError = if (aligned) {
                        processor.getMapPosition(position)
                        hypot(position[0] - streams.trueMapX[i], position[1] - streams.trueMapY[i])
                    } else {
                        Double.NaN
                    }
                    log.rows.add(
                        Row(
                            floor(time).toInt(), trackError, mapError,
                            abs(hypot(velocity[0], velocity[1]) - hypot(truthVelocity[0], truthVelocity[1])),
                            tilt, Metrics.angleDifferenceRad(heading(attitude), heading(checkNotNull(truth[i]))) * DEG,
                            processor.pedestrianUpdateCount, rejected
                        )
                    )
                    nextSecond++
                }
            }
            processor.getMapPosition(position)
            log.endMapError = hypot(position[0] - streams.trueMapX[last], position[1] - streams.trueMapY[last])
            log.endTrackError = trackError
            log.updates = processor.pedestrianUpdateCount
            log.rejected = processor.rejectedPedestrianUpdateCount
            log.steps = processor.stepCount
            log.meanTiltDeg = tiltSum / tiltCount
            return log
        }
    }
}
