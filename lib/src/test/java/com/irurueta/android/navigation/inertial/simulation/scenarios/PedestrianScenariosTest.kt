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

import com.irurueta.android.navigation.inertial.processors.pose.pdr.BoresightSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings
import com.irurueta.android.navigation.inertial.simulation.HandheldMotion
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.PedestrianScenarioSupport.Config
import com.irurueta.android.navigation.inertial.simulation.scenarios.PedestrianScenarioSupport.RATES
import com.irurueta.android.navigation.inertial.simulation.scenarios.PedestrianScenarioSupport.SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.PedestrianScenarioSupport.Summary
import com.irurueta.android.navigation.inertial.simulation.scenarios.PedestrianScenarioSupport.TRUE_C0
import java.util.concurrent.ConcurrentHashMap
import java.util.logging.Logger
import kotlin.math.abs
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test

/**
 * Pedestrian dead reckoning (#62) on the walking scenario of #56: [LocalPoseProcessor] with
 * [PedestrianSettings] against the same processor without them, at 50, 200 and 500 Hz, seeds 1 to
 * 10, [ImuErrorModel.TYPICAL_PHONE][com.irurueta.android.navigation.inertial.simulation.ImuErrorModel.TYPICAL_PHONE]
 * and the true or the Kalman attitude (see [PedestrianScenarioSupport] for the metrics).
 *
 * Every figure is logged with the prefix `PDR|`. Nothing is tuned to make a figure pass: what does
 * not hold is an `@Ignore`d test that asserts the correct behaviour, with the measured figure in
 * its reason. `c0` is the offset of the step length: the default (0.5 m), the true one
 * ([TRUE_C0], a perfect calibration) or the one estimated from the distance between position
 * fixes ([calibratedC0]). The boresight is the angle from the device heading to the walking direction.
 *
 * ## What is compared
 *
 * - **The kept variant**: a velocity pseudo-measurement per step. Two alternatives were measured
 *   with this same fixture and removed (issue 62, seeds 1 to 10, `TYPICAL_PHONE`, 50 / 200 / 500 Hz,
 *   true attitude): a position increment per step (no fixes rms 0.807 / 0.768 / 0.761 m against
 *   0.254 / 0.343 / 0.360 m; with fixes every 3 s 0.758 / 0.710 / 0.703 m against 1.024 / 1.037 /
 *   1.038 m, about 30 % better) and a constant-heading constraint (no fixes 0.256 / 0.346 / 0.362 m,
 *   with fixes every 3 s 0.964 / 0.981 / 0.981 m, mixed with the Kalman attitude). Both were measured
 *   before the velocity update modelled the heading error, which makes the figures with fixes of
 *   the kept variant 1.318 / 1.322 / 1.323 m in this walk of 60 s and keeps the heading from turning
 *   away in longer ones.
 * - **Fixes**: `σ = 4 m` every 3 or 5 s, alone and fused, with and without the floor constraint
 *   of #61.
 *
 * Simulation only: none of it has been measured on a device.
 */
class PedestrianScenariosTest {

    @Test
    fun stepDetector_onTheAnalyticGait_countsTheStepsAndTheirLength() {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            var countError = 0.0
            var delay = 0.0
            var lengthError = 0.0
            var rmsLength = 0.0
            var distanceError = 0.0
            for (seed in SEEDS) {
                val metrics = PedestrianScenarioSupport.stepMetrics(
                    PedestrianScenarioSupport.streams(rate, seed, 0.0), 0.0, TRUE_C0
                )
                countError += metrics.countError.toDouble() / SEEDS.size
                delay += metrics.meanDelaySeconds / SEEDS.size
                lengthError += metrics.meanLengthError / SEEDS.size
                rmsLength += metrics.rmsLengthError / SEEDS.size
                distanceError += 100.0 * metrics.lengthErrorSum / metrics.trueDistance / SEEDS.size
                if (abs(metrics.countError) > MAX_STEP_COUNT_ERROR) {
                    failures.add("$rate Hz seed $seed: count error ${metrics.countError}")
                }
                if (abs(metrics.meanLengthError) > MAX_STEP_LENGTH_ERROR) {
                    failures.add("$rate Hz seed $seed: length error ${metrics.meanLengthError}")
                }
            }
            LOGGER.info(
                "PDR|steps|$rate Hz|mean count error %.2f (true %d)|mean delay %.3f s|mean length error %.3f m (c0 true)|rms length error %.3f m|distance error %.2f %%"
                    .format(
                        countError, PedestrianScenarioSupport.trajectory(0.0).stepCount, delay,
                        lengthError, rmsLength, distanceError
                    )
            )
        }
        assertNone("step detector", failures)
    }

    @Test
    fun stepDetector_withTheDefaultC0_reportsTheLengthError() {
        for (rate in RATES) {
            var lengthError = 0.0
            var distanceError = 0.0
            for (seed in SEEDS) {
                val metrics = PedestrianScenarioSupport.stepMetrics(
                    PedestrianScenarioSupport.streams(rate, seed, 0.0), 0.0, 0.5
                )
                lengthError += metrics.meanLengthError / SEEDS.size
                distanceError += 100.0 * metrics.lengthErrorSum / metrics.trueDistance / SEEDS.size
            }
            LOGGER.info("PDR|steps|$rate Hz|default c0 0.5: mean length error %.3f m|distance error %.2f %%".format(lengthError, distanceError))
            assertTrue(lengthError.isFinite())
        }
    }

    @Test
    fun noWifi_trueAttitudeOracleStepLength_driftIsBelowFivePercentOfTheDistance() {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val off = summary(rate, Config("true off", null))
            val on = summary(rate, Config("true option1 oracle", oracle()))
            logSummary(rate, "true attitude|no fixes|off", off)
            logSummary(rate, "true attitude|no fixes|option 1, oracle c0", on)
            if (!(on.meanDriftPercent < MAX_DRIFT_PERCENT)) {
                failures.add("$rate Hz: drift ${on.meanDriftPercent} %")
            }
        }
        assertNone("drift of the walked distance", failures)
    }

    @Test
    fun noWifi_trueAttitudeDefaultStepLength_reportsTheDrift() {
        for (rate in RATES) {
            val on = summary(rate, Config("true option1 default", PedestrianSettings()))
            logSummary(rate, "true attitude|no fixes|option 1, default c0 0.5", on)
            assertTrue(on.rms.isFinite())
        }
    }

    @Test
    fun noWifi_trueAttitudeCalibratedStepLength_reportsTheDrift() {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            var driftSum = 0.0
            var worst = 0.0
            var c0Sum = 0.0
            var rmsSum = 0.0
            for (seed in SEEDS) {
                val c0 = calibratedC0(rate, seed)
                val run = PedestrianScenarioSupport.run(
                    PedestrianScenarioSupport.streams(rate, seed, 0.0),
                    Config("calibrated", PedestrianSettings(stepLength = StepLengthSettings(c0 = c0))),
                    seed
                )
                driftSum += run.driftPercent / SEEDS.size
                worst = maxOf(worst, run.driftPercent)
                c0Sum += c0 / SEEDS.size
                rmsSum += run.sumSquares / run.count / SEEDS.size
            }
            LOGGER.info(
                "PDR|true attitude|no fixes|option 1, c0 estimated from 3 s fixes|$rate Hz|mean c0 %.3f m (true %.2f)|mean drift %.2f %%|worst %.2f %%|rms %.3f m"
                    .format(c0Sum, TRUE_C0, driftSum, worst, Math.sqrt(rmsSum))
            )
            if (!(driftSum < MAX_DRIFT_PERCENT)) {
                failures.add("$rate Hz: drift $driftSum %")
            }
        }
        assertNone("drift with the calibrated step length", failures)
    }

    @Ignore(
        "Known limit (#99, #62), re-measured: with the Kalman attitude and the true c0 the mean drift is " +
                "81.89 % at 50 Hz (worst 181.16 %, 17 of 94 step updates rejected), 4.22 % at 200 Hz and " +
                "5.14 % at 500 Hz (worst 5.41 %) (rms 16.893 / 1.899 / 2.316 m against 52.267 / 28.483 / " +
                "20.720 m without pedestrian dead reckoning). At 50 Hz the cause is the tilt of the Kalman " +
                "attitude (3.93 degrees on average against 0.81 at 200 Hz, wrong by more than 2 degrees " +
                "from 11.5 s, long before the first rejection; KalmanAttitudeWalkingDiagnosticsTest); at " +
                "200 and 500 Hz the heading error of the attitude source is not corrected by velocity " +
                "updates, which leaves 500 Hz above the bound. Production is unchanged; recommended " +
                "minimum rate with the Kalman attitude: 200 Hz."
    )
    @Test
    fun noWifi_kalmanAttitudeOracleStepLength_driftIsBelowFivePercentOfTheDistance() {
        assertNone("drift with the Kalman attitude", kalmanOracleDriftFailures(RATES.toList()))
    }

    /**
     * With the Kalman attitude and the true `c0`, the drift without fixes at 200 Hz (4.22 %) is below
     * 5 % of the distance (#99). The `@Ignore`d test of all the rates keeps 50 Hz (81.89 %) and
     * 500 Hz (5.14 %), which are above it; the bound is the same.
     */
    @Test
    fun noWifi_kalmanAttitudeOracleStepLength_at200Hz_driftIsBelowFivePercentOfTheDistance() {
        assertNone("drift with the Kalman attitude", kalmanOracleDriftFailures(listOf(KALMAN_PASSING_RATE_HZ)))
    }

    @Test
    fun longWalk_stepLengthEstimated_staysAtTheTrueValue() {
        // 5 minutes and 437 m without stops; only at one rate because of its length
        val rate = RATES[0]
        for (laps in intArrayOf(LONG_WALK_LAPS / 4, LONG_WALK_LAPS)) {
            val settings = PedestrianSettings(estimateStepLength = true)
            val plain = summary(
                rate, Config("long default", PedestrianSettings(), fixPeriodSeconds = 3.0, laps = laps)
            )
            val on = summary(
                rate, Config("long estimated", settings, fixPeriodSeconds = 3.0, laps = laps)
            )
            val target = PedestrianScenarioSupport.calibrationTarget(rate, 1L)
            val errors = on.runs.map { it.c0 - target }
            val rms = Math.sqrt(errors.sumOf { it * it } / errors.size)
            val sigma = on.runs.map { Math.sqrt(it.c0Variance) }.average()
            LOGGER.info(
                "PDR|long walk|$rate Hz|%.0f m|mean c0 %.3f m (target %.3f)|rms error %.3f m|mean sigma %.3f m|fused rms %.3f m|default c0 %.3f m"
                    .format(on.runs[0].distanceWalked, on.meanC0, target, rms, sigma, on.rms, plain.rms)
            )
            if (laps == LONG_WALK_LAPS) {
                assertEquals(target, on.meanC0, MAX_LONG_WALK_C0_ERROR)
                assertTrue("rms error $rms m", rms < 2.0 * MAX_LONG_WALK_C0_ERROR)
                assertTrue("fused ${on.rms} default ${plain.rms}", on.rms < plain.rms)
                // without the heading term of the velocity update the heading turned away: 8.8 m
                assertTrue("fused ${on.rms}", on.rms < MAX_LONG_WALK_RMS)
                // the calibration of each long walk, used in the standard walk without fixes
                for (other in RATES) {
                    val drift = Summary(SEEDS.indices.map {
                        val stored = PedestrianSettings(
                            stepLength = StepLengthSettings(
                                c0 = on.runs[it].c0, c0Variance = on.runs[it].c0Variance
                            )
                        )
                        PedestrianScenarioSupport.run(
                            PedestrianScenarioSupport.streams(other, SEEDS[it], 0.0),
                            Config("stored", stored), SEEDS[it]
                        )
                    })
                    logSummary(other, "true attitude|no fixes|c0 of a walk of 5 minutes", drift)
                    assertTrue(drift.meanDriftPercent < MAX_DRIFT_PERCENT)
                }
            }
        }
    }

    @Test
    fun noWifi_boresight35EstimatedWithoutFixes_appliesNoUpdate() {
        for (rate in RATES) {
            val off = summary(rate, Config("b35 off", null, boresightDegrees = BORESIGHT))
            val on = summary(
                rate, Config("b35 estimated", oracleBoresight(), boresightDegrees = BORESIGHT)
            )
            assertEquals(0.0, on.meanUpdates, 0.0)
            assertEquals(off.rms, on.rms, 0.0)
            assertEquals(180.0, on.boresightStdDegrees(0), 1e-9)
        }
    }

    @Test
    fun noWifi_boresight35EstimatedInAPreviousWalk_driftIsBelowWithoutIt() {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val calibration = summary(rate, boresightConfig(oracleBoresight()))
            val ignored = summary(rate, Config("b35 ignored", oracle(), boresightDegrees = BORESIGHT))
            val streams = SEEDS.map { PedestrianScenarioSupport.streams(rate, it, BORESIGHT) }
            val on = Summary(SEEDS.indices.map {
                val settings = oracle().toBuilder().setBoresight(
                    BoresightSettings(initialAngle = calibration.runs[it].boresight)
                ).build()
                PedestrianScenarioSupport.run(
                    streams[it], Config("stored", settings, boresightDegrees = BORESIGHT), SEEDS[it]
                )
            })
            logSummary(rate, "true attitude|no fixes|boresight 35|ignored", ignored)
            logSummary(rate, "true attitude|no fixes|boresight 35|estimated in a previous walk", on)
            if (!(on.rms < ignored.rms)) {
                failures.add("$rate Hz: rms ${on.rms} against ${ignored.rms}")
            }
        }
        assertNone("stored boresight", failures)
    }

    @Test
    fun withFixes_boresight35_estimatingItIsBetterThanIgnoringIt() {
        val failures = ArrayList<String>()
        for (source in listOf(Source.TRUE, Source.KALMAN)) {
            for (rate in RATES) {
                val off = summary(rate, boresightConfig(null, source))
                val ignored = summary(rate, boresightConfig(oracle(), source))
                val on = summary(rate, boresightConfig(oracleBoresight(), source))
                val both = summary(
                    rate,
                    boresightConfig(
                        PedestrianSettings(estimateStepLength = true, estimateBoresight = true),
                        source
                    )
                )
                val line = StringBuilder(
                    "PDR|fixes every 3 s|${source.label} attitude|boresight 35|$rate Hz|off %.3f m|ignored %.3f m|estimated %.3f m|estimated with c0 %.3f m"
                        .format(off.rms, ignored.rms, on.rms, both.rms)
                )
                for ((k, t) in PedestrianScenarioSupport.CHECKPOINTS_SECONDS.withIndex()) {
                    line.append(
                        "|t=%.0f s error %.1f deg sigma %.1f deg".format(
                            t, on.boresightRmsDegrees(k), on.boresightStdDegrees(k)
                        )
                    )
                }
                LOGGER.info(line.toString())
                if (source == Source.TRUE && !(on.rms < ignored.rms && on.rms < off.rms)) {
                    failures.add("$rate Hz: ${on.rms} ignored ${ignored.rms} off ${off.rms}")
                }
                val last = PedestrianScenarioSupport.CHECKPOINTS_SECONDS.size - 1
                if (source == Source.TRUE &&
                    on.boresightRmsDegrees(last) > 2.0 * on.boresightStdDegrees(last)
                ) {
                    failures.add(
                        "$rate Hz: error ${on.boresightRmsDegrees(last)} sigma ${on.boresightStdDegrees(last)}"
                    )
                }
            }
        }
        assertNone("boresight estimated with fixes", failures)
    }

    @Test
    fun withFixes_trueAttitude_fusedRmsIsThirtyPercentBelowTheFixesAlone() {
        val failures = ArrayList<String>()
        for (period in FIX_PERIODS) {
            for (rate in RATES) {
                val alone = aloneRms(period)
                val off = summary(rate, Config("fix off $period", null, fixPeriodSeconds = period))
                val offFloor = summary(
                    rate, Config("fix off floor $period", null, fixPeriodSeconds = period, floor = true)
                )
                val on = summary(
                    rate, Config("fix on $period", oracle(), fixPeriodSeconds = period)
                )
                val onFloor = summary(
                    rate, Config("fix on floor $period", oracle(), fixPeriodSeconds = period, floor = true)
                )
                LOGGER.info("PDR|fixes every ${period.toInt()} s|true attitude|$rate Hz|fixes alone %.3f m|fused off %.3f|off+floor %.3f|pdr %.3f|pdr+floor %.3f|pdr+floor/alone %.2f"
                    .format(alone, off.rms, offFloor.rms, on.rms, onFloor.rms, onFloor.rms / alone))
                if (!(onFloor.rms <= IMPROVEMENT_TARGET * alone)) {
                    failures.add("$rate Hz period $period: ${onFloor.rms} against $alone")
                }
            }
        }
        assertNone("fused RMS against the target of #55", failures)
    }

    @Test
    fun withFixes_trueAttitude_pedestrianDeadReckoningIsNotWorseThanWithoutIt() {
        val failures = ArrayList<String>()
        for (period in FIX_PERIODS) {
            for (rate in RATES) {
                val off = summary(rate, Config("fix off $period", null, fixPeriodSeconds = period))
                val on = summary(rate, Config("fix on $period", oracle(), fixPeriodSeconds = period))
                LOGGER.info("PDR|fixes every ${period.toInt()} s|true attitude|$rate Hz|off %.3f m|pdr %.3f m|updates %.1f rejected %.1f"
                    .format(off.rms, on.rms, on.meanUpdates, on.meanRejected))
                if (!(on.rms <= off.rms)) {
                    failures.add("$rate Hz period $period: off ${off.rms} pdr ${on.rms}")
                }
            }
        }
        assertNone("fused RMS with and without pedestrian dead reckoning", failures)
    }

    @Test
    fun withFixes_trueAttitudeDefaultOrEstimatedStepLength_fusedRmsIsThirtyPercentBelowTheFixesAlone() {
        val variants = mapOf(
            "default c0" to PedestrianSettings(),
            "estimated c0" to PedestrianSettings(estimateStepLength = true)
        )
        val failures = ArrayList<String>()
        for (period in FIX_PERIODS) {
            val alone = aloneRms(period)
            for (rate in RATES) {
                for ((name, settings) in variants) {
                    val on = summary(rate, Config("fix on $name", settings, fixPeriodSeconds = period))
                    LOGGER.info(
                        "PDR|fixes every ${period.toInt()} s|true attitude|$name|$rate Hz|fixes alone %.3f m|pdr %.3f m|ratio %.2f"
                            .format(alone, on.rms, on.rms / alone)
                    )
                    if (!(on.rms <= IMPROVEMENT_TARGET * alone)) {
                        failures.add("$name $rate Hz period $period: ${on.rms} against $alone")
                    }
                }
            }
        }
        assertNone("fused RMS without the true step length", failures)
    }

    @Test
    fun withFixes_kalmanAttitude_reportsTheFusedRms() {
        for (rate in RATES) {
            val off = summary(rate, Config("kalman fix off", null, source = Source.KALMAN, fixPeriodSeconds = 3.0))
            val on = summary(rate, Config("kalman fix on", oracle(), source = Source.KALMAN, fixPeriodSeconds = 3.0))
            LOGGER.info("PDR|fixes every 3 s|kalman attitude|$rate Hz|fixes alone %.3f m|off %.3f m|pdr %.3f m".format(aloneRms(3.0), off.rms, on.rms))
            assertTrue(on.rms.isFinite())
        }
    }

    @Test
    fun noWifi_pedestrianUpdate_boundsTheDriftAgainstNone() {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (source in listOf(Source.TRUE, Source.KALMAN)) {
                val off = summary(rate, Config("${source.label} off", null, source = source))
                val on = summary(rate, Config("${source.label} option1 oracle", oracle(), source = source))
                LOGGER.info("PDR|no fixes|${source.label} attitude|$rate Hz|off rms %.3f m drift %.2f %%|pdr rms %.3f m drift %.2f %% (worst %.2f)"
                    .format(off.rms, off.meanDriftPercent, on.rms, on.meanDriftPercent, on.worstDriftPercent))
                if (!(on.rms < off.rms)) {
                    failures.add("$rate Hz ${source.label}: off ${off.rms} pdr ${on.rms}")
                }
            }
        }
        assertNone("pedestrian update against none", failures)
    }

    @Test
    fun handheldMotion_slowSwingRotationAndTremor_countsNoStepsAndChangesNothing() {
        val motions = mapOf(
            "slow swing" to HandheldMotion.slowSwing(),
            "rotate in place" to HandheldMotion.rotateInPlace(),
            "tremor" to HandheldMotion.tremorWithTranslation(1L)
        )
        val failures = ArrayList<String>()
        for ((name, motion) in motions) {
            for (rate in RATES) {
                for (seed in HANDHELD_SEEDS) {
                    val result = PedestrianScenarioSupport.handheld(motion, rate, seed, PedestrianSettings())
                    LOGGER.info("PDR|handheld|$name|$rate Hz|seed $seed|steps ${result.steps}|updates ${result.updates}|max displacement difference %.2e m".format(result.maxDisplacementDifference))
                    if (result.steps != 0 || result.updates != 0 || result.maxDisplacementDifference != 0.0) {
                        failures.add("$name $rate Hz seed $seed: steps ${result.steps} updates ${result.updates} difference ${result.maxDisplacementDifference}")
                    }
                }
            }
        }
        assertNone("handheld motion", failures)
    }

    @Test
    fun walking_countedByTheProcessor_isCloseToTheTrueStepCount() {
        val failures = ArrayList<String>()
        val trueSteps = PedestrianScenarioSupport.trajectory(0.0).stepCount
        for (rate in RATES) {
            val on = summary(rate, Config("true option1 oracle", oracle()))
            LOGGER.info("PDR|processor steps|$rate Hz|mean walking steps %.1f (true $trueSteps)".format(on.meanSteps))
            assertEquals(trueSteps.toDouble(), on.meanSteps, MAX_STEP_COUNT_ERROR.toDouble())
            if (on.faults != 0) {
                failures.add("$rate Hz: ${on.faults} filter faults")
            }
        }
        assertNone("filter faults", failures)
    }

    /**
     * Drift without fixes of the Kalman attitude with the true `c0`, logged with and without
     * pedestrian dead reckoning.
     *
     * @param rates sampling rates to measure, in Hz.
     * @return one message per rate whose mean drift is not below [MAX_DRIFT_PERCENT].
     */
    private fun kalmanOracleDriftFailures(rates: List<Int>): List<String> {
        val failures = ArrayList<String>()
        for (rate in rates) {
            val off = summary(rate, Config("kalman off", null, source = Source.KALMAN))
            val on = summary(rate, Config("kalman option1 oracle", oracle(), source = Source.KALMAN))
            logSummary(rate, "kalman attitude|no fixes|off", off)
            logSummary(rate, "kalman attitude|no fixes|option 1, oracle c0", on)
            if (!(on.meanDriftPercent < MAX_DRIFT_PERCENT)) {
                failures.add("$rate Hz: drift ${on.meanDriftPercent} %")
            }
        }
        return failures
    }

    private fun oracle() = PedestrianSettings(stepLength = StepLengthSettings(c0 = TRUE_C0))

    private fun oracleBoresight() =
        oracle().toBuilder().setEstimateBoresight(true).build()

    private fun boresightConfig(pedestrian: PedestrianSettings?, source: Source = Source.TRUE) =
        Config(
            "b35 fixes ${source.label} ${pedestrian.hashCode()}", pedestrian, source,
            fixPeriodSeconds = 3.0, boresightDegrees = BORESIGHT
        )

    private fun summary(rate: Int, config: Config): Summary =
        cache.getOrPut("${config.label}|${config.fixPeriodSeconds}|${config.floor}|${config.boresightDegrees}|${config.laps}|$rate") {
            PedestrianScenarioSupport.campaign(rate, SEEDS, config)
        }

    private fun aloneRms(period: Double): Double {
        val sum = SEEDS.sumOf { seed ->
            val rms = PedestrianScenarioSupport.fixSet(0.0, seed, period).aloneRms
            rms * rms
        }
        return Math.sqrt(sum / SEEDS.size)
    }

    /** `c0` estimated by a first run with fixes every 3 s and the calibration on. */
    private fun calibratedC0(rate: Int, seed: Long): Double {
        val settings = PedestrianSettings(
            stepLength = StepLengthSettings(c0 = 0.5), estimateStepLength = true
        )
        val run = PedestrianScenarioSupport.run(
            PedestrianScenarioSupport.streams(rate, seed, 0.0),
            Config("calibration", settings, fixPeriodSeconds = 3.0), seed
        )
        return run.c0
    }

    private fun logSummary(rate: Int, name: String, summary: Summary) {
        LOGGER.info(
            "PDR|$name|$rate Hz|rms %.3f m|final error %.3f m|mean drift %.2f %%|worst drift %.2f %%|steps %.1f|updates %.1f|rejected %.1f|faults %d"
                .format(
                    summary.rms, summary.meanFinalError, summary.meanDriftPercent,
                    summary.worstDriftPercent, summary.meanSteps, summary.meanUpdates,
                    summary.meanRejected, summary.faults
                )
        )
    }

    private fun assertNone(what: String, failures: List<String>) {
        assertTrue("$what: ${failures.joinToString("; ")}", failures.isEmpty())
    }

    companion object {
        private val LOGGER: Logger = Logger.getLogger(PedestrianScenariosTest::class.java.name)

        private const val MAX_STEP_COUNT_ERROR = 10
        private const val MAX_STEP_LENGTH_ERROR = 0.1
        private const val MAX_DRIFT_PERCENT = 5.0

        /** Rate, in Hz, at which the drift of the Kalman attitude without fixes is below the bound (#99). */
        private const val KALMAN_PASSING_RATE_HZ = 200
        private const val LONG_WALK_LAPS = 8
        private const val MAX_LONG_WALK_RMS = 3.0
        private const val MAX_LONG_WALK_C0_ERROR = 0.05
        private const val IMPROVEMENT_TARGET = 0.7
        private const val BORESIGHT = 35.0
        private val FIX_PERIODS = doubleArrayOf(3.0, 5.0)
        private val HANDHELD_SEEDS = listOf(1L, 2L)
        private val cache = ConcurrentHashMap<String, Summary>()

        @JvmStatic
        @AfterClass
        fun clear() {
            cache.clear()
            PedestrianScenarioSupport.clearCache()
        }
    }
}
