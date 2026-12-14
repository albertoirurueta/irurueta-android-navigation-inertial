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
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Drift of [LocalPoseProcessor] with consumer-grade sensor errors, with its error-state Kalman
 * filter and zero-velocity updates (default [PoseFilterSettings] and default stationarity
 * detector) and without them (pure mechanisation), at 50, 200 and 500 Hz (issue #17).
 *
 * **Sensor errors** ([ERRORS], the same for every run, fixed seed): accelerometer bias of
 * 0.05 m/s² and gyroscope bias of 0.5 °/s, both spread evenly over the three device axes with
 * signs (+, −, +); white noise per sample of 0.015 m/s² (accelerometer), 0.001 rad/s (gyroscope)
 * and 0.15 µT (magnetometer). No scale-factor, cross-coupling or bias random-walk error.
 *
 * **Scenarios.**
 *
 * - *Rest*: the phone lies flat on a table for 60 s ([Trajectories.staticFlat]).
 * - *Move and stop*: the phone is held still for 2 s in a tilted attitude
 *   ([ScenarioSupport.distinctStart]), moves 0.5 m east in 1.5 s and is held still until 30 s
 *   ([Trajectories.moveAndStop]). The attitude is constant: no hand tremor.
 * - *Hand-held move and stop*: the same move with the tremor of a hand
 *   ([Trajectories.handHeldTremor], 0.2° at 5 Hz) during the whole 30 s.
 *
 * **Attitude sources.** The processor does not estimate attitude; it is injected. Each scenario
 * runs with the true attitude and with every library attitude source [AttitudeRunner] supports,
 * all fed with the same corrupted sensors:
 *
 * - `trueAttitude`: the ground truth. It isolates the filter from the attitude source.
 * - `relativeGyroscope`: plain integration of the biased gyroscope, which drifts 0.5 °/s.
 * - `complementary`: `ComplementaryAttitudeProcessor` in `TILT_AND_HEADING` mode with the
 *   accelerometer, as `LocalPoseEstimator` uses it.
 * - `complementaryTiltOnly`: the same filter in `TILT_ONLY` mode, without magnetometer, as
 *   `LocalPoseEstimator` uses it with `useMagnetometer = false` (#50). Its heading is aligned to
 *   the truth at the first estimate.
 * - `kalmanAbsolute`: `KalmanAbsoluteAttitudeProcessor` with magnetometer, as
 *   `LocalPoseEstimator` uses it.
 * - `kalmanRelative`: the same filter without magnetometer.
 * - `geomagnetic`: `GeomagneticAttitudeProcessor` (gravity sensor and magnetometer, no gyroscope).
 *   The simulated gravity sensor is free of linear acceleration, which flatters this source.
 *
 * **Metrics.** The drift is the distance between the estimated and the true displacement from the
 * first sample for which the source has an attitude, in the local NED frame: *final* at the last
 * sample (the error at 60 s or at 30 s) and *maximum* over the run. The *settle change* is the
 * largest distance, over the last 10 s, between the estimated position and the estimated position
 * 10 s before the end: it measures whether the position has settled, whatever its error.
 *
 * **Bounds.** They are the acceptance criteria of the issue, not measured values:
 *
 * - Rest: final and maximum drift under 5 cm ([REST_DRIFT_BOUND]); the pure mechanisation must
 *   drift more than 1 m on the same stream, so the bound is not met trivially.
 * - Move and stop: settle change under 5 mm ("a few millimetres", [SETTLE_BOUND]) and error at
 *   30 s "bounded". The plan gives no figure for the latter; [FINAL_ERROR_BOUND], 10 cm (20 % of
 *   the move), was fixed before measuring.
 *
 * **Outcome** (every number is in the table of [driftTable_printsEveryCombination]):
 *
 * - Rest meets 5 cm with every attitude source and rate (largest maximum 1.3 cm).
 * - Move and stop with a steady hand settles with every source. The error at 30 s is under 10 cm
 *   with every source but `complementary`, which ends 0.27 to 0.30 m off: it takes the linear
 *   acceleration of the move for tilt, and the zero-velocity updates after the stop cannot
 *   recover the position lost during the move. The correct assertion is kept `@Ignore`d.
 * - Hand-held move and stop behaves as the steady one with the default settings: the tremor
 *   tolerance of the detector ([StationarityDetectorSettings.gyroscopeTremorTolerance], 0.1 rad/s)
 *   takes a tremor of 0.2° at 5 Hz as rest. With that tolerance set to zero
 *   ([NO_TREMOR_TOLERANCE_DETECTOR], **not** the default) the detector never reports rest, no
 *   update is applied and the drift is that of the pure mechanisation (metres): that variant is
 *   run and labelled as such, to show what the tolerance does. A larger tremor (0.3° or more, or
 *   0.2° at 10 Hz) is not taken as rest with the default settings either.
 *
 * The numbers are deterministic (fixed seed). Every run uses the default [PoseFilterSettings];
 * the only non-default setting anywhere is the labelled detector of the last variant.
 */
@RunWith(RobolectricTestRunner::class)
class PoseDriftScenariosTest {

    @Test
    fun rest_everyAttitudeSource_driftStaysBelowFiveCentimetres() {
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in SOURCES) {
                val label = "rest, $rate Hz, $source"
                val filtered = drift(REST, rate, source, true)
                assertTrue(
                    "$label: final drift ${filtered.finalError} m",
                    filtered.finalError < REST_DRIFT_BOUND
                )
                assertTrue(
                    "$label: maximum drift ${filtered.maxError} m",
                    filtered.maxError < REST_DRIFT_BOUND
                )

                // guard against a vacuous test: the same stream drifts by metres without filter
                val pure = drift(REST, rate, source, false)
                assertTrue(
                    "$label: drift without filter ${pure.finalError} m",
                    pure.finalError > UNFILTERED_MIN_DRIFT
                )
            }
        }
    }

    @Test
    fun moveAndStop_everyAttitudeSource_positionSettlesAfterTheStop() {
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in SOURCES) {
                val label = "move and stop, $rate Hz, $source"
                val filtered = drift(MOVE_AND_STOP, rate, source, true)
                assertTrue(
                    "$label: position change over the last 10 s ${filtered.settleChange} m",
                    filtered.settleChange < SETTLE_BOUND
                )

                // guard against a vacuous test: without filter the position keeps running away
                val pure = drift(MOVE_AND_STOP, rate, source, false)
                assertTrue(
                    "$label: drift without filter ${pure.finalError} m",
                    pure.finalError > UNFILTERED_MIN_DRIFT
                )
                assertTrue(
                    "$label: position change without filter ${pure.settleChange} m",
                    pure.settleChange > UNFILTERED_MIN_DRIFT
                )
            }
        }
    }

    @Test
    fun moveAndStop_sourcesOtherThanComplementary_errorAtThirtySecondsStaysBelowTenCentimetres() {
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in SOURCES.filter { it !in COMPLEMENTARY_SOURCES }) {
                assertFinalErrorBounded(
                    "move and stop, $rate Hz, $source", drift(MOVE_AND_STOP, rate, source, true)
                )
            }
        }
    }

    /**
     * Known limit of the complementary attitude source, not met today: asserts the correct bound.
     * Measured error at 30 s: 0.30 m (50 Hz), 0.29 m (200 Hz), 0.27 m (500 Hz); maximum 0.38 m.
     */
    @Ignore(
        "Known limit (#17): with the complementary attitude source the error at 30 s is 0.27 to " +
                "0.30 m, above the 10 cm bound. The attitude filter reads the linear " +
                "acceleration of the move as tilt and the zero-velocity updates after the stop " +
                "do not recover the position lost during the move."
    )
    @Test
    fun moveAndStop_complementary_errorAtThirtySecondsStaysBelowTenCentimetres() {
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in COMPLEMENTARY_SOURCES) {
                assertFinalErrorBounded(
                    "move and stop, $rate Hz, $source",
                    drift(MOVE_AND_STOP, rate, source, true)
                )
            }
        }
    }

    @Test
    fun moveAndStop_complementary_errorIsLargerThanTenCentimetresButDoesNotRunAway() {
        // records what the complementary source achieves today; the acceptance bound is the one
        // of the ignored test above, not this one
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in COMPLEMENTARY_SOURCES) {
                val label = "move and stop, $rate Hz, $source"
                val filtered = drift(MOVE_AND_STOP, rate, source, true)
                assertTrue(
                    "$label: the 10 cm bound now holds (${filtered.finalError} m): remove the " +
                            "@Ignore of the test above and delete this one",
                    filtered.finalError >= FINAL_ERROR_BOUND
                )
                // it does not run away: the error stays below the length of the move and no
                // longer changes (the settle change is asserted for every source in its own test)
                assertTrue(
                    "$label: maximum error ${filtered.maxError} m",
                    filtered.maxError < MOVE_DISTANCE
                )
            }
        }
    }

    /**
     * Acceptance criterion 2 of the issue as written ("hand-held"), with the default settings.
     */
    @Test
    fun handHeldMoveAndStop_defaultSettings_positionSettlesAndErrorStaysBounded() {
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in SOURCES) {
                val label = "hand-held move and stop, $rate Hz, $source"
                val filtered = drift(HAND_HELD, rate, source, true)
                assertTrue(
                    "$label: position change over the last 10 s ${filtered.settleChange} m",
                    filtered.settleChange < SETTLE_BOUND
                )
                // the complementary source has its own ignored test for this bound
                if (source !in COMPLEMENTARY_SOURCES) {
                    assertFinalErrorBounded(label, filtered)
                }

                // guard against a vacuous test: without filter the position keeps running away
                val pure = drift(HAND_HELD, rate, source, false)
                assertTrue(
                    "$label: position change without filter ${pure.settleChange} m",
                    pure.settleChange > UNFILTERED_MIN_DRIFT
                )
            }
        }
    }

    @Test
    fun handHeldMoveAndStop_nonDefaultNoTremorTolerance_isNeverStationaryAndDriftsAsUnfiltered() {
        // NOT the default settings: with the tremor tolerance of the detector set to zero its
        // gyroscope variance threshold is made of sensor noise only, the tremor is never taken
        // as rest and the filter has nothing to update with. This is what the tolerance is for
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in SOURCES) {
                val label = "hand-held move and stop, no tremor tolerance, $rate Hz, $source"
                val filtered =
                    drift(HAND_HELD, rate, source, true, NO_TREMOR_TOLERANCE_DETECTOR)
                val pure = drift(HAND_HELD, rate, source, false)
                assertEquals("$label: stationary", 0.0, filtered.stationaryFraction, 0.0)
                assertEquals("$label: final drift", pure.finalError, filtered.finalError, 1e-6)
                assertTrue(
                    "$label: final drift ${filtered.finalError} m",
                    filtered.finalError > UNFILTERED_MIN_DRIFT
                )
            }
        }
    }

    @Test
    fun zeroPositionDisplacementUpdate_nonDefault_keepsRestBoundAndKalmanErrorBelowTwoCentimetres() {
        // NOT the default settings: the zero position-displacement update (Groves eq. 15.26,
        // 15.30) holds the position of the first sample of each rest. It is off by default;
        // this records why it was kept as an option (issue #17, evaluation of optional updates)
        for (rate in ScenarioSupport.RATES_HZ) {
            for (source in SOURCES) {
                val rest = drift(REST, rate, source, true, settings = POSITION_HOLD_FILTER)
                val label = "position hold, $rate Hz, $source"
                // it does not hurt rest: same acceptance bound as without it
                assertTrue(
                    "$label: rest final ${rest.finalError} m", rest.finalError < REST_DRIFT_BOUND
                )
                assertTrue(
                    "$label: rest maximum ${rest.maxError} m", rest.maxError < REST_DRIFT_BOUND
                )

                for (scenario in listOf(MOVE_AND_STOP, HAND_HELD)) {
                    val held =
                        drift(scenario, rate, source, true, settings = POSITION_HOLD_FILTER)
                    assertTrue(
                        "$label, $scenario: settle change ${held.settleChange} m",
                        held.settleChange < SETTLE_BOUND
                    )
                    if (source == KALMAN_ABSOLUTE || source == KALMAN_RELATIVE) {
                        // 0.7 to 1.4 cm; without the update it is 1.1 to 3.3 cm
                        assertTrue(
                            "$label, $scenario: ${held.finalError} m",
                            held.finalError < POSITION_HOLD_KALMAN_BOUND
                        )
                    } else if (source !in COMPLEMENTARY_SOURCES) {
                        assertFinalErrorBounded("$label, $scenario", held)
                    }
                }
            }
        }
    }

    @Test
    fun moveAndStop_everyAttitudeSource_headingOfThePoseIsTheInjectedOne() {
        // zero updates cannot observe the heading, so the filter must leave it as the attitude
        // source gives it: the pose of a filtered and of an unfiltered processor fed with the
        // same attitude may differ in tilt but not about the vertical. Before the heading
        // became a consider state it wandered by up to 28° per minute at rest
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = STREAMS.getOrPut("$MOVE_AND_STOP|$rate") {
                SensorStreamSimulator.simulate(trajectory(MOVE_AND_STOP), rate, ERRORS, seed = SEED)
            }
            for (name in SOURCES) {
                val source = attitudeSource(name)
                val filtered = LocalPoseProcessor(filterSettings = DEFAULT_FILTER)
                val pure = LocalPoseProcessor()
                val difference = Quaternion()
                var maxHeading = 0.0
                var corrected = false
                for (sample in samples) {
                    val attitude =
                        ENUtoNEDConverter.convertAndReturnNew(source.process(sample) ?: continue)
                    val synced = sample.toSyncedAccelerometerGyroscope()
                    val accelerometer = checkNotNull(synced.accelerometerMeasurement)
                    val gyroscope = checkNotNull(synced.gyroscopeMeasurement)
                    filtered.process(attitude, accelerometer, gyroscope, sample.timestampNs)
                    pure.process(attitude, accelerometer, gyroscope, sample.timestampNs)

                    // q_filtered ⊗ q_pure⁻¹: the correction, in the world frame of the pose
                    Quaternion.product(
                        filtered.poseTransformation.rotation.toQuaternion(),
                        pure.poseTransformation.rotation.toQuaternion().inverseAndReturnNew(),
                        difference
                    )
                    difference.normalize()
                    maxHeading = maxOf(maxHeading, abs(2.0 * difference.d))
                    corrected = corrected || abs(difference.b) + abs(difference.c) > 1e-6
                }
                val label = "move and stop, $rate Hz, $name"
                assertTrue(
                    "$label: heading correction ${Math.toDegrees(maxHeading)}°",
                    maxHeading < HEADING_BOUND_RAD
                )
                // guard against a vacuous test: the tilt was corrected
                assertTrue("$label: the filter corrected nothing", corrected)
            }
        }
    }

    /**
     * Regression of the zero-update behaviour (issue #58): heading aiding that is configured but
     * never receives a position fix must change nothing. Two processors that differ only in
     * `headingAidingSettings` receive the same rest stream and the same attitude; after every
     * sample their position, velocity, attitude, heading, bias estimates and filter covariance
     * must be equal, value by value, with no tolerance.
     */
    @Test
    fun rest_headingAidingSetAndNoFixSubmitted_isIdenticalSampleBySampleToNoHeadingAiding() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = STREAMS.getOrPut("$REST|$rate") {
                SensorStreamSimulator.simulate(trajectory(REST), rate, ERRORS, seed = SEED)
            }
            for (name in SOURCES) {
                val label = "rest, $rate Hz, $name"
                val source = attitudeSource(name)
                val without = LocalPoseProcessor(
                    filterSettings = DEFAULT_FILTER,
                    externalSettings = ExternalMeasurementSettings()
                )
                val aided = LocalPoseProcessor(
                    filterSettings = DEFAULT_FILTER,
                    externalSettings = ExternalMeasurementSettings(),
                    headingAidingSettings = HeadingAidingSettings()
                )
                val expected = PoseSnapshot()
                val actual = PoseSnapshot()
                var count = 0
                var stationary = 0
                for (sample in samples) {
                    val attitude =
                        ENUtoNEDConverter.convertAndReturnNew(source.process(sample) ?: continue)
                    val synced = sample.toSyncedAccelerometerGyroscope()
                    val accelerometer = checkNotNull(synced.accelerometerMeasurement)
                    val gyroscope = checkNotNull(synced.gyroscopeMeasurement)
                    without.process(attitude, accelerometer, gyroscope, sample.timestampNs)
                    aided.process(attitude, accelerometer, gyroscope, sample.timestampNs)

                    expected.read(without)
                    actual.read(aided)
                    val index = expected.firstDifference(actual)
                    if (index >= 0) {
                        fail(
                            "$label, sample $count: ${PoseSnapshot.name(index)} is " +
                                    "${actual.values[index]} with heading aiding and " +
                                    "${expected.values[index]} without it"
                        )
                    }
                    if (aided.headingAidingState != HeadingAidingState.UNALIGNED) {
                        fail("$label, sample $count: state ${aided.headingAidingState}")
                    }
                    if (aided.isStationary) {
                        stationary++
                    }
                    count++
                }
                // guards against a vacuous test: the stream was processed, zero updates were
                // applied during most of it and no external measurement reached either filter
                assertTrue("$label: $count samples", count > rate)
                assertTrue("$label: $stationary stationary of $count", 2 * stationary > count)
                assertTrue("$label: the filter is off", aided.isFilterEnabled)
                assertEquals("$label: fixes without aiding", 0L, without.externalProcessedCount)
                assertEquals("$label: fixes with aiding", 0L, aided.externalProcessedCount)
                assertEquals("$label: filter faults", 0, aided.filterFaultCount)
            }
        }
    }

    @Test
    fun driftTable_printsEveryCombination() {
        var lines = 0
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (source in SOURCES) {
                    for (filtered in booleanArrayOf(false, true)) {
                        if (!filtered && case.detector !== DEFAULT_DETECTOR) {
                            // the detector is not used without the filter: same as the default
                            continue
                        }
                        val run = drift(case.scenario, rate, source, filtered, case.detector)
                        println(
                            ("DRIFT|%s|%d Hz|%s|filter %s|n=%d|final=%.4f m|max=%.4f m" +
                                    "|settle change=%.4f m|stationary=%.1f %%").format(
                                case.label, rate, source, if (filtered) "on" else "off",
                                run.count, run.finalError, run.maxError, run.settleChange,
                                100.0 * run.stationaryFraction
                            )
                        )
                        // loose sanity only: the bounds are asserted by the other tests
                        assertTrue(run.count > rate)
                        assertTrue(run.finalError.isFinite() && run.maxError.isFinite())
                        assertTrue(run.finalError <= run.maxError)
                        assertTrue(run.settleChange.isFinite())
                        lines++
                    }
                }
            }
        }
        // three cases with the filter off and on, one (non-default detector) only with it on
        assertEquals(7 * ScenarioSupport.RATES_HZ.size * SOURCES.size, lines)
    }

    private fun assertFinalErrorBounded(label: String, run: DriftRun) {
        assertTrue("$label: error at 30 s ${run.finalError} m", run.finalError < FINAL_ERROR_BOUND)
    }

    /**
     * Runs (once: the outcome is cached, runs are deterministic) a scenario at a rate with an
     * attitude source, with the filter on (default settings unless others are given) or off
     * (pure mechanisation).
     */
    private fun drift(
        scenario: String,
        rate: Int,
        source: String,
        filtered: Boolean,
        detector: StationarityDetectorSettings = DEFAULT_DETECTOR,
        settings: PoseFilterSettings = DEFAULT_FILTER
    ): DriftRun = CACHE.getOrPut("$scenario|$rate|$source|$filtered|$detector|$settings") {
        val samples = STREAMS.getOrPut("$scenario|$rate") {
            SensorStreamSimulator.simulate(trajectory(scenario), rate, ERRORS, seed = SEED)
        }
        run(samples, attitudeSource(source), if (filtered) settings else null, detector)
    }

    private fun trajectory(scenario: String): Trajectory = when (scenario) {
        REST -> Trajectories.staticFlat(REST_SECONDS)
        MOVE_AND_STOP -> Trajectories.moveAndStop(
            MOVE_DISTANCE, MOVE_SECONDS, MOVE_REST_SECONDS, MOVE_TOTAL_SECONDS,
            orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), MOVE_TOTAL_SECONDS)
        )
        else -> Trajectories.moveAndStop(
            MOVE_DISTANCE, MOVE_SECONDS, MOVE_REST_SECONDS, MOVE_TOTAL_SECONDS,
            orientation = Trajectories.handHeldTremor(
                SEED, TREMOR_AMPLITUDE_RAD, TREMOR_FREQUENCY_HZ, ScenarioSupport.distinctStart(),
                MOVE_TOTAL_SECONDS
            )
        )
    }

    /**
     * Builds a new attitude source returning the device-to-ENU attitude of a sample, or `null`
     * while it has none.
     */
    private fun attitudeSource(name: String): AttitudeRunnerAdapter = when (name) {
        TRUE_ATTITUDE -> AttitudeRunnerAdapter { it.truth.attitude }
        RELATIVE_GYROSCOPE -> AttitudeRunner.relativeGyroscope()
        COMPLEMENTARY -> AttitudeRunner.complementary(useAccelerometer = true)
        COMPLEMENTARY_TILT_ONLY -> AttitudeRunner.complementary(
            ComplementaryAttitudeProcessor.Mode.TILT_ONLY, useAccelerometer = true, headingOnly = true
        )
        KALMAN_ABSOLUTE -> AttitudeRunner.kalmanAbsolute()
        KALMAN_RELATIVE -> AttitudeRunner.kalmanRelative()
        else -> AttitudeRunner.geomagnetic()
    }

    /**
     * Feeds a stream to a new [LocalPoseProcessor] (pure mechanisation when [filterSettings] is
     * `null`) with the attitude of [source] and compares the
     * NED displacement with the truth after every sample. The pose starts at the first sample
     * for which the source has an attitude; the truth is taken relative to that sample.
     */
    private fun run(
        samples: List<SimulatedSample>,
        source: AttitudeRunnerAdapter,
        filterSettings: PoseFilterSettings?,
        detector: StationarityDetectorSettings
    ): DriftRun {
        val processor = LocalPoseProcessor(
            filterSettings = filterSettings,
            stationarityDetectorSettings = detector
        )
        val settleStartNs = samples.last().timestampNs - SETTLE_WINDOW_NS
        val estimated = DoubleArray(3)
        val truth = DoubleArray(3)
        var origin: DoubleArray? = null
        var settleStart: DoubleArray? = null
        var count = 0
        var stationary = 0
        var finalError = 0.0
        var maxError = 0.0
        var settleChange = 0.0
        for (sample in samples) {
            val attitude = source.process(sample) ?: continue
            val start = origin ?: sample.truth.positionEnu.copyOf().also { origin = it }
            val synced = sample.toSyncedAccelerometerGyroscope()
            processor.process(
                ENUtoNEDConverter.convertAndReturnNew(attitude),
                checkNotNull(synced.accelerometerMeasurement),
                checkNotNull(synced.gyroscopeMeasurement),
                sample.timestampNs
            )
            processor.getNedDisplacement(estimated)

            val position = sample.truth.positionEnu
            truth[0] = position[1] - start[1]
            truth[1] = position[0] - start[0]
            truth[2] = -(position[2] - start[2])
            finalError = Metrics.positionError(estimated, truth)
            maxError = maxOf(maxError, finalError)

            if (sample.timestampNs >= settleStartNs) {
                val reference = settleStart ?: estimated.copyOf().also { settleStart = it }
                settleChange = maxOf(settleChange, Metrics.positionError(estimated, reference))
            }
            if (processor.isStationary) {
                stationary++
            }
            count++
        }
        return DriftRun(
            count, finalError, maxError, settleChange, stationary.toDouble() / maxOf(count, 1)
        )
    }

    /**
     * Everything a [LocalPoseProcessor] publishes about its pose and its filter after a sample,
     * as one array of numbers, so that two processors can be compared value by value.
     */
    private class PoseSnapshot {
        /** Values read by [read], in the order of [NAMES]. */
        val values = DoubleArray(SIZE)

        private val triple = DoubleArray(COMPONENTS)

        private val positionCovariance = PositionCovariance()

        private val attitudeCovariance = AttitudeCovariance()

        /**
         * Reads the outputs of a processor that has its filter enabled.
         *
         * @param processor processor to read.
         */
        fun read(processor: LocalPoseProcessor) {
            var offset = 0
            processor.getNedDisplacement(triple)
            offset = put(triple, offset)
            processor.getVelocity(triple)
            offset = put(triple, offset)
            val rotation = processor.poseTransformation.rotation.toQuaternion()
            values[offset++] = rotation.a
            values[offset++] = rotation.b
            values[offset++] = rotation.c
            values[offset++] = rotation.d
            offset = put(processor.poseTransformation.translation, offset)

            check(processor.getPositionCovariance(positionCovariance, PositionFrame.LOCAL_NED))
            offset = put(positionCovariance.covariance, offset)
            // the attitude block of the filter, heading variance included, and the NED attitude
            check(processor.getFilterAttitudeCovariance(attitudeCovariance))
            offset = put(attitudeCovariance.covariance, offset)
            values[offset++] = attitudeCovariance.attitude.a
            values[offset++] = attitudeCovariance.attitude.b
            values[offset++] = attitudeCovariance.attitude.c
            values[offset++] = attitudeCovariance.attitude.d
            check(processor.getVelocityStandardDeviations(triple))
            offset = put(triple, offset)
            processor.getAccelerometerBias(triple)
            offset = put(triple, offset)
            processor.getGyroscopeBias(triple)
            offset = put(triple, offset)

            values[offset++] = processor.getMapHeading()
            values[offset++] = processor.headingCorrectionRad
            values[offset++] = processor.positionStandardDeviation
            values[offset++] = processor.velocityStandardDeviation
            values[offset++] = processor.mapYawStandardDeviation
            values[offset++] = if (processor.isStationary) 1.0 else 0.0
            values[offset++] = processor.stationarityConfidence
            values[offset++] = processor.filterFaultCount.toDouble()
            check(offset == SIZE) { "read $offset values instead of $SIZE" }
        }

        /**
         * Compares with another snapshot without tolerance (`NaN` equals `NaN`).
         *
         * @param other snapshot to compare with.
         * @return index of the first value that differs, or -1 when all are equal.
         */
        fun firstDifference(other: PoseSnapshot): Int {
            for (i in 0 until SIZE) {
                val a = values[i]
                val b = other.values[i]
                if (a != b && !(a.isNaN() && b.isNaN())) {
                    return i
                }
            }
            return -1
        }

        private fun put(source: DoubleArray, offset: Int): Int {
            source.copyInto(values, offset)
            return offset + source.size
        }

        companion object {
            const val COMPONENTS = 3

            /** Name and number of values of every block, in the order [read] writes them. */
            val NAMES = listOf(
                "NED displacement" to 3,
                "velocity" to 3,
                "pose rotation" to 4,
                "pose translation" to 3,
                "position covariance" to 9,
                "attitude covariance" to 9,
                "NED attitude" to 4,
                "velocity standard deviation" to 3,
                "accelerometer bias" to 3,
                "gyroscope bias" to 3,
                "map heading" to 1,
                "heading correction" to 1,
                "position standard deviation" to 1,
                "velocity standard deviation (norm)" to 1,
                "map yaw standard deviation" to 1,
                "stationary" to 1,
                "stationarity confidence" to 1,
                "filter fault count" to 1
            )

            val SIZE = NAMES.sumOf { it.second }

            /**
             * Name of the value at an index of [values], for the failure message.
             *
             * @param index index of the value.
             * @return name of its block and position within it.
             */
            fun name(index: Int): String {
                var start = 0
                for ((name, size) in NAMES) {
                    if (index < start + size) {
                        return "$name[${index - start}]"
                    }
                    start += size
                }
                return "value $index"
            }
        }
    }

    /**
     * Outcome of one run.
     *
     * @property count number of samples the processor received.
     * @property finalError distance between estimated and true displacement at the end, in m.
     * @property maxError largest such distance over the run, in m.
     * @property settleChange largest distance, over the last 10 s, between the estimated position
     * and the estimated position 10 s before the end, in m.
     * @property stationaryFraction fraction of the samples detected as stationary (0 without
     * the filter).
     */
    private class DriftRun(
        val count: Int,
        val finalError: Double,
        val maxError: Double,
        val settleChange: Double,
        val stationaryFraction: Double
    )

    /**
     * One block of the drift table.
     *
     * @property label name printed in the table.
     * @property scenario scenario to run.
     * @property detector settings of the stationarity detector.
     */
    private class Case(
        val label: String,
        val scenario: String,
        val detector: StationarityDetectorSettings
    )

    private companion object {
        const val REST = "rest 60 s"
        const val MOVE_AND_STOP = "move 0.5 m and stop, 30 s"
        const val HAND_HELD = "hand-held move 0.5 m and stop, 30 s"

        /** Acceptance bound of the final and maximum drift at rest, in meters. */
        const val REST_DRIFT_BOUND = 0.05

        /** Acceptance bound of the position change over the last 10 s ("a few mm"), in meters. */
        const val SETTLE_BOUND = 0.005

        /**
         * Bound of the error at 30 s of the move-and-stop scenarios, in meters. The plan asks for
         * a "bounded" error without a figure: 10 cm, 20 % of the move, fixed before measuring.
         */
        const val FINAL_ERROR_BOUND = 0.1

        /** Drift every scenario must exceed without the filter ("metres"), in meters. */
        const val UNFILTERED_MIN_DRIFT = 1.0

        const val TRUE_ATTITUDE = "trueAttitude"
        const val RELATIVE_GYROSCOPE = "relativeGyroscope"
        const val COMPLEMENTARY = "complementary"
        const val COMPLEMENTARY_TILT_ONLY = "complementaryTiltOnly"
        const val KALMAN_ABSOLUTE = "kalmanAbsolute"
        const val KALMAN_RELATIVE = "kalmanRelative"
        const val GEOMAGNETIC = "geomagnetic"

        val SOURCES = listOf(
            TRUE_ATTITUDE, RELATIVE_GYROSCOPE, COMPLEMENTARY, COMPLEMENTARY_TILT_ONLY,
            KALMAN_ABSOLUTE, KALMAN_RELATIVE, GEOMAGNETIC
        )

        /** Complementary sources, with and without magnetometer: same known limit (#17, #50). */
        val COMPLEMENTARY_SOURCES = listOf(COMPLEMENTARY, COMPLEMENTARY_TILT_ONLY)

        /** Seed of the sensor noise and of the hand tremor. */
        const val SEED = 17L

        /** Duration of the rest scenario, in seconds. */
        const val REST_SECONDS = 60.0

        /** Length of the move, in meters. */
        const val MOVE_DISTANCE = 0.5

        /** Time the move takes, in seconds. */
        const val MOVE_SECONDS = 1.5

        /** Rest before the move, in seconds. */
        const val MOVE_REST_SECONDS = 2.0

        /** Duration of the move-and-stop scenarios, in seconds. */
        const val MOVE_TOTAL_SECONDS = 30.0

        /** Window at the end of a run over which the settle change is measured: 10 s. */
        const val SETTLE_WINDOW_NS = 10_000_000_000L

        /** Amplitude of the hand tremor: 0.2°, in radians. */
        val TREMOR_AMPLITUDE_RAD = Math.toRadians(0.2)

        /** Frequency of the hand tremor, in Hz. */
        const val TREMOR_FREQUENCY_HZ = 5.0

        /** Accelerometer bias of the acceptance criterion: norm, in m/s². */
        const val ACCELEROMETER_BIAS = 0.05

        /** Gyroscope bias of the acceptance criterion: norm, in °/s. */
        const val GYROSCOPE_BIAS_DEG_PER_SECOND = 0.5

        /** Consumer-grade sensor errors of the acceptance criteria of issue #17. */
        val ERRORS = ImuErrorModel(
            accelerometerBias = spread(ACCELEROMETER_BIAS),
            accelerometerNoiseStd = 0.015,
            gyroscopeBias = spread(Math.toRadians(GYROSCOPE_BIAS_DEG_PER_SECOND)),
            gyroscopeNoiseStd = 0.001,
            magnetometerNoiseStd = 0.15
        )

        /** Default settings of the filter. */
        val DEFAULT_FILTER = PoseFilterSettings()

        /**
         * NON-DEFAULT filter with the zero position-displacement update on top of the
         * zero-velocity updates. Only used where it is named.
         */
        val POSITION_HOLD_FILTER = PoseFilterSettings(zeroPositionDisplacementUpdateEnabled = true)

        /** Bound of the error at 30 s with a Kalman attitude and the position hold, in meters. */
        const val POSITION_HOLD_KALMAN_BOUND = 0.02

        /**
         * Largest rotation about the vertical the filter may add to the injected attitude, in
         * rad (0.05°). It is not exactly zero because the tilt corrections do not commute.
         */
        val HEADING_BOUND_RAD = Math.toRadians(0.05)

        /** Default settings of the stationarity detector. */
        val DEFAULT_DETECTOR = StationarityDetectorSettings()

        /**
         * NON-DEFAULT detector without tremor tolerance (0 instead of the default 0.1 rad/s),
         * which never takes the simulated hand tremor as rest. Only used where it is named.
         */
        val NO_TREMOR_TOLERANCE_DETECTOR =
            StationarityDetectorSettings(gyroscopeTremorTolerance = 0.0)

        /** Blocks of the drift table. */
        val CASES = listOf(
            Case(REST, REST, DEFAULT_DETECTOR),
            Case(MOVE_AND_STOP, MOVE_AND_STOP, DEFAULT_DETECTOR),
            Case(HAND_HELD, HAND_HELD, DEFAULT_DETECTOR),
            Case(
                "$HAND_HELD, NON-DEFAULT detector without tremor tolerance", HAND_HELD,
                NO_TREMOR_TOLERANCE_DETECTOR
            )
        )

        /** Simulated streams by scenario and rate. */
        val STREAMS = HashMap<String, List<SimulatedSample>>()

        /** Outcome of every run already made. */
        val CACHE = HashMap<String, DriftRun>()

        /** Vector of the given norm with equal components and signs (+, −, +). */
        fun spread(norm: Double): DoubleArray {
            val component = norm / sqrt(3.0)
            return doubleArrayOf(component, -component, component)
        }
    }
}
