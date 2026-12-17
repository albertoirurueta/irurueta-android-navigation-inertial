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
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepDetector
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthModel
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.WalkSegment
import com.irurueta.android.navigation.inertial.simulation.WalkingParameters
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FIX_SOURCE_ID
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.INDEPENDENT_FIX_SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.NANOS_TO_SECONDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import java.util.concurrent.Callable
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * What the pedestrian dead reckoning scenarios of #62 share: a realisation of the walk of
 * [WalkingWifiScenario.standard] with a boresight angle (angle between the walking direction and
 * the device heading) that can be changed, a runner of [LocalPoseProcessor] with or without
 * pedestrian dead reckoning, position fixes of any period and the metrics of the issue.
 *
 * ## Runs
 *
 * A [Config] describes one processor: the [PedestrianSettings] (`null` is the pipeline without
 * pedestrian dead reckoning), the
 * attitude source, the period of the position fixes (0 for none), the floor constraint and the
 * boresight of the walk. [run] feeds the samples of a [Streams] to it and returns a [RunResult];
 * [campaign] does so for the seeds in parallel and pools them in a [Summary].
 *
 * Without fixes the position error is that of [LocalPoseProcessor.getNedDisplacement] against the
 * true displacement from the start. With fixes the map alignment of the start is the true one
 * (known alignment) and the error is that of [LocalPoseProcessor.getMapPosition]. The fixes are
 * the synthetic ones of the scenario (`σ = 4 m` per axis, latency 0.5 s) with the independent seeds
 * of [HeadingAidingFixture.INDEPENDENT_FIX_SEEDS].
 *
 * ## Metrics
 *
 * - **Drift** of a run: the horizontal distance at the end of the walk between the estimated and
 *   the true position, as a percentage of the distance walked ([RunResult.driftPercent]).
 * - **Horizontal RMS**: of the horizontal error at every sample, pooled over the seeds.
 * - **Fixes alone**: the horizontal RMS of the fixes against the truth at their own time
 *   ([FixSet.aloneRms]), the reference of the 30% target of #55.
 * - **Step count and length error**: of a [StepDetector] run on the accelerometer alone against
 *   the analytic gait ([stepMetrics]).
 * - **Boresight error**: the estimate minus the true angle between the walking direction and the
 *   heading the processor derives from its attitude, at some instants of the walk.
 *
 * Simulation only: none of it has been measured on a device.
 */
internal object PedestrianScenarioSupport {

    /** Sampling rates of the scenarios, in Hz. */
    val RATES = intArrayOf(50, 200, 500)

    /** Seeds of the scenarios. */
    val SEEDS: List<Long> = (1L..10L).toList()

    /**
     * `c0` that gives the true step length of the simulated gait (0.737 m) with the default `c1` and
     * no force variance. With the variance that the detector measures the steps are about 0.04 m
     * (5 %) too long, so a calibration finds about 0.60 m (see [calibrationTarget]).
     */
    const val TRUE_C0 = 0.64

    /** Instants of the walk at which the boresight error is recorded, in seconds. */
    val CHECKPOINTS_SECONDS = doubleArrayOf(10.0, 20.0, 30.0, 45.0, 59.0)

    private const val MINIMUM_HORIZONTAL_AXIS = 0.1

    private val streamsCache = ConcurrentHashMap<StreamsKey, Streams>()

    /**
     * Streams of one realisation of the walk of the scenario with a boresight angle.
     *
     * @param rate sampling rate, in Hz.
     * @param seed seed of the scenario, 1 to 40.
     * @param boresightDegrees boresight yaw of the way the device is carried, in degrees.
     * @param laps laps of the long walk, or 0 for the walk of the scenario (see [trajectory]).
     * @return the streams, cached.
     */
    fun streams(rate: Int, seed: Long, boresightDegrees: Double, laps: Int = 0): Streams =
        streamsCache.getOrPut(StreamsKey(rate, seed, boresightDegrees, laps)) {
            Streams(scenario(rate, seed, boresightDegrees, laps), Double.POSITIVE_INFINITY)
        }

    /** Releases the cached streams. */
    fun clearCache() {
        streamsCache.clear()
    }

    /**
     * Realisation of the walk of [WalkingWifiScenario.standard] with another boresight yaw: the
     * same segments, gait and carry, typical phone errors, no ranges.
     *
     * @param rate sampling rate, in Hz.
     * @param seed seed of the random streams.
     * @param boresightDegrees boresight yaw of the walk, in degrees.
     * @param laps laps of the long walk, or 0 for the walk of the scenario (see [trajectory]).
     * @return the scenario.
     */
    fun scenario(
        rate: Int,
        seed: Long,
        boresightDegrees: Double,
        laps: Int = 0
    ): WalkingWifiScenario.Data {
        val trajectory = trajectory(boresightDegrees, laps)
        val plan = FloorPlans.office()
        val samples = SensorStreamSimulator.simulate(
            trajectory, rate, ImuErrorModel.TYPICAL_PHONE, seed = seed
        )
        val fixes = PositionFixSimulator.synthetic(
            trajectory, plan, WalkingWifiScenario.syntheticFixSettings(),
            seed xor WalkingWifiScenario.SYNTHETIC_FIX_SEED_MASK
        )
        return WalkingWifiScenario.Data(
            rate, seed, trajectory, plan, samples, emptyList(), emptyList(), fixes
        )
    }

    /**
     * Truth of the walk with a boresight yaw.
     *
     * @param boresightDegrees boresight yaw, in degrees.
     * @param laps 0 for the walk of the scenario, or the number of laps of a long walk without
     * stops: a rectangle of 14 by 7 m with corners of 2 m of radius (54.6 m, about 39 s per lap).
     * @return a new trajectory.
     */
    fun trajectory(boresightDegrees: Double, laps: Int = 0): WalkingTrajectory {
        val defaults = WalkingWifiScenario.walkingParameters()
        return WalkingTrajectory(
            if (laps > 0) lapSegments(laps) else WalkingWifiScenario.segments(),
            WalkingParameters(
                startPositionEnu = doubleArrayOf(
                    WalkingWifiScenario.START_EAST_METERS,
                    WalkingWifiScenario.START_NORTH_METERS,
                    0.0
                ),
                boresightYawRad = Math.toRadians(boresightDegrees),
                tiltRad = defaults.tiltRad
            )
        )
    }

    /**
     * Position fixes of `σ = 4 m` with a period, with the independent seed of a scenario seed.
     *
     * @param boresightDegrees boresight of the walk, in degrees.
     * @param seed seed of the scenario.
     * @param periodSeconds time between fixes, in seconds.
     * @param laps laps of the long walk, or 0 for the walk of the scenario.
     * @return fixes in delivery order and their horizontal RMS against the truth.
     */
    fun fixSet(
        boresightDegrees: Double,
        seed: Long,
        periodSeconds: Double,
        laps: Int = 0
    ): FixSet {
        val trajectory = trajectory(boresightDegrees, laps)
        val plan = FloorPlans.office()
        val simulated = PositionFixSimulator.synthetic(
            trajectory, plan, SyntheticFixSettings(periodSeconds = periodSeconds),
            INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()]
        )
        var sum = 0.0
        val fixes = simulated.map {
            val time = (it.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS
            val truth = plan.frame.enuToMap(trajectory.truthAt(time).positionEnu)
            val dx = it.positionMap[0] - truth[0]
            val dy = it.positionMap[1] - truth[1]
            sum += dx * dx + dy * dy
            val measurement = PositionFixMeasurement()
            measurement.set(
                it.timestampNs, FIX_SOURCE_ID, it.positionMap[0], it.positionMap[1],
                it.positionMap[2], covarianceMatrix(*it.covariance)
            )
            HeadingAidingFixture.Fix(
                it.deliveryTimestampNs,
                (it.deliveryTimestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS,
                measurement
            )
        }
        return FixSet(fixes.sortedBy { it.deliveryNs }, sqrt(sum / simulated.size))
    }

    /**
     * Feeds a stream to a processor built from a configuration and measures it.
     *
     * @param streams streams of the realisation.
     * @param config what to run.
     * @param seed seed of the scenario (selects the seed of the fixes).
     * @return the measurements of the run.
     */
    fun run(streams: Streams, config: Config, seed: Long): RunResult {
        val withFixes = config.fixPeriodSeconds > 0.0
        val trajectory = trajectory(config.boresightDegrees, config.laps)
        val fixes = if (withFixes) {
            fixSet(config.boresightDegrees, seed, config.fixPeriodSeconds, config.laps).fixes
        } else {
            emptyList()
        }
        val attitudes = streams.attitudes(config.source)
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = PoseFilterSettings(floorConstraintEnabled = config.floor),
            externalSettings = if (withFixes) ExternalMeasurementSettings() else null,
            headingAidingSettings = if (withFixes) HeadingAidingSettings(alignmentKnown = true) else null,
            pedestrianSettings = config.pedestrian
        )
        if (withFixes) {
            processor.mapFrame = MapFrame()
            processor.mapAlignment.set(
                streams.trueMapX[0], streams.trueMapY[0], streams.startHeight,
                TRUE_NED_ALIGNMENT_YAW_RAD
            )
        }

        val result = RunResult()
        val injected = Quaternion()
        val displacement = DoubleArray(3)
        val position = DoubleArray(3)
        var next = 0
        var checkpoint = 0
        var lastTime = 0.0
        for (i in attitudes.indices) {
            val attitude = attitudes[i] ?: continue
            val time = streams.times[i]
            while (next < fixes.size && fixes[next].deliveryNs <= streams.timestamps[i]) {
                processor.enqueue(fixes[next].measurement)
                next++
            }
            HeadingOffsets.rotateAboutDown(attitude, 0.0, injected)
            processor.process(
                injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i]
            )
            val error = if (withFixes) {
                if (processor.headingAidingState == HeadingAidingState.UNALIGNED) {
                    continue
                }
                processor.getMapPosition(position)
                hypot(position[0] - streams.trueMapX[i], position[1] - streams.trueMapY[i])
            } else {
                processor.getNedDisplacement(displacement)
                hypot(
                    displacement[0] - (streams.trueMapY[i] - streams.trueMapY[0]),
                    displacement[1] - (streams.trueMapX[i] - streams.trueMapX[0])
                )
            }
            result.sumSquares += error * error
            result.count++
            result.finalError = error
            result.maxError = max(result.maxError, error)
            lastTime = time
            if (checkpoint < CHECKPOINTS_SECONDS.size && time >= CHECKPOINTS_SECONDS[checkpoint]) {
                val trueBoresight = wrap(
                    trajectory.walkingHeadingNedRadAt(time) - headingOf(injected)
                )
                result.boresightErrorDegrees[checkpoint] =
                    Math.toDegrees(wrap(processor.boresightAngle - trueBoresight))
                result.boresightStdDegrees[checkpoint] =
                    Math.toDegrees(processor.boresightStandardDeviation)
                checkpoint++
            }
        }
        result.distanceWalked = trajectory.distanceWalkedAt(lastTime)
        result.steps = processor.stepCount
        result.updates = processor.pedestrianUpdateCount
        result.rejected = processor.rejectedPedestrianUpdateCount
        result.c0 = processor.stepLengthOffset
        result.c0Variance = processor.stepLengthOffsetVariance
        result.boresight = processor.boresightAngle
        result.faults = processor.filterFaultCount
        return result
    }

    /**
     * Runs a configuration over seeds and rate in parallel and pools the runs. The attitudes of
     * every stream are computed before the parallel part (they are not thread safe).
     *
     * @param rate sampling rate, in Hz.
     * @param seeds seeds of the scenario.
     * @param config what to run.
     * @return the pooled results.
     */
    fun campaign(rate: Int, seeds: List<Long>, config: Config): Summary {
        val all = seeds.map { streams(rate, it, config.boresightDegrees, config.laps) }
        for (streams in all) {
            streams.attitudes(config.source)
        }
        val pool = Executors.newFixedThreadPool(
            max(1, minOf(seeds.size, Runtime.getRuntime().availableProcessors()))
        )
        try {
            val futures = seeds.indices.map { index ->
                pool.submit(Callable { run(all[index], config, seeds[index]) })
            }
            return Summary(futures.map { it.get() })
        } finally {
            pool.shutdown()
        }
    }

    /**
     * Runs a [StepDetector] on the accelerometer of a stream and compares it with the analytic
     * gait.
     *
     * @param streams streams of the walk.
     * @param boresightDegrees boresight of the walk, in degrees.
     * @param c0 offset `c0` of the step length model.
     * @return the step metrics.
     */
    fun stepMetrics(streams: Streams, boresightDegrees: Double, c0: Double): StepMetrics {
        val trajectory = trajectory(boresightDegrees)
        val trueTimes = trajectory.stepTimesSeconds()
        val trueLength = trajectory.trueStepLengthMeters
        val detector = StepDetector()
        val model = StepLengthModel().also { it.settings = StepLengthSettings(c0 = c0) }
        var detected = 0
        var lengthSum = 0.0
        var lengthSquares = 0.0
        var lengthCount = 0
        var delaySum = 0.0
        var delayAbsSum = 0.0
        for (i in streams.timestamps.indices) {
            if (!detector.process(streams.accelerometer[i], streams.timestamps[i])) {
                continue
            }
            detected++
            val time = (detector.stepTimeNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS
            var best = Double.MAX_VALUE
            for (t in trueTimes) {
                val d = time - t
                if (abs(d) < abs(best)) {
                    best = d
                }
            }
            delaySum += best
            delayAbsSum += abs(best)
            if (detector.durationSeconds.isFinite() && detector.durationSeconds > 0.0) {
                val length = model.stepLength(detector.durationSeconds, detector.forceVariance)
                val error = length - trueLength
                lengthSum += error
                lengthSquares += error * error
                lengthCount++
            }
        }
        return StepMetrics(
            trueTimes.size,
            detected,
            if (detected > 0) delaySum / detected else Double.NaN,
            if (detected > 0) delayAbsSum / detected else Double.NaN,
            if (lengthCount > 0) lengthSum / lengthCount else Double.NaN,
            if (lengthCount > 0) sqrt(lengthSquares / lengthCount) else Double.NaN,
            lengthSum,
            trueLength * trueTimes.size
        )
    }

    /**
     * `c0` with which the mean length of the detected steps is the true one: what a perfect
     * calibration finds.
     *
     * @param rate sampling rate, in Hz.
     * @param seed seed of the scenario.
     * @return the value, in meters.
     */
    fun calibrationTarget(rate: Int, seed: Long): Double =
        TRUE_C0 - stepMetrics(streams(rate, seed, 0.0), 0.0, TRUE_C0).meanLengthError

    /**
     * Feeds a trajectory of handheld motion without walking to a processor with and without
     * pedestrian dead reckoning.
     *
     * @param trajectory truth of the motion.
     * @param rate sampling rate, in Hz.
     * @param seed seed of the sensor errors.
     * @param pedestrian settings of the processor with pedestrian dead reckoning.
     * @return the steps, updates and the displacements of both processors.
     */
    fun handheld(
        trajectory: Trajectory,
        rate: Int,
        seed: Long,
        pedestrian: PedestrianSettings
    ): HandheldResult {
        val samples = SensorStreamSimulator.simulate(
            trajectory, rate, ImuErrorModel.TYPICAL_PHONE, seed = seed
        )
        val off = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val on = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(), pedestrianSettings = pedestrian
        )
        val offDisplacement = DoubleArray(3)
        val onDisplacement = DoubleArray(3)
        var maxDifference = 0.0
        for (sample in samples) {
            val attitude = ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude)
            val synced = sample.toSyncedAccelerometerGyroscope()
            val accelerometer = checkNotNull(synced.accelerometerMeasurement)
            val gyroscope = checkNotNull(synced.gyroscopeMeasurement)
            off.process(attitude, accelerometer, gyroscope, sample.timestampNs)
            on.process(attitude, accelerometer, gyroscope, sample.timestampNs)
            off.getNedDisplacement(offDisplacement)
            on.getNedDisplacement(onDisplacement)
            maxDifference = max(
                maxDifference,
                hypot(offDisplacement[0] - onDisplacement[0], offDisplacement[1] - onDisplacement[1])
            )
        }
        return HandheldResult(on.stepCount, on.pedestrianUpdateCount, maxDifference)
    }

    /**
     * Wraps an angle to `(-π, π]`.
     *
     * @param angle angle, in radians.
     * @return wrapped angle.
     */
    fun wrap(angle: Double): Double = atan2(sin(angle), cos(angle))

    private fun lapSegments(laps: Int): List<WalkSegment> {
        val turn = WalkSegment.Turn(Math.PI / 2.0, WalkingWifiScenario.TURN_RADIUS_METERS)
        val lap = listOf(
            WalkSegment.Straight(14.0), turn, WalkSegment.Straight(7.0), turn,
            WalkSegment.Straight(14.0), turn, WalkSegment.Straight(7.0), turn
        )
        return List(laps) { lap }.flatten()
    }

    /** Heading of the body x axis in the navigation frame, as the processor derives it. */
    private fun headingOf(q: Quaternion): Double {
        val north = q.a * q.a + q.b * q.b - q.c * q.c - q.d * q.d
        val east = 2.0 * (q.b * q.c + q.a * q.d)
        return if (hypot(north, east) < MINIMUM_HORIZONTAL_AXIS) 0.0 else atan2(east, north)
    }

    /**
     * Description of one processor to run.
     *
     * @property label name of the case in the printed tables.
     * @property pedestrian settings of the pedestrian dead reckoning, `null` for none.
     * @property source attitude source injected in the processor.
     * @property fixPeriodSeconds period of the position fixes, 0 for none.
     * @property floor whether the floor constraint is enabled.
     * @property boresightDegrees boresight of the walk, in degrees.
     * @property laps laps of the long walk, or 0 for the walk of the scenario.
     */
    class Config(
        val label: String,
        val pedestrian: PedestrianSettings?,
        val source: Source = Source.TRUE,
        val fixPeriodSeconds: Double = 0.0,
        val floor: Boolean = false,
        val boresightDegrees: Double = 0.0,
        val laps: Int = 0
    )

    /**
     * Fixes of one run.
     *
     * @property fixes fixes in delivery order.
     * @property aloneRms horizontal RMS of the fixes against the truth, in meters.
     */
    class FixSet(val fixes: List<HeadingAidingFixture.Fix>, val aloneRms: Double)

    /** Measurements of one run of [run]. */
    class RunResult {
        var sumSquares = 0.0
        var count = 0
        var finalError = Double.NaN
        var maxError = 0.0
        var distanceWalked = Double.NaN
        var steps = 0
        var updates = 0
        var rejected = 0
        var c0 = Double.NaN
        var c0Variance = Double.NaN
        var boresight = Double.NaN
        var faults = 0

        /** Boresight estimate minus truth at [CHECKPOINTS_SECONDS], in degrees. */
        val boresightErrorDegrees = DoubleArray(CHECKPOINTS_SECONDS.size) { Double.NaN }

        /** Standard deviation of the boresight at [CHECKPOINTS_SECONDS], in degrees. */
        val boresightStdDegrees = DoubleArray(CHECKPOINTS_SECONDS.size) { Double.NaN }

        /** Final error as a percentage of the distance walked. */
        val driftPercent: Double
            get() = 100.0 * finalError / distanceWalked
    }

    /**
     * Runs pooled.
     *
     * @property runs one result per seed.
     */
    class Summary(val runs: List<RunResult>) {
        /** Horizontal RMS pooled over the samples of every run, in meters. */
        val rms: Double
            get() = sqrt(runs.sumOf { it.sumSquares } / runs.sumOf { it.count })

        /** Mean final error, in meters. */
        val meanFinalError: Double
            get() = runs.map { it.finalError }.average()

        /** Mean drift at the end of the walk, in percent of the distance walked. */
        val meanDriftPercent: Double
            get() = runs.map { it.driftPercent }.average()

        /** Worst drift at the end of the walk, in percent of the distance walked. */
        val worstDriftPercent: Double
            get() = runs.maxOf { it.driftPercent }

        /** Mean number of steps counted as walking. */
        val meanSteps: Double
            get() = runs.map { it.steps.toDouble() }.average()

        /** Mean number of pedestrian updates. */
        val meanUpdates: Double
            get() = runs.map { it.updates.toDouble() }.average()

        /** Mean number of rejected pedestrian updates. */
        val meanRejected: Double
            get() = runs.map { it.rejected.toDouble() }.average()

        /** Mean final `c0`, in meters. */
        val meanC0: Double
            get() = runs.map { it.c0 }.average()

        /** Total of filter faults. */
        val faults: Int
            get() = runs.sumOf { it.faults }

        /** Root mean square over the runs of the boresight error at a checkpoint, in degrees. */
        fun boresightRmsDegrees(checkpoint: Int): Double =
            sqrt(runs.map { it.boresightErrorDegrees[checkpoint] }.let { e -> e.sumOf { it * it } / e.size })

        /** Mean standard deviation of the boresight at a checkpoint, in degrees. */
        fun boresightStdDegrees(checkpoint: Int): Double =
            runs.map { it.boresightStdDegrees[checkpoint] }.average()
    }

    /**
     * Step detector against the analytic gait.
     *
     * @property trueSteps number of steps of the walk.
     * @property detected steps the detector reported.
     * @property meanDelaySeconds mean of the detection time minus the true step time.
     * @property meanAbsDelaySeconds mean of the absolute time difference to the nearest step.
     * @property meanLengthError mean step length error, in meters.
     * @property rmsLengthError RMS of the step length error, in meters.
     * @property lengthErrorSum sum of the step length errors, in meters.
     * @property trueDistance distance walked by the true steps, in meters.
     */
    class StepMetrics(
        val trueSteps: Int,
        val detected: Int,
        val meanDelaySeconds: Double,
        val meanAbsDelaySeconds: Double,
        val meanLengthError: Double,
        val rmsLengthError: Double,
        val lengthErrorSum: Double,
        val trueDistance: Double
    ) {
        /** Detected minus true steps. */
        val countError: Int
            get() = detected - trueSteps
    }

    /**
     * Handheld motion run.
     *
     * @property steps steps counted as walking.
     * @property updates pedestrian updates applied.
     * @property maxDisplacementDifference largest horizontal distance, over the run, between the
     * displacements of the processors with and without pedestrian dead reckoning, in meters.
     */
    class HandheldResult(
        val steps: Int,
        val updates: Int,
        val maxDisplacementDifference: Double
    )

    private data class StreamsKey(
        val rate: Int,
        val seed: Long,
        val boresightDegrees: Double,
        val laps: Int
    )
}
