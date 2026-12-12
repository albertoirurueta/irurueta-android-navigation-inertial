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

import com.irurueta.android.navigation.inertial.simulation.FloorPlan
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.RttErrorModel
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import com.irurueta.android.navigation.inertial.simulation.WalkSegment
import com.irurueta.android.navigation.inertial.simulation.WalkingParameters
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory

/**
 * Standard scenario of a person who walks about one minute inside an office while the phone
 * records its inertial sensors and receives Wi-Fi RTT ranges and position fixes. It is the common
 * input of the issues that fuse Wi-Fi location with inertial navigation (#55): cite it as
 * `WalkingWifiScenario.standard`.
 *
 * Everything is seeded and analytic: the truth is the closed-form [WalkingTrajectory], and the
 * four streams ([Data.samples], [Data.ranges], [Data.rangeFixes] and [Data.syntheticFixes]) are
 * derived from it. Only the samples depend on the sampling rate: the ranges and the fixes are the
 * same lists at 50, 200 and 500 Hz.
 *
 * ## Floor plan
 *
 * [FloorPlans.office]: 20 m x 15 m, map frame equal to ENU (x east, y north, floor at up = 0),
 * access points `ap-1` (1, 1, 2.5), `ap-2` (19, 1, 2.8), `ap-3` (19, 14, 2.5), `ap-4` (1, 14, 2.8)
 * and `ap-5` (10, 7.5, 3.0), in meters.
 *
 * ## Walk
 *
 * The walk starts at east 2 m, north 2 m ([START_EAST_METERS], [START_NORTH_METERS]) heading east
 * and follows the segments of [segments]. Every turn is an arc of 90° and radius 2 m
 * ([TURN_RADIUS_METERS], arc length π m):
 *
 * | # | Segment | Ends at (east, north) | Heading after |
 * |---|---------|-----------------------|---------------|
 * | 1 | straight 14 m | (16, 2) | east |
 * | 2 | left turn 90° | (18, 4) | north |
 * | 3 | straight 7 m | (18, 11) | north |
 * | 4 | left turn 90° | (16, 13) | west |
 * | 5 | straight 6 m | (10, 13) | west |
 * | 6 | stop 5 s ([STOP_SECONDS]) | (10, 13) | west |
 * | 7 | straight 6 m | (4, 13) | west |
 * | 8 | left turn 90° | (2, 11) | south |
 * | 9 | straight 3 m | (2, 8) | south |
 * | 10 | left turn 90° | (4, 6) | east |
 * | 11 | straight 10 m | (14, 6) | east |
 * | 12 | right turn 90° | (16, 4) | south |
 * | 13 | right turn 90° | (14, 2) | west |
 * | 14 | straight 9 m | (5, 2) | west |
 *
 * The path is `55 + 6π ≈ 73.850 m` long and stays between 2 and 18 m east and between 2 and 13 m
 * north (plus the along-track oscillation of 1 cm), at least 2 m from every wall. The stop is at
 * `27 + 2π ≈ 33.283 m` of path, on a straight, between about 24.77 and 29.77 s. The duration is
 * `(55 + 6π) / 1.4 + 2 · 1 + 5 ≈ 59.750 s`: two walking blocks, each with its two ramps, and the
 * stop.
 *
 * The gait and the way the device is carried are the defaults of [WalkingParameters]
 * ([walkingParameters]): cruise speed 1.4 m/s, step frequency 1.9 Hz (step length ≈ 0.737 m, about
 * 100 steps), ramps of 1 s, vertical amplitude 0.02 m, along-track amplitude 0.01 m, boresight yaw
 * 0, tilt 30° and carry height 1.2 m above the floor (the device is between 1.20 and 1.24 m).
 *
 * ## Streams
 *
 * - **Samples**: [SensorStreamSimulator.simulate] at the requested rate with the given
 *   [ImuErrorModel] ([ImuErrorModel.TYPICAL_PHONE] by default), the default magnetic field and
 *   no timestamp jitter; `floor(duration · rate) + 1` samples from
 *   [SensorStreamSimulator.START_TIMESTAMP_NS].
 * - **Ranges**: [RttRangeSimulator.simulate] with the default [RttErrorModel] ([rttErrors]):
 *   a request to the 5 access points every 1 s (60 requests, 300 ranges, the last one at 59 s),
 *   white noise of 0.75 m, a constant offset per access point drawn in `[0.5, 2] m`, always line
 *   of sight, no outliers, no dropouts, maximum range 40 m, latency 0.1 s without jitter and a
 *   reported standard deviation equal to the noise (0.75 m).
 * - **Range fixes**: [PositionFixSimulator.fromRanges] in 2D at the device height of 1.2 m, one
 *   fix per window of 3 s ([RANGE_FIX_PERIOD_SECONDS]) from the latest range of each access point
 *   in the window, so the 20 windows end at 2, 5, …, 59 s and a fix is delivered 0.5 s
 *   ([RANGE_FIX_LATENCY_SECONDS]) after its ranges (0.6 s after its timestamp). They carry the
 *   real error structure: the offsets bias them and their covariance does not include that bias.
 *   With the default seed there are 19 fixes: the window that ends at 50 s
 *   ([RANGE_FIX_MISSING_SECONDS]) gives none, because the Gauss-Newton solve of
 *   [PositionFixSimulator] returns no solution for its ranges (the five are 1.3 to 2.5 m too
 *   long), as a real multilateration sometimes does.
 * - **Synthetic fixes**: [PositionFixSimulator.synthetic] with the default
 *   [SyntheticFixSettings] ([syntheticFixSettings]): a fix every 3 s (20 fixes at 0, 3, …, 57 s)
 *   with a white error of `σ = 4 m` per horizontal axis and 2 m in height, and a latency of 0.5 s.
 *   These are the "sigma = 4 m every 3 s" fixes of #55, with a covariance that is the true one.
 *
 * The duration is not a whole number of seconds on purpose: the last range is delivered at 59.1 s
 * and the last fix at 59.6 s, so every measurement and delivery timestamp lies inside the time
 * span of the samples at the three rates.
 *
 * ## Seeds
 *
 * One `seed` (1 by default) seeds the three random streams, which are independent of each other:
 * the samples use it as it is, the ranges use it mixed with the identifier of each access point
 * (see [RttRangeSimulator]) and the synthetic fixes use `seed xor` [SYNTHETIC_FIX_SEED_MASK],
 * because their generator is a plain `java.util.Random` like that of the sensor noise and the same
 * seed would give both the same sequence. Range fixes draw nothing.
 */
internal object WalkingWifiScenario {

    /** East coordinate of the start of the walk, in meters. */
    const val START_EAST_METERS = 2.0

    /** North coordinate of the start of the walk, in meters. */
    const val START_NORTH_METERS = 2.0

    /** Radius of every turn of the walk, in meters. */
    const val TURN_RADIUS_METERS = 2.0

    /** Time the walker stays at rest at the stop, in seconds. */
    const val STOP_SECONDS = 5.0

    /** Number of turns of the walk: four to the left and two to the right. */
    const val TURN_COUNT = 6

    /** Length of the windows of the fixes computed from ranges, in seconds. */
    const val RANGE_FIX_PERIOD_SECONDS = 3.0

    /**
     * Time from the delivery of the last range of a window until the delivery of its fix, in
     * seconds.
     */
    const val RANGE_FIX_LATENCY_SECONDS = 0.5

    /**
     * Timestamps, in seconds of trajectory time, of the windows of ranges that give no fix with
     * the default seed (see the description of the object). Other seeds lose other windows, or
     * none.
     */
    val RANGE_FIX_MISSING_SECONDS = doubleArrayOf(50.0)

    /**
     * Mask combined (xor) with the seed of the scenario to seed the synthetic fixes, so that they
     * do not share the random sequence of the sensor noise.
     */
    const val SYNTHETIC_FIX_SEED_MASK = 0x57494649L

    /**
     * Builds the standard scenario at a sampling rate (see the description of the object for
     * every value).
     *
     * @param rateHz sampling rate of the inertial sensors, in Hz. Positive. It only changes
     * [Data.samples].
     * @param seed seed of the random streams.
     * @param imuErrors error model of the inertial sensors; [ImuErrorModel.NONE] gives ideal
     * sensors. It only changes [Data.samples].
     * @return trajectory, floor plan and the four streams.
     * @throws IllegalArgumentException if [rateHz] is not positive.
     */
    fun standard(
        rateHz: Int,
        seed: Long = 1,
        imuErrors: ImuErrorModel = ImuErrorModel.TYPICAL_PHONE
    ): Data {
        val trajectory = trajectory()
        val floorPlan = FloorPlans.office()
        val samples = SensorStreamSimulator.simulate(trajectory, rateHz, imuErrors, seed = seed)
        val ranges = RttRangeSimulator.simulate(trajectory, floorPlan, rttErrors(), seed)
        val rangeFixes = PositionFixSimulator.fromRanges(
            trajectory,
            ranges,
            floorPlan,
            RANGE_FIX_PERIOD_SECONDS,
            RANGE_FIX_LATENCY_SECONDS
        )
        val syntheticFixes = PositionFixSimulator.synthetic(
            trajectory, floorPlan, syntheticFixSettings(), seed xor SYNTHETIC_FIX_SEED_MASK
        )
        return Data(rateHz, seed, trajectory, floorPlan, samples, ranges, rangeFixes, syntheticFixes)
    }

    /**
     * Path of the walk: the 14 segments of the table in the description of the object.
     *
     * @return a new list of segments, in the order they are walked.
     */
    fun segments(): List<WalkSegment> {
        val left = WalkSegment.Turn(Math.PI / 2.0, TURN_RADIUS_METERS)
        val right = WalkSegment.Turn(-Math.PI / 2.0, TURN_RADIUS_METERS)
        return listOf(
            WalkSegment.Straight(14.0),
            left,
            WalkSegment.Straight(7.0),
            left,
            WalkSegment.Straight(6.0),
            WalkSegment.Stop(STOP_SECONDS),
            WalkSegment.Straight(6.0),
            left,
            WalkSegment.Straight(3.0),
            left,
            WalkSegment.Straight(10.0),
            right,
            right,
            WalkSegment.Straight(9.0)
        )
    }

    /**
     * Speed profile, gait and carrying parameters of the walk: the defaults of
     * [WalkingParameters] with the start at ([START_EAST_METERS], [START_NORTH_METERS]) on the
     * floor and heading east.
     *
     * @return new parameters.
     */
    fun walkingParameters(): WalkingParameters = WalkingParameters(
        startPositionEnu = doubleArrayOf(START_EAST_METERS, START_NORTH_METERS, 0.0)
    )

    /**
     * Ground truth of the scenario: the walk of [segments] with [walkingParameters].
     *
     * @return a new trajectory.
     */
    fun trajectory(): WalkingTrajectory = WalkingTrajectory(segments(), walkingParameters())

    /**
     * Error model of the ranges: the default [RttErrorModel] (see the description of the object).
     *
     * @return a new error model.
     */
    fun rttErrors(): RttErrorModel = RttErrorModel()

    /**
     * Settings of the synthetic fixes: the default [SyntheticFixSettings] (`σ = 4 m` per
     * horizontal axis every 3 s, white, delivered 0.5 s later).
     *
     * @return new settings.
     */
    fun syntheticFixSettings(): SyntheticFixSettings = SyntheticFixSettings()

    /**
     * One realisation of the scenario.
     *
     * @property rateHz sampling rate of [samples], in Hz.
     * @property seed seed the streams were generated with.
     * @property trajectory ground truth (ENU).
     * @property floorPlan office with its map frame and access points.
     * @property samples inertial and magnetic samples at [rateHz], with the truth of each one.
     * @property ranges Wi-Fi RTT ranges, ordered by time and then by access point.
     * @property rangeFixes position fixes solved from [ranges], ordered by time.
     * @property syntheticFixes position fixes made of the truth plus a white error, ordered by
     * time.
     */
    class Data(
        val rateHz: Int,
        val seed: Long,
        val trajectory: WalkingTrajectory,
        val floorPlan: FloorPlan,
        val samples: List<SimulatedSample>,
        val ranges: List<SimulatedRange>,
        val rangeFixes: List<SimulatedPositionFix>,
        val syntheticFixes: List<SimulatedPositionFix>
    )
}
