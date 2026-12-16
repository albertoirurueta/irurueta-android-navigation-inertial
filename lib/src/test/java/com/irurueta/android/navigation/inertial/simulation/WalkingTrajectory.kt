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

import com.irurueta.geometry.Quaternion
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.min
import kotlin.math.sin

/**
 * One piece of the path description of a [WalkingTrajectory].
 *
 * A walk is a list of segments followed in order: [Straight], [Climb] and [Turn] segments make the
 * horizontal path (a planar curve made of lines and circular arcs, tangent to each other), and a
 * [Stop] makes the walker halt for some time at the point of the path where it appears.
 */
sealed interface WalkSegment {

    /**
     * Straight line followed along the current walking direction.
     *
     * @property lengthMeters length of the line, in meters. Must be positive.
     * @throws IllegalArgumentException if [lengthMeters] is not finite and positive.
     */
    class Straight(val lengthMeters: Double) : WalkSegment {
        init {
            require(lengthMeters.isFinite() && lengthMeters > 0.0) {
                "lengthMeters must be finite and positive"
            }
        }
    }

    /**
     * Straight line, like [Straight], along which the device also climbs (or descends)
     * [riseMeters]: a flight of stairs or a ramp. The height gained at the distance `d` along the
     * line (of length `D = lengthMeters`) is `R h(d / D)`, with `R = riseMeters` and the quintic
     * smootherstep `h(u) = 10u³ − 15u⁴ + 6u⁵`, so that the vertical speed is zero where the climb
     * starts and ends, and the vertical acceleration has no jump. The mean slope is `R / D` and
     * the steepest one is `1.875 R / D`, in the middle of the line. The walker keeps the speed
     * profile of its block, so the mean vertical speed at cruise is `V R / D`. The attitude does
     * not change with the slope.
     *
     * @property lengthMeters horizontal length of the line, in meters. Must be positive.
     * @property riseMeters height gained, in meters; negative descends. Must not be zero.
     * @throws IllegalArgumentException if [lengthMeters] is not finite and positive, or
     * [riseMeters] is zero or not finite.
     */
    class Climb(val lengthMeters: Double, val riseMeters: Double) : WalkSegment {
        init {
            require(lengthMeters.isFinite() && lengthMeters > 0.0) {
                "lengthMeters must be finite and positive"
            }
            require(riseMeters.isFinite() && riseMeters != 0.0) {
                "riseMeters must be finite and different from zero"
            }
        }
    }

    /**
     * Circular arc, tangent to the current walking direction, that changes the walking direction
     * by [angleRad]. Its length is `|angleRad| · radiusMeters` and its signed curvature is
     * `κ = sign(angleRad) / radiusMeters`.
     *
     * @property angleRad change of the walking direction, in radians. Positive is a turn to the
     * left (counter-clockwise seen from above). Must not be zero.
     * @property radiusMeters radius of the arc, in meters. Must be positive.
     * @throws IllegalArgumentException if [angleRad] is zero or not finite, or [radiusMeters] is
     * not finite and positive.
     */
    class Turn(val angleRad: Double, val radiusMeters: Double) : WalkSegment {
        init {
            require(angleRad.isFinite() && angleRad != 0.0) {
                "angleRad must be finite and different from zero"
            }
            require(radiusMeters.isFinite() && radiusMeters > 0.0) {
                "radiusMeters must be finite and positive"
            }
        }
    }

    /**
     * Halt at the current point of the path. The walker decelerates to rest before it (see
     * [WalkingParameters.accelerationSeconds]), stays at rest for [seconds] and accelerates again
     * after it. Consecutive stops add their times.
     *
     * @property seconds time at rest, in seconds. Must be positive.
     * @throws IllegalArgumentException if [seconds] is not finite and positive.
     */
    class Stop(val seconds: Double) : WalkSegment {
        init {
            require(seconds.isFinite() && seconds > 0.0) { "seconds must be finite and positive" }
        }
    }
}

/**
 * Parameters of a [WalkingTrajectory]: the speed profile, the gait and how the device is carried.
 * See [WalkingTrajectory] for the equations in which each one takes part.
 *
 * @property speedMetersPerSecond cruise speed of the walker along the path, in m/s. Must be
 * positive.
 * @property stepFrequencyHz steps per second at the cruise speed, in `[1.5, 2.2]` Hz (the range
 * of a normal human walk). Together with the speed it fixes the step length
 * `L = speed / stepFrequency`; the gait is a function of the distance walked, so a slower walker
 * (during a ramp) takes steps of the same length at a lower frequency.
 * @property accelerationSeconds time, in seconds, to reach the cruise speed from rest and to stop
 * from it. Must be positive. A longer time gives a smaller horizontal acceleration at the start,
 * at every stop and at the end.
 * @property verticalAmplitudeMeters amplitude `A_v` of the vertical bounce, in meters: half of
 * its peak-to-peak value, so the device is between the carry height and `2 A_v` above it. Must
 * not be negative; zero removes the bounce. The peak vertical acceleration at cruise is
 * `A_v (2π stepFrequency)²`.
 * @property forwardAmplitudeMeters amplitude `A_f` of the oscillation along the track, in meters
 * (the walker advances faster and slower than the mean within each step). Must not be negative,
 * and `A_f · 2π / L < 1` so that the walker never moves backwards.
 * @property boresightYawRad angle, in radians and counter-clockwise seen from above, from the
 * walking direction to the horizontal projection of the device y axis. Zero means the top of the
 * device points to where the user walks.
 * @property tiltRad pitch of the device about its x axis, in radians, in `(-π/2, π/2)`. Positive
 * raises the top edge of the device, as when the screen is tilted towards the user.
 * @property carryHeightMeters height at which the device is carried above the start position, in
 * meters.
 * @property startHeadingRad walking direction at the start, in radians, counter-clockwise from
 * east in the ENU frame (zero is east, `π/2` is north).
 * @property startPositionEnu position `[east, north, up]`, in meters, of the point of the floor
 * where the walk starts. The array is copied.
 * @throws IllegalArgumentException if any value is not finite or is out of the stated range, or
 * [startPositionEnu] does not have 3 elements.
 */
class WalkingParameters(
    val speedMetersPerSecond: Double = 1.4,
    val stepFrequencyHz: Double = 1.9,
    val accelerationSeconds: Double = 1.0,
    val verticalAmplitudeMeters: Double = 0.02,
    val forwardAmplitudeMeters: Double = 0.01,
    val boresightYawRad: Double = 0.0,
    val tiltRad: Double = Math.toRadians(30.0),
    val carryHeightMeters: Double = 1.2,
    val startHeadingRad: Double = 0.0,
    startPositionEnu: DoubleArray = DoubleArray(3)
) {
    /**
     * Copy of the start position `[east, north, up]`, in meters, so that changes of the array given
     * to the constructor do not change the trajectory.
     */
    val startPositionEnu: DoubleArray = startPositionEnu.copyOf()

    /**
     * Step length `L = speed / stepFrequency`, in meters: the distance walked in one cycle of the
     * gait.
     */
    val stepLengthMeters: Double = speedMetersPerSecond / stepFrequencyHz

    init {
        require(speedMetersPerSecond.isFinite() && speedMetersPerSecond > 0.0) {
            "speedMetersPerSecond must be finite and positive"
        }
        require(stepFrequencyHz in MIN_STEP_FREQUENCY_HZ..MAX_STEP_FREQUENCY_HZ) {
            "stepFrequencyHz must be in [$MIN_STEP_FREQUENCY_HZ, $MAX_STEP_FREQUENCY_HZ]"
        }
        require(accelerationSeconds.isFinite() && accelerationSeconds > 0.0) {
            "accelerationSeconds must be finite and positive"
        }
        require(verticalAmplitudeMeters.isFinite() && verticalAmplitudeMeters >= 0.0) {
            "verticalAmplitudeMeters must be finite and not negative"
        }
        require(forwardAmplitudeMeters.isFinite() && forwardAmplitudeMeters >= 0.0) {
            "forwardAmplitudeMeters must be finite and not negative"
        }
        require(forwardAmplitudeMeters * 2.0 * PI / stepLengthMeters < 1.0) {
            "forwardAmplitudeMeters * 2π / stepLength must be below 1 (monotonic along-track)"
        }
        require(boresightYawRad.isFinite()) { "boresightYawRad must be finite" }
        require(tiltRad.isFinite() && abs(tiltRad) < PI / 2.0) {
            "tiltRad must be in (-π/2, π/2)"
        }
        require(carryHeightMeters.isFinite()) { "carryHeightMeters must be finite" }
        require(startHeadingRad.isFinite()) { "startHeadingRad must be finite" }
        require(this.startPositionEnu.size == 3 && this.startPositionEnu.all { it.isFinite() }) {
            "startPositionEnu must have 3 finite elements"
        }
    }

    companion object {
        /** Lowest accepted step frequency, in Hz. */
        const val MIN_STEP_FREQUENCY_HZ = 1.5

        /** Highest accepted step frequency, in Hz. */
        const val MAX_STEP_FREQUENCY_HZ = 2.2
    }
}

/**
 * Analytic trajectory of a device carried by a person who walks along a path of straight lines and
 * circular arcs, with stops.
 *
 * Every quantity is a closed-form function of time: the gait is a function of the distance
 * walked and not of time, so it slows down in the ramps, freezes at a stop and needs no numerical
 * integration.
 *
 * **Nominal arc length `s(t)`.** The segments are grouped in walking blocks (consecutive
 * [WalkSegment.Straight], [WalkSegment.Climb] and [WalkSegment.Turn] segments) separated by [WalkSegment.Stop]s. In a
 * block of length `D` the nominal speed goes from rest to the cruise speed `V` in
 * `T_a = accelerationSeconds`, stays at `V` through all the segments of the block, and goes back
 * to rest in `T_a`. The ramp is the quintic "smootherstep" `h(u) = 10u³ − 15u⁴ + 6u⁵`, with
 * `u = (t − t₀) / T_a`:
 *
 * ```
 * ṡ = V h(u)                  s̈ = (V / T_a) (30u² − 60u³ + 30u⁴)
 * s = s₀ + V T_a (2.5u⁴ − 3u⁵ + u⁶)
 * ```
 *
 * so `s` is C3 (speed, acceleration and jerk are continuous) and each ramp covers `V T_a / 2`.
 * A block shorter than `V T_a` has no cruise and reaches only the peak speed `D / T_a`. The
 * duration of the trajectory follows from the segments: `2 T_a + (D − V T_a) / V` per block plus
 * the time of every stop.
 *
 * **Gait.** With the step length `L = V / stepFrequency` and `k = 2π / L`, the gait phase is
 * `φ = k s` (one cycle per step), which gives the configured step frequency at cruise. The device
 * oscillates along the track and vertically:
 *
 * ```
 * σ  = s + A_f sin φ                 (along-track coordinate)
 * up = up₀ + carryHeight + A_v (1 − cos φ)
 * ```
 *
 * The horizontal position is the path evaluated at `σ`: on a line of heading `ψ₀` it is
 * `p₀ + d (cos ψ₀, sin ψ₀)` and on an arc of signed curvature `κ` it is
 * `p₀ + ((sin ψ − sin ψ₀) / κ, −(cos ψ − cos ψ₀) / κ)`, with `ψ = ψ₀ + κ d` the walking heading
 * and `d` the distance from the start of the segment. Beyond the end of the path (`σ` can exceed
 * its length by up to `A_f`) the last tangent is prolonged.
 *
 * **Velocity and acceleration** follow from the chain rule, with the tangent
 * `t = (cos ψ, sin ψ)` and the left normal `n = (−sin ψ, cos ψ)`:
 *
 * ```
 * σ̇ = ṡ (1 + A_f k cos φ)            σ̈ = s̈ (1 + A_f k cos φ) − A_f k² ṡ² sin φ
 * v_h = σ̇ t                          a_h = σ̈ t + σ̇² κ n          (centripetal term on arcs)
 * v_up = A_v k ṡ sin φ               a_up = A_v k (s̈ sin φ + k ṡ² cos φ)
 * ```
 *
 * **Climbs.** A [WalkSegment.Climb] adds a height `r(σ)` to `up`: on a climb of length `D` and rise
 * `R` starting at `σ₀`, `r = R h(u)` with `u = (σ − σ₀) / D` clamped to `[0, 1]` and
 * `h(u) = 10u³ − 15u⁴ + 6u⁵`; before the climb it is the rise of the earlier ones, and after it
 * the total. With `r' = R h'(u) / D` and `r'' = R h''(u) / D²` (zero outside the climb):
 *
 * ```
 * up    = up₀ + carryHeight + A_v (1 − cos φ) + r(σ)
 * v_up  = A_v k ṡ sin φ + r' σ̇
 * a_up  = A_v k (s̈ sin φ + k ṡ² cos φ) + r'' σ̇² + r' σ̈
 * ```
 *
 * Trajectories without climbs have `r = 0` and are not changed. The rise is tied to the position
 * along the path, so the walker slows down in the ramps of the speed profile also on the stairs.
 *
 * `A_f k < 1` (checked by [WalkingParameters]) keeps `σ̇ ≥ 0`. At cruise the vertical acceleration
 * is `A_v (2π f)² cos(2π f t)`, with `f` the step frequency.
 *
 * **Attitude.** `q = Rz(θ) ⊗ Rx(tilt)` (Hamilton, device-to-ENU), with
 * `θ = ψ + boresightYaw − π/2`: `Rz(θ)` takes the device y axis `(0, 1, 0)` to
 * `(−sin θ, cos θ, 0)`, which is the walking direction rotated by the boresight yaw, and
 * `Rx(tilt)` raises the top edge of the device before that. The attitude only changes with the
 * walking heading, so the angular rate is `ψ̇ = σ̇ κ` about the ENU up axis, which in the device
 * frame is `Rᵀ (0, 0, σ̇ κ) = σ̇ κ (0, sin tilt, cos tilt)`.
 *
 * **Limits of the model.**
 * - The curvature is piecewise constant, so the centripetal acceleration and the yaw rate are
 *   discontinuous where an arc starts and ends (a step of `σ̇² κ` and `σ̇ κ`).
 * - The gait freezes at a stop with the phase it has there: the height at rest is anywhere
 *   between the carry height and `2 A_v` above it, and the horizontal position is up to `A_f`
 *   ahead of or behind the nominal point of the path. Both are exactly the nominal ones when the
 *   distance walked is a whole number of steps.
 * - A climb does not change the attitude (no pitch with the slope) nor the gait (the bounce and
 *   the step frequency are those of level walking).
 * - There is no lateral sway (the device stays on the path) and no attitude oscillation (roll,
 *   pitch and yaw do not swing with the steps); the two feet are not distinguished.
 *
 * @param segments path description, followed in order. Must not be empty.
 * @property parameters speed profile, gait and carrying parameters.
 * @throws IllegalArgumentException if [segments] is empty.
 */
class WalkingTrajectory(
    segments: List<WalkSegment>,
    val parameters: WalkingParameters = WalkingParameters()
) : Trajectory {

    /**
     * Length of the horizontal path, in meters: the sum of the lengths of the straight lines and
     * the arcs. It is the nominal distance walked at the end, [distanceWalkedAt] the duration.
     */
    val pathLengthMeters: Double

    /**
     * Number of whole steps taken along the path: `floor(pathLength / L)`.
     */
    val stepCount: Int

    /**
     * Duration of the walk, in seconds: the time of every walking block (two ramps of
     * `accelerationSeconds` around the cruise, see the class description) plus the time of every
     * [WalkSegment.Stop]. The trajectory is defined on `[0, durationSeconds]`.
     */
    override val durationSeconds: Double

    /** Wave number of the gait `k = 2π / L`, in rad/m. */
    private val k = 2.0 * PI / parameters.stepLengthMeters

    /** Geometry of the path: lines and arcs in order of along-track coordinate. */
    private val pieces = ArrayList<PathPiece>()

    /** Speed profile: walking blocks and rests in order of time. */
    private val intervals = ArrayList<Interval>()

    /** Height gained along the whole path, in meters. */
    private val totalRise: Double

    /** East coordinate of the end of the path, in meters. */
    private val endEast: Double

    /** North coordinate of the end of the path, in meters. */
    private val endNorth: Double

    /** Walking heading at the end of the path, in radians. */
    private val endHeading: Double

    init {
        require(segments.isNotEmpty()) { "segments must not be empty" }

        var east = parameters.startPositionEnu[0]
        var north = parameters.startPositionEnu[1]
        var heading = parameters.startHeadingRad
        var length = 0.0
        var rise = 0.0
        var time = 0.0
        var blockStart = 0.0
        for (segment in segments) {
            when (segment) {
                is WalkSegment.Straight -> {
                    pieces.add(PathPiece(length, east, north, heading, 0.0, startRise = rise))
                    east += segment.lengthMeters * cos(heading)
                    north += segment.lengthMeters * sin(heading)
                    length += segment.lengthMeters
                }

                is WalkSegment.Climb -> {
                    pieces.add(
                        PathPiece(
                            length, east, north, heading, 0.0, segment.lengthMeters, rise,
                            segment.riseMeters
                        )
                    )
                    east += segment.lengthMeters * cos(heading)
                    north += segment.lengthMeters * sin(heading)
                    length += segment.lengthMeters
                    rise += segment.riseMeters
                }

                is WalkSegment.Turn -> {
                    val curvature = (if (segment.angleRad > 0.0) 1.0 else -1.0) /
                        segment.radiusMeters
                    pieces.add(PathPiece(length, east, north, heading, curvature, startRise = rise))
                    val newHeading = heading + segment.angleRad
                    east += (sin(newHeading) - sin(heading)) / curvature
                    north -= (cos(newHeading) - cos(heading)) / curvature
                    heading = newHeading
                    length += abs(segment.angleRad) * segment.radiusMeters
                }

                is WalkSegment.Stop -> {
                    time = addBlock(time, blockStart, length)
                    blockStart = length
                    intervals.add(Interval(time, segment.seconds, length, 0.0, 0.0))
                    time += segment.seconds
                }
            }
        }
        time = addBlock(time, blockStart, length)

        totalRise = rise
        endEast = east
        endNorth = north
        endHeading = heading
        pathLengthMeters = length
        stepCount = floor(length / parameters.stepLengthMeters + STEP_COUNT_EPSILON).toInt()
        durationSeconds = time
    }

    /**
     * Gets the true attitude (device-to-ENU), the position and the velocity of the device at time
     * [t], evaluated from the closed-form equations of the class description. The position is the
     * horizontal point of the path at `σ(t)` plus the vertical bounce above the carry height; the
     * velocity is `σ̇ t` horizontally and `v_up` vertically.
     *
     * @param t time in seconds; it is clamped to `[0, durationSeconds]`.
     * @return ground truth at [t].
     */
    override fun truthAt(t: Double): TruthState {
        val state = stateAt(t)
        val cosPsi = cos(state.heading)
        val sinPsi = sin(state.heading)
        val position = doubleArrayOf(
            state.east,
            state.north,
            parameters.startPositionEnu[2] + parameters.carryHeightMeters +
                parameters.verticalAmplitudeMeters * (1.0 - cos(state.phase)) + state.rise
        )
        val velocity = doubleArrayOf(
            state.sigmaRate * cosPsi,
            state.sigmaRate * sinPsi,
            parameters.verticalAmplitudeMeters * k * state.speed * sin(state.phase) +
                state.riseRate * state.sigmaRate
        )
        return TruthState(attitude(state.heading), position, velocity)
    }

    /**
     * Gets the true angular rate of the device at time [t]: the yaw rate `ψ̇ = σ̇ κ` about the ENU
     * up axis, expressed in the device frame as `σ̇ κ (0, sin tilt, cos tilt)`. It is zero on lines
     * and at rest.
     *
     * @param t time in seconds; it is clamped to `[0, durationSeconds]`.
     * @return angular rate `[x, y, z]` in rad/s, in the device frame.
     */
    override fun angularRateDevice(t: Double): DoubleArray {
        val state = stateAt(t)
        val yawRate = state.sigmaRate * state.curvature
        return doubleArrayOf(
            0.0, yawRate * sin(parameters.tiltRad), yawRate * cos(parameters.tiltRad)
        )
    }

    /**
     * Gets the true kinematic acceleration of the device in the ENU frame at time [t]: the tangential
     * and centripetal horizontal terms `σ̈ t + σ̇² κ n` and the vertical term
     * `A_v k (s̈ sin φ + k ṡ² cos φ)`, as in the class description. It excludes gravity, as
     * [Trajectory.accelerationEnu] does.
     *
     * @param t time in seconds; it is clamped to `[0, durationSeconds]`.
     * @return acceleration `[east, north, up]` in m/s².
     */
    override fun accelerationEnu(t: Double): DoubleArray {
        val state = stateAt(t)
        val cosPsi = cos(state.heading)
        val sinPsi = sin(state.heading)
        val centripetal = state.sigmaRate * state.sigmaRate * state.curvature
        return doubleArrayOf(
            state.sigmaAcceleration * cosPsi - centripetal * sinPsi,
            state.sigmaAcceleration * sinPsi + centripetal * cosPsi,
            parameters.verticalAmplitudeMeters * k * (
                state.acceleration * sin(state.phase) +
                    k * state.speed * state.speed * cos(state.phase)
                ) + state.riseSecondDerivative * state.sigmaRate * state.sigmaRate +
                state.riseRate * state.sigmaAcceleration
        )
    }

    /**
     * Gets the walking direction `ψ` at time [t]: the heading of the tangent of the path at the
     * along-track coordinate `σ(t)`. It is continuous (not wrapped to `(-π, π]`): it accumulates
     * the angles of the turns from [WalkingParameters.startHeadingRad].
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return walking heading in radians, counter-clockwise from east in the ENU frame.
     */
    fun walkingHeadingRadAt(t: Double): Double = stateAt(t).heading

    /**
     * Gets the nominal distance walked `s(t)` along the path, which drives the gait phase
     * `φ = 2π s / L`. It does not include the along-track oscillation `A_f sin φ`.
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return distance in meters, in `[0, pathLengthMeters]`.
     */
    fun distanceWalkedAt(t: Double): Double = stateAt(t).distance

    /**
     * True length of one step `L`, in meters: the along-track distance between two consecutive
     * instants at which the gait phase `φ = 2π s / L` is a multiple of `2π`.
     */
    val trueStepLengthMeters: Double
        get() = parameters.stepLengthMeters

    /**
     * Gets the instants at which a step happens: those where the gait phase `φ = 2π s / L` reaches
     * `2π n`, for `n = 1, 2, …`, i.e. when the nominal distance walked `s` is a multiple of the
     * step length. Distance does not grow during a [WalkSegment.Stop], so no step happens while
     * standing. A step is attributed to the walking block that reaches it, so there is none at
     * the boundary where a block starts. There are exactly [stepCount] of them.
     *
     * @return step times in seconds, strictly increasing, each in `[0, durationSeconds]`.
     */
    fun stepTimesSeconds(): DoubleArray {
        val stepLength = parameters.stepLengthMeters
        val result = ArrayList<Double>(stepCount)
        for (interval in intervals) {
            if (interval.length <= 0.0) {
                continue
            }
            val endDistance = interval.startDistance + interval.length
            var n = floor((interval.startDistance + STEP_COUNT_EPSILON) / stepLength).toInt() + 1
            while (n * stepLength <= endDistance + STEP_COUNT_EPSILON) {
                result.add(
                    timeOfDistance(
                        n * stepLength, interval.startTime, interval.startTime + interval.duration
                    )
                )
                n++
            }
        }
        return result.toDoubleArray()
    }

    /**
     * Gets the true heading of the walking direction at time [t] as a compass heading: radians
     * clockwise from north, wrapped to `(-π, π]`. It is the same direction as
     * [walkingHeadingRadAt] (counter-clockwise from east) expressed in the NED convention.
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return compass heading in radians.
     */
    fun walkingHeadingNedRadAt(t: Double): Double {
        val heading = PI / 2.0 - stateAt(t).heading
        return atan2(sin(heading), cos(heading))
    }

    /**
     * Tells whether the walker is moving at time [t]: the nominal speed `ṡ(t)` is not zero. It is
     * false during every [WalkSegment.Stop], and at the instants where a ramp starts or ends at
     * rest (including the start and the end of the trajectory).
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return true if the walker is moving, false if it is at rest.
     */
    fun isWalkingAt(t: Double): Boolean = stateAt(t).speed > 0.0

    /**
     * Appends the walking block that covers the path from [blockStart] to [blockEnd], if it is
     * not empty.
     *
     * @param time start time of the block, in seconds.
     * @param blockStart nominal arc length at the start of the block, in meters.
     * @param blockEnd nominal arc length at the end of the block, in meters.
     * @return time at the end of the block, in seconds.
     */
    /**
     * Finds by bisection the first time in `[from, to]` at which the nominal distance walked
     * reaches [distance] (the distance is non-decreasing in time).
     */
    private fun timeOfDistance(distance: Double, from: Double, to: Double): Double {
        var low = from
        var high = to
        repeat(BISECTION_ITERATIONS) {
            val mid = 0.5 * (low + high)
            if (stateAt(mid).distance >= distance) {
                high = mid
            } else {
                low = mid
            }
        }
        return high
    }

    private fun addBlock(time: Double, blockStart: Double, blockEnd: Double): Double {
        val length = blockEnd - blockStart
        if (length <= 0.0) {
            return time
        }
        val ramp = parameters.accelerationSeconds
        val peakSpeed = min(parameters.speedMetersPerSecond, length / ramp)
        val cruise = (length - peakSpeed * ramp) / peakSpeed
        val interval = Interval(time, 2.0 * ramp + cruise, blockStart, length, peakSpeed)
        intervals.add(interval)
        return time + interval.duration
    }

    /**
     * Evaluates the closed-form kinematics at time [t]: speed profile, gait and path geometry.
     *
     * @param t time in seconds; it is clamped to `[0, durationSeconds]`.
     * @return state at [t].
     */
    private fun stateAt(t: Double): State {
        val time = t.coerceIn(0.0, durationSeconds)
        val state = State()

        // nominal arc length and its derivatives
        var interval = intervals[0]
        for (candidate in intervals) {
            if (candidate.startTime <= time) {
                interval = candidate
            } else {
                break
            }
        }
        interval.evaluate(time, parameters.accelerationSeconds, state)

        // gait
        val forward = parameters.forwardAmplitudeMeters
        state.phase = k * state.distance
        val sinPhase = sin(state.phase)
        val gain = 1.0 + forward * k * cos(state.phase)
        val sigma = state.distance + forward * sinPhase
        state.sigmaRate = state.speed * gain
        state.sigmaAcceleration = state.acceleration * gain -
            forward * k * k * state.speed * state.speed * sinPhase

        // path geometry at sigma
        if (sigma >= pathLengthMeters || pieces.isEmpty()) {
            val d = sigma - pathLengthMeters
            state.heading = endHeading
            state.curvature = 0.0
            state.rise = totalRise
            state.east = endEast + d * cos(endHeading)
            state.north = endNorth + d * sin(endHeading)
            return state
        }
        var piece = pieces[0]
        for (candidate in pieces) {
            if (candidate.startSigma <= sigma) {
                piece = candidate
            } else {
                break
            }
        }
        val d = sigma - piece.startSigma
        state.curvature = piece.curvature
        piece.evaluateRise(d, state)
        if (piece.curvature == 0.0) {
            state.heading = piece.heading
            state.east = piece.east + d * cos(piece.heading)
            state.north = piece.north + d * sin(piece.heading)
        } else {
            state.heading = piece.heading + piece.curvature * d
            state.east = piece.east +
                (sin(state.heading) - sin(piece.heading)) / piece.curvature
            state.north = piece.north -
                (cos(state.heading) - cos(piece.heading)) / piece.curvature
        }
        return state
    }

    /**
     * Device-to-ENU attitude `Rz(θ) ⊗ Rx(tilt)` for a walking heading, with
     * `θ = heading + boresightYaw − π/2`. The product of `(cos θ/2, 0, 0, sin θ/2)` and
     * `(cos tilt/2, sin tilt/2, 0, 0)` is written out (irurueta `Quaternion`: a = w, b = x,
     * c = y, d = z).
     *
     * @param heading walking heading in radians.
     * @return attitude quaternion.
     */
    private fun attitude(heading: Double): Quaternion {
        val halfTheta = (heading + parameters.boresightYawRad - PI / 2.0) / 2.0
        val halfTilt = parameters.tiltRad / 2.0
        val cz = cos(halfTheta)
        val sz = sin(halfTheta)
        val cx = cos(halfTilt)
        val sx = sin(halfTilt)
        return Quaternion(cz * cx, cz * sx, sz * sx, sz * cx)
    }

    companion object {
        /**
         * Creates a walk where the device is carried with a given boresight and tilt: the other
         * parameters are those of [base] (speed, step frequency, bounce, start...).
         *
         * @param segments path to walk.
         * @param boresightYawRad yaw in radians of the device forward axis with respect to the
         * walking direction.
         * @param tiltRad tilt in radians of the device with respect to the horizontal plane, in
         * `(-π/2, π/2)`.
         * @param base parameters providing the remaining values.
         * @return trajectory.
         * @throws IllegalArgumentException if any value is not valid.
         */
        fun withBoresightAndTilt(
            segments: List<WalkSegment>,
            boresightYawRad: Double,
            tiltRad: Double,
            base: WalkingParameters = WalkingParameters()
        ) = WalkingTrajectory(
            segments,
            WalkingParameters(
                speedMetersPerSecond = base.speedMetersPerSecond,
                stepFrequencyHz = base.stepFrequencyHz,
                accelerationSeconds = base.accelerationSeconds,
                verticalAmplitudeMeters = base.verticalAmplitudeMeters,
                forwardAmplitudeMeters = base.forwardAmplitudeMeters,
                boresightYawRad = boresightYawRad,
                tiltRad = tiltRad,
                carryHeightMeters = base.carryHeightMeters,
                startHeadingRad = base.startHeadingRad,
                startPositionEnu = base.startPositionEnu
            )
        )

        /** Tolerance, in steps, that keeps a path of a whole number of steps from losing one. */
        private const val STEP_COUNT_EPSILON = 1e-9

        /** Iterations of the bisection that locates a step time (far below double resolution). */
        private const val BISECTION_ITERATIONS = 100
    }

    /**
     * Line or arc of the path.
     *
     * @property startSigma along-track coordinate of its start, in meters.
     * @property east east coordinate of its start, in meters.
     * @property north north coordinate of its start, in meters.
     * @property heading walking heading at its start, in radians.
     * @property curvature signed curvature in 1/m (positive turns left); zero for a line.
     * @property length horizontal length of the piece in meters, only needed when [rise] is not
     * zero.
     * @property startRise height gained before the piece, in meters.
     * @property rise height gained along the piece, in meters; zero except on a climb.
     */
    private class PathPiece(
        val startSigma: Double,
        val east: Double,
        val north: Double,
        val heading: Double,
        val curvature: Double,
        val length: Double = 0.0,
        val startRise: Double = 0.0,
        val rise: Double = 0.0
    ) {
        /**
         * Writes `r`, `r'` and `r''` (see the class description of [WalkingTrajectory]) at the
         * distance [d] from the start of the piece into [state].
         *
         * @param d distance from the start of the piece, in meters.
         * @param state state to fill.
         */
        fun evaluateRise(d: Double, state: State) {
            if (rise == 0.0) {
                state.rise = startRise
                return
            }
            val u = (d / length).coerceIn(0.0, 1.0)
            state.rise = startRise + rise * (u * u * u * (10.0 + u * (-15.0 + 6.0 * u)))
            if (d > 0.0 && d < length) {
                state.riseRate = rise / length * 30.0 * u * u * (1.0 + u * (-2.0 + u))
                state.riseSecondDerivative = rise / (length * length) * 60.0 * u *
                    (1.0 + u * (-3.0 + 2.0 * u))
            }
        }
    }

    /**
     * Piece of the speed profile: a walking block (rest, ramp, cruise, ramp, rest) or a rest
     * (`length` zero).
     *
     * @property startTime start time, in seconds.
     * @property duration duration, in seconds.
     * @property startDistance nominal arc length at its start, in meters.
     * @property length distance walked in it, in meters.
     * @property peakSpeed speed at the end of the ramp, in m/s.
     */
    private class Interval(
        val startTime: Double,
        val duration: Double,
        val startDistance: Double,
        val length: Double,
        val peakSpeed: Double
    ) {
        /**
         * Writes `s`, `ṡ` and `s̈` at time [t] into [state].
         *
         * @param t time in seconds, at or after [startTime].
         * @param ramp duration of each ramp, in seconds.
         * @param state state to fill.
         */
        fun evaluate(t: Double, ramp: Double, state: State) {
            val local = t - startTime
            if (length <= 0.0 || local <= 0.0) {
                state.distance = startDistance
            } else if (local >= duration) {
                state.distance = startDistance + length
            } else if (local < ramp) {
                val u = local / ramp
                state.distance = startDistance + peakSpeed * ramp * rampDistance(u)
                state.speed = peakSpeed * rampSpeed(u)
                state.acceleration = peakSpeed / ramp * rampAcceleration(u)
            } else if (local > duration - ramp) {
                // mirror image of the first ramp, seen from the end of the block
                val u = (duration - local) / ramp
                state.distance = startDistance + length - peakSpeed * ramp * rampDistance(u)
                state.speed = peakSpeed * rampSpeed(u)
                state.acceleration = -peakSpeed / ramp * rampAcceleration(u)
            } else {
                state.distance = startDistance + peakSpeed * ramp / 2.0 +
                    peakSpeed * (local - ramp)
                state.speed = peakSpeed
            }
        }

        /** Integral of [rampSpeed]: `2.5u⁴ − 3u⁵ + u⁶`. */
        private fun rampDistance(u: Double) = u * u * u * u * (2.5 + u * (-3.0 + u))

        /** Quintic smootherstep `10u³ − 15u⁴ + 6u⁵`. */
        private fun rampSpeed(u: Double) = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))

        /** Derivative of [rampSpeed]: `30u² − 60u³ + 30u⁴`. */
        private fun rampAcceleration(u: Double) = 30.0 * u * u * (1.0 + u * (-2.0 + u))
    }

    /**
     * Kinematics at one instant.
     *
     * @property distance nominal arc length `s`, in meters.
     * @property speed `ṡ`, in m/s.
     * @property acceleration `s̈`, in m/s².
     * @property phase gait phase `φ`, in radians.
     * @property sigmaRate `σ̇`, in m/s.
     * @property sigmaAcceleration `σ̈`, in m/s².
     * @property heading walking heading `ψ`, in radians.
     * @property curvature signed curvature `κ` of the path, in 1/m.
     * @property east east coordinate, in meters.
     * @property north north coordinate, in meters.
     * @property rise height gained along climbs `r`, in meters.
     * @property riseRate `dr/dσ`, dimensionless.
     * @property riseSecondDerivative `d²r/dσ²`, in 1/m.
     */
    private class State(
        var distance: Double = 0.0,
        var speed: Double = 0.0,
        var acceleration: Double = 0.0,
        var phase: Double = 0.0,
        var sigmaRate: Double = 0.0,
        var sigmaAcceleration: Double = 0.0,
        var heading: Double = 0.0,
        var curvature: Double = 0.0,
        var east: Double = 0.0,
        var north: Double = 0.0,
        var rise: Double = 0.0,
        var riseRate: Double = 0.0,
        var riseSecondDerivative: Double = 0.0
    )
}
