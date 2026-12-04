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
import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Factories of analytic [Trajectory] instances.
 *
 * Conventions: quaternions are Hamilton, device-to-ENU (body-to-navigation); a body-frame angular
 * increment multiplies on the right (`q_new = q ⊗ dq_body`). Angles are radians unless stated,
 * rates are rad/s, positions are meters in ENU and time is in seconds.
 */
object Trajectories {

    /**
     * Default duration, in seconds, of the factories that do not receive one.
     */
    const val DEFAULT_DURATION_SECONDS = 10.0

    /**
     * Static device with constant attitude and zero position, velocity and acceleration.
     *
     * @param attitude constant device-to-ENU attitude.
     * @param duration duration in seconds.
     * @return trajectory.
     */
    fun staticAt(attitude: Quaternion, duration: Double = DEFAULT_DURATION_SECONDS): Trajectory {
        val q = toArray(attitude)
        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double) = TruthState(
                fromArray(q), doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(0.0, 0.0, 0.0)
            )

            override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

            override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
        }
    }

    /**
     * Static device lying flat, screen up, device axes aligned with ENU (x east, y north, z up).
     * Accelerometer reads `+g` on device z.
     *
     * @param duration duration in seconds.
     * @return trajectory.
     */
    fun staticFlat(duration: Double = DEFAULT_DURATION_SECONDS): Trajectory =
        staticAt(Quaternion(1.0, 0.0, 0.0, 0.0), duration)

    /**
     * Static device held upright in portrait: device y axis points up (ENU up), screen facing
     * south. Obtained rotating the flat attitude +90° about the device x axis, so the
     * accelerometer reads `+g` on device y.
     *
     * @param duration duration in seconds.
     * @return trajectory.
     */
    fun staticUprightPortrait(duration: Double = DEFAULT_DURATION_SECONDS): Trajectory =
        staticAt(axisAngle(doubleArrayOf(1.0, 0.0, 0.0), PI / 2.0), duration)

    /**
     * Static device lying flat, rotated [degrees] about the ENU up axis (counter-clockwise seen
     * from above).
     *
     * @param degrees yaw angle in degrees.
     * @param duration duration in seconds.
     * @return trajectory.
     */
    fun staticYaw(degrees: Double, duration: Double = DEFAULT_DURATION_SECONDS): Trajectory =
        staticAt(axisAngle(doubleArrayOf(0.0, 0.0, 1.0), Math.toRadians(degrees)), duration)

    /**
     * Constant angular rate about a fixed body axis, without translation. Attitude is
     * `q(t) = q0 ⊗ exp(ω t)`, i.e. body increments multiply on the right, and the angular rate in
     * the device frame is constant.
     *
     * @param axis body axis `[x, y, z]`; it is normalized (must not be zero).
     * @param rateRadPerSec angular rate about [axis], in rad/s.
     * @param start attitude at `t = 0` (device-to-ENU).
     * @param duration duration in seconds.
     * @return trajectory.
     * @throws IllegalArgumentException if [axis] is not a 3-element non-zero vector.
     */
    fun rotationAboutBodyAxis(
        axis: DoubleArray,
        rateRadPerSec: Double,
        start: Quaternion,
        duration: Double
    ): Trajectory {
        require(axis.size == 3) { "axis must have 3 elements" }
        val norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
        require(norm > 0.0) { "axis must not be zero" }
        val u = doubleArrayOf(axis[0] / norm, axis[1] / norm, axis[2] / norm)
        val q0 = toArray(start)
        val rate = doubleArrayOf(u[0] * rateRadPerSec, u[1] * rateRadPerSec, u[2] * rateRadPerSec)
        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double): TruthState {
                val dq = expRotationVector(
                    doubleArrayOf(rate[0] * t, rate[1] * t, rate[2] * t)
                )
                return TruthState(
                    fromArray(multiply(q0, dq)),
                    doubleArrayOf(0.0, 0.0, 0.0),
                    doubleArrayOf(0.0, 0.0, 0.0)
                )
            }

            override fun angularRateDevice(t: Double) = rate.copyOf()

            override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
        }
    }

    /**
     * Translation along the ENU east axis and back, with constant attitude (identity, flat, by
     * default). Position is `p(t) = A/2 (1 - cos(2π t / T))`, hence it starts and ends at the
     * origin with zero velocity, peaking at [amplitudeMeters] at `t = T/2`. Velocity is
     * `v(t) = A π / T sin(2π t / T)` and acceleration `a(t) = A/2 (2π/T)² cos(2π t / T)`.
     *
     * The motion is defined in ENU, so it is the same whatever the [attitude]; only the device
     * axes on which the sensors observe it change.
     *
     * @param amplitudeMeters peak displacement in meters.
     * @param periodSeconds duration of the whole out-and-back motion, in seconds (positive).
     * @param attitude constant device-to-ENU attitude held during the whole motion.
     * @return trajectory whose duration equals [periodSeconds].
     * @throws IllegalArgumentException if [periodSeconds] is not positive.
     */
    fun slowTranslationAndReturn(
        amplitudeMeters: Double,
        periodSeconds: Double,
        attitude: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0)
    ): Trajectory {
        require(periodSeconds > 0.0) { "periodSeconds must be positive" }
        val w = 2.0 * PI / periodSeconds
        val q = toArray(attitude)
        return object : Trajectory {
            override val durationSeconds = periodSeconds

            override fun truthAt(t: Double) = TruthState(
                fromArray(q),
                doubleArrayOf(amplitudeMeters / 2.0 * (1.0 - cos(w * t)), 0.0, 0.0),
                doubleArrayOf(amplitudeMeters / 2.0 * w * sin(w * t), 0.0, 0.0)
            )

            override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

            override fun accelerationEnu(t: Double) =
                doubleArrayOf(amplitudeMeters / 2.0 * w * w * cos(w * t), 0.0, 0.0)
        }
    }

    /**
     * Sinusoidal translation on the three ENU axes while the device rotates at a constant rate
     * about a fixed body axis.
     *
     * Each ENU axis `i` (east, north, up) moves independently as
     * `p_i(t) = A_i/2 (1 - cos(w_i t))` with `w_i = 2π / T_i`, so the device starts at the origin
     * with zero velocity and comes back to it, again with zero velocity, every `T_i` seconds.
     * Velocity is `v_i(t) = A_i/2 w_i sin(w_i t)` and acceleration
     * `a_i(t) = A_i/2 w_i² cos(w_i t)`.
     *
     * Attitude is `q(t) = q0 ⊗ exp(ω t)`: body increments multiply on the right and the angular
     * rate in the device frame is the constant `ω = rateRadPerSec * axis / |axis|`. Translation and
     * rotation are independent (the translation is defined in ENU), so the specific force seen
     * by the device mixes both.
     *
     * @param amplitudesMeters peak displacement `[east, north, up]` in meters.
     * @param periodsSeconds period `[east, north, up]` of each axis motion, in seconds (positive).
     * @param axis body rotation axis `[x, y, z]`; it is normalized (must not be zero).
     * @param rateRadPerSec angular rate about [axis], in rad/s.
     * @param start attitude at `t = 0` (device-to-ENU), identity (flat) by default.
     * @param duration duration in seconds.
     * @return trajectory.
     * @throws IllegalArgumentException if [amplitudesMeters], [periodsSeconds] or [axis] do not
     * have 3 elements, if any period is not positive or if [axis] is zero.
     */
    fun translationWithRotation(
        amplitudesMeters: DoubleArray,
        periodsSeconds: DoubleArray,
        axis: DoubleArray,
        rateRadPerSec: Double,
        start: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0),
        duration: Double = DEFAULT_DURATION_SECONDS
    ): Trajectory {
        require(amplitudesMeters.size == 3) { "amplitudesMeters must have 3 elements" }
        require(periodsSeconds.size == 3) { "periodsSeconds must have 3 elements" }
        require(periodsSeconds.all { it > 0.0 }) { "periodsSeconds must be positive" }
        require(axis.size == 3) { "axis must have 3 elements" }
        val norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
        require(norm > 0.0) { "axis must not be zero" }
        val halfAmplitude = DoubleArray(3) { amplitudesMeters[it] / 2.0 }
        val w = DoubleArray(3) { 2.0 * PI / periodsSeconds[it] }
        val rate = DoubleArray(3) { axis[it] / norm * rateRadPerSec }
        val q0 = toArray(start)
        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double): TruthState {
                val dq = expRotationVector(DoubleArray(3) { rate[it] * t })
                return TruthState(
                    fromArray(multiply(q0, dq)),
                    DoubleArray(3) { halfAmplitude[it] * (1.0 - cos(w[it] * t)) },
                    DoubleArray(3) { halfAmplitude[it] * w[it] * sin(w[it] * t) }
                )
            }

            override fun angularRateDevice(t: Double) = rate.copyOf()

            override fun accelerationEnu(t: Double) =
                DoubleArray(3) { halfAmplitude[it] * w[it] * w[it] * cos(w[it] * t) }
        }
    }

    /**
     * Small sinusoidal attitude wobble about a base attitude, without net translation.
     * Attitude is `q(t) = q0 ⊗ exp(v(t))` with rotation vector (body frame)
     * `v_i(t) = A sin(2π f_i t + φ_i)`, where `f_i` is [frequencyHz] scaled by a seeded factor in
     * `[0.8, 1.2]` and `φ_i` is a seeded phase. The device-frame angular rate is the exact
     * `J_r(v) dv/dt`, with `J_r` the right Jacobian of SO(3).
     *
     * @param seed seed of the pseudo random generator (same seed gives the same trajectory).
     * @param amplitudeRad amplitude of each rotation vector component, in radians.
     * @param frequencyHz nominal wobble frequency, in Hz.
     * @param start base attitude (device-to-ENU), identity (flat) by default.
     * @param duration duration in seconds.
     * @return trajectory.
     */
    fun handHeldTremor(
        seed: Long,
        amplitudeRad: Double,
        frequencyHz: Double,
        start: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0),
        duration: Double = DEFAULT_DURATION_SECONDS
    ): Trajectory {
        val random = Random(seed)
        val freq = DoubleArray(3) { 2.0 * PI * frequencyHz * (0.8 + 0.4 * random.nextDouble()) }
        val phase = DoubleArray(3) { 2.0 * PI * random.nextDouble() }
        val q0 = toArray(start)

        fun v(t: Double) = DoubleArray(3) { amplitudeRad * sin(freq[it] * t + phase[it]) }
        fun vDot(t: Double) =
            DoubleArray(3) { amplitudeRad * freq[it] * cos(freq[it] * t + phase[it]) }

        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double) = TruthState(
                fromArray(multiply(q0, expRotationVector(v(t)))),
                doubleArrayOf(0.0, 0.0, 0.0),
                doubleArrayOf(0.0, 0.0, 0.0)
            )

            override fun angularRateDevice(t: Double): DoubleArray {
                val rv = v(t)
                val d = vDot(t)
                val theta = sqrt(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2])
                // coefficients of J_r = I - c1 [v]x + c2 [v]x^2 (series for small angles)
                val c1: Double
                val c2: Double
                if (theta < 1e-4) {
                    c1 = 0.5 - theta * theta / 24.0
                    c2 = 1.0 / 6.0 - theta * theta / 120.0
                } else {
                    c1 = (1.0 - cos(theta)) / (theta * theta)
                    c2 = (theta - sin(theta)) / (theta * theta * theta)
                }
                val vxd = cross(rv, d)
                val vxvxd = cross(rv, vxd)
                return DoubleArray(3) { d[it] - c1 * vxd[it] + c2 * vxvxd[it] }
            }

            override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
        }
    }

    /**
     * Rest, one smooth straight move of [distanceMeters] and rest again until the end: the
     * "move 0.5 m and stop" motion of a phone that is picked up, displaced and held still.
     *
     * With `t0 = restSeconds`, `T = moveSeconds`, `D = distanceMeters`, `u` the unit vector of
     * [directionEnu] and `s = clamp((t - t0) / T, 0, 1)`, the position along `u` is
     *
     * `p(t) = D (s - sin(2π s) / (2π))`
     *
     * so the velocity is `v(t) = D / T (1 - cos(2π s))` and the acceleration
     * `a(t) = 2π D / T² sin(2π s)`. Position, velocity and acceleration are continuous: the device
     * starts and stops with zero velocity and zero acceleration, the peak speed is `2 D / T` at
     * the middle of the move and the peak acceleration is `2π D / T²`. Before `t0` the device is
     * at the origin and after `t0 + T` it stays at `D u`, both at rest.
     *
     * The motion is defined in ENU. Attitude and angular rate are taken from [orientation] at the
     * same instant, so the move can be combined with a constant attitude ([staticAt], the
     * default is flat) or with a wobble ([handHeldTremor]) for a hand-held device. Only the
     * attitude and the angular rate of [orientation] are used: its own position, velocity and
     * acceleration are ignored, so it should be a trajectory without translation.
     *
     * @param distanceMeters length of the move, in meters (negative moves against
     * [directionEnu]).
     * @param moveSeconds time the move takes, in seconds (positive).
     * @param restSeconds time at rest before the move starts, in seconds (not negative).
     * @param duration total duration, in seconds; at least [restSeconds] plus [moveSeconds].
     * @param directionEnu direction of the move `[east, north, up]`; it is normalized (must not
     * be zero). East by default.
     * @param orientation trajectory that provides the attitude (device-to-ENU) and the
     * device-frame angular rate at every instant. Flat and static by default.
     * @return trajectory.
     * @throws IllegalArgumentException if [moveSeconds] is not positive, [restSeconds] is
     * negative, [duration] is shorter than [restSeconds] plus [moveSeconds], or [directionEnu]
     * is not a 3-element non-zero vector.
     */
    fun moveAndStop(
        distanceMeters: Double,
        moveSeconds: Double,
        restSeconds: Double = 0.0,
        duration: Double = DEFAULT_DURATION_SECONDS,
        directionEnu: DoubleArray = doubleArrayOf(1.0, 0.0, 0.0),
        orientation: Trajectory = staticFlat(duration)
    ): Trajectory {
        require(moveSeconds > 0.0) { "moveSeconds must be positive" }
        require(restSeconds >= 0.0) { "restSeconds must not be negative" }
        require(duration >= restSeconds + moveSeconds) {
            "duration must be at least restSeconds + moveSeconds"
        }
        require(directionEnu.size == 3) { "directionEnu must have 3 elements" }
        val norm = sqrt(
            directionEnu[0] * directionEnu[0] + directionEnu[1] * directionEnu[1] +
                    directionEnu[2] * directionEnu[2]
        )
        require(norm > 0.0) { "directionEnu must not be zero" }
        val u = DoubleArray(3) { directionEnu[it] / norm }

        fun phase(t: Double) = ((t - restSeconds) / moveSeconds).coerceIn(0.0, 1.0)

        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double): TruthState {
                val s = phase(t)
                val position = distanceMeters * (s - sin(2.0 * PI * s) / (2.0 * PI))
                val speed = distanceMeters / moveSeconds * (1.0 - cos(2.0 * PI * s))
                return TruthState(
                    orientation.truthAt(t).attitude,
                    DoubleArray(3) { u[it] * position },
                    DoubleArray(3) { u[it] * speed }
                )
            }

            override fun angularRateDevice(t: Double) = orientation.angularRateDevice(t)

            override fun accelerationEnu(t: Double): DoubleArray {
                val acceleration = 2.0 * PI * distanceMeters / (moveSeconds * moveSeconds) *
                        sin(2.0 * PI * phase(t))
                return DoubleArray(3) { u[it] * acceleration }
            }
        }
    }

    // Quaternion helpers using plain arrays [w, x, y, z] (irurueta Quaternion: a=w, b=x, c=y, d=z)

    private fun toArray(q: Quaternion) = doubleArrayOf(q.a, q.b, q.c, q.d)

    private fun fromArray(q: DoubleArray) = Quaternion(q[0], q[1], q[2], q[3])

    private fun multiply(p: DoubleArray, q: DoubleArray) = doubleArrayOf(
        p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
        p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
        p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
        p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]
    )

    private fun cross(a: DoubleArray, b: DoubleArray) = doubleArrayOf(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    )

    /** Quaternion `exp` of a rotation vector (axis * angle). */
    private fun expRotationVector(v: DoubleArray): DoubleArray {
        val theta = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        if (theta < 1e-12) {
            return doubleArrayOf(1.0, v[0] / 2.0, v[1] / 2.0, v[2] / 2.0)
        }
        val s = sin(theta / 2.0) / theta
        return doubleArrayOf(cos(theta / 2.0), v[0] * s, v[1] * s, v[2] * s)
    }

    private fun axisAngle(unitAxis: DoubleArray, angle: Double): Quaternion =
        fromArray(
            expRotationVector(
                doubleArrayOf(unitAxis[0] * angle, unitAxis[1] * angle, unitAxis[2] * angle)
            )
        )
}
