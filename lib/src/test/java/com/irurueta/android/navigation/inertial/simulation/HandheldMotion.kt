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
 * Factories of analytic handheld, non-walking [Trajectory] instances: motions that a pedestrian
 * dead reckoning algorithm must not take for walking (no step is ever taken).
 *
 * Conventions are those of [Trajectories]: attitude is device-to-ENU (Hamilton), angular rate is
 * expressed in the device frame, position, velocity and acceleration in ENU, time in seconds.
 */
object HandheldMotion {

    /**
     * Slow swing of the device: the hand moves back and forth along [directionEnu] and the device
     * rocks about its own [axis] at the same frequency, as a phone held in a hand moved
     * deliberately but not walking. Position is `A sin(ω t)`, rotation angle `B sin(ω t + φ)`.
     *
     * @param amplitudeMeters amplitude `A` of the translation, in meters, not negative.
     * @param periodSeconds period of the swing, in seconds, positive.
     * @param rockAmplitudeRad amplitude `B` of the rotation about [axis], in radians.
     * @param directionEnu direction of the translation in ENU, not zero.
     * @param axis device axis of the rocking, not zero.
     * @param start attitude at the middle of the rocking.
     * @param duration duration in seconds.
     * @return trajectory.
     * @throws IllegalArgumentException if any value is not valid.
     */
    fun slowSwing(
        amplitudeMeters: Double = DEFAULT_SWING_AMPLITUDE_METERS,
        periodSeconds: Double = DEFAULT_SWING_PERIOD_SECONDS,
        rockAmplitudeRad: Double = DEFAULT_ROCK_AMPLITUDE_RAD,
        directionEnu: DoubleArray = doubleArrayOf(0.0, 1.0, 0.0),
        axis: DoubleArray = doubleArrayOf(1.0, 0.0, 0.0),
        start: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0),
        duration: Double = DEFAULT_DURATION_SECONDS
    ): Trajectory {
        require(amplitudeMeters.isFinite() && amplitudeMeters >= 0.0) {
            "amplitudeMeters must be finite and not negative"
        }
        require(periodSeconds.isFinite() && periodSeconds > 0.0) {
            "periodSeconds must be finite and positive"
        }
        require(rockAmplitudeRad.isFinite()) { "rockAmplitudeRad must be finite" }
        require(duration.isFinite() && duration > 0.0) { "duration must be finite and positive" }
        val u = unit(directionEnu, "directionEnu")
        val a = unit(axis, "axis")
        val w = 2.0 * PI / periodSeconds
        val q0 = doubleArrayOf(start.a, start.b, start.c, start.d)
        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double): TruthState {
                val angle = rockAmplitudeRad * sin(w * t + ROCK_PHASE_RAD)
                val s = amplitudeMeters * sin(w * t)
                val v = amplitudeMeters * w * cos(w * t)
                return TruthState(
                    fromArray(multiply(q0, axisAngle(a, angle))),
                    DoubleArray(3) { u[it] * s },
                    DoubleArray(3) { u[it] * v }
                )
            }

            override fun angularRateDevice(t: Double): DoubleArray {
                val rate = rockAmplitudeRad * w * cos(w * t + ROCK_PHASE_RAD)
                return DoubleArray(3) { a[it] * rate }
            }

            override fun accelerationEnu(t: Double): DoubleArray {
                val acceleration = -amplitudeMeters * w * w * sin(w * t)
                return DoubleArray(3) { u[it] * acceleration }
            }
        }
    }

    /**
     * Rotation in place, as when looking around with an augmented reality application: the device
     * stays at the origin while its heading sweeps sinusoidally about the ENU up axis and it
     * pitches about its own x axis, both at different frequencies. The attitude is
     * `q(t) = q_yaw(t) ⊗ q0 ⊗ q_pitch(t)`.
     *
     * @param yawAmplitudeRad amplitude of the heading sweep, in radians.
     * @param yawPeriodSeconds period of the heading sweep, in seconds, positive.
     * @param pitchAmplitudeRad amplitude of the pitch, in radians.
     * @param pitchPeriodSeconds period of the pitch, in seconds, positive.
     * @param start attitude at zero yaw and pitch.
     * @param duration duration in seconds.
     * @return trajectory with zero position, velocity and acceleration.
     * @throws IllegalArgumentException if any value is not valid.
     */
    fun rotateInPlace(
        yawAmplitudeRad: Double = DEFAULT_YAW_AMPLITUDE_RAD,
        yawPeriodSeconds: Double = DEFAULT_YAW_PERIOD_SECONDS,
        pitchAmplitudeRad: Double = DEFAULT_PITCH_AMPLITUDE_RAD,
        pitchPeriodSeconds: Double = DEFAULT_PITCH_PERIOD_SECONDS,
        start: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0),
        duration: Double = DEFAULT_DURATION_SECONDS
    ): Trajectory {
        require(yawAmplitudeRad.isFinite()) { "yawAmplitudeRad must be finite" }
        require(pitchAmplitudeRad.isFinite()) { "pitchAmplitudeRad must be finite" }
        require(yawPeriodSeconds.isFinite() && yawPeriodSeconds > 0.0) {
            "yawPeriodSeconds must be finite and positive"
        }
        require(pitchPeriodSeconds.isFinite() && pitchPeriodSeconds > 0.0) {
            "pitchPeriodSeconds must be finite and positive"
        }
        require(duration.isFinite() && duration > 0.0) { "duration must be finite and positive" }
        val wYaw = 2.0 * PI / yawPeriodSeconds
        val wPitch = 2.0 * PI / pitchPeriodSeconds
        val q0 = doubleArrayOf(start.a, start.b, start.c, start.d)
        val up = doubleArrayOf(0.0, 0.0, 1.0)
        val xAxis = doubleArrayOf(1.0, 0.0, 0.0)
        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double): TruthState {
                val yaw = axisAngle(up, yawAmplitudeRad * sin(wYaw * t))
                val pitch = axisAngle(xAxis, pitchAmplitudeRad * sin(wPitch * t))
                return TruthState(
                    fromArray(multiply(multiply(yaw, q0), pitch)),
                    doubleArrayOf(0.0, 0.0, 0.0),
                    doubleArrayOf(0.0, 0.0, 0.0)
                )
            }

            override fun angularRateDevice(t: Double): DoubleArray {
                val yawRate = yawAmplitudeRad * wYaw * cos(wYaw * t)
                val pitchRate = pitchAmplitudeRad * wPitch * cos(wPitch * t)
                val pitch = axisAngle(xAxis, pitchAmplitudeRad * sin(wPitch * t))
                // world yaw rate seen in the device frame, plus the pitch rate about device x
                val p = multiply(q0, pitch)
                val yawInDevice = rotate(conjugate(p), up)
                return doubleArrayOf(
                    yawInDevice[0] * yawRate + pitchRate,
                    yawInDevice[1] * yawRate,
                    yawInDevice[2] * yawRate
                )
            }

            override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
        }
    }

    /**
     * Hand tremor with translation: the attitude is that of [Trajectories.handHeldTremor] and the
     * position adds, on every ENU axis, a sinusoid of amplitude [positionAmplitudeMeters] at a
     * frequency within ±20% of [frequencyHz] with a random phase, all drawn from [seed]. The
     * device is not walking: the displacement is millimeters and has no net drift.
     *
     * @param seed seed of the random frequencies and phases.
     * @param rotationAmplitudeRad amplitude of the tremor rotation, in radians.
     * @param positionAmplitudeMeters amplitude of the tremor translation, in meters.
     * @param frequencyHz central frequency of the tremor, in Hz, positive.
     * @param start attitude about which the tremor happens.
     * @param duration duration in seconds.
     * @return trajectory.
     * @throws IllegalArgumentException if any value is not valid.
     */
    fun tremorWithTranslation(
        seed: Long,
        rotationAmplitudeRad: Double = DEFAULT_TREMOR_ROTATION_RAD,
        positionAmplitudeMeters: Double = DEFAULT_TREMOR_POSITION_METERS,
        frequencyHz: Double = DEFAULT_TREMOR_FREQUENCY_HZ,
        start: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0),
        duration: Double = DEFAULT_DURATION_SECONDS
    ): Trajectory {
        require(positionAmplitudeMeters.isFinite() && positionAmplitudeMeters >= 0.0) {
            "positionAmplitudeMeters must be finite and not negative"
        }
        require(frequencyHz.isFinite() && frequencyHz > 0.0) {
            "frequencyHz must be finite and positive"
        }
        val rotation = Trajectories.handHeldTremor(
            seed, rotationAmplitudeRad, frequencyHz, start, duration
        )
        // independent stream: the attitude of the tremor already consumed the seed's own
        val random = Random(seed xor POSITION_SEED_MASK)
        val w = DoubleArray(3) { 2.0 * PI * frequencyHz * (0.8 + 0.4 * random.nextDouble()) }
        val phase = DoubleArray(3) { 2.0 * PI * random.nextDouble() }
        return object : Trajectory {
            override val durationSeconds = duration

            override fun truthAt(t: Double) = TruthState(
                rotation.truthAt(t).attitude,
                DoubleArray(3) { positionAmplitudeMeters * sin(w[it] * t + phase[it]) },
                DoubleArray(3) {
                    positionAmplitudeMeters * w[it] * cos(w[it] * t + phase[it])
                }
            )

            override fun angularRateDevice(t: Double) = rotation.angularRateDevice(t)

            override fun accelerationEnu(t: Double) = DoubleArray(3) {
                -positionAmplitudeMeters * w[it] * w[it] * sin(w[it] * t + phase[it])
            }
        }
    }

    private fun unit(v: DoubleArray, name: String): DoubleArray {
        require(v.size == 3) { "$name must have 3 elements" }
        val norm = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        require(norm.isFinite() && norm > 0.0) { "$name must be finite and not zero" }
        return DoubleArray(3) { v[it] / norm }
    }

    private fun axisAngle(unitAxis: DoubleArray, angle: Double): DoubleArray {
        val s = sin(angle / 2.0)
        return doubleArrayOf(
            cos(angle / 2.0), unitAxis[0] * s, unitAxis[1] * s, unitAxis[2] * s
        )
    }

    private fun multiply(p: DoubleArray, q: DoubleArray) = doubleArrayOf(
        p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
        p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
        p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
        p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]
    )

    private fun conjugate(q: DoubleArray) = doubleArrayOf(q[0], -q[1], -q[2], -q[3])

    /** Rotates [v] with the quaternion [q]: `q ⊗ v ⊗ q*`. */
    private fun rotate(q: DoubleArray, v: DoubleArray): DoubleArray {
        val r = multiply(multiply(q, doubleArrayOf(0.0, v[0], v[1], v[2])), conjugate(q))
        return doubleArrayOf(r[1], r[2], r[3])
    }

    private fun fromArray(q: DoubleArray) = Quaternion(q[0], q[1], q[2], q[3])

    /** Default duration, in seconds. */
    const val DEFAULT_DURATION_SECONDS = 10.0

    /** Default amplitude of the slow swing, in meters. */
    const val DEFAULT_SWING_AMPLITUDE_METERS = 0.15

    /** Default period of the slow swing, in seconds (about 0.4 Hz, far below a gait). */
    const val DEFAULT_SWING_PERIOD_SECONDS = 2.5

    /** Default amplitude of the rocking of the slow swing, in radians (about 15°). */
    const val DEFAULT_ROCK_AMPLITUDE_RAD = 0.26

    /** Default amplitude of the heading sweep of the rotation in place, in radians (60°). */
    const val DEFAULT_YAW_AMPLITUDE_RAD = PI / 3.0

    /** Default period of the heading sweep, in seconds. */
    const val DEFAULT_YAW_PERIOD_SECONDS = 6.0

    /** Default amplitude of the pitch of the rotation in place, in radians (20°). */
    const val DEFAULT_PITCH_AMPLITUDE_RAD = 0.35

    /** Default period of the pitch, in seconds. */
    const val DEFAULT_PITCH_PERIOD_SECONDS = 4.0

    /** Default amplitude of the tremor rotation, in radians (about 0.1°). */
    const val DEFAULT_TREMOR_ROTATION_RAD = 0.002

    /** Default amplitude of the tremor translation, in meters (0.5 mm). */
    const val DEFAULT_TREMOR_POSITION_METERS = 0.0005

    /** Default central frequency of the tremor, in Hz. */
    const val DEFAULT_TREMOR_FREQUENCY_HZ = 5.0

    private const val ROCK_PHASE_RAD = 0.7

    private const val POSITION_SEED_MASK = 0x5DEECE66DL
}
