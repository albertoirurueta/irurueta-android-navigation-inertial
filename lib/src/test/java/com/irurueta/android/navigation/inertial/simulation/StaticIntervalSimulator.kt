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
import kotlin.math.acos
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Simulates the sensor streams a user produces when calibrating a phone with the "static
 * intervals" procedure: the device is held motionless in a sequence of orientations and rotated
 * by hand from one to the next.
 *
 * The trajectory is
 *
 * `static(pose 0) -> rotate -> static(pose 1) -> rotate -> ... -> static(pose n - 1)`
 *
 * The first static period lasts `initialStaticSeconds`, every other one `staticSeconds`, and each
 * rotation `dynamicSeconds`. A rotation is the
 * shortest body-frame rotation from one pose to the next, `q(t) = q_k ⊗ exp(u θ(s))` (right
 * multiplication, Groves eq. 5.7), where `u` is the unit rotation axis in the device frame and
 * `θ(s) = Δ h(s)` with `Δ` the total angle and `h(s) = 10 s³ - 15 s⁴ + 6 s⁵` a minimum-jerk
 * profile of the elapsed fraction `s`. The device therefore starts and stops every rotation with
 * zero angular rate and zero angular acceleration and the analytic gyroscope reading is exactly
 * `u Δ h'(s) / dynamicSeconds`: dynamic periods contain real gyroscope-integrated rotation, which
 * is what gyroscope calibration uses. There is no translation.
 *
 * Sensor values are produced by [SensorStreamSimulator.simulate] (so the same frames, units, error
 * model and seeding apply): they are ENU/device frame samples with timestamps in nanoseconds.
 * Feeding them to a calibrator is done by `CalibrationSimulationRunner`.
 *
 * The default orientations ([defaultPoses]) start with the six faces of the device pointing up
 * (`+z, -z, +x, -x, +y, -y`), which is the minimum for a determined accelerometer calibration,
 * followed by directions spread over the sphere with a different heading each, so that the
 * magnetic field direction also changes between poses.
 */
object StaticIntervalSimulator {

    /**
     * Default duration of every static period, in seconds.
     */
    const val DEFAULT_STATIC_SECONDS = 4.0

    /**
     * Default duration of every rotation between two static periods, in seconds.
     */
    const val DEFAULT_DYNAMIC_SECONDS = 1.5

    /**
     * Default duration of the first static period, in seconds. It is longer than the others
     * because the interval detectors use the start of the session, while the device is still, to
     * estimate the base noise level (`initialStaticSamples`) before they detect intervals.
     */
    const val DEFAULT_INITIAL_STATIC_SECONDS = 8.0

    /**
     * Default number of orientations.
     */
    const val DEFAULT_POSE_COUNT = 20

    /**
     * Sampling rates, in Hz, the calibration scenarios run at.
     */
    val RATES_HZ = intArrayOf(50, 200, 500)

    private const val MIN_POSE_COUNT = 6

    private const val GOLDEN_ANGLE = 2.399963229728653

    private val FACE_DIRECTIONS = arrayOf(
        doubleArrayOf(0.0, 0.0, 1.0),
        doubleArrayOf(0.0, 0.0, -1.0),
        doubleArrayOf(1.0, 0.0, 0.0),
        doubleArrayOf(-1.0, 0.0, 0.0),
        doubleArrayOf(0.0, 1.0, 0.0),
        doubleArrayOf(0.0, -1.0, 0.0)
    )

    /**
     * Builds the sequence of device orientations (device-to-ENU quaternions).
     *
     * Pose `i` is defined by the direction `u_i` of the ENU up axis seen from the device
     * (`Rᵀ [0, 0, 1]ᵀ`, so the accelerometer reads `g u_i` at rest) and a heading angle: the first
     * six use the faces of the device, the others the points of a Fibonacci spiral on the sphere,
     * slightly shifted so they never coincide with a face, with the heading advancing by the golden
     * angle.
     *
     * @param count number of orientations, at least 6.
     * @return device-to-ENU attitudes, all distinct.
     * @throws IllegalArgumentException if [count] is less than 6.
     */
    fun defaultPoses(count: Int = DEFAULT_POSE_COUNT): List<Quaternion> {
        require(count >= MIN_POSE_COUNT) { "at least $MIN_POSE_COUNT orientations are required" }
        val extra = count - MIN_POSE_COUNT
        return List(count) { i ->
            val up: DoubleArray
            if (i < MIN_POSE_COUNT) {
                up = FACE_DIRECTIONS[i]
            } else {
                val k = i - MIN_POSE_COUNT
                val z = 1.0 - 2.0 * (k + 0.5) / extra
                val r = sqrt(1.0 - z * z)
                val phi = GOLDEN_ANGLE * (k + 1)
                up = doubleArrayOf(r * cos(phi), r * sin(phi), z)
            }
            poseFromUp(up, GOLDEN_ANGLE * i)
        }
    }

    /**
     * Builds the device-to-ENU attitude whose ENU up axis is seen from the device along [up].
     *
     * The rows of the rotation matrix `R` are the east, north and up axes expressed in the device
     * frame, so `Rᵀ [0, 0, 1]ᵀ = up`. The east axis is the intersection of the horizontal plane
     * with a reference plane, turned about [up] by [heading] radians.
     *
     * @param up direction of the up axis in the device frame (any non-zero vector).
     * @param heading rotation of the east axis about [up], in radians.
     * @return device-to-ENU attitude.
     */
    fun poseFromUp(up: DoubleArray, heading: Double): Quaternion {
        val u = normalize(up)
        // reference not parallel to u
        val reference = if (abs(u[2]) < 0.9) doubleArrayOf(0.0, 0.0, 1.0)
        else doubleArrayOf(1.0, 0.0, 0.0)
        val e0 = normalize(cross(reference, u))
        val e1 = cross(u, e0)
        val east = DoubleArray(3) { cos(heading) * e0[it] + sin(heading) * e1[it] }
        val north = cross(u, east)
        return fromRotationRows(east, north, u)
    }

    /**
     * Builds the analytic trajectory that visits [poses] in order.
     *
     * @param poses device-to-ENU attitudes, at least two.
     * @param staticSeconds duration of every static period but the first, in seconds.
     * @param dynamicSeconds duration of every rotation between two static periods, in seconds.
     * @param initialStaticSeconds duration of the first static period, in seconds.
     * @return trajectory of `initialStaticSeconds + (n - 1) * (staticSeconds + dynamicSeconds)`
     * seconds.
     * @throws IllegalArgumentException if fewer than two poses are given or a duration is not
     * positive.
     */
    fun trajectory(
        poses: List<Quaternion>,
        staticSeconds: Double = DEFAULT_STATIC_SECONDS,
        dynamicSeconds: Double = DEFAULT_DYNAMIC_SECONDS,
        initialStaticSeconds: Double = DEFAULT_INITIAL_STATIC_SECONDS
    ): StaticIntervalTrajectory {
        require(poses.size >= 2) { "at least two orientations are required" }
        require(staticSeconds > 0.0 && dynamicSeconds > 0.0 && initialStaticSeconds > 0.0) {
            "durations must be positive"
        }
        return StaticIntervalTrajectory(poses, staticSeconds, dynamicSeconds, initialStaticSeconds)
    }

    /**
     * Simulates a static-interval calibration session.
     *
     * @param sampleRateHz sampling rate in Hz, typically one of [RATES_HZ].
     * @param errors sensor error model (bias, scale factor, cross-coupling, noise).
     * @param poses device-to-ENU attitudes to visit, at least two; 6 or more are needed to
     * calibrate.
     * @param staticSeconds duration of every static period but the first, in seconds.
     * @param dynamicSeconds duration of every rotation, in seconds.
     * @param initialStaticSeconds duration of the first static period, in seconds.
     * @param magneticFieldEnuMicroTesla constant world magnetic field `[east, north, up]`, in µT.
     * @param seed seed of the random generators.
     * @param timestampJitterNs maximum absolute timestamp jitter, in ns.
     * @return samples plus the ground truth of the session.
     * @throws IllegalArgumentException if any argument is invalid.
     */
    fun simulate(
        sampleRateHz: Int,
        errors: ImuErrorModel,
        poses: List<Quaternion> = defaultPoses(),
        staticSeconds: Double = DEFAULT_STATIC_SECONDS,
        dynamicSeconds: Double = DEFAULT_DYNAMIC_SECONDS,
        initialStaticSeconds: Double = DEFAULT_INITIAL_STATIC_SECONDS,
        magneticFieldEnuMicroTesla: DoubleArray = SensorStreamSimulator.defaultField(),
        seed: Long = 1,
        timestampJitterNs: Long = 0
    ): StaticIntervalSimulation {
        val trajectory = trajectory(poses, staticSeconds, dynamicSeconds, initialStaticSeconds)
        val samples = SensorStreamSimulator.simulate(
            trajectory,
            sampleRateHz,
            errors,
            magneticFieldEnuMicroTesla,
            seed,
            timestampJitterNs
        )
        return StaticIntervalSimulation(
            samples,
            trajectory,
            sampleRateHz,
            errors,
            magneticFieldEnuMicroTesla.copyOf()
        )
    }

    /**
     * Total rotation angle, in radians, between two attitudes (`0..π`).
     *
     * @param p first attitude.
     * @param q second attitude.
     * @return rotation angle of `p^-1 ⊗ q`.
     */
    fun rotationAngle(p: Quaternion, q: Quaternion): Double {
        val dot = abs(p.a * q.a + p.b * q.b + p.c * q.c + p.d * q.d).coerceIn(0.0, 1.0)
        return 2.0 * acos(dot).coerceAtMost(PI)
    }

    private fun normalize(v: DoubleArray): DoubleArray {
        val norm = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        require(norm > 0.0) { "vector must not be zero" }
        return doubleArrayOf(v[0] / norm, v[1] / norm, v[2] / norm)
    }

    private fun cross(a: DoubleArray, b: DoubleArray) = doubleArrayOf(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    )

    /**
     * Quaternion (Hamilton) of the rotation matrix with the given rows.
     */
    private fun fromRotationRows(r0: DoubleArray, r1: DoubleArray, r2: DoubleArray): Quaternion {
        val trace = r0[0] + r1[1] + r2[2]
        val a: Double
        val b: Double
        val c: Double
        val d: Double
        if (trace > 0.0) {
            val s = sqrt(trace + 1.0) * 2.0
            a = 0.25 * s
            b = (r2[1] - r1[2]) / s
            c = (r0[2] - r2[0]) / s
            d = (r1[0] - r0[1]) / s
        } else if (r0[0] > r1[1] && r0[0] > r2[2]) {
            val s = sqrt(1.0 + r0[0] - r1[1] - r2[2]) * 2.0
            a = (r2[1] - r1[2]) / s
            b = 0.25 * s
            c = (r0[1] + r1[0]) / s
            d = (r0[2] + r2[0]) / s
        } else if (r1[1] > r2[2]) {
            val s = sqrt(1.0 + r1[1] - r0[0] - r2[2]) * 2.0
            a = (r0[2] - r2[0]) / s
            b = (r0[1] + r1[0]) / s
            c = 0.25 * s
            d = (r1[2] + r2[1]) / s
        } else {
            val s = sqrt(1.0 + r2[2] - r0[0] - r1[1]) * 2.0
            a = (r1[0] - r0[1]) / s
            b = (r0[2] + r2[0]) / s
            c = (r1[2] + r2[1]) / s
            d = 0.25 * s
        }
        return Quaternion(a, b, c, d).also { it.normalize() }
    }

    /**
     * Result of [simulate]: the samples and everything known about the session.
     *
     * @property samples simulated samples, one per `1 / sampleRateHz` seconds.
     * @property trajectory analytic ground truth trajectory.
     * @property sampleRateHz sampling rate, in Hz.
     * @property errors error model applied to the sensors.
     * @property magneticFieldEnuMicroTesla world magnetic field `[east, north, up]`, in µT.
     */
    class StaticIntervalSimulation(
        val samples: List<SimulatedSample>,
        val trajectory: StaticIntervalTrajectory,
        val sampleRateHz: Int,
        val errors: ImuErrorModel,
        val magneticFieldEnuMicroTesla: DoubleArray
    ) {
        /**
         * Number of static periods (one per pose).
         */
        val staticIntervalCount: Int
            get() = trajectory.poses.size

        /**
         * Number of dynamic periods (one between each pair of consecutive poses).
         */
        val dynamicIntervalCount: Int
            get() = trajectory.poses.size - 1
    }

    /**
     * Trajectory that visits a sequence of static poses, rotating between them.
     *
     * @property poses device-to-ENU attitude of each static period.
     * @property staticSeconds duration of each static period but the first, in seconds.
     * @property dynamicSeconds duration of each rotation, in seconds.
     * @property initialStaticSeconds duration of the first static period, in seconds.
     */
    class StaticIntervalTrajectory internal constructor(
        val poses: List<Quaternion>,
        val staticSeconds: Double,
        val dynamicSeconds: Double,
        val initialStaticSeconds: Double
    ) : Trajectory {

        // body-frame rotation vector axis and angle of each transition
        private val axes: List<DoubleArray>
        private val angles: DoubleArray

        init {
            val a = ArrayList<DoubleArray>(poses.size - 1)
            val t = DoubleArray(poses.size - 1)
            for (k in 0 until poses.size - 1) {
                val relative = relativeRotation(poses[k], poses[k + 1])
                // shortest rotation: relative.a >= 0
                val sign = if (relative[0] < 0.0) -1.0 else 1.0
                val w = (sign * relative[0]).coerceIn(-1.0, 1.0)
                val angle = 2.0 * acos(w)
                val s = sqrt(1.0 - w * w)
                a.add(
                    if (s < 1e-12) doubleArrayOf(0.0, 0.0, 1.0)
                    else doubleArrayOf(
                        sign * relative[1] / s, sign * relative[2] / s, sign * relative[3] / s
                    )
                )
                t[k] = angle
            }
            axes = a
            angles = t
        }

        // start time of the static period of each pose
        private val staticStarts = DoubleArray(poses.size) {
            if (it == 0) 0.0 else initialStaticSeconds + dynamicSeconds +
                    (it - 1) * (staticSeconds + dynamicSeconds)
        }

        override val durationSeconds: Double =
            initialStaticSeconds + (poses.size - 1) * (staticSeconds + dynamicSeconds)

        /**
         * Gets the time interval of the static period of pose [index].
         *
         * @param index pose index.
         * @return `[start, end]` in seconds from the start of the trajectory.
         */
        fun staticInterval(index: Int): ClosedFloatingPointRange<Double> {
            require(index in poses.indices) { "index out of range" }
            val start = staticStarts[index]
            val duration = if (index == 0) initialStaticSeconds else staticSeconds
            return start..(start + duration)
        }

        /**
         * Gets the time interval of the rotation from pose [index] to pose `index + 1`.
         *
         * @param index index of the pose where the rotation starts.
         * @return `[start, end]` in seconds from the start of the trajectory.
         */
        fun dynamicInterval(index: Int): ClosedFloatingPointRange<Double> {
            require(index in 0 until poses.size - 1) { "index out of range" }
            val start = staticInterval(index).endInclusive
            return start..(start + dynamicSeconds)
        }

        override fun truthAt(t: Double): TruthState {
            val segment = segmentAt(t)
            val q = poses[segment.index]
            val attitude = if (segment.dynamic) {
                val angle = angles[segment.index] * minimumJerk(segment.fraction)
                multiply(q, axisAngle(axes[segment.index], angle))
            } else {
                Quaternion(q.a, q.b, q.c, q.d)
            }
            return TruthState(attitude, doubleArrayOf(0.0, 0.0, 0.0), doubleArrayOf(0.0, 0.0, 0.0))
        }

        override fun angularRateDevice(t: Double): DoubleArray {
            val segment = segmentAt(t)
            if (!segment.dynamic) {
                return doubleArrayOf(0.0, 0.0, 0.0)
            }
            val rate = angles[segment.index] * minimumJerkRate(segment.fraction) / dynamicSeconds
            val axis = axes[segment.index]
            return doubleArrayOf(axis[0] * rate, axis[1] * rate, axis[2] * rate)
        }

        override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

        private fun segmentAt(t: Double): Segment {
            val clamped = t.coerceIn(0.0, durationSeconds)
            val last = poses.size - 1
            for (index in 0 until last) {
                val dynamic = dynamicInterval(index)
                if (clamped < dynamic.start) {
                    return Segment(index, false, 0.0)
                }
                if (clamped < dynamic.endInclusive) {
                    return Segment(index, true, (clamped - dynamic.start) / dynamicSeconds)
                }
            }
            return Segment(last, false, 0.0)
        }

        private class Segment(val index: Int, val dynamic: Boolean, val fraction: Double)

        private fun minimumJerk(s: Double) = s * s * s * (10.0 + s * (-15.0 + 6.0 * s))

        private fun minimumJerkRate(s: Double) = 30.0 * s * s * (1.0 - s) * (1.0 - s)

        /** `p^-1 ⊗ q` as `[a, b, c, d]`. */
        private fun relativeRotation(p: Quaternion, q: Quaternion): DoubleArray {
            val pa = p.a
            val pb = -p.b
            val pc = -p.c
            val pd = -p.d
            return doubleArrayOf(
                pa * q.a - pb * q.b - pc * q.c - pd * q.d,
                pa * q.b + pb * q.a + pc * q.d - pd * q.c,
                pa * q.c - pb * q.d + pc * q.a + pd * q.b,
                pa * q.d + pb * q.c - pc * q.b + pd * q.a
            )
        }

        private fun axisAngle(axis: DoubleArray, angle: Double): Quaternion {
            val s = sin(angle / 2.0)
            return Quaternion(cos(angle / 2.0), axis[0] * s, axis[1] * s, axis[2] * s)
        }

        private fun multiply(p: Quaternion, q: Quaternion): Quaternion {
            val result = Quaternion()
            Quaternion.product(p, q, result)
            result.normalize()
            return result
        }
    }
}
