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
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Synthesises accelerometer, gyroscope and magnetometer streams, in the Android device frame, from
 * an analytic [Trajectory].
 *
 * For every sample at time `t = k / rate` the ideal measurements are derived directly in the ENU
 * and device frames (independently of the ENU/NED converters under test):
 *
 * - specific force: `f = Rᵀ (a_enu + [0, 0, g])`, with `g = 9.80665 m/s²`. A static flat device
 *   therefore reads `+g` on its z axis, as Android does.
 * - angular rate: `ω = trajectory.angularRateDevice(t)` (device frame, rad/s).
 * - magnetic field: `B = Rᵀ B_enu` (µT).
 *
 * where `R` is the device-to-ENU rotation of the ground truth attitude. The [ImuErrorModel] is then
 * applied (`m = b + (I + S + C) x + n`, plus the optional localized magnetic disturbance of the
 * model on the magnetometer while it is active). Timestamps are in nanoseconds, start at
 * [START_TIMESTAMP_NS], are spaced by `1e9 / rate` plus optional seeded jitter and are strictly
 * increasing. All randomness is seeded, so results are deterministic.
 */
object SensorStreamSimulator {

    /**
     * Standard gravity, in m/s².
     */
    const val GRAVITY = 9.80665

    /**
     * Timestamp of the first sample, in nanoseconds.
     */
    const val START_TIMESTAMP_NS = 1_000_000_000L

    private const val NANOS_PER_SECOND = 1.0e9

    /**
     * Default magnetic field in ENU (east, north, up), in µT: approximately Madrid, 2026
     * (about 44.5 µT, declination about -1° and inclination about 55° downwards).
     *
     * @return a new array `[east, north, up]`.
     */
    fun defaultField(): DoubleArray = doubleArrayOf(0.0, 24.5, -36.0)

    /**
     * Gets the gravity direction expressed in the device frame (`Rᵀ [0, 0, g]`), which is what an
     * Android gravity sensor reports.
     *
     * @param attitude device-to-ENU attitude.
     * @return gravity sensor reading `[x, y, z]`, in m/s².
     */
    fun gravityInDevice(attitude: Quaternion): DoubleArray =
        rotateToDevice(attitude, doubleArrayOf(0.0, 0.0, GRAVITY))

    /**
     * Rotates a vector from the ENU frame into the device frame (`Rᵀ v`).
     *
     * @param attitude device-to-ENU attitude (Hamilton quaternion).
     * @param v vector `[x, y, z]` expressed in ENU.
     * @return vector expressed in the device frame.
     */
    fun rotateToDevice(attitude: Quaternion, v: DoubleArray): DoubleArray {
        val norm = sqrt(
            attitude.a * attitude.a + attitude.b * attitude.b +
                    attitude.c * attitude.c + attitude.d * attitude.d
        )
        val a = attitude.a / norm
        val b = attitude.b / norm
        val c = attitude.c / norm
        val d = attitude.d / norm
        // rows of R
        val r00 = 1.0 - 2.0 * (c * c + d * d)
        val r01 = 2.0 * (b * c - a * d)
        val r02 = 2.0 * (b * d + a * c)
        val r10 = 2.0 * (b * c + a * d)
        val r11 = 1.0 - 2.0 * (b * b + d * d)
        val r12 = 2.0 * (c * d - a * b)
        val r20 = 2.0 * (b * d - a * c)
        val r21 = 2.0 * (c * d + a * b)
        val r22 = 1.0 - 2.0 * (b * b + c * c)
        // Rᵀ v
        return doubleArrayOf(
            r00 * v[0] + r10 * v[1] + r20 * v[2],
            r01 * v[0] + r11 * v[1] + r21 * v[2],
            r02 * v[0] + r12 * v[1] + r22 * v[2]
        )
    }

    /**
     * Simulates the sensor streams of a trajectory.
     *
     * @param trajectory ground truth trajectory.
     * @param sampleRateHz sampling rate in Hz (positive).
     * @param errors sensor error model.
     * @param magneticFieldEnuMicroTesla magnetic field `[east, north, up]` in µT.
     * @param seed seed of the random generators (noise, random walk and jitter).
     * @param timestampJitterNs maximum absolute timestamp jitter in ns; must be below a quarter of
     * the sampling period so timestamps stay strictly increasing.
     * @return samples from `t = 0` to the trajectory duration (inclusive), one every `1 / rate`.
     * @throws IllegalArgumentException if any argument is invalid.
     */
    fun simulate(
        trajectory: Trajectory,
        sampleRateHz: Int,
        errors: ImuErrorModel = ImuErrorModel.NONE,
        magneticFieldEnuMicroTesla: DoubleArray = defaultField(),
        seed: Long = 1,
        timestampJitterNs: Long = 0
    ): List<SimulatedSample> = stream(
        trajectory, sampleRateHz, errors, magneticFieldEnuMicroTesla, seed, timestampJitterNs
    ).toList()

    /**
     * Same samples as [simulate], computed one by one as they are read, so that a long trajectory
     * needs no list in memory. Every iteration of the returned sequence starts again from the
     * first sample with the same seeds, and gives the same values.
     *
     * The parameters are those of [simulate]. Invalid arguments are rejected by this call, not
     * when the sequence is read.
     *
     * @return lazy sequence of the samples.
     * @throws IllegalArgumentException if any argument is invalid.
     */
    fun stream(
        trajectory: Trajectory,
        sampleRateHz: Int,
        errors: ImuErrorModel = ImuErrorModel.NONE,
        magneticFieldEnuMicroTesla: DoubleArray = defaultField(),
        seed: Long = 1,
        timestampJitterNs: Long = 0
    ): Sequence<SimulatedSample> {
        require(sampleRateHz > 0) { "sampleRateHz must be positive" }
        require(magneticFieldEnuMicroTesla.size == 3) { "magnetic field must have 3 elements" }
        val periodNs = NANOS_PER_SECOND / sampleRateHz
        require(timestampJitterNs >= 0 && timestampJitterNs < periodNs / 4.0) {
            "timestampJitterNs must be in [0, period / 4)"
        }

        return sequence {
            val noiseRandom = Random(seed)
            // own generator, so adding the gravity reading does not change the other streams
            val gravityRandom = Random(seed xor GRAVITY_SEED_MASK)
            val jitterRandom = Random(seed xor JITTER_SEED_MASK)
            val dt = 1.0 / sampleRateHz
            val accBias = errors.accelerometerBias.copyOf()
            val gyroBias = errors.gyroscopeBias.copyOf()
            val magBias = errors.magnetometerBias.copyOf()

            val count = (trajectory.durationSeconds * sampleRateHz + 1e-9).toInt() + 1
            for (k in 0 until count) {
                val t = k * dt
                val truth = trajectory.truthAt(t)
                val ideal = ideal(trajectory, truth, t, magneticFieldEnuMicroTesla)

                if (k > 0) {
                    walk(accBias, errors.accelerometerBiasRandomWalk, dt, noiseRandom)
                    walk(gyroBias, errors.gyroscopeBiasRandomWalk, dt, noiseRandom)
                    walk(magBias, errors.magnetometerBiasRandomWalk, dt, noiseRandom)
                }

                val jitter = if (timestampJitterNs > 0) {
                    ((jitterRandom.nextDouble() * 2.0 - 1.0) * timestampJitterNs).roundToLong()
                } else {
                    0L
                }
                yield(
                    SimulatedSample(
                        START_TIMESTAMP_NS + (k * periodNs).roundToLong() + jitter,
                        corrupt(
                            ideal[0], accBias, errors.accelerometerScaleFactor,
                            errors.accelerometerCrossCoupling, errors.accelerometerNoiseStd,
                            noiseRandom
                        ),
                        corrupt(
                            ideal[1], gyroBias, errors.gyroscopeScaleFactor,
                            errors.gyroscopeCrossCoupling, errors.gyroscopeNoiseStd, noiseRandom
                        ),
                        corrupt(
                            ideal[2], magBias, errors.magnetometerScaleFactor,
                            errors.magnetometerCrossCoupling, errors.magnetometerNoiseStd,
                            noiseRandom,
                            if (errors.isMagnetometerDisturbed(t)) {
                                errors.magnetometerDisturbance
                            } else {
                                null
                            }
                        ),
                        corrupt(
                            gravityInDevice(truth.attitude), accBias,
                            errors.accelerometerScaleFactor,
                            errors.accelerometerCrossCoupling, errors.accelerometerNoiseStd,
                            gravityRandom
                        ),
                        truth
                    )
                )
            }
        }
    }

    private const val JITTER_SEED_MASK = 0x5DEECE66DL

    private const val GRAVITY_SEED_MASK = 0x2545F4914F6CDD1DL

    private fun ideal(
        trajectory: Trajectory,
        truth: TruthState,
        t: Double,
        fieldEnu: DoubleArray
    ): Array<DoubleArray> {
        val a = trajectory.accelerationEnu(t)
        val specificForce = rotateToDevice(
            truth.attitude, doubleArrayOf(a[0], a[1], a[2] + GRAVITY)
        )
        val gyro = trajectory.angularRateDevice(t)
        val magnetic = rotateToDevice(truth.attitude, fieldEnu)
        return arrayOf(specificForce, gyro, magnetic)
    }

    private fun walk(bias: DoubleArray, randomWalk: Double, dt: Double, random: Random) {
        if (randomWalk == 0.0) return
        val std = randomWalk * sqrt(dt)
        for (i in 0 until 3) {
            bias[i] += std * random.nextGaussian()
        }
    }

    private fun corrupt(
        x: DoubleArray,
        bias: DoubleArray,
        scale: DoubleArray,
        coupling: DoubleArray,
        noiseStd: Double,
        random: Random,
        offset: DoubleArray? = null
    ): DoubleArray {
        val out = DoubleArray(3)
        for (i in 0 until 3) {
            var v = bias[i] + (1.0 + scale[i]) * x[i]
            for (j in 0 until 3) {
                v += coupling[i * 3 + j] * x[j]
            }
            if (offset != null) {
                v += offset[i]
            }
            if (noiseStd > 0.0) {
                v += noiseStd * random.nextGaussian()
            }
            out[i] = v
        }
        return out
    }
}
