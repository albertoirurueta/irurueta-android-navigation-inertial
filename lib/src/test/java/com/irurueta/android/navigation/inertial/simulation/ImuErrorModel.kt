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

/**
 * Sensor error model applied by [SensorStreamSimulator] on top of the ideal measurements.
 *
 * For each sensor the measured triad is
 *
 * `m(t) = b(t) + (I + S + C) * x + n`
 *
 * where `x` is the ideal value (device frame), `b(t)` is the bias (constant offset plus an optional
 * random walk `b_k = b_(k-1) + N(0, rw^2 * dt)`), `S = diag(scaleFactor)` holds the relative
 * scale-factor errors, `C` is the cross-coupling (misalignment) matrix with a zero diagonal and `n`
 * is white Gaussian noise with the given standard deviation per sample.
 *
 * Units follow the sensor: accelerometer m/s², gyroscope rad/s, magnetometer µT. Triads are
 * `[x, y, z]` in the device frame; cross-coupling matrices are row-major (9 elements).
 *
 * @property accelerometerBias constant accelerometer bias, in m/s².
 * @property accelerometerScaleFactor relative accelerometer scale-factor error per axis (unitless).
 * @property accelerometerCrossCoupling row-major 3x3 accelerometer cross-coupling (unitless).
 * @property accelerometerNoiseStd accelerometer white-noise standard deviation per sample, in m/s².
 * @property accelerometerBiasRandomWalk accelerometer bias random walk, in m/s²/√s.
 * @property gyroscopeBias constant gyroscope bias, in rad/s.
 * @property gyroscopeScaleFactor relative gyroscope scale-factor error per axis (unitless).
 * @property gyroscopeCrossCoupling row-major 3x3 gyroscope cross-coupling (unitless).
 * @property gyroscopeNoiseStd gyroscope white-noise standard deviation per sample, in rad/s.
 * @property gyroscopeBiasRandomWalk gyroscope bias random walk, in rad/s/√s.
 * @property magnetometerBias constant magnetometer bias (hard iron), in µT.
 * @property magnetometerScaleFactor relative magnetometer scale-factor error per axis (unitless).
 * @property magnetometerCrossCoupling row-major 3x3 magnetometer cross-coupling (unitless).
 * @property magnetometerNoiseStd magnetometer white-noise standard deviation per sample, in µT.
 * @property magnetometerBiasRandomWalk magnetometer bias random walk, in µT/√s.
 */
class ImuErrorModel(
    val accelerometerBias: DoubleArray = ZERO3.copyOf(),
    val accelerometerScaleFactor: DoubleArray = ZERO3.copyOf(),
    val accelerometerCrossCoupling: DoubleArray = DoubleArray(9),
    val accelerometerNoiseStd: Double = 0.0,
    val accelerometerBiasRandomWalk: Double = 0.0,
    val gyroscopeBias: DoubleArray = ZERO3.copyOf(),
    val gyroscopeScaleFactor: DoubleArray = ZERO3.copyOf(),
    val gyroscopeCrossCoupling: DoubleArray = DoubleArray(9),
    val gyroscopeNoiseStd: Double = 0.0,
    val gyroscopeBiasRandomWalk: Double = 0.0,
    val magnetometerBias: DoubleArray = ZERO3.copyOf(),
    val magnetometerScaleFactor: DoubleArray = ZERO3.copyOf(),
    val magnetometerCrossCoupling: DoubleArray = DoubleArray(9),
    val magnetometerNoiseStd: Double = 0.0,
    val magnetometerBiasRandomWalk: Double = 0.0
) {
    init {
        require(accelerometerBias.size == 3 && gyroscopeBias.size == 3 && magnetometerBias.size == 3) {
            "biases must have 3 elements"
        }
        require(
            accelerometerScaleFactor.size == 3 && gyroscopeScaleFactor.size == 3 &&
                    magnetometerScaleFactor.size == 3
        ) { "scale factors must have 3 elements" }
        require(
            accelerometerCrossCoupling.size == 9 && gyroscopeCrossCoupling.size == 9 &&
                    magnetometerCrossCoupling.size == 9
        ) { "cross-coupling matrices must have 9 elements" }
        require(
            accelerometerNoiseStd >= 0.0 && gyroscopeNoiseStd >= 0.0 && magnetometerNoiseStd >= 0.0 &&
                    accelerometerBiasRandomWalk >= 0.0 && gyroscopeBiasRandomWalk >= 0.0 &&
                    magnetometerBiasRandomWalk >= 0.0
        ) { "noise and random walk magnitudes must not be negative" }
    }

    companion object {
        private val ZERO3 = doubleArrayOf(0.0, 0.0, 0.0)

        /**
         * Ideal sensors: no bias, no scale/cross-coupling error and no noise.
         */
        val NONE = ImuErrorModel()

        /**
         * Orders of magnitude typical of a consumer phone IMU after Android's own factory
         * calibration: small residual biases, ~0.1 % scale and cross-coupling errors, modest white
         * noise and a slow bias drift.
         */
        val TYPICAL_PHONE = ImuErrorModel(
            accelerometerBias = doubleArrayOf(0.02, -0.03, 0.04),
            accelerometerScaleFactor = doubleArrayOf(0.002, -0.001, 0.0015),
            accelerometerCrossCoupling = crossCoupling(0.001),
            accelerometerNoiseStd = 0.01,
            accelerometerBiasRandomWalk = 1e-4,
            gyroscopeBias = doubleArrayOf(0.002, -0.001, 0.0015),
            gyroscopeScaleFactor = doubleArrayOf(0.002, 0.001, -0.002),
            gyroscopeCrossCoupling = crossCoupling(0.001),
            gyroscopeNoiseStd = 0.001,
            gyroscopeBiasRandomWalk = 1e-5,
            magnetometerBias = doubleArrayOf(1.0, -1.5, 0.8),
            magnetometerScaleFactor = doubleArrayOf(0.01, -0.01, 0.005),
            magnetometerCrossCoupling = crossCoupling(0.005),
            magnetometerNoiseStd = 0.15,
            magnetometerBiasRandomWalk = 1e-3
        )

        private fun crossCoupling(value: Double) = doubleArrayOf(
            0.0, value, -value,
            -value, 0.0, value,
            value, -value, 0.0
        )
    }
}
