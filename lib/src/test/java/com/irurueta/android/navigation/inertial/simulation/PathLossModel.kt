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

import kotlin.math.PI
import kotlin.math.log10
import kotlin.math.pow

/**
 * Log-distance path loss model of the received power of a radio signal (for example the RSSI of
 * a Wi-Fi access point), used by the test fixture to simulate and to invert received powers.
 *
 * The power received at a distance `d` from a source that transmits `Pt` is
 *
 * ```
 * Pr(d) = n · kdB + Pt − 10 · n · log10(d)        [dBm]
 * kdB   = 10 · log10(c / (4 π f))
 * ```
 *
 * - `Pt`: effective transmitted power (including the antenna gains), in dBm.
 * - `n`: path loss exponent (2 in free space, 2 to 4 indoors).
 * - `c`: speed of light, `f`: carrier frequency; `kdB` is the free space term at 1 m, so with
 *   `n = 2` the model is the Friis equation.
 *
 * The model is **monotonically decreasing** in `d`, so it can be inverted:
 * `d = 10^((n · kdB + Pt − Pr) / (10 n))`, and its derivative is
 * `dPr/dd = −10 n / (d ln 10)`.
 *
 * A zero mean Gaussian error of `σ` dB (shadowing) in `Pr` becomes a multiplicative log-normal
 * error in the distance `d = d0 · 10^(σ w / (10 n))`, `w ~ N(0, 1)`: it is asymmetric (the mean is
 * larger than `d0`) and proportional to `d0`. For `n = 2`, `σ = 4` dB and `d0 = 10` m the mean is
 * 11.1 m and the standard deviation 5.4 m.
 *
 * This is a plain implementation of the equations so that the library keeps no dependency on
 * `irurueta-navigation-indoor`, which has an equivalent model.
 *
 * @property transmittedPowerDbm effective transmitted power `Pt`, in dBm. Finite.
 * @property pathLossExponent path loss exponent `n`. Finite and positive.
 * @property frequencyHz carrier frequency `f`, in Hz. Finite and positive.
 * @throws IllegalArgumentException if any value is out of the stated range.
 */
class PathLossModel(
    val transmittedPowerDbm: Double = DEFAULT_TRANSMITTED_POWER_DBM,
    val pathLossExponent: Double = DEFAULT_PATH_LOSS_EXPONENT,
    val frequencyHz: Double = DEFAULT_FREQUENCY_HZ
) {
    init {
        require(transmittedPowerDbm.isFinite()) { "transmittedPowerDbm must be finite" }
        require(pathLossExponent.isFinite() && pathLossExponent > 0.0) {
            "pathLossExponent must be finite and positive"
        }
        require(frequencyHz.isFinite() && frequencyHz > 0.0) {
            "frequencyHz must be finite and positive"
        }
    }

    /**
     * Free space term `kdB = 10 · log10(c / (4 π f))`, in dB.
     */
    val kdB: Double = 10.0 * log10(SPEED_OF_LIGHT / (4.0 * PI * frequencyHz))

    /**
     * Gets the received power at a distance.
     *
     * @param distanceMeters distance to the source, in meters. Finite and positive.
     * @return received power, in dBm.
     * @throws IllegalArgumentException if the distance is not finite and positive.
     */
    fun power(distanceMeters: Double): Double {
        requireDistance(distanceMeters)
        return pathLossExponent * kdB + transmittedPowerDbm -
                10.0 * pathLossExponent * log10(distanceMeters)
    }

    /**
     * Gets the distance at which a power is received (inverse of [power]).
     *
     * @param powerDbm received power, in dBm. Finite.
     * @return distance to the source, in meters.
     * @throws IllegalArgumentException if the power is not finite.
     */
    fun distance(powerDbm: Double): Double {
        require(powerDbm.isFinite()) { "powerDbm must be finite" }
        return 10.0.pow(
            (pathLossExponent * kdB + transmittedPowerDbm - powerDbm) /
                    (10.0 * pathLossExponent)
        )
    }

    /**
     * Gets the derivative of the received power with respect to the distance,
     * `−10 n / (d ln 10)`, in dB per meter. It is negative.
     *
     * @param distanceMeters distance to the source, in meters. Finite and positive.
     * @return derivative, in dB/m.
     * @throws IllegalArgumentException if the distance is not finite and positive.
     */
    fun dPowerDDistance(distanceMeters: Double): Double {
        requireDistance(distanceMeters)
        return -10.0 * pathLossExponent / (distanceMeters * LN_10)
    }

    /**
     * Creates the model of a source whose parameters differ from this one (the real source against
     * the nominal model that an estimator uses).
     *
     * @param transmittedPowerErrorDb error added to `Pt`, in dB.
     * @param pathLossExponentError error added to `n`.
     * @return a new model with `Pt + transmittedPowerErrorDb` and `n + pathLossExponentError`.
     * @throws IllegalArgumentException if the resulting values are out of range.
     */
    fun perturbed(transmittedPowerErrorDb: Double, pathLossExponentError: Double): PathLossModel =
        PathLossModel(
            transmittedPowerDbm + transmittedPowerErrorDb,
            pathLossExponent + pathLossExponentError,
            frequencyHz
        )

    companion object {
        /** Speed of light, in m/s. */
        const val SPEED_OF_LIGHT = 299_792_458.0

        /** Default effective transmitted power, in dBm (a typical access point). */
        const val DEFAULT_TRANSMITTED_POWER_DBM = 20.0

        /** Default path loss exponent (free space). */
        const val DEFAULT_PATH_LOSS_EXPONENT = 2.0

        /** Default carrier frequency, in Hz (channel 6 of the 2.4 GHz band). */
        const val DEFAULT_FREQUENCY_HZ = 2.437e9

        /** Natural logarithm of 10. */
        private const val LN_10 = 2.302585092994046

        /**
         * Requires a finite and positive distance.
         *
         * @param distanceMeters distance to check, in meters.
         * @throws IllegalArgumentException if the check fails.
         */
        private fun requireDistance(distanceMeters: Double) {
            require(distanceMeters.isFinite() && distanceMeters > 0.0) {
                "distanceMeters must be finite and positive"
            }
        }
    }
}
