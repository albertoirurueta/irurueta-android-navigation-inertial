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

import java.util.Random
import kotlin.math.floor
import kotlin.math.pow
import kotlin.math.roundToLong

/**
 * Error model of the barometer that [PressureSimulator] produces.
 *
 * The pressure measured at time `t` is
 *
 * ```
 * p = p_atm(h) + d t + s(t) + n
 * ```
 *
 * - `p_atm(h)`: pressure of the standard atmosphere at the height of the device, see
 *   [PressureSimulator.pressureAtHeight].
 * - `d t`: **slow drift**, linear in time, with rate [driftHpaPerHour]. It models the weather
 *   changing the pressure over the whole building while the device does not move (a few tenths of
 *   a hectopascal per hour in a front, that is a few metres of apparent height).
 * - `s(t)`: **door or HVAC step**: [stepHpa] is added while `stepStartSeconds ≤ t <
 *   stepStartSeconds + stepDurationSeconds`, as when a door opens or a ventilation system starts
 *   and the pressure of the room jumps. A [stepDurationSeconds] of zero means it never ends.
 * - `n`: **white noise**, `N(0, noiseStdHpa²)`, independent for every sample.
 *
 * Every parameter is a pressure, a pressure rate or a time, never a per-sample factor. The
 * defaults are orders of magnitude of smartphone barometers (about 0.01 hPa of noise, which is
 * about 8 cm of height), not values measured on a device.
 *
 * **Not modelled**: temperature dependence, quantisation, bias between devices, a pressure that
 * differs between floors beyond the standard atmosphere (buildings with their own ventilation
 * pressure), and a gust of wind.
 *
 * @property noiseStdHpa standard deviation of the white noise, in hPa. Not negative.
 * @property driftHpaPerHour slow linear drift, in hPa per hour. May be negative.
 * @property stepHpa amplitude of the door or HVAC step, in hPa. May be negative; zero disables
 * it.
 * @property stepStartSeconds time at which the step starts, in seconds. Not negative.
 * @property stepDurationSeconds duration of the step, in seconds; zero means that it lasts until
 * the end. Not negative.
 * @property sampleRateHz rate of the barometer, in Hz, in `[0.1, 100]` (a phone barometer gives
 * 1 to 50 samples per second).
 * @property seaLevelPressureHpa pressure at sea level `p₀`, in hPa. Positive.
 * @property referenceAltitudeMeters altitude above sea level of the height zero of the
 * trajectory, in meters, in `(-1000, 40000)` so that the standard atmosphere formula holds.
 * @throws IllegalArgumentException if any value is not finite or is out of the stated range.
 */
class PressureErrorModel(
    val noiseStdHpa: Double = 0.01,
    val driftHpaPerHour: Double = 0.0,
    val stepHpa: Double = 0.0,
    val stepStartSeconds: Double = 0.0,
    val stepDurationSeconds: Double = 0.0,
    val sampleRateHz: Double = 5.0,
    val seaLevelPressureHpa: Double = PressureSimulator.STANDARD_SEA_LEVEL_PRESSURE_HPA,
    val referenceAltitudeMeters: Double = 0.0
) {
    init {
        require(noiseStdHpa.isFinite() && noiseStdHpa >= 0.0) {
            "noiseStdHpa must be finite and not negative"
        }
        require(driftHpaPerHour.isFinite()) { "driftHpaPerHour must be finite" }
        require(stepHpa.isFinite()) { "stepHpa must be finite" }
        require(stepStartSeconds.isFinite() && stepStartSeconds >= 0.0) {
            "stepStartSeconds must be finite and not negative"
        }
        require(stepDurationSeconds.isFinite() && stepDurationSeconds >= 0.0) {
            "stepDurationSeconds must be finite and not negative"
        }
        require(sampleRateHz in MIN_SAMPLE_RATE_HZ..MAX_SAMPLE_RATE_HZ) {
            "sampleRateHz must be in [$MIN_SAMPLE_RATE_HZ, $MAX_SAMPLE_RATE_HZ]"
        }
        require(seaLevelPressureHpa.isFinite() && seaLevelPressureHpa > 0.0) {
            "seaLevelPressureHpa must be finite and positive"
        }
        require(referenceAltitudeMeters > MIN_ALTITUDE_METERS &&
            referenceAltitudeMeters < MAX_ALTITUDE_METERS) {
            "referenceAltitudeMeters must be in ($MIN_ALTITUDE_METERS, $MAX_ALTITUDE_METERS)"
        }
    }

    /**
     * Gets the pressure offset (drift plus door or HVAC step) at time [t], without noise.
     *
     * @param t time in seconds from the start of the trajectory.
     * @return offset in hPa.
     */
    fun offsetAt(t: Double): Double {
        val drift = driftHpaPerHour * t / SECONDS_PER_HOUR
        val inStep = t >= stepStartSeconds &&
            (stepDurationSeconds == 0.0 || t < stepStartSeconds + stepDurationSeconds)
        return drift + if (inStep) stepHpa else 0.0
    }

    companion object {
        /** Lowest sample rate accepted, in Hz. */
        const val MIN_SAMPLE_RATE_HZ = 0.1

        /** Highest sample rate accepted, in Hz. */
        const val MAX_SAMPLE_RATE_HZ = 100.0

        /** Lowest altitude accepted, in meters (exclusive). */
        const val MIN_ALTITUDE_METERS = -1000.0

        /** Highest altitude accepted, in meters (exclusive). */
        const val MAX_ALTITUDE_METERS = 40000.0

        private const val SECONDS_PER_HOUR = 3600.0
    }
}

/**
 * One barometer sample produced by [PressureSimulator].
 *
 * @property timestampNs timestamp in nanoseconds, in the time base of the IMU samples of
 * [SensorStreamSimulator].
 * @property pressureHpa measured pressure, in hPa, with the errors of the model.
 * @property trueHeightMeters true height of the device at the sample, in meters (up coordinate
 * of the trajectory), for evaluation.
 * @property truePressureHpa pressure of the standard atmosphere at the true height, without any
 * error, in hPa, for evaluation.
 */
class SimulatedPressure(
    val timestampNs: Long,
    val pressureHpa: Double,
    val trueHeightMeters: Double,
    val truePressureHpa: Double
)

/**
 * Synthesises the pressure that a barometer on a device following an analytic [Trajectory] would
 * measure. It is a test-only fixture to evaluate a pressure-based floor change detector in
 * simulation.
 *
 * **Atmosphere.** The international standard atmosphere (troposphere) gives the pressure at the
 * altitude `H = referenceAltitude + up`:
 *
 * ```
 * p_atm(H) = p₀ (1 − L H / T₀)^(g M / (R L))     L = 0.0065 K/m, T₀ = 288.15 K, exponent 5.255
 * ```
 *
 * Its slope at sea level is `−p₀ · 5.255 · L / T₀ ≈ −0.12 hPa/m` (about 8.3 m per hPa), so a
 * floor of 3 m is a pressure change of about 0.36 hPa. The inverse is [heightFromPressure].
 *
 * **Times.** Samples are taken at `t_k = k / sampleRateHz` from `t = 0` while `t_k` does not pass
 * the duration of the trajectory, with timestamp `START_TIMESTAMP_NS + round(t_k · 1e9)`.
 *
 * **Randomness.** The noise is drawn from one `java.util.Random` seeded with the given seed, so
 * the result is deterministic.
 */
object PressureSimulator {

    /** Pressure at sea level of the standard atmosphere, in hPa. */
    const val STANDARD_SEA_LEVEL_PRESSURE_HPA = 1013.25

    /** Temperature lapse rate of the troposphere, in K/m. */
    private const val LAPSE_RATE_K_PER_M = 0.0065

    /** Temperature at sea level of the standard atmosphere, in K. */
    private const val SEA_LEVEL_TEMPERATURE_K = 288.15

    /** Exponent `g M / (R L)` of the barometric formula. */
    private const val EXPONENT = 5.255

    private const val NANOS_PER_SECOND = 1.0e9

    /** Tolerance, in samples, that keeps a duration of a whole number of samples. */
    private const val EPSILON = 1e-9

    /**
     * Gets the pressure of the standard atmosphere at a height.
     *
     * @param heightMeters height above the reference altitude of [model], in meters.
     * @param model model that gives the sea level pressure and the reference altitude.
     * @return pressure in hPa, without any error.
     */
    fun pressureAtHeight(heightMeters: Double, model: PressureErrorModel = PressureErrorModel()):
        Double {
        val altitude = model.referenceAltitudeMeters + heightMeters
        return model.seaLevelPressureHpa *
            (1.0 - LAPSE_RATE_K_PER_M * altitude / SEA_LEVEL_TEMPERATURE_K).pow(EXPONENT)
    }

    /**
     * Gets the height that corresponds to a pressure in the standard atmosphere: the inverse of
     * [pressureAtHeight].
     *
     * @param pressureHpa pressure in hPa. Positive.
     * @param model model that gives the sea level pressure and the reference altitude.
     * @return height above the reference altitude of [model], in meters.
     */
    fun heightFromPressure(
        pressureHpa: Double,
        model: PressureErrorModel = PressureErrorModel()
    ): Double {
        val altitude = SEA_LEVEL_TEMPERATURE_K / LAPSE_RATE_K_PER_M *
            (1.0 - (pressureHpa / model.seaLevelPressureHpa).pow(1.0 / EXPONENT))
        return altitude - model.referenceAltitudeMeters
    }

    /**
     * Simulates the barometer samples of a trajectory.
     *
     * @param trajectory ground truth trajectory; its up coordinate is the height.
     * @param model error model and sample rate.
     * @param seed seed of the noise.
     * @return samples ordered by time.
     */
    fun simulate(
        trajectory: Trajectory,
        model: PressureErrorModel = PressureErrorModel(),
        seed: Long = 1L
    ): List<SimulatedPressure> {
        val random = Random(seed)
        val period = 1.0 / model.sampleRateHz
        val count = floor(trajectory.durationSeconds / period + EPSILON).toInt() + 1
        val result = ArrayList<SimulatedPressure>(count)
        for (k in 0 until count) {
            val t = k * period
            val height = trajectory.truthAt(t).positionEnu[2]
            val truePressure = pressureAtHeight(height, model)
            val pressure = truePressure + model.offsetAt(t) +
                model.noiseStdHpa * random.nextGaussian()
            result.add(
                SimulatedPressure(
                    SensorStreamSimulator.START_TIMESTAMP_NS +
                        (t * NANOS_PER_SECOND).roundToLong(),
                    pressure, height, truePressure
                )
            )
        }
        return result
    }
}
