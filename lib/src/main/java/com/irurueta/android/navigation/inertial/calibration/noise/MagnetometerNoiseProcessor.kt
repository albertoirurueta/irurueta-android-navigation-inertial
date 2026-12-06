/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.calibration.noise

import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.navigation.inertial.calibration.noise.AccumulatedMagneticFluxDensityTriadNoiseEstimator
import com.irurueta.units.MagneticFluxDensity
import com.irurueta.units.MagneticFluxDensityUnit

/**
 * Processes magnetometer noise.
 * This processor takes a given number of magnetometer measurements during a given duration of time
 * to estimate magnetometer measurements average, standard deviation and variance, as well as
 * average time interval between measurements.
 * To be able to measure magnetometer noise, device should remain static and away from changing
 * magnetic fields so that average magnetometer measurements are constant and their standard
 * deviations reflect actual sensor noise.
 * Measurements are converted from device ENU coordinates to local plane NED coordinates before
 * they are accumulated, so every x-y-z result refers to NED body coordinates, and values are
 * expressed in Teslas (T).
 * This processor does not access the sensor: it is fed with measurements and is the pure
 * algorithm used by [MagnetometerNoiseEstimator].
 *
 * @param maxSamples Maximum number of samples to take into account before completion. This is
 * only taken into account if using either [StopMode.MAX_SAMPLES_ONLY] or
 * [StopMode.MAX_SAMPLES_OR_DURATION].
 * @param maxDurationMillis Maximum duration expressed in milliseconds to take into account
 * before completion. This is only taken into account if using either
 * [StopMode.MAX_DURATION_ONLY] or [StopMode.MAX_SAMPLES_OR_DURATION].
 * @param stopMode Determines when this processor will consider its estimation completed.
 * @throws IllegalArgumentException when either [maxSamples] or [maxDurationMillis] is negative.
 * @see "Noise estimation" page (noise-estimation.adoc) of the documentation site.
 */
class MagnetometerNoiseProcessor(
    maxSamples: Int = DEFAULT_MAX_SAMPLES,
    maxDurationMillis: Long = DEFAULT_MAX_DURATION_MILLIS,
    stopMode: StopMode = StopMode.MAX_SAMPLES_OR_DURATION
) : AccumulatedTriadProcessor<MagnetometerNoiseProcessor,
        AccumulatedMagneticFluxDensityTriadNoiseEstimator, MagneticFluxDensityUnit,
        MagneticFluxDensity, MagneticFluxDensityTriad, MagnetometerSensorMeasurement>(
    maxSamples, maxDurationMillis, stopMode
) {
    /**
     * Measurement converted to NED system coordinates.
     */
    override val nedMeasurement = MagnetometerSensorMeasurement()

    /**
     * Triad containing samples converted from device ENU coordinates to local plane NED
     * coordinates.
     * This is reused for performance reasons.
     */
    override val triad = MagneticFluxDensityTriad()

    /**
     * Internal noise estimator of magnitude measurements.
     * This can be used to estimate statistics about a given measurement magnitude.
     */
    override val noiseEstimator = AccumulatedMagneticFluxDensityTriadNoiseEstimator()
}