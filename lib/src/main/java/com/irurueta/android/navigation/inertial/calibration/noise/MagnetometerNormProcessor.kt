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
import com.irurueta.navigation.inertial.calibration.noise.AccumulatedMagneticFluxDensityMeasurementNoiseEstimator
import com.irurueta.units.MagneticFluxDensity
import com.irurueta.units.MagneticFluxDensityConverter
import com.irurueta.units.MagneticFluxDensityUnit

/**
 * Estimates magnetometer norm.
 * This processor takes a given number of measurements during a given duration of time
 * to estimate magnetometer norm average, standard deviation and variance, as well as average time
 * interval between measurements.
 * For best accuracy of estimated results, device should remain static while data is being
 * processed. In such case, average magnetometer norm should match expected Earth magnetic field
 * norm at current location.
 *
 * @param maxSamples Maximum number of samples to take into account before completion. This is
 * only taken into account if using either [StopMode.MAX_SAMPLES_ONLY] or
 * [StopMode.MAX_SAMPLES_OR_DURATION].
 * @param maxDurationMillis Maximum duration expressed in milliseconds to take into account
 * before completion. This is only taken into account if using either [StopMode.MAX_DURATION_ONLY] or
 * [StopMode.MAX_SAMPLES_OR_DURATION].
 * @param stopMode Determines when this processor will consider its estimation completed.
 * @see "Noise estimation" page (noise-estimation.adoc) of the documentation site.
 */
class MagnetometerNormProcessor(
    maxSamples: Int = DEFAULT_MAX_SAMPLES,
    maxDurationMillis: Long = DEFAULT_MAX_DURATION_MILLIS,
    stopMode: StopMode = StopMode.MAX_SAMPLES_OR_DURATION
) : AccumulatedMeasurementProcessor<MagnetometerNormProcessor,
        AccumulatedMagneticFluxDensityMeasurementNoiseEstimator, MagneticFluxDensityUnit,
        MagneticFluxDensity, MagnetometerSensorMeasurement>(
    maxSamples,
    maxDurationMillis,
    stopMode
) {

    /**
     * Internal noise estimator of magnetic flux density magnitude measurements.
     * This can be used to estimate statistics about a given measurement magnitude.
     */
    override val noiseEstimator = AccumulatedMagneticFluxDensityMeasurementNoiseEstimator()

    /**
     * Processes a new measurement.
     * Measurement is converted from micro-tesla to tesla before processing.
     *
     * @param measurement new measurement to be processed.
     * @return true if processed measurement was taken into account, false otherwise.
     */
    override fun process(measurement: MagnetometerSensorMeasurement): Boolean {
        // convert norm from micro-tesla to tesla
        val norm = measurement.toNorm()
        val normT = MagneticFluxDensityConverter.microTeslaToTesla(norm)
        return handleMeasurement(normT, measurement.timestamp)
    }
}