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

/**
 * Outcome of running an attitude processor over a simulated (or replayed) stream.
 *
 * One entry exists for every sample for which the processor produced an attitude. All attitudes
 * are device-to-ENU quaternions, so [estimated] and [truth] are directly comparable.
 *
 * @property timestampsNs timestamps (ns) of the samples that produced an estimate.
 * @property estimated estimated attitudes, device to ENU.
 * @property truth ground truth attitudes at the same instants, device to ENU.
 * @property errorsRad attitude error angle (rad) between [estimated] and [truth] for each entry,
 * see [Metrics.attitudeErrorRad].
 */
class AttitudeRunResult(
    val timestampsNs: LongArray,
    val estimated: List<Quaternion>,
    val truth: List<Quaternion>,
    val errorsRad: DoubleArray
) {
    init {
        require(estimated.size == timestampsNs.size)
        require(truth.size == timestampsNs.size)
        require(errorsRad.size == timestampsNs.size)
    }

    /**
     * Number of samples that produced an estimate.
     */
    val size: Int
        get() = errorsRad.size

    /**
     * Root mean square attitude error.
     *
     * @return RMSE in radians.
     */
    fun rmse() = Metrics.rmse(errorsRad)

    /**
     * Maximum attitude error.
     *
     * @return maximum error in radians.
     */
    fun max() = Metrics.maxError(errorsRad)

    /**
     * Time until the error stays below a threshold.
     *
     * @param thresholdRad error threshold in radians.
     * @param holdSeconds time the error must remain below the threshold.
     * @return seconds from the first estimate until convergence, or null if it never converges.
     */
    fun convergenceTime(thresholdRad: Double, holdSeconds: Double = DEFAULT_HOLD_SECONDS) =
        Metrics.convergenceTimeSeconds(errorsRad, timestampsNs, thresholdRad, holdSeconds)

    /**
     * Noise of the attitude error, meaningful when the truth is static (device at rest).
     *
     * @return standard deviation of the error in radians.
     */
    fun restNoise() = Metrics.noiseAtRest(errorsRad)

    companion object {
        /**
         * Default time the error must remain below the threshold to be considered converged.
         */
        const val DEFAULT_HOLD_SECONDS = 1.0
    }
}
