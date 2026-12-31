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

package com.irurueta.android.navigation.inertial.processors.external

/**
 * Result of processing one external measurement, reused and filled in place by the processor
 * so that nothing is allocated per measurement.
 *
 * @property kind kind of the processed measurement.
 * @property sourceId identifier of the source of the measurement.
 * @property timestampNs time of the measurement, in nanoseconds.
 * @property status outcome of the processing.
 * @property latencySeconds difference between the latest inertial sample time and the
 * measurement time, in seconds.
 * @property innovation innovation (measurement minus prediction) in the NED frame; only the
 * first [innovationSize] entries are valid.
 * @property innovationSize number of valid entries of [innovation].
 * @property normalisedInnovationSquared squared normalised innovation, `NaN` when no filter is
 * available to compute it.
 * @property updateApplied true if the updater corrected the state.
 * @property profile profile of the processed measurement ([RangeMeasurement.profile], [PositionFixMeasurement.profile]
 * or [GlobalPositionFixMeasurement.profile]), a number chosen by the caller that tells apart kinds of measurement of
 * one `sourceId`; 0 for a measurement of the default profile.
 */
class ExternalMeasurementResult {

    var kind: ExternalMeasurementKind = ExternalMeasurementKind.POSITION_FIX
        private set

    var sourceId: Int = 0
        private set

    var timestampNs: Long = 0L
        private set

    var status: MeasurementStatus = MeasurementStatus.REJECTED_NOT_READY
        private set

    var latencySeconds: Double = 0.0
        private set

    val innovation: DoubleArray = DoubleArray(INNOVATION_SIZE)

    var innovationSize: Int = 0
        private set

    var normalisedInnovationSquared: Double = Double.NaN
        private set

    var updateApplied: Boolean = false
        private set

    var profile: Int = 0
        private set

    /**
     * Fills the result in place, without allocating.
     *
     * @param kind kind of the processed measurement.
     * @param sourceId identifier of the source.
     * @param timestampNs time of the measurement, in nanoseconds.
     * @param status outcome of the processing.
     * @param latencySeconds latency of the measurement, in seconds.
     * @param innovationSize number of valid entries of [innovation], 0 to 3.
     * @param normalisedInnovationSquared squared normalised innovation, `NaN` if not available.
     * @param updateApplied true if the state was corrected.
     * @param profile profile of the range or position fix, 0 for the default one.
     * @throws IllegalArgumentException if [innovationSize] is not between 0 and 3.
     */
    fun set(
        kind: ExternalMeasurementKind,
        sourceId: Int,
        timestampNs: Long,
        status: MeasurementStatus,
        latencySeconds: Double,
        innovationSize: Int = 0,
        normalisedInnovationSquared: Double = Double.NaN,
        updateApplied: Boolean = false,
        profile: Int = 0
    ) {
        require(innovationSize in 0..INNOVATION_SIZE) {
            "innovationSize must be between 0 and $INNOVATION_SIZE, but was $innovationSize"
        }
        this.kind = kind
        this.sourceId = sourceId
        this.timestampNs = timestampNs
        this.status = status
        this.latencySeconds = latencySeconds
        this.innovationSize = innovationSize
        this.normalisedInnovationSquared = normalisedInnovationSquared
        this.updateApplied = updateApplied
        this.profile = profile
    }

    /**
     * Copies all the values of another result into this one.
     *
     * @param other result to copy from.
     */
    fun copyFrom(other: ExternalMeasurementResult) {
        kind = other.kind
        sourceId = other.sourceId
        timestampNs = other.timestampNs
        status = other.status
        latencySeconds = other.latencySeconds
        innovationSize = other.innovationSize
        normalisedInnovationSquared = other.normalisedInnovationSquared
        updateApplied = other.updateApplied
        profile = other.profile
        other.innovation.copyInto(innovation)
    }

    companion object {
        /**
         * Capacity of [innovation].
         */
        const val INNOVATION_SIZE = 3
    }
}
