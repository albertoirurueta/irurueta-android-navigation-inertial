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
 * Current estimate of the range offset (systematic error) of one access point, filled by the pose filter.
 *
 * The measured range is modelled as `r = ‖p − a‖ + o + noise`. The estimate is the filter state `ô`, its
 * standard deviation is the square root of the diagonal of the offset covariance `Σ` (which the filter keeps
 * jointly with the 15 error states), and [numUpdates] counts the ranges applied to that access point. The
 * estimate is only as good as the observability of the geometry: with one access point at rest the offset
 * cannot be separated from the position; walking with turns, or access points on both sides, makes it
 * observable. When the access point holds no slot the values are zero and [active] is false. In simulation
 * 1.5 m of offset on one access point is estimated with 0.22 m rms after 60 s of walking (see the filter page).
 *
 * The class is mutable and reusable: a getter of the filter fills an instance owned by the caller, so nothing is
 * allocated per query.
 *
 * @property sourceId identifier of the access point.
 * @property profile profile of the ranges of the offset, 0 for the default one.
 * @property offsetMeters estimated offset, in meters; the measured range is the true distance plus the offset.
 * @property offsetStandardDeviation standard deviation of the estimate, in meters.
 * @property numUpdates number of range updates that have corrected the offset.
 * @property active true while the access point holds a slot of the offset states.
 */
class RangeOffsetEstimate {

    var sourceId: Int = 0
        private set

    var profile: Int = 0
        private set

    var offsetMeters: Double = 0.0
        private set

    var offsetStandardDeviation: Double = 0.0
        private set

    var numUpdates: Int = 0
        private set

    var active: Boolean = false
        private set

    /**
     * Sets all the values of the estimate.
     *
     * @param sourceId identifier of the access point.
     * @param offsetMeters estimated offset, in meters.
     * @param offsetStandardDeviation standard deviation of the estimate, in meters.
     * @param numUpdates number of updates applied.
     * @param active true while the access point holds a slot.
     * @param profile profile of the ranges of the offset, 0 by default.
     */
    fun set(
        sourceId: Int,
        offsetMeters: Double,
        offsetStandardDeviation: Double,
        numUpdates: Int,
        active: Boolean,
        profile: Int = 0
    ) {
        this.sourceId = sourceId
        this.profile = profile
        this.offsetMeters = offsetMeters
        this.offsetStandardDeviation = offsetStandardDeviation
        this.numUpdates = numUpdates
        this.active = active
    }

    /**
     * Copies all the values of another estimate into this one.
     *
     * @param other estimate to copy from.
     */
    fun copyFrom(other: RangeOffsetEstimate) {
        set(
            other.sourceId,
            other.offsetMeters,
            other.offsetStandardDeviation,
            other.numUpdates,
            other.active,
            other.profile
        )
    }
}
