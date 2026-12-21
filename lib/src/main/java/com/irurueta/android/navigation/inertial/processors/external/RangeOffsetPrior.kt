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
 * Prior knowledge of the range offset (systematic error) of one access point, for example from an offset
 * calibration made by a Wi-Fi library. It is used to initialise the offset state of that access point.
 *
 * The measured range is modelled as `r = ‖p − a‖ + o + noise`; the prior is the initial value `ô(0)` and the
 * standard deviation `σ_o` (variance `σ_o²` on the diagonal of the offset covariance, uncorrelated with the
 * other states) of the offset `o`. A tight standard deviation makes the offset behave as a calibrated value; a
 * wide one (the default of the filter without prior is `PoseFilterSettings.rangeOffsetInitialSd`) lets the
 * filter learn it. A prior only has effect when `PoseFilterSettings.rangeOffsetModel` is not `NONE`, survives a
 * reset of the processor, and a bounded number of them is kept (`RangeOffsetStates.MAX_PRIORS`). The offset of
 * an access point is unobservable at rest with a single access point, so a prior is the way to supply it.
 *
 * The class is mutable and reusable; nothing is allocated by [set] or [copyFrom]. It has no dependency on any
 * Wi-Fi type: the caller keeps a stable integer [sourceId] per access point, the same used in
 * [RangeMeasurement.sourceId].
 *
 * @property sourceId identifier of the access point.
 * @property profile profile of the ranges of the offset ([RangeMeasurement.profile]): an access point has one offset per
 * profile. Default 0.
 * @property offsetMeters initial offset, in meters; the measured range is the true distance plus the offset.
 * @property offsetStandardDeviation standard deviation of [offsetMeters], in meters, strictly positive.
 */
class RangeOffsetPrior {

    var sourceId: Int = 0
        private set

    var profile: Int = 0
        private set

    var offsetMeters: Double = 0.0
        private set

    var offsetStandardDeviation: Double = 1.0
        private set

    /**
     * Sets all the values of the prior.
     *
     * @param sourceId identifier of the access point.
     * @param offsetMeters initial offset, in meters.
     * @param offsetStandardDeviation standard deviation of the offset, in meters.
     * @param profile profile of the ranges of the offset, 0 by default.
     */
    fun set(sourceId: Int, offsetMeters: Double, offsetStandardDeviation: Double, profile: Int = 0) {
        this.sourceId = sourceId
        this.profile = profile
        this.offsetMeters = offsetMeters
        this.offsetStandardDeviation = offsetStandardDeviation
    }

    /**
     * Copies all the values of another prior into this one.
     *
     * @param other prior to copy from.
     */
    fun copyFrom(other: RangeOffsetPrior) {
        sourceId = other.sourceId
        profile = other.profile
        offsetMeters = other.offsetMeters
        offsetStandardDeviation = other.offsetStandardDeviation
    }

    /**
     * Checks that the offset is finite and the standard deviation is finite and positive.
     *
     * @return true if the prior can be used.
     */
    fun isValid(): Boolean =
        profile >= 0 && offsetMeters.isFinite() && offsetStandardDeviation.isFinite() && offsetStandardDeviation > 0.0
}
