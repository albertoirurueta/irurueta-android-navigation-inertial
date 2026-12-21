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
package com.irurueta.android.navigation.inertial.processors.pose

/**
 * Overrides of the range settings of [PoseFilterSettings] for the ranges of one profile (issue #93).
 *
 * A profile marks how a range was obtained, independently of the technology: the ranges of profile 0 (the default,
 * [com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement.profile]) use the values of
 * [PoseFilterSettings]; the ranges of profile `k >= 1` use the values of the `k`-th element of
 * [PoseFilterSettings.rangeProfiles] where it overrides one, and the default ones elsewhere. For example, a range
 * converted by the caller from a received power has a larger and non-Gaussian error than a Wi-Fi RTT range and needs
 * its own noise inflation and gate, with the same located point and the same `sourceId`.
 *
 * Each property is `null` to inherit the value of [PoseFilterSettings] (so an element with every property `null` is the
 * default profile). The class is a value, created at configuration time; the filter reads it by index and allocates
 * nothing per sample.
 *
 * @property rangeNoiseInflation overrides [PoseFilterSettings.rangeNoiseInflation] (finite, at least 1).
 * @property positiveRangeInnovationInflation overrides [PoseFilterSettings.positiveRangeInnovationInflation] (finite,
 * at least 1).
 * @property rangeGateConfidence overrides [PoseFilterSettings.rangeGateConfidence] (strictly between 0 and 1).
 * @property rangeOffsetModel overrides [PoseFilterSettings.rangeOffsetModel]: with [RangeOffsetModel.NONE] the offset
 * of the ranges of this profile is not estimated; otherwise it is estimated in a state of its own (keyed by the
 * `sourceId` and the profile) with that dynamics, which are applied per state. The other offset parameters (initial
 * standard deviation, process noise, time constant, number of slots) are shared.
 * @property countsForReinitialisation whether a range of this profile that the gate drops counts for the
 * re-initialisation of the filter ([PoseFilterSettings.rangeReinitialisationCount]). `false` is for ranges with
 * heavy-tailed errors (for example converted from a received power): their rejections say little about the state, and
 * with more precise ranges of another profile tracking well they must not make the covariance large again. `null`
 * inherits `true`, the behaviour of the default profile.
 * @throws IllegalArgumentException if a value is out of its range.
 */
data class RangeProfileSettings(
    val rangeNoiseInflation: Double? = null,
    val positiveRangeInnovationInflation: Double? = null,
    val rangeGateConfidence: Double? = null,
    val rangeOffsetModel: RangeOffsetModel? = null,
    val countsForReinitialisation: Boolean? = null
) {
    init {
        require(rangeNoiseInflation == null || (rangeNoiseInflation.isFinite() && rangeNoiseInflation >= 1.0)) {
            "rangeNoiseInflation must be finite and at least 1, but was $rangeNoiseInflation"
        }
        require(
            positiveRangeInnovationInflation == null ||
                    (positiveRangeInnovationInflation.isFinite() && positiveRangeInnovationInflation >= 1.0)
        ) {
            "positiveRangeInnovationInflation must be finite and at least 1, but was " +
                    "$positiveRangeInnovationInflation"
        }
        require(rangeGateConfidence == null || (rangeGateConfidence > 0.0 && rangeGateConfidence < 1.0)) {
            "rangeGateConfidence must be in (0, 1), but was $rangeGateConfidence"
        }
    }
}
