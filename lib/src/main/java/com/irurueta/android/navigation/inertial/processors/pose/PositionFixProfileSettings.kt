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
 * Overrides of the position fix settings of [PoseFilterSettings] for the fixes of one profile (issue #115).
 *
 * A profile marks the kind of source of a fix, independently of the technology: the fixes of profile 0 (the default)
 * use the values of [PoseFilterSettings]; the fixes of profile `k >= 1` use the values of the `k`-th element of
 * [PoseFilterSettings.positionFixProfiles] where it overrides one, and the default ones elsewhere. For example, fixes
 * of a satellite receiver and fixes computed indoors have different error correlation and different rates, and need
 * their own noise inflation, gate and minimum interval.
 *
 * Each property is `null` to inherit the value of [PoseFilterSettings] (so an element with every property `null` is the
 * default profile). The class is a value, created at configuration time; the filter reads it by index and allocates
 * nothing per sample.
 *
 * @property positionFixGateConfidence overrides [PoseFilterSettings.positionFixGateConfidence] (strictly between 0
 * and 1).
 * @property positionFixGateAction overrides [PoseFilterSettings.positionFixGateAction].
 * @property positionFixReinitialisationCount overrides [PoseFilterSettings.positionFixReinitialisationCount] (not
 * negative; 0 disables the re-initialisation for this profile).
 * @property positionFixNoiseInflation overrides [PoseFilterSettings.positionFixNoiseInflation] (finite, at least 1).
 * @property minPositionFixIntervalSeconds overrides [PoseFilterSettings.minPositionFixIntervalSeconds] (finite, not
 * negative, in seconds).
 * @throws IllegalArgumentException if a value is out of its range.
 */
data class PositionFixProfileSettings(
    val positionFixGateConfidence: Double? = null,
    val positionFixGateAction: PositionFixGateAction? = null,
    val positionFixReinitialisationCount: Int? = null,
    val positionFixNoiseInflation: Double? = null,
    val minPositionFixIntervalSeconds: Double? = null
) {
    init {
        require(
            positionFixGateConfidence == null ||
                    (positionFixGateConfidence > 0.0 && positionFixGateConfidence < 1.0)
        ) {
            "positionFixGateConfidence must be in (0, 1), but was $positionFixGateConfidence"
        }
        require(positionFixReinitialisationCount == null || positionFixReinitialisationCount >= 0) {
            "positionFixReinitialisationCount must not be negative, but was $positionFixReinitialisationCount"
        }
        require(
            positionFixNoiseInflation == null ||
                    (positionFixNoiseInflation.isFinite() && positionFixNoiseInflation >= 1.0)
        ) {
            "positionFixNoiseInflation must be finite and at least 1, but was $positionFixNoiseInflation"
        }
        require(
            minPositionFixIntervalSeconds == null ||
                    (minPositionFixIntervalSeconds.isFinite() && minPositionFixIntervalSeconds >= 0.0)
        ) {
            "minPositionFixIntervalSeconds must be finite and not negative, but was " +
                    "$minPositionFixIntervalSeconds"
        }
    }
}
