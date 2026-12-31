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
 * Counts of the position fixes of one profile seen by the gate of the built-in updater (issue #115).
 *
 * It is a reusable result: the caller creates one instance and passes it to the pose processor or estimator, which
 * overwrites every property, so that reading the counts allocates nothing. The values can only be set inside the
 * library. An instance is not thread safe.
 *
 * Profiles are those of [PoseFilterSettings.positionFixProfiles], with 0 the default one. The counters have the meaning
 * of the global ones of the processor, restricted to the fixes of the profile.
 */
class PositionFixCounts {

    /**
     * Profile of the fixes that are counted, 0 for the default one.
     */
    var profile: Int = 0
        internal set

    /**
     * Number of fixes applied to the filter.
     */
    var applied: Int = 0
        internal set

    /**
     * Number of fixes skipped because they were closer than the minimum interval to the last applied one of their source.
     */
    var skipped: Int = 0
        internal set

    /**
     * Number of fixes dropped by the gate.
     */
    var rejected: Int = 0
        internal set

    /**
     * Number of fixes that failed the gate and were applied with an inflated noise
     * ([PositionFixGateAction.INFLATE]).
     */
    var inflated: Int = 0
        internal set

    /**
     * Number of re-initialisations of the position triggered by fixes of the profile.
     */
    var reinitialisations: Int = 0
        internal set
}
