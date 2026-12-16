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
 * State of the floor (constant height) constraint of a [LocalPoseProcessor], see
 * [PoseFilterSettings.floorConstraintEnabled].
 */
enum class FloorConstraintState {
    /**
     * The constraint is not in use: it is disabled, the processor has no filter, or no sample has
     * been processed yet since the last reset, so there is no reference height.
     */
    INACTIVE,

    /**
     * The constraint has a reference height and is applied on the samples where the device is not
     * stationary (while stationary the zero updates already hold the position).
     */
    ACTIVE,

    /**
     * A sustained vertical motion (stairs, ramp, escalator, lift) was detected or the caller
     * reported a floor change: the constraint is not applied until the vertical velocity has been
     * quiet for [PoseFilterSettings.floorChangeSettleSeconds].
     */
    SUSPENDED
}
