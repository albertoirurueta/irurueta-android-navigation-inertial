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
 * State of the heading aiding of the 6DoF pose, that is, of the estimation of the transform
 * between the local frame of the start and the map frame (a translation and a yaw) and of the
 * correction of the heading with absolute position fixes. Configured by [HeadingAidingSettings].
 *
 * The transitions are `UNALIGNED → ALIGNED` when the alignment becomes available,
 * `ALIGNED → LOST` after [HeadingAidingSettings.aidingTimeoutSeconds] without an accepted
 * position fix, and `LOST → ALIGNED` with the next accepted position fix. A reset returns to
 * [UNALIGNED] (or to the initial state that the settings define).
 */
enum class HeadingAidingState {
    /**
     * The transform between the local frame and the map frame is not known yet. This is also the
     * state reported when the heading aiding is off. Position fixes are not used to correct the
     * pose: they are buffered, together with the inertial position at their times, for the coarse
     * initialisation of the alignment, and the heading remains a consider state that nothing
     * corrects.
     */
    UNALIGNED,

    /**
     * The alignment is known (estimated by the coarse initialisation, given by the caller or
     * taken from the magnetic heading) and its remaining error is part of the filter covariance.
     * Position fixes correct the position, the velocity and also the heading, which is observable
     * while the device moves.
     */
    ALIGNED,

    /**
     * The alignment was known, but no position fix has been accepted for
     * [HeadingAidingSettings.aidingTimeoutSeconds]. The alignment is kept, the heading is again a
     * consider state that is not corrected and whose variance grows, and the heading drift is no
     * longer removed. The next accepted position fix returns to [ALIGNED].
     */
    LOST
}
