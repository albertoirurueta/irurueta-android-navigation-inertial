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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

/**
 * Activity of the person carrying the device, as decided by an [ActivityClassifier].
 *
 * Context-adaptive moding (Groves 16.1.10): the filter updates that make sense depend on the
 * activity. Zero-velocity updates are valid only while [AT_REST], pedestrian dead reckoning
 * updates only while [WALKING].
 */
enum class ActivityState {
    /** The device is not moving: zero-velocity updates may be applied. */
    AT_REST,

    /** The person is walking with a regular cadence: pedestrian updates may be applied. */
    WALKING,

    /** The device moves but not as a walking gait (for example, an augmented reality gesture). */
    HANDHELD_MOTION,

    /** There is not enough data yet to tell. */
    UNKNOWN
}
