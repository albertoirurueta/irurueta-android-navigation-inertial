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
 * Minimal reusable rigid transform from the local NED frame to the map frame:
 * `p_map = rotation · p_ned + translation`.
 *
 * @property rotation row-major 3x3 rotation matrix, 9 entries. Identity by default.
 * @property translation translation, 3 entries, in meters. Zero by default.
 */
class ExternalFrameTransform {

    val rotation: DoubleArray = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

    val translation: DoubleArray = DoubleArray(3)

    /**
     * Copies all the values of another transform into this one.
     *
     * @param other transform to copy from.
     */
    fun copyFrom(other: ExternalFrameTransform) {
        other.rotation.copyInto(rotation)
        other.translation.copyInto(translation)
    }
}
