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

import com.irurueta.algebra.Matrix

/**
 * Reusable transform from the map frame to the local NED frame of the filter:
 * `p_ned = rotation · p_map + translation`, with `p_map = (x, y, height)`. A covariance is taken
 * from the map to NED with `rotation · Σ · rotationᵀ`.
 *
 * [rotation] is a 3x3 [Matrix] of irurueta-algebra and not a `Rotation3D` of irurueta-geometry
 * or a `CoordinateTransformation` of irurueta-navigation, because it is not always a rotation:
 * with the image convention of the map ([MapFrame.yDown]) the map axes are left-handed and the
 * matrix is orthonormal with determinant -1 (a rotation followed by a reflection), which both
 * types reject (`Rotation3D.isValidRotationMatrix`); `CoordinateTransformation` also needs a
 * source and a destination `FrameType`, and there is none for a map. With a right-handed map the
 * matrix is a proper rotation and can be given to those types.
 *
 * @property rotation 3x3 orthonormal matrix whose columns are the map axes expressed in NED.
 * Identity by default. Do not resize it.
 * @property translation position of the map origin in NED, 3 entries, in meters. Zero by default.
 */
class ExternalFrameTransform {

    val rotation: Matrix = Matrix.identity(ROWS, ROWS)

    val translation: DoubleArray = DoubleArray(ROWS)

    /**
     * Copies another transform into this one, without allocating.
     *
     * @param other transform to copy.
     */
    fun copyFrom(other: ExternalFrameTransform) {
        rotation.copyFrom(other.rotation)
        other.translation.copyInto(translation)
    }

    private companion object {
        /**
         * Number of rows and columns of the matrix, and of components of the translation.
         */
        const val ROWS = 3
    }
}
