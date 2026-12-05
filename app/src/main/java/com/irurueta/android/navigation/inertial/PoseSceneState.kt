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

package com.irurueta.android.navigation.inertial

/**
 * Immutable snapshot of everything [PoseSceneRenderer] needs to draw one frame of the 6DoF scene.
 *
 * **Why a snapshot.** The pose is estimated on a sensor thread, published on the UI thread and
 * drawn on the GL thread. If the renderer read a matrix that another thread is updating in place,
 * a frame could combine part of the old rotation with part of the new one. Instead, the publishing
 * thread builds a new instance of this class for every pose and hands it over with
 * [PoseSceneRenderer.setState], which swaps a single reference atomically. A frame therefore sees
 * either the previous snapshot or the new one, never a mix.
 *
 * **Frames.** The scene is defined in the start frame of the pose estimator (the frame of the
 * device when the estimation started, z up, meters). [viewMatrix] is `V = D(ρ) · T⁻¹`, the inverse
 * of the device pose `T` (device to start frame) followed by the compensation of the display
 * rotation, as computed by [PoseViewTransform.viewMatrix]; it maps start-frame coordinates into
 * OpenGL eye coordinates (x right, y up, looking along -z). [cubeCenters] and [floorZ] are
 * expressed in the start frame, so they stay constant while only [viewMatrix] changes with the
 * pose: that is what keeps the cubes and the floor world-fixed.
 *
 * **Immutability contract.** The arrays are stored by reference, not copied, to avoid a second
 * allocation per pose. The creator must not modify them after constructing the snapshot, and
 * readers never do.
 *
 * @property viewMatrix 4x4 view matrix (start frame to eye frame), column-major as OpenGL expects
 * (`viewMatrix[4 * column + row]`). At least [SceneGeometry.MATRIX_SIZE] elements; only the first
 * [SceneGeometry.MATRIX_SIZE] are read.
 * @property cubeCenters centres of the cubes to draw, in the start frame, in meters, as
 * consecutive (x, y, z) triplets. Its size is a multiple of
 * [SceneGeometry.COORDINATES_PER_VERTEX]; it may be empty to draw only the floor.
 * @property floorZ height of the floor grid in the start frame, in meters (negative when the floor
 * is below the starting position of the device, for example `-SceneGeometry.FLOOR_DROP`).
 * @throws IllegalArgumentException if [viewMatrix] has fewer than [SceneGeometry.MATRIX_SIZE]
 * elements or the size of [cubeCenters] is not a multiple of
 * [SceneGeometry.COORDINATES_PER_VERTEX].
 */
internal class PoseSceneState(
    val viewMatrix: FloatArray,
    val cubeCenters: FloatArray,
    val floorZ: Float
) {

    init {
        require(viewMatrix.size >= SceneGeometry.MATRIX_SIZE) {
            "viewMatrix must have at least ${SceneGeometry.MATRIX_SIZE} elements, " +
                "but had ${viewMatrix.size}"
        }
        require(cubeCenters.size % SceneGeometry.COORDINATES_PER_VERTEX == 0) {
            "cubeCenters must hold (x, y, z) triplets, but had ${cubeCenters.size} elements"
        }
    }

    /**
     * Number of cubes described by [cubeCenters].
     */
    val cubeCount: Int
        get() = cubeCenters.size / SceneGeometry.COORDINATES_PER_VERTEX
}
