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

import com.irurueta.geometry.PinholeCamera

/**
 * Snapshot of everything [PoseSceneRenderer] needs to draw one frame of the 6DoF scene.
 *
 * **Why a snapshot.** The pose is estimated on a sensor thread, published on the UI thread and
 * drawn on the GL thread. If the renderer read a camera or a matrix that another thread is
 * updating in place, a frame could combine part of the old rotation with part of the new one.
 * Instead, the publishing thread builds a new instance of this class, with a new camera, for every
 * pose and hands it over with [PoseSceneRenderer.setState], which swaps a single reference
 * atomically. A frame therefore sees either the previous snapshot or the new one, never a mix.
 *
 * **Frames.** The scene is defined in the start frame of the pose estimator (the frame of the
 * device when the estimation started, z up, meters). [camera] is the pinhole camera of
 * [PoseCamera.createCamera] for the device pose `T` and the display rotation: the one from which
 * `CameraConverter` (irurueta-android-glutils) obtains the view matrix `V = D(ρ) · T⁻¹` and the
 * projection. [cubeCenters] and [floorZ] are expressed in the start frame, so they stay constant
 * while only [camera] changes with the pose: that is what keeps the cubes and the floor
 * world-fixed.
 *
 * **Ownership contract.** Nothing is copied, to avoid more allocations per pose. The creator must
 * not touch the camera or the array after constructing the snapshot. From then on the camera
 * belongs to the GL thread: `CameraConverter` normalizes and decomposes the camera it is given,
 * which modifies its internal state, and that only happens on the GL thread.
 *
 * @property camera pinhole camera of the device pose, with the intrinsic parameters of the surface
 * it is drawn on (see [PoseCamera.createCamera]).
 * @property cubeCenters centres of the cubes to draw, in the start frame, in meters, as
 * consecutive (x, y, z) triplets. Its size is a multiple of
 * [SceneGeometry.COORDINATES_PER_VERTEX]; it may be empty to draw only the floor.
 * @property floorZ height of the floor grid in the start frame, in meters (negative when the floor
 * is below the starting position of the device, for example `-SceneGeometry.FLOOR_DROP`).
 * @throws IllegalArgumentException if the size of [cubeCenters] is not a multiple of
 * [SceneGeometry.COORDINATES_PER_VERTEX].
 */
internal class PoseSceneState(
    val camera: PinholeCamera,
    val cubeCenters: FloatArray,
    val floorZ: Float
) {

    init {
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
