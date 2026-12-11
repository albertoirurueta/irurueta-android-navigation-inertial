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

import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.InhomogeneousPoint3D
import com.irurueta.geometry.PinholeCamera
import com.irurueta.geometry.PinholeCameraIntrinsicParameters
import com.irurueta.geometry.Point3D
import com.irurueta.geometry.Quaternion
import kotlin.math.cos
import kotlin.math.sin

/**
 * Converts a 6DoF pose into the pinhole camera that both renderers of the 6DoF screen draw with,
 * and into the cube position that `CubeTextureView` / `CubeRenderer` (irurueta-android-gl-cube)
 * need to draw a cube that stays fixed in the world.
 *
 * The frames (world, device, eye) and the target view matrix `V = D(ρ) · T⁻¹` are the ones defined
 * in [PoseViewTransform]. This object only expresses that same matrix in the conventions of
 * irurueta-android-glutils, whose `CameraConverter` turns the camera into OpenGL matrices for the
 * scene ([PoseSceneRenderer]) and for the cube view alike.
 *
 * ## Convention of `CameraToOpenGlHelper.computeModelViewMatrix` (irurueta-android-glutils 1.2.0)
 *
 * For a pinhole camera `P = K · [Rc | -Rc · C]` with rotation `Rc` and centre `C`, the helper
 * starts from the identity, translates by `C` and then writes the **transpose** of `Rc` into the
 * upper-left 3x3 block, so the matrix it returns is
 *
 * ```
 * M = [ Rcᵀ | C ]
 *     [ 0   | 1 ]
 * ```
 *
 * This is not the world-to-camera matrix `[Rc | -Rc · C]` of that camera, but the matrix whose
 * rotation block is the inverse camera rotation and whose translation column is the camera centre
 * itself. It is a different convention, not a loss of generality: any rigid view matrix
 * `V = [Rv | tv]` is obtained exactly by choosing
 *
 * ```
 * Rc = Rvᵀ        C = tv
 * ```
 *
 * ## Camera for a pose
 *
 * With the pose `T = [R | t]` (device to world) and the display rotation `ρ`, the target is
 * `V = D(ρ) · T⁻¹ = [Rz(-ρ) · Rᵀ | -Rz(-ρ) · Rᵀ · t]`. Substituting above:
 *
 * ```
 * Rc = (Rz(-ρ) · Rᵀ)ᵀ = R · Rz(ρ)          (quaternion: q_c = q ⊗ q_z(ρ))
 * C  = -Rz(-ρ) · Rᵀ · t = -Rcᵀ · t
 * ```
 *
 * Hence the camera handed to the cube view has, as its rotation, the pose rotation followed on the
 * right by the display rotation about z and, as its "centre", the device position negated and
 * expressed in the (display-rotated) device frame. Neither is the physical rotation or centre of
 * the device camera; they are the values that make the helper return `V`.
 *
 * ## Cube position
 *
 * `CubeRenderer.onDrawFrame` builds its model matrix by translating by **minus** `cubePosition`
 * and then writing `cubeRotation` into the 3x3 block, so the cube centre is drawn at
 * `V · (-cubePosition)`. To draw the cube at a world anchor `a`, `cubePosition` must be `-a`.
 */
internal object PoseCamera {

    /**
     * Number of coordinates of a 3D point stored in an array.
     */
    private const val POINT_SIZE = 3

    /**
     * Divisor to obtain the centre of a view from its size.
     */
    private const val HALF = 2.0

    /**
     * Creates the pinhole camera that makes `CubeRenderer` draw the scene as seen from a pose.
     *
     * The returned camera is such that `CameraToOpenGlHelper.computeModelViewMatrix(camera)`
     * equals `PoseViewTransform.viewMatrix(pose, displayRotationRadians, ...)`: its rotation is
     * `Rc = R · Rz(ρ)` and its centre is `C = -Rcᵀ · t`, where `[R | t]` is the pose and `ρ` the
     * display rotation (see the derivation in the documentation of this object).
     *
     * The intrinsic parameters describe a camera with square pixels, no skew, the vertical field
     * of view [SceneGeometry.FOV_Y_DEGREES] and the principal point at the centre of the view:
     *
     * ```
     *     | f  0  width / 2  |
     * K = | 0  f  height / 2 |        f = (height / 2) / tan(fovY / 2)
     *     | 0  0  1          |
     * ```
     *
     * A new camera is created on every call, because the cube view keeps the instance it is
     * given. The pose is not modified.
     *
     * @param pose pose of the device: rotation from device to world coordinates and position of
     * the device in the world, in meters.
     * @param displayRotationRadians rotation of the display content with respect to its natural
     * orientation, counter-clockwise, in radians (0, π/2, π or 3π/2 for the four values of
     * `Display.getRotation()`).
     * @param width width of the view, in pixels. Must be positive.
     * @param height height of the view, in pixels. Must be positive.
     * @return a new camera for the cube view.
     * @throws IllegalArgumentException if [width] or [height] is not positive.
     */
    fun createCamera(
        pose: EuclideanTransformation3D,
        displayRotationRadians: Double,
        width: Int,
        height: Int
    ): PinholeCamera {
        require(width > 0) { "width must be positive: $width" }
        require(height > 0) { "height must be positive: $height" }

        val focalLength =
            SceneGeometry.focalLengthPixels(SceneGeometry.FOV_Y_DEGREES.toDouble(), height)
        val intrinsics = PinholeCameraIntrinsicParameters(
            focalLength,
            focalLength,
            width / HALF,
            height / HALF,
            0.0
        )

        // normalized pose rotation q (device to world)
        val q = Quaternion()
        pose.rotation.toQuaternion(q)
        q.normalize()

        // q_c = q ⊗ q_z(ρ), with q_z(ρ) = (cos(ρ/2), 0, 0, sin(ρ/2)), expanded by hand so that
        // the result does not depend on the operand order of a library call
        val halfAngle = displayRotationRadians / HALF
        val cz = cos(halfAngle)
        val sz = sin(halfAngle)
        val rotation = Quaternion(
            q.a * cz - q.d * sz,
            q.b * cz + q.c * sz,
            q.c * cz - q.b * sz,
            q.d * cz + q.a * sz
        )

        // C = -Rcᵀ · t. Matrix buffers are stored column-wise, so the columns of Rc (the rows of
        // Rcᵀ) are consecutive triplets of the buffer.
        val r = rotation.asInhomogeneousMatrix().buffer
        val tx = pose.translationX
        val ty = pose.translationY
        val tz = pose.translationZ
        val center = InhomogeneousPoint3D(
            -(r[0] * tx + r[1] * ty + r[2] * tz),
            -(r[3] * tx + r[4] * ty + r[5] * tz),
            -(r[6] * tx + r[7] * ty + r[8] * tz)
        )

        return PinholeCamera(intrinsics, rotation, center)
    }

    /**
     * Converts a world anchor into the `cubePosition` that makes `CubeRenderer` draw the cube
     * there.
     *
     * `CubeRenderer` translates its model by `-cubePosition`, so the value returned is **minus**
     * the anchor: `cubePosition = -a` gives the model translation `+a`, and the cube centre is
     * drawn at `V · a`.
     *
     * @param anchor world point where the cube must stay, in meters; at least 3 elements, of which
     * the first three are used (for example the result of [PoseViewTransform.pointInFront]). It is
     * not modified.
     * @return a new point holding minus the anchor.
     * @throws IllegalArgumentException if [anchor] has fewer than 3 elements.
     */
    fun cubePosition(anchor: DoubleArray): Point3D {
        require(anchor.size >= POINT_SIZE) { "anchor must have at least $POINT_SIZE elements" }

        return InhomogeneousPoint3D(-anchor[0], -anchor[1], -anchor[2])
    }
}
