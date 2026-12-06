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
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Converts a 6DoF pose into the matrices and points needed to draw a world-fixed OpenGL scene.
 *
 * ## Frames
 *
 * - **World (start) frame.** The frame in which the pose estimator reports its result: the frame
 *   of the device when the estimation started (or a leveled frame with z up). The scene is defined
 *   in this frame, in meters.
 * - **Device frame.** The Android sensor frame: x to the right of the screen, y to the top of the
 *   screen and z out of the screen towards the user, for the natural orientation of the display.
 * - **Eye frame.** The OpenGL camera frame: x right, y up, and the camera looks along -z.
 *
 * With the display in its natural orientation the device axes *are* the eye axes: what is in front
 * of the user holding the phone lies on the device -z axis, which is where the OpenGL camera
 * looks. Hence no fixed axis swap is needed, and only the rotation of the display content
 * (portrait / landscape) has to be compensated.
 *
 * ## Equations
 *
 * A pose is the Euclidean transformation `T = [R | t]` that maps device coordinates into world
 * coordinates, `p_world = R · p_device + t`, where `R` is the device-to-world rotation and `t` the
 * position of the device in the world. The OpenGL view matrix maps world into eye coordinates, so
 * it is the inverse of the pose:
 *
 * ```
 * T⁻¹ = [Rᵀ | -Rᵀ·t]        p_device = Rᵀ · (p_world - t)
 * ```
 *
 * When the display content is rotated by an angle `ρ` (counter-clockwise, as reported by
 * `Display.getRotation()`), the screen axes are the device axes rotated by `ρ` about z, so the
 * coordinates must additionally be rotated by `-ρ` about the eye z axis:
 *
 * ```
 *                  |  cos ρ   sin ρ   0   0 |
 * D(ρ) = Rz(-ρ) =  | -sin ρ   cos ρ   0   0 |        V = D(ρ) · T⁻¹
 *                  |    0       0     1   0 |
 *                  |    0       0     0   1 |
 * ```
 *
 * A world-fixed point `p` is then drawn at `V · p`, which changes with the pose exactly so that
 * the point seems to stay where it is while the device rotates and translates.
 *
 * ## Allocation
 *
 * All functions write into caller-provided results and do not allocate when the rotations of the
 * transformations are [Quaternion]s (as the ones reported by the pose estimator are). For any other
 * [Rotation3D] implementation a per-thread scratch quaternion is used, which is allocated once per
 * thread. Functions are safe to call from several threads (e.g. the GL thread and the UI thread)
 * as long as each thread uses its own result instances.
 */
internal object PoseViewTransform {

    /**
     * Number of elements of a 4x4 OpenGL matrix.
     */
    const val MATRIX_SIZE = 16

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    const val POINT_SIZE = 3

    /**
     * Per-thread quaternion used to convert rotations that are not already a [Quaternion].
     */
    private val scratch = ThreadLocal.withInitial { Quaternion() }

    /**
     * Computes the OpenGL view matrix `V = D(ρ) · T⁻¹` of a pose.
     *
     * With `R` the device-to-world rotation and `t` the translation of [pose], the rotation block
     * of `T⁻¹` is `Rᵀ` and its translation is `-Rᵀ·t`. A rotation of `-ρ` about the eye z axis is
     * then applied on the left to compensate the rotation of the display content. The world frame
     * is the start frame of the estimator, and the result maps world coordinates (meters) into eye
     * coordinates (x right, y up, looking along -z).
     *
     * The rotation of the pose does not need to be normalized: it is normalized internally.
     *
     * @param pose pose of the device: rotation from device to world frame and position of the
     * device in the world frame, in meters. It is not modified.
     * @param displayRotationRadians counter-clockwise rotation `ρ` of the display content from its
     * natural orientation, in radians (0, π/2, π or 3π/2 for `Surface.ROTATION_0`, `_90`, `_180`
     * and `_270`).
     * @param result array of at least [MATRIX_SIZE] elements where the 4x4 view matrix is stored
     * in column-major order, as expected by OpenGL (`result[4 * column + row]`).
     * @throws IllegalArgumentException if [result] has less than [MATRIX_SIZE] elements.
     */
    fun viewMatrix(
        pose: EuclideanTransformation3D,
        displayRotationRadians: Double,
        result: FloatArray
    ) {
        require(result.size >= MATRIX_SIZE) { "result must have at least $MATRIX_SIZE elements" }

        val q = quaternionOf(pose.rotation)
        val a = q.a
        val b = q.b
        val c = q.c
        val d = q.d
        // 2 / |q|², so that the rotation matrix is orthonormal even if q is not a unit quaternion
        val s = 2.0 / (a * a + b * b + c * c + d * d)

        // device-to-world rotation R (Hamilton quaternion, a is the scalar part)
        val r00 = 1.0 - s * (c * c + d * d)
        val r01 = s * (b * c - a * d)
        val r02 = s * (b * d + a * c)
        val r10 = s * (b * c + a * d)
        val r11 = 1.0 - s * (b * b + d * d)
        val r12 = s * (c * d - a * b)
        val r20 = s * (b * d - a * c)
        val r21 = s * (c * d + a * b)
        val r22 = 1.0 - s * (b * b + c * c)

        val tx = pose.translationX
        val ty = pose.translationY
        val tz = pose.translationZ

        // T⁻¹: rows of Rᵀ are the columns of R, translation is -Rᵀ·t
        val ix = -(r00 * tx + r10 * ty + r20 * tz)
        val iy = -(r01 * tx + r11 * ty + r21 * tz)
        val iz = -(r02 * tx + r12 * ty + r22 * tz)

        // D(ρ) = Rz(-ρ) on the left mixes the first two rows of T⁻¹
        val cosR = cos(displayRotationRadians)
        val sinR = sin(displayRotationRadians)

        // column 0
        result[0] = (cosR * r00 + sinR * r01).toFloat()
        result[1] = (-sinR * r00 + cosR * r01).toFloat()
        result[2] = r02.toFloat()
        result[3] = 0.0f
        // column 1
        result[4] = (cosR * r10 + sinR * r11).toFloat()
        result[5] = (-sinR * r10 + cosR * r11).toFloat()
        result[6] = r12.toFloat()
        result[7] = 0.0f
        // column 2
        result[8] = (cosR * r20 + sinR * r21).toFloat()
        result[9] = (-sinR * r20 + cosR * r21).toFloat()
        result[10] = r22.toFloat()
        result[11] = 0.0f
        // column 3
        result[12] = (cosR * ix + sinR * iy).toFloat()
        result[13] = (-sinR * ix + cosR * iy).toFloat()
        result[14] = iz.toFloat()
        result[15] = 1.0f
    }

    /**
     * Computes the world point located a given distance in front of a pose.
     *
     * "In front" is the direction the back of the device points to, i.e. the device -z axis, which
     * is the direction the OpenGL camera looks along. The point is
     * `p = T · (0, 0, -distance) = t - distance · R·ẑ`, where `R·ẑ` is the third column of the
     * device-to-world rotation. By construction, the view matrix of the same pose (with no display
     * rotation) maps this point to eye coordinates `(0, 0, -distance)`.
     *
     * @param pose pose of the device: rotation from device to world frame and position of the
     * device in the world frame, in meters. It is not modified.
     * @param distance distance in front of the device, in meters. Negative values give a point
     * behind the device.
     * @param result array of at least [POINT_SIZE] elements where the x, y, z world coordinates of
     * the point are stored, in meters.
     * @throws IllegalArgumentException if [result] has less than [POINT_SIZE] elements.
     */
    fun pointInFront(pose: EuclideanTransformation3D, distance: Double, result: DoubleArray) {
        require(result.size >= POINT_SIZE) { "result must have at least $POINT_SIZE elements" }

        val q = quaternionOf(pose.rotation)
        val a = q.a
        val b = q.b
        val c = q.c
        val d = q.d
        val s = 2.0 / (a * a + b * b + c * c + d * d)

        // third column of R: the device z axis expressed in the world frame
        val zx = s * (b * d + a * c)
        val zy = s * (c * d - a * b)
        val zz = 1.0 - s * (b * b + c * c)

        result[0] = pose.translationX - distance * zx
        result[1] = pose.translationY - distance * zy
        result[2] = pose.translationZ - distance * zz
    }

    /**
     * Computes the pose relative to a first pose, `T0⁻¹ · T`.
     *
     * With `T0 = [R0 | t0]` and `T = [R | t]`, the result is
     *
     * ```
     * T0⁻¹ · T = [R0ᵀ·R | R0ᵀ·(t - t0)]
     * ```
     *
     * which is the pose of the device expressed in the frame of the device at the first pose. It
     * is the identity when both poses are equal, so a scene defined relative to the first pose
     * starts aligned with the device. The rotation is computed as the Hamilton product
     * `q0* ⊗ q` and is returned normalized.
     *
     * [result] may be the same instance as [first] or [pose]. Its rotation is updated in place
     * when it is a [Quaternion]; otherwise it is replaced by a new [Quaternion] (a one-time
     * allocation, since later calls find a quaternion).
     *
     * @param first first (reference) pose `T0`, device to world. It is not modified unless it is
     * also [result].
     * @param pose current pose `T`, device to world. It is not modified unless it is also
     * [result].
     * @param result instance where the relative pose is stored: rotation from the current device
     * frame to the first device frame, and position of the device in the first device frame, in
     * meters.
     */
    fun relativePose(
        first: EuclideanTransformation3D,
        pose: EuclideanTransformation3D,
        result: EuclideanTransformation3D
    ) {
        // conjugate of the normalized first rotation: q0* = (a0, -b0, -c0, -d0) / |q0|
        val q0 = quaternionOf(first.rotation)
        val n0 = sqrt(q0.a * q0.a + q0.b * q0.b + q0.c * q0.c + q0.d * q0.d)
        val a0 = q0.a / n0
        val b0 = -q0.b / n0
        val c0 = -q0.c / n0
        val d0 = -q0.d / n0

        // the scratch quaternion may be reused here: the first rotation is already in locals
        val q1 = quaternionOf(pose.rotation)
        val n1 = sqrt(q1.a * q1.a + q1.b * q1.b + q1.c * q1.c + q1.d * q1.d)
        val a1 = q1.a / n1
        val b1 = q1.b / n1
        val c1 = q1.c / n1
        val d1 = q1.d / n1

        // Hamilton product q0* ⊗ q, the rotation R0ᵀ·R
        val a = a0 * a1 - b0 * b1 - c0 * c1 - d0 * d1
        val b = a0 * b1 + b0 * a1 + c0 * d1 - d0 * c1
        val c = a0 * c1 - b0 * d1 + c0 * a1 + d0 * b1
        val d = a0 * d1 + b0 * c1 - c0 * b1 + d0 * a1

        // R0ᵀ·(t - t0): rows of R0ᵀ from the unit quaternion q0* (the rotation of R0ᵀ)
        val dx = pose.translationX - first.translationX
        val dy = pose.translationY - first.translationY
        val dz = pose.translationZ - first.translationZ
        val x = (1.0 - 2.0 * (c0 * c0 + d0 * d0)) * dx + 2.0 * (b0 * c0 - a0 * d0) * dy +
            2.0 * (b0 * d0 + a0 * c0) * dz
        val y = 2.0 * (b0 * c0 + a0 * d0) * dx + (1.0 - 2.0 * (b0 * b0 + d0 * d0)) * dy +
            2.0 * (c0 * d0 - a0 * b0) * dz
        val z = 2.0 * (b0 * d0 - a0 * c0) * dx + 2.0 * (c0 * d0 + a0 * b0) * dy +
            (1.0 - 2.0 * (b0 * b0 + c0 * c0)) * dz

        // all inputs are in locals by now, so result may alias first or pose
        val resultRotation = result.rotation
        if (resultRotation is Quaternion) {
            resultRotation.a = a
            resultRotation.b = b
            resultRotation.c = c
            resultRotation.d = d
        } else {
            result.rotation = Quaternion(a, b, c, d)
        }
        result.setTranslation(x, y, z)
    }

    /**
     * Returns a rotation as a quaternion without allocating.
     *
     * @param rotation rotation to be read.
     * @return [rotation] itself when it is a [Quaternion]; otherwise the scratch quaternion of the
     * calling thread, filled with the rotation and valid until the next call on the same thread.
     */
    private fun quaternionOf(rotation: Rotation3D): Quaternion {
        if (rotation is Quaternion) {
            return rotation
        }
        val q = scratch.get() ?: Quaternion()
        rotation.toQuaternion(q)
        return q
    }
}
