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

import kotlin.math.floor
import kotlin.math.tan

/**
 * Geometry and projection of the virtual scene drawn by the 6DoF screen.
 *
 * **Frames.** The scene is defined in the start frame of the pose estimator: the frame the device
 * had when the estimation started (or was last reset), with the z axis pointing up, as in the
 * Android ENU world frame. In that frame gravity is along `-z`, so a floor is a plane of constant
 * `z` and the grid of [gridLines] is horizontal. The estimator reports the pose of the device in
 * this frame as a Euclidean transformation `T` (device to start frame); the OpenGL view matrix is
 * its inverse `T⁻¹` (start frame to device), and the full chain applied to a scene vertex `p` is
 *
 * ```
 * p_clip = P · T⁻¹ · M · p
 * ```
 *
 * where `M` places a model (for example the cube of [cubeTriangles]) in the scene and `P` is the
 * projection of [perspective]. Since the scene is fixed in the start frame and only `T` changes,
 * the cube and the floor stay world-fixed while the device moves.
 *
 * **Matrices** are 4x4 homogeneous and stored column-major in arrays of 16 floats, as OpenGL
 * expects: element (row `r`, column `c`) is at index `4·c + r`.
 *
 * **Units** are meters for lengths and degrees for the angles received by this object.
 *
 * All functions are pure: they have no state and no Android dependency. The vertex builders
 * allocate their result and are meant to be called once at set-up time; [perspective] writes into
 * an array provided by the caller so it can be called on every surface change without allocating.
 */
internal object SceneGeometry {

    /**
     * Vertical field of view of the virtual camera, in degrees.
     */
    const val FOV_Y_DEGREES = 60f

    /**
     * Distance from the camera to the near clipping plane, in meters. Geometry closer than this is
     * not drawn.
     */
    const val NEAR = 0.05f

    /**
     * Distance from the camera to the far clipping plane, in meters. Geometry farther than this is
     * not drawn.
     */
    const val FAR = 100f

    /**
     * Length of the edge of the cube, in meters.
     */
    const val CUBE_SIZE = 0.25f

    /**
     * Distance from the device to the centre of the cube when the estimation starts, in meters,
     * measured along the viewing direction of the device.
     */
    const val CUBE_DISTANCE = 2.0

    /**
     * Half of the side of the square covered by the floor grid, in meters: the grid spans
     * `[-GRID_HALF_EXTENT, GRID_HALF_EXTENT]` along both horizontal axes.
     */
    const val GRID_HALF_EXTENT = 10f

    /**
     * Distance between consecutive lines of the floor grid, in meters.
     */
    const val GRID_STEP = 0.5f

    /**
     * Assumed height of the device above the floor when the estimation starts, in meters. An IMU
     * cannot measure it, so the floor grid is simply drawn this far below the origin of the start
     * frame (at `z = -FLOOR_DROP`).
     */
    const val FLOOR_DROP = 1.2

    /**
     * Number of coordinates (x, y, z) per vertex in the arrays returned by [gridLines] and
     * [cubeTriangles].
     */
    const val COORDINATES_PER_VERTEX = 3

    /**
     * Number of vertices returned by [cubeTriangles]: 6 faces of 2 triangles of 3 vertices.
     */
    const val CUBE_VERTEX_COUNT = 36

    /**
     * Number of elements of a 4x4 matrix.
     */
    const val MATRIX_SIZE = 16

    /**
     * Number of vertices of each line segment of the floor grid.
     */
    private const val VERTICES_PER_LINE = 2

    /**
     * Full angle of a half circle, in degrees; the exclusive upper bound of a field of view.
     */
    private const val HALF_CIRCLE_DEGREES = 180.0

    /**
     * Corners of a cube used by [CUBE_FACES], as the signs of (x, y, z) to be multiplied by half of
     * the cube size.
     */
    private val CUBE_CORNER_SIGNS = arrayOf(
        floatArrayOf(-1f, -1f, -1f),
        floatArrayOf(1f, -1f, -1f),
        floatArrayOf(1f, 1f, -1f),
        floatArrayOf(-1f, 1f, -1f),
        floatArrayOf(-1f, -1f, 1f),
        floatArrayOf(1f, -1f, 1f),
        floatArrayOf(1f, 1f, 1f),
        floatArrayOf(-1f, 1f, 1f)
    )

    /**
     * Indices into [CUBE_CORNER_SIGNS] of the 12 triangles of the cube, two per face in the order
     * +z, -z, +x, -x, +y, -y, each counter-clockwise when seen from outside the cube.
     */
    private val CUBE_FACES = intArrayOf(
        4, 5, 6, 4, 6, 7,
        0, 3, 2, 0, 2, 1,
        1, 2, 6, 1, 6, 5,
        0, 4, 7, 0, 7, 3,
        3, 7, 6, 3, 6, 2,
        0, 1, 5, 0, 5, 4
    )

    /**
     * Builds the vertices of a horizontal square grid, to be drawn as independent line segments
     * (`GL_LINES`).
     *
     * The grid lies on the plane of height [z] of the start frame (z up) and is centred on the
     * z axis. With `n = floor(halfExtent / step)`, there is one line at each coordinate `k · step`
     * for `k = -n … n`, so one line always passes through the centre and consecutive lines are
     * exactly [step] apart; when [halfExtent] is not a multiple of [step] the outermost lines fall
     * inside the extent. Every line spans the whole extent `[-halfExtent, halfExtent]`.
     *
     * The result holds first the `2n + 1` lines parallel to the x axis (constant y, ordered by
     * increasing y) and then the `2n + 1` lines parallel to the y axis (constant x, ordered by
     * increasing x). Each line is two vertices of [COORDINATES_PER_VERTEX] floats (x, y, z), so the
     * array has `2 · (2n + 1) · 2 · 3` floats.
     *
     * @param halfExtent half of the side of the square covered by the grid, in meters. Must be
     * finite and positive.
     * @param step distance between consecutive lines, in meters. Must be finite and positive.
     * @param z height of the grid in the start frame, in meters. Must be finite.
     * @return the vertex coordinates (x, y, z) of the line segments of the grid.
     * @throws IllegalArgumentException if [halfExtent] or [step] are not finite and positive, or
     * if [z] is not finite.
     */
    fun gridLines(halfExtent: Float, step: Float, z: Float): FloatArray {
        require(halfExtent.isFinite() && halfExtent > 0f) {
            "halfExtent must be finite and positive, but was $halfExtent"
        }
        require(step.isFinite() && step > 0f) { "step must be finite and positive, but was $step" }
        require(z.isFinite()) { "z must be finite, but was $z" }

        val n = floor(halfExtent / step).toInt()
        val linesPerDirection = 2 * n + 1
        val result =
            FloatArray(2 * linesPerDirection * VERTICES_PER_LINE * COORDINATES_PER_VERTEX)

        var offset = 0
        // lines parallel to the x axis
        for (k in -n..n) {
            val y = k * step
            offset = putVertex(result, offset, -halfExtent, y, z)
            offset = putVertex(result, offset, halfExtent, y, z)
        }
        // lines parallel to the y axis
        for (k in -n..n) {
            val x = k * step
            offset = putVertex(result, offset, x, -halfExtent, z)
            offset = putVertex(result, offset, x, halfExtent, z)
        }
        return result
    }

    /**
     * Builds the vertices of an axis-aligned cube centred at the origin, to be drawn as independent
     * triangles (`GL_TRIANGLES`).
     *
     * Every coordinate of every vertex is `±size / 2`. The result holds [CUBE_VERTEX_COUNT]
     * vertices of [COORDINATES_PER_VERTEX] floats (x, y, z): two triangles per face, with the faces
     * in the order +z, -z, +x, -x, +y, -y. Each triangle is wound counter-clockwise when seen from
     * outside the cube, so its normal `(v1 - v0) × (v2 - v0)` points outwards and back-face culling
     * with the OpenGL default front face (`GL_CCW`) keeps the outer faces.
     *
     * The cube is placed in the scene by a model matrix; the vertices themselves carry no frame.
     *
     * @param size length of the edge of the cube, in meters. Must be finite and positive.
     * @return the vertex coordinates (x, y, z) of the 12 triangles of the cube.
     * @throws IllegalArgumentException if [size] is not finite and positive.
     */
    fun cubeTriangles(size: Float): FloatArray {
        require(size.isFinite() && size > 0f) { "size must be finite and positive, but was $size" }

        val half = size / 2f
        val result = FloatArray(CUBE_VERTEX_COUNT * COORDINATES_PER_VERTEX)
        var offset = 0
        for (corner in CUBE_FACES) {
            val signs = CUBE_CORNER_SIGNS[corner]
            offset = putVertex(result, offset, signs[0] * half, signs[1] * half, signs[2] * half)
        }
        return result
    }

    /**
     * Computes the OpenGL perspective projection matrix of a symmetric viewing frustum.
     *
     * In eye coordinates the camera is at the origin, looks along `-z`, with x to the right and y
     * up. With `f = 1 / tan(fovY / 2)`, `n = near` and `f' = far`, the matrix is
     *
     * ```
     *     | f / aspect   0        0                  0          |
     * P = |     0        f        0                  0          |
     *     |     0        0   (f' + n) / (n - f')  2·f'·n / (n - f') |
     *     |     0        0       -1                  0          |
     * ```
     *
     * A point `(x, y, z, 1)` maps to clip coordinates with `w_clip = -z`, and after the division
     * by `w_clip` to normalized device coordinates in `[-1, 1]`: a point at the centre of the near
     * plane, `(0, 0, -n)`, has NDC z = -1 and one on the far plane, `(0, 0, -f')`, has NDC z = +1.
     * The top edge of the view, at angle `fovY / 2` above the axis, has NDC y = +1, and the right
     * edge, `aspect` times farther from the axis, NDC x = +1.
     *
     * The matrix is written column-major into the first [MATRIX_SIZE] elements of [result]; no
     * memory is allocated.
     *
     * @param fovYDegrees vertical field of view, in degrees. Must be in the open interval
     * (0, 180).
     * @param aspect width of the viewport divided by its height. Must be finite and positive.
     * @param near distance to the near clipping plane, in meters. Must be finite and positive.
     * @param far distance to the far clipping plane, in meters. Must be finite and greater than
     * [near].
     * @param result array of at least [MATRIX_SIZE] elements where the matrix is stored.
     * @throws IllegalArgumentException if any argument is outside the range stated above or
     * [result] has fewer than [MATRIX_SIZE] elements.
     */
    fun perspective(
        fovYDegrees: Float,
        aspect: Float,
        near: Float,
        far: Float,
        result: FloatArray
    ) {
        require(fovYDegrees > 0f && fovYDegrees < HALF_CIRCLE_DEGREES) {
            "fovYDegrees must be in (0, 180), but was $fovYDegrees"
        }
        require(aspect.isFinite() && aspect > 0f) {
            "aspect must be finite and positive, but was $aspect"
        }
        require(near.isFinite() && near > 0f) { "near must be finite and positive, but was $near" }
        require(far.isFinite() && far > near) {
            "far must be finite and greater than near, but was $far"
        }
        require(result.size >= MATRIX_SIZE) {
            "result must have at least $MATRIX_SIZE elements, but had ${result.size}"
        }

        val f = (1.0 / tan(Math.toRadians(fovYDegrees.toDouble()) / 2.0)).toFloat()
        val depth = near - far

        result.fill(0f, 0, MATRIX_SIZE)
        result[0] = f / aspect
        result[5] = f
        result[10] = (far + near) / depth
        result[11] = -1f
        result[14] = 2f * far * near / depth
    }

    /**
     * Converts a field of view into the focal length of the equivalent pinhole camera, in pixels.
     *
     * A pinhole camera with focal length `f` images a ray at angle `θ` from the optical axis at
     * `f · tan(θ)` pixels from the principal point. The edge of an image of `size` pixels, centred
     * on the principal point, corresponds to `θ = fov / 2`, hence
     *
     * ```
     * f = (size / 2) / tan(fov / 2)        fov = 2 · atan((size / 2) / f)
     * ```
     *
     * Use the height of the viewport with the vertical field of view, or the width with the
     * horizontal one; with square pixels both give the same focal length.
     *
     * @param fovDegrees field of view along the measured dimension, in degrees. Must be in the
     * open interval (0, 180).
     * @param sizePixels size of the image along the same dimension, in pixels. Must be positive.
     * @return the focal length, in pixels.
     * @throws IllegalArgumentException if [fovDegrees] is not in (0, 180) or [sizePixels] is not
     * positive.
     */
    fun focalLengthPixels(fovDegrees: Double, sizePixels: Int): Double {
        require(fovDegrees > 0.0 && fovDegrees < HALF_CIRCLE_DEGREES) {
            "fovDegrees must be in (0, 180), but was $fovDegrees"
        }
        require(sizePixels > 0) { "sizePixels must be positive, but was $sizePixels" }

        return (sizePixels / 2.0) / tan(Math.toRadians(fovDegrees) / 2.0)
    }

    /**
     * Writes a vertex into an array and returns the offset of the next one.
     *
     * @param array array where the coordinates of the vertex are stored.
     * @param offset index of [array] where the x coordinate of the vertex is stored.
     * @param x x coordinate of the vertex, in meters.
     * @param y y coordinate of the vertex, in meters.
     * @param z z coordinate of the vertex, in meters.
     * @return the index of [array] following the coordinates of the vertex, where the next vertex
     * is written.
     */
    private fun putVertex(array: FloatArray, offset: Int, x: Float, y: Float, z: Float): Int {
        array[offset] = x
        array[offset + 1] = y
        array[offset + 2] = z
        return offset + COORDINATES_PER_VERTEX
    }
}
