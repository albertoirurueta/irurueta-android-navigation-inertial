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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.tan

/**
 * Tests of [SceneGeometry]: vertex layout of the grid and the cube, and the projection equations
 * checked against points of known normalized device coordinates.
 */
class SceneGeometryTest {

    @Test
    fun constants_haveExpectedValues() {
        assertEquals(60f, SceneGeometry.FOV_Y_DEGREES, 0f)
        assertEquals(0.05f, SceneGeometry.NEAR, 0f)
        assertEquals(100f, SceneGeometry.FAR, 0f)
        assertEquals(0.25f, SceneGeometry.CUBE_SIZE, 0f)
        assertEquals(2.0, SceneGeometry.CUBE_DISTANCE, 0.0)
        assertEquals(10f, SceneGeometry.GRID_HALF_EXTENT, 0f)
        assertEquals(0.5f, SceneGeometry.GRID_STEP, 0f)
        assertEquals(1.2, SceneGeometry.FLOOR_DROP, 0.0)
        assertEquals(3, SceneGeometry.COORDINATES_PER_VERTEX)
        assertEquals(36, SceneGeometry.CUBE_VERTEX_COUNT)
        assertEquals(16, SceneGeometry.MATRIX_SIZE)
    }

    @Test
    fun gridLines_haveExpectedVertexCount() {
        // n = 4 lines on each side of the centre: 9 lines per direction, 18 lines, 36 vertices
        val grid = SceneGeometry.gridLines(2f, 0.5f, 0f)
        assertEquals(36 * COORDS, grid.size)

        // scene defaults: n = 20, 41 lines per direction
        val scene = SceneGeometry.gridLines(
            SceneGeometry.GRID_HALF_EXTENT,
            SceneGeometry.GRID_STEP,
            -SceneGeometry.FLOOR_DROP.toFloat()
        )
        assertEquals(2 * 41 * 2 * COORDS, scene.size)
    }

    @Test
    fun gridLines_lieOnZ() {
        val z = -1.2f
        val grid = SceneGeometry.gridLines(2f, 0.5f, z)

        for (i in 0 until grid.size / COORDS) {
            assertEquals(z, grid[COORDS * i + 2], 0f)
        }
    }

    @Test
    fun gridLines_areAxisAlignedAndSpanTheExtent() {
        val halfExtent = 2f
        val grid = SceneGeometry.gridLines(halfExtent, 0.5f, 0f)
        val lines = grid.size / (2 * COORDS)

        for (line in 0 until lines) {
            val o = 2 * COORDS * line
            val x0 = grid[o]
            val y0 = grid[o + 1]
            val x1 = grid[o + COORDS]
            val y1 = grid[o + COORDS + 1]
            if (line < lines / 2) {
                // parallel to x: constant y
                assertEquals(y0, y1, 0f)
                assertEquals(-halfExtent, x0, 0f)
                assertEquals(halfExtent, x1, 0f)
            } else {
                // parallel to y: constant x
                assertEquals(x0, x1, 0f)
                assertEquals(-halfExtent, y0, 0f)
                assertEquals(halfExtent, y1, 0f)
            }
        }
    }

    @Test
    fun gridLines_spacingEqualsStep() {
        val step = 0.5f
        val grid = SceneGeometry.gridLines(2f, step, 0f)
        val lines = grid.size / (2 * COORDS)
        val perDirection = lines / 2

        for (line in 1 until perDirection) {
            // lines parallel to x are ordered by y
            val previousY = grid[2 * COORDS * (line - 1) + 1]
            val y = grid[2 * COORDS * line + 1]
            assertEquals(step, y - previousY, TOLERANCE)

            // lines parallel to y are ordered by x
            val previousX = grid[2 * COORDS * (perDirection + line - 1)]
            val x = grid[2 * COORDS * (perDirection + line)]
            assertEquals(step, x - previousX, TOLERANCE)
        }

        // the outermost lines are on the border and the middle one passes through the centre
        assertEquals(-2f, grid[1], TOLERANCE)
        assertEquals(2f, grid[2 * COORDS * (perDirection - 1) + 1], TOLERANCE)
        assertEquals(0f, grid[2 * COORDS * (perDirection / 2) + 1], 0f)
    }

    @Test
    fun gridLines_whenExtentIsNotMultipleOfStep_keepsLinesInside() {
        val step = 0.4f
        val grid = SceneGeometry.gridLines(1f, step, 0f)

        // n = 2: lines at -0.8, -0.4, 0, 0.4, 0.8 in each direction
        assertEquals(2 * 5 * 2 * COORDS, grid.size)
        assertEquals(-0.8f, grid[1], TOLERANCE)
        assertEquals(0.8f, grid[2 * COORDS * 4 + 1], TOLERANCE)
        // lines still span the whole extent
        assertEquals(-1f, grid[0], 0f)
        assertEquals(1f, grid[COORDS], 0f)
    }

    @Test
    fun gridLines_withInvalidArguments_throws() {
        for (value in floatArrayOf(0f, -1f, Float.NaN, Float.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.gridLines(value, 0.5f, 0f)
            }
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.gridLines(2f, value, 0f)
            }
        }
        for (value in floatArrayOf(Float.NaN, Float.NEGATIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.gridLines(2f, 0.5f, value)
            }
        }
    }

    @Test
    fun cubeTriangles_have36Vertices() {
        val cube = SceneGeometry.cubeTriangles(SceneGeometry.CUBE_SIZE)

        assertEquals(36 * COORDS, cube.size)
        assertEquals(
            SceneGeometry.CUBE_VERTEX_COUNT * SceneGeometry.COORDINATES_PER_VERTEX,
            cube.size
        )
    }

    @Test
    fun cubeTriangles_verticesAreAtHalfSize() {
        val size = 0.25f
        val cube = SceneGeometry.cubeTriangles(size)

        for (value in cube) {
            assertEquals(size / 2f, abs(value), 0f)
        }
    }

    @Test
    fun cubeTriangles_areCentredAndCoverEveryCornerEqually() {
        val cube = SceneGeometry.cubeTriangles(2f)

        // every corner is shared by 3 faces; counting triangle vertices each corner appears
        // between 3 and 6 times and the 8 corners are all present
        val counts = HashMap<Triple<Float, Float, Float>, Int>()
        val sum = FloatArray(COORDS)
        for (i in 0 until 36) {
            val corner = Triple(cube[COORDS * i], cube[COORDS * i + 1], cube[COORDS * i + 2])
            counts[corner] = (counts[corner] ?: 0) + 1
            for (c in 0 until COORDS) {
                sum[c] += cube[COORDS * i + c]
            }
        }
        assertEquals(8, counts.size)
        assertTrue(counts.values.all { it in 3..6 })
        for (c in 0 until COORDS) {
            assertEquals(0f, sum[c], 0f)
        }
    }

    @Test
    fun cubeTriangles_coverSixFacesWithOutwardNormals() {
        val cube = SceneGeometry.cubeTriangles(2f)
        val trianglesPerFace = HashMap<Triple<Int, Int, Int>, Int>()

        for (t in 0 until 12) {
            val o = 3 * COORDS * t
            val e1 = FloatArray(COORDS) { cube[o + COORDS + it] - cube[o + it] }
            val e2 = FloatArray(COORDS) { cube[o + 2 * COORDS + it] - cube[o + it] }
            val normal = floatArrayOf(
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0]
            )
            // right triangle with unit-cube legs of length 2: |normal| = 4 along one axis
            val face = Triple(
                (normal[0] / 4f).toInt(),
                (normal[1] / 4f).toInt(),
                (normal[2] / 4f).toInt()
            )
            assertEquals(1, abs(face.first) + abs(face.second) + abs(face.third))

            // the three vertices lie on the face the normal points to: counter-clockwise from
            // outside
            for (v in 0 until 3) {
                val p = o + COORDS * v
                val dot = cube[p] * face.first + cube[p + 1] * face.second +
                    cube[p + 2] * face.third
                assertEquals(1f, dot, 0f)
            }
            trianglesPerFace[face] = (trianglesPerFace[face] ?: 0) + 1
        }

        assertEquals(6, trianglesPerFace.size)
        assertTrue(trianglesPerFace.values.all { it == 2 })
    }

    @Test
    fun cubeTriangles_withInvalidSize_throws() {
        for (value in floatArrayOf(0f, -1f, Float.NaN, Float.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.cubeTriangles(value)
            }
        }
    }

    @Test
    fun perspective_mapsNearPlaneCentreToMinusOne() {
        val matrix = sceneProjection(ASPECT)

        val ndc = project(matrix, 0.0, 0.0, -SceneGeometry.NEAR.toDouble())

        assertEquals(0.0, ndc[0], 0.0)
        assertEquals(0.0, ndc[1], 0.0)
        assertEquals(-1.0, ndc[2], NDC_TOLERANCE)
    }

    @Test
    fun perspective_mapsFarPlaneCentreToPlusOne() {
        val matrix = sceneProjection(ASPECT)

        val ndc = project(matrix, 0.0, 0.0, -SceneGeometry.FAR.toDouble())

        assertEquals(0.0, ndc[0], 0.0)
        assertEquals(0.0, ndc[1], 0.0)
        assertEquals(1.0, ndc[2], NDC_TOLERANCE)
    }

    @Test
    fun perspective_mapsEdgesOfFieldOfViewToUnitNdc() {
        val matrix = sceneProjection(ASPECT)
        val depth = 3.0
        val top = depth * tan(Math.toRadians(SceneGeometry.FOV_Y_DEGREES.toDouble()) / 2.0)
        val right = top * ASPECT

        val ndc = project(matrix, right, top, -depth)
        assertEquals(1.0, ndc[0], NDC_TOLERANCE)
        assertEquals(1.0, ndc[1], NDC_TOLERANCE)

        val opposite = project(matrix, -right, -top, -depth)
        assertEquals(-1.0, opposite[0], NDC_TOLERANCE)
        assertEquals(-1.0, opposite[1], NDC_TOLERANCE)
    }

    @Test
    fun perspective_isColumnMajorAndOverwritesResult() {
        val matrix = FloatArray(16) { 7f }
        SceneGeometry.perspective(90f, 2f, 1f, 3f, matrix)

        // f = 1 / tan(45 degrees) = 1
        val expected = floatArrayOf(
            0.5f, 0f, 0f, 0f,
            0f, 1f, 0f, 0f,
            0f, 0f, -2f, -1f,
            0f, 0f, -3f, 0f
        )
        for (i in expected.indices) {
            assertEquals("element $i", expected[i], matrix[i], TOLERANCE)
        }
    }

    @Test
    fun perspective_writesOnlyFirst16Elements() {
        val matrix = FloatArray(20) { 7f }
        SceneGeometry.perspective(60f, 1f, 0.1f, 10f, matrix)

        for (i in 16 until 20) {
            assertEquals(7f, matrix[i], 0f)
        }
    }

    @Test
    fun perspective_withInvalidArguments_throws() {
        val matrix = FloatArray(16)
        for (fov in floatArrayOf(0f, -10f, 180f, 200f, Float.NaN)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.perspective(fov, 1f, 0.1f, 10f, matrix)
            }
        }
        for (aspect in floatArrayOf(0f, -1f, Float.NaN, Float.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.perspective(60f, aspect, 0.1f, 10f, matrix)
            }
        }
        for (near in floatArrayOf(0f, -1f, Float.NaN, Float.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.perspective(60f, 1f, near, 10f, matrix)
            }
        }
        for (far in floatArrayOf(0.1f, 0.05f, Float.NaN, Float.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.perspective(60f, 1f, 0.1f, far, matrix)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            SceneGeometry.perspective(60f, 1f, 0.1f, 10f, FloatArray(15))
        }
    }

    @Test
    fun focalLengthPixels_roundTripsWithFieldOfView() {
        for (fov in doubleArrayOf(1.0, 30.0, 60.0, 90.0, 120.0, 179.0)) {
            for (size in intArrayOf(1, 480, 1080, 2400)) {
                val focalLength = SceneGeometry.focalLengthPixels(fov, size)

                val recovered = Math.toDegrees(2.0 * atan((size / 2.0) / focalLength))
                assertEquals(fov, recovered, 1e-9)
            }
        }
    }

    @Test
    fun focalLengthPixels_hasKnownValues() {
        // fov of 90 degrees: f = size / 2
        assertEquals(540.0, SceneGeometry.focalLengthPixels(90.0, 1080), 1e-9)
        // fov of 60 degrees: f = (size / 2) * sqrt(3)
        assertEquals(500.0 * Math.sqrt(3.0), SceneGeometry.focalLengthPixels(60.0, 1000), 1e-9)
    }

    @Test
    fun focalLengthPixels_matchesPerspectiveMatrix() {
        // the projection scales y by f / (height / 2), with f in pixels
        val height = 1920
        val matrix = sceneProjection(ASPECT)

        val focalLength =
            SceneGeometry.focalLengthPixels(SceneGeometry.FOV_Y_DEGREES.toDouble(), height)

        assertEquals(matrix[5].toDouble(), focalLength / (height / 2.0), NDC_TOLERANCE)
    }

    @Test
    fun focalLengthPixels_withInvalidArguments_throws() {
        for (fov in doubleArrayOf(0.0, -1.0, 180.0, 270.0, Double.NaN)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.focalLengthPixels(fov, 100)
            }
        }
        for (size in intArrayOf(0, -1)) {
            assertThrows(IllegalArgumentException::class.java) {
                SceneGeometry.focalLengthPixels(60.0, size)
            }
        }
    }

    /**
     * Builds the projection of the scene constants for a given aspect ratio.
     */
    private fun sceneProjection(aspect: Float): FloatArray {
        val matrix = FloatArray(16)
        SceneGeometry.perspective(
            SceneGeometry.FOV_Y_DEGREES,
            aspect,
            SceneGeometry.NEAR,
            SceneGeometry.FAR,
            matrix
        )
        return matrix
    }

    /**
     * Applies a column-major 4x4 matrix to the point (x, y, z, 1) and divides by w, returning the
     * normalized device coordinates.
     */
    private fun project(matrix: FloatArray, x: Double, y: Double, z: Double): DoubleArray {
        val point = doubleArrayOf(x, y, z, 1.0)
        val clip = DoubleArray(4)
        for (row in 0 until 4) {
            for (column in 0 until 4) {
                clip[row] += matrix[4 * column + row] * point[column]
            }
        }
        return doubleArrayOf(clip[0] / clip[3], clip[1] / clip[3], clip[2] / clip[3])
    }

    private companion object {
        const val COORDS = 3
        const val TOLERANCE = 1e-6f
        const val NDC_TOLERANCE = 1e-4
        const val ASPECT = 0.5f
    }
}
