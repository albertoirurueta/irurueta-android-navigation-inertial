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

import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.InhomogeneousPoint3D
import com.irurueta.geometry.MatrixRotation3D
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import kotlin.random.Random

/**
 * Tests of [PoseViewTransform] with known poses, checked against results computed independently
 * with [Quaternion] and a general matrix inverse.
 */
class PoseViewTransformTest {

    @Test
    fun viewMatrix_identityPose_isIdentity() {
        val view = FloatArray(16) { Float.NaN }

        PoseViewTransform.viewMatrix(EuclideanTransformation3D(), 0.0, view)

        assertIsIdentity(view)
    }

    @Test
    fun viewMatrix_deviceTranslatedAlongX_movesWorldPointToMinusX() {
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, 0.0, 0.0))
        val view = FloatArray(16)

        PoseViewTransform.viewMatrix(pose, 0.0, view)

        val eye = apply(view, doubleArrayOf(0.0, 0.0, -2.0))
        assertArrayEquals(doubleArrayOf(-1.0, 0.0, -2.0), eye, TOLERANCE)
    }

    @Test
    fun viewMatrix_deviceYawedLeft_movesPointInFrontToTheRight() {
        // a positive rotation about the device y (up) axis turns the device to the left
        val angle = Math.toRadians(30.0)
        val pose = EuclideanTransformation3D(Quaternion(doubleArrayOf(0.0, 1.0, 0.0), angle))
        val view = FloatArray(16)

        PoseViewTransform.viewMatrix(pose, 0.0, view)

        val eye = apply(view, doubleArrayOf(0.0, 0.0, -DISTANCE))
        assertEquals(DISTANCE * Math.sin(angle), eye[0], TOLERANCE)
        assertEquals(0.0, eye[1], TOLERANCE)
        assertEquals(-DISTANCE * Math.cos(angle), eye[2], TOLERANCE)
        assertTrue(eye[0] > 0.0)
    }

    @Test
    fun viewMatrix_randomPoses_matchesInverseRotationOfQuaternion() {
        val random = Random(SEED)
        val view = FloatArray(16)
        repeat(TIMES) {
            val q = randomQuaternion(random)
            val t = randomVector(random)
            val p = randomVector(random)
            val pose = EuclideanTransformation3D(q, t.copyOf())

            PoseViewTransform.viewMatrix(pose, 0.0, view)

            // Rᵀ·(p - t), computed independently
            val expected = InhomogeneousPoint3D()
            q.conjugateAndReturnNew().rotate(
                InhomogeneousPoint3D(p[0] - t[0], p[1] - t[1], p[2] - t[2]),
                expected
            )
            val eye = apply(view, p)
            assertEquals(expected.inhomX, eye[0], TOLERANCE)
            assertEquals(expected.inhomY, eye[1], TOLERANCE)
            assertEquals(expected.inhomZ, eye[2], TOLERANCE)
        }
    }

    @Test
    fun viewMatrix_randomPosesAndDisplayRotations_worldPointKeepsItsWorldCoordinates() {
        val random = Random(SEED)
        val view = FloatArray(16)
        repeat(TIMES) {
            val pose = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val displayRotation = random.nextDouble(0.0, 2.0 * Math.PI)
            val p = randomVector(random)

            PoseViewTransform.viewMatrix(pose, displayRotation, view)

            // V⁻¹·V·p = p with a general (not rigid) inverse
            val eye = apply(view, p)
            val inverse = Utils.inverse(toMatrix(view))
            val world = Matrix(4, 1)
            inverse.multiply(
                Matrix.newFromArray(doubleArrayOf(eye[0], eye[1], eye[2], 1.0)),
                world
            )
            assertEquals(p[0], world.getElementAtIndex(0), TOLERANCE)
            assertEquals(p[1], world.getElementAtIndex(1), TOLERANCE)
            assertEquals(p[2], world.getElementAtIndex(2), TOLERANCE)
            assertEquals(1.0, world.getElementAtIndex(3), TOLERANCE)

            // the view is rigid: last row is (0, 0, 0, 1)
            assertEquals(0.0f, view[3], 0.0f)
            assertEquals(0.0f, view[7], 0.0f)
            assertEquals(0.0f, view[11], 0.0f)
            assertEquals(1.0f, view[15], 0.0f)
        }
    }

    @Test
    fun viewMatrix_displayRotations_rotateEyeAxesAgainstTheDisplay() {
        val pose = EuclideanTransformation3D()
        val view = FloatArray(16)
        val right = doubleArrayOf(1.0, 0.0, 0.0)
        val up = doubleArrayOf(0.0, 1.0, 0.0)
        val front = doubleArrayOf(0.0, 0.0, -1.0)

        // expected eye coordinates of the device right and up axes per display rotation
        val expectedRight = arrayOf(
            doubleArrayOf(1.0, 0.0, 0.0),
            doubleArrayOf(0.0, -1.0, 0.0),
            doubleArrayOf(-1.0, 0.0, 0.0),
            doubleArrayOf(0.0, 1.0, 0.0)
        )
        val expectedUp = arrayOf(
            doubleArrayOf(0.0, 1.0, 0.0),
            doubleArrayOf(1.0, 0.0, 0.0),
            doubleArrayOf(0.0, -1.0, 0.0),
            doubleArrayOf(-1.0, 0.0, 0.0)
        )
        for (i in 0 until 4) {
            PoseViewTransform.viewMatrix(pose, Math.toRadians(90.0 * i), view)

            assertArrayEquals(expectedRight[i], apply(view, right), TOLERANCE)
            assertArrayEquals(expectedUp[i], apply(view, up), TOLERANCE)
            // the viewing direction is not affected by the display rotation
            assertArrayEquals(front, apply(view, front), TOLERANCE)
        }
    }

    @Test
    fun viewMatrix_displayRotationWithRandomPose_isRotationAboutEyeZOfUnrotatedView() {
        val random = Random(SEED)
        val unrotated = FloatArray(16)
        val rotated = FloatArray(16)
        repeat(TIMES) {
            val pose = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val p = randomVector(random)
            val rho = Math.toRadians(90.0 * random.nextInt(4))

            PoseViewTransform.viewMatrix(pose, 0.0, unrotated)
            PoseViewTransform.viewMatrix(pose, rho, rotated)

            val eye = apply(unrotated, p)
            val expected = doubleArrayOf(
                Math.cos(rho) * eye[0] + Math.sin(rho) * eye[1],
                -Math.sin(rho) * eye[0] + Math.cos(rho) * eye[1],
                eye[2]
            )
            assertArrayEquals(expected, apply(rotated, p), TOLERANCE)
        }
    }

    @Test
    fun viewMatrix_nonUnitQuaternionOrMatrixRotation_givesSameViewAsUnitQuaternion() {
        val random = Random(SEED)
        val expected = FloatArray(16)
        val view = FloatArray(16)
        repeat(TIMES) {
            val q = randomQuaternion(random)
            val t = randomVector(random)
            PoseViewTransform.viewMatrix(EuclideanTransformation3D(q, t.copyOf()), 0.0, expected)

            val scaled = Quaternion(3.0 * q.a, 3.0 * q.b, 3.0 * q.c, 3.0 * q.d)
            PoseViewTransform.viewMatrix(EuclideanTransformation3D(scaled, t.copyOf()), 0.0, view)
            assertArrayEquals(expected, view)

            val matrixRotation = MatrixRotation3D(q)
            PoseViewTransform.viewMatrix(
                EuclideanTransformation3D(matrixRotation, t.copyOf()),
                0.0,
                view
            )
            assertArrayEquals(expected, view)
        }
    }

    @Test
    fun viewMatrix_resultTooSmall_throws() {
        try {
            PoseViewTransform.viewMatrix(EuclideanTransformation3D(), 0.0, FloatArray(15))
            fail("expected IllegalArgumentException")
        } catch (expected: IllegalArgumentException) {
            // expected
        }
    }

    @Test
    fun pointInFront_identityPose_isOnMinusZ() {
        val point = DoubleArray(3)

        PoseViewTransform.pointInFront(EuclideanTransformation3D(), DISTANCE, point)

        assertArrayEquals(doubleArrayOf(0.0, 0.0, -DISTANCE), point, TOLERANCE)
    }

    @Test
    fun pointInFront_randomPoses_mapsToEyeCoordinatesInFrontOfTheCamera() {
        val random = Random(SEED)
        val view = FloatArray(16)
        val point = DoubleArray(3)
        repeat(TIMES) {
            val q = randomQuaternion(random)
            val t = randomVector(random)
            val pose = EuclideanTransformation3D(q, t.copyOf())
            val distance = random.nextDouble(0.1, 5.0)

            PoseViewTransform.pointInFront(pose, distance, point)
            PoseViewTransform.viewMatrix(pose, 0.0, view)

            assertArrayEquals(doubleArrayOf(0.0, 0.0, -distance), apply(view, point), TOLERANCE)

            // T·(0, 0, -distance), computed independently
            val rotated = InhomogeneousPoint3D()
            q.rotate(InhomogeneousPoint3D(0.0, 0.0, -distance), rotated)
            assertEquals(rotated.inhomX + t[0], point[0], TOLERANCE)
            assertEquals(rotated.inhomY + t[1], point[1], TOLERANCE)
            assertEquals(rotated.inhomZ + t[2], point[2], TOLERANCE)

            // same result for a rotation that is not a quaternion
            val other = DoubleArray(3)
            PoseViewTransform.pointInFront(
                EuclideanTransformation3D(MatrixRotation3D(q), t.copyOf()),
                distance,
                other
            )
            assertArrayEquals(point, other, TOLERANCE)
        }
    }

    @Test
    fun pointInFront_resultTooSmall_throws() {
        try {
            PoseViewTransform.pointInFront(EuclideanTransformation3D(), DISTANCE, DoubleArray(2))
            fail("expected IllegalArgumentException")
        } catch (expected: IllegalArgumentException) {
            // expected
        }
    }

    @Test
    fun relativePose_samePose_isIdentity() {
        val random = Random(SEED)
        repeat(TIMES) {
            val first = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val result = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val resultRotation = result.rotation

            PoseViewTransform.relativePose(first, first, result)

            assertIsIdentity(result)
            // the quaternion of the result is updated in place
            assertSame(resultRotation, result.rotation)
        }
    }

    @Test
    fun relativePose_randomPoses_composedWithFirstGivesPose() {
        val random = Random(SEED)
        val firstView = FloatArray(16)
        val poseView = FloatArray(16)
        val relativeView = FloatArray(16)
        repeat(TIMES) {
            val first = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val pose = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val result = EuclideanTransformation3D()
            val p = randomVector(random)

            PoseViewTransform.relativePose(first, pose, result)

            // (T0⁻¹·T)⁻¹ = T⁻¹·T0, so the relative view of T0⁻¹·p equals the view of p
            PoseViewTransform.viewMatrix(first, 0.0, firstView)
            PoseViewTransform.viewMatrix(pose, 0.0, poseView)
            PoseViewTransform.viewMatrix(result, 0.0, relativeView)
            assertArrayEquals(
                apply(poseView, p),
                apply(relativeView, apply(firstView, p)),
                TOLERANCE
            )

            // against the library composition T0⁻¹·T
            val expected = first.inverseAndReturnNew() as EuclideanTransformation3D
            expected.combine(pose)
            val expectedPoint = InhomogeneousPoint3D()
            val resultPoint = InhomogeneousPoint3D()
            val point = InhomogeneousPoint3D(p[0], p[1], p[2])
            expected.transform(point, expectedPoint)
            result.transform(point, resultPoint)
            assertEquals(expectedPoint.inhomX, resultPoint.inhomX, TOLERANCE)
            assertEquals(expectedPoint.inhomY, resultPoint.inhomY, TOLERANCE)
            assertEquals(expectedPoint.inhomZ, resultPoint.inhomZ, TOLERANCE)
        }
    }

    @Test
    fun relativePose_resultAliasesInputsOrIsNotQuaternion_givesSameResult() {
        val random = Random(SEED)
        repeat(TIMES) {
            val q0 = randomQuaternion(random)
            val t0 = randomVector(random)
            val q1 = randomQuaternion(random)
            val t1 = randomVector(random)
            val expected = EuclideanTransformation3D()
            PoseViewTransform.relativePose(
                EuclideanTransformation3D(q0, t0.copyOf()),
                EuclideanTransformation3D(q1, t1.copyOf()),
                expected
            )

            // result is the first pose
            val first = EuclideanTransformation3D(Quaternion(q0), t0.copyOf())
            PoseViewTransform.relativePose(
                first,
                EuclideanTransformation3D(Quaternion(q1), t1.copyOf()),
                first
            )
            assertEquals(expected, first)

            // result is the current pose
            val pose = EuclideanTransformation3D(Quaternion(q1), t1.copyOf())
            PoseViewTransform.relativePose(
                EuclideanTransformation3D(Quaternion(q0), t0.copyOf()),
                pose,
                pose
            )
            assertEquals(expected, pose)

            // rotations that are not quaternions, in inputs and result
            val result = EuclideanTransformation3D(MatrixRotation3D())
            PoseViewTransform.relativePose(
                EuclideanTransformation3D(MatrixRotation3D(q0), t0.copyOf()),
                EuclideanTransformation3D(MatrixRotation3D(q1), t1.copyOf()),
                result
            )
            assertTrue(result.rotation is Quaternion)
            assertEquals(expected, result)
        }
    }

    private fun assertEquals(
        expected: EuclideanTransformation3D,
        actual: EuclideanTransformation3D
    ) {
        val expectedView = FloatArray(16)
        val actualView = FloatArray(16)
        PoseViewTransform.viewMatrix(expected, 0.0, expectedView)
        PoseViewTransform.viewMatrix(actual, 0.0, actualView)
        assertArrayEquals(expectedView, actualView)
    }

    private fun assertIsIdentity(transformation: EuclideanTransformation3D) {
        val view = FloatArray(16)
        PoseViewTransform.viewMatrix(transformation, 0.0, view)
        assertIsIdentity(view)
    }

    private fun assertIsIdentity(view: FloatArray) {
        for (column in 0 until 4) {
            for (row in 0 until 4) {
                val expected = if (column == row) 1.0f else 0.0f
                assertEquals(expected, view[4 * column + row], FLOAT_TOLERANCE)
            }
        }
    }

    private fun assertArrayEquals(expected: FloatArray, actual: FloatArray) {
        org.junit.Assert.assertArrayEquals(expected, actual, FLOAT_TOLERANCE)
    }

    private fun assertArrayEquals(expected: DoubleArray, actual: DoubleArray, tolerance: Double) {
        org.junit.Assert.assertArrayEquals(expected, actual, tolerance)
    }

    /**
     * Applies a column-major 4x4 matrix to a 3D point and returns the inhomogeneous result.
     */
    private fun apply(matrix: FloatArray, point: DoubleArray): DoubleArray {
        val result = DoubleArray(3)
        for (row in 0 until 3) {
            result[row] = matrix[row] * point[0] + matrix[4 + row] * point[1] +
                matrix[8 + row] * point[2] + matrix[12 + row]
        }
        return result
    }

    /**
     * Converts a column-major 4x4 OpenGL matrix into an algebra matrix.
     */
    private fun toMatrix(matrix: FloatArray): Matrix {
        val result = Matrix(4, 4)
        for (column in 0 until 4) {
            for (row in 0 until 4) {
                result.setElementAt(row, column, matrix[4 * column + row].toDouble())
            }
        }
        return result
    }

    private fun randomQuaternion(random: Random): Quaternion {
        val result = Quaternion(
            random.nextDouble(-1.0, 1.0),
            random.nextDouble(-1.0, 1.0),
            random.nextDouble(-1.0, 1.0),
            random.nextDouble(-1.0, 1.0)
        )
        result.normalize()
        return result
    }

    private fun randomVector(random: Random): DoubleArray {
        return DoubleArray(3) { random.nextDouble(-2.0, 2.0) }
    }

    private companion object {
        const val SEED = 20L
        const val TIMES = 50
        const val DISTANCE = 1.5
        const val TOLERANCE = 1e-5
        const val FLOAT_TOLERANCE = 1e-5f
    }
}
