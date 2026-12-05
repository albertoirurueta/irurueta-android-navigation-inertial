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

import com.irurueta.android.glutils.CameraToOpenGlHelper
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.InhomogeneousPoint3D
import com.irurueta.geometry.PinholeCamera
import com.irurueta.geometry.PinholeCameraIntrinsicParameters
import com.irurueta.geometry.Point3D
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertThrows
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.tan
import kotlin.random.Random

/**
 * Tests of [PoseCubeCamera] against the real `CameraToOpenGlHelper` of irurueta-android-glutils:
 * the camera it creates must make the helper return the view matrix of [PoseViewTransform], and
 * the cube position must place the cube at the anchor given the way `CubeRenderer` builds its
 * model matrix.
 *
 * Robolectric is needed because the helper uses `android.opengl.Matrix`.
 */
@RunWith(RobolectricTestRunner::class)
class PoseCubeCameraTest {

    @Test
    fun createCamera_identityPose_helperReturnsIdentityModelView() {
        val camera = PoseCubeCamera.createCamera(EuclideanTransformation3D(), 0.0, WIDTH, HEIGHT)

        val modelView = CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera)

        val expected = FloatArray(MATRIX_SIZE)
        PoseViewTransform.viewMatrix(EuclideanTransformation3D(), 0.0, expected)
        assertArrayEquals(expected, modelView, FLOAT_TOLERANCE)
        assertArrayEquals(IDENTITY, modelView, FLOAT_TOLERANCE)
    }

    @Test
    fun createCamera_identityPoseAndDisplayRotations_helperReturnsViewMatrix() {
        for (displayRotation in DISPLAY_ROTATIONS) {
            val pose = EuclideanTransformation3D()

            val camera = PoseCubeCamera.createCamera(pose, displayRotation, WIDTH, HEIGHT)

            assertHelperMatchesViewMatrix(pose, displayRotation, camera)
        }
    }

    @Test
    fun createCamera_translatedPose_helperReturnsViewMatrix() {
        val pose = EuclideanTransformation3D(Quaternion(), doubleArrayOf(1.0, -2.0, 0.5))

        val camera = PoseCubeCamera.createCamera(pose, 0.0, WIDTH, HEIGHT)

        assertHelperMatchesViewMatrix(pose, 0.0, camera)
        // the device moved by t, so the world origin is seen at -t
        val modelView = CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera)
        assertArrayEquals(
            doubleArrayOf(-1.0, 2.0, -0.5),
            apply(modelView, doubleArrayOf(0.0, 0.0, 0.0)),
            TOLERANCE
        )
    }

    @Test
    fun createCamera_randomPosesAndDisplayRotations_helperReturnsViewMatrix() {
        val random = Random(SEED)
        repeat(TIMES) {
            val pose = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            for (displayRotation in DISPLAY_ROTATIONS) {
                val camera = PoseCubeCamera.createCamera(pose, displayRotation, WIDTH, HEIGHT)

                assertHelperMatchesViewMatrix(pose, displayRotation, camera)
            }
        }
    }

    @Test
    fun createCamera_nonUnitQuaternionPose_helperReturnsViewMatrix() {
        val random = Random(SEED)
        val rotation = randomQuaternion(random)
        val scaled = Quaternion(
            rotation.a * SCALE,
            rotation.b * SCALE,
            rotation.c * SCALE,
            rotation.d * SCALE
        )
        val translation = randomVector(random)
        val pose = EuclideanTransformation3D(rotation, translation)

        val camera = PoseCubeCamera.createCamera(
            EuclideanTransformation3D(scaled, translation),
            DISPLAY_ROTATIONS[1],
            WIDTH,
            HEIGHT
        )

        assertHelperMatchesViewMatrix(pose, DISPLAY_ROTATIONS[1], camera)
    }

    @Test
    fun createCamera_anySize_hasSquarePixelsAndCentredPrincipalPoint() {
        val camera = PoseCubeCamera.createCamera(EuclideanTransformation3D(), 0.0, WIDTH, HEIGHT)

        val intrinsics = camera.intrinsicParameters
        val focalLength =
            HEIGHT / 2.0 / tan(Math.toRadians(SceneGeometry.FOV_Y_DEGREES.toDouble()) / 2.0)
        assertEquals(
            SceneGeometry.focalLengthPixels(SceneGeometry.FOV_Y_DEGREES.toDouble(), HEIGHT),
            focalLength,
            TOLERANCE
        )
        assertEquals(focalLength, intrinsics.horizontalFocalLength, TOLERANCE)
        assertEquals(focalLength, intrinsics.verticalFocalLength, TOLERANCE)
        assertEquals(WIDTH / 2.0, intrinsics.horizontalPrincipalPoint, TOLERANCE)
        assertEquals(HEIGHT / 2.0, intrinsics.verticalPrincipalPoint, TOLERANCE)
        assertEquals(0.0, intrinsics.skewness, TOLERANCE)
    }

    @Test
    fun createCamera_calledTwice_returnsNewCameraEachTime() {
        val pose = EuclideanTransformation3D()

        val first = PoseCubeCamera.createCamera(pose, 0.0, WIDTH, HEIGHT)
        val second = PoseCubeCamera.createCamera(pose, 0.0, WIDTH, HEIGHT)

        assertNotSame(first, second)
    }

    @Test
    fun createCamera_anyPose_doesNotModifyPose() {
        val random = Random(SEED)
        val rotation = randomQuaternion(random)
        val translation = randomVector(random)
        val pose = EuclideanTransformation3D(Quaternion(rotation), translation.copyOf())

        PoseCubeCamera.createCamera(pose, DISPLAY_ROTATIONS[1], WIDTH, HEIGHT)

        val after = pose.rotation.toQuaternion()
        assertArrayEquals(
            doubleArrayOf(rotation.a, rotation.b, rotation.c, rotation.d),
            doubleArrayOf(after.a, after.b, after.c, after.d),
            0.0
        )
        assertArrayEquals(translation, pose.translation, 0.0)
    }

    @Test
    fun createCamera_nonPositiveWidth_throwsIllegalArgumentException() {
        val pose = EuclideanTransformation3D()

        assertThrows(IllegalArgumentException::class.java) {
            PoseCubeCamera.createCamera(pose, 0.0, 0, HEIGHT)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseCubeCamera.createCamera(pose, 0.0, -1, HEIGHT)
        }
    }

    @Test
    fun createCamera_nonPositiveHeight_throwsIllegalArgumentException() {
        val pose = EuclideanTransformation3D()

        assertThrows(IllegalArgumentException::class.java) {
            PoseCubeCamera.createCamera(pose, 0.0, WIDTH, 0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseCubeCamera.createCamera(pose, 0.0, WIDTH, -1)
        }
    }

    @Test
    fun cubePosition_anchor_returnsMinusAnchor() {
        val anchor = doubleArrayOf(1.0, -2.0, 3.0)

        val position = PoseCubeCamera.cubePosition(anchor)

        assertEquals(-1.0, position.inhomX, 0.0)
        assertEquals(2.0, position.inhomY, 0.0)
        assertEquals(-3.0, position.inhomZ, 0.0)
        assertArrayEquals(doubleArrayOf(1.0, -2.0, 3.0), anchor, 0.0)
    }

    @Test
    fun cubePosition_shortAnchor_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseCubeCamera.cubePosition(DoubleArray(2))
        }
    }

    @Test
    fun cubePosition_pointInFrontOfFirstPose_putsCubeInFrontInEyeCoordinates() {
        val random = Random(SEED)
        repeat(TIMES) {
            val first = EuclideanTransformation3D(randomQuaternion(random), randomVector(random))
            val anchor = DoubleArray(PoseViewTransform.POINT_SIZE)
            PoseViewTransform.pointInFront(first, DISTANCE, anchor)

            val position = PoseCubeCamera.cubePosition(anchor)
            val camera = PoseCubeCamera.createCamera(first, 0.0, WIDTH, HEIGHT)

            // CubeRenderer draws the cube centre (model origin) at modelView * model * origin
            val modelView = CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera)
            val eye = apply(modelView, apply(cubeRendererModelMatrix(position), ORIGIN))
            assertArrayEquals(doubleArrayOf(0.0, 0.0, -DISTANCE), eye, TOLERANCE)
        }
    }

    @Test
    fun cubePosition_deviceMovedToTheRight_cubeMovesToTheLeftInEyeCoordinates() {
        val first = EuclideanTransformation3D()
        val anchor = DoubleArray(PoseViewTransform.POINT_SIZE)
        PoseViewTransform.pointInFront(first, DISTANCE, anchor)
        val position = PoseCubeCamera.cubePosition(anchor)
        val moved = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.5, 0.0, 0.0))

        val camera = PoseCubeCamera.createCamera(moved, 0.0, WIDTH, HEIGHT)

        val modelView = CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera)
        val eye = apply(modelView, apply(cubeRendererModelMatrix(position), ORIGIN))
        assertArrayEquals(doubleArrayOf(-0.5, 0.0, -DISTANCE), eye, TOLERANCE)
    }

    /**
     * Documents the convention of the helper that [PoseCubeCamera] relies on: for a camera with
     * rotation `Rc` and centre `C` the model-view matrix is `[Rcᵀ | C]`, i.e. the inverse rotation
     * with the centre itself as translation, and not the world-to-camera matrix `[Rc | -Rc·C]`.
     */
    @Test
    fun helper_cameraWithRotationAndCentre_returnsInverseRotationAndCentreAsTranslation() {
        val random = Random(SEED)
        val rotation = randomQuaternion(random)
        val centre = randomVector(random)
        val camera = PinholeCamera(
            PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, 0.0, 0.0, 0.0),
            rotation,
            InhomogeneousPoint3D(centre[0], centre[1], centre[2])
        )

        val modelView = CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera)

        // row-major elements of Rc; column-major GL block (column, row) holds Rc(column, row)
        val r = rotation.asInhomogeneousMatrix()
        for (row in 0 until 3) {
            for (column in 0 until 3) {
                assertEquals(
                    r.getElementAt(column, row),
                    modelView[4 * column + row].toDouble(),
                    TOLERANCE
                )
            }
            assertEquals(centre[row], modelView[12 + row].toDouble(), TOLERANCE)
        }
    }

    private fun assertHelperMatchesViewMatrix(
        pose: EuclideanTransformation3D,
        displayRotation: Double,
        camera: PinholeCamera
    ) {
        val expected = FloatArray(MATRIX_SIZE)
        PoseViewTransform.viewMatrix(pose, displayRotation, expected)

        val modelView = CameraToOpenGlHelper.computeModelViewMatrixAndReturnNew(camera)

        assertArrayEquals(expected, modelView, FLOAT_TOLERANCE)
    }

    /**
     * Builds the model matrix exactly as `CubeRenderer.onDrawFrame` does for an identity cube
     * rotation: identity translated by minus the cube position.
     */
    private fun cubeRendererModelMatrix(cubePosition: Point3D): FloatArray {
        val result = FloatArray(MATRIX_SIZE)
        android.opengl.Matrix.setIdentityM(result, 0)
        android.opengl.Matrix.translateM(
            result,
            0,
            -cubePosition.inhomX.toFloat(),
            -cubePosition.inhomY.toFloat(),
            -cubePosition.inhomZ.toFloat()
        )
        return result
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
        const val SEED = 6L
        const val TIMES = 50
        const val WIDTH = 1080
        const val HEIGHT = 1920
        const val MATRIX_SIZE = 16
        const val DISTANCE = 1.5
        const val SCALE = 3.0
        const val FOCAL_LENGTH = 1000.0
        const val TOLERANCE = 1e-5
        const val FLOAT_TOLERANCE = 1e-5f

        val ORIGIN = doubleArrayOf(0.0, 0.0, 0.0)

        val DISPLAY_ROTATIONS = doubleArrayOf(0.0, Math.PI / 2.0, Math.PI, 3.0 * Math.PI / 2.0)

        val IDENTITY = floatArrayOf(
            1f, 0f, 0f, 0f,
            0f, 1f, 0f, 0f,
            0f, 0f, 1f, 0f,
            0f, 0f, 0f, 1f
        )
    }
}
