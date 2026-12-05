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
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.tan
import kotlin.random.Random

/**
 * Tests of [PoseSceneRenderer] that need no OpenGL context: the `MVP = P · V · M` composition,
 * checked against the expected normalized device coordinates of a world-fixed cube seen from known
 * poses, and the atomic hand-over of [PoseSceneState] snapshots between threads.
 *
 * No `GLES20` function is called: the surface callbacks of the renderer are not exercised here.
 */
@RunWith(RobolectricTestRunner::class)
class PoseSceneRendererTest {

    @Test
    fun state_validArrays_keepsReferencesAndCountsCubes() {
        val view = FloatArray(16)
        val centers = floatArrayOf(1f, 2f, 3f, 4f, 5f, 6f)

        val state = PoseSceneState(view, centers, -1.2f)

        assertSame(view, state.viewMatrix)
        assertSame(centers, state.cubeCenters)
        assertEquals(-1.2f, state.floorZ, 0f)
        assertEquals(2, state.cubeCount)
        assertEquals(0, PoseSceneState(view, FloatArray(0), 0f).cubeCount)
    }

    @Test
    fun state_invalidArrays_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneState(FloatArray(15), FloatArray(3), 0f)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneState(FloatArray(16), FloatArray(4), 0f)
        }
    }

    @Test
    fun computeMvp_cubeInFrontOfStartPose_projectsToNdcCentreInsideDepthRange() {
        val random = Random(SEED)
        val renderer = PoseSceneRenderer()
        renderer.updateProjection(WIDTH, HEIGHT)
        val view = FloatArray(16)
        val mvp = FloatArray(16)
        repeat(TIMES) {
            val start = randomPose(random)
            val cube = cubeInFrontOf(start)

            PoseViewTransform.viewMatrix(start, 0.0, view)
            renderer.computeMvp(view, cube[0], cube[1], cube[2], mvp)

            val ndc = ndcOfModelOrigin(mvp)
            assertEquals(0.0, ndc[0], NDC_TOLERANCE)
            assertEquals(0.0, ndc[1], NDC_TOLERANCE)
            assertTrue(ndc[2] > -1.0 && ndc[2] < 1.0)
            assertEquals(expectedNdcDepth(SceneGeometry.CUBE_DISTANCE), ndc[2], NDC_TOLERANCE)
        }
    }

    @Test
    fun computeMvp_deviceYawedLeft_movesWorldFixedCubeToTheRight() {
        // a positive rotation about the device y (up) axis turns the device to the left
        val angle = Math.toRadians(10.0)
        val delta = EuclideanTransformation3D(Quaternion(doubleArrayOf(0.0, 1.0, 0.0), angle))

        val ndc = ndcOfCubeAfterMoving(delta)

        // eye position is D·(sin θ, 0, -cos θ), so x_ndc = (f / aspect)·tan θ
        assertEquals(FOCAL / ASPECT * tan(angle), ndc[0], NDC_TOLERANCE)
        assertEquals(0.0, ndc[1], NDC_TOLERANCE)
        assertTrue(ndc[0] > 0.0)
    }

    @Test
    fun computeMvp_devicePitchedUp_movesWorldFixedCubeDown() {
        // a positive rotation about the device x (right) axis tilts the viewing direction up
        val angle = Math.toRadians(10.0)
        val delta = EuclideanTransformation3D(Quaternion(doubleArrayOf(1.0, 0.0, 0.0), angle))

        val ndc = ndcOfCubeAfterMoving(delta)

        // eye position is D·(0, -sin θ, -cos θ), so y_ndc = -f·tan θ
        assertEquals(0.0, ndc[0], NDC_TOLERANCE)
        assertEquals(-FOCAL * tan(angle), ndc[1], NDC_TOLERANCE)
        assertTrue(ndc[1] < 0.0)
    }

    @Test
    fun computeMvp_deviceMovedRightAndUp_movesWorldFixedCubeLeftAndDown() {
        val delta = EuclideanTransformation3D(Quaternion(), doubleArrayOf(SHIFT_X, SHIFT_Y, 0.0))

        val ndc = ndcOfCubeAfterMoving(delta)

        // eye position is (-dx, -dy, -D)
        assertEquals(-FOCAL / ASPECT * SHIFT_X / SceneGeometry.CUBE_DISTANCE, ndc[0], NDC_TOLERANCE)
        assertEquals(-FOCAL * SHIFT_Y / SceneGeometry.CUBE_DISTANCE, ndc[1], NDC_TOLERANCE)
        assertTrue(ndc[0] < 0.0)
        assertTrue(ndc[1] < 0.0)
        assertEquals(expectedNdcDepth(SceneGeometry.CUBE_DISTANCE), ndc[2], NDC_TOLERANCE)
    }

    @Test
    fun computeMvp_deviceMovedForward_keepsCubeCentredAndCloser() {
        val delta = EuclideanTransformation3D(Quaternion(), doubleArrayOf(0.0, 0.0, -SHIFT_Z))

        val ndc = ndcOfCubeAfterMoving(delta)

        assertEquals(0.0, ndc[0], NDC_TOLERANCE)
        assertEquals(0.0, ndc[1], NDC_TOLERANCE)
        assertEquals(
            expectedNdcDepth(SceneGeometry.CUBE_DISTANCE - SHIFT_Z),
            ndc[2],
            NDC_TOLERANCE
        )
        assertTrue(ndc[2] < expectedNdcDepth(SceneGeometry.CUBE_DISTANCE))
        assertTrue(ndc[2] > -1.0)
    }

    @Test
    fun computeMvp_randomMatricesAndVertices_matchesProjectionOfViewOfTranslatedVertex() {
        val random = Random(SEED)
        val projection = FloatArray(16)
        val view = FloatArray(16)
        val mvp = FloatArray(16)
        repeat(TIMES) {
            SceneGeometry.perspective(
                random.nextDouble(30.0, 90.0).toFloat(),
                random.nextDouble(0.5, 2.0).toFloat(),
                SceneGeometry.NEAR,
                SceneGeometry.FAR,
                projection
            )
            PoseViewTransform.viewMatrix(randomPose(random), 0.0, view)
            val center = randomVector(random)
            val vertex = randomVector(random)

            PoseSceneRenderer.computeMvp(
                projection,
                view,
                center[0].toFloat(),
                center[1].toFloat(),
                center[2].toFloat(),
                mvp
            )

            // P·(V·(M·p)), one step at a time
            val world = doubleArrayOf(
                vertex[0] + center[0],
                vertex[1] + center[1],
                vertex[2] + center[2],
                1.0
            )
            val expected = multiply(projection, multiply(view, world))
            val clip = multiply(mvp, doubleArrayOf(vertex[0], vertex[1], vertex[2], 1.0))
            for (i in 0 until 4) {
                assertEquals(expected[i], clip[i], CLIP_TOLERANCE)
            }
        }
    }

    @Test
    fun computeMvp_beforeAnySurfaceSize_usesIdentityProjection() {
        val renderer = PoseSceneRenderer()
        val view = FloatArray(16)
        PoseViewTransform.viewMatrix(EuclideanTransformation3D(), 0.0, view)
        val mvp = FloatArray(16)

        renderer.computeMvp(view, 1f, 2f, 3f, mvp)

        val expected = floatArrayOf(
            1f, 0f, 0f, 0f,
            0f, 1f, 0f, 0f,
            0f, 0f, 1f, 0f,
            1f, 2f, 3f, 1f
        )
        for (i in 0 until 16) {
            assertEquals(expected[i], mvp[i], 0f)
        }
    }

    @Test
    fun updateProjection_nonPositiveSize_keepsPreviousProjection() {
        val renderer = PoseSceneRenderer()
        renderer.updateProjection(WIDTH, HEIGHT)
        val view = FloatArray(16)
        PoseViewTransform.viewMatrix(EuclideanTransformation3D(), 0.0, view)
        val expected = FloatArray(16)
        renderer.computeMvp(view, 0f, 0f, -2f, expected)

        renderer.updateProjection(0, HEIGHT)
        renderer.updateProjection(WIDTH, 0)
        renderer.updateProjection(-1, -1)

        val mvp = FloatArray(16)
        renderer.computeMvp(view, 0f, 0f, -2f, mvp)
        for (i in 0 until 16) {
            assertEquals(expected[i], mvp[i], 0f)
        }
    }

    @Test
    fun updateProjection_newAspect_changesHorizontalScaleOnly() {
        val renderer = PoseSceneRenderer()
        val view = FloatArray(16)
        PoseViewTransform.viewMatrix(EuclideanTransformation3D(), 0.0, view)
        val portrait = FloatArray(16)
        val landscape = FloatArray(16)

        renderer.updateProjection(WIDTH, HEIGHT)
        renderer.computeMvp(view, 0f, 0f, 0f, portrait)
        renderer.updateProjection(HEIGHT, WIDTH)
        renderer.computeMvp(view, 0f, 0f, 0f, landscape)

        assertEquals(FOCAL / ASPECT, portrait[0].toDouble(), NDC_TOLERANCE)
        assertEquals(FOCAL * ASPECT, landscape[0].toDouble(), NDC_TOLERANCE)
        assertEquals(FOCAL, portrait[5].toDouble(), NDC_TOLERANCE)
        assertEquals(FOCAL, landscape[5].toDouble(), NDC_TOLERANCE)
    }

    @Test
    fun computeMvp_shortOrAliasedArrays_throws() {
        val projection = FloatArray(16)
        val view = FloatArray(16)
        val result = FloatArray(16)

        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneRenderer.computeMvp(FloatArray(15), view, 0f, 0f, 0f, result)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneRenderer.computeMvp(projection, FloatArray(15), 0f, 0f, 0f, result)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneRenderer.computeMvp(projection, view, 0f, 0f, 0f, FloatArray(15))
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneRenderer.computeMvp(projection, view, 0f, 0f, 0f, projection)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneRenderer.computeMvp(projection, view, 0f, 0f, 0f, view)
        }
        assertThrows(IllegalArgumentException::class.java) {
            PoseSceneRenderer().computeMvp(view, 0f, 0f, 0f, view)
        }
    }

    @Test
    fun setState_stateAndNull_isReturnedByCurrentState() {
        val renderer = PoseSceneRenderer()
        assertNull(renderer.currentState())

        val first = stateFilledWith(1f)
        renderer.setState(first)
        assertSame(first, renderer.currentState())

        val second = stateFilledWith(2f)
        renderer.setState(second)
        assertSame(second, renderer.currentState())

        renderer.setState(null)
        assertNull(renderer.currentState())
    }

    @Test
    fun setState_fromAnotherThread_isSeenAsAWholeSnapshot() {
        val renderer = PoseSceneRenderer()
        val first = stateFilledWith(1f)
        val second = stateFilledWith(2f)
        renderer.setState(first)

        val started = CountDownLatch(1)
        val stop = AtomicBoolean(false)
        val writer = Thread {
            started.countDown()
            var useSecond = true
            while (!stop.get()) {
                renderer.setState(if (useSecond) second else first)
                useSecond = !useSecond
            }
        }
        writer.start()
        try {
            assertTrue(started.await(TIMEOUT_SECONDS, TimeUnit.SECONDS))

            var seenFirst = 0
            var seenSecond = 0
            repeat(READS) {
                // one read per frame, as onDrawFrame does
                val snapshot = checkNotNull(renderer.currentState())
                assertTrue(snapshot === first || snapshot === second)
                val expected = if (snapshot === first) 1f else 2f
                if (snapshot === first) seenFirst++ else seenSecond++
                // every element belongs to the same snapshot: never a mix of both
                for (value in snapshot.viewMatrix) {
                    assertEquals(expected, value, 0f)
                }
                for (value in snapshot.cubeCenters) {
                    assertEquals(expected, value, 0f)
                }
                assertEquals(expected, snapshot.floorZ, 0f)
            }
            assertEquals(READS, seenFirst + seenSecond)
        } finally {
            stop.set(true)
            writer.join(TimeUnit.SECONDS.toMillis(TIMEOUT_SECONDS))
        }
        assertTrue(!writer.isAlive)
    }

    /**
     * Places a cube in front of a random start pose, moves the device by [delta] expressed in the
     * start device frame (`T = T0 · Δ`) and returns the NDC at which the cube centre is drawn.
     */
    private fun ndcOfCubeAfterMoving(delta: EuclideanTransformation3D): DoubleArray {
        val renderer = PoseSceneRenderer()
        renderer.updateProjection(WIDTH, HEIGHT)
        val start = randomPose(Random(SEED))
        val cube = cubeInFrontOf(start)
        val pose = compose(start, delta)
        val view = FloatArray(16)
        val mvp = FloatArray(16)

        PoseViewTransform.viewMatrix(pose, 0.0, view)
        renderer.computeMvp(view, cube[0], cube[1], cube[2], mvp)

        // the cube did not move in the world: it is still in front of the start pose
        val again = cubeInFrontOf(start)
        assertEquals(cube[0], again[0], 0f)
        assertEquals(cube[1], again[1], 0f)
        assertEquals(cube[2], again[2], 0f)
        return ndcOfModelOrigin(mvp)
    }

    private fun cubeInFrontOf(pose: EuclideanTransformation3D): FloatArray {
        val point = DoubleArray(3)
        PoseViewTransform.pointInFront(pose, SceneGeometry.CUBE_DISTANCE, point)
        return floatArrayOf(point[0].toFloat(), point[1].toFloat(), point[2].toFloat())
    }

    /**
     * Composes `T0 · Δ = [R0·RΔ | t0 + R0·tΔ]` independently of [PoseViewTransform].
     */
    private fun compose(
        start: EuclideanTransformation3D,
        delta: EuclideanTransformation3D
    ): EuclideanTransformation3D {
        val q0 = start.rotation.toQuaternion()
        val rotated = InhomogeneousPoint3D()
        q0.rotate(
            InhomogeneousPoint3D(delta.translationX, delta.translationY, delta.translationZ),
            rotated
        )
        val q = Quaternion()
        Quaternion.product(q0, delta.rotation.toQuaternion(), q)
        return EuclideanTransformation3D(
            q,
            doubleArrayOf(
                start.translationX + rotated.inhomX,
                start.translationY + rotated.inhomY,
                start.translationZ + rotated.inhomZ
            )
        )
    }

    /**
     * NDC of the model origin: the last column of the MVP divided by its w.
     */
    private fun ndcOfModelOrigin(mvp: FloatArray): DoubleArray {
        val w = mvp[15].toDouble()
        assertTrue(w > 0.0)
        return doubleArrayOf(mvp[12] / w, mvp[13] / w, mvp[14] / w)
    }

    /**
     * NDC depth of a point at a distance in front of the camera, from the projection equations.
     */
    private fun expectedNdcDepth(distance: Double): Double {
        val near = SceneGeometry.NEAR.toDouble()
        val far = SceneGeometry.FAR.toDouble()
        val clipZ = (far + near) / (near - far) * -distance + 2.0 * far * near / (near - far)
        return clipZ / distance
    }

    private fun multiply(matrix: FloatArray, vector: DoubleArray): DoubleArray {
        val result = DoubleArray(4)
        for (row in 0 until 4) {
            for (column in 0 until 4) {
                result[row] += matrix[4 * column + row] * vector[column]
            }
        }
        return result
    }

    private fun stateFilledWith(value: Float) =
        PoseSceneState(FloatArray(16) { value }, FloatArray(6) { value }, value)

    private fun randomPose(random: Random): EuclideanTransformation3D {
        val axis = randomVector(random)
        val norm = Math.sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
        for (i in axis.indices) {
            axis[i] /= norm
        }
        val q = Quaternion(axis, random.nextDouble(-Math.PI, Math.PI))
        return EuclideanTransformation3D(q, randomVector(random))
    }

    private fun randomVector(random: Random) = doubleArrayOf(
        random.nextDouble(-2.0, 2.0),
        random.nextDouble(-2.0, 2.0),
        random.nextDouble(-2.0, 2.0)
    )

    private companion object {
        const val SEED = 20
        const val TIMES = 50
        const val READS = 100_000
        const val TIMEOUT_SECONDS = 10L
        const val WIDTH = 1080
        const val HEIGHT = 1920
        const val ASPECT = WIDTH.toDouble() / HEIGHT.toDouble()
        const val SHIFT_X = 0.3
        const val SHIFT_Y = 0.2
        const val SHIFT_Z = 0.5
        const val NDC_TOLERANCE = 1e-4
        const val CLIP_TOLERANCE = 1e-3

        /**
         * `1 / tan(fovY / 2)`: NDC y per unit of `y / distance`.
         */
        val FOCAL = 1.0 / tan(Math.toRadians(SceneGeometry.FOV_Y_DEGREES.toDouble()) / 2.0)
    }
}
