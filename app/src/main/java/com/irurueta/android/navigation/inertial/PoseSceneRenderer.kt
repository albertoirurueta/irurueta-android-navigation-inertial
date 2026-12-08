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

import android.graphics.Color
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.util.Log
import com.irurueta.android.glutils.CameraConverter
import com.irurueta.geometry.CameraException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.concurrent.atomic.AtomicReference
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * OpenGL ES 2.0 renderer of the world-fixed scene of the 6DoF screen: a horizontal floor grid and
 * one cube per requested centre.
 *
 * ## Frames and equations
 *
 * The scene lives in the start frame of the pose estimator (z up, meters; see [SceneGeometry]).
 * Every vertex `p` of a model is drawn at
 *
 * ```
 * p_clip = MVP · p        MVP = P · V · M
 * ```
 *
 * - `M` is the model matrix, here a pure translation: the cube of [SceneGeometry.cubeTriangles] is
 *   centred at its origin and is moved to each centre of [PoseSceneState.cubeCenters]; the grid of
 *   [SceneGeometry.gridLines] is built at height 0 and moved to `(0, 0, floorZ)`.
 * - `V` is the view matrix `D(ρ) · T⁻¹` (start frame to eye frame; see [PoseViewTransform]). It is
 *   the only term that changes with the device pose `T`.
 * - `P` is the perspective projection with a vertical field of view of
 *   [SceneGeometry.FOV_Y_DEGREES] and the aspect ratio of the surface.
 *
 * `P · V` is not computed here: it is the model-view-projection matrix that `CameraConverter`
 * (irurueta-android-glutils) derives from the pinhole camera of the snapshot
 * ([PoseSceneState.camera], built by [PoseCamera.createCamera]), with the clipping planes
 * [SceneGeometry.NEAR] and [SceneGeometry.FAR]. It is the same camera path `CubeTextureView` uses,
 * so both render modes of the screen share one conversion from the pose to OpenGL.
 *
 * After the division by `w_clip`, the normalized device coordinates are in `[-1, 1]`: x to the
 * right of the surface, y to its top, and z from the near (-1) to the far (+1) plane. Since `M`
 * and the vertices are constant and only `V` follows the pose, the cubes and the floor appear
 * fixed in the world while the device rotates and translates. [computeMvp] holds the product with
 * `M` and has no OpenGL dependency.
 *
 * ## Drawing
 *
 * A single shader program draws everything with a uniform colour
 * (`gl_Position = u_Mvp · a_Position`, `gl_FragColor = u_Color`). The grid is drawn as
 * `GL_LINES`; each cube is drawn face by face (`GL_TRIANGLES`, 6 vertices per face) with one
 * colour per face, which is what makes its orientation readable without lighting. Depth testing
 * resolves occlusion.
 *
 * ## Threading
 *
 * `onSurfaceCreated`, `onSurfaceChanged` and `onDrawFrame` run on the GL thread of the
 * view (the renderer interface of [GLSurfaceView] is the one `GLTextureView` of
 * irurueta-android-glutils takes). [setState] is the only entry point for other threads: it atomically swaps the
 * reference to an immutable [PoseSceneState]. [onDrawFrame] reads that reference exactly once per
 * frame, so a frame is drawn entirely from one snapshot and can never show a partially updated
 * rotation. All other fields are only touched on the GL thread, including the `CameraConverter`:
 * it updates its matrices in place when it is given a camera, so it is fed from the snapshot inside
 * the frame that draws it and never from another thread.
 *
 * With no snapshot (before the first pose, or after `setState(null)`) a frame only clears the
 * surface. No memory is allocated per frame.
 */
internal class PoseSceneRenderer : GLSurfaceView.Renderer {

    /**
     * Snapshot to draw. Written by any thread through [setState], read once per frame by the GL
     * thread.
     */
    private val state = AtomicReference<PoseSceneState?>()

    /**
     * Converts the camera of a snapshot into `P · V`. Created for the size of the surface by
     * [updateViewport]; `null` until then. Only used on the GL thread.
     */
    private var converter: CameraConverter? = null

    /**
     * Snapshot whose camera [converter] currently holds, so that a snapshot drawn on several
     * frames is converted once.
     */
    private var convertedState: PoseSceneState? = null

    /**
     * Reusable `MVP` matrix of the model being drawn, column-major.
     */
    private val mvp = FloatArray(SceneGeometry.MATRIX_SIZE)

    /**
     * Vertices of the floor grid at height 0, as line segments.
     */
    private val gridVertices: FloatBuffer

    /**
     * Number of vertices in [gridVertices].
     */
    private val gridVertexCount: Int

    /**
     * Vertices of a cube centred at the origin, as triangles, two per face.
     */
    private val cubeVertices: FloatBuffer

    /**
     * Handle of the linked shader program, or 0 when there is none (before the surface is created
     * or when the shaders failed to build).
     */
    private var program = 0

    /**
     * Location of the `a_Position` vertex attribute in [program].
     */
    private var positionHandle = 0

    /**
     * Location of the `u_Mvp` uniform in [program].
     */
    private var mvpHandle = 0

    /**
     * Location of the `u_Color` uniform in [program].
     */
    private var colorHandle = 0

    init {
        val grid = SceneGeometry.gridLines(
            halfExtent = SceneGeometry.GRID_HALF_EXTENT,
            step = SceneGeometry.GRID_STEP,
            z = 0f
        )
        gridVertices = toBuffer(grid)
        gridVertexCount = grid.size / SceneGeometry.COORDINATES_PER_VERTEX
        cubeVertices = toBuffer(SceneGeometry.cubeTriangles(SceneGeometry.CUBE_SIZE))
    }

    /**
     * Publishes the snapshot to be drawn from the next frame on.
     *
     * This is the only function of the renderer that may be called from a thread other than the
     * GL thread. The reference is swapped atomically, so the GL thread sees either the previous
     * snapshot or this one as a whole. The snapshot must not be modified afterwards.
     *
     * @param state snapshot to draw, or `null` to draw nothing (frames then only clear the
     * surface).
     */
    fun setState(state: PoseSceneState?) {
        this.state.set(state)
    }

    /**
     * Builds the shader program and sets the fixed OpenGL state. Called on the GL thread when the
     * surface is created or recreated (the previous OpenGL context and its program are lost then,
     * so everything is rebuilt).
     *
     * If the shaders fail to compile or link, the error is logged and frames only clear the
     * surface.
     *
     * @param gl unused OpenGL ES 1.x interface; OpenGL ES 2.0 is used through [GLES20].
     * @param config configuration of the surface. Not used.
     */
    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(CLEAR_COLOR[0], CLEAR_COLOR[1], CLEAR_COLOR[2], CLEAR_COLOR[3])
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
        GLES20.glLineWidth(GRID_LINE_WIDTH)

        program = buildProgram()
        if (program != 0) {
            positionHandle = GLES20.glGetAttribLocation(program, POSITION_ATTRIBUTE)
            mvpHandle = GLES20.glGetUniformLocation(program, MVP_UNIFORM)
            colorHandle = GLES20.glGetUniformLocation(program, COLOR_UNIFORM)
        }
    }

    /**
     * Sets the viewport to the whole surface and prepares the camera conversion for its size.
     * Called on the GL thread when the surface is created and whenever its size changes (for
     * example on a rotation of the display).
     *
     * @param gl unused OpenGL ES 1.x interface.
     * @param width width of the surface, in pixels.
     * @param height height of the surface, in pixels.
     */
    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        updateViewport(width, height)
    }

    /**
     * Draws one frame on the GL thread: clears the surface and, if there is a snapshot, draws the
     * floor grid translated to its height and one cube per centre, each with
     * `MVP = P · V · M`.
     *
     * The snapshot reference is read once at the start, so the whole frame uses one camera.
     *
     * @param gl unused OpenGL ES 1.x interface.
     */
    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)

        val snapshot = currentState() ?: return
        if (program == 0) {
            return
        }

        val viewProjection = viewProjection(snapshot) ?: return

        GLES20.glUseProgram(program)
        GLES20.glEnableVertexAttribArray(positionHandle)

        drawGrid(snapshot, viewProjection)
        drawCubes(snapshot, viewProjection)

        GLES20.glDisableVertexAttribArray(positionHandle)
    }

    /**
     * Returns the snapshot that a frame starting now would draw.
     *
     * It is a single atomic read of the reference set by [setState]; [onDrawFrame] calls it once
     * per frame.
     *
     * @return the last snapshot published with [setState], or `null` if there is none.
     */
    internal fun currentState(): PoseSceneState? = state.get()

    /**
     * Prepares the conversion of cameras for a surface size: a new `CameraConverter` with that
     * viewport and the clipping planes [SceneGeometry.NEAR] and [SceneGeometry.FAR]. It makes no
     * OpenGL call.
     *
     * A surface with a non-positive dimension cannot be converted for; the previous converter is
     * then kept.
     *
     * @param width width of the surface, in pixels.
     * @param height height of the surface, in pixels.
     */
    internal fun updateViewport(width: Int, height: Int) {
        if (width <= 0 || height <= 0) {
            return
        }
        val converter = CameraConverter(width, height)
        converter.isModelViewProjectionMatrixComputationEnabled = true
        converter.setNearFarPlanes(SceneGeometry.NEAR, SceneGeometry.FAR)
        this.converter = converter
        convertedState = null
    }

    /**
     * Gets `P · V` for a snapshot: the model-view-projection matrix that `CameraConverter`
     * computes from the camera of the snapshot. The camera is converted the first time the
     * snapshot is seen; this modifies the internal state of the camera (it is normalized and
     * decomposed), which is why a published snapshot belongs to the GL thread.
     *
     * @param snapshot snapshot being drawn.
     * @return column-major 4x4 matrix owned by the converter, valid until the next call, or
     * `null` when the surface has no size yet or the camera is numerically degenerate.
     */
    internal fun viewProjection(snapshot: PoseSceneState): FloatArray? {
        val converter = converter ?: return null
        if (snapshot !== convertedState) {
            try {
                converter.camera = snapshot.camera
            } catch (_: CameraException) {
                return null
            }
            convertedState = snapshot
        }
        return converter.modelViewProjectionMatrix
    }

    /**
     * Computes `MVP = P · V · M` for a snapshot, with the viewport of this renderer, for a model
     * translated to a point of the start frame. See the companion [computeMvp] for the equations.
     *
     * @param snapshot snapshot whose camera gives `P · V`.
     * @param x x coordinate of the model origin in the start frame, in meters.
     * @param y y coordinate of the model origin in the start frame, in meters.
     * @param z z coordinate of the model origin in the start frame, in meters.
     * @param result array of at least [SceneGeometry.MATRIX_SIZE] elements where `MVP` is stored,
     * column-major.
     * @return `true` if the matrix was computed, `false` when [viewProjection] gives none.
     * @throws IllegalArgumentException if [result] has fewer than [SceneGeometry.MATRIX_SIZE]
     * elements.
     */
    internal fun computeMvp(
        snapshot: PoseSceneState,
        x: Float,
        y: Float,
        z: Float,
        result: FloatArray
    ): Boolean {
        val viewProjection = viewProjection(snapshot) ?: return false
        computeMvp(viewProjection, x, y, z, result)
        return true
    }

    /**
     * Draws the floor grid of a snapshot, translated to `(0, 0, floorZ)`.
     *
     * @param snapshot snapshot being drawn.
     * @param viewProjection `P · V` of the snapshot, column-major.
     */
    private fun drawGrid(snapshot: PoseSceneState, viewProjection: FloatArray) {
        computeMvp(viewProjection, 0f, 0f, snapshot.floorZ, mvp)
        GLES20.glUniformMatrix4fv(mvpHandle, 1, false, mvp, 0)
        GLES20.glUniform4fv(colorHandle, 1, GRID_COLOR, 0)
        gridVertices.position(0)
        GLES20.glVertexAttribPointer(
            positionHandle,
            SceneGeometry.COORDINATES_PER_VERTEX,
            GLES20.GL_FLOAT,
            false,
            0,
            gridVertices
        )
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, gridVertexCount)
    }

    /**
     * Draws one cube per centre of a snapshot, each face with its own colour.
     *
     * @param snapshot snapshot being drawn.
     * @param viewProjection `P · V` of the snapshot, column-major.
     */
    private fun drawCubes(snapshot: PoseSceneState, viewProjection: FloatArray) {
        cubeVertices.position(0)
        GLES20.glVertexAttribPointer(
            positionHandle,
            SceneGeometry.COORDINATES_PER_VERTEX,
            GLES20.GL_FLOAT,
            false,
            0,
            cubeVertices
        )
        val centers = snapshot.cubeCenters
        for (i in 0 until snapshot.cubeCount) {
            val offset = i * SceneGeometry.COORDINATES_PER_VERTEX
            computeMvp(
                viewProjection,
                centers[offset],
                centers[offset + 1],
                centers[offset + 2],
                mvp
            )
            GLES20.glUniformMatrix4fv(mvpHandle, 1, false, mvp, 0)
            for (face in 0 until CUBE_FACE_COUNT) {
                GLES20.glUniform4fv(colorHandle, 1, CUBE_FACE_COLORS, face * COLOR_SIZE)
                GLES20.glDrawArrays(
                    GLES20.GL_TRIANGLES,
                    face * VERTICES_PER_FACE,
                    VERTICES_PER_FACE
                )
            }
        }
    }

    /**
     * Compiles both shaders and links them into a program.
     *
     * @return the handle of the program, or 0 if a shader did not compile or the program did not
     * link (the reason is logged).
     */
    private fun buildProgram(): Int {
        val vertexShader = compileShader(GLES20.GL_VERTEX_SHADER, VERTEX_SHADER)
        val fragmentShader = compileShader(GLES20.GL_FRAGMENT_SHADER, FRAGMENT_SHADER)
        if (vertexShader == 0 || fragmentShader == 0) {
            return 0
        }

        val handle = GLES20.glCreateProgram()
        if (handle == 0) {
            Log.e(TAG, "Could not create the shader program")
            return 0
        }
        GLES20.glAttachShader(handle, vertexShader)
        GLES20.glAttachShader(handle, fragmentShader)
        GLES20.glLinkProgram(handle)

        val status = IntArray(1)
        GLES20.glGetProgramiv(handle, GLES20.GL_LINK_STATUS, status, 0)
        if (status[0] == 0) {
            Log.e(TAG, "Could not link the shader program: ${GLES20.glGetProgramInfoLog(handle)}")
            GLES20.glDeleteProgram(handle)
            return 0
        }
        return handle
    }

    /**
     * Compiles a shader.
     *
     * @param type kind of shader: `GL_VERTEX_SHADER` or `GL_FRAGMENT_SHADER`.
     * @param source GLSL source code of the shader.
     * @return the handle of the shader, or 0 if it did not compile (the reason is logged).
     */
    private fun compileShader(type: Int, source: String): Int {
        val handle = GLES20.glCreateShader(type)
        if (handle == 0) {
            Log.e(TAG, "Could not create a shader of type $type")
            return 0
        }
        GLES20.glShaderSource(handle, source)
        GLES20.glCompileShader(handle)

        val status = IntArray(1)
        GLES20.glGetShaderiv(handle, GLES20.GL_COMPILE_STATUS, status, 0)
        if (status[0] == 0) {
            Log.e(TAG, "Could not compile a shader: ${GLES20.glGetShaderInfoLog(handle)}")
            GLES20.glDeleteShader(handle)
            return 0
        }
        return handle
    }

    companion object {

        /**
         * Computes the matrix `MVP = PV · M` of a model translated to `(x, y, z)`, from
         * `PV = P · V`.
         *
         * `M` is the translation
         *
         * ```
         *     | 1 0 0 x |
         * M = | 0 1 0 y |
         *     | 0 0 1 z |
         *     | 0 0 0 1 |
         * ```
         *
         * so, with `PVᵢ` the columns of `PV`, the product needs no general multiplication:
         *
         * ```
         * MVP = [ PV₀   PV₁   PV₂   x·PV₀ + y·PV₁ + z·PV₂ + PV₃ ]
         * ```
         *
         * The last column is the clip position of the model origin; dividing its x, y, z by its w
         * gives the normalized device coordinates at which the centre of the model is drawn.
         *
         * `V` maps the start frame of the pose estimator into the eye frame and `P` the eye frame
         * into clip space; `(x, y, z)` is in the start frame, in meters. Matrices are column-major
         * (`m[4 * column + row]`). The function is pure Kotlin, allocates nothing and makes no
         * OpenGL call.
         *
         * @param viewProjection 4x4 matrix `PV = P · V`.
         * @param x x coordinate of the model origin in the start frame, in meters.
         * @param y y coordinate of the model origin in the start frame, in meters.
         * @param z z coordinate of the model origin in the start frame, in meters.
         * @param result array of at least [SceneGeometry.MATRIX_SIZE] elements where `MVP` is
         * stored. It may be [viewProjection] itself.
         * @throws IllegalArgumentException if an array has fewer than
         * [SceneGeometry.MATRIX_SIZE] elements.
         */
        internal fun computeMvp(
            viewProjection: FloatArray,
            x: Float,
            y: Float,
            z: Float,
            result: FloatArray
        ) {
            require(viewProjection.size >= SceneGeometry.MATRIX_SIZE) {
                "viewProjection must have at least ${SceneGeometry.MATRIX_SIZE} elements"
            }
            require(result.size >= SceneGeometry.MATRIX_SIZE) {
                "result must have at least ${SceneGeometry.MATRIX_SIZE} elements"
            }

            if (result !== viewProjection) {
                viewProjection.copyInto(result, 0, 0, SceneGeometry.MATRIX_SIZE)
            }
            // last column of PV · M: x·PV₀ + y·PV₁ + z·PV₂ + PV₃
            val last = MATRIX_DIMENSION * (MATRIX_DIMENSION - 1)
            for (row in 0 until MATRIX_DIMENSION) {
                result[last + row] += x * result[row] +
                    y * result[MATRIX_DIMENSION + row] +
                    z * result[2 * MATRIX_DIMENSION + row]
            }
        }

        /**
         * Copies vertex coordinates into a direct buffer in native byte order, as required by
         * `glVertexAttribPointer`.
         *
         * @param values coordinates to copy.
         * @return a direct buffer holding [values], positioned at its start.
         */
        private fun toBuffer(values: FloatArray): FloatBuffer {
            val buffer = ByteBuffer.allocateDirect(values.size * Float.SIZE_BYTES)
                .order(ByteOrder.nativeOrder())
                .asFloatBuffer()
            buffer.put(values)
            buffer.position(0)
            return buffer
        }

        /**
         * Tag of the log messages of this class.
         */
        private const val TAG = "PoseSceneRenderer"

        /**
         * Number of rows and of columns of a homogeneous 3D matrix.
         */
        private const val MATRIX_DIMENSION = 4

        /**
         * Number of faces of a cube.
         */
        private const val CUBE_FACE_COUNT = 6

        /**
         * Number of vertices of each face of the cube: two triangles.
         */
        private const val VERTICES_PER_FACE = SceneGeometry.CUBE_VERTEX_COUNT / CUBE_FACE_COUNT

        /**
         * Number of components (red, green, blue, alpha) of a colour.
         */
        private const val COLOR_SIZE = 4

        /**
         * Width of the lines of the floor grid, in pixels.
         */
        private const val GRID_LINE_WIDTH = 2f

        /**
         * Name of the vertex position attribute in the vertex shader.
         */
        private const val POSITION_ATTRIBUTE = "a_Position"

        /**
         * Name of the `MVP` matrix uniform in the vertex shader.
         */
        private const val MVP_UNIFORM = "u_Mvp"

        /**
         * Name of the colour uniform in the fragment shader.
         */
        private const val COLOR_UNIFORM = "u_Color"

        /**
         * Vertex shader: transforms a model vertex into clip space with the `MVP` matrix.
         */
        private const val VERTEX_SHADER = """
            uniform mat4 u_Mvp;
            attribute vec4 a_Position;
            void main() {
                gl_Position = u_Mvp * a_Position;
            }
        """

        /**
         * Fragment shader: paints every fragment with one uniform colour.
         */
        private const val FRAGMENT_SHADER = """
            precision mediump float;
            uniform vec4 u_Color;
            void main() {
                gl_FragColor = u_Color;
            }
        """

        /**
         * Background colour (red, green, blue, alpha) the surface is cleared to.
         */
        private val CLEAR_COLOR = floatArrayOf(0.07f, 0.08f, 0.10f, 1f)

        /**
         * Background colour of the scene ([CLEAR_COLOR]) as an ARGB colour int. The 6DoF screen
         * also clears the single-cube renderer to it, so both renderers are dark in the light and
         * dark themes and the diagnostics drawn over them (white text, see
         * `activity_local_pose_estimator.xml`) stay readable.
         */
        val CLEAR_COLOR_ARGB: Int =
            Color.argb(CLEAR_COLOR[3], CLEAR_COLOR[0], CLEAR_COLOR[1], CLEAR_COLOR[2])

        /**
         * Colour (red, green, blue, alpha) of the floor grid.
         */
        private val GRID_COLOR = floatArrayOf(0.45f, 0.50f, 0.55f, 1f)

        /**
         * Colours (red, green, blue, alpha) of the faces of the cube, in the face order of
         * [SceneGeometry.cubeTriangles]: +z, -z, +x, -x, +y, -y. Opposite faces share a hue, the
         * negative one darker: blue for z, red for x and green for y.
         */
        private val CUBE_FACE_COLORS = floatArrayOf(
            0.20f, 0.45f, 1.00f, 1f,
            0.08f, 0.18f, 0.45f, 1f,
            1.00f, 0.25f, 0.20f, 1f,
            0.45f, 0.10f, 0.08f, 1f,
            0.25f, 0.85f, 0.30f, 1f,
            0.10f, 0.38f, 0.12f, 1f
        )
    }
}
