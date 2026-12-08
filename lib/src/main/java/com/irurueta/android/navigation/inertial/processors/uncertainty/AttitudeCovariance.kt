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

package com.irurueta.android.navigation.inertial.processors.uncertainty

import com.irurueta.algebra.Matrix
import com.irurueta.geometry.Quaternion
import kotlin.math.sqrt

/**
 * Frame in which the small rotation error of an [AttitudeCovariance] is resolved.
 */
enum class AttitudeErrorFrame {
    /**
     * Small rotation error resolved in the body (device) frame. The true attitude is
     * `q = q̂ ⊗ δq` with `δq ≈ [1; δθ/2]`.
     */
    BODY,

    /**
     * Small rotation error resolved in the NED navigation frame. The true attitude is
     * `q = δq ⊗ q̂` with `δq ≈ [1; δθ/2]`.
     */
    NED
}

/**
 * Attitude (body to NED Hamilton quaternion) together with the covariance of its small rotation
 * error.
 *
 * The covariance is the 3x3 covariance (rad², row-major) of the small rotation angle vector
 * `δθ` (a full angle, not half of it) resolved in [frame]. Roll/pitch/yaw, quaternion and
 * rotation vector covariances are derived on request with first-order Jacobians
 * (`Σ_y = J Σ Jᵀ`), so they are only valid while the uncertainty is small.
 *
 * Two conventions exist in this library and this class normalizes them to the full angle:
 * - `KalmanAbsoluteAttitudeProcessor` estimates `q_e`, the vector part of the error quaternion,
 *   which is **half** the rotation angle and is resolved in the **body** frame, so
 *   `Σ_angle = 4 Σ_qe` and [frame] is [AttitudeErrorFrame.BODY].
 * - `PoseErrorStateKalmanFilter` estimates `δψ`, a **full** angle resolved in **NED**, so no
 *   scaling is needed and [frame] is [AttitudeErrorFrame.NED].
 *
 * Instances are mutable and meant to be reused: setters and conversions copy data into
 * preallocated storage. The quaternion covariance and the frame conversion never allocate; the
 * Euler angles and rotation vector conversions call irurueta-geometry
 * `Quaternion.toEulerAngles(angles, jacobian)` and `Quaternion.toRotationVector(result, jacobian)`,
 * which allocate a few small arrays and matrices per call.
 * Instances are not thread safe.
 *
 * Singularities: Euler angles have gimbal lock at pitch ±90°, and the rotation vector is
 * ill-defined near a half turn (180°). Near them the derived covariances and margins are
 * meaningless.
 *
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 */
class AttitudeCovariance {

    /**
     * Attitude (body to NED) this covariance refers to. Its values are owned by this instance:
     * use [setAttitude] or [set] to change it.
     */
    val attitude = Quaternion()

    /**
     * 3x3 covariance of the small rotation angle (rad²), row-major. Owned by this instance.
     */
    val covariance = DoubleArray(SIZE)

    /**
     * Frame in which the small rotation error is resolved.
     */
    var frame: AttitudeErrorFrame = AttitudeErrorFrame.BODY

    private val rotation = Matrix(3, 3)

    private val rotationArray = DoubleArray(SIZE)

    private val rotationTransposed = DoubleArray(SIZE)

    private val scratch3 = DoubleArray(SIZE)

    private val scratch4 = DoubleArray(Q_SIZE * 3)

    private val quaternionCov = DoubleArray(Q_SIZE * Q_SIZE)

    private val quaternionJacobian = DoubleArray(Q_SIZE * 3)

    private val scratch34 = DoubleArray(3 * Q_SIZE)

    private val euler = DoubleArray(3)

    private val eulerJacobian = Matrix(3, Q_SIZE)

    private val eulerJacobianArray = DoubleArray(3 * Q_SIZE)

    private val rotationVector = DoubleArray(3)

    private val rotationVectorJacobian = Matrix(3, Q_SIZE)

    private val rotationVectorJacobianArray = DoubleArray(3 * Q_SIZE)

    private val angleCov = DoubleArray(SIZE)

    /**
     * Copies the attitude, the covariance and the frame.
     *
     * @param attitude body to NED attitude, copied.
     * @param covariance 3x3 covariance of the small rotation angle (rad²), row-major, copied.
     * @param frame frame in which the error is resolved.
     * @throws IllegalArgumentException if [covariance] has fewer than 9 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun set(attitude: Quaternion, covariance: DoubleArray, frame: AttitudeErrorFrame) {
        setAttitude(attitude)
        setCovariance(covariance)
        this.frame = frame
    }

    /**
     * Copies the attitude (body to NED) into this instance.
     *
     * @param attitude attitude to be copied.
     */
    fun setAttitude(attitude: Quaternion) {
        this.attitude.fromQuaternion(attitude)
    }

    /**
     * Copies a 3x3 covariance of the small rotation angle (rad²), row-major.
     *
     * @param source covariance to be copied.
     * @param scale factor applied to every element, for instance 4.0 to convert the covariance
     * of the half-angle `q_e` into the covariance of the full angle.
     * @throws IllegalArgumentException if [source] has fewer than 9 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun setCovariance(source: DoubleArray, scale: Double = 1.0) {
        require(source.size >= SIZE)
        for (i in 0 until SIZE) {
            covariance[i] = source[i] * scale
        }
    }

    /**
     * Copies the 3x3 block of a matrix, starting at ([row], [column]), as covariance.
     *
     * @param source matrix containing the block.
     * @param scale factor applied to every element (see [setCovariance]).
     * @param row first row of the block.
     * @param column first column of the block.
     * @throws IllegalArgumentException if the block does not fit in [source].
     */
    @Throws(IllegalArgumentException::class)
    fun setCovariance(source: Matrix, scale: Double = 1.0, row: Int = 0, column: Int = 0) {
        require(row >= 0 && column >= 0)
        require(row + 3 <= source.rows && column + 3 <= source.columns)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                covariance[i * 3 + j] = source.getElementAt(row + i, column + j) * scale
            }
        }
    }

    /**
     * Copies this instance into [result].
     *
     * @param result instance where data is copied to.
     */
    fun copyTo(result: AttitudeCovariance) {
        result.set(attitude, covariance, frame)
    }

    /**
     * Expresses the covariance of the small rotation in the requested [frame].
     *
     * `Σ_n = C Σ_b Cᵀ` with `C` the body to NED rotation matrix of [attitude]; the inverse
     * conversion uses `Cᵀ`. The attitude is copied too. [result] may be this instance.
     *
     * @param frame desired frame.
     * @param result instance where the converted data is stored.
     */
    fun toFrame(frame: AttitudeErrorFrame, result: AttitudeCovariance) {
        if (frame == this.frame) {
            copyTo(result)
            return
        }

        updateRotation()
        val jacobian = if (frame == AttitudeErrorFrame.NED) rotationArray else rotationTransposed
        CovarianceTransforms.propagate(jacobian, 3, 3, covariance, scratch3, angleCov)
        result.set(attitude, angleCov, frame)
    }

    /**
     * Gets the 4x4 covariance of the attitude quaternion parameters `[a, b, c, d]`.
     *
     * For a body error `q = q ⊗ [1; δθ/2]` the Jacobian is half of the vector columns of the left
     * product matrix of `q`; for an NED error `q = [1; δθ/2] ⊗ q` it is half of the vector columns
     * of the right product matrix.
     *
     * @param result 4x4 matrix where the covariance is stored.
     * @throws IllegalArgumentException if [result] is not 4x4.
     */
    @Throws(IllegalArgumentException::class)
    fun getQuaternionCovariance(result: Matrix) {
        require(result.rows == Q_SIZE && result.columns == Q_SIZE)
        computeQuaternionCovariance()
        copyToMatrix(quaternionCov, Q_SIZE, Q_SIZE, result)
    }

    /**
     * Gets the 3x3 covariance of the Euler angles (roll, pitch, yaw) in radians² of [attitude],
     * using `Quaternion.toEulerAngles(angles, jacobian)`. Meaningless near gimbal lock (pitch
     * ±90°).
     *
     * @param result 3x3 matrix where the covariance is stored.
     * @throws IllegalArgumentException if [result] is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun getEulerAnglesCovariance(result: Matrix) {
        require(result.rows == 3 && result.columns == 3)
        computeEulerCovariance()
        copyToMatrix(angleCov, 3, 3, result)
    }

    /**
     * Gets both the 4x4 quaternion covariance and the 3x3 Euler angles covariance, computing the
     * quaternion covariance only once (cheaper than calling [getQuaternionCovariance] and
     * [getEulerAnglesCovariance] one after the other).
     *
     * @param quaternionResult 4x4 matrix where the quaternion covariance is stored.
     * @param eulerResult 3x3 matrix where the Euler angles covariance is stored.
     * @throws IllegalArgumentException if a result matrix does not have the expected size.
     */
    @Throws(IllegalArgumentException::class)
    fun getQuaternionAndEulerAnglesCovariance(quaternionResult: Matrix, eulerResult: Matrix) {
        require(quaternionResult.rows == Q_SIZE && quaternionResult.columns == Q_SIZE)
        require(eulerResult.rows == 3 && eulerResult.columns == 3)
        computeQuaternionCovariance()
        copyToMatrix(quaternionCov, Q_SIZE, Q_SIZE, quaternionResult)
        propagateQuaternionToEuler()
        copyToMatrix(angleCov, 3, 3, eulerResult)
    }

    /**
     * Gets the 3x3 covariance of the rotation vector (axis times angle, rad²) of [attitude],
     * using `Quaternion.toRotationVector(result, jacobian)`. Meaningless near a half turn. The
     * upstream implementation allocates its Jacobian.
     *
     * @param result 3x3 matrix where the covariance is stored.
     * @throws IllegalArgumentException if [result] is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun getRotationVectorCovariance(result: Matrix) {
        require(result.rows == 3 && result.columns == 3)
        computeRotationVectorCovariance()
        copyToMatrix(angleCov, 3, 3, result)
    }

    /**
     * Gets the standard deviation (rad) of each component of the small rotation angle, in
     * [frame].
     *
     * @param result array of at least 3 elements where the values are stored.
     * @throws IllegalArgumentException if [result] has fewer than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getStandardDeviations(result: DoubleArray) {
        require(result.size >= 3)
        diagonalSqrt(covariance, 1.0, result)
    }

    /**
     * Gets the error margins `factor · σ` (rad) of roll, pitch and yaw. Meaningless near
     * gimbal lock.
     *
     * @param standardDeviationFactor factor multiplying the standard deviations, see
     * [ConfidenceFactor.perAxis].
     * @param result array of at least 3 elements where the margins are stored.
     * @throws IllegalArgumentException if [result] has fewer than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getEulerAnglesMargins(standardDeviationFactor: Double, result: DoubleArray) {
        require(result.size >= 3)
        computeEulerCovariance()
        diagonalSqrt(angleCov, standardDeviationFactor, result)
    }

    /**
     * Gets the error margins `factor · σ` (rad) of each rotation vector component. Meaningless
     * near a half turn.
     *
     * @param standardDeviationFactor factor multiplying the standard deviations.
     * @param result array of at least 3 elements where the margins are stored.
     * @throws IllegalArgumentException if [result] has fewer than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getRotationVectorMargins(standardDeviationFactor: Double, result: DoubleArray) {
        require(result.size >= 3)
        computeRotationVectorCovariance()
        diagonalSqrt(angleCov, standardDeviationFactor, result)
    }

    private fun updateRotation() {
        attitude.toMatrixRotation(rotation)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                val value = rotation.getElementAt(i, j)
                rotationArray[i * 3 + j] = value
                rotationTransposed[j * 3 + i] = value
            }
        }
    }

    private fun computeQuaternionCovariance() {
        val a = attitude.a
        val b = attitude.b
        val c = attitude.c
        val d = attitude.d
        val j = quaternionJacobian
        if (frame == AttitudeErrorFrame.BODY) {
            // q' = q ⊗ [1; e]
            fill(j, -b, a, d, -c, -c, -d, a, b, -d, c, -b, a)
        } else {
            // q' = [1; e] ⊗ q
            fill(j, -b, a, -d, c, -c, d, a, -b, -d, -c, b, a)
        }
        // half angle
        for (i in j.indices) {
            j[i] *= 0.5
        }
        CovarianceTransforms.propagate(j, Q_SIZE, 3, covariance, scratch4, quaternionCov)
    }

    private fun computeEulerCovariance() {
        computeQuaternionCovariance()
        propagateQuaternionToEuler()
    }

    private fun propagateQuaternionToEuler() {
        attitude.toEulerAngles(euler, eulerJacobian)
        matrixToArray(eulerJacobian, 3, Q_SIZE, eulerJacobianArray)
        CovarianceTransforms.propagate(
            eulerJacobianArray, 3, Q_SIZE, quaternionCov, scratch34, angleCov
        )
    }

    private fun computeRotationVectorCovariance() {
        computeQuaternionCovariance()
        attitude.toRotationVector(rotationVector, rotationVectorJacobian)
        matrixToArray(rotationVectorJacobian, 3, Q_SIZE, rotationVectorJacobianArray)
        CovarianceTransforms.propagate(
            rotationVectorJacobianArray, 3, Q_SIZE, quaternionCov, scratch34, angleCov
        )
    }

    private fun fill(target: DoubleArray, vararg v: Double) {
        // the Jacobian is given column by column (3 columns of 4 rows) for readability
        for (col in 0 until 3) {
            for (row in 0 until Q_SIZE) {
                target[row * 3 + col] = v[col * Q_SIZE + row]
            }
        }
    }

    private fun matrixToArray(m: Matrix, rows: Int, columns: Int, target: DoubleArray) {
        for (i in 0 until rows) {
            for (j in 0 until columns) {
                target[i * columns + j] = m.getElementAt(i, j)
            }
        }
    }

    private fun copyToMatrix(source: DoubleArray, rows: Int, columns: Int, target: Matrix) {
        for (i in 0 until rows) {
            for (j in 0 until columns) {
                target.setElementAt(i, j, source[i * columns + j])
            }
        }
    }

    private fun diagonalSqrt(source: DoubleArray, factor: Double, result: DoubleArray) {
        for (i in 0 until 3) {
            result[i] = factor * sqrt(maxOf(source[i * 3 + i], 0.0))
        }
    }

    private companion object {
        const val SIZE = 9
        const val Q_SIZE = 4
    }
}
