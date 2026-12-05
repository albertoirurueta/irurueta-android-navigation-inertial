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

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * Metrics of one variant of the calibration experiment, computed from the attitude and position
 * samples notified by a pose estimator.
 *
 * It is a pure class (no Android classes), so it is unit-tested with synthetic samples and the
 * screen only renders its [snapshot].
 *
 * Definitions, with `q_0` and `p_0` the first sample and `q_n` and `p_n` the last one:
 *
 * - attitude drift: largest angle between `q_0` and any `q_i`, in degrees. The device is at rest
 *   during a rest protocol, so any angle is drift,
 * - error after rotation: angle between `q_n` and the expected final attitude, in degrees. The
 *   expected attitude defaults to `q_0` (the user rotates the device and brings it back to the
 *   starting orientation),
 * - position error: `| ||p_n - p_0|| - expectedDisplacementMeters |`, in meters. At rest the
 *   expected displacement is zero (position drift), after a move it is the length of the move.
 *
 * The angle between two unit quaternions `a` and `b` is `2 * atan2(||v||, |w|)` where `w + v`
 * is the relative quaternion `conj(a) * b`, which is numerically stable for tiny angles.
 *
 * Not thread-safe: callers that feed it from a sensor thread must synchronize.
 *
 * @property expectedDisplacementMeters length of the expected move in meters, zero at rest.
 * @throws IllegalArgumentException if [expectedDisplacementMeters] is negative or not finite.
 */
class ExperimentMetrics(val expectedDisplacementMeters: Double = 0.0) {

    /**
     * Number of samples added since creation or the last [reset].
     */
    var sampleCount: Int = 0
        private set

    /**
     * Largest attitude drift seen so far in degrees, or `null` when there are no samples.
     */
    val attitudeDriftDegrees: Double?
        get() = if (sampleCount == 0) null else maxDriftDegrees

    /**
     * Elapsed time between the first and the last sample in seconds, or `null` when there are no
     * samples.
     */
    val durationSeconds: Double?
        get() = if (sampleCount == 0) null else (lastTimestampNanos - firstTimestampNanos) * NANOS_TO_SECONDS

    /**
     * Position error in meters (see the class description), or `null` when there are no samples.
     */
    val positionErrorMeters: Double?
        get() {
            if (sampleCount == 0) {
                return null
            }
            val dx = lastPosition[0] - firstPosition[0]
            val dy = lastPosition[1] - firstPosition[1]
            val dz = lastPosition[2] - firstPosition[2]
            return abs(sqrt(dx * dx + dy * dy + dz * dz) - expectedDisplacementMeters)
        }

    /**
     * Attitude of the first sample as a unit quaternion (w, x, y, z). Only meaningful when
     * [sampleCount] is greater than zero.
     */
    private val firstAttitude = DoubleArray(4)

    /**
     * Attitude of the last sample as a unit quaternion (w, x, y, z). Only meaningful when
     * [sampleCount] is greater than zero.
     */
    private val lastAttitude = DoubleArray(4)

    /**
     * Position of the first sample (x, y, z) in meters. Only meaningful when [sampleCount] is
     * greater than zero.
     */
    private val firstPosition = DoubleArray(3)

    /**
     * Position of the last sample (x, y, z) in meters. Only meaningful when [sampleCount] is
     * greater than zero.
     */
    private val lastPosition = DoubleArray(3)

    /**
     * Largest angle between the first attitude and any later one, in degrees. Zero until a
     * second sample is added.
     */
    private var maxDriftDegrees = 0.0

    /**
     * Timestamp of the first sample in nanoseconds, zero when there are no samples.
     */
    private var firstTimestampNanos = 0L

    /**
     * Timestamp of the last sample in nanoseconds, zero when there are no samples.
     */
    private var lastTimestampNanos = 0L

    init {
        require(expectedDisplacementMeters.isFinite() && expectedDisplacementMeters >= 0.0) {
            "expectedDisplacementMeters must be finite and not negative"
        }
    }

    /**
     * Adds a sample.
     *
     * @param timestampNanos time of the sample in nanoseconds.
     * @param w scalar part of the attitude quaternion.
     * @param x first vector component of the attitude quaternion.
     * @param y second vector component of the attitude quaternion.
     * @param z third vector component of the attitude quaternion.
     * @param positionX displacement along x in meters, relative to the start.
     * @param positionY displacement along y in meters, relative to the start.
     * @param positionZ displacement along z in meters, relative to the start.
     * @throws IllegalArgumentException if any value is not finite or the quaternion has zero norm.
     */
    @Throws(IllegalArgumentException::class)
    fun addSample(
        timestampNanos: Long,
        w: Double,
        x: Double,
        y: Double,
        z: Double,
        positionX: Double,
        positionY: Double,
        positionZ: Double
    ) {
        require(
            w.isFinite() && x.isFinite() && y.isFinite() && z.isFinite() &&
                    positionX.isFinite() && positionY.isFinite() && positionZ.isFinite()
        ) { "sample values must be finite" }
        val norm = sqrt(w * w + x * x + y * y + z * z)
        require(norm > 0.0) { "attitude quaternion must not be zero" }

        lastAttitude[0] = w / norm
        lastAttitude[1] = x / norm
        lastAttitude[2] = y / norm
        lastAttitude[3] = z / norm
        lastPosition[0] = positionX
        lastPosition[1] = positionY
        lastPosition[2] = positionZ
        lastTimestampNanos = timestampNanos
        if (sampleCount == 0) {
            lastAttitude.copyInto(firstAttitude)
            lastPosition.copyInto(firstPosition)
            firstTimestampNanos = timestampNanos
        } else {
            maxDriftDegrees = maxOf(
                maxDriftDegrees,
                angleDegrees(firstAttitude, lastAttitude[0], lastAttitude[1], lastAttitude[2], lastAttitude[3])
            )
        }
        sampleCount++
    }

    /**
     * Error after a rotation: angle between the last attitude and an expected one.
     *
     * @param w scalar part of the expected attitude, or `null` to expect the first attitude.
     * @param x first vector component of the expected attitude.
     * @param y second vector component of the expected attitude.
     * @param z third vector component of the expected attitude.
     * @return angle in degrees, or `null` when there are no samples.
     * @throws IllegalArgumentException if the expected quaternion has zero norm or is not finite.
     */
    @Throws(IllegalArgumentException::class)
    fun errorAfterRotationDegrees(
        w: Double? = null,
        x: Double = 0.0,
        y: Double = 0.0,
        z: Double = 0.0
    ): Double? {
        if (sampleCount == 0) {
            return null
        }
        if (w == null) {
            return angleDegrees(firstAttitude, lastAttitude[0], lastAttitude[1], lastAttitude[2], lastAttitude[3])
        }
        require(w.isFinite() && x.isFinite() && y.isFinite() && z.isFinite()) {
            "expected attitude must be finite"
        }
        val norm = sqrt(w * w + x * x + y * y + z * z)
        require(norm > 0.0) { "expected attitude must not be zero" }
        val expected = doubleArrayOf(w / norm, x / norm, y / norm, z / norm)
        return angleDegrees(expected, lastAttitude[0], lastAttitude[1], lastAttitude[2], lastAttitude[3])
    }

    /**
     * Takes an immutable copy of the metrics.
     *
     * @return the current metrics.
     */
    fun snapshot(): ExperimentResult = ExperimentResult(
        sampleCount = sampleCount,
        durationSeconds = durationSeconds,
        attitudeDriftDegrees = attitudeDriftDegrees,
        errorAfterRotationDegrees = errorAfterRotationDegrees(),
        positionErrorMeters = positionErrorMeters
    )

    /**
     * Discards every sample.
     */
    fun reset() {
        sampleCount = 0
        maxDriftDegrees = 0.0
        firstTimestampNanos = 0L
        lastTimestampNanos = 0L
    }

    /**
     * Angle of the rotation between two unit quaternions `a` and `b`, computed as
     * `2 * atan2(||v||, |w|)` from the relative quaternion `conj(a) * b = w + v`. Taking `|w|`
     * makes `b` and `-b` (the same rotation) give the same angle, so the result is in
     * range 0 to 180 degrees.
     *
     * @param a first unit quaternion (w, x, y, z).
     * @param w scalar part of the second unit quaternion.
     * @param x first vector component of the second unit quaternion.
     * @param y second vector component of the second unit quaternion.
     * @param z third vector component of the second unit quaternion.
     * @return angle between both attitudes in degrees.
     */
    private fun angleDegrees(a: DoubleArray, w: Double, x: Double, y: Double, z: Double): Double {
        // relative = conj(a) * b
        val rw = a[0] * w + a[1] * x + a[2] * y + a[3] * z
        val rx = a[0] * x - a[1] * w - a[2] * z + a[3] * y
        val ry = a[0] * y + a[1] * z - a[2] * w - a[3] * x
        val rz = a[0] * z - a[1] * y + a[2] * x - a[3] * w
        val vectorNorm = sqrt(rx * rx + ry * ry + rz * rz)
        return Math.toDegrees(2.0 * atan2(vectorNorm, abs(rw)))
    }

    /**
     * Constants of the metrics.
     */
    private companion object {
        /**
         * Factor that converts nanoseconds to seconds.
         */
        const val NANOS_TO_SECONDS = 1e-9
    }
}

/**
 * Immutable metrics of one experiment variant, see [ExperimentMetrics].
 *
 * @property sampleCount number of samples.
 * @property durationSeconds elapsed time between the first and last sample, or `null`.
 * @property attitudeDriftDegrees largest angle from the initial attitude in degrees, or `null`.
 * @property errorAfterRotationDegrees angle between final and expected attitude in degrees, or `null`.
 * @property positionErrorMeters position error in meters, or `null`.
 */
data class ExperimentResult(
    val sampleCount: Int,
    val durationSeconds: Double?,
    val attitudeDriftDegrees: Double?,
    val errorAfterRotationDegrees: Double?,
    val positionErrorMeters: Double?
)
