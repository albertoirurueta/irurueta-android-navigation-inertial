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

package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of [PoseErrorStateKalmanFilter].
 *
 * The convergence tests close the loop with a minimal strapdown mechanisation written here
 * ([ClosedLoop]): the filter is not yet wired into `LocalPoseProcessor`. The streams come from
 * [SensorStreamSimulator] with injected biases and noise, and the estimates are compared with the
 * injected values on the axes a zero-velocity update can observe:
 *
 * - the accelerometer bias along the vertical (a horizontal accelerometer bias cannot be told
 *   apart from a tilt error while the attitude is constant), and
 * - the gyroscope bias about the two horizontal axes (heading and the gyroscope bias about the
 *   vertical are weakly observable, Groves §15.3.2, and are not asserted).
 */
class PoseErrorStateKalmanFilterTest {

    @Test
    fun constructor_whenNoParameters_returnsDefaultValuesOfPoseFilterSettings() {
        val filter = PoseErrorStateKalmanFilter()

        // the filter has no defaults of its own: PoseFilterSettings is the single source
        val settings = PoseFilterSettings()
        assertEquals(settings.gyroscopeNoisePsd, filter.gyroscopeNoisePsd, 0.0)
        assertEquals(settings.accelerometerNoisePsd, filter.accelerometerNoisePsd, 0.0)
        assertEquals(settings.accelerometerBiasPsd, filter.accelerometerBiasPsd, 0.0)
        assertEquals(settings.gyroscopeBiasPsd, filter.gyroscopeBiasPsd, 0.0)
        assertEquals(
            settings.initialAttitudeStandardDeviation,
            filter.initialAttitudeStandardDeviation,
            0.0
        )
        assertEquals(
            settings.initialVelocityStandardDeviation,
            filter.initialVelocityStandardDeviation,
            0.0
        )
        assertEquals(
            settings.initialPositionStandardDeviation,
            filter.initialPositionStandardDeviation,
            0.0
        )
        assertEquals(
            settings.initialAccelerometerBiasStandardDeviation,
            filter.initialAccelerometerBiasStandardDeviation,
            0.0
        )
        assertEquals(
            settings.initialGyroscopeBiasStandardDeviation,
            filter.initialGyroscopeBiasStandardDeviation,
            0.0
        )
        assertEquals(1.0e-7, filter.gyroscopeNoisePsd, 0.0)
        assertEquals(1.0e-5, filter.accelerometerNoisePsd, 0.0)
        assertEquals(1.0e-6, filter.accelerometerBiasPsd, 0.0)
        assertEquals(1.0e-8, filter.gyroscopeBiasPsd, 0.0)
        assertEquals(0.05, filter.initialAttitudeStandardDeviation, 0.0)
        assertEquals(0.1, filter.initialVelocityStandardDeviation, 0.0)
        assertEquals(0.01, filter.initialPositionStandardDeviation, 0.0)
        assertEquals(0.1, filter.initialAccelerometerBiasStandardDeviation, 0.0)
        assertEquals(0.01, filter.initialGyroscopeBiasStandardDeviation, 0.0)

        assertEquals(15, PoseErrorStateKalmanFilter.STATE_SIZE)
        assertEquals(0, PoseErrorStateKalmanFilter.ATTITUDE_INDEX)
        assertEquals(3, PoseErrorStateKalmanFilter.VELOCITY_INDEX)
        assertEquals(6, PoseErrorStateKalmanFilter.POSITION_INDEX)
        assertEquals(9, PoseErrorStateKalmanFilter.ACCELEROMETER_BIAS_INDEX)
        assertEquals(12, PoseErrorStateKalmanFilter.GYROSCOPE_BIAS_INDEX)
        assertEquals(0.2, PoseErrorStateKalmanFilter.MAX_PROPAGATION_INTERVAL_SECONDS, 0.0)

        assertInitialCovariance(filter, 0.05, 0.1, 0.01, 0.1, 0.01)
    }

    @Test
    fun constructor_whenAllParameters_returnsExpectedValues() {
        val filter = createFilter()

        assertEquals(S_RG, filter.gyroscopeNoisePsd, 0.0)
        assertEquals(S_RA, filter.accelerometerNoisePsd, 0.0)
        assertEquals(S_BAD, filter.accelerometerBiasPsd, 0.0)
        assertEquals(S_BGD, filter.gyroscopeBiasPsd, 0.0)
        assertEquals(SD_ATTITUDE, filter.initialAttitudeStandardDeviation, 0.0)
        assertEquals(SD_VELOCITY, filter.initialVelocityStandardDeviation, 0.0)
        assertEquals(SD_POSITION, filter.initialPositionStandardDeviation, 0.0)
        assertEquals(SD_ACCELEROMETER_BIAS, filter.initialAccelerometerBiasStandardDeviation, 0.0)
        assertEquals(SD_GYROSCOPE_BIAS, filter.initialGyroscopeBiasStandardDeviation, 0.0)

        assertInitialCovariance(
            filter, SD_ATTITUDE, SD_VELOCITY, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
        )
    }

    @Test
    fun constructor_whenInvalidParameter_throwsIllegalArgumentException() {
        for (invalid in doubleArrayOf(-1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(gyroscopeNoisePsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(accelerometerNoisePsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(accelerometerBiasPsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(gyroscopeBiasPsd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(initialAttitudeStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(initialVelocityStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(initialPositionStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(initialAccelerometerBiasStandardDeviation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseErrorStateKalmanFilter(initialGyroscopeBiasStandardDeviation = invalid)
            }
        }
    }

    @Test
    fun properties_whenSet_returnExpectedValuesAndRejectInvalidOnes() {
        val filter = PoseErrorStateKalmanFilter()

        filter.gyroscopeNoisePsd = 1.0
        filter.accelerometerNoisePsd = 2.0
        filter.accelerometerBiasPsd = 3.0
        filter.gyroscopeBiasPsd = 4.0
        filter.initialAttitudeStandardDeviation = 5.0
        filter.initialVelocityStandardDeviation = 6.0
        filter.initialPositionStandardDeviation = 7.0
        filter.initialAccelerometerBiasStandardDeviation = 8.0
        filter.initialGyroscopeBiasStandardDeviation = 9.0

        assertEquals(1.0, filter.gyroscopeNoisePsd, 0.0)
        assertEquals(2.0, filter.accelerometerNoisePsd, 0.0)
        assertEquals(3.0, filter.accelerometerBiasPsd, 0.0)
        assertEquals(4.0, filter.gyroscopeBiasPsd, 0.0)
        assertEquals(5.0, filter.initialAttitudeStandardDeviation, 0.0)
        assertEquals(6.0, filter.initialVelocityStandardDeviation, 0.0)
        assertEquals(7.0, filter.initialPositionStandardDeviation, 0.0)
        assertEquals(8.0, filter.initialAccelerometerBiasStandardDeviation, 0.0)
        assertEquals(9.0, filter.initialGyroscopeBiasStandardDeviation, 0.0)

        // the covariance only changes on reset: until then it holds the defaults
        assertInitialCovariance(filter, 0.05, 0.1, 0.01, 0.1, 0.01)
        filter.reset()
        assertInitialCovariance(filter, 5.0, 6.0, 7.0, 8.0, 9.0)

        assertThrows(IllegalArgumentException::class.java) { filter.gyroscopeNoisePsd = -1.0 }
        assertThrows(IllegalArgumentException::class.java) {
            filter.accelerometerNoisePsd = Double.NaN
        }
        assertThrows(IllegalArgumentException::class.java) { filter.accelerometerBiasPsd = -1.0 }
        assertThrows(IllegalArgumentException::class.java) { filter.gyroscopeBiasPsd = -1.0 }
        assertThrows(IllegalArgumentException::class.java) {
            filter.initialAttitudeStandardDeviation = -1.0
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.initialVelocityStandardDeviation = -1.0
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.initialPositionStandardDeviation = Double.NEGATIVE_INFINITY
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.initialAccelerometerBiasStandardDeviation = -1.0
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.initialGyroscopeBiasStandardDeviation = -1.0
        }
        assertEquals(1.0, filter.gyroscopeNoisePsd, 0.0)
    }

    @Test
    fun reset_afterPredictAndUpdate_restoresInitialCovariance() {
        val filter = createFilter()
        repeat(100) { filter.predict(DT, IDENTITY, LEVEL_SPECIFIC_FORCE) }
        val corrections = filter.updateZeroVelocity(doubleArrayOf(0.1, 0.2, 0.3), ZVU_NOISE_SD)
        assertTrue(corrections.any { it != 0.0 })

        filter.reset()

        assertInitialCovariance(
            filter, SD_ATTITUDE, SD_VELOCITY, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
        )
        assertArrayEquals(DoubleArray(15), corrections, 0.0)
    }

    @Test
    fun predict_whenLevelAndOneStep_returnsHandComputedCovariance() {
        val filter = createFilter()

        filter.predict(DT, IDENTITY, LEVEL_SPECIFIC_FORCE)

        // P + Q/2 on the diagonal blocks
        val attitude = SD_ATTITUDE * SD_ATTITUDE + S_RG * DT / 2.0
        val velocity = SD_VELOCITY * SD_VELOCITY + S_RA * DT / 2.0
        val position = SD_POSITION * SD_POSITION
        val accelerometerBias = SD_ACCELEROMETER_BIAS * SD_ACCELEROMETER_BIAS + S_BAD * DT / 2.0
        val gyroscopeBias = SD_GYROSCOPE_BIAS * SD_GYROSCOPE_BIAS + S_BGD * DT / 2.0

        // with C = I and f = [0, 0, −g]:
        // δψ_x ← δψ_x + dt b_gx
        // δv_x ← δv_x − g dt δψ_y + dt b_ax,  δv_y ← δv_y + g dt δψ_x + dt b_ay
        // δv_z ← δv_z + dt b_az
        // δp_x ← δp_x + dt δv_x
        val tolerance = 1e-15
        assertEquals(
            attitude + DT * DT * gyroscopeBias + S_RG * DT / 2.0,
            filter.getCovarianceAt(0, 0), tolerance
        )
        assertEquals(
            velocity + G * G * DT * DT * attitude + DT * DT * accelerometerBias + S_RA * DT / 2.0,
            filter.getCovarianceAt(3, 3), tolerance
        )
        assertEquals(
            velocity + DT * DT * accelerometerBias + S_RA * DT / 2.0,
            filter.getCovarianceAt(5, 5), tolerance
        )
        assertEquals(position + DT * DT * velocity, filter.getCovarianceAt(6, 6), tolerance)
        assertEquals(
            accelerometerBias + S_BAD * DT / 2.0, filter.getCovarianceAt(9, 9), tolerance
        )
        assertEquals(gyroscopeBias + S_BGD * DT / 2.0, filter.getCovarianceAt(12, 12), tolerance)

        // cross terms, with their signs
        assertEquals(DT * gyroscopeBias, filter.getCovarianceAt(0, 12), tolerance)
        assertEquals(-G * DT * attitude, filter.getCovarianceAt(3, 1), tolerance)
        assertEquals(G * DT * attitude, filter.getCovarianceAt(4, 0), tolerance)
        assertEquals(0.0, filter.getCovarianceAt(5, 0), 0.0)
        assertEquals(0.0, filter.getCovarianceAt(5, 1), 0.0)
        assertEquals(DT * accelerometerBias, filter.getCovarianceAt(3, 9), tolerance)
        assertEquals(DT * accelerometerBias, filter.getCovarianceAt(5, 11), tolerance)
        assertEquals(DT * velocity, filter.getCovarianceAt(6, 3), tolerance)
        // δψ_x and δv_y share b_gx only from the second step on
        assertEquals(0.0, filter.getCovarianceAt(4, 12), 0.0)

        assertSymmetric(filter)
    }

    @Test
    fun predict_whenRotatedAttitude_mapsBodyBiasesToNavigationAxes() {
        // body x points down, body z points south: C = rotation of -90° about east... any proper
        // rotation works, the point is that C is not the identity
        val c = doubleArrayOf(
            0.0, 0.0, -1.0,
            0.0, 1.0, 0.0,
            1.0, 0.0, 0.0
        )
        // at rest the specific force in navigation axes is [0, 0, −g]: f_b = Cᵀ [0, 0, −g]
        val f = doubleArrayOf(-G, 0.0, 0.0)
        val filter = createFilter()

        filter.predict(DT, c, f)

        val gyroscopeBias = SD_GYROSCOPE_BIAS * SD_GYROSCOPE_BIAS + S_BGD * DT / 2.0
        val accelerometerBias = SD_ACCELEROMETER_BIAS * SD_ACCELEROMETER_BIAS + S_BAD * DT / 2.0
        val attitude = SD_ATTITUDE * SD_ATTITUDE + S_RG * DT / 2.0
        val tolerance = 1e-15
        // δψ_N ← δψ_N − dt b_gz, δψ_D ← δψ_D + dt b_gx
        assertEquals(-DT * gyroscopeBias, filter.getCovarianceAt(0, 14), tolerance)
        assertEquals(DT * gyroscopeBias, filter.getCovarianceAt(2, 12), tolerance)
        assertEquals(0.0, filter.getCovarianceAt(0, 12), 0.0)
        // δv_D ← δv_D + dt b_ax, δv_N ← δv_N − dt b_az
        assertEquals(DT * accelerometerBias, filter.getCovarianceAt(5, 9), tolerance)
        assertEquals(-DT * accelerometerBias, filter.getCovarianceAt(3, 11), tolerance)
        // the coupling with tilt depends on C f only, so it is the same as when level
        assertEquals(-G * DT * attitude, filter.getCovarianceAt(3, 1), tolerance)
        assertEquals(G * DT * attitude, filter.getCovarianceAt(4, 0), tolerance)
    }

    @Test
    fun predict_whenQuaternion_equalsRotationMatrixOverload() {
        val angle = 0.7
        // rotation about the down axis
        val quaternion = Quaternion(cos(angle / 2.0), 0.0, 0.0, sin(angle / 2.0))
        val c = doubleArrayOf(
            cos(angle), -sin(angle), 0.0,
            sin(angle), cos(angle), 0.0,
            0.0, 0.0, 1.0
        )
        val f = doubleArrayOf(0.3, -0.2, -G)
        val withMatrix = createFilter()
        val withQuaternion = createFilter()

        repeat(10) {
            withMatrix.predict(DT, c, f)
            withQuaternion.predict(DT, quaternion, f)
        }

        assertArrayEquals(covariance(withMatrix), covariance(withQuaternion), 1e-15)

        // a quaternion that is not normalised gives the same result
        val scaled = Quaternion(
            2.0 * quaternion.a, 2.0 * quaternion.b, 2.0 * quaternion.c, 2.0 * quaternion.d
        )
        val withScaled = createFilter()
        repeat(10) { withScaled.predict(DT, scaled, f) }
        assertArrayEquals(covariance(withMatrix), covariance(withScaled), 1e-15)
    }

    @Test
    fun predict_whenZeroInterval_leavesCovarianceUnchanged() {
        val filter = createFilter()
        val before = covariance(filter)

        filter.predict(0.0, IDENTITY, LEVEL_SPECIFIC_FORCE)

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun predict_whenInvalidArguments_throwsIllegalArgumentException() {
        val filter = createFilter()

        assertThrows(IllegalArgumentException::class.java) {
            filter.predict(-DT, IDENTITY, LEVEL_SPECIFIC_FORCE)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.predict(Double.NaN, IDENTITY, LEVEL_SPECIFIC_FORCE)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.predict(DT, DoubleArray(8), LEVEL_SPECIFIC_FORCE)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.predict(DT, IDENTITY, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.predict(DT, Quaternion(), DoubleArray(4))
        }
    }

    @Test
    fun predict_whenNoUpdates_covarianceGrows() {
        val filter = createFilter()
        val previous = DoubleArray(15)
        val current = DoubleArray(15)
        filter.getStandardDeviations(previous)

        repeat(10) {
            repeat(100) { filter.predict(DT, IDENTITY, LEVEL_SPECIFIC_FORCE) }
            filter.getStandardDeviations(current)
            for (i in 0 until 15) {
                assertTrue("state $i must grow", current[i] > previous[i])
            }
            current.copyInto(previous)
        }

        // after 5 s without updates the position uncertainty is far beyond the initial one
        assertTrue(current[6] > 1.0)
    }

    @Test
    fun updateZeroVelocity_whenOneAxis_returnsHandComputedCorrection() {
        val filter = createFilter()
        val velocity = doubleArrayOf(0.3, 0.0, 0.0)

        val corrections = filter.updateZeroVelocity(velocity, ZVU_NOISE_SD)

        // scalar Kalman filter on the north velocity: K = −P / (P + R), δz = −v
        val p = SD_VELOCITY * SD_VELOCITY
        val r = ZVU_NOISE_SD * ZVU_NOISE_SD
        val expected = DoubleArray(15)
        // positive: the velocity estimate is too large, and the caller subtracts the correction
        expected[3] = 0.3 * p / (p + r)
        assertArrayEquals(expected, corrections, 1e-15)
        for (i in 3 until 6) {
            assertEquals(p * r / (p + r), filter.getCovarianceAt(i, i), 1e-18)
        }
        // the other states were not correlated with velocity, so they are untouched
        assertEquals(SD_ATTITUDE * SD_ATTITUDE, filter.getCovarianceAt(0, 0), 0.0)
        assertEquals(SD_POSITION * SD_POSITION, filter.getCovarianceAt(6, 6), 0.0)
        assertEquals(
            SD_ACCELEROMETER_BIAS * SD_ACCELEROMETER_BIAS, filter.getCovarianceAt(9, 9), 0.0
        )
        assertEquals(SD_GYROSCOPE_BIAS * SD_GYROSCOPE_BIAS, filter.getCovarianceAt(12, 12), 0.0)
        assertSymmetric(filter)
        // the input is not modified
        assertArrayEquals(doubleArrayOf(0.3, 0.0, 0.0), velocity, 0.0)
    }

    @Test
    fun updateZeroVelocity_afterPrediction_shrinksCovarianceAndPositionVariance() {
        // position starts exactly known, so all its uncertainty comes from the velocity error
        val filter = createFilter(positionSd = 0.0)
        repeat(200) { filter.predict(DT, IDENTITY, LEVEL_SPECIFIC_FORCE) }
        val before = DoubleArray(15)
        filter.getStandardDeviations(before)
        // propagation built up the correlation between position and velocity errors
        assertTrue(filter.getCovarianceAt(6, 3) > 0.0)
        assertTrue(filter.getCovarianceAt(3, 9) > 0.0)

        // the nominal velocity drifted north and down
        val corrections = filter.updateZeroVelocity(doubleArrayOf(0.2, 0.0, 0.1), ZVU_NOISE_SD)

        val after = DoubleArray(15)
        filter.getStandardDeviations(after)
        for (i in 0 until 15) {
            // heading (state 2) and the gyroscope bias about the vertical (state 14) are not
            // coupled to velocity while level and at rest
            if (i == 2 || i == 14) {
                assertEquals(before[i], after[i], 1e-15)
            } else {
                assertTrue("state $i must shrink", after[i] < before[i])
            }
        }
        // Groves §15.3.2: the ZVU removes most of the position drift through the cross-covariance
        assertTrue(after[6] < 0.5 * before[6])
        assertTrue(after[3] < 2.0 * ZVU_NOISE_SD)

        // signs: velocity and position errors have the sign of the drift, and the vertical
        // accelerometer bias that explains a downwards drift is positive
        assertTrue(corrections[3] > 0.0)
        assertTrue(corrections[6] > 0.0)
        assertTrue(corrections[5] > 0.0)
        assertTrue(corrections[8] > 0.0)
        assertTrue(corrections[11] > 0.0)
        // a northwards drift is a positive north accelerometer bias or a negative tilt about east
        assertTrue(corrections[9] > 0.0)
        assertTrue(corrections[1] < 0.0)
        // nothing drifted east
        assertEquals(0.0, corrections[4], 1e-12)
        assertEquals(0.0, corrections[7], 1e-12)
        assertSymmetric(filter)
    }

    @Test
    fun updateZeroVelocity_whenInvalidArguments_throwsIllegalArgumentException() {
        val filter = createFilter()

        assertThrows(IllegalArgumentException::class.java) {
            filter.updateZeroVelocity(DoubleArray(2), ZVU_NOISE_SD)
        }
        for (invalid in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.updateZeroVelocity(DoubleArray(3), invalid)
            }
        }
    }

    @Test
    fun updateZeroPositionDisplacement_whenOneAxis_returnsHandComputedCorrection() {
        val sdPosition = 0.5
        val noiseSd = 0.1
        val filter = PoseErrorStateKalmanFilter(initialPositionStandardDeviation = sdPosition)

        // the nominal position moved 0.4 m east of the held one while at rest
        val corrections = filter.updateZeroPositionDisplacement(
            doubleArrayOf(1.0, 2.4, 3.0), doubleArrayOf(1.0, 2.0, 3.0), noiseSd
        )

        val p = sdPosition * sdPosition
        val r = noiseSd * noiseSd
        val expected = DoubleArray(15)
        expected[7] = 0.4 * p / (p + r)
        assertArrayEquals(expected, corrections, 1e-15)
        for (i in 6 until 9) {
            assertEquals(p * r / (p + r), filter.getCovarianceAt(i, i), 1e-16)
        }
        // the velocity block is untouched: still the default initial variance
        val sdVelocity = PoseFilterSettings.DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION
        assertEquals(sdVelocity * sdVelocity, filter.getCovarianceAt(3, 3), 0.0)
        assertSymmetric(filter)
    }

    @Test
    fun updateZeroPositionDisplacement_whenInvalidArguments_throwsIllegalArgumentException() {
        val filter = createFilter()

        assertThrows(IllegalArgumentException::class.java) {
            filter.updateZeroPositionDisplacement(DoubleArray(4), DoubleArray(3), 0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updateZeroPositionDisplacement(DoubleArray(3), DoubleArray(2), 0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updateZeroPositionDisplacement(DoubleArray(3), DoubleArray(3), 0.0)
        }
    }

    @Test
    fun update_whenCalledRepeatedly_returnsSameArrayInstance() {
        val filter = createFilter()

        val first = filter.updateZeroVelocity(doubleArrayOf(0.1, 0.0, 0.0), ZVU_NOISE_SD)
        val second = filter.updateZeroPositionDisplacement(DoubleArray(3), DoubleArray(3), 0.1)

        assertSame(first, second)
    }

    @Test
    fun getters_whenInvalidArguments_throwIllegalArgumentException() {
        val filter = createFilter()

        assertThrows(IllegalArgumentException::class.java) {
            filter.getCovariance(DoubleArray(224))
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.getStandardDeviations(DoubleArray(16))
        }
        assertThrows(IllegalArgumentException::class.java) { filter.getCovarianceAt(-1, 0) }
        assertThrows(IllegalArgumentException::class.java) { filter.getCovarianceAt(15, 0) }
        assertThrows(IllegalArgumentException::class.java) { filter.getCovarianceAt(0, -1) }
        assertThrows(IllegalArgumentException::class.java) { filter.getCovarianceAt(0, 15) }
    }

    @Test
    fun covariance_whenPredictedAndUpdatedFor60Seconds_staysSymmetricAndPositiveSemiDefinite() {
        for (rate in RATES) {
            val dt = 1.0 / rate
            val filter = PoseErrorStateKalmanFilter()
            val velocity = doubleArrayOf(0.01, -0.02, 0.005)
            val position = doubleArrayOf(0.02, 0.01, -0.01)
            val held = DoubleArray(3)
            val steps = 60 * rate
            for (k in 1..steps) {
                // a slowly turning attitude and a varying specific force exercise every block
                val angle = 0.5 * k * dt
                val attitude = Quaternion(cos(angle / 2.0), 0.0, sin(angle / 2.0), 0.0)
                val f = doubleArrayOf(0.5 * sin(angle), 0.3, -G + 0.2 * cos(angle))
                filter.predict(dt, attitude, f)

                // first 20 s: no updates; then zero-velocity updates, joined by the other one
                val t = k * dt
                if (t > 20.0) {
                    filter.updateZeroVelocity(velocity, ZVU_NOISE_SD)
                }
                if (t > 40.0 && k % 5 == 0) {
                    filter.updateZeroPositionDisplacement(position, held, 0.01)
                }
                if (k % rate == 0) {
                    assertSymmetric(filter)
                    assertPositiveSemiDefinite(filter)
                }
            }
            assertSymmetric(filter)
            assertPositiveSemiDefinite(filter)
        }
    }

    @Test
    fun closedLoop_whenFlatAtRestWithInjectedBiases_biasesConvergeOnObservableAxes() {
        assertBiasConvergence(Trajectories.staticFlat(DURATION_SECONDS))
    }

    @Test
    fun closedLoop_whenUprightAtRestWithInjectedBiases_biasesConvergeOnObservableAxes() {
        assertBiasConvergence(Trajectories.staticUprightPortrait(DURATION_SECONDS))
    }

    @Test
    fun closedLoop_whenAtRestWithInjectedBiases_boundsPositionAndVelocity() {
        for (rate in RATES) {
            val loop = runClosedLoop(Trajectories.staticFlat(DURATION_SECONDS), rate)

            // free integration of these biases drifts by tens of metres in 60 s
            assertTrue("rate $rate: ${loop.maxPositionError}", loop.maxPositionError < 0.05)
            assertTrue("rate $rate: ${norm(loop.v)}", norm(loop.v) < 0.01)
        }
    }

    @Test
    fun predict_whenQuaternionNormIsZeroOrNotFinite_throwsAndLeavesCovarianceUntouched() {
        val filter = createFilter()
        val before = covariance(filter)
        val force = doubleArrayOf(0.0, 0.0, -9.8)
        for (invalid in listOf(
            Quaternion(0.0, 0.0, 0.0, 0.0),
            Quaternion(Double.NaN, 0.0, 0.0, 0.0),
            Quaternion(Double.POSITIVE_INFINITY, 0.0, 0.0, 0.0)
        )) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.predict(0.01, invalid, force)
            }
        }
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun update_whenHeadingIsCoupledToVelocity_neverCorrectsHeading() {
        // a horizontal specific force couples the heading error to the velocity error, so an
        // unconstrained gain would correct the heading: it is a consider state and must not be
        val filter = createFilter()
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(200) { filter.predict(0.005, attitude, force) }
        val heading = PoseErrorStateKalmanFilter.HEADING_INDEX
        val velocity = PoseErrorStateKalmanFilter.VELOCITY_INDEX
        assertTrue(abs(filter.getCovarianceAt(heading, velocity)) > 1e-6)
        val headingVariance = filter.getCovarianceAt(heading, heading)

        val errors = filter.updateZeroVelocity(doubleArrayOf(0.3, -0.2, 0.1), 0.01)

        assertEquals(0.0, errors[heading], 0.0)
        // the other states are still corrected
        assertTrue(abs(errors[PoseErrorStateKalmanFilter.ATTITUDE_INDEX]) > 1e-6)
        assertTrue(abs(errors[velocity]) > 0.1)
        // nothing was learnt about the heading, and the covariance is still valid
        assertEquals(headingVariance, filter.getCovarianceAt(heading, heading), 1e-12)
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)

        val held = filter.updateZeroPositionDisplacement(
            doubleArrayOf(0.1, 0.2, -0.1), doubleArrayOf(0.0, 0.0, 0.0), 0.01
        )
        assertEquals(0.0, held[heading], 0.0)
    }

    @Test
    fun augmentation_whenNotSet_accessorsReportNothing() {
        val filter = createFilter()

        assertEquals(null, filter.augmentation)
        assertEquals(false, filter.markClone(FilterAugmentation.START))
        filter.releaseClone(FilterAugmentation.START)
        assertEquals(false, filter.getDisplacementCovariance(Matrix(3, 3)))
        assertEquals(false, filter.addPathChord(doubleArrayOf(1.0, 0.0, 0.0)))
        assertTrue(filter.getAugmentedVariance().isNaN())
        assertThrows(IllegalArgumentException::class.java) { filter.markClone(4) }
        assertThrows(IllegalArgumentException::class.java) { filter.releaseClone(-1) }
        assertThrows(IllegalArgumentException::class.java) {
            filter.markClone(FilterAugmentation.START, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.getDisplacementCovariance(Matrix(3, 2))
        }
    }

    @Test
    fun augmentation_doesNotAlterTheFifteenStates() {
        val plain = createFilter()
        val augmented = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = true)
        augmented.augmentation = augmentation
        val g = DoubleArray(15)
        g[3] = 0.01
        augmentation.setPathStep(g)

        val identity = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        val force = doubleArrayOf(0.1, -0.2, -9.81)
        val velocity = doubleArrayOf(0.01, -0.02, 0.005)
        val clonePlain = Matrix(3, 3)

        for (step in 0 until 100) {
            if (step == 10) {
                assertTrue(augmented.markClone(FilterAugmentation.START))
                assertTrue(augmented.markClone(FilterAugmentation.PATH))
            }
            plain.predict(0.01, identity, force)
            augmented.predict(0.01, identity, force)
            if (step % 7 == 0) {
                val expected = plain.updateZeroVelocity(velocity, 0.05)
                val actual = augmented.updateZeroVelocity(velocity, 0.05)
                assertArrayEquals(expected, actual, 0.0)
            }
        }

        assertArrayEquals(covariance(plain), covariance(augmented), 0.0)
        assertTrue(augmented.getDisplacementCovariance(clonePlain))
        assertTrue(clonePlain.getElementAt(0, 0) > 0.0)
        assertTrue(augmented.getAugmentedVariance() > 0.0)
    }

    @Test
    fun augmentation_whenReset_isInvalidated() {
        val filter = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        filter.augmentation = augmentation
        assertTrue(filter.markClone(FilterAugmentation.START, doubleArrayOf(1.0, 2.0, 3.0)))
        val result = Matrix(3, 3)
        assertTrue(filter.getDisplacementCovariance(result))

        filter.releaseClone(FilterAugmentation.START)
        assertEquals(false, filter.getDisplacementCovariance(result))

        filter.markClone(FilterAugmentation.START)
        filter.reset()

        assertEquals(false, augmentation.valid)
        assertEquals(false, filter.getDisplacementCovariance(result))
    }

    @Test
    fun augmentation_cloneCovarianceMatchesPositionBlock() {
        val filter = createFilter(positionSd = 0.3)
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        filter.augmentation = augmentation

        assertTrue(filter.markClone(FilterAugmentation.START))

        // right after the mark the current position is the clone: Σ_Δ = 0
        val result = Matrix(3, 3)
        assertTrue(filter.getDisplacementCovariance(result))
        assertArrayEquals(DoubleArray(9), result.toArray(), 1e-12)
    }

    @Test
    fun augmentation_whenNullOrWithZeroColumns_isBitIdentical() {
        val plain = createFilter()
        val zeroColumns = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = false, rolling = false, path = false)
        zeroColumns.augmentation = augmentation
        assertEquals(0, augmentation.columnCount)

        val results = runAugmentationSequence(plain)
        val resultsWithZeroColumns = runAugmentationSequence(zeroColumns)

        assertArrayEquals(covariance(plain), covariance(zeroColumns), 0.0)
        assertArrayEquals(results, resultsWithZeroColumns, 0.0)
        // the same sequence on another filter without augmentation is reproducible
        val again = createFilter()
        assertArrayEquals(results, runAugmentationSequence(again), 0.0)
        assertArrayEquals(covariance(plain), covariance(again), 0.0)
        assertEquals(false, zeroColumns.markClone(FilterAugmentation.START))
    }

    @Test
    fun augmentation_withEveryColumnAndMarks_neverAltersTheFifteenStates() {
        val plain = createFilter()
        val augmented = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        augmented.augmentation = augmentation
        val g = DoubleArray(15) { 0.01 * (it + 1) }
        augmentation.setPathStep(g)

        val expected = runAugmentationSequence(plain)
        val actual = runAugmentationSequence(augmented) { step ->
            when (step) {
                5 -> {
                    augmented.markClone(FilterAugmentation.START)
                    augmented.markClone(FilterAugmentation.PATH)
                }
                20 -> augmented.markClone(FilterAugmentation.ROLLING)
                40 -> augmented.markClone(FilterAugmentation.END)
                60 -> augmented.releaseClone(FilterAugmentation.ROLLING)
                80 -> augmented.markClone(FilterAugmentation.ROLLING)
            }
        }

        assertArrayEquals(covariance(plain), covariance(augmented), 0.0)
        assertArrayEquals(expected, actual, 0.0)
        val displacement = Matrix(3, 3)
        assertTrue(augmented.getDisplacementCovariance(displacement))
        assertTrue(displacement.getElementAt(0, 0) > 0.0)
        assertTrue(augmented.getAugmentedVariance() > 0.0)
    }

    @Test
    fun zeroUpdates_whenFixedSequence_neverCorrectHeadingAndAreBitIdenticalToGoldenValues() {
        // golden values captured with the code as it was before updatePosition was added: the
        // zero updates must not change by a single bit
        val plain = createFilter()
        val plainResults = runGoldenSequence(plain, marks = false)

        assertEquals(GOLDEN_UPDATES * GOLDEN_CHUNK, plainResults.size)
        assertHeadingNeverCorrected(plainResults)
        assertEquals(GOLDEN_CORRECTIONS_HASH, bitHash(plainResults))
        assertEquals(GOLDEN_COVARIANCE_HASH, bitHash(covariance(plain)))
        val p = covariance(plain)
        for (i in 0 until 15) {
            assertEquals(GOLDEN_VARIANCES[i], p[i * 15 + i], 0.0)
        }

        val augmented = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        augmented.augmentation = augmentation
        augmentation.setPathStep(DoubleArray(15) { 0.01 * (it + 1) })
        val augmentedResults = runGoldenSequence(augmented, marks = true)

        assertHeadingNeverCorrected(augmentedResults)
        assertEquals(GOLDEN_AUGMENTED_CORRECTIONS_HASH, bitHash(augmentedResults))
        assertEquals(GOLDEN_COVARIANCE_HASH, bitHash(covariance(augmented)))
    }

    @Test
    fun updatePosition_whenHeadingIsCoupledToPosition_correctsHeadingOnlyWhenAsked() {
        // a horizontal specific force couples the heading error to velocity and then to position
        val free = createCoupledFilter()
        val consider = createCoupledFilter()
        val heading = PoseErrorStateKalmanFilter.HEADING_INDEX
        val position = PoseErrorStateKalmanFilter.POSITION_INDEX
        assertTrue(abs(free.getCovarianceAt(heading, position)) > 1e-9)
        val headingVariance = free.getCovarianceAt(heading, heading)
        // not parallel to the horizontal force: a heading error moves the position across it
        val innovation = doubleArrayOf(0.3, 0.2, 0.1)
        val noise = isotropicNoise(0.01)

        val freeErrors = free.updatePosition(innovation, 3, noise, applyHeadingGain = true)

        assertTrue(abs(freeErrors[heading]) > 1e-6)
        assertTrue(free.getCovarianceAt(heading, heading) < headingVariance)
        assertSymmetric(free)
        assertPositiveSemiDefinite(free)

        val considerErrors =
            consider.updatePosition(innovation, 3, noise, applyHeadingGain = false)

        assertEquals(0.0, considerErrors[heading], 0.0)
        assertTrue(consider.getCovarianceAt(heading, heading) >= headingVariance)
        assertEquals(headingVariance, consider.getCovarianceAt(heading, heading), 1e-15)
        // the position is corrected in both cases
        assertTrue(abs(considerErrors[position]) > 0.1)
        assertTrue(abs(freeErrors[position]) > 0.1)
        assertSymmetric(consider)
        assertPositiveSemiDefinite(consider)

        // the same with a horizontal fix
        val free2 = createCoupledFilter()
        val consider2 = createCoupledFilter()
        assertTrue(abs(free2.updatePosition(innovation, 2, noise, true)[heading]) > 1e-6)
        assertTrue(free2.getCovarianceAt(heading, heading) < headingVariance)
        assertEquals(0.0, consider2.updatePosition(innovation, 2, noise, false)[heading], 0.0)
        assertEquals(headingVariance, consider2.getCovarianceAt(heading, heading), 1e-15)
    }

    @Test
    fun updatePosition_whenThreeComponentsAndIsotropicNoise_equalsGenericKalmanUpdate() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val innovation = doubleArrayOf(0.3, -0.2, 0.1)
        val noise = isotropicNoise(0.05)
        val expected = referenceUpdate(before, innovation, 3, noise, applyHeadingGain = false)

        val errors = filter.updatePosition(innovation, 3, noise, applyHeadingGain = false)

        assertClose(expected.corrections, errors)
        assertClose(expected.covariance, covariance(filter))
        assertEquals(0.0, errors[PoseErrorStateKalmanFilter.HEADING_INDEX], 0.0)
    }

    @Test
    fun updatePosition_whenFullNoiseCovariance_equalsGenericKalmanUpdate() {
        // correlated noise, 2 and 3 components, with and without the heading gain
        for (size in 2..3) {
            for (applyHeadingGain in listOf(false, true)) {
                val filter = createCoupledFilter()
                val before = covariance(filter)
                val innovation = doubleArrayOf(-0.15, 0.25, 0.05)
                val noise = correlatedNoise()
                val expected = referenceUpdate(before, innovation, size, noise, applyHeadingGain)

                val errors = filter.updatePosition(innovation, size, noise, applyHeadingGain)

                assertClose(expected.corrections, errors)
                assertClose(expected.covariance, covariance(filter))
            }
        }
    }

    @Test
    fun updatePosition_whenTwoComponents_changesDownPositionOnlyThroughCorrelations() {
        val down = PoseErrorStateKalmanFilter.POSITION_INDEX + 2
        // the elements of R outside the 2×2 block are not read
        val noise = correlatedNoise()
        noise.setElementAt(2, 2, Double.NaN)
        noise.setElementAt(0, 2, 1.0e6)
        noise.setElementAt(2, 1, -1.0e6)
        // only the first two elements of the innovation are read
        val innovation = doubleArrayOf(0.3, -0.2, Double.NaN)

        // diagonal P: the down position is not correlated with the fix and stays as it was
        val diagonal = createFilter()
        val downVariance = diagonal.getCovarianceAt(down, down)
        val diagonalErrors = diagonal.updatePosition(innovation, 2, noise, true)
        assertEquals(0.0, diagonalErrors[down], 0.0)
        assertEquals(downVariance, diagonal.getCovarianceAt(down, down), 0.0)
        assertTrue(abs(diagonalErrors[PoseErrorStateKalmanFilter.POSITION_INDEX]) > 0.01)
        assertTrue(
            diagonal.getCovarianceAt(
                PoseErrorStateKalmanFilter.POSITION_INDEX,
                PoseErrorStateKalmanFilter.POSITION_INDEX
            ) < SD_POSITION * SD_POSITION
        )

        // correlated P: it matches the matrix reference
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val expected = referenceUpdate(
            before, doubleArrayOf(0.3, -0.2), 2, correlatedNoise(), applyHeadingGain = true
        )
        val errors = filter.updatePosition(innovation, 2, noise, applyHeadingGain = true)
        assertClose(expected.corrections, errors)
        assertClose(expected.covariance, covariance(filter))
        assertTrue(filter.getCovarianceAt(down, down) <= before[down * 15 + down])
    }

    @Test
    fun updatePosition_whenCalledAThousandTimes_keepsCovarianceSymmetricAndNonNegative() {
        val random = Random(58L)
        val filter = createFilter()
        val attitude = Quaternion()
        val force = DoubleArray(3)
        val innovation = DoubleArray(3)
        val noise = Matrix(3, 3)
        val factor = DoubleArray(9)
        repeat(1000) {
            force[0] = 3.0 * random.nextGaussian()
            force[1] = 3.0 * random.nextGaussian()
            force[2] = -G + random.nextGaussian()
            repeat(5) { filter.predict(0.01, attitude, force) }

            // random positive semi-definite R = A Aᵀ, sometimes singular
            val scale = if (random.nextInt(10) == 0) 0.0 else 0.01 + random.nextDouble()
            for (i in 0 until 9) {
                factor[i] = scale * random.nextGaussian()
            }
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    var sum = 0.0
                    for (k in 0 until 3) {
                        sum += factor[i * 3 + k] * factor[j * 3 + k]
                    }
                    noise.setElementAt(i, j, sum)
                }
                innovation[i] = random.nextGaussian()
            }
            val size = 2 + random.nextInt(2)

            filter.updatePosition(innovation, size, noise, random.nextBoolean())

            assertSymmetric(filter)
            for (i in 0 until 15) {
                assertTrue(filter.getCovarianceAt(i, i) >= 0.0)
            }
        }
        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun updatePosition_withAugmentation_neverAltersTheFifteenStates() {
        val plain = createFilter()
        val augmented = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        augmented.augmentation = augmentation
        augmentation.setPathStep(DoubleArray(15) { 0.01 * (it + 1) })
        var augmentedCorrection = 0.0

        val expected = runPositionSequence(plain)
        val actual = runPositionSequence(augmented) { step ->
            when (step) {
                5 -> {
                    augmented.markClone(FilterAugmentation.START)
                    augmented.markClone(FilterAugmentation.PATH)
                }
                20 -> augmented.markClone(FilterAugmentation.ROLLING)
                40 -> augmented.markClone(FilterAugmentation.END)
            }
            augmentedCorrection += augmented.augmentedCorrections.sumOf { abs(it) }
        }

        assertArrayEquals(expected, actual, 0.0)
        assertArrayEquals(covariance(plain), covariance(augmented), 0.0)
        // the augmented states were updated too
        assertTrue(augmentedCorrection > 0.0)
        val displacement = Matrix(3, 3)
        assertTrue(augmented.getDisplacementCovariance(displacement))
        for (i in 0 until 3) {
            assertTrue(displacement.getElementAt(i, i) > 0.0)
            for (j in 0 until 3) {
                assertEquals(
                    displacement.getElementAt(i, j), displacement.getElementAt(j, i), 1e-12
                )
            }
        }
        assertTrue(augmented.getAugmentedVariance() > 0.0)
    }

    @Test
    fun updatePosition_whenInvalidArguments_throwsAndLeavesCovarianceUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val innovation = doubleArrayOf(0.1, 0.2, 0.3)
        val noise = isotropicNoise(0.1)

        for (size in listOf(-1, 0, 1, 4)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.updatePosition(innovation, size, noise, true)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updatePosition(DoubleArray(2), 3, noise, true)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updatePosition(DoubleArray(1), 2, noise, true)
        }
        for (invalid in listOf(Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.updatePosition(doubleArrayOf(0.1, invalid, 0.3), 3, noise, true)
            }
            assertThrows(IllegalArgumentException::class.java) {
                filter.updatePosition(doubleArrayOf(0.1, 0.2, invalid), 3, noise, true)
            }
        }
        // not 3×3
        assertThrows(IllegalArgumentException::class.java) {
            filter.updatePosition(innovation, 2, Matrix(2, 2), true)
        }
        // not finite, not symmetric, negative variance, not positive semi-definite
        val invalidNoises = listOf(
            isotropicNoise(0.1).also { it.setElementAt(1, 1, Double.NaN) },
            isotropicNoise(0.1).also { it.setElementAt(0, 1, 0.005) },
            isotropicNoise(0.1).also { it.setElementAt(0, 0, -0.01) },
            isotropicNoise(0.1).also {
                it.setElementAt(0, 1, 0.02)
                it.setElementAt(1, 0, 0.02)
            }
        )
        for (invalid in invalidNoises) {
            for (size in 2..3) {
                assertThrows(IllegalArgumentException::class.java) {
                    filter.updatePosition(innovation, size, invalid, false)
                }
            }
        }
        // a 3×3 matrix whose third row is not valid is rejected only for 3 components
        val invalidDown = isotropicNoise(0.1).also { it.setElementAt(2, 2, -1.0) }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updatePosition(innovation, 3, invalidDown, false)
        }
        assertArrayEquals(before, covariance(filter), 0.0)
        filter.updatePosition(innovation, 2, invalidDown, false)
    }

    @Test
    fun updatePosition_whenInnovationCovarianceIsSingular_throwsIllegalStateException() {
        // neither the position block of P nor R has any variance
        for (size in 2..3) {
            val filter = createFilter(positionSd = 0.0)
            val before = covariance(filter)
            assertThrows(IllegalStateException::class.java) {
                filter.updatePosition(DoubleArray(3), size, Matrix(3, 3), true)
            }
            assertArrayEquals(before, covariance(filter), 0.0)
        }
    }

    @Test
    fun updatePosition_whenNoiseIsSingular_isAccepted_andReturnsSharedArray() {
        // a positive semi-definite R is enough while P makes S invertible
        val filter = createCoupledFilter()
        val shared = filter.updateZeroVelocity(doubleArrayOf(0.0, 0.0, 0.0), 0.01)

        val errors = filter.updatePosition(doubleArrayOf(0.1, -0.1, 0.05), 3, Matrix(3, 3), true)

        assertSame(shared, errors)
        // a noise-free fix removes the whole position uncertainty
        for (i in 0 until 3) {
            val index = PoseErrorStateKalmanFilter.POSITION_INDEX + i
            assertEquals(0.0, filter.getCovarianceAt(index, index), 1e-12)
        }
        assertSymmetric(filter)
    }

    @Test
    fun positionInnovationStatistic_whenTwoComponentsAndCorrelatedNoise_equalsHandComputedValue() {
        val filter = createCoupledFilter()
        val noise = correlatedNoise()
        val innovation = doubleArrayOf(0.3, -0.2, 99.0)

        // S = P[0:2, 0:2] + R, d² = δzᵀ S⁻¹ δz written with the 2×2 adjugate
        val s00 = positionBlock(filter, 0, 0) + noise.getElementAt(0, 0)
        val s01 = positionBlock(filter, 0, 1) + noise.getElementAt(0, 1)
        val s11 = positionBlock(filter, 1, 1) + noise.getElementAt(1, 1)
        val determinant = s00 * s11 - s01 * s01
        val expected = (s11 * 0.3 * 0.3 - 2.0 * s01 * 0.3 * -0.2 + s00 * 0.2 * 0.2) / determinant

        val statistic = filter.positionInnovationStatistic(innovation, 2, noise)

        assertEquals(expected, statistic, 1e-9 * expected)
    }

    @Test
    fun positionInnovationStatistic_whenThreeComponentsAndCorrelatedNoise_equalsHandComputedValue() {
        val filter = createCoupledFilter()
        val noise = correlatedNoise()
        val innovation = doubleArrayOf(0.3, -0.2, 0.1)

        val s = Matrix(3, 3)
        for (m in 0 until 3) {
            for (n in 0 until 3) {
                s.setElementAt(m, n, positionBlock(filter, m, n) + noise.getElementAt(m, n))
            }
        }
        val inverse = Utils.inverse(s)
        var expected = 0.0
        for (m in 0 until 3) {
            for (n in 0 until 3) {
                expected += innovation[m] * inverse.getElementAt(m, n) * innovation[n]
            }
        }

        val statistic = filter.positionInnovationStatistic(innovation, 3, noise)

        assertEquals(expected, statistic, 1e-9 * expected)
    }

    @Test
    fun positionInnovationStatistic_whenAlreadyUpdated_leavesFilterBitIdentical() {
        val reference = createCoupledFilter()
        val filter = createCoupledFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        filter.augmentation = augmentation
        filter.markClone(FilterAugmentation.START)
        val before = covariance(filter)
        val crossBefore = DoubleArray(15 * augmentation.columnCount)
        augmentation.copyCrossCovarianceTo(crossBefore)
        val noise = correlatedNoise()
        val innovation = doubleArrayOf(0.3, -0.2, 0.1)

        for (size in 2..3) {
            filter.positionInnovationStatistic(innovation, size, noise)
        }

        assertArrayEquals(before, covariance(filter), 0.0)
        val crossAfter = DoubleArray(15 * augmentation.columnCount)
        augmentation.copyCrossCovarianceTo(crossAfter)
        assertArrayEquals(crossBefore, crossAfter, 0.0)
        // the next update is the one of a filter that never computed the statistic
        val expected = reference.updatePosition(innovation, 3, noise, true)
        val actual = filter.updatePosition(innovation, 3, noise, true)
        assertArrayEquals(expected, actual, 0.0)
        assertArrayEquals(covariance(reference), covariance(filter), 0.0)
    }

    @Test
    fun positionInnovationStatistic_whenInnovationCovarianceIsNotPositiveDefinite_returnsNaN() {
        for (size in 2..3) {
            val filter = createFilter(positionSd = 0.0)
            val before = covariance(filter)

            val statistic = filter.positionInnovationStatistic(DoubleArray(3), size, Matrix(3, 3))

            assertTrue(statistic.isNaN())
            assertArrayEquals(before, covariance(filter), 0.0)
        }
    }

    @Test
    fun positionInnovationStatistic_whenThreeComponentsAndTwoNegativeEigenvalues_returnsNaN() {
        // a positive determinant is not enough: two negative eigenvalues also give one, and the
        // statistic would then be negative and pass any gate
        for (diagonal in listOf(doubleArrayOf(-1.0, -1.0, 1.0), doubleArrayOf(1.0, -1.0, -1.0))) {
            val filter = createFilter()
            val field = PoseErrorStateKalmanFilter::class.java.getDeclaredField("p")
            field.isAccessible = true
            val p = field.get(filter) as DoubleArray
            for (i in 0 until 3) {
                p[(6 + i) * 15 + 6 + i] = diagonal[i]
            }

            val statistic =
                filter.positionInnovationStatistic(doubleArrayOf(1.0, 1.0, 0.0), 3, Matrix(3, 3))

            assertTrue(diagonal.contentToString(), statistic.isNaN())
        }
    }

    @Test
    fun positionInnovationStatistic_whenInvalidArguments_throwsIllegalArgumentException() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val innovation = doubleArrayOf(0.1, 0.2, 0.3)
        val noise = isotropicNoise(0.1)

        for (size in listOf(-1, 0, 1, 4)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.positionInnovationStatistic(innovation, size, noise)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.positionInnovationStatistic(DoubleArray(2), 3, noise)
        }
        for (invalid in listOf(Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.positionInnovationStatistic(doubleArrayOf(0.1, invalid, 0.3), 3, noise)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.positionInnovationStatistic(innovation, 2, Matrix(2, 2))
        }
        val notSymmetric = isotropicNoise(0.1).also { it.setElementAt(0, 1, 0.005) }
        val negative = isotropicNoise(0.1).also { it.setElementAt(0, 0, -0.01) }
        for (invalid in listOf(notSymmetric, negative)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.positionInnovationStatistic(innovation, 3, invalid)
            }
        }
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun positionInnovationStatistic_whenCalled_doesNotAllocate() {
        val filter = createCoupledFilter()
        val noise = correlatedNoise()
        val innovation = doubleArrayOf(0.3, -0.2, 0.1)
        val singular = createFilter(positionSd = 0.0)
        val zero = Matrix(3, 3)
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            sink += filter.positionInnovationStatistic(innovation, 2, noise)
            sink += filter.positionInnovationStatistic(innovation, 3, noise)
            if (singular.positionInnovationStatistic(innovation, 2, zero).isNaN()) sink += 1.0
            if (singular.positionInnovationStatistic(innovation, 3, zero).isNaN()) sink += 1.0
        }

        assertEquals(reference, allocated)
        assertTrue(sink.isFinite())
    }

    @Test
    fun reinitialisePosition_whenThreeComponents_setsBlockAndClearsCrossTerms() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val noise = correlatedNoise()
        // the position block is correlated with the rest before the call
        assertTrue(abs(before[6 * 15 + 3]) > 0.0)

        filter.reinitialisePosition(noise, 3)

        val after = covariance(filter)
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                val inBlockI = i in 6..8
                val inBlockJ = j in 6..8
                val expected = when {
                    inBlockI && inBlockJ -> noise.getElementAt(i - 6, j - 6)
                    inBlockI || inBlockJ -> 0.0
                    else -> before[i * 15 + j]
                }
                assertEquals("($i, $j)", expected, after[i * 15 + j], 0.0)
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun reinitialisePosition_whenTwoComponents_keepsDownVarianceAndClearsItsCorrelations() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val noise = correlatedNoise()

        filter.reinitialisePosition(noise, 2)

        val after = covariance(filter)
        assertEquals(noise.getElementAt(0, 0), after[6 * 15 + 6], 0.0)
        assertEquals(noise.getElementAt(0, 1), after[6 * 15 + 7], 0.0)
        assertEquals(noise.getElementAt(1, 1), after[7 * 15 + 7], 0.0)
        // the down position keeps its variance and its correlations with the states that were
        // not replaced, but loses the ones with the replaced north and east positions
        assertEquals(before[8 * 15 + 8], after[8 * 15 + 8], 0.0)
        for (j in 6..7) {
            assertEquals(0.0, after[8 * 15 + j], 0.0)
            assertEquals(0.0, after[j * 15 + 8], 0.0)
        }
        // untouched elsewhere
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                if (i !in 6..8 && j !in 6..8) {
                    assertEquals(before[i * 15 + j], after[i * 15 + j], 0.0)
                }
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun reinitialisePosition_whenVelocityStandardDeviation_addsItsSquareToTheReplacedVelocityAxes() {
        for (size in 2..3) {
            val reference = createCoupledFilter()
            reference.reinitialisePosition(correlatedNoise(), size)
            val expected = covariance(reference)
            for (m in 0 until size) {
                expected[(3 + m) * 15 + 3 + m] += 4.0
            }
            val filter = createCoupledFilter()

            filter.reinitialisePosition(correlatedNoise(), size, 2.0)

            // only the variance of the velocity of the replaced axes differs from the plain call
            assertArrayEquals(expected, covariance(filter), 1e-12)
            assertSymmetric(filter)
            assertPositiveSemiDefinite(filter)
        }
    }

    @Test
    fun reinitialisePosition_whenInvalidVelocityStandardDeviation_throwsAndLeavesCovarianceUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        for (invalid in listOf(-1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialisePosition(isotropicNoise(0.1), 3, invalid)
            }
        }
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun reinitialisePosition_whenAugmented_clearsCrossCovarianceOfReplacedStatesOnly() {
        val filter = createCoupledFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        filter.augmentation = augmentation
        augmentation.setPathStep(DoubleArray(15) { 0.01 * (it + 1) })
        filter.markClone(FilterAugmentation.START)
        filter.markClone(FilterAugmentation.PATH)
        repeat(50) {
            filter.predict(0.01, Quaternion(), doubleArrayOf(3.0, -2.0, -9.8))
        }
        val columns = augmentation.columnCount
        val crossBefore = DoubleArray(15 * columns)
        augmentation.copyCrossCovarianceTo(crossBefore)
        val sigmaBefore = DoubleArray(columns * columns)
        augmentation.copyCovarianceTo(sigmaBefore)
        assertTrue(crossBefore.any { it != 0.0 })

        filter.reinitialisePosition(correlatedNoise(), 2)

        val crossAfter = DoubleArray(15 * columns)
        augmentation.copyCrossCovarianceTo(crossAfter)
        val sigmaAfter = DoubleArray(columns * columns)
        augmentation.copyCovarianceTo(sigmaAfter)
        for (row in 0 until 15) {
            for (c in 0 until columns) {
                val expected = if (row == 6 || row == 7) 0.0 else crossBefore[row * columns + c]
                assertEquals(expected, crossAfter[row * columns + c], 0.0)
            }
        }
        // the distance in progress stays valid
        assertArrayEquals(sigmaBefore, sigmaAfter, 0.0)
        assertTrue(filter.getAugmentedVariance().isFinite())
    }

    @Test
    fun reinitialisePosition_thenStatistic_usesNewPositionVariance() {
        val filter = createCoupledFilter()
        val noise = isotropicNoise(0.5)
        filter.reinitialisePosition(noise, 3)

        // S = 2 R, so d² = |δz|² / (2 · 0.25)
        val statistic = filter.positionInnovationStatistic(doubleArrayOf(1.0, 0.0, 0.0), 3, noise)

        assertEquals(2.0, statistic, 1e-12)
    }

    @Test
    fun reinitialisePosition_whenInvalidArguments_throwsAndLeavesCovarianceUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val noise = isotropicNoise(0.1)

        for (size in listOf(-1, 0, 1, 4)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialisePosition(noise, size)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.reinitialisePosition(Matrix(2, 2), 2)
        }
        val invalidNoises = listOf(
            isotropicNoise(0.1).also { it.setElementAt(1, 1, Double.NaN) },
            isotropicNoise(0.1).also { it.setElementAt(0, 1, 0.005) },
            isotropicNoise(0.1).also { it.setElementAt(0, 0, -0.01) }
        )
        for (invalid in invalidNoises) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialisePosition(invalid, 3)
            }
        }
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun reinitialisePosition_whenCalled_doesNotAllocate() {
        val filter = createCoupledFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        filter.augmentation = augmentation
        val noise = correlatedNoise()
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            filter.reinitialisePosition(noise, 2)
            filter.reinitialisePosition(noise, 3)
        }

        assertEquals(reference, allocated)
        assertTrue(sink > 0.0)
    }

    @Test
    fun addAlignmentUncertainty_whenTrackIsIntegratedWithHeadingError_matchesSignsOfSensitivity() {
        // a track integrated with the true attitude C and with Ĉ = (I + [δψ∧]) C, δψ = (0, 0, ε)
        val epsilon = 1e-4
        val pivot = doubleArrayOf(3.0, -2.0, 1.0)
        val track = integrateWithHeadingError(epsilon, pivot)
        val errors = DoubleArray(6) { track.estimated[it] - track.truth[it] }
        // the track is long and fast enough on both horizontal axes for the signs to show
        for (i in intArrayOf(0, 1, 3, 4)) {
            assertTrue("error $i is too small: ${errors[i]}", abs(errors[i]) > 1e-5)
        }

        // sensitivity as the implementation builds it: P = σ² j jᵀ on a filter with P = 0, and
        // j[heading] = 1, so the heading column of P over σ² is j
        val filter = PoseErrorStateKalmanFilter(S_RG, S_RA, S_BAD, S_BGD, 0.0, 0.0, 0.0, 0.0, 0.0)
        val yawSd = 0.3
        // velocity is the first block of the integrated state, position the second
        filter.addAlignmentUncertainty(
            yawSd,
            track.estimated[3] - pivot[0],
            track.estimated[4] - pivot[1],
            track.estimated[0],
            track.estimated[1],
            0.0
        )
        val heading = PoseErrorStateKalmanFilter.HEADING_INDEX
        val velocity = PoseErrorStateKalmanFilter.VELOCITY_INDEX
        val position = PoseErrorStateKalmanFilter.POSITION_INDEX
        val p = covariance(filter)
        val j = DoubleArray(15) { p[it * 15 + heading] / (yawSd * yawSd) }

        assertEquals(1.0, j[heading], 1e-15)
        // δv = ε j[δv] and δp = ε j[δp], up to the second order in ε (j is built with the
        // estimated lever arm and velocity, which differ from the true ones by a factor ε)
        for (i in 0 until 3) {
            val velocityError = errors[i]
            val positionError = errors[3 + i]
            assertEquals(
                velocityError,
                epsilon * j[velocity + i],
                1e-3 * abs(velocityError) + 1e-12
            )
            assertEquals(
                positionError,
                epsilon * j[position + i],
                1e-3 * abs(positionError) + 1e-12
            )
        }
        // explicit signs: δp_n = −ε l_e, δp_e = ε l_n, δv_n = −ε v_e, δv_e = ε v_n. Not to the
        // last bit: j is σ² x / σ², which rounds, and the track comes from sines and cosines
        // whose last bit depends on the platform
        val leverNorth = track.estimated[3] - pivot[0]
        val leverEast = track.estimated[4] - pivot[1]
        assertEquals(-leverEast, j[position], 1e-12 * abs(leverEast))
        assertEquals(leverNorth, j[position + 1], 1e-12 * abs(leverNorth))
        assertEquals(-track.estimated[1], j[velocity], 1e-12 * abs(track.estimated[1]))
        assertEquals(track.estimated[0], j[velocity + 1], 1e-12 * abs(track.estimated[0]))
        // nothing else is sensitive to the yaw of the alignment, and the term has rank one
        for (i in 0 until 15) {
            if (i != heading && i !in velocity..velocity + 1 && i !in position..position + 1) {
                assertEquals(0.0, j[i], 0.0)
            }
            for (k in 0 until 15) {
                assertEquals(yawSd * yawSd * j[i] * j[k], p[i * 15 + k], 1e-12)
            }
        }
    }

    @Test
    fun addAlignmentUncertainty_withAugmentedSensitivity_sharesItWithTheClones() {
        val filter = PoseErrorStateKalmanFilter(S_RG, S_RA, S_BAD, S_BGD, 0.0, 0.0, 0.0, 0.0, 0.0)
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = true)
        filter.augmentation = augmentation
        assertTrue(filter.markClone(FilterAugmentation.START))
        assertTrue(filter.markClone(FilterAugmentation.PATH))
        val yawSd = 0.2
        val translationSd = 1.5
        // a clone 4 m north and 3 m east of the pivot: ẑ × lever = (−3, 4)
        val ja = DoubleArray(FilterAugmentation.MAX_COLUMNS)
        ja[0] = -3.0
        ja[1] = 4.0
        val j = DoubleArray(15)
        j[PoseErrorStateKalmanFilter.HEADING_INDEX] = 1.0
        j[PoseErrorStateKalmanFilter.VELOCITY_INDEX] = 0.8
        j[PoseErrorStateKalmanFilter.VELOCITY_INDEX + 1] = 1.2
        j[PoseErrorStateKalmanFilter.POSITION_INDEX] = -7.0
        j[PoseErrorStateKalmanFilter.POSITION_INDEX + 1] = -12.0

        filter.addAlignmentUncertainty(yawSd, -12.0, 7.0, 1.2, -0.8, translationSd, ja)

        val m = augmentation.columnCount
        val cross = DoubleArray(15 * m)
        val sigma = DoubleArray(m * m)
        augmentation.copyCrossCovarianceTo(cross)
        augmentation.copyCovarianceTo(sigma)
        val yawVariance = yawSd * yawSd
        val translationVariance = translationSd * translationSd
        for (row in 0 until 15) {
            for (column in 0 until m) {
                var expected = yawVariance * j[row] * ja[column]
                if (column < 2 && row == PoseErrorStateKalmanFilter.POSITION_INDEX + column) {
                    expected += translationVariance
                }
                assertEquals(expected, cross[row * m + column], 1e-12)
            }
        }
        for (a in 0 until m) {
            for (b in 0 until m) {
                var expected = yawVariance * ja[a] * ja[b]
                if (a == b && a < 2) {
                    expected += translationVariance
                }
                assertEquals(expected, sigma[a * m + b], 1e-12)
            }
        }
        // the clone and the position share the translation and differ by the turn of the
        // lever between them: (−7, −12) − (−3, 4) = (−4, −16) per radian
        val displacement = Matrix(3, 3)
        assertTrue(filter.getDisplacementCovariance(displacement))
        assertEquals(yawVariance * 16.0, displacement.getElementAt(0, 0), 1e-12)
        assertEquals(yawVariance * 64.0, displacement.getElementAt(0, 1), 1e-12)
        assertEquals(yawVariance * 256.0, displacement.getElementAt(1, 1), 1e-12)
    }

    @Test
    fun rotateHorizontalErrors_isTheCongruenceOfTheRotationAndCanBeUndone() {
        val filter = createCoupledFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        filter.augmentation = augmentation
        assertTrue(filter.markClone(FilterAugmentation.START))
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        repeat(50) { filter.predict(0.005, Quaternion(), force) }
        assertTrue(filter.markClone(FilterAugmentation.END))
        repeat(50) { filter.predict(0.005, Quaternion(), force) }
        val m = augmentation.columnCount
        val before = covariance(filter)
        val crossBefore = DoubleArray(15 * m)
        val sigmaBefore = DoubleArray(m * m)
        augmentation.copyCrossCovarianceTo(crossBefore)
        augmentation.copyCovarianceTo(sigmaBefore)
        // one angle per block: attitude, velocity and position (the clones turn with it)
        val angles = doubleArrayOf(0.37, -0.21, 0.52)
        // G turns the horizontal pair of the attitude, velocity and position errors, and G_a
        // the horizontal pair of each clone
        val g = Array(15) { i -> DoubleArray(15) { k -> if (i == k) 1.0 else 0.0 } }
        for (block in 0 until 3) {
            val n = 3 * block
            g[n][n] = cos(angles[block])
            g[n][n + 1] = -sin(angles[block])
            g[n + 1][n] = sin(angles[block])
            g[n + 1][n + 1] = cos(angles[block])
        }
        val ga = Array(m) { i -> DoubleArray(m) { k -> if (i == k) 1.0 else 0.0 } }
        for (n in intArrayOf(0, 3)) {
            ga[n][n] = cos(angles[2])
            ga[n][n + 1] = -sin(angles[2])
            ga[n + 1][n] = sin(angles[2])
            ga[n + 1][n + 1] = cos(angles[2])
        }

        filter.rotateHorizontalErrors(angles[0], angles[1], angles[2])

        val after = covariance(filter)
        val cross = DoubleArray(15 * m)
        val sigma = DoubleArray(m * m)
        augmentation.copyCrossCovarianceTo(cross)
        augmentation.copyCovarianceTo(sigma)
        for (i in 0 until 15) {
            for (k in 0 until 15) {
                var expected = 0.0
                for (a in 0 until 15) {
                    for (b in 0 until 15) {
                        expected += g[i][a] * before[a * 15 + b] * g[k][b]
                    }
                }
                assertEquals(expected, after[i * 15 + k], 1e-12 * maxOf(1.0, abs(expected)))
            }
            for (k in 0 until m) {
                var expected = 0.0
                for (a in 0 until 15) {
                    for (b in 0 until m) {
                        expected += g[i][a] * crossBefore[a * m + b] * ga[k][b]
                    }
                }
                assertEquals(expected, cross[i * m + k], 1e-12 * maxOf(1.0, abs(expected)))
            }
        }
        for (i in 0 until m) {
            for (k in 0 until m) {
                var expected = 0.0
                for (a in 0 until m) {
                    for (b in 0 until m) {
                        expected += ga[i][a] * sigmaBefore[a * m + b] * ga[k][b]
                    }
                }
                assertEquals(expected, sigma[i * m + k], 1e-12 * maxOf(1.0, abs(expected)))
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)

        // the opposite rotation undoes it
        filter.rotateHorizontalErrors(-angles[0], -angles[1], -angles[2])

        val restored = covariance(filter)
        augmentation.copyCrossCovarianceTo(cross)
        augmentation.copyCovarianceTo(sigma)
        assertArrayEquals(before, restored, 1e-12)
        assertArrayEquals(crossBefore, cross, 1e-12)
        assertArrayEquals(sigmaBefore, sigma, 1e-12)

        // zero angles change nothing, to the last bit, and an angle must be finite
        filter.rotateHorizontalErrors(0.0, 0.0, 0.0)
        assertArrayEquals(restored, covariance(filter), 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            filter.rotateHorizontalErrors(0.0, Double.NaN, 0.0)
        }
    }

    @Test
    fun addAlignmentUncertainty_whenAugmentedSensitivityIsTooShort_throwsAndChangesNothing() {
        val filter = createCoupledFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        filter.augmentation = augmentation
        assertTrue(filter.markClone(FilterAugmentation.START))
        val before = covariance(filter)
        val crossBefore = DoubleArray(15 * augmentation.columnCount)
        augmentation.copyCrossCovarianceTo(crossBefore)

        assertThrows(IllegalArgumentException::class.java) {
            filter.addAlignmentUncertainty(
                0.2, 1.0, 2.0, 0.5, 0.5, 1.0, DoubleArray(FilterAugmentation.MAX_COLUMNS - 1)
            )
        }

        val cross = DoubleArray(15 * augmentation.columnCount)
        augmentation.copyCrossCovarianceTo(cross)
        assertArrayEquals(before, covariance(filter), 0.0)
        assertArrayEquals(crossBefore, cross, 0.0)
    }

    @Test
    fun addAlignmentUncertainty_whenCovarianceIsCoupled_addsBothTermsAndStaysPositiveSemiDefinite() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val yawSd = Math.toRadians(35.0)
        val translationSd = 2.5
        val j = DoubleArray(15)
        j[PoseErrorStateKalmanFilter.HEADING_INDEX] = 1.0
        j[PoseErrorStateKalmanFilter.VELOCITY_INDEX] = -(-0.8)
        j[PoseErrorStateKalmanFilter.VELOCITY_INDEX + 1] = 1.2
        j[PoseErrorStateKalmanFilter.POSITION_INDEX] = -7.0
        j[PoseErrorStateKalmanFilter.POSITION_INDEX + 1] = -12.0

        filter.addAlignmentUncertainty(yawSd, -12.0, 7.0, 1.2, -0.8, translationSd)

        val after = covariance(filter)
        for (i in 0 until 15) {
            for (k in 0 until 15) {
                var expected = before[i * 15 + k] + yawSd * yawSd * j[i] * j[k]
                if (i == k && i - PoseErrorStateKalmanFilter.POSITION_INDEX in 0..1) {
                    expected += translationSd * translationSd
                }
                assertEquals(expected, after[i * 15 + k], 1e-12 * maxOf(1.0, abs(expected)))
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)

        // and it stays so through later propagations and updates that correct the heading
        val bodyToNav = rotationMatrix(doubleArrayOf(0.1, -0.2, 0.3))
        val noise = isotropicNoise(4.0)
        for (step in 0 until 400) {
            filter.predict(0.01, bodyToNav, doubleArrayOf(sin(step * 0.05), -0.5, -9.81))
            if (step % 50 == 0) {
                filter.updatePosition(doubleArrayOf(0.5, -1.0, 0.2), 2 + step / 50 % 2, noise, true)
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun addAlignmentUncertainty_thenPositionUpdateAcrossLever_returnsHeadingCorrectionOfTheLever() {
        val heading = PoseErrorStateKalmanFilter.HEADING_INDEX
        val yawSd = 0.5
        val fixSd = 0.5
        val lever = 10.0
        val noise = isotropicNoise(fixSd)
        // share of the innovation attributed to the yaw: σ_yaw² l² / (σ_yaw² l² + P_pp + R)
        val yawVariance = yawSd * yawSd * lever * lever
        val k = yawVariance / (yawVariance + SD_POSITION * SD_POSITION + fixSd * fixSd)
        assertTrue(k > 0.98)

        // lever to the north: a heading error ε moves the estimate ε·l to the east, so a fix 1 m
        // to the east of the estimate (δz_e = p_fix − p̂ = +1, δp_e = −1) is ε = −1 / 10
        val north = createFilter()
        north.addAlignmentUncertainty(yawSd, lever, 0.0, 0.0, 0.0, 0.0)
        val headingVariance = north.getCovarianceAt(heading, heading)
        assertEquals(SD_ATTITUDE * SD_ATTITUDE + yawSd * yawSd, headingVariance, 1e-15)
        val northErrors = north.updatePosition(doubleArrayOf(0.0, 1.0), 2, noise, true)
        assertTrue(northErrors[heading] < 0.0)
        assertEquals(-0.1 * k, northErrors[heading], 1e-12)
        // the estimate was 1 m to the west of the fix: δp_e = −(P_pp / S) · 1 m
        val positionShare = (yawVariance + SD_POSITION * SD_POSITION) /
                (yawVariance + SD_POSITION * SD_POSITION + fixSd * fixSd)
        assertEquals(
            -positionShare,
            northErrors[PoseErrorStateKalmanFilter.POSITION_INDEX + 1],
            1e-12
        )
        assertTrue(north.getCovarianceAt(heading, heading) < 0.05 * headingVariance)
        assertSymmetric(north)
        assertPositiveSemiDefinite(north)

        // the opposite error gives the opposite correction
        val opposite = createFilter()
        opposite.addAlignmentUncertainty(yawSd, lever, 0.0, 0.0, 0.0, 0.0)
        assertEquals(
            0.1 * k,
            opposite.updatePosition(doubleArrayOf(0.0, -1.0, 0.0), 3, noise, true)[heading],
            1e-12
        )

        // lever to the east: a heading error ε moves the estimate −ε·l to the north, so a fix
        // 1 m to the north of the estimate (δp_n = −1) is ε = +1 / 10
        val east = createFilter()
        east.addAlignmentUncertainty(yawSd, 0.0, lever, 0.0, 0.0, 0.0)
        assertEquals(
            0.1 * k,
            east.updatePosition(doubleArrayOf(1.0, 0.0), 2, noise, true)[heading],
            1e-12
        )

        // an innovation along the lever says nothing of the heading
        val along = createFilter()
        along.addAlignmentUncertainty(yawSd, lever, 0.0, 0.0, 0.0, 0.0)
        assertEquals(
            0.0,
            along.updatePosition(doubleArrayOf(1.0, 0.0), 2, noise, true)[heading],
            1e-15
        )

        // and as a consider state the heading is still not corrected
        val consider = createFilter()
        consider.addAlignmentUncertainty(yawSd, lever, 0.0, 0.0, 0.0, 0.0)
        assertEquals(
            0.0,
            consider.updatePosition(doubleArrayOf(0.0, 1.0), 2, noise, false)[heading],
            0.0
        )
        assertEquals(headingVariance, consider.getCovarianceAt(heading, heading), 1e-15)
    }

    @Test
    fun addAlignmentUncertainty_whenStandardDeviationsAreZero_leavesCovarianceUnchanged() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        filter.addAlignmentUncertainty(0.0, 10.0, -5.0, 1.0, 2.0, 0.0)

        val after = covariance(filter)
        for (i in before.indices) {
            assertEquals(before[i].toRawBits(), after[i].toRawBits())
        }

        // only the translation: the two horizontal position variances and nothing else
        filter.addAlignmentUncertainty(0.0, 10.0, -5.0, 1.0, 2.0, 3.0)
        val translated = covariance(filter)
        for (i in before.indices) {
            val row = i / 15 - PoseErrorStateKalmanFilter.POSITION_INDEX
            val expected = if (i / 15 == i % 15 && row in 0..1) before[i] + 9.0 else before[i]
            assertEquals(expected, translated[i], 0.0)
        }

        // only the yaw, at the pivot and at rest: the heading variance and nothing else
        filter.addAlignmentUncertainty(0.2, 0.0, 0.0, 0.0, 0.0, 0.0)
        val rotated = covariance(filter)
        val heading = PoseErrorStateKalmanFilter.HEADING_INDEX
        for (i in before.indices) {
            val expected =
                if (i == heading * 15 + heading) translated[i] + 0.2 * 0.2 else translated[i]
            assertEquals(expected, rotated[i], 0.0)
        }
    }

    @Test
    fun addAlignmentUncertainty_whenInvalidArguments_throwsAndLeavesCovarianceUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val valid = doubleArrayOf(0.5, 10.0, -5.0, 1.0, 2.0, 3.0)
        val invalid = doubleArrayOf(Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY)

        for (index in valid.indices) {
            for (value in invalid) {
                val a = valid.copyOf()
                a[index] = value
                assertThrows(IllegalArgumentException::class.java) {
                    filter.addAlignmentUncertainty(a[0], a[1], a[2], a[3], a[4], a[5])
                }
            }
        }
        // a standard deviation cannot be negative; a lever arm or a velocity can
        assertThrows(IllegalArgumentException::class.java) {
            filter.addAlignmentUncertainty(-0.5, 10.0, -5.0, 1.0, 2.0, 3.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.addAlignmentUncertainty(0.5, 10.0, -5.0, 1.0, 2.0, -3.0)
        }

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    /**
     * Runs the closed loop at 50, 200 and 500 Hz on a static trajectory and checks that the bias
     * estimates reach the injected values on the observable axes, with the same result at every
     * rate.
     */
    private fun assertBiasConvergence(trajectory: Trajectory) {
        val accelerometerDown = DoubleArray(RATES.size)
        val gyroscopeNorth = DoubleArray(RATES.size)
        val gyroscopeEast = DoubleArray(RATES.size)
        for ((index, rate) in RATES.withIndex()) {
            val loop = runClosedLoop(trajectory, rate)

            // errors of the bias estimates, resolved in the navigation frame with the true
            // attitude so the observable axes are the same for every device orientation
            val accelerometerError = loop.rotateWithTruth(
                DoubleArray(3) { loop.accelerometerBias[it] - TRUE_ACCELEROMETER_BIAS_NED[it] }
            )
            val gyroscopeError = loop.rotateWithTruth(
                DoubleArray(3) { loop.gyroscopeBias[it] - TRUE_GYROSCOPE_BIAS_NED[it] }
            )
            val trueAccelerometer = loop.rotateWithTruth(TRUE_ACCELEROMETER_BIAS_NED)
            val trueGyroscope = loop.rotateWithTruth(TRUE_GYROSCOPE_BIAS_NED)

            // guard against a vacuous test: the injected values are far above the tolerances
            assertTrue(abs(trueAccelerometer[2]) > 5.0 * ACCELEROMETER_BIAS_TOLERANCE)
            assertTrue(abs(trueGyroscope[0]) > 5.0 * GYROSCOPE_BIAS_TOLERANCE)
            assertTrue(abs(trueGyroscope[1]) > 5.0 * GYROSCOPE_BIAS_TOLERANCE)

            assertEquals(
                "accelerometer bias down at $rate Hz",
                0.0, accelerometerError[2], ACCELEROMETER_BIAS_TOLERANCE
            )
            assertEquals(
                "gyroscope bias north at $rate Hz", 0.0, gyroscopeError[0], GYROSCOPE_BIAS_TOLERANCE
            )
            assertEquals(
                "gyroscope bias east at $rate Hz", 0.0, gyroscopeError[1], GYROSCOPE_BIAS_TOLERANCE
            )

            accelerometerDown[index] = accelerometerError[2] + trueAccelerometer[2]
            gyroscopeNorth[index] = gyroscopeError[0] + trueGyroscope[0]
            gyroscopeEast[index] = gyroscopeError[1] + trueGyroscope[1]
        }

        // same result at every rate
        for (index in 1 until RATES.size) {
            assertEquals(
                accelerometerDown[0], accelerometerDown[index], ACCELEROMETER_BIAS_TOLERANCE
            )
            assertEquals(gyroscopeNorth[0], gyroscopeNorth[index], GYROSCOPE_BIAS_TOLERANCE)
            assertEquals(gyroscopeEast[0], gyroscopeEast[index], GYROSCOPE_BIAS_TOLERANCE)
        }
    }

    private fun runClosedLoop(trajectory: Trajectory, rate: Int): ClosedLoop {
        val errors = ImuErrorModel(
            accelerometerBias = ACCELEROMETER_BIAS_DEVICE.copyOf(),
            accelerometerNoiseStd = ACCELEROMETER_NOISE_SD,
            gyroscopeBias = GYROSCOPE_BIAS_DEVICE.copyOf(),
            gyroscopeNoiseStd = GYROSCOPE_NOISE_SD
        )
        val samples = SensorStreamSimulator.simulate(trajectory, rate, errors)
        val dt = 1.0 / rate
        // S = σ² τ_i (Groves eq. 14.83)
        val filter = PoseErrorStateKalmanFilter(
            gyroscopeNoisePsd = GYROSCOPE_NOISE_SD * GYROSCOPE_NOISE_SD * dt,
            accelerometerNoisePsd = ACCELEROMETER_NOISE_SD * ACCELEROMETER_NOISE_SD * dt,
            initialAttitudeStandardDeviation = 0.01,
            initialVelocityStandardDeviation = 0.01,
            initialPositionStandardDeviation = 0.0,
            initialAccelerometerBiasStandardDeviation = 0.1,
            initialGyroscopeBiasStandardDeviation = 0.02
        )
        val loop = ClosedLoop(filter, bodyToNed(samples[0].truth.attitude))
        for (k in 1 until samples.size) {
            val sample = samples[k]
            val sampleDt = (sample.timestampNs - samples[k - 1].timestampNs) * 1e-9
            loop.step(sampleDt, toNed(sample.accelerometer), toNed(sample.gyroscope))
        }
        return loop
    }

    /**
     * Runs a fixed sequence of predictions (rotated attitude, varying specific force) and
     * zero-velocity / zero-position updates, and returns every correction produced.
     */
    private fun runAugmentationSequence(
        filter: PoseErrorStateKalmanFilter,
        beforeStep: (Int) -> Unit = {}
    ): DoubleArray {
        val bodyToNav = rotationMatrix(doubleArrayOf(0.1, -0.2, 0.3))
        val results = ArrayList<Double>()
        for (step in 0 until 100) {
            beforeStep(step)
            val force = doubleArrayOf(0.1 * sin(step * 0.3), -0.2, -9.81 + 0.05 * cos(step * 0.1))
            filter.predict(0.01, bodyToNav, force)
            if (step % 5 == 0) {
                val velocity = doubleArrayOf(0.01 * step % 0.03, -0.02, 0.005)
                results.addAll(filter.updateZeroVelocity(velocity, 0.05).toList())
            }
            if (step % 9 == 0) {
                val displacement = doubleArrayOf(0.002, -0.001, 0.003 * sin(step.toDouble()))
                results.addAll(
                    filter.updateZeroPositionDisplacement(
                        displacement, doubleArrayOf(0.0, 0.0, 0.0), 0.02
                    ).toList()
                )
            }
        }
        return results.toDoubleArray()
    }

    private fun createFilter(positionSd: Double = SD_POSITION) = PoseErrorStateKalmanFilter(
        S_RG, S_RA, S_BAD, S_BGD,
        SD_ATTITUDE, SD_VELOCITY, positionSd, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
    )

    private fun positionBlock(filter: PoseErrorStateKalmanFilter, row: Int, column: Int) =
        filter.getCovarianceAt(
            PoseErrorStateKalmanFilter.POSITION_INDEX + row,
            PoseErrorStateKalmanFilter.POSITION_INDEX + column
        )

    private fun covariance(filter: PoseErrorStateKalmanFilter): DoubleArray {
        val result = DoubleArray(15 * 15)
        filter.getCovariance(result)
        return result
    }

    private fun assertInitialCovariance(
        filter: PoseErrorStateKalmanFilter,
        attitude: Double,
        velocity: Double,
        position: Double,
        accelerometerBias: Double,
        gyroscopeBias: Double
    ) {
        val standardDeviations =
            doubleArrayOf(attitude, velocity, position, accelerometerBias, gyroscopeBias)
        val p = covariance(filter)
        val sd = DoubleArray(15)
        filter.getStandardDeviations(sd)
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                val expected = if (i == j) {
                    standardDeviations[i / 3] * standardDeviations[i / 3]
                } else {
                    0.0
                }
                assertEquals(expected, p[i * 15 + j], 0.0)
                assertEquals(expected, filter.getCovarianceAt(i, j), 0.0)
            }
            assertEquals(standardDeviations[i / 3], sd[i], 1e-15)
        }
    }

    private fun assertSymmetric(filter: PoseErrorStateKalmanFilter) {
        val p = covariance(filter)
        for (i in 0 until 15) {
            for (j in i + 1 until 15) {
                assertEquals(p[i * 15 + j], p[j * 15 + i], 0.0)
            }
        }
    }

    /**
     * Checks that `P` is positive semi-definite: non-negative diagonal and no negative eigenvalue
     * of the correlation matrix `D⁻¹ P D⁻¹` (same definiteness as `P`, but well scaled: the
     * variances of `P` span more than ten orders of magnitude).
     */
    private fun assertPositiveSemiDefinite(filter: PoseErrorStateKalmanFilter) {
        val p = covariance(filter)
        val scale = DoubleArray(15)
        for (i in 0 until 15) {
            val variance = p[i * 15 + i]
            assertTrue("variance $i is negative: $variance", variance >= 0.0)
            scale[i] = if (variance > 0.0) 1.0 / sqrt(variance) else 1.0
        }
        val correlation = DoubleArray(15 * 15) { p[it] * scale[it / 15] * scale[it % 15] }
        val eigenvalues = symmetricEigenvalues(correlation, 15)
        val min = eigenvalues.minOrNull() ?: Double.NaN
        assertTrue("smallest eigenvalue of the correlation matrix: $min", min >= -1e-9)
    }

    /**
     * Eigenvalues of a symmetric matrix with the cyclic Jacobi method.
     */
    private fun symmetricEigenvalues(matrix: DoubleArray, n: Int): DoubleArray {
        val a = matrix.copyOf()
        repeat(100) {
            var off = 0.0
            for (i in 0 until n) {
                for (j in i + 1 until n) {
                    off += a[i * n + j] * a[i * n + j]
                }
            }
            if (off < 1e-30) {
                return DoubleArray(n) { a[it * n + it] }
            }
            for (p in 0 until n) {
                for (q in p + 1 until n) {
                    val apq = a[p * n + q]
                    if (apq == 0.0) continue
                    val theta = (a[q * n + q] - a[p * n + p]) / (2.0 * apq)
                    val t = (if (theta >= 0.0) 1.0 else -1.0) /
                            (abs(theta) + sqrt(theta * theta + 1.0))
                    val c = 1.0 / sqrt(t * t + 1.0)
                    val s = t * c
                    for (k in 0 until n) {
                        val akp = a[k * n + p]
                        val akq = a[k * n + q]
                        a[k * n + p] = c * akp - s * akq
                        a[k * n + q] = s * akp + c * akq
                    }
                    for (k in 0 until n) {
                        val apk = a[p * n + k]
                        val aqk = a[q * n + k]
                        a[p * n + k] = c * apk - s * aqk
                        a[q * n + k] = s * apk + c * aqk
                    }
                }
            }
        }
        return DoubleArray(n) { a[it * n + it] }
    }

    /**
     * Runs a fixed sequence of predictions and zero updates that only uses exactly rounded
     * arithmetic (no trigonometric function), so that its results are the same bits on every
     * platform. Returns, for every update, the 15 corrections followed by the 10 augmented
     * corrections and, with [marks], the displacement covariance and the path variance at the end.
     */
    private fun runGoldenSequence(filter: PoseErrorStateKalmanFilter, marks: Boolean): DoubleArray {
        val attitude = Quaternion(1.0, 0.1, -0.2, 0.3)
        val force = DoubleArray(3)
        val velocity = DoubleArray(3)
        val position = DoubleArray(3)
        val held = DoubleArray(3)
        val displacement = Matrix(3, 3)
        val results = ArrayList<Double>()
        for (step in 0 until 60) {
            if (marks) {
                when (step) {
                    5 -> {
                        filter.markClone(FilterAugmentation.START)
                        filter.markClone(FilterAugmentation.PATH)
                    }
                    20 -> filter.markClone(FilterAugmentation.ROLLING)
                    40 -> filter.markClone(FilterAugmentation.END)
                }
            }
            force[0] = 0.5 - 0.02 * step
            force[1] = -0.3 + 0.01 * (step % 7)
            force[2] = -9.81 + 0.001 * step
            filter.predict(0.01, attitude, force)
            if (step % 5 == 0) {
                velocity[0] = 0.01 - 0.001 * (step % 3)
                velocity[1] = -0.02
                velocity[2] = 0.005
                results.addAll(filter.updateZeroVelocity(velocity, 0.05).toList())
                results.addAll(filter.augmentedCorrections.toList())
            }
            if (step % 9 == 0) {
                position[0] = 0.002
                position[1] = -0.001
                position[2] = 0.003 - 0.0001 * step
                results.addAll(
                    filter.updateZeroPositionDisplacement(position, held, 0.02).toList()
                )
                results.addAll(filter.augmentedCorrections.toList())
            }
        }
        if (marks) {
            filter.getDisplacementCovariance(displacement)
            results.addAll(displacement.buffer.toList())
            results.add(filter.getAugmentedVariance())
        }
        return results.toDoubleArray()
    }

    /**
     * Checks that the heading element of every update of [runGoldenSequence] is exactly zero.
     */
    private fun assertHeadingNeverCorrected(results: DoubleArray) {
        for (update in 0 until GOLDEN_UPDATES) {
            assertEquals(
                0.0,
                results[update * GOLDEN_CHUNK + PoseErrorStateKalmanFilter.HEADING_INDEX],
                0.0
            )
        }
    }

    /**
     * Hash of the bits of every value: two arrays with the same hash are, for the purpose of
     * these tests, bit-identical.
     */
    private fun bitHash(values: DoubleArray): Long {
        var result = 17L
        for (value in values) {
            result = result * 31L + value.toRawBits()
        }
        return result
    }

    /**
     * Runs a fixed sequence of predictions (rotated attitude, varying specific force) and
     * position updates of 2 and 3 components, with and without the heading gain and with a
     * correlated noise covariance, and returns every correction produced. [beforeStep] is called
     * with the step before its prediction.
     */
    private fun runPositionSequence(
        filter: PoseErrorStateKalmanFilter,
        beforeStep: (Int) -> Unit = {}
    ): DoubleArray {
        val bodyToNav = rotationMatrix(doubleArrayOf(0.1, -0.2, 0.3))
        val noise = correlatedNoise()
        val results = ArrayList<Double>()
        for (step in 0 until 100) {
            beforeStep(step)
            val force = doubleArrayOf(2.0 * sin(step * 0.3), -1.5, -9.81 + 0.05 * cos(step * 0.1))
            filter.predict(0.01, bodyToNav, force)
            if (step % 4 == 0) {
                val innovation = doubleArrayOf(0.02 * sin(step * 0.7), -0.01, 0.005 * step % 0.03)
                results.addAll(
                    filter.updatePosition(innovation, 2 + step / 4 % 2, noise, step % 3 == 0)
                        .toList()
                )
            }
            if (step % 15 == 0) {
                results.addAll(
                    filter.updateZeroVelocity(doubleArrayOf(0.01, -0.02, 0.005), 0.05).toList()
                )
            }
        }
        return results.toDoubleArray()
    }

    /**
     * Filter propagated for 1 s under a horizontal specific force, which correlates the heading
     * error with the velocity and position errors.
     */
    private fun createCoupledFilter(): PoseErrorStateKalmanFilter {
        val filter = createFilter()
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(200) { filter.predict(0.005, attitude, force) }
        return filter
    }

    private fun isotropicNoise(standardDeviation: Double): Matrix {
        val result = Matrix(3, 3)
        for (i in 0 until 3) {
            result.setElementAt(i, i, standardDeviation * standardDeviation)
        }
        return result
    }

    /** Positive definite 3×3 noise covariance with correlated components, in m². */
    private fun correlatedNoise(): Matrix {
        val result = Matrix(3, 3)
        result.fromArray(
            doubleArrayOf(
                0.04, 0.012, -0.006,
                0.012, 0.09, 0.015,
                -0.006, 0.015, 0.0225
            )
        )
        return result
    }

    /**
     * Generic Kalman update written with matrix algebra: `H = −I` on the first [size] position
     * states, `S = H P Hᵀ + R`, `K = P Hᵀ S⁻¹` (heading row zeroed unless [applyHeadingGain]),
     * `x̂ = K δz` and the Joseph form `P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ`.
     */
    private fun referenceUpdate(
        covariance: DoubleArray,
        innovation: DoubleArray,
        size: Int,
        noise: Matrix,
        applyHeadingGain: Boolean
    ): ReferenceUpdate {
        val p = Matrix(15, 15)
        // symmetric: the order of the array does not matter
        p.fromArray(covariance)
        val h = Matrix(size, 15)
        val r = Matrix(size, size)
        val dz = Matrix(size, 1)
        for (i in 0 until size) {
            h.setElementAt(i, PoseErrorStateKalmanFilter.POSITION_INDEX + i, -1.0)
            dz.setElementAt(i, 0, innovation[i])
            for (j in 0 until size) {
                r.setElementAt(i, j, noise.getElementAt(i, j))
            }
        }
        val ht = h.transposeAndReturnNew()
        val s = h.multiplyAndReturnNew(p).multiplyAndReturnNew(ht).addAndReturnNew(r)
        val k = p.multiplyAndReturnNew(ht).multiplyAndReturnNew(Utils.inverse(s))
        if (!applyHeadingGain) {
            for (j in 0 until size) {
                k.setElementAt(PoseErrorStateKalmanFilter.HEADING_INDEX, j, 0.0)
            }
        }
        val corrections = k.multiplyAndReturnNew(dz)
        val a = Matrix.identity(15, 15).subtractAndReturnNew(k.multiplyAndReturnNew(h))
        val updated = a.multiplyAndReturnNew(p).multiplyAndReturnNew(a.transposeAndReturnNew())
            .addAndReturnNew(k.multiplyAndReturnNew(r).multiplyAndReturnNew(k.transposeAndReturnNew()))
        val result = DoubleArray(15 * 15)
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                result[i * 15 + j] = updated.getElementAt(i, j)
            }
        }
        return ReferenceUpdate(DoubleArray(15) { corrections.getElementAt(it, 0) }, result)
    }

    /**
     * Compares two arrays with a tolerance relative to the largest expected magnitude.
     */
    private fun assertClose(expected: DoubleArray, actual: DoubleArray) {
        val scale = expected.maxOf { abs(it) }
        assertArrayEquals(expected, actual, 1e-11 * maxOf(scale, 1e-6))
    }

    /**
     * Result of [referenceUpdate].
     *
     * @property corrections the 15 estimated errors `K δz`.
     * @property covariance updated covariance, 15×15 row-major.
     */
    private class ReferenceUpdate(val corrections: DoubleArray, val covariance: DoubleArray)

    /**
     * Integrates the same body-frame specific force for 4 s from rest at [pivot], once with the
     * true attitude `C` and once with `Ĉ = (I + [δψ∧]) C`, `δψ = (0, 0, epsilon)`: the error
     * convention of the filter for a heading-only error. The horizontal acceleration varies so
     * that the track bends and ends with a lever arm and a velocity on both horizontal axes.
     *
     * @param epsilon heading error about the down axis (estimate − truth), in rad.
     * @param pivot start position (north, east, down) of both tracks, in m.
     * @return the final velocity and position of both tracks.
     */
    private fun integrateWithHeadingError(epsilon: Double, pivot: DoubleArray): HeadingErrorTrack {
        val truthAttitude = rotationMatrix(doubleArrayOf(0.05, -0.03, 0.7))
        val error = doubleArrayOf(
            1.0, -epsilon, 0.0,
            epsilon, 1.0, 0.0,
            0.0, 0.0, 1.0
        )
        val estimatedAttitude = multiply(error, truthAttitude)
        val navToBody = DoubleArray(9) { truthAttitude[it % 3 * 3 + it / 3] }
        val truth = doubleArrayOf(0.0, 0.0, 0.0, pivot[0], pivot[1], pivot[2])
        val estimated = truth.copyOf()
        val dt = 0.005
        for (step in 0 until 800) {
            val t = step * dt
            // true acceleration in NED, and the specific force f_b = Cᵀ (a − g) that produces it
            val acceleration = doubleArrayOf(1.5 * cos(0.9 * t), 0.8 + sin(0.5 * t), 0.2 * sin(t))
            val force = rotate(
                navToBody,
                doubleArrayOf(acceleration[0], acceleration[1], acceleration[2] - G)
            )
            integrate(truth, rotate(truthAttitude, force), dt)
            integrate(estimated, rotate(estimatedAttitude, force), dt)
        }
        return HeadingErrorTrack(truth, estimated)
    }

    /**
     * One step of the mechanisation `v' = C f + g`, `p' = v` on a state `[v, p]`.
     *
     * @param state velocity (0..2) and position (3..5) in NED, updated in place.
     * @param forceNed specific force resolved in the navigation frame, in m/s².
     * @param dt interval in seconds.
     */
    private fun integrate(state: DoubleArray, forceNed: DoubleArray, dt: Double) {
        for (i in 0 until 3) {
            val acceleration = forceNed[i] + if (i == 2) G else 0.0
            state[3 + i] += state[i] * dt + 0.5 * acceleration * dt * dt
            state[i] += acceleration * dt
        }
    }

    /**
     * Result of [integrateWithHeadingError]: velocity (0..2) and position (3..5) in NED.
     *
     * @property truth state integrated with the true attitude.
     * @property estimated state integrated with the attitude that has the heading error.
     */
    private class HeadingErrorTrack(val truth: DoubleArray, val estimated: DoubleArray)

    /**
     * Minimal strapdown mechanisation with closed-loop feedback of the filter corrections, at
     * rest: a zero-velocity update follows every propagation.
     *
     * @property filter filter under test.
     * @param initialBodyToNav true body-to-navigation rotation at the first sample, 3×3
     * row-major, NED-style axes on both sides.
     */
    private class ClosedLoop(
        val filter: PoseErrorStateKalmanFilter,
        initialBodyToNav: DoubleArray
    ) {
        /** True attitude, constant because the device is at rest. */
        val truth = initialBodyToNav.copyOf()

        /** Estimated body-to-navigation rotation. */
        val c = initialBodyToNav.copyOf()

        /** Estimated velocity, NED, m/s. */
        val v = DoubleArray(3)

        /** Estimated position, NED, m. */
        val p = DoubleArray(3)

        /** Estimated accelerometer bias, body frame, m/s². */
        val accelerometerBias = DoubleArray(3)

        /** Estimated gyroscope bias, body frame, rad/s. */
        val gyroscopeBias = DoubleArray(3)

        /** Largest distance from the true position (the origin), in m. */
        var maxPositionError = 0.0
            private set

        fun step(dt: Double, accelerometer: DoubleArray, gyroscope: DoubleArray) {
            val f = DoubleArray(3) { accelerometer[it] - accelerometerBias[it] }
            val w = DoubleArray(3) { gyroscope[it] - gyroscopeBias[it] }

            // attitude: body increment on the right, C ← C exp([ω dt ∧])
            multiply(c, rotationMatrix(doubleArrayOf(w[0] * dt, w[1] * dt, w[2] * dt))).copyInto(c)
            // velocity and position: a = C f + g
            val a = rotate(c, f)
            a[2] += G
            for (i in 0 until 3) {
                v[i] += a[i] * dt
                p[i] += v[i] * dt
            }

            filter.predict(dt, c, f)
            val x = filter.updateZeroVelocity(v, ZVU_NOISE_SD)

            // feedback, error = estimate − truth: C ← (I − [δψ∧]) C, v ← v − δv, p ← p − δp,
            // b ← b + δb
            multiply(rotationMatrix(doubleArrayOf(-x[0], -x[1], -x[2])), c).copyInto(c)
            for (i in 0 until 3) {
                v[i] -= x[3 + i]
                p[i] -= x[6 + i]
                accelerometerBias[i] += x[9 + i]
                gyroscopeBias[i] += x[12 + i]
            }
            maxPositionError = maxOf(maxPositionError, norm(p))
        }

        fun rotateWithTruth(body: DoubleArray) = rotate(truth, body)
    }

    private companion object {
        const val G = SensorStreamSimulator.GRAVITY

        const val DT = 0.005

        const val S_RG = 4.0e-8
        const val S_RA = 9.0e-6
        const val S_BAD = 2.5e-7
        const val S_BGD = 1.6e-9
        const val SD_ATTITUDE = 0.02
        const val SD_VELOCITY = 0.05
        const val SD_POSITION = 0.1
        const val SD_ACCELEROMETER_BIAS = 0.2
        const val SD_GYROSCOPE_BIAS = 0.03

        const val ZVU_NOISE_SD = 0.01

        const val DURATION_SECONDS = 60.0

        const val ACCELEROMETER_NOISE_SD = 0.01
        const val GYROSCOPE_NOISE_SD = 0.001

        /** 10 % of the injected 0.05 m/s². */
        const val ACCELEROMETER_BIAS_TOLERANCE = 0.005

        /** About 6 % of the injected 0.5 °/s. */
        const val GYROSCOPE_BIAS_TOLERANCE = 5.0e-4

        /** Zero updates of the golden sequence: 12 of velocity and 7 of position. */
        const val GOLDEN_UPDATES = 19

        /** Values recorded per update: 15 corrections and 10 augmented corrections. */
        const val GOLDEN_CHUNK = 25

        /** Bit hash of the corrections of the golden sequence, before `updatePosition`. */
        const val GOLDEN_CORRECTIONS_HASH = -2364176142762296540L

        /** The same with every augmented column, marks and the final displacement covariance. */
        const val GOLDEN_AUGMENTED_CORRECTIONS_HASH = 637653097040086113L

        /** Bit hash of `P` after the golden sequence, with and without augmentation. */
        const val GOLDEN_COVARIANCE_HASH = -250437958618530971L

        /** Diagonal of `P` after the golden sequence. */
        val GOLDEN_VARIANCES = doubleArrayOf(
            4.251963659020294E-4, 4.1591408508422653E-4, 7.130405459862685E-4,
            9.083827446744456E-4, 9.121645039837707E-4, 7.539802845986543E-4,
            8.25649785956977E-5, 8.258055268779052E-5, 8.211211696257656E-5,
            0.022110113742431024, 0.02215271331555117, 0.004989494140096819,
            7.742522532676707E-4, 7.735190871222072E-4, 8.995986585009436E-4
        )

        val RATES = intArrayOf(50, 200, 500)

        val IDENTITY = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

        /** Specific force at rest and level in NED-style body axes: the reaction to gravity. */
        val LEVEL_SPECIFIC_FORCE = doubleArrayOf(0.0, 0.0, -G)

        /** Injected accelerometer bias in the Android device frame, m/s². */
        val ACCELEROMETER_BIAS_DEVICE = doubleArrayOf(0.05, -0.04, 0.05)

        /** Injected gyroscope bias in the Android device frame, rad/s (0.5, −0.4 and 0.5 °/s). */
        val GYROSCOPE_BIAS_DEVICE = doubleArrayOf(
            Math.toRadians(0.5), Math.toRadians(-0.4), Math.toRadians(0.5)
        )

        val TRUE_ACCELEROMETER_BIAS_NED = toNed(ACCELEROMETER_BIAS_DEVICE)

        val TRUE_GYROSCOPE_BIAS_NED = toNed(GYROSCOPE_BIAS_DEVICE)

        /** Android device or ENU axes to NED-style axes: swap x and y, negate z. */
        fun toNed(v: DoubleArray) = doubleArrayOf(v[1], v[0], -v[2])

        /**
         * Converts a device-to-ENU attitude into the body-to-navigation rotation matrix with
         * NED-style axes on both sides: `C = T R T`, with `T` the axis permutation of [toNed].
         */
        fun bodyToNed(attitude: Quaternion): DoubleArray {
            val a = attitude.a
            val b = attitude.b
            val c = attitude.c
            val d = attitude.d
            val r = doubleArrayOf(
                1.0 - 2.0 * (c * c + d * d), 2.0 * (b * c - a * d), 2.0 * (b * d + a * c),
                2.0 * (b * c + a * d), 1.0 - 2.0 * (b * b + d * d), 2.0 * (c * d - a * b),
                2.0 * (b * d - a * c), 2.0 * (c * d + a * b), 1.0 - 2.0 * (b * b + c * c)
            )
            val permutation = intArrayOf(1, 0, 2)
            val sign = doubleArrayOf(1.0, 1.0, -1.0)
            return DoubleArray(9) {
                val i = it / 3
                val j = it % 3
                sign[i] * sign[j] * r[permutation[i] * 3 + permutation[j]]
            }
        }

        /** Rotation matrix `exp([v∧])` of a rotation vector (Rodrigues). */
        fun rotationMatrix(v: DoubleArray): DoubleArray {
            val angle = norm(v)
            val k1 = if (angle < 1e-8) 1.0 - angle * angle / 6.0 else sin(angle) / angle
            val k2 = if (angle < 1e-8) 0.5 else (1.0 - cos(angle)) / (angle * angle)
            val skew = doubleArrayOf(
                0.0, -v[2], v[1],
                v[2], 0.0, -v[0],
                -v[1], v[0], 0.0
            )
            val squared = multiply(skew, skew)
            return DoubleArray(9) {
                (if (it % 4 == 0) 1.0 else 0.0) + k1 * skew[it] + k2 * squared[it]
            }
        }

        fun multiply(a: DoubleArray, b: DoubleArray) = DoubleArray(9) {
            val i = it / 3
            val j = it % 3
            a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j]
        }

        fun rotate(m: DoubleArray, v: DoubleArray) = DoubleArray(3) {
            m[it * 3] * v[0] + m[it * 3 + 1] * v[1] + m[it * 3 + 2] * v[2]
        }

        fun norm(v: DoubleArray) = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    }
}
