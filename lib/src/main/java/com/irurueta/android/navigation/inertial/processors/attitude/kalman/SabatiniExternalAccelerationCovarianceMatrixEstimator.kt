/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.processors.attitude.kalman

import android.hardware.SensorManager
import com.irurueta.algebra.AlgebraException
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import kotlin.math.abs

/**
 * Estimates external acceleration covariance matrix using Sabatini's method.
 *
 * External acceleration is detected by comparing the norm of the body accelerometer measurement
 * ([bodyAccelerationMatrix]) with the expected gravity norm ([gravity]). When the difference is
 * below [epsilon], no external acceleration is assumed and the external acceleration covariance
 * matrix [qab] is zero. Otherwise [qab] is the identity scaled by [s].
 *
 * The test only sees accelerations that change the norm of the specific force: an acceleration
 * perpendicular to gravity changes the norm only to second order (0.25 m/s^2 corresponds to
 * about 2.2 m/s^2 of horizontal acceleration), and a constant [s] does not depend on how large
 * the acceleration is. Unlike Suh's method it keeps no history, so it reacts on the same sample.
 *
 * Suh (2010) eq. 37 states this method as the alternative to Suh's own, with `s = 10` and
 * `ε = 0.25 m/s^2` (the defaults [DEFAULT_S] and [DEFAULT_EPSILON]).
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * Reference: A. M. Sabatini, "Quaternion-based extended Kalman filter for determining orientation
 * by inertial and magnetic sensing", IEEE Trans. Biomed. Eng., 2006.
 *
 * @param accelerometerNoiseStandardDeviation standard deviation of the accelerometer noise of
 * one sample, in m/s^2. Defaults to 0.015 m/s^2.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "2. Accelerometer correction")
 * of the documentation site.
 */
class SabatiniExternalAccelerationCovarianceMatrixEstimator(
    accelerometerNoiseStandardDeviation: Double = DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION
) : ExternalAccelerationCovarianceMatrixEstimator(accelerometerNoiseStandardDeviation) {
    // za
    /**
     * Measured specific force (3x1, input): body frame with NED axes, m/s^2. Only its norm is
     * used. Setting it copies the values of the provided matrix into the internal one.
     *
     * @throws IllegalArgumentException if provided matrix is not 3x1.
     */
    var bodyAccelerationMatrix = Matrix(AccelerationTriad.COMPONENTS, 1)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == AccelerationTriad.COMPONENTS)
            require(value.columns == 1)
            field.copyFrom(value)
        }

    /**
     * Expected norm of gravity, in m/s^2, that the norm of the specific force is compared with.
     * Defaults to standard gravity ([EARTH_GRAVITY]); the owner sets the gravity norm at the
     * device location when it is known.
     *
     * @throws IllegalArgumentException if provided value is negative.
     */
    var gravity: Double = EARTH_GRAVITY
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0)
            field = value
        }

    /**
     * Threshold, in m/s^2, on the difference between the norm of the specific force and
     * [gravity]: external acceleration is detected when the difference is equal or larger. A
     * smaller value detects weaker accelerations but also triggers on noise and on an
     * accelerometer scale error. Defaults to [DEFAULT_EPSILON] (0.25 m/s^2).
     *
     * @throws IllegalArgumentException if provided value is negative.
     */
    var epsilon: Double = DEFAULT_EPSILON
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0)
            field = value
        }

    /**
     * Variance, in (m/s^2)^2, assigned to each axis of the external acceleration while it is
     * detected: [qab] is then `s·I`. A larger value makes the filter ignore the accelerometer
     * more completely during the acceleration. Defaults to [DEFAULT_S] (10, a standard deviation
     * of about 3.2 m/s^2). The value is not validated.
     */
    var s: Double = DEFAULT_S

    /**
     * Sets [qab] to zero when `| |f| - gravity | < epsilon` and to `s·I` otherwise, where `f` is
     * [bodyAccelerationMatrix]. Also updates the predicted residual covariance of the base class.
     * Suh (2010) eq. 37 (as cited by Bisogni's implementation).
     *
     * @throws com.irurueta.algebra.AlgebraException if there are numerical errors or instabilities.
     */
    @Throws(AlgebraException::class)
    override fun estimate() {
        computePartialAccelerometerResidualCovarianceMatrix()

        if (abs(Utils.normF(bodyAccelerationMatrix) - gravity) < epsilon) {
            qab.initialize(0.0)
        } else {
            Matrix.identity(qab)
            qab.multiplyByScalar(s)
        }
    }

    /**
     * Constants of the Sabatini external acceleration covariance estimator: Earth gravity and the
     * default epsilon and scale parameters of the method.
     */
    companion object {
        /**
         * Average gravity at Earth's sea level expressed in m/s^2.
         */
        const val EARTH_GRAVITY = SensorManager.GRAVITY_EARTH.toDouble()

        /**
         * Default error respect to gravity to consider that external acceleration exists expressed
         * in m/s^2.
         */
        const val DEFAULT_EPSILON: Double = 0.25

        /**
         * Default variance per axis, in (m/s^2)^2, of the external acceleration covariance matrix
         * when external acceleration is detected.
         */
        const val DEFAULT_S: Double = 10.0
    }
}