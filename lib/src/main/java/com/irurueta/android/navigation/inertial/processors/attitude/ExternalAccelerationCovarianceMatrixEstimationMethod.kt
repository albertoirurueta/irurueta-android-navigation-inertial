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
package com.irurueta.android.navigation.inertial.processors.attitude

/**
 * Supported methods to estimate the covariance `Qab` of the external (non gravitational)
 * acceleration in the Kalman attitude filter.
 *
 * `Qab` is added to the accelerometer measurement noise `Ra` in the accelerometer correction, so
 * the larger it is the less the accelerometer corrects the attitude. Estimating it lets the filter
 * rely on the gyroscope while the device accelerates and on gravity while it does not.
 *
 * The methods are those of Suh (2010) eqs. 30–36 ([SUH]) and eq. 37 ([SABATINI]).
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * @see KalmanAbsoluteAttitudeProcessor
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "2. Accelerometer correction")
 * of the documentation site.
 */
enum class ExternalAccelerationCovarianceMatrixEstimationMethod {
    /**
     * Suh's adaptive method (`SuhExternalAccelerationCovarianceMatrixEstimator`): `Qab` is
     * estimated from the covariance of the last accelerometer residuals when it exceeds what the
     * filter predicts, and it is zero otherwise. It is the default.
     */
    SUH,

    /**
     * Sabatini's method (`SabatiniExternalAccelerationCovarianceMatrixEstimator`): `Qab` is a
     * fixed multiple of the identity while the norm of the specific force differs from gravity
     * by more than a threshold, and zero otherwise.
     */
    SABATINI,

    /**
     * No estimation: `Qab` is always zero, so the accelerometer is always trusted with its
     * measurement noise only and external accelerations are only handled by the gates of the
     * filter.
     */
    ZEROES
}