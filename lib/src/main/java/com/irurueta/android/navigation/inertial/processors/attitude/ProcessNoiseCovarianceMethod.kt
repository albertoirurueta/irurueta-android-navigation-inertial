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
 * Supported methods to discretise the process noise of the Kalman attitude filter, that is, to
 * compute the covariance `Qd = ∫₀^Δt exp(A·t)·Qc·exp(Aᵀ·t) dt` added to the error covariance on
 * every prediction, where `Qc` is the continuous-time noise (a power spectral density), `A` the
 * system matrix and `Δt` the interval between samples in seconds. Both methods integrate `Qc`
 * over `Δt`, so the prediction behaves the same at any sample rate.
 *
 * @see KalmanAbsoluteAttitudeProcessor
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "Process noise discretisation")
 * of the documentation site.
 */
enum class ProcessNoiseCovarianceMethod {
    /**
     * Computes the integral exactly with Van Loan's method, which needs one matrix exponential
     * per sample (`PreciseProcessNoiseCovarianceIntegrator`). It is the default.
     */
    PRECISE,

    /**
     * Second order approximation, `Qd ≈ Qc·Δt + ½·(A·Qc + Qc·Aᵀ)·Δt²`
     * (`BetterProcessNoiseCovarianceIntegrator`). Cheaper than [PRECISE], and its error grows
     * with the sample interval and the angular rate.
     */
    BETTER
}