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
 * Supported methods to compute the state transition matrix `Φ = exp(A·Δt)` that propagates the
 * error state and its covariance of the Kalman attitude filter from one sample to the next
 * (`x⁻ = Φ·x`, `P⁻ = Φ·P·Φᵀ + Qd`), where `A` is the continuous-time system matrix and `Δt` the
 * interval between samples in seconds.
 *
 * @see KalmanAbsoluteAttitudeProcessor
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "1. Prediction") of the
 * documentation site.
 */
enum class PhiMatrixMethod {
    /**
     * Computes `Φ` with the matrix exponential of `A·Δt` (`PrecisePhiMatrixEstimator`). It is
     * exact for an angular rate that is constant over the interval, at the cost of one matrix
     * exponential per sample. It is the only method available.
     */
    PRECISE
}