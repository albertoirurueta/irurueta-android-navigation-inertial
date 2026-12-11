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

import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance

/**
 * Small helpers of the sample screens that turn the uncertainty reported by the library into the
 * numbers they show. They hold no Android classes, so they are unit-tested with synthetic
 * covariances.
 */
internal object UncertaintyReadout {

    /**
     * Converts the heading accuracy reported by Android (`values[4]` of the rotation vector, in
     * radians) into degrees for display. Android reports `-1` when it cannot estimate it, so any
     * negative or non-finite value is treated as missing.
     *
     * @param headingAccuracy heading accuracy in radians as reported by Android, or `null`.
     * @return heading accuracy in degrees, or `null` when there is none or it is unavailable.
     */
    fun headingAccuracyDegrees(headingAccuracy: Float?): Double? =
        headingAccuracy?.takeIf { it.isFinite() && it >= 0.0f }?.let { Math.toDegrees(it.toDouble()) }

    /**
     * Gets the semi-axes of the horizontal error ellipse of a position covariance.
     *
     * The 2x2 block of the first two axes (north and east for the local NED frame) is converted
     * with [PositionCovariance.toHorizontalAccuracy2D] using the joint factor of 2 degrees of
     * freedom (`sqrt(χ²₂⁻¹(c))`, about 2.448 for 95%), so the ellipse
     * `{e : eᵀ Σ⁻¹ e ≤ k²}` contains the true horizontal error with probability `c`. The
     * semi-axes are `k·sqrt(λ)` for the eigenvalues `λ` of the block. This allocates (the
     * upstream accuracy classes do), so call it at the refresh rate of the text, not per sample.
     *
     * @param covariance position covariance in a frame whose first two axes are horizontal.
     * @param jointFactor2d factor of the ellipse, `LocalPoseEstimator.errorMarginFactor2d`.
     * @return array with the semi-major and the semi-minor axis, in meters, or `null` when the
     * block is degenerate (for example a position known exactly) or the frame has no horizontal
     * axes.
     */
    fun horizontalSemiAxes(covariance: PositionCovariance, jointFactor2d: Double): DoubleArray? =
        try {
            val ellipse = covariance.toHorizontalAccuracy2D(jointFactor2d).toEllipse()
            val major = ellipse.semiMajorAxis
            val minor = ellipse.semiMinorAxis
            if (major.isFinite() && minor.isFinite() && major > 0.0 && minor > 0.0) {
                doubleArrayOf(major, minor)
            } else {
                null
            }
        } catch (_: Exception) {
            null
        }
}
