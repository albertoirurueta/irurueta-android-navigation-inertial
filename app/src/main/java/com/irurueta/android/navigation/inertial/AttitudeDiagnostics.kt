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

import com.irurueta.geometry.Quaternion
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Comparison of two attitudes, used by the sample screens to show how far a fused attitude is
 * from a reference one (for example the Android rotation vector).
 *
 * It is a stateless helper with no Android classes, so it is unit-tested with synthetic
 * quaternions. It allocates nothing, so it can be called once per sensor sample.
 */
internal object AttitudeDiagnostics {

    /**
     * Angle of the rotation that takes attitude [a] to attitude [b], in radians.
     *
     * With unit quaternions `â = a / ||a||` and `b̂ = b / ||b||` expressed in the same frames (for
     * example both body-to-navigation), the relative rotation is `r = â⁻¹ ⊗ b̂`. Its scalar part
     * is the four-dimensional dot product of both quaternions,
     *
     * ```
     * r_w = â · b̂ = (a_a·b_a + a_b·b_b + a_c·b_c + a_d·b_d) / (||a||·||b||)
     * ```
     *
     * and, since a unit quaternion is `(cos(θ/2), sin(θ/2)·axis)`, the rotation angle is
     *
     * ```
     * θ = 2·acos(min(1, |â · b̂|))
     * ```
     *
     * The absolute value makes the result insensitive to the sign of either quaternion (`q` and
     * `-q` are the same attitude), so the angle is the shortest one, in `[0, π]`. The `min` clamps
     * a dot product that rounding pushed above one, where `acos` would return `NaN`.
     *
     * The result is symmetric (`angle(a, b) == angle(b, a)`) and does not depend on the frame
     * convention as long as both quaternions share it. Neither input is modified or needs to be
     * normalised: the norms are divided out of the dot product.
     *
     * Limits: `acos` is ill-conditioned near one, so angles below about `1e-7` radians are not
     * resolved (equal attitudes may give up to about `3e-8` radians instead of exactly zero).
     * That is far below sensor noise and enough for a diagnostic read-out.
     *
     * @param a first attitude, of any non-zero norm.
     * @param b second attitude, of any non-zero norm, in the same frame convention as [a].
     * @return angle between both attitudes in radians, in `[0, π]`; `NaN` when either quaternion
     * has zero norm or a non-finite component, since it is then not an attitude.
     */
    fun angleBetweenRadians(a: Quaternion, b: Quaternion): Double {
        val aa = a.a
        val ab = a.b
        val ac = a.c
        val ad = a.d
        val ba = b.a
        val bb = b.b
        val bc = b.c
        val bd = b.d

        val normProduct = sqrt(
            (aa * aa + ab * ab + ac * ac + ad * ad) * (ba * ba + bb * bb + bc * bc + bd * bd)
        )
        val dot = (aa * ba + ab * bb + ac * bc + ad * bd) / normProduct
        return 2.0 * acos(min(1.0, abs(dot)))
    }
}
