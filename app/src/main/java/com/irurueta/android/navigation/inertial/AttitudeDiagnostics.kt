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
import kotlin.math.max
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

    /**
     * Angle between the gravity directions of attitudes [a] and [b], in radians: how much their
     * tilt (roll and pitch) differs, ignoring their heading.
     *
     * Use it to compare attitudes whose headings have unrelated arbitrary origins (for example a
     * filter without magnetometer and the Android game rotation vector), where
     * [angleBetweenRadians] would be dominated by a constant heading offset.
     *
     * For a unit body-to-navigation quaternion `q = (w, x, y, z)` whose navigation frame has its
     * vertical axis on z (NED or ENU), the vertical axis expressed in the body frame is the third
     * row of the rotation matrix,
     *
     * ```
     * v = (2·(x·z − w·y), 2·(y·z + w·x), 1 − 2·(x² + y²))
     * ```
     *
     * and the tilt difference is `acos(v_a · v_b)`, clamped to `[−1, 1]`. A rotation of either
     * attitude about the vertical axis does not change `v`, so the result does not depend on the
     * headings.
     *
     * Limits: as with [angleBetweenRadians], `acos` does not resolve angles below about `1e-7`
     * radians.
     *
     * @param a first attitude, body to navigation, of any non-zero norm.
     * @param b second attitude, body to navigation, of any non-zero norm, with the same vertical
     * axis as [a].
     * @return tilt difference in radians, in `[0, π]`; `NaN` when either quaternion has zero norm
     * or a non-finite component.
     */
    fun tiltAngleBetweenRadians(a: Quaternion, b: Quaternion): Double {
        val na = sqrt(a.a * a.a + a.b * a.b + a.c * a.c + a.d * a.d)
        val nb = sqrt(b.a * b.a + b.b * b.b + b.c * b.c + b.d * b.d)
        if (na == 0.0 || nb == 0.0 || !na.isFinite() || !nb.isFinite()) {
            return Double.NaN
        }
        val aw = a.a / na
        val ax = a.b / na
        val ay = a.c / na
        val az = a.d / na
        val bw = b.a / nb
        val bx = b.b / nb
        val by = b.c / nb
        val bz = b.d / nb

        val va0 = 2.0 * (ax * az - aw * ay)
        val va1 = 2.0 * (ay * az + aw * ax)
        val va2 = 1.0 - 2.0 * (ax * ax + ay * ay)
        val vb0 = 2.0 * (bx * bz - bw * by)
        val vb1 = 2.0 * (by * bz + bw * bx)
        val vb2 = 1.0 - 2.0 * (bx * bx + by * by)

        val dot = va0 * vb0 + va1 * vb1 + va2 * vb2
        return acos(max(-1.0, min(1.0, dot)))
    }
}
