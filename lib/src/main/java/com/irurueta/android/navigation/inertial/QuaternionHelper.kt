/*
 * Copyright (C) 2022 Alberto Irurueta Carro (alberto@irurueta.com)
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
import kotlin.math.sqrt

/**
 * Helper functions for quaternion operations used by the attitude processors: normalized dot
 * product between attitudes, and squared norm and norm of quaternions.
 *
 * Quaternions are treated as plain 4-vectors `(a, b, c, d)` with the real part first (Hamilton
 * convention of irurueta-geometry `Quaternion`). None of the functions allocates or modifies its
 * arguments, so they are safe on per-sample paths.
 *
 * @see "Conventions" page (conventions.adoc, section "Attitude") of the documentation site.
 */
object QuaternionHelper {

    /**
     * Computes dot product of two quaternions after normalizing them.
     * Provided quaternions are not modified: normalization is applied implicitly by dividing
     * by their norms.
     *
     * @param q1 1st quaternion.
     * @param q2 2nd quaternion.
     * @return dot product of normalized quaternions (cosine of half the rotation angle between
     * them), or 0.0 if any of the quaternions has zero norm.
     */
    fun dotProduct(q1: Quaternion, q2: Quaternion): Double {
        val norm1 = norm(q1)
        val norm2 = norm(q2)
        val denominator = norm1 * norm2
        if (denominator == 0.0) {
            return 0.0
        }
        val dot = q1.a * q2.a +
                q1.b * q2.b +
                q1.c * q2.c +
                q1.d * q2.d
        return dot / denominator
    }

    /**
     * Computes squared norm of quaternion, `a² + b² + c² + d²`.
     * It is 1.0 for a quaternion that represents a rotation; a different value tells how far a
     * quaternion has drifted from unit norm without the cost of a square root.
     *
     * @param q quaternion. It is not modified.
     * @return squared norm.
     */
    fun sqrNorm(q: Quaternion): Double {
        val a2 = q.a * q.a
        val b2 = q.b * q.b
        val c2 = q.c * q.c
        val d2 = q.d * q.d
        return a2 + b2 + c2 + d2
    }

    /**
     * Computes norm of quaternion, `sqrt(a² + b² + c² + d²)`.
     *
     * @param q quaternion. It is not modified.
     * @return norm, which is 1.0 for a quaternion that represents a rotation.
     */
    fun norm(q: Quaternion): Double {
        return sqrt(sqrNorm(q))
    }
}