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

/**
 * Rotates in place the three elements of [values] at `first`, `first + step` and `first + 2 step`:
 * `v ← C v`. With a row-major matrix of width `w`, `step = w` rotates a column of three rows (a
 * product `C M`) and `step = 1` three elements of a row (a product `M Cᵀ`). Nothing is allocated.
 *
 * @param values array that holds the three components of the vector.
 * @param first index of the first component.
 * @param step distance between components.
 * @param rotation rotation matrix `C`, 9 elements row-major, `C[row, column]` at
 * `3 row + column`. Not modified.
 */
internal fun rotateTriple(values: DoubleArray, first: Int, step: Int, rotation: DoubleArray) {
    val second = first + step
    val third = second + step
    val x = values[first]
    val y = values[second]
    val z = values[third]
    values[first] = rotation[0] * x + rotation[1] * y + rotation[2] * z
    values[second] = rotation[3] * x + rotation[4] * y + rotation[5] * z
    values[third] = rotation[6] * x + rotation[7] * y + rotation[8] * z
}
