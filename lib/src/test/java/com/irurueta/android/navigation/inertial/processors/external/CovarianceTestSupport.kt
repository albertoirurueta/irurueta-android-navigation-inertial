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

package com.irurueta.android.navigation.inertial.processors.external

import com.irurueta.algebra.Matrix

/**
 * Builds the 3x3 covariance matrix of a test from its 9 values written row by row.
 *
 * @param values row-major values of the matrix.
 * @return a new matrix.
 */
fun covarianceMatrix(vararg values: Double): Matrix {
    require(values.size == 9) { "9 values are required" }
    val matrix = Matrix(3, 3)
    matrix.fromArray(values, false)
    return matrix
}

/**
 * Gives the values of a matrix row by row, to compare it with an expected array.
 *
 * @param matrix matrix to read.
 * @return a new row-major array.
 */
fun rowMajor(matrix: Matrix): DoubleArray = matrix.toArray(false)
