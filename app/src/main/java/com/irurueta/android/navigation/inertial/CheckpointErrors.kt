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

import kotlin.math.floor
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Horizontal position errors at surveyed checkpoints, kept per source.
 *
 * Each time the user taps at a checkpoint, the estimate of every source is compared with the
 * surveyed position and the horizontal error `sqrt(Δx² + Δy²)` is stored. The statistics use the
 * same definitions as the `Metrics` object of the simulation fixture (which the app cannot see):
 * - RMS `sqrt(Σ eᵢ² / n)`;
 * - maximum;
 * - percentile with fractional rank `h = f (n - 1)` and linear interpolation between the two
 * neighbouring order statistics.
 *
 * Statistics of an empty source are 0. The class is not thread safe.
 */
class CheckpointErrors {

    /** Sources whose estimates are scored. */
    enum class Source {
        /** Position computed from the Wi-Fi ranges alone. */
        WIFI,

        /** Position of the fused (inertial and Wi-Fi) estimator. */
        FUSED
    }

    /** Horizontal errors per source in meters, indexed by [Source.ordinal]; grown when full. */
    private val errors = Array(Source.values().size) { DoubleArray(INITIAL_CAPACITY) }
    /** Number of valid elements of each array of [errors]. */
    private val counts = IntArray(Source.values().size)

    /**
     * Adds the error of an estimate at a checkpoint.
     *
     * @param source source of the estimate.
     * @param estimate estimated position; only the first two components (x, y) are used.
     * @param truth surveyed position, same frame; only the first two components are used.
     * @throws IllegalArgumentException if an array has fewer than 2 components.
     */
    fun add(source: Source, estimate: DoubleArray, truth: DoubleArray) {
        require(estimate.size >= 2 && truth.size >= 2) { "positions need at least 2 components" }
        add(source, estimate[0], estimate[1], truth[0], truth[1])
    }

    /**
     * Adds the error of an estimate at a checkpoint, without allocation.
     *
     * @param source source of the estimate.
     * @param estimateX estimated x, in meters.
     * @param estimateY estimated y, in meters.
     * @param truthX surveyed x, in meters.
     * @param truthY surveyed y, in meters.
     */
    fun add(source: Source, estimateX: Double, estimateY: Double, truthX: Double, truthY: Double) {
        val i = source.ordinal
        if (counts[i] == errors[i].size) {
            errors[i] = errors[i].copyOf(errors[i].size * 2)
        }
        val dx = estimateX - truthX
        val dy = estimateY - truthY
        errors[i][counts[i]++] = sqrt(dx * dx + dy * dy)
    }

    /**
     * Number of errors stored for a source.
     *
     * @param source source to query.
     * @return number of checkpoints scored.
     */
    fun count(source: Source): Int = counts[source.ordinal]

    /**
     * Copy of the horizontal errors of a source, in the order they were added.
     *
     * @param source source to query.
     * @return errors in meters.
     */
    fun errors(source: Source): DoubleArray = errors[source.ordinal].copyOf(counts[source.ordinal])

    /**
     * Root mean square of the horizontal errors of a source.
     *
     * @param source source to query.
     * @return RMS in meters, or 0 if there are no errors.
     */
    fun rms(source: Source): Double {
        val n = counts[source.ordinal]
        if (n == 0) {
            return 0.0
        }
        var sum = 0.0
        for (k in 0 until n) {
            val e = errors[source.ordinal][k]
            sum += e * e
        }
        return sqrt(sum / n)
    }

    /**
     * Maximum horizontal error of a source.
     *
     * @param source source to query.
     * @return maximum in meters, or 0 if there are no errors.
     */
    fun maximum(source: Source): Double {
        var max = 0.0
        for (k in 0 until counts[source.ordinal]) {
            max = kotlin.math.max(max, errors[source.ordinal][k])
        }
        return max
    }

    /**
     * Percentile of the horizontal errors of a source, by linear interpolation.
     *
     * @param source source to query.
     * @param fraction fraction in range [0, 1] (0.95 for the 95th percentile).
     * @return percentile in meters, or 0 if there are no errors.
     * @throws IllegalArgumentException if [fraction] is not in range [0, 1].
     */
    fun percentile(source: Source, fraction: Double): Double {
        require(fraction in 0.0..1.0) { "fraction must be in [0, 1]" }
        val n = counts[source.ordinal]
        if (n == 0) {
            return 0.0
        }
        val sorted = errors[source.ordinal].copyOf(n)
        sorted.sort()
        val rank = fraction * (n - 1)
        val lower = floor(rank).toInt()
        val upper = min(lower + 1, n - 1)
        return sorted[lower] + (rank - lower) * (sorted[upper] - sorted[lower])
    }

    /**
     * 95th percentile of the horizontal errors of a source.
     *
     * @param source source to query.
     * @return 95th percentile in meters, or 0 if there are no errors.
     */
    fun percentile95(source: Source): Double = percentile(source, PERCENTILE_95)

    /** Removes every stored error. */
    fun clear() {
        counts.fill(0)
    }

    private companion object {
        /** Checkpoints per source that fit before the arrays grow. */
        const val INITIAL_CAPACITY = 16
        /** Fraction of the 95th percentile. */
        const val PERCENTILE_95 = 0.95
    }
}
