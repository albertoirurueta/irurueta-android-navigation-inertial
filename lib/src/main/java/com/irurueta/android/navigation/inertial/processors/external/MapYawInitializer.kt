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

import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Coarse estimator of the [MapAlignment] (translation and yaw) of the start frame of the filter
 * from a few position fixes given in the map: a closed-form weighted rigid fit in the horizontal
 * plane between the inertial positions at the times of the fixes and the fixes.
 *
 * **Data.** A preallocated ring buffer of [capacity] points. A point is the time of a fix, its map
 * coordinates `(x, y)`, its weight `w = 1/σ²` (`σ` the standard deviation of the fix per horizontal
 * axis) and the horizontal position `(n, e)` that the filter had at that time in its local NED
 * frame. [add] overwrites the oldest point once the buffer is full, so the fit is over a sliding
 * window of the last [capacity] fixes.
 *
 * **Model.** With `s = +1` (`s = -1` when [MapFrame.yDown]), `y' = s y` and the alignment
 * `(a_x, a_y, α)` of [MapFrame]:
 * ```
 * x  = a_x   + n cos α + e sin α
 * y' = s a_y + n sin α - e cos α
 * ```
 * so that, seen in `(x, y')`, the map is a rotation and a translation of the inertial track. This
 * is the weighted orthogonal Procrustes problem in two dimensions (Kabsch, Umeyama), whose
 * solution is closed-form.
 *
 * **Fit.** With the weighted centroids `n̄, ē, x̄, ȳ'` and the centred values `ñ = n - n̄`, ...:
 * ```
 * C = Σ w (ñ x̃ - ẽ ỹ')        S = Σ w (ẽ x̃ + ñ ỹ')        α = atan2(S, C)
 * a_x = x̄ - (n̄ cos α + ē sin α)
 * a_y = ȳ - s (n̄ sin α - ē cos α)
 * ```
 * Without noise `C = cos α · D` and `S = sin α · D` with `D = Σ w (ñ² + ẽ²)`, so any yaw in
 * (-180°, 180°] is recovered exactly; there is no small-angle assumption.
 *
 * **Uncertainty.** For independent fix errors of variance `1/w` per axis and an error-free
 * inertial track, to first order:
 * ```
 * σ_yaw² = 1 / Σ w (ñ² + ẽ²)        σ_t² = 1 / Σ w
 * ```
 * `σ_t` is the standard deviation, per horizontal axis, of the fitted map position **of the
 * centroid** `(n̄, ē)` of the track, where the errors of the translation and of the yaw are
 * uncorrelated. Away from the centroid a yaw error moves a point by its lever arm to the
 * centroid, which is why the centroid is part of the result ([MapYawFit.centroidNorth],
 * [MapYawFit.centroidEast]).
 *
 * **Walked distance.** [MapYawFit.distanceMeters] is the sum of the inertial chords between
 * consecutive buffered points. It is at most the length of the path, and it only covers the
 * points that are still in the buffer.
 *
 * **Assumptions and limits.**
 * - The inertial track is taken as exact: its drift over the window is neither estimated nor part
 *   of the reported standard deviations. The window must be short enough for that.
 * - The fit does not estimate a scale or the height.
 * - Fix errors are taken as independent and isotropic in the horizontal plane; correlated or
 *   biased fixes (multipath) make the reported standard deviations optimistic.
 * - `σ_yaw` is a first-order value: it is only meaningful while it is small against 1 rad.
 * - Points must be added in time order.
 *
 * Neither [add] nor [fit] allocates. Instances are not thread-safe.
 *
 * @property capacity number of points of the ring buffer.
 * @throws IllegalArgumentException if [capacity] is smaller than [MIN_POINTS].
 */
internal class MapYawInitializer(val capacity: Int) {

    /**
     * Number of buffered points, between 0 and [capacity].
     */
    var size: Int = 0
        private set

    /**
     * Timestamp of the oldest buffered point, in nanoseconds.
     *
     * @throws IllegalStateException if the buffer is empty.
     */
    val oldestTimestampNs: Long
        get() {
            check(size > 0) { "the buffer is empty" }
            return timestamps[start]
        }

    /**
     * Timestamp of the newest buffered point, in nanoseconds.
     *
     * @throws IllegalStateException if the buffer is empty.
     */
    val newestTimestampNs: Long
        get() {
            check(size > 0) { "the buffer is empty" }
            return timestamps[physicalIndex(size - 1)]
        }

    init {
        require(capacity >= MIN_POINTS) { "capacity must be at least $MIN_POINTS" }
    }

    /**
     * Timestamps of the fixes, in nanoseconds.
     */
    private val timestamps = LongArray(capacity)

    /**
     * Map x coordinates of the fixes, in meters.
     */
    private val mapX = DoubleArray(capacity)

    /**
     * Map y coordinates of the fixes, in meters.
     */
    private val mapY = DoubleArray(capacity)

    /**
     * Weights of the fixes, in 1/m².
     */
    private val weights = DoubleArray(capacity)

    /**
     * North positions of the filter at the times of the fixes, in meters.
     */
    private val north = DoubleArray(capacity)

    /**
     * East positions of the filter at the times of the fixes, in meters.
     */
    private val east = DoubleArray(capacity)

    /**
     * Index in the arrays of the oldest buffered point.
     */
    private var start = 0

    /**
     * Adds a point, overwriting the oldest one when the buffer is full. Does not allocate.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param mapX map x coordinate of the fix, in meters.
     * @param mapY map y coordinate of the fix, in meters.
     * @param weight weight of the fix, `1/σ²` with `σ` its standard deviation per horizontal axis
     * in meters.
     * @param north north position of the filter at the time of the fix, in its local NED frame,
     * in meters.
     * @param east east position of the filter at the time of the fix, in its local NED frame, in
     * meters.
     * @throws IllegalArgumentException if a coordinate is not finite or [weight] is not finite and
     * positive.
     */
    fun add(
        timestampNs: Long,
        mapX: Double,
        mapY: Double,
        weight: Double,
        north: Double,
        east: Double
    ) {
        require(mapX.isFinite() && mapY.isFinite() && north.isFinite() && east.isFinite()) {
            "coordinates must be finite"
        }
        require(weight.isFinite() && weight > 0.0) { "weight must be finite and positive" }

        val index: Int
        if (size < capacity) {
            index = physicalIndex(size)
            size++
        } else {
            index = start
            start = (start + 1) % capacity
        }
        timestamps[index] = timestampNs
        this.mapX[index] = mapX
        this.mapY[index] = mapY
        weights[index] = weight
        this.north[index] = north
        this.east[index] = east
    }

    /**
     * Removes all the buffered points. Does not allocate.
     */
    fun clear() {
        size = 0
        start = 0
    }

    /**
     * Computes the weighted rigid fit over the buffered points. Does not allocate.
     *
     * @param mapFrame frame of the map; only its [MapFrame.yDown] is used.
     * @param result instance that receives the fit. It is left unchanged when this method
     * returns `false`.
     * @return `true` if the fit was computed; `false` with fewer than [MIN_POINTS] points or when
     * the inertial positions or the fixes have no spread (the yaw is then undetermined).
     */
    fun fit(mapFrame: MapFrame, result: MapYawFit): Boolean {
        if (size < MIN_POINTS) {
            return false
        }
        val ySign = if (mapFrame.yDown) -1.0 else 1.0

        var sumW = 0.0
        var meanN = 0.0
        var meanE = 0.0
        var meanX = 0.0
        var meanY = 0.0
        var distance = 0.0
        var previous = -1
        for (i in 0 until size) {
            val k = physicalIndex(i)
            val w = weights[k]
            sumW += w
            meanN += w * north[k]
            meanE += w * east[k]
            meanX += w * mapX[k]
            meanY += w * ySign * mapY[k]
            if (previous >= 0) {
                val dn = north[k] - north[previous]
                val de = east[k] - east[previous]
                distance += sqrt(dn * dn + de * de)
            }
            previous = k
        }
        meanN /= sumW
        meanE /= sumW
        meanX /= sumW
        meanY /= sumW

        var spread = 0.0
        var c = 0.0
        var s = 0.0
        for (i in 0 until size) {
            val k = physicalIndex(i)
            val w = weights[k]
            val n = north[k] - meanN
            val e = east[k] - meanE
            val x = mapX[k] - meanX
            val y = ySign * mapY[k] - meanY
            spread += w * (n * n + e * e)
            c += w * (n * x - e * y)
            s += w * (e * x + n * y)
        }
        if (spread < MIN_SPREAD || sqrt(c * c + s * s) < MIN_SPREAD) {
            return false
        }

        val yaw = atan2(s, c)
        val cosYaw = cos(yaw)
        val sinYaw = sin(yaw)
        result.x = meanX - (meanN * cosYaw + meanE * sinYaw)
        // meanY is the centroid of y' = ySign * y, and ySign * ySign = 1
        result.y = ySign * (meanY - (meanN * sinYaw - meanE * cosYaw))
        result.yawRad = yaw
        result.yawStandardDeviation = 1.0 / sqrt(spread)
        result.translationStandardDeviation = 1.0 / sqrt(sumW)
        result.centroidNorth = meanN
        result.centroidEast = meanE
        result.distanceMeters = distance
        result.pointCount = size
        return true
    }

    /**
     * Index in the arrays of a buffered point.
     *
     * @param position position of the point from the oldest (0) to the newest.
     * @return the index in the arrays.
     */
    private fun physicalIndex(position: Int): Int = (start + position) % capacity

    companion object {
        /**
         * Smallest number of points of a fit, and smallest capacity of the buffer. Two points
         * determine a rotation and a translation; the third one is the least redundancy that makes
         * the fit an average.
         */
        const val MIN_POINTS = 3

        /**
         * Smallest weighted spread `Σ w (ñ² + ẽ²)` of the inertial positions about their centroid,
         * and smallest norm of `(C, S)`, for the yaw to be considered determined. Both are
         * dimensionless (meters squared over the variance of a fix). The spread is `1/σ_yaw²`, so
         * this value only rejects points that coincide up to rounding: whether the yaw is accurate
         * enough is for the caller to decide from [MapYawFit.yawStandardDeviation].
         */
        const val MIN_SPREAD = 1e-9
    }
}

/**
 * Result of [MapYawInitializer.fit]. Instances are mutable and reusable, to avoid allocations.
 */
internal class MapYawFit {
    /**
     * Map x coordinate of the start position of the filter ([MapAlignment.x]), in meters.
     */
    var x: Double = 0.0

    /**
     * Map y coordinate of the start position of the filter ([MapAlignment.y]), in meters.
     */
    var y: Double = 0.0

    /**
     * Angle from the map x axis to the local north axis ([MapAlignment.yawRad]), in radians, in
     * (-π, π].
     */
    var yawRad: Double = 0.0

    /**
     * First-order standard deviation of [yawRad], in radians.
     */
    var yawStandardDeviation: Double = 0.0

    /**
     * Standard deviation per horizontal axis, in meters, of the fitted map position of the
     * centroid ([centroidNorth], [centroidEast]) of the inertial positions.
     */
    var translationStandardDeviation: Double = 0.0

    /**
     * North coordinate of the weighted centroid of the inertial positions, in meters.
     */
    var centroidNorth: Double = 0.0

    /**
     * East coordinate of the weighted centroid of the inertial positions, in meters.
     */
    var centroidEast: Double = 0.0

    /**
     * Sum of the inertial chords between consecutive buffered points, in meters.
     */
    var distanceMeters: Double = 0.0

    /**
     * Number of points of the fit.
     */
    var pointCount: Int = 0
}
