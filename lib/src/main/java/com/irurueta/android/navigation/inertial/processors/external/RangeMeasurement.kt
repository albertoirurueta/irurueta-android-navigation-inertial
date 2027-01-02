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
 * Distance from the device to a located point (for example a Wi-Fi RTT access point) whose
 * position in the map frame is known.
 *
 * The located point is given by [x] and [y] (map axes) and optionally [height], in meters;
 * [height] equal to `NaN` means that the point is considered in 2D. The position of the point
 * may itself be uncertain, described by [pointCovariance] (a 3x3 [Matrix] of irurueta-algebra in
 * the map axes, in m², zeros when the position is exact; the upper-left 2x2 block is used in
 * 2D). The class is mutable and reusable: nothing is allocated by [set] or [copyFrom].
 *
 * ## How the filter uses a range
 *
 * With `a` the located point converted to NED, `p̂(t_m)` the position at the time of the range (the
 * pipeline aligns it in time) and `u = (p̂ − a) / ‖p̂ − a‖`, the innovation is `δz = r − ‖p̂ − a‖`
 * and the noise variance `R = σ² + uᵀ Σ_ap u`, with `σ` = [rangeStandardDeviation] and `Σ_ap` =
 * [pointCovariance] in NED. The pose filter observes it with `H = (0 0 −uᵀ 0 0)` (error =
 * estimate − truth, `δp = p̂ − p`); see `PoseErrorStateKalmanFilter.updateRange`. A point without
 * [height] gives a horizontal range (zero down component of `u`).
 *
 * ## Limits
 *
 * - A range needs the map alignment, so the built-in updater ignores it while the heading aiding is
 *   unaligned, and uses it only when `PoseFilterSettings.rangeUpdateMode` is not `FIXES`.
 * - The reported [rangeStandardDeviation] does not include the offset of the access point or the
 *   non-line-of-sight bias; those are handled by the offset states and the asymmetric gate.
 * - The quality fields (attempted and successful measurements) are carried for future callers; the
 *   filter does not use them yet.
 * - Reference: Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation
 *   Systems*, 2nd ed., sections 14.1.3 and 16.3.2 (ranging measurements, tightly coupled).
 *
 * @property timestampNs time of the range, in nanoseconds, on the clock of the inertial
 * sensors.
 * @property sourceId identifier of the located point (the access point, the beacon), whatever the technology that gave
 * the range: one located point has one `sourceId`, also when it gives several kinds of range (for example RTT and
 * ranges converted from received power), which are told apart by [profile]. It is the key, together with [profile], of
 * the range offset state (see `PoseFilterSettings.rangeOffsetModel`) and what the re-initialisation of the filter counts
 * as distinct located points; `Int.MIN_VALUE` is reserved and means no offset state.
 * @property profile how the range was obtained, 0 (default) or `k >= 1` for the overrides of element `k - 1` of
 * `PoseFilterSettings.rangeProfiles` (own noise inflation, gate and offset model). Ranges of the same `sourceId` and
 * different profiles have independent offset states. It means nothing about the technology: the caller decides. Set it
 * with [setProfile] after [set], which resets it to 0.
 * @property rangeMeters measured distance, in meters.
 * @property rangeStandardDeviation standard deviation of the measured distance, in meters.
 * @property x first map-axis coordinate of the located point, in meters.
 * @property y second map-axis coordinate of the located point, in meters.
 * @property height height of the located point in meters, `NaN` for 2D.
 * @property pointCovariance 3x3 covariance of the located point position in the map axes
 * `(x, y, height)`, in m². Use [set] or write to its elements; do not resize it.
 * @property numAttemptedMeasurements optional quality field: number of measurements attempted by the ranging
 * source for this range (for example Android RTT); 0 means unknown. Set with [setQuality].
 * @property numSuccessfulMeasurements optional quality field: number of those measurements that succeeded; 0 means
 * unknown. Set with [setQuality].
 */
class RangeMeasurement : ExternalMeasurement {

    override var timestampNs: Long = 0L
        private set

    override var sourceId: Int = 0
        private set

    var rangeMeters: Double = 0.0
        private set

    var rangeStandardDeviation: Double = 0.0
        private set

    var x: Double = 0.0
        private set

    var y: Double = 0.0
        private set

    var height: Double = Double.NaN
        private set

    var profile: Int = 0
        private set

    val pointCovariance: Matrix = Matrix(CovarianceChecks.ROWS, CovarianceChecks.ROWS)

    var numAttemptedMeasurements: Int = 0
        private set

    var numSuccessfulMeasurements: Int = 0
        private set

    /**
     * True when the located point has no height, that is, when [height] is `NaN`.
     */
    val is2D: Boolean
        get() = height.isNaN()

    /**
     * Sets all the values of the range.
     *
     * @param timestampNs time of the range, in nanoseconds.
     * @param sourceId identifier of the located point.
     * @param rangeMeters measured distance, in meters.
     * @param rangeStandardDeviation standard deviation of the distance, in meters.
     * @param x first map-axis coordinate of the located point, in meters.
     * @param y second map-axis coordinate of the located point, in meters.
     * @param height height of the located point in meters, `NaN` for 2D.
     * @param pointCovariance 3x3 covariance, or 2x2 horizontal covariance (the rest is then set
     * to zero), copied into [pointCovariance]; null means that the position of the point is exact
     * (zeros).
     * @throws IllegalArgumentException if [pointCovariance] is not null and is neither 2x2 nor
     * 3x3.
     */
    fun set(
        timestampNs: Long,
        sourceId: Int,
        rangeMeters: Double,
        rangeStandardDeviation: Double,
        x: Double,
        y: Double,
        height: Double = Double.NaN,
        pointCovariance: Matrix? = null
    ) {
        if (pointCovariance != null) {
            CovarianceChecks.copy(pointCovariance, this.pointCovariance)
        } else {
            this.pointCovariance.initialize(0.0)
        }
        this.timestampNs = timestampNs
        this.sourceId = sourceId
        this.rangeMeters = rangeMeters
        this.rangeStandardDeviation = rangeStandardDeviation
        this.x = x
        this.y = y
        this.height = height
        this.profile = 0
        numAttemptedMeasurements = 0
        numSuccessfulMeasurements = 0
    }

    /**
     * Sets the optional quality fields of the range. [set] resets them to 0 (unknown), so call this after it.
     *
     * @param numAttemptedMeasurements number of measurements attempted, 0 if unknown.
     * @param numSuccessfulMeasurements number of successful measurements, 0 if unknown.
     * @throws IllegalArgumentException if a value is negative or the successful count exceeds a known attempted
     * count.
     */
    fun setQuality(numAttemptedMeasurements: Int, numSuccessfulMeasurements: Int) {
        require(numAttemptedMeasurements >= 0) { "numAttemptedMeasurements must not be negative" }
        require(numSuccessfulMeasurements >= 0) { "numSuccessfulMeasurements must not be negative" }
        require(numAttemptedMeasurements == 0 || numSuccessfulMeasurements <= numAttemptedMeasurements) {
            "numSuccessfulMeasurements must not exceed numAttemptedMeasurements"
        }
        this.numAttemptedMeasurements = numAttemptedMeasurements
        this.numSuccessfulMeasurements = numSuccessfulMeasurements
    }

    /**
     * Sets the profile of the range, after [set] (which resets it to 0).
     *
     * @param profile profile, 0 or positive.
     * @throws IllegalArgumentException if [profile] is negative.
     */
    fun setProfile(profile: Int) {
        require(profile >= 0) { "profile must not be negative" }
        this.profile = profile
    }

    /**
     * Copies all the values of another range into this one.
     *
     * @param other range to copy from.
     */
    fun copyFrom(other: RangeMeasurement) {
        timestampNs = other.timestampNs
        sourceId = other.sourceId
        rangeMeters = other.rangeMeters
        rangeStandardDeviation = other.rangeStandardDeviation
        x = other.x
        y = other.y
        height = other.height
        profile = other.profile
        numAttemptedMeasurements = other.numAttemptedMeasurements
        numSuccessfulMeasurements = other.numSuccessfulMeasurements
        pointCovariance.copyFrom(other.pointCovariance)
    }

    /**
     * Checks that the range can be used: [rangeMeters] is finite and not negative,
     * [rangeStandardDeviation] is finite and positive, [x] and [y] are finite, [height] is finite
     * or `NaN`, and the relevant block of [pointCovariance] is finite, symmetric and positive
     * semi-definite (zeros are valid), relative to the variances as
     * `com.irurueta.algebra.Utils.isValidCovariance` does. It only reads the range, so it can be
     * called from any thread.
     *
     * @return true if the range is valid.
     */
    override fun isValid(): Boolean {
        if (!rangeMeters.isFinite() || rangeMeters < 0.0) {
            return false
        }
        if (!rangeStandardDeviation.isFinite() || rangeStandardDeviation <= 0.0) {
            return false
        }
        if (!x.isFinite() || !y.isFinite()) {
            return false
        }
        if (!is2D && !height.isFinite()) {
            return false
        }
        return CovarianceChecks.isValid(pointCovariance, if (is2D) 2 else 3, false)
    }

    /**
     * Replaces the map-frame coordinates of the located point, keeping every other value. Used when
     * the map moves to a new origin ([MapMeasurementConverter]). The covariance is not changed here.
     *
     * @param x first map-axis coordinate, in meters.
     * @param y second map-axis coordinate, in meters.
     * @param height height in meters, `NaN` for a 2D measurement.
     */
    internal fun setMapCoordinates(x: Double, y: Double, height: Double) {
        this.x = x
        this.y = y
        this.height = height
    }
}
