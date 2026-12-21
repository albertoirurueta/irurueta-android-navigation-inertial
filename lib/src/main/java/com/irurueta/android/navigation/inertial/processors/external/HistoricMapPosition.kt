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

import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame

/**
 * Reusable result of a query of the map position at a past time: the position in the map frame
 * at [timestampNs] and, when a filter runs, a covariance of its error.
 *
 * The position is always expressed with the **current** map alignment and the **current**
 * history, which later corrections of the filter have already shifted. It is therefore a snapshot
 * of today's best estimate of where the device was at that time, not a replay of the position
 * that was published then.
 *
 * The covariance is a [PositionCovariance] tagged with [PositionFrame.MAP] rather than a raw
 * array of 9 values. It is the type that the current map position already uses for its
 * covariance, so a past and a current position are handled by the same code; it carries the frame
 * of its axes; and it gives the per-axis standard deviations and margins and the error ellipse
 * and ellipsoid without re-implementing them. Its storage is still a row-major array of 9
 * primitives ([PositionCovariance.covariance]) that is filled with the allocation-free
 * [PositionCovariance.set], so nothing is lost for a caller that wants primitives.
 *
 * [covarianceSource] tells whether a covariance was written. It is the current one of the filter
 * and it is not smoothed: it does not account for what measurements later than [timestampNs]
 * taught about that time. Keeping the covariance the filter had at each past time was measured
 * and removed (#94): it was not closer to the real error than the current one.
 *
 * An instance allocates only when it is constructed; a query, [copyFrom] and [reset] do not
 * allocate. A query writes the instance only when its status is
 * [HistoricPositionStatus.AVAILABLE]. Instances are not thread safe.
 */
class HistoricMapPosition {

    /**
     * Time of the position, in nanoseconds, on the clock of the inertial sensors. It is the time
     * that was requested. Zero by default.
     */
    var timestampNs: Long = 0L

    /**
     * Position in the map frame, 3 entries: `x`, `y` and height above the map floor, in meters.
     * Owned by this instance. Zero by default.
     */
    val position: DoubleArray = DoubleArray(POSITION_SIZE)

    /**
     * Covariance of the error of [position] in the map axes `(x, y, height)`, in m², with frame
     * [PositionFrame.MAP]. Owned by this instance. Only meaningful when [hasCovariance] is true;
     * zero otherwise, and by default.
     */
    val covariance: PositionCovariance = PositionCovariance().apply { frame = PositionFrame.MAP }

    /**
     * Kind of covariance that [covariance] holds. [HistoricCovarianceSource.NONE] by default.
     */
    var covarianceSource: HistoricCovarianceSource = HistoricCovarianceSource.NONE

    /**
     * Whether [covariance] was filled, that is, whether [covarianceSource] is not
     * [HistoricCovarianceSource.NONE]. False by default.
     */
    val hasCovariance: Boolean
        get() = covarianceSource != HistoricCovarianceSource.NONE

    /**
     * Copies all the values of another result into this one. The arrays of this instance are
     * kept and filled; nothing is allocated.
     *
     * @param other result to copy from.
     */
    fun copyFrom(other: HistoricMapPosition) {
        timestampNs = other.timestampNs
        other.position.copyInto(position)
        other.covariance.copyTo(covariance)
        covarianceSource = other.covarianceSource
    }

    /**
     * Restores the default values: zero time, position and covariance, the covariance frame
     * [PositionFrame.MAP] and no covariance source. Nothing is allocated.
     */
    fun reset() {
        timestampNs = 0L
        position.fill(0.0)
        covariance.covariance.fill(0.0)
        covariance.frame = PositionFrame.MAP
        covarianceSource = HistoricCovarianceSource.NONE
    }

    /**
     * Constants of the historic map position.
     */
    companion object {
        /**
         * Number of entries of [position].
         */
        const val POSITION_SIZE = 3
    }

    /**
     * Origin of the covariance of a [HistoricMapPosition].
     */
    enum class HistoricCovarianceSource {
        /**
         * No covariance is given, because no filter runs. The covariance values are zero and
         * must not be read as an exact position.
         */
        NONE,

        /**
         * The current 3x3 position block of the filter covariance, rotated to the map axes. It is
         * the uncertainty of the position now, used as an approximation of the one at the
         * requested time. Always available when a filter runs, at no cost.
         */
        CURRENT
    }
}
