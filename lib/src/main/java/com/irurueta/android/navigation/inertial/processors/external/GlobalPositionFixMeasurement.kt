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
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import kotlin.math.PI

/**
 * Position fix of the device in global coordinates (geodetic or ECEF), with its uncertainty,
 * obtained from an external source (for example a GNSS receiver).
 *
 * The position is kept as it is given. [coordinateSystem] tells which coordinates are used:
 * [latitudeRadians], [longitudeRadians] and [heightMeters] for a geodetic fix, or [x], [y] and
 * [z] for an ECEF one. The coordinates of the other system are `NaN`. Converting the fix to the
 * map frame needs a geo-referenced map and is not done by this class.
 *
 * A fix can be [horizontalOnly], when its height carries no information: a geodetic fix with a
 * `NaN` height, or an ECEF fix flagged as such (its three coordinates are still required, as they
 * cannot be separated into a horizontal and a vertical part).
 *
 * [covariance] is a preallocated 3x3 [Matrix] of irurueta-algebra, in m², along [covarianceAxes].
 * A 2x2 (north, east) covariance can only be given for NED axes of a horizontal-only fix; it
 * fills the upper-left block and the rest is set to zero.
 *
 * The class is mutable and reusable: nothing is allocated by [setGeodetic], [setEcef],
 * [copyFrom] or, after its first call on a thread, [isValid]. It is not thread safe.
 */
class GlobalPositionFixMeasurement : ExternalMeasurement {

    /**
     * Time of the fix, in nanoseconds, on the clock of the inertial sensors.
     */
    override var timestampNs: Long = 0L
        private set

    /**
     * Identifier of the source that produced the fix.
     */
    override var sourceId: Int = 0
        private set

    /**
     * Number chosen by the caller to tell apart kinds of fix, 0 (default) or positive. It means
     * nothing about the technology that gave the fix. Set it with [setProfile] after
     * [setGeodetic] or [setEcef], which reset it to 0.
     */
    var profile: Int = 0
        private set

    /**
     * Coordinate system of the position.
     */
    var coordinateSystem: GlobalCoordinateSystem = GlobalCoordinateSystem.GEODETIC
        private set

    /**
     * Axes of [covariance].
     */
    var covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.NED
        private set

    /**
     * True when only the horizontal position of the fix is meaningful.
     */
    var horizontalOnly: Boolean = false
        private set

    /**
     * Latitude of a geodetic fix, in radians; `NaN` for an ECEF fix.
     */
    var latitudeRadians: Double = Double.NaN
        private set

    /**
     * Longitude of a geodetic fix, in radians; `NaN` for an ECEF fix.
     */
    var longitudeRadians: Double = Double.NaN
        private set

    /**
     * Height above the WGS84 ellipsoid of a geodetic fix, in meters; `NaN` for a horizontal-only
     * geodetic fix and for an ECEF fix.
     */
    var heightMeters: Double = Double.NaN
        private set

    /**
     * ECEF x coordinate, in meters; `NaN` for a geodetic fix.
     */
    var x: Double = Double.NaN
        private set

    /**
     * ECEF y coordinate, in meters; `NaN` for a geodetic fix.
     */
    var y: Double = Double.NaN
        private set

    /**
     * ECEF z coordinate, in meters; `NaN` for a geodetic fix.
     */
    var z: Double = Double.NaN
        private set

    /**
     * 3x3 covariance along [covarianceAxes], in m². Use the setters or write to its elements; do
     * not resize it.
     */
    val covariance: Matrix = Matrix(CovarianceChecks.ROWS, CovarianceChecks.ROWS)

    /**
     * Sets a fix in geodetic coordinates. The fix is horizontal-only when [heightMeters] is
     * `NaN`. The fix is not modified if an exception is thrown.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param latitudeRadians latitude, in radians.
     * @param longitudeRadians longitude, in radians.
     * @param covariance 3x3 covariance, or 2x2 (north, east) covariance of a horizontal-only fix
     * with NED axes, in m², copied into [covariance].
     * @param heightMeters height above the WGS84 ellipsoid, in meters, `NaN` if unknown.
     * @param covarianceAxes axes of [covariance].
     * @throws IllegalArgumentException if [covariance] is neither 2x2 nor 3x3, or if it is 2x2
     * and the axes are not NED or the fix has a height.
     */
    fun setGeodetic(
        timestampNs: Long,
        sourceId: Int,
        latitudeRadians: Double,
        longitudeRadians: Double,
        covariance: Matrix,
        heightMeters: Double = Double.NaN,
        covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.NED
    ) {
        setCommon(
            timestampNs,
            sourceId,
            GlobalCoordinateSystem.GEODETIC,
            covariance,
            covarianceAxes,
            heightMeters.isNaN()
        )
        this.latitudeRadians = latitudeRadians
        this.longitudeRadians = longitudeRadians
        this.heightMeters = heightMeters
        x = Double.NaN
        y = Double.NaN
        z = Double.NaN
    }

    /**
     * Sets a fix in geodetic coordinates given as a [NEDPosition], whose values are copied. The
     * fix is horizontal-only when the height of [position] is `NaN`. The fix is not modified if
     * an exception is thrown.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param position latitude and longitude, in radians, and height, in meters.
     * @param covariance 3x3 covariance, or 2x2 (north, east) covariance of a horizontal-only fix
     * with NED axes, in m², copied into [covariance].
     * @param covarianceAxes axes of [covariance].
     * @throws IllegalArgumentException if [covariance] is neither 2x2 nor 3x3, or if it is 2x2
     * and the axes are not NED or the fix has a height.
     */
    fun setGeodetic(
        timestampNs: Long,
        sourceId: Int,
        position: NEDPosition,
        covariance: Matrix,
        covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.NED
    ) {
        setGeodetic(
            timestampNs,
            sourceId,
            position.latitude,
            position.longitude,
            covariance,
            position.height,
            covarianceAxes
        )
    }

    /**
     * Sets a fix in ECEF coordinates. The fix is not modified if an exception is thrown.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param x ECEF x coordinate, in meters.
     * @param y ECEF y coordinate, in meters.
     * @param z ECEF z coordinate, in meters.
     * @param covariance 3x3 covariance, or 2x2 (north, east) covariance of a horizontal-only fix
     * with NED axes, in m², copied into [covariance].
     * @param covarianceAxes axes of [covariance].
     * @param horizontalOnly true when the height of the position carries no information.
     * @throws IllegalArgumentException if [covariance] is neither 2x2 nor 3x3, or if it is 2x2
     * and the axes are not NED or the fix is not horizontal-only.
     */
    fun setEcef(
        timestampNs: Long,
        sourceId: Int,
        x: Double,
        y: Double,
        z: Double,
        covariance: Matrix,
        covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.ECEF,
        horizontalOnly: Boolean = false
    ) {
        setCommon(
            timestampNs,
            sourceId,
            GlobalCoordinateSystem.ECEF,
            covariance,
            covarianceAxes,
            horizontalOnly
        )
        latitudeRadians = Double.NaN
        longitudeRadians = Double.NaN
        heightMeters = Double.NaN
        this.x = x
        this.y = y
        this.z = z
    }

    /**
     * Sets a fix in ECEF coordinates given as an [ECEFPosition], whose values are copied. The fix
     * is not modified if an exception is thrown.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param position ECEF position, in meters.
     * @param covariance 3x3 covariance, or 2x2 (north, east) covariance of a horizontal-only fix
     * with NED axes, in m², copied into [covariance].
     * @param covarianceAxes axes of [covariance].
     * @param horizontalOnly true when the height of the position carries no information.
     * @throws IllegalArgumentException if [covariance] is neither 2x2 nor 3x3, or if it is 2x2
     * and the axes are not NED or the fix is not horizontal-only.
     */
    fun setEcef(
        timestampNs: Long,
        sourceId: Int,
        position: ECEFPosition,
        covariance: Matrix,
        covarianceAxes: GlobalCovarianceAxes = GlobalCovarianceAxes.ECEF,
        horizontalOnly: Boolean = false
    ) {
        setEcef(
            timestampNs,
            sourceId,
            position.x,
            position.y,
            position.z,
            covariance,
            covarianceAxes,
            horizontalOnly
        )
    }

    /**
     * Sets the profile of the fix, after [setGeodetic] or [setEcef] (which reset it to 0).
     *
     * @param profile profile, 0 or positive.
     * @throws IllegalArgumentException if [profile] is negative.
     */
    fun setProfile(profile: Int) {
        require(profile >= 0) { "profile must not be negative" }
        this.profile = profile
    }

    /**
     * Copies all the values of another fix into this one.
     *
     * @param other fix to copy from.
     */
    fun copyFrom(other: GlobalPositionFixMeasurement) {
        timestampNs = other.timestampNs
        sourceId = other.sourceId
        profile = other.profile
        coordinateSystem = other.coordinateSystem
        covarianceAxes = other.covarianceAxes
        horizontalOnly = other.horizontalOnly
        latitudeRadians = other.latitudeRadians
        longitudeRadians = other.longitudeRadians
        heightMeters = other.heightMeters
        x = other.x
        y = other.y
        z = other.z
        covariance.copyFrom(other.covariance)
    }

    /**
     * Checks that the fix can be used:
     *
     * - geodetic: the latitude is within `[-π/2, π/2]`, the longitude is finite and the height is
     *   finite unless the fix is horizontal-only;
     * - ECEF: the three coordinates are finite;
     * - NED axes: the leading 2x2 block of [covariance] for a horizontal-only fix, and the whole
     *   matrix otherwise, is a valid covariance with a strictly positive diagonal;
     * - ECEF axes: the whole matrix is a symmetric positive semi-definite covariance.
     *
     * Covariances are checked as described in `com.irurueta.algebra.Utils.isValidCovariance`.
     *
     * @return true if the fix is valid.
     */
    override fun isValid(): Boolean {
        val validPosition = when (coordinateSystem) {
            GlobalCoordinateSystem.GEODETIC -> isValidGeodetic()
            GlobalCoordinateSystem.ECEF -> x.isFinite() && y.isFinite() && z.isFinite()
        }
        if (!validPosition) {
            return false
        }
        return when (covarianceAxes) {
            GlobalCovarianceAxes.NED ->
                CovarianceChecks.isValid(covariance, if (horizontalOnly) 2 else 3, true)

            GlobalCovarianceAxes.ECEF ->
                CovarianceChecks.isValid(covariance, CovarianceChecks.ROWS, false)
        }
    }

    /**
     * Checks the geodetic coordinates. A `NaN` latitude fails the range check.
     *
     * @return true if the coordinates are usable.
     */
    private fun isValidGeodetic(): Boolean {
        return latitudeRadians >= -PI / 2.0 && latitudeRadians <= PI / 2.0 &&
                longitudeRadians.isFinite() && (horizontalOnly || heightMeters.isFinite())
    }

    /**
     * Checks and copies the covariance and stores the values common to both coordinate systems.
     * Nothing is modified if an exception is thrown.
     *
     * @param timestampNs time of the fix, in nanoseconds.
     * @param sourceId identifier of the source.
     * @param coordinateSystem coordinate system of the position.
     * @param covariance covariance to copy.
     * @param covarianceAxes axes of [covariance].
     * @param horizontalOnly true when only the horizontal position is meaningful.
     * @throws IllegalArgumentException if [covariance] has a size that is not accepted.
     */
    private fun setCommon(
        timestampNs: Long,
        sourceId: Int,
        coordinateSystem: GlobalCoordinateSystem,
        covariance: Matrix,
        covarianceAxes: GlobalCovarianceAxes,
        horizontalOnly: Boolean
    ) {
        require(
            covariance.rows == CovarianceChecks.ROWS ||
                    (covarianceAxes == GlobalCovarianceAxes.NED && horizontalOnly)
        ) {
            "covariance must be 3x3 unless it has NED axes and the fix is horizontal-only"
        }
        CovarianceChecks.copy(covariance, this.covariance)
        this.timestampNs = timestampNs
        this.sourceId = sourceId
        this.profile = 0
        this.coordinateSystem = coordinateSystem
        this.covarianceAxes = covarianceAxes
        this.horizontalOnly = horizontalOnly
    }
}
