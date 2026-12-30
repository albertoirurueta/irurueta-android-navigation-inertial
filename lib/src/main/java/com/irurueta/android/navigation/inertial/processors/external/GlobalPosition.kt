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
 * Reusable result of a query of the position in global coordinates: the position at
 * [timestampNs] both as geodetic coordinates on the WGS84 ellipsoid and as ECEF coordinates,
 * and, when a filter runs, the covariance of its error in NED and in ECEF axes.
 *
 * The two representations of the position describe the same point. The NED axes of
 * [covarianceNed] are the true-north NED axes **at the map origin**, not at the position, as in
 * [GeodeticMapConverter]; its frame is [PositionFrame.LOCAL_NED]. The frame of
 * [covarianceEcef] is [PositionFrame.ECEF].
 *
 * The covariances are only meaningful when [hasCovariance] is true. Zero covariances of a result
 * without them must not be read as an exact position.
 *
 * An instance allocates only when it is constructed; writing it, [copyFrom] and [reset] do not
 * allocate. A query writes the instance only when its status is
 * [GlobalPositionStatus.AVAILABLE]. Instances are not thread safe.
 */
class GlobalPosition {

    /**
     * Time of the position, in nanoseconds, on the clock of the inertial sensors. Zero by
     * default.
     */
    var timestampNs: Long = 0L

    /**
     * Geodetic latitude, in radians. Zero by default.
     */
    var latitudeRadians: Double = 0.0

    /**
     * Geodetic longitude, in radians. Zero by default.
     */
    var longitudeRadians: Double = 0.0

    /**
     * Height above the WGS84 ellipsoid, in meters. Zero by default.
     */
    var heightMeters: Double = 0.0

    /**
     * Geodetic latitude, in degrees. Computed from [latitudeRadians].
     */
    val latitudeDegrees: Double
        get() = Math.toDegrees(latitudeRadians)

    /**
     * Geodetic longitude, in degrees. Computed from [longitudeRadians].
     */
    val longitudeDegrees: Double
        get() = Math.toDegrees(longitudeRadians)

    /**
     * ECEF x coordinate, in meters. Zero by default.
     */
    var x: Double = 0.0

    /**
     * ECEF y coordinate, in meters. Zero by default.
     */
    var y: Double = 0.0

    /**
     * ECEF z coordinate, in meters. Zero by default.
     */
    var z: Double = 0.0

    /**
     * Covariance of the position error in the NED axes at the map origin, in m², with frame
     * [PositionFrame.LOCAL_NED]. Owned by this instance. Zero by default.
     */
    val covarianceNed: PositionCovariance =
        PositionCovariance().apply { frame = PositionFrame.LOCAL_NED }

    /**
     * Covariance of the position error in ECEF axes, in m², with frame [PositionFrame.ECEF].
     * Owned by this instance. Zero by default.
     */
    val covarianceEcef: PositionCovariance =
        PositionCovariance().apply { frame = PositionFrame.ECEF }

    /**
     * Whether [covarianceNed] and [covarianceEcef] were filled. False when no filter runs, and
     * by default.
     */
    var hasCovariance: Boolean = false

    /**
     * Copies all the values of another result into this one. The covariance instances of this
     * result are kept and filled; nothing is allocated.
     *
     * @param other result to copy from.
     */
    fun copyFrom(other: GlobalPosition) {
        timestampNs = other.timestampNs
        latitudeRadians = other.latitudeRadians
        longitudeRadians = other.longitudeRadians
        heightMeters = other.heightMeters
        x = other.x
        y = other.y
        z = other.z
        other.covarianceNed.copyTo(covarianceNed)
        other.covarianceEcef.copyTo(covarianceEcef)
        hasCovariance = other.hasCovariance
    }

    /**
     * Restores the default values: zero time, coordinates and covariances, the frames
     * [PositionFrame.LOCAL_NED] and [PositionFrame.ECEF] of the covariances, and no covariance.
     * Nothing is allocated.
     */
    fun reset() {
        timestampNs = 0L
        latitudeRadians = 0.0
        longitudeRadians = 0.0
        heightMeters = 0.0
        x = 0.0
        y = 0.0
        z = 0.0
        covarianceNed.covariance.fill(0.0)
        covarianceNed.frame = PositionFrame.LOCAL_NED
        covarianceEcef.covariance.fill(0.0)
        covarianceEcef.frame = PositionFrame.ECEF
        hasCovariance = false
    }
}
