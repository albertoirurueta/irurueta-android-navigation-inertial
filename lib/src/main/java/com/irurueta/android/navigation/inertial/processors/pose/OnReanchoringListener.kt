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
 * Listener notified when the origin of a map created by the library is moved to the device
 * (re-anchoring, see
 * [com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings.reanchoringDistanceMeters]).
 *
 * **What changes.** The map coordinates and the local displacements mean something else after the
 * call: they are relative to the new origin, so the published local pose and the positions in map
 * and local coordinates jump. Positions, velocities and headings read in global (geodetic or ECEF)
 * coordinates are continuous. Measurements submitted from now on in map coordinates are read in
 * the new map, so a caller that uses them converts them with the geo-reference given here (east-north
 * axes, floor level at the given height).
 *
 * Exactly one call is made per move. Only primitives and the processor are passed, so nothing is
 * allocated. Return quickly and do not feed the processor from inside the call.
 */
interface OnReanchoringListener {

    /**
     * Called after the origin of the map has been moved and the state re-expressed in it.
     *
     * @param processor processor whose map moved.
     * @param timestampNs time of the sample at which it moved, in nanoseconds on the clock of the
     * inertial samples.
     * @param latitudeRadians geodetic latitude of the new map origin, in radians.
     * @param longitudeRadians geodetic longitude of the new map origin, in radians.
     * @param heightMeters height of the new map origin above the ellipsoid, in meters.
     * @param previousLatitudeRadians geodetic latitude of the previous origin, in radians.
     * @param previousLongitudeRadians geodetic longitude of the previous origin, in radians.
     * @param previousHeightMeters height of the previous origin above the ellipsoid, in meters.
     */
    fun onReanchored(
        processor: LocalPoseProcessor,
        timestampNs: Long,
        latitudeRadians: Double,
        longitudeRadians: Double,
        heightMeters: Double,
        previousLatitudeRadians: Double,
        previousLongitudeRadians: Double,
        previousHeightMeters: Double
    )
}
