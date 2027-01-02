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

/**
 * Where the device is with respect to the range of the plane of its map.
 *
 * A map is the plane tangent to the ellipsoid at its origin, so far from it the plane leaves the
 * surface by about `d² / (2 R)` (see [GeodeticMapConverter]). The range is the horizontal distance
 * from the map origin up to which that height error stays below 0.1 m at every latitude:
 * [ExternalMeasurementSettings.DEFAULT_REANCHORING_DISTANCE_METERS]. The status only reports; it
 * is the one thing available for a map given by the caller, whose origin the library never moves.
 */
enum class MapPlaneStatus {
    /**
     * The status cannot be known: there is no geo-referenced map or, with heading aiding, its
     * alignment has not been estimated yet.
     */
    NOT_AVAILABLE,

    /**
     * The horizontal distance from the map origin is not above the range.
     */
    WITHIN_RANGE,

    /**
     * The horizontal distance from the map origin is above the range: heights and directions of
     * the map differ noticeably from those of the surface of the Earth.
     */
    BEYOND_RANGE
}
