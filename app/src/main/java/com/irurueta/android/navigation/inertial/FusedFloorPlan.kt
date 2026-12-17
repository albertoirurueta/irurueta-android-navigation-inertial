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

import com.irurueta.android.navigation.inertial.processors.external.MapFrame

/**
 * Located Wi-Fi access point of a [FusedFloorPlan], in the map frame.
 *
 * @property id identifier of the access point (the value that ranges refer to). Not blank and
 * without commas or line breaks.
 * @property x map x coordinate, in meters.
 * @property y map y coordinate, in meters.
 * @property z height above the floor, in meters.
 * @property sigmaMeters optional standard deviation of the surveyed position, in meters, or
 * `null` if unknown. When present it is added to the variance of the ranges of this access
 * point.
 * @throws IllegalArgumentException if the id is not valid, a coordinate is not finite or the
 * sigma is negative or not finite.
 */
class FusedAccessPoint(
    val id: String,
    val x: Double,
    val y: Double,
    val z: Double,
    val sigmaMeters: Double? = null
) {
    init {
        FusedFloorPlan.requireValidId(id)
        require(x.isFinite() && y.isFinite() && z.isFinite()) { "coordinates must be finite" }
        require(sigmaMeters == null || (sigmaMeters.isFinite() && sigmaMeters >= 0.0)) {
            "sigmaMeters must be finite and not negative"
        }
    }
}

/**
 * Surveyed checkpoint of a [FusedFloorPlan], a point of known position in the map frame where the
 * user taps while walking to score the estimates.
 *
 * @property id identifier of the checkpoint. Not blank and without commas or line breaks.
 * @property x map x coordinate, in meters.
 * @property y map y coordinate, in meters.
 * @throws IllegalArgumentException if the id is not valid or a coordinate is not finite.
 */
class FusedCheckpoint(val id: String, val x: Double, val y: Double) {
    init {
        FusedFloorPlan.requireValidId(id)
        require(x.isFinite() && y.isFinite()) { "coordinates must be finite" }
    }
}

/**
 * Floor plan used by the fused location screen: the map frame, the located access points and the
 * surveyed checkpoints. All coordinates are in meters in the map frame (see [MapFrame] for the
 * axis convention). It is a plain value holder; the text format is read and written by
 * [FusedFloorPlanParser].
 *
 * Access points and checkpoints have unique identifiers (each in its own namespace).
 *
 * @property mapFrame frame of the map (y axis orientation and floor height).
 * @property accessPoints located access points.
 * @property checkpoints surveyed checkpoints, in the order they must be visited.
 * @throws IllegalArgumentException if an identifier is repeated.
 */
class FusedFloorPlan(
    val mapFrame: MapFrame = MapFrame(),
    val accessPoints: List<FusedAccessPoint> = emptyList(),
    val checkpoints: List<FusedCheckpoint> = emptyList()
) {
    init {
        require(accessPoints.map { it.id }.toSet().size == accessPoints.size) {
            "duplicate access point id"
        }
        require(checkpoints.map { it.id }.toSet().size == checkpoints.size) {
            "duplicate checkpoint id"
        }
    }

    /**
     * Finds an access point.
     *
     * @param id identifier to look for.
     * @return the access point or `null` if there is none with that id.
     */
    fun findAccessPoint(id: String): FusedAccessPoint? = accessPoints.firstOrNull { it.id == id }

    internal companion object {
        /**
         * Checks that an identifier can be written in the text format.
         *
         * @param id identifier to check.
         * @throws IllegalArgumentException if it is blank, has leading or trailing blanks, or
         * contains a comma or a line break.
         */
        fun requireValidId(id: String) {
            require(
                id.isNotBlank() && id == id.trim() &&
                    id.none { it == ',' || it == '\n' || it == '\r' }
            ) { "invalid id" }
        }
    }
}
