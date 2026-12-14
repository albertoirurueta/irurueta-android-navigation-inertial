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
 * Pose of the start frame of the filter in the map frame: where the filter's origin is in the
 * map and how its north axis is rotated with respect to the map x axis.
 *
 * The start frame is the local NED frame of the 6DoF pipeline (`LocalPoseProcessor`): its origin
 * is the position where the filter started, its axes are north, east and down, and `dn/de/dd` are
 * displacements in it. Its height axis is the map height reversed (down vs. up).
 *
 * By default the alignment is an **input** chosen by the caller (the default is the identity:
 * the filter started at the map origin, floor level, with north along the map x axis). With the
 * heading aiding of `LocalPoseProcessor` ([HeadingAidingSettings]) it is also an **output**: the
 * alignment is estimated from position fixes while the device walks and written, once, into the
 * instance the processor holds (see [HeadingAidingState]); an alignment known beforehand is then
 * only trusted with [HeadingAidingSettings.alignmentKnown].
 *
 * Instances are mutable and reusable, to avoid allocations in sensor loops.
 *
 * @property x map x coordinate of the start position, in meters.
 * @property y map y coordinate of the start position, in meters.
 * @property height height above the map floor of the start position, in meters, up positive.
 * @property yawRad angle from the map x axis to the local north axis, counter-clockwise seen
 * from above (physical sense, whichever [MapFrame.yDown] is), in radians.
 */
class MapAlignment {
    /**
     * Map x coordinate of the start position, in meters.
     */
    var x: Double = 0.0

    /**
     * Map y coordinate of the start position, in meters.
     */
    var y: Double = 0.0

    /**
     * Height of the start position above the map floor, in meters, up positive.
     */
    var height: Double = 0.0

    /**
     * Angle from the map x axis to the local north axis, counter-clockwise seen from above, in
     * radians.
     */
    var yawRad: Double = 0.0

    /**
     * Sets all the values.
     *
     * @param x map x coordinate of the start position, in meters.
     * @param y map y coordinate of the start position, in meters.
     * @param height height of the start position above the floor, in meters.
     * @param yawRad angle from the map x axis to the local north axis, in radians.
     * @return this instance.
     * @throws IllegalArgumentException if any value is not finite.
     */
    fun set(x: Double, y: Double, height: Double, yawRad: Double): MapAlignment {
        require(x.isFinite() && y.isFinite() && height.isFinite() && yawRad.isFinite()) {
            "alignment values must be finite"
        }
        this.x = x
        this.y = y
        this.height = height
        this.yawRad = yawRad
        return this
    }

    /**
     * Copies the values of another alignment.
     *
     * @param other alignment to copy from.
     * @return this instance.
     */
    fun copyFrom(other: MapAlignment): MapAlignment {
        x = other.x
        y = other.y
        height = other.height
        yawRad = other.yawRad
        return this
    }

    /**
     * Resets this alignment to the identity: origin of the map, floor level, north along x.
     *
     * @return this instance.
     */
    fun identity(): MapAlignment {
        x = 0.0
        y = 0.0
        height = 0.0
        yawRad = 0.0
        return this
    }
}
