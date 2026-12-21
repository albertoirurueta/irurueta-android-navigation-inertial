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

import com.irurueta.geometry.Quaternion

/**
 * Minimal reusable snapshot of the local pose at a past time, as stored in the history used to
 * align delayed measurements. Local NED frame, meters and m/s.
 *
 * @property timestampNs time of the snapshot, in nanoseconds.
 * @property position local NED displacement from the start, 3 entries (north, east, down).
 * @property velocity local NED velocity, 3 entries.
 * @property attitude attitude of the device at that time, as the body-to-navigation (NED)
 * quaternion of the processor, interpolated and normalised. Identity by default.
 */
class ExternalHistoricState {

    /**
     * Time of the snapshot, in nanoseconds.
     */
    var timestampNs: Long = 0L

    /**
     * Local NED displacement from the start, 3 entries (north, east, down), in meters.
     */
    val position: DoubleArray = DoubleArray(3)

    /**
     * Local NED velocity, 3 entries (north, east, down), in m/s.
     */
    val velocity: DoubleArray = DoubleArray(3)

    /**
     * Attitude of the device as the body-to-navigation (NED) quaternion, interpolated and normalised.
     * Identity by default.
     */
    val attitude: Quaternion = Quaternion()

    /**
     * Copies all the values of another snapshot into this one.
     *
     * @param other snapshot to copy from.
     */
    fun copyFrom(other: ExternalHistoricState) {
        timestampNs = other.timestampNs
        other.position.copyInto(position)
        other.velocity.copyInto(velocity)
        attitude.a = other.attitude.a
        attitude.b = other.attitude.b
        attitude.c = other.attitude.c
        attitude.d = other.attitude.d
    }
}
