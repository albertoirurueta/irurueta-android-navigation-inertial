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
package com.irurueta.android.navigation.inertial.simulation

/**
 * One simulated Wi-Fi RTT (round-trip time, IEEE 802.11mc/az fine timing measurement) range from
 * the device to an access point, together with the ground truth needed to judge it.
 *
 * A range has two times, both in the time base of the IMU samples
 * ([SensorStreamSimulator.START_TIMESTAMP_NS] plus the trajectory time, in nanoseconds):
 * [timestampNs] is when the distance was measured and [deliveryTimestampNs] is when the
 * application receives it, which is later by the latency of the ranging request. A filter must
 * apply the range at [timestampNs] but cannot know it before [deliveryTimestampNs].
 *
 * The measured distance is `trueDistanceMeters` plus the errors of the [RttErrorModel] (see
 * [RttRangeSimulator]); it is not clipped, so a short true distance with a negative error can give
 * a negative value, as Android does. [trueDistanceMeters], [nonLineOfSight] and [outlier] are
 * ground truth that a real device does not report: they are for the tests, not for the estimator.
 *
 * @property accessPointId identifier of the access point ([AccessPoint.id]).
 * @property timestampNs time of the measurement, in nanoseconds.
 * @property deliveryTimestampNs time at which the application receives the range, in nanoseconds;
 * never before [timestampNs].
 * @property distanceMeters measured distance, in meters.
 * @property reportedStdMeters standard deviation that the device reports for [distanceMeters], in
 * meters. It is what an estimator would use as the measurement noise; it describes the white noise
 * only, and it is wrong on purpose when [RttErrorModel.reportedStdFactor] is not 1.
 * @property trueDistanceMeters true distance between the device and the access point at
 * [timestampNs], in meters.
 * @property nonLineOfSight `true` if the path to the access point was obstructed at [timestampNs],
 * so the range contains the non-line-of-sight bias (which can be zero).
 * @property outlier `true` if the range contains an outlier error.
 */
class SimulatedRange(
    val accessPointId: String,
    val timestampNs: Long,
    val deliveryTimestampNs: Long,
    val distanceMeters: Double,
    val reportedStdMeters: Double,
    val trueDistanceMeters: Double,
    val nonLineOfSight: Boolean,
    val outlier: Boolean
)

/**
 * One simulated absolute position fix in the map frame of a [FloorPlan] (for example the result of
 * a multilateration of Wi-Fi RTT ranges), together with the ground truth needed to judge it.
 *
 * Positions are `[x, y, height above the floor]` in the [MapFrame] of the plan, in meters. As for
 * [SimulatedRange], [timestampNs] is the time the fix refers to and [deliveryTimestampNs] the time
 * at which the application receives it, both in nanoseconds in the time base of the IMU samples.
 *
 * @property timestampNs time of the ranges used to compute the fix, in nanoseconds.
 * @property deliveryTimestampNs time at which the application receives the fix, in nanoseconds.
 * @property positionMap estimated position `[x, y, height above the floor]` in the map frame, in
 * meters.
 * @property covariance reported covariance of [positionMap]: a row-major 3x3 matrix (9 elements,
 * element `(i, j)` at index `3 i + j`) in the map frame, in m².
 * @property floor index of the floor of the plan ([MapFrame.floor]).
 * @property truePositionMap true position of the device at [timestampNs],
 * `[x, y, height above the floor]` in the map frame, in meters.
 * @property accessPointIds identifiers of the access points whose ranges were used; empty for a
 * synthetic fix, which is not computed from ranges.
 * @throws IllegalArgumentException if [positionMap] or [truePositionMap] does not have 3 elements
 * or [covariance] does not have 9.
 */
class SimulatedPositionFix(
    val timestampNs: Long,
    val deliveryTimestampNs: Long,
    val positionMap: DoubleArray,
    val covariance: DoubleArray,
    val floor: Int,
    val truePositionMap: DoubleArray,
    val accessPointIds: List<String>
) {
    init {
        require(positionMap.size == POSITION_SIZE) { "positionMap must have 3 elements" }
        require(covariance.size == COVARIANCE_SIZE) { "covariance must have 9 elements" }
        require(truePositionMap.size == POSITION_SIZE) { "truePositionMap must have 3 elements" }
    }

    private companion object {
        /** Number of components of a position. */
        const val POSITION_SIZE = 3

        /** Number of elements of a 3x3 covariance matrix. */
        const val COVARIANCE_SIZE = 9
    }
}
