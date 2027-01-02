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
 * Configuration of the processing of external measurements (position fixes and ranges) that
 * arrive with a latency with respect to the inertial samples.
 *
 * Measurements are queued by the thread that receives them and consumed on the sensor thread.
 * Because a measurement describes the past, the filter state at the measurement time is looked
 * up in a short history of states, see [historyWindowSeconds].
 *
 * @property queueCapacity maximum number of pending measurements; when full the oldest one is
 * dropped. Must be positive. Default [DEFAULT_QUEUE_CAPACITY]: RTT rounds deliver a handful of
 * ranges at a time, and 32 covers a burst between two consumed samples.
 * @property historyWindowSeconds time span of the history of states, in seconds. Measurements
 * older than this are rejected as stale. Must be finite and positive. Default
 * [DEFAULT_HISTORY_WINDOW_SECONDS]: Wi-Fi RTT latency can reach about 1 s, so 2 s leaves margin.
 * @property historyMinIntervalSeconds minimum time between two stored states, in seconds. Must
 * be finite and positive. Default [DEFAULT_HISTORY_MIN_INTERVAL_SECONDS]: at 500 Hz the sample
 * period is 2 ms, so the history does not grow beyond one state per sample.
 * @property maxFutureSeconds how far a measurement time may be after the latest inertial sample
 * and still be accepted, in seconds. Must be finite and positive. Default
 * [DEFAULT_MAX_FUTURE_SECONDS]: clocks of the sources are not perfectly aligned.
 * @property createGeoReferenceFromFirstFix whether, without a geo-referenced map, the first
 * accepted position fix in global (geodetic or ECEF) coordinates creates the geo-reference of
 * the map at that fix. It is meant to be used with heading aiding, which aligns the created map.
 * Default `false`: such a fix is rejected as [MeasurementStatus.REJECTED_NO_GEO_REFERENCE].
 * @property reanchoringDistanceMeters horizontal distance from the origin of a map **created by
 * the library** beyond which the origin is moved to the device (re-anchoring), in meters, or
 * `null` to never move it. A map is a plane tangent to the Earth at its origin, which leaves the
 * surface by about `d² / (2 R)` at a distance `d`. Global coordinates are continuous across a move;
 * local and map coordinates jump and are notified to
 * [com.irurueta.android.navigation.inertial.processors.pose.OnReanchoringListener]. Maps given by
 * the caller never move (see [MapPlaneStatus]). Must be finite and positive, and needs
 * [createGeoReferenceFromFirstFix]. Default `null`; the usual value to enable it is
 * [DEFAULT_REANCHORING_DISTANCE_METERS].
 * @throws IllegalArgumentException if [queueCapacity] is not positive, any other value is not
 * finite and strictly positive, or [reanchoringDistanceMeters] is set without
 * [createGeoReferenceFromFirstFix].
 */
data class ExternalMeasurementSettings(
    val queueCapacity: Int = DEFAULT_QUEUE_CAPACITY,
    val historyWindowSeconds: Double = DEFAULT_HISTORY_WINDOW_SECONDS,
    val historyMinIntervalSeconds: Double = DEFAULT_HISTORY_MIN_INTERVAL_SECONDS,
    val maxFutureSeconds: Double = DEFAULT_MAX_FUTURE_SECONDS,
    val createGeoReferenceFromFirstFix: Boolean = false,
    val reanchoringDistanceMeters: Double? = null
) {

    init {
        require(queueCapacity > 0) { "queueCapacity must be positive, but was $queueCapacity" }
        requirePositive(historyWindowSeconds, "historyWindowSeconds")
        requirePositive(historyMinIntervalSeconds, "historyMinIntervalSeconds")
        requirePositive(maxFutureSeconds, "maxFutureSeconds")
        if (reanchoringDistanceMeters != null) {
            requirePositive(reanchoringDistanceMeters, "reanchoringDistanceMeters")
            require(createGeoReferenceFromFirstFix) {
                "reanchoringDistanceMeters needs createGeoReferenceFromFirstFix"
            }
        }
    }

    companion object {
        /**
         * Default value of [queueCapacity].
         */
        const val DEFAULT_QUEUE_CAPACITY = 32

        /**
         * Default value of [historyWindowSeconds], in seconds.
         */
        const val DEFAULT_HISTORY_WINDOW_SECONDS = 2.0

        /**
         * Default value of [historyMinIntervalSeconds], in seconds.
         */
        const val DEFAULT_HISTORY_MIN_INTERVAL_SECONDS = 0.002

        /**
         * Default value of [maxFutureSeconds], in seconds.
         */
        const val DEFAULT_MAX_FUTURE_SECONDS = 1.0

        /**
         * Suggested value of [reanchoringDistanceMeters], and range of the plane of a map for
         * [MapPlaneStatus], in meters: the largest round figure that keeps the height error of the
         * plane (`d² / (2 R)`, worst at latitude 0 towards north) below 0.1 m at every latitude.
         * It is not the default of the setting, which is `null`.
         */
        const val DEFAULT_REANCHORING_DISTANCE_METERS = 1120.0

        /**
         * Requires a finite and strictly positive value.
         *
         * @param value value to check.
         * @param name name of the value used in the error message.
         * @throws IllegalArgumentException if the value is not finite and positive.
         */
        private fun requirePositive(value: Double, name: String) {
            require(value.isFinite() && value > 0.0) {
                "$name must be finite and positive, but was $value"
            }
        }
    }
}
