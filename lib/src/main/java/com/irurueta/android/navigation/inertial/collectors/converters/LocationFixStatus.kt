/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.collectors.converters

/**
 * Outcome of turning an Android `Location` into a global position fix with
 * [LocationPositionFixConverter].
 *
 * Only [USABLE] gives a fix. A location with more than one problem is reported with one of them,
 * in the order described in [LocationPositionFixConverter.convert].
 */
enum class LocationFixStatus {

    /**
     * The location gave a position fix.
     */
    USABLE,

    /**
     * The location is marked as a mock one, so it may be unrelated to where the device is.
     */
    MOCK,

    /**
     * The location has no horizontal accuracy, so its uncertainty is unknown.
     */
    NO_HORIZONTAL_ACCURACY,

    /**
     * A value that would go into the fix (latitude, longitude, horizontal accuracy and, for a
     * fix with height, altitude or vertical accuracy) is `NaN` or infinite.
     */
    NON_FINITE_VALUE,

    /**
     * The horizontal accuracy is zero or negative, which would claim an exactly known position or
     * mean nothing.
     */
    INVALID_ACCURACY,

    /**
     * The latitude is outside `[-90, 90]` degrees or the longitude outside `[-180, 180]`
     * degrees.
     */
    INVALID_COORDINATES,

    /**
     * The elapsed realtime of the location is zero or negative, so it cannot be placed on the
     * clock of the inertial sensors.
     */
    NO_TIMESTAMP,

    /**
     * The location is usable, but the estimator did not queue its fix. The converter never
     * returns this value; it is only returned by an estimator that a location is submitted to.
     */
    NOT_QUEUED
}
