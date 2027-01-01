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

import android.location.Location
import android.os.Build
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import kotlin.math.abs
import kotlin.math.ln
import kotlin.math.sqrt

/**
 * Turns an Android [Location], from any provider, into a geodetic
 * [GlobalPositionFixMeasurement] with its covariance.
 *
 * ## Position and time
 *
 * Latitude and longitude are converted to radians. The time of the fix is
 * [Location.getElapsedRealtimeNanos] (not [Location.getTime], which is a wall clock that can
 * jump). The altitude of a [Location] is "in meters above the WGS84 reference ellipsoid", which is
 * the height a [GlobalPositionFixMeasurement] takes, so it is used as it is (it is not a height
 * above mean sea level).
 *
 * ## Horizontal uncertainty
 *
 * The documentation of `Location.getAccuracy` (API 1) says: "Returns the estimated horizontal
 * accuracy radius in meters of this location at the 68th percentile confidence level. This means
 * that there is a 68% chance that the true location of the device is within a distance of this
 * uncertainty of the reported location."
 *
 * So the accuracy is the radius of a circle, not the standard deviation of each axis. For a
 * circular normal error (independent north and east errors of zero mean and the same standard
 * deviation `σh`) the distance `r` to the true position follows a Rayleigh distribution,
 *
 * `P(r <= R) = 1 - exp(-R² / (2 σh²))`
 *
 * and setting the probability to 0.68 for `R = accuracy` gives
 *
 * `σh = accuracy / sqrt(-2 ln 0.32)`
 *
 * where the divisor, [HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION], is about 1.5096. Using the
 * accuracy itself as `σh` would overstate the variance by a factor of about 2.28. The assumption
 * of a circular normal error is not guaranteed by Android or by the providers.
 *
 * ## Vertical uncertainty
 *
 * The documentation of `Location.getVerticalAccuracyMeters` (API 26, the one that applies to every
 * level this library supports) says: "Returns the estimated altitude accuracy in meters of this
 * location at the 68th percentile confidence level. This means that there is 68% chance that the
 * true altitude of this location falls within getAltitude() +/- this uncertainty." For a normal
 * error in one dimension that interval is very nearly one standard deviation (68.3 %), so
 * `σv = verticalAccuracyMeters`.
 *
 * ## Covariance
 *
 * The covariance is along north, east and down, `diag(σh², σh², σv²)`. A location gives a fix
 * with height only if it has an altitude and a vertical accuracy greater than zero; otherwise the
 * fix is horizontal-only (its height is `NaN` and its third variance is zero), and its altitude is
 * not used.
 *
 * The converter keeps a preallocated covariance matrix, so that converting a location does not
 * allocate. It is therefore not thread safe: use one instance per thread.
 */
class LocationPositionFixConverter {

    /**
     * Scratch covariance, copied into each result.
     */
    private val covariance = Matrix(COVARIANCE_SIZE, COVARIANCE_SIZE)

    /**
     * Converts a location into a geodetic position fix.
     *
     * The location is checked in this order, and the first problem found is returned:
     * [LocationFixStatus.MOCK], [LocationFixStatus.NO_HORIZONTAL_ACCURACY],
     * [LocationFixStatus.NON_FINITE_VALUE], [LocationFixStatus.INVALID_ACCURACY],
     * [LocationFixStatus.INVALID_COORDINATES] and [LocationFixStatus.NO_TIMESTAMP].
     * [result] is modified only when [LocationFixStatus.USABLE] is returned.
     *
     * @param location location to convert. It is not modified.
     * @param result reusable fix that receives the position, covariance, time, [sourceId] and
     * [profile].
     * @param sourceId identifier of the source of the fix.
     * @param profile profile of the fix, 0 or positive, see
     * [GlobalPositionFixMeasurement.profile].
     * @return [LocationFixStatus.USABLE] if [result] holds the fix, otherwise why the location
     * cannot be used. [LocationFixStatus.NOT_QUEUED] is never returned.
     * @throws IllegalArgumentException if [profile] is negative; [result] is not modified.
     */
    @JvmOverloads
    fun convert(
        location: Location,
        result: GlobalPositionFixMeasurement,
        sourceId: Int = 0,
        profile: Int = 0
    ): LocationFixStatus {
        require(profile >= 0) { "profile must not be negative" }

        if (isMock(location)) {
            return LocationFixStatus.MOCK
        }
        if (!location.hasAccuracy()) {
            return LocationFixStatus.NO_HORIZONTAL_ACCURACY
        }

        val latitudeDegrees = location.latitude
        val longitudeDegrees = location.longitude
        val accuracy = location.accuracy.toDouble()
        var height = Double.NaN
        var verticalAccuracy = 0.0
        if (location.hasAltitude() && location.hasVerticalAccuracy()) {
            val value = location.verticalAccuracyMeters.toDouble()
            // a NaN vertical accuracy fails the comparison and is rejected below as non-finite
            if (!(value <= 0.0)) {
                height = location.altitude
                verticalAccuracy = value
                if (!height.isFinite() || !verticalAccuracy.isFinite()) {
                    return LocationFixStatus.NON_FINITE_VALUE
                }
            }
        }
        if (!latitudeDegrees.isFinite() || !longitudeDegrees.isFinite() || !accuracy.isFinite()) {
            return LocationFixStatus.NON_FINITE_VALUE
        }
        if (accuracy <= 0.0) {
            return LocationFixStatus.INVALID_ACCURACY
        }
        if (abs(latitudeDegrees) > MAX_LATITUDE_DEGREES ||
            abs(longitudeDegrees) > MAX_LONGITUDE_DEGREES
        ) {
            return LocationFixStatus.INVALID_COORDINATES
        }
        val timestampNs = location.elapsedRealtimeNanos
        if (timestampNs <= 0L) {
            return LocationFixStatus.NO_TIMESTAMP
        }

        val horizontalStandardDeviation = accuracy / HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION
        val horizontalVariance = horizontalStandardDeviation * horizontalStandardDeviation
        covariance.setElementAt(0, 0, horizontalVariance)
        covariance.setElementAt(1, 1, horizontalVariance)
        covariance.setElementAt(2, 2, verticalAccuracy * verticalAccuracy)

        result.setGeodetic(
            timestampNs,
            sourceId,
            Math.toRadians(latitudeDegrees),
            Math.toRadians(longitudeDegrees),
            covariance,
            height
        )
        result.setProfile(profile)
        return LocationFixStatus.USABLE
    }

    /**
     * Tells whether a location is marked as a mock one, with the method of the running API level.
     *
     * @param location location to check.
     * @return true if the location is a mock one.
     */
    private fun isMock(location: Location): Boolean {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            location.isMock
        } else {
            @Suppress("DEPRECATION")
            location.isFromMockProvider
        }
    }

    companion object {
        /**
         * Ratio between the horizontal accuracy of a [Location] (radius holding the true position
         * with a probability of 0.68) and the standard deviation of each horizontal axis of a
         * circular normal error: `sqrt(-2 ln 0.32)`, about 1.5096.
         */
        @JvmField
        val HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION: Double = sqrt(-2.0 * ln(1.0 - 0.68))

        /**
         * Number of rows and columns of the covariance.
         */
        private const val COVARIANCE_SIZE = 3

        /**
         * Largest absolute latitude, in degrees.
         */
        private const val MAX_LATITUDE_DEGREES = 90.0

        /**
         * Largest absolute longitude, in degrees.
         */
        private const val MAX_LONGITUDE_DEGREES = 180.0
    }
}
