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
import com.irurueta.android.navigation.inertial.processors.external.GlobalCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.GlobalCovarianceAxes
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.util.ReflectionHelpers
import java.lang.management.ManagementFactory
import java.util.Random
import kotlin.math.PI
import kotlin.math.ln
import kotlin.math.sqrt

@RunWith(RobolectricTestRunner::class)
class LocationPositionFixConverterTest {

    @Test
    fun convert_withAltitudeAndVerticalAccuracy_givesFixWithHeight() {
        val result = GlobalPositionFixMeasurement()

        val status = LocationPositionFixConverter().convert(location(), result)

        assertEquals(LocationFixStatus.USABLE, status)
        assertEquals(TIMESTAMP, result.timestampNs)
        assertEquals(0, result.sourceId)
        assertEquals(0, result.profile)
        assertEquals(GlobalCoordinateSystem.GEODETIC, result.coordinateSystem)
        assertEquals(GlobalCovarianceAxes.NED, result.covarianceAxes)
        assertEquals(false, result.horizontalOnly)
        assertEquals(Math.toRadians(LATITUDE), result.latitudeRadians, 0.0)
        assertEquals(Math.toRadians(LONGITUDE), result.longitudeRadians, 0.0)
        assertEquals(ALTITUDE, result.heightMeters, 0.0)
        assertCovariance(result, VERTICAL_ACCURACY.toDouble() * VERTICAL_ACCURACY)
        assertTrue(result.isValid())
    }

    @Test
    fun convert_withAltitudeAndNoVerticalAccuracy_givesHorizontalOnlyFix() {
        val location = location(verticalAccuracy = null)

        assertHorizontalOnly(location)
    }

    @Test
    fun convert_withoutAltitude_givesHorizontalOnlyFix() {
        assertHorizontalOnly(location(altitude = null, verticalAccuracy = null))
        // a vertical accuracy alone does not give a height
        assertHorizontalOnly(location(altitude = null))
    }

    @Test
    fun convert_withNonPositiveVerticalAccuracy_givesHorizontalOnlyFix() {
        assertHorizontalOnly(location(verticalAccuracy = 0.0f))
        assertHorizontalOnly(location(verticalAccuracy = -1.0f))
    }

    @Test
    fun convert_withUnusedNonFiniteAltitude_givesHorizontalOnlyFix() {
        assertHorizontalOnly(location(altitude = Double.NaN, verticalAccuracy = null))
    }

    @Test
    fun convert_withoutHorizontalAccuracy_returnsNoHorizontalAccuracy() {
        assertNotUsable(
            LocationFixStatus.NO_HORIZONTAL_ACCURACY,
            location(accuracy = null)
        )
    }

    @Test
    fun convert_withNonFiniteValues_returnsNonFiniteValue() {
        val locations = listOf(
            location(latitude = Double.NaN),
            location(latitude = Double.POSITIVE_INFINITY),
            location(longitude = Double.NaN),
            location(longitude = Double.NEGATIVE_INFINITY),
            location(accuracy = Float.NaN),
            location(accuracy = Float.POSITIVE_INFINITY),
            location(altitude = Double.NaN),
            location(altitude = Double.POSITIVE_INFINITY),
            location(verticalAccuracy = Float.NaN),
            location(verticalAccuracy = Float.POSITIVE_INFINITY)
        )

        for (location in locations) {
            assertNotUsable(LocationFixStatus.NON_FINITE_VALUE, location)
        }
    }

    @Test
    fun convert_withNonPositiveAccuracy_returnsInvalidAccuracy() {
        assertNotUsable(LocationFixStatus.INVALID_ACCURACY, location(accuracy = 0.0f))
        assertNotUsable(LocationFixStatus.INVALID_ACCURACY, location(accuracy = -5.0f))
    }

    @Test
    fun convert_withCoordinatesOutOfRange_returnsInvalidCoordinates() {
        assertNotUsable(LocationFixStatus.INVALID_COORDINATES, location(latitude = 90.001))
        assertNotUsable(LocationFixStatus.INVALID_COORDINATES, location(latitude = -90.001))
        assertNotUsable(LocationFixStatus.INVALID_COORDINATES, location(longitude = 180.001))
        assertNotUsable(LocationFixStatus.INVALID_COORDINATES, location(longitude = -180.001))
    }

    @Test
    fun convert_withCoordinatesAtTheLimits_returnsUsable() {
        val converter = LocationPositionFixConverter()
        val result = GlobalPositionFixMeasurement()

        assertEquals(
            LocationFixStatus.USABLE,
            converter.convert(location(latitude = 90.0, longitude = 180.0), result)
        )
        assertEquals(PI / 2.0, result.latitudeRadians, 0.0)
        assertTrue(result.isValid())
        assertEquals(
            LocationFixStatus.USABLE,
            converter.convert(location(latitude = -90.0, longitude = -180.0), result)
        )
        assertTrue(result.isValid())
    }

    @Test
    fun convert_withoutElapsedRealtime_returnsNoTimestamp() {
        assertNotUsable(LocationFixStatus.NO_TIMESTAMP, location(timestampNs = 0L))
        assertNotUsable(LocationFixStatus.NO_TIMESTAMP, location(timestampNs = -1L))
    }

    @Config(sdk = [Build.VERSION_CODES.R])
    @Test
    fun convert_whenMockBelowApi31_returnsMock() {
        val location = location()
        ReflectionHelpers.callInstanceMethod<Unit>(
            location,
            "setIsFromMockProvider",
            ReflectionHelpers.ClassParameter.from(Boolean::class.javaPrimitiveType, true)
        )

        assertNotUsable(LocationFixStatus.MOCK, location)
    }

    @Config(sdk = [Build.VERSION_CODES.R])
    @Test
    fun convert_whenNotMockBelowApi31_returnsUsable() {
        assertEquals(
            LocationFixStatus.USABLE,
            LocationPositionFixConverter().convert(location(), GlobalPositionFixMeasurement())
        )
    }

    @Config(sdk = [Build.VERSION_CODES.S])
    @Test
    fun convert_whenMockFromApi31_returnsMock() {
        val location = location()
        location.isMock = true

        assertNotUsable(LocationFixStatus.MOCK, location)
    }

    @Test
    fun convert_whenMock_returnsMock() {
        val location = location()
        location.isMock = true

        assertNotUsable(LocationFixStatus.MOCK, location)
    }

    @Test
    fun convert_withSourceIdAndProfile_setsThem() {
        val result = GlobalPositionFixMeasurement()

        LocationPositionFixConverter().convert(location(), result, sourceId = 7, profile = 3)

        assertEquals(7, result.sourceId)
        assertEquals(3, result.profile)
    }

    @Test
    fun convert_withNegativeProfile_throwsAndDoesNotModifyResult() {
        val converter = LocationPositionFixConverter()
        val result = previousResult(converter)

        assertThrows(IllegalArgumentException::class.java) {
            converter.convert(location(), result, profile = -1)
        }

        assertPreviousResult(result)
    }

    @Test
    fun convert_reusingResult_replacesAllValues() {
        val converter = LocationPositionFixConverter()
        val result = GlobalPositionFixMeasurement()
        converter.convert(location(), result, sourceId = 7, profile = 3)

        val status = converter.convert(
            location(latitude = -10.0, accuracy = 20.0f, verticalAccuracy = null),
            result
        )

        assertEquals(LocationFixStatus.USABLE, status)
        assertEquals(0, result.sourceId)
        assertEquals(0, result.profile)
        assertEquals(Math.toRadians(-10.0), result.latitudeRadians, 0.0)
        assertTrue(result.horizontalOnly)
        assertTrue(result.heightMeters.isNaN())
        assertCovariance(result, 0.0, 20.0)

        converter.convert(location(), result)

        assertEquals(false, result.horizontalOnly)
        assertEquals(ALTITUDE, result.heightMeters, 0.0)
        assertCovariance(result, VERTICAL_ACCURACY.toDouble() * VERTICAL_ACCURACY)
    }

    @Test
    fun horizontalAccuracyToStandardDeviation_isExpectedValue() {
        val factor = LocationPositionFixConverter.HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION

        assertEquals(1.510, factor, 1e-3)
        assertEquals(sqrt(-2.0 * ln(0.32)), factor, 1e-12)
    }

    @Test
    fun horizontalAccuracyToStandardDeviation_holds68PercentOfCircularNormalErrors() {
        val random = Random(SEED)
        val sigma = 3.7
        val radius = sigma * LocationPositionFixConverter.HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION

        var inside = 0
        for (i in 0 until SAMPLES) {
            val north = sigma * random.nextGaussian()
            val east = sigma * random.nextGaussian()
            if (north * north + east * east <= radius * radius) {
                inside++
            }
        }

        assertEquals(0.68, inside.toDouble() / SAMPLES, 0.01)
    }

    @Test
    fun convert_allocatesNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val converter = LocationPositionFixConverter()
        val result = GlobalPositionFixMeasurement()
        val withHeight = location()
        val horizontalOnly = location(verticalAccuracy = null)
        var usable = true
        val run = {
            for (i in 0 until 5_000) {
                val first = converter.convert(withHeight, result, 1, 1)
                val second = converter.convert(horizontalOnly, result)
                usable = usable && first == LocationFixStatus.USABLE &&
                        second == LocationFixStatus.USABLE
            }
        }
        // warm up, so that the measured windows run compiled code
        repeat(5) { run() }

        val reference = minAllocatedBytes { }
        assertEquals(reference, minAllocatedBytes { run() })
        assertTrue(usable)
    }

    private fun assertHorizontalOnly(location: Location) {
        val result = GlobalPositionFixMeasurement()

        val status = LocationPositionFixConverter().convert(location, result)

        assertEquals(LocationFixStatus.USABLE, status)
        assertTrue(result.horizontalOnly)
        assertTrue(result.heightMeters.isNaN())
        assertCovariance(result, 0.0)
        assertTrue(result.isValid())
    }

    private fun assertCovariance(
        result: GlobalPositionFixMeasurement,
        verticalVariance: Double,
        accuracy: Double = ACCURACY.toDouble()
    ) {
        val sigma = accuracy / LocationPositionFixConverter.HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                val expected = when {
                    i != j -> 0.0
                    i == 2 -> verticalVariance
                    else -> sigma * sigma
                }
                assertEquals(expected, result.covariance.getElementAt(i, j), 1e-12)
            }
        }
    }

    private fun assertNotUsable(expected: LocationFixStatus, location: Location) {
        val converter = LocationPositionFixConverter()
        val result = previousResult(converter)

        assertEquals(expected, converter.convert(location, result, sourceId = 9, profile = 9))

        assertPreviousResult(result)
    }

    private fun previousResult(converter: LocationPositionFixConverter): GlobalPositionFixMeasurement {
        val result = GlobalPositionFixMeasurement()
        converter.convert(location(), result, sourceId = 5, profile = 2)
        return result
    }

    private fun assertPreviousResult(result: GlobalPositionFixMeasurement) {
        assertEquals(TIMESTAMP, result.timestampNs)
        assertEquals(5, result.sourceId)
        assertEquals(2, result.profile)
        assertEquals(false, result.horizontalOnly)
        assertEquals(Math.toRadians(LATITUDE), result.latitudeRadians, 0.0)
        assertEquals(Math.toRadians(LONGITUDE), result.longitudeRadians, 0.0)
        assertEquals(ALTITUDE, result.heightMeters, 0.0)
        assertCovariance(result, VERTICAL_ACCURACY.toDouble() * VERTICAL_ACCURACY)
    }

    private fun location(
        latitude: Double = LATITUDE,
        longitude: Double = LONGITUDE,
        accuracy: Float? = ACCURACY,
        altitude: Double? = ALTITUDE,
        verticalAccuracy: Float? = VERTICAL_ACCURACY,
        timestampNs: Long = TIMESTAMP
    ): Location {
        val location = Location("test")
        location.latitude = latitude
        location.longitude = longitude
        location.elapsedRealtimeNanos = timestampNs
        accuracy?.let { location.accuracy = it }
        altitude?.let { location.altitude = it }
        verticalAccuracy?.let { location.verticalAccuracyMeters = it }
        return location
    }

    private companion object {
        const val LATITUDE = 41.3825
        const val LONGITUDE = 2.1769
        const val ALTITUDE = 62.5
        const val ACCURACY = 4.5f
        const val VERTICAL_ACCURACY = 7.25f
        const val TIMESTAMP = 123_456_789_012L
        const val SAMPLES = 200_000
        const val SEED = 116L
    }
}
