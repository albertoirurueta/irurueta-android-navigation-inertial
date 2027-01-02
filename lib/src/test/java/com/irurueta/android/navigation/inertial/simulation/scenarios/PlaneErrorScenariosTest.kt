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

package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.estimators.RadiiOfCurvatureEstimator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Locale
import java.util.logging.Logger
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Errors of the plane tangent to the Earth at the origin of a map (#118), analytically and in a
 * noise-free simulated walk with the origin kept.
 *
 * ## Two different position errors
 *
 * - **Conversion**: a point at horizontal distance `d` on the plane is, on the surface, at the
 *   shorter distance `d - d³ / (3R²)` from the origin. It is the error of reading a correct map
 *   position as geodetic coordinates.
 * - **Dead reckoning**: a walker who keeps an azimuth `A` from the **local** north turns, with
 *   respect to the axes of the plane, by the meridian convergence `s sin A tan φ / R` after
 *   walking `s`, which the inertial sensors in this model do not see. Integrated, the position is
 *   off by `s² sin A tan φ / (2R)`, far larger than the conversion error unless the walk is north
 *   or on the equator.
 *
 * The height error `d² / (2R)` and the heading error `d_e tan φ / R` (`d_e` the distance towards
 * east) are the same in both. The figures are logged; they are the source of the table of the
 * documentation.
 */
class PlaneErrorScenariosTest {

    @Test
    fun conversion_atEveryDistanceAndLatitude_agreesWithTheAnalyticErrors() {
        for (latitudeDegrees in LATITUDES_DEGREES) {
            val latitude = Math.toRadians(latitudeDegrees)
            val radii = RadiiOfCurvatureEstimator.estimateRadiiOfCurvatureAndReturnNew(latitude)
            val converter = GeodeticMapConverter(
                MapFrame(geoReference = MapGeoReference.eastNorth(latitude, 0.0, 0.0))
            )
            for (distance in DISTANCES_METERS) {
                // towards north along the meridian (R = R_N), towards east with R = R_E
                for (east in listOf(false, true)) {
                    val radius = if (east) radii.re else radii.rn
                    val measured = measure(converter, latitude, radius, radii.re, distance, east)
                    val d = measured.distance
                    val position = d * d * d / (3.0 * radius * radius)
                    val height = d * d / (2.0 * radius)
                    val heading = if (east) d * tan(latitude) / radius else 0.0
                    log(
                        "conversion lat=%.0f %s d=%.0f m: position analytic %.4g m, measured " +
                                "%.4g m; height analytic %.4g m, measured %.4g m; heading " +
                                "analytic %.4g deg, measured %.4g deg",
                        latitudeDegrees, if (east) "east" else "north", d, position,
                        measured.positionError, height, measured.heightError,
                        Math.toDegrees(heading), Math.toDegrees(measured.headingError)
                    )
                    assertEquals(distance, d, 1e-3)
                    assertEquals(
                        position, measured.positionError,
                        RELATIVE_TOLERANCE * position + ROUNDING_METERS
                    )
                    assertEquals(
                        height, measured.heightError,
                        RELATIVE_TOLERANCE * height + ROUNDING_METERS
                    )
                    assertEquals(
                        heading, measured.headingError,
                        RELATIVE_TOLERANCE * heading + ROUNDING_RADIANS
                    )
                }
            }
        }
    }

    @Test
    fun walk_withoutNoiseAndOriginKept_errorsAgreeWithTheAnalyticOnes() {
        for (latitudeDegrees in LATITUDES_DEGREES) {
            for (azimuthDegrees in AZIMUTHS_DEGREES) {
                simulate(latitudeDegrees, azimuthDegrees)
            }
        }
    }

    /**
     * Measures the errors of the plane at one point of the surface with the forward conversions of
     * the converter only, which are exact to the rounding of ECEF coordinates.
     *
     * @param converter converter of an east-north map with its origin at height 0.
     * @param latitude latitude of the origin, in radians.
     * @param radius radius of curvature in the direction of the point, in meters.
     * @param transverseRadius transverse radius of curvature, in meters.
     * @param target horizontal map distance of the point, in meters.
     * @param east whether the point is towards east, otherwise towards north.
     * @return the measured errors.
     */
    private fun measure(
        converter: GeodeticMapConverter,
        latitude: Double,
        radius: Double,
        transverseRadius: Double,
        target: Double,
        east: Boolean
    ): PlaneError {
        val map = DoubleArray(3)
        var arc = target
        var pointLatitude = latitude
        var longitude = 0.0
        var height = 0.0
        repeat(ITERATIONS) {
            pointLatitude = if (east) latitude else latitude + arc / radius
            longitude = if (east) arc / (transverseRadius * cos(latitude)) else 0.0
            // the point of the normal of (latitude, longitude) that lies on the plane
            height = 0.0
            repeat(ITERATIONS) {
                converter.geodeticToMap(pointLatitude, longitude, height, map)
                height -= map[2]
            }
            converter.geodeticToMap(pointLatitude, longitude, height, map)
            arc *= target / hypot(map[0], map[1])
        }
        val distance = hypot(map[0], map[1])

        // arc of the surface under the point, from its chord
        val origin = ECEFPosition()
        val surface = ECEFPosition()
        converter.geodeticToEcef(latitude, 0.0, 0.0, origin)
        converter.geodeticToEcef(pointLatitude, longitude, 0.0, surface)
        val dx = surface.x - origin.x
        val dy = surface.y - origin.y
        val dz = surface.z - origin.z
        val chord = sqrt(dx * dx + dy * dy + dz * dz)
        val surfaceArc = 2.0 * radius * asin(chord / (2.0 * radius))

        // direction of the north of the map in the local level of the point
        val velocity = DoubleArray(3)
        converter.mapToEcefVelocity(0.0, 1.0, 0.0, velocity)
        val ned = toNed(velocity, pointLatitude, longitude)

        return PlaneError(
            distance, distance - surfaceArc, height, abs(atan2(ned[1], ned[0]))
        )
    }

    /**
     * Walks [LongWalkScenario] without noise, fixes or filter, on a map of the caller with its
     * origin at the start, and compares it with the truth at [WALK_DISTANCES_METERS].
     *
     * @param latitudeDegrees latitude of the start, in degrees.
     * @param azimuthDegrees azimuth of the walk from local north, in degrees.
     */
    private fun simulate(latitudeDegrees: Double, azimuthDegrees: Double) {
        val data = LongWalkScenario.create(
            latitudeDegrees = latitudeDegrees,
            azimuthDegrees = azimuthDegrees,
            errors = ImuErrorModel.NONE
        )
        val truth = data.truth
        val processor = LocalPoseProcessor(externalSettings = ExternalMeasurementSettings())
        val start = truth.trajectory.truthAt(0.0).positionEnu
        // the map starts where the device does: the walk holds it above the ground
        val geoReference = MapGeoReference.eastNorth(
            truth.originLatitudeRadians,
            truth.originLongitudeRadians,
            truth.originHeightMeters + start[2]
        )
        processor.mapFrame = MapFrame(geoReference = geoReference)
        geoReference.trueNorthAlignment(processor.mapAlignment)
        val converter = GeodeticMapConverter(processor.mapFrame)
        val latitude = truth.originLatitudeRadians
        val azimuth = Math.toRadians(azimuthDegrees)
        val radii = RadiiOfCurvatureEstimator.estimateRadiiOfCurvatureAndReturnNew(latitude)
        val radius = 1.0 / (cos(azimuth) * cos(azimuth) / radii.rn +
                sin(azimuth) * sin(azimuth) / radii.re)

        val attitude = Quaternion()
        val position = GlobalPosition()
        val truthPosition = ECEFPosition()
        val geodetic = NEDPosition()
        val map = DoubleArray(3)
        val velocity = DoubleArray(3)
        var next = 0
        for (sample in data.samples) {
            ENUtoNEDConverter.convert(sample.truth.attitude, attitude)
            val synced = sample.toSyncedAccelerometerGyroscope()
            processor.process(
                attitude,
                checkNotNull(synced.accelerometerMeasurement),
                checkNotNull(synced.gyroscopeMeasurement),
                sample.timestampNs
            )
            val time = data.secondsOf(sample.timestampNs)
            val flat = sample.truth.positionEnu
            val walked = hypot(flat[0] - start[0], flat[1] - start[1])
            // the walk ends a few centimetres around its length
            if (walked < WALK_DISTANCES_METERS[next] - END_MARGIN_METERS) continue

            assertEquals(GlobalPositionStatus.AVAILABLE, processor.getGlobalPosition(position))
            truth.ecefAt(time, truthPosition)
            truth.geodeticAt(time, geodetic)
            val error = toNed(
                doubleArrayOf(
                    position.x - truthPosition.x,
                    position.y - truthPosition.y,
                    position.z - truthPosition.z
                ),
                geodetic.latitude,
                geodetic.longitude
            )
            // numerical error of the integration, against the flat trajectory
            processor.getMapPosition(map)
            val integration = hypot(
                map[0] - (flat[0] - start[0]),
                map[1] - (flat[1] - start[1])
            )
            val verticalIntegration = map[2] - (flat[2] - start[2])

            processor.getMapVelocity(velocity)
            converter.mapToEcefVelocity(velocity[0], velocity[1], velocity[2], velocity)
            val estimated = toNed(velocity, geodetic.latitude, geodetic.longitude)
            val actual = truth.velocityNedAt(time)
            val heading = atan2(estimated[1], estimated[0]) - atan2(actual[1], actual[0])

            val horizontal = hypot(error[0], error[1])
            val expectedHorizontal = walked * walked * abs(sin(azimuth)) * tan(latitude) /
                    (2.0 * radii.re) + if (abs(sin(azimuth)) * tan(latitude) == 0.0) {
                walked * walked * walked / (3.0 * radius * radius)
            } else {
                0.0
            }
            val expectedHeight = walked * walked / (2.0 * radius)
            val expectedHeading = walked * sin(azimuth) * tan(latitude) / radii.re
            log(
                "walk lat=%.0f azimuth=%.0f d=%.0f m: horizontal expected %.4f m, simulated " +
                        "%.4f m; height expected %.4f m, simulated %.4f m (%.4f m with the vertical " +
                        "integration error); heading expected " +
                        "%.5f deg, simulated %.5f deg; integration %.4f m horizontal, %.4f m " +
                        "vertical",
                latitudeDegrees, azimuthDegrees, walked, expectedHorizontal, horizontal,
                expectedHeight, -error[2] - verticalIntegration, -error[2],
                Math.toDegrees(expectedHeading),
                Math.toDegrees(abs(heading)), integration, verticalIntegration
            )
            assertTrue(integration < INTEGRATION_TOLERANCE_METERS)
            assertTrue(abs(verticalIntegration) < INTEGRATION_TOLERANCE_METERS)
            assertEquals(
                expectedHorizontal, horizontal,
                WALK_RELATIVE_TOLERANCE * expectedHorizontal + integration +
                        ROUNDING_WALK_METERS
            )
            assertEquals(
                expectedHeight, -error[2] - verticalIntegration,
                WALK_RELATIVE_TOLERANCE * expectedHeight + ROUNDING_WALK_METERS
            )
            assertEquals(
                abs(expectedHeading), abs(heading),
                WALK_RELATIVE_TOLERANCE * abs(expectedHeading) + ROUNDING_WALK_RADIANS
            )
            next++
            if (next == WALK_DISTANCES_METERS.size) break
        }
        assertEquals(WALK_DISTANCES_METERS.size, next)
    }

    /**
     * Resolves an ECEF vector along the local north, east and down axes of a point.
     *
     * @param vector ECEF components.
     * @param latitude latitude of the point, in radians.
     * @param longitude longitude of the point, in radians.
     * @return new array `[north, east, down]`.
     */
    private fun toNed(vector: DoubleArray, latitude: Double, longitude: Double): DoubleArray {
        val rotation = CoordinateTransformation.ecefToNedMatrix(latitude, longitude)
        return DoubleArray(3) { row ->
            (0 until 3).sumOf { column -> rotation.getElementAt(row, column) * vector[column] }
        }
    }

    /**
     * Logs a formatted line.
     *
     * @param format format.
     * @param args arguments.
     */
    private fun log(format: String, vararg args: Any) {
        LOGGER.info(String.format(Locale.ROOT, format, *args))
    }

    /**
     * Errors of the plane at one point.
     *
     * @property distance horizontal map distance from the origin, in meters.
     * @property positionError map distance minus the arc of the surface, in meters.
     * @property heightError height of the plane above the surface, in meters.
     * @property headingError angle between the north of the map and that of the point, in radians.
     */
    private class PlaneError(
        val distance: Double,
        val positionError: Double,
        val heightError: Double,
        val headingError: Double
    )

    /** Constants of the tests. */
    private companion object {
        /** Logger of the figures. */
        val LOGGER: Logger = Logger.getLogger(PlaneErrorScenariosTest::class.java.name)
        /** Latitudes of the figures, in degrees. */
        val LATITUDES_DEGREES = doubleArrayOf(0.0, 45.0, 80.0)
        /** Azimuths of the walks, in degrees. */
        val AZIMUTHS_DEGREES = doubleArrayOf(0.0, 45.0, 90.0)
        /** Distances of the conversion figures, in meters. */
        val DISTANCES_METERS =
            doubleArrayOf(100.0, 500.0, 1000.0, 2000.0, 5000.0, 10000.0, 20000.0)
        /** Distances of the walked figures, in meters. */
        val WALK_DISTANCES_METERS = doubleArrayOf(100.0, 500.0, 1000.0, 2000.0, 5000.0)

        /** Iterations that place a point on the plane at a distance. */
        const val ITERATIONS = 4

        /** Relative agreement of the analytic approximations with the converter. */
        const val RELATIVE_TOLERANCE = 0.01

        /** Rounding of distances computed from ECEF coordinates, in meters. */
        const val ROUNDING_METERS = 5.0e-9

        /** Rounding of the angles, in radians. */
        const val ROUNDING_RADIANS = 1.0e-12

        /** Relative agreement of the simulated walk with the analytic errors. */
        const val WALK_RELATIVE_TOLERANCE = 0.02

        /** Rounding and inversion errors of the walk, in meters. */
        const val ROUNDING_WALK_METERS = 1.0e-3

        /** Rounding of the simulated heading, in radians. */
        const val ROUNDING_WALK_RADIANS = 1.0e-6

        /** Bound of the numerical error of the integration, in meters. */
        const val INTEGRATION_TOLERANCE_METERS = 0.1

        /** Margin before the last distance of the walk, in meters. */
        const val END_MARGIN_METERS = 0.5
    }
}
