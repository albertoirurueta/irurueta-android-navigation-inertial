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

import android.content.Context
import android.location.Location
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.converters.LocationFixStatus
import com.irurueta.android.navigation.inertial.collectors.converters.LocationPositionFixConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscopeMagnetometer
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import io.mockk.mockk
import org.junit.AfterClass
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.sqrt

/**
 * The outdoor walk of [IndoorOutdoorScenario.outdoor] with its position fixes given to
 * [LocalPoseEstimator] as Android [Location]s, through [LocalPoseEstimator.submitLocationFix],
 * and as the same values in global coordinates, through
 * [LocalPoseEstimator.submitGeodeticPositionFix]: both estimators must have exactly the same
 * state at every sample. One fix in four has no vertical accuracy, so it is horizontal-only.
 */
@RunWith(RobolectricTestRunner::class)
class LocationFixScenariosTest {

    @Test
    fun submitLocationFix_onTheOutdoorWalk_givesTheStateOfTheGeodeticFixes() {
        for (seed in 1L..SEEDS) {
            val data = IndoorOutdoorScenario.outdoor(RATE_HZ, seed)
            val frame = MapFrame(
                yDown = data.floorPlan.frame.yDown,
                floorHeightMeters = data.floorPlan.frame.floorHeightMeters,
                geoReference = data.geoReference
            )
            val fromLocations = estimator(data, frame)
            val fromGeodetic = estimator(data, frame)
            val converter = GeodeticMapConverter(frame)
            val pending = data.outdoorFixes.sortedBy { it.deliveryTimestampNs }

            val expected = DoubleArray(STATE_VALUES)
            val actual = DoubleArray(STATE_VALUES)
            var next = 0
            var horizontalOnly = 0
            for (sample in data.samples) {
                while (next < pending.size &&
                    pending[next].deliveryTimestampNs <= sample.timestampNs
                ) {
                    val withoutVerticalAccuracy = next % HORIZONTAL_ONLY_PERIOD == 0
                    val location = location(converter, pending[next], withoutVerticalAccuracy)
                    assertEquals(
                        LocationFixStatus.USABLE,
                        fromLocations.submitLocationFix(location)
                    )
                    submitGeodetic(fromGeodetic, location)
                    if (withoutVerticalAccuracy) {
                        horizontalOnly++
                    }
                    next++
                }
                val measurement = sample.toSyncedAccelerometerGyroscopeMagnetometer()
                feed(fromGeodetic, measurement)
                feed(fromLocations, measurement)

                readState(fromGeodetic, expected)
                readState(fromLocations, actual)
                assertArrayEquals(expected, actual, 0.0)
            }

            assertTrue("seed $seed: no covariance", expected[NORTH_VARIANCE] > 0.0)
            assertTrue("seed $seed: no horizontal-only fix", horizontalOnly > 0)
            assertTrue("seed $seed: every fix horizontal-only", horizontalOnly < next)
            assertTrue("seed $seed: no fix applied", fromLocations.appliedFixCount > next / 4)
            assertEquals(fromGeodetic.appliedFixCount, fromLocations.appliedFixCount)
        }
    }

    /**
     * Estimator aligned beforehand with the map, fed with the Kalman attitude.
     *
     * @param data run of the outdoor walk.
     * @param frame geo-referenced map frame of the walk.
     * @return a new estimator, which checks that no fix is invalid.
     */
    private fun estimator(
        data: IndoorOutdoorScenario.Data,
        frame: MapFrame
    ): LocalPoseEstimator {
        val start = data.samples.first().truth
        val startMap = data.floorPlan.frame.enuToMap(start.positionEnu)
        val velocity = start.velocityEnu
        val estimator = LocalPoseEstimator(
            mockk<Context>(),
            initialVelocity = NEDVelocity(velocity[1], velocity[0], -velocity[2]),
            attitudeSource = LocalPoseEstimator.AttitudeSource.KALMAN,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        estimator.estimatePositionCovariance = true
        estimator.mapFrame = frame
        val alignment = MapAlignment()
        alignment.set(
            startMap[0], startMap[1], startMap[2], HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
        )
        estimator.mapAlignment = alignment
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            assertTrue(it.status.name, it.status != MeasurementStatus.REJECTED_INVALID)
        }
        return estimator
    }

    /**
     * Location with the position and accuracy of a simulated fix.
     *
     * @param converter converter of the map of the fix.
     * @param fix simulated fix.
     * @param withoutVerticalAccuracy true to leave the vertical accuracy unset.
     * @return a new location.
     */
    private fun location(
        converter: GeodeticMapConverter,
        fix: SimulatedPositionFix,
        withoutVerticalAccuracy: Boolean
    ): Location {
        val position = NEDPosition()
        converter.mapToGeodetic(
            fix.positionMap[0], fix.positionMap[1], fix.positionMap[2], position
        )
        val location = Location("test")
        location.latitude = Math.toDegrees(position.latitude)
        location.longitude = Math.toDegrees(position.longitude)
        location.altitude = position.height
        location.accuracy = (sqrt(fix.covariance[0]) *
                LocationPositionFixConverter.HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION).toFloat()
        if (!withoutVerticalAccuracy) {
            location.verticalAccuracyMeters = sqrt(fix.covariance[8]).toFloat()
        }
        location.elapsedRealtimeNanos = fix.timestampNs
        return location
    }

    /**
     * Submits the values of a location in geodetic coordinates, as a caller would without the
     * adapter.
     *
     * @param estimator estimator that receives the fix.
     * @param location location whose values are submitted.
     */
    private fun submitGeodetic(estimator: LocalPoseEstimator, location: Location) {
        val horizontal = location.accuracy.toDouble() /
                LocationPositionFixConverter.HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION
        val withHeight = location.hasVerticalAccuracy()
        val size = if (withHeight) 3 else 2
        val covariance = Matrix(size, size)
        covariance.setElementAt(0, 0, horizontal * horizontal)
        covariance.setElementAt(1, 1, horizontal * horizontal)
        if (withHeight) {
            val vertical = location.verticalAccuracyMeters.toDouble()
            covariance.setElementAt(2, 2, vertical * vertical)
        }
        assertTrue(
            estimator.submitGeodeticPositionFix(
                location.elapsedRealtimeNanos,
                Math.toRadians(location.latitude),
                Math.toRadians(location.longitude),
                covariance,
                if (withHeight) location.altitude else Double.NaN
            )
        )
    }

    /**
     * Gives a measurement to the collector of the Kalman attitude of an estimator.
     *
     * @param estimator estimator to feed.
     * @param measurement synchronized sensor measurement.
     */
    private fun feed(
        estimator: LocalPoseEstimator,
        measurement: AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
    ) {
        val collector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("fusedCollector"))
        requireNotNull(collector.measurementListener).onMeasurement(collector, measurement)
    }

    /**
     * Reads the position, velocity and position covariance of an estimator.
     *
     * @param estimator estimator to read.
     * @param result receives the 3 position, 3 velocity and 9 covariance values.
     */
    private fun readState(estimator: LocalPoseEstimator, result: DoubleArray) {
        val vector = DoubleArray(3)
        estimator.getMapPosition(vector)
        vector.copyInto(result, 0)
        estimator.getMapVelocity(vector)
        vector.copyInto(result, 3)
        val covariance = PositionCovariance()
        // the covariance is left untouched, so all zero, until the filter has one
        estimator.getPositionCovariance(covariance, PositionFrame.MAP)
        covariance.covariance.copyInto(result, 6)
    }

    private companion object {
        const val RATE_HZ = 200

        const val SEEDS = 3L

        /**
         * One fix in this many has no vertical accuracy. It must not be a multiple of 3: with
         * one fix per second and the default minimum interval only one fix in three is applied.
         */
        const val HORIZONTAL_ONLY_PERIOD = 4

        const val STATE_VALUES = 15

        const val NORTH_VARIANCE = 6

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
