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

import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.sqrt

class SensorStreamSimulatorTest {

    private val g = SensorStreamSimulator.GRAVITY
    private val field = SensorStreamSimulator.defaultField()

    @Test
    fun magnetometerDisturbance_isAddedOnlyBetweenStartAndEnd() {
        val offset = doubleArrayOf(10.0, -20.0, 5.0)
        val errors = ImuErrorModel(
            magnetometerDisturbance = offset,
            magnetometerDisturbanceStartSeconds = 0.5,
            magnetometerDisturbanceEndSeconds = 1.0
        )

        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), 50, errors)

        for ((k, s) in samples.withIndex()) {
            val t = k / 50.0
            val expected = if (t >= 0.5 && t < 1.0) {
                DoubleArray(3) { field[it] + offset[it] }
            } else {
                field
            }
            assertArrayEquals("t=$t", expected, s.magnetometer, 1e-9)
            // the other sensors are untouched
            assertArrayEquals(doubleArrayOf(0.0, 0.0, g), s.accelerometer, 1e-12)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), s.gyroscope, 1e-12)
        }
    }

    @Test
    fun magnetometerDisturbance_whenOff_leavesTheStreamsUnchanged() {
        val reference = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(1.0), 50, ImuErrorModel.TYPICAL_PHONE
        )
        // an offset without a time window is off
        val withOffsetOnly = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(1.0), 50,
            ImuErrorModel(
                magnetometerDisturbance = doubleArrayOf(10.0, 10.0, 10.0),
                magnetometerDisturbanceStartSeconds = 0.5
            )
        )
        for (s in withOffsetOnly) {
            assertArrayEquals(field, s.magnetometer, 1e-9)
        }
        assertEquals(reference.size, withOffsetOnly.size)
    }

    @Test
    fun staticFlat_readsGravityOnZAndFieldInEnu() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)

        assertEquals(51, samples.size)
        for (s in samples) {
            assertArrayEquals(doubleArrayOf(0.0, 0.0, g), s.accelerometer, 1e-12)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), s.gyroscope, 1e-12)
            assertArrayEquals(field, s.magnetometer, 1e-12)
        }
    }

    @Test
    fun uprightPortrait_readsGravityOnY() {
        val s = SensorStreamSimulator.simulate(Trajectories.staticUprightPortrait(1.0), 50)[0]

        assertArrayEquals(doubleArrayOf(0.0, g, 0.0), s.accelerometer, 1e-9)
        // device y points up, device z points north: B = (east, up, -north)
        assertArrayEquals(doubleArrayOf(field[0], field[2], -field[1]), s.magnetometer, 1e-9)
    }

    @Test
    fun yaw90_rotatesHorizontalFieldComponents() {
        val s = SensorStreamSimulator.simulate(Trajectories.staticYaw(90.0, 1.0), 50)[0]

        assertArrayEquals(doubleArrayOf(field[1], -field[0], field[2]), s.magnetometer, 1e-9)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, g), s.accelerometer, 1e-9)
    }

    @Test
    fun rotationAboutAxis_yieldsConstantGyroOnThatAxis() {
        val trajectory = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(0.0, 1.0, 0.0), 0.5, Quaternion(1.0, 0.0, 0.0, 0.0), 2.0
        )
        val samples = SensorStreamSimulator.simulate(trajectory, 200)

        for (s in samples) {
            assertArrayEquals(doubleArrayOf(0.0, 0.5, 0.0), s.gyroscope, 1e-12)
            val norm = sqrt(s.accelerometer.sumOf { it * it })
            assertEquals(g, norm, 1e-9)
        }
    }

    @Test
    fun timestamps_areSpacedByPeriod() {
        for (rate in intArrayOf(50, 200, 500)) {
            val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), rate)
            assertEquals(SensorStreamSimulator.START_TIMESTAMP_NS, samples[0].timestampNs)
            val period = 1_000_000_000L / rate
            for (i in 1 until samples.size) {
                assertEquals(period, samples[i].timestampNs - samples[i - 1].timestampNs)
            }
        }
    }

    @Test
    fun jitter_keepsTimestampsStrictlyIncreasing() {
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(2.0), 500, timestampJitterNs = 400_000
        )

        var someJitter = false
        for (i in 1 until samples.size) {
            assertTrue(samples[i].timestampNs > samples[i - 1].timestampNs)
            if (samples[i].timestampNs - samples[i - 1].timestampNs != 2_000_000L) {
                someJitter = true
            }
        }
        assertTrue(someJitter)
    }

    @Test
    fun sameSeed_givesIdenticalOutput_andDifferentSeedDiffers() {
        val t = Trajectories.staticFlat(1.0)
        val a = SensorStreamSimulator.simulate(t, 50, ImuErrorModel.TYPICAL_PHONE, seed = 5)
        val b = SensorStreamSimulator.simulate(t, 50, ImuErrorModel.TYPICAL_PHONE, seed = 5)
        val c = SensorStreamSimulator.simulate(t, 50, ImuErrorModel.TYPICAL_PHONE, seed = 6)

        for (i in a.indices) {
            assertEquals(a[i].timestampNs, b[i].timestampNs)
            assertArrayEquals(a[i].accelerometer, b[i].accelerometer, 0.0)
            assertArrayEquals(a[i].gyroscope, b[i].gyroscope, 0.0)
            assertArrayEquals(a[i].magnetometer, b[i].magnetometer, 0.0)
        }
        assertNotEquals(a[10].accelerometer[0], c[10].accelerometer[0], 0.0)
    }

    @Test
    fun biasAndNoise_matchModelStatistics() {
        val errors = ImuErrorModel(
            gyroscopeBias = doubleArrayOf(0.01, -0.02, 0.03),
            gyroscopeNoiseStd = 0.005,
            accelerometerBias = doubleArrayOf(0.1, 0.0, -0.1),
            accelerometerNoiseStd = 0.02,
            magnetometerBias = doubleArrayOf(1.0, 1.0, 1.0),
            magnetometerNoiseStd = 0.1
        )
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(100.0), 100, errors)

        val gyroX = samples.map { it.gyroscope[0] }.toDoubleArray()
        assertEquals(0.01, gyroX.average(), 1e-3)
        assertEquals(0.005, Metrics.noiseAtRest(gyroX), 5e-4)
        val accZ = samples.map { it.accelerometer[2] - g }.toDoubleArray()
        assertEquals(-0.1, accZ.average(), 2e-3)
        assertEquals(0.02, Metrics.noiseAtRest(accZ), 2e-3)
        val magX = samples.map { it.magnetometer[0] - field[0] }.toDoubleArray()
        assertEquals(1.0, magX.average(), 0.01)
        assertEquals(0.1, Metrics.noiseAtRest(magX), 0.01)
    }

    @Test
    fun scaleAndCrossCoupling_areApplied() {
        val cc = DoubleArray(9)
        cc[2] = 0.01 // x row, z column
        val errors = ImuErrorModel(
            accelerometerScaleFactor = doubleArrayOf(0.0, 0.0, 0.1),
            accelerometerCrossCoupling = cc
        )
        val s = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50, errors)[0]

        assertArrayEquals(doubleArrayOf(0.01 * g, 0.0, 1.1 * g), s.accelerometer, 1e-9)
    }

    @Test
    fun biasRandomWalk_driftsOverTime() {
        val errors = ImuErrorModel(gyroscopeBiasRandomWalk = 0.01)
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(60.0), 50, errors)

        assertEquals(0.0, samples[0].gyroscope[0], 0.0)
        val maxDrift = samples.maxOf { abs(it.gyroscope[0]) }
        assertTrue(maxDrift > 0.0)
        assertTrue(maxDrift < 0.5)
    }

    @Test
    fun acceleratedTrajectory_addsKinematicAcceleration() {
        val trajectory = Trajectories.slowTranslationAndReturn(1.0, 4.0)
        val samples = SensorStreamSimulator.simulate(trajectory, 50)
        val a = trajectory.accelerationEnu(1.0)

        val s = samples[50]
        assertArrayEquals(doubleArrayOf(a[0], a[1], a[2] + g), s.accelerometer, 1e-9)
    }

    @Test
    fun gravityInDevice_matchesRotation() {
        val q = Trajectories.staticUprightPortrait(1.0).truthAt(0.0).attitude

        assertArrayEquals(
            doubleArrayOf(0.0, g, 0.0), SensorStreamSimulator.gravityInDevice(q), 1e-9
        )
    }

    @Test
    fun invalidArguments_throw() {
        val t = Trajectories.staticFlat(1.0)
        assertThrows(IllegalArgumentException::class.java) {
            SensorStreamSimulator.simulate(t, 0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            SensorStreamSimulator.simulate(t, 50, magneticFieldEnuMicroTesla = DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            SensorStreamSimulator.simulate(t, 50, timestampJitterNs = 10_000_000)
        }
    }

    @Test
    fun stream_invalidArguments_throwBeforeItIsRead() {
        assertThrows(IllegalArgumentException::class.java) {
            SensorStreamSimulator.stream(Trajectories.staticFlat(1.0), 0)
        }
    }

    @Test
    fun errorModel_validatesSizes() {
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(accelerometerBias = DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(gyroscopeScaleFactor = DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(magnetometerCrossCoupling = DoubleArray(3))
        }
        assertThrows(IllegalArgumentException::class.java) {
            ImuErrorModel(gyroscopeNoiseStd = -1.0)
        }
        assertTrue(PI > 0)
    }

    @Test
    fun syncedHelpers_buildMeasurementsInEnuFloats() {
        val s = SensorStreamSimulator.simulate(Trajectories.staticUprightPortrait(1.0), 50)[3]

        val agm = s.toSyncedAccelerometerGyroscopeMagnetometer()
        assertEquals(s.timestampNs, agm.timestamp)
        assertEquals(g.toFloat(), agm.accelerometerMeasurement?.ay ?: 0.0f, 1e-4f)
        assertEquals(s.magnetometer[0].toFloat(), agm.magnetometerMeasurement?.bx ?: 0.0f, 1e-4f)

        val ggm = s.toSyncedGravityGyroscopeMagnetometer()
        assertEquals(s.timestampNs, ggm.timestamp)
        assertEquals(g.toFloat(), ggm.gravityMeasurement?.gy ?: 0.0f, 1e-4f)

        assertEquals(s.timestampNs, s.toSyncedAccelerometerGyroscope().timestamp)
        assertEquals(s.timestampNs, s.toSyncedGravityGyroscope().timestamp)
    }

    @Test
    fun frameWithoutGravity_throwsWhenGravityNeeded() {
        val frame = SensorFrame(
            1L, doubleArrayOf(0.0, 0.0, g), doubleArrayOf(0.0, 0.0, 0.0), field.copyOf()
        )

        assertThrows(IllegalStateException::class.java) { frame.toGravityGyroscope() }
        assertEquals(1L, frame.toAccelerometerGyroscope().timestamp)
    }

    @Test
    fun frameWithBias_buildsUncalibratedMeasurements() {
        val bias = doubleArrayOf(0.1, 0.2, 0.3)
        val frame = SensorFrame(
            1L, doubleArrayOf(0.0, 0.0, g), doubleArrayOf(0.0, 0.0, 0.0), field.copyOf(),
            null, bias, bias, bias
        )

        val m = frame.toAccelerometerGyroscopeMagnetometer()
        assertEquals(0.2f, m.accelerometerMeasurement?.by ?: 0.0f, 1e-6f)
        assertEquals(0.3f, m.gyroscopeMeasurement?.bz ?: 0.0f, 1e-6f)
        assertEquals(0.1f, m.magnetometerMeasurement?.hardIronX ?: 0.0f, 1e-6f)
    }
}
