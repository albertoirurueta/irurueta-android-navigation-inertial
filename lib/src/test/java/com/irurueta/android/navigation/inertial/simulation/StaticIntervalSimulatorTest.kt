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

import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.geometry.Quaternion
import org.junit.AfterClass
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class StaticIntervalSimulatorTest {

    private val g = SensorStreamSimulator.GRAVITY

    @Test
    fun defaultPoses_startWithTheSixFacesAndAreDistinct() {
        val poses = StaticIntervalSimulator.defaultPoses()

        assertEquals(StaticIntervalSimulator.DEFAULT_POSE_COUNT, poses.size)
        val faces = arrayOf(
            doubleArrayOf(0.0, 0.0, 1.0), doubleArrayOf(0.0, 0.0, -1.0),
            doubleArrayOf(1.0, 0.0, 0.0), doubleArrayOf(-1.0, 0.0, 0.0),
            doubleArrayOf(0.0, 1.0, 0.0), doubleArrayOf(0.0, -1.0, 0.0)
        )
        for (i in faces.indices) {
            val reading = SensorStreamSimulator.gravityInDevice(poses[i])
            assertArrayEquals(faces.get(i).map { it * g }.toDoubleArray(), reading, 1e-9)
        }
        for (i in poses.indices) {
            for (j in i + 1 until poses.size) {
                assertTrue(
                    "poses $i and $j coincide",
                    StaticIntervalSimulator.rotationAngle(poses[i], poses[j]) > 0.05
                )
            }
        }
        for (pose in poses) {
            assertEquals(1.0, sqrt(pose.a * pose.a + pose.b * pose.b + pose.c * pose.c + pose.d * pose.d), 1e-12)
        }
    }

    @Test
    fun defaultPoses_withLessThanSix_throws() {
        assertThrows(IllegalArgumentException::class.java) { StaticIntervalSimulator.defaultPoses(5) }
        assertEquals(6, StaticIntervalSimulator.defaultPoses(6).size)
        assertEquals(30, StaticIntervalSimulator.defaultPoses(30).size)
    }

    @Test
    fun poseFromUp_seesUpAlongRequestedDirectionAndIsRightHanded() {
        val up = doubleArrayOf(1.0, -2.0, 0.5)
        val norm = sqrt(1.0 + 4.0 + 0.25)
        val q = StaticIntervalSimulator.poseFromUp(up, 0.7)

        val upInDevice = SensorStreamSimulator.rotateToDevice(q, doubleArrayOf(0.0, 0.0, 1.0))
        assertArrayEquals(doubleArrayOf(1.0 / norm, -2.0 / norm, 0.5 / norm), upInDevice, 1e-12)

        // east x north = up, expressed in the device frame
        val east = SensorStreamSimulator.rotateToDevice(q, doubleArrayOf(1.0, 0.0, 0.0))
        val north = SensorStreamSimulator.rotateToDevice(q, doubleArrayOf(0.0, 1.0, 0.0))
        val cross = doubleArrayOf(
            east[1] * north[2] - east[2] * north[1],
            east[2] * north[0] - east[0] * north[2],
            east[0] * north[1] - east[1] * north[0]
        )
        assertArrayEquals(upInDevice, cross, 1e-12)
    }

    @Test
    fun poseFromUp_headingChangesTheHorizontalFieldInTheDevice() {
        val up = doubleArrayOf(0.0, 0.0, 1.0)
        val field = SensorStreamSimulator.defaultField()

        val a = SensorStreamSimulator.rotateToDevice(StaticIntervalSimulator.poseFromUp(up, 0.0), field)
        val b = SensorStreamSimulator.rotateToDevice(StaticIntervalSimulator.poseFromUp(up, 1.0), field)

        // same vertical component, different horizontal direction
        assertEquals(a[2], b[2], 1e-12)
        assertNotEquals(a[0], b[0], 1e-3)
    }

    @Test
    fun trajectory_withLessThanTwoPoses_orNonPositiveDurations_throws() {
        val poses = StaticIntervalSimulator.defaultPoses()
        assertThrows(IllegalArgumentException::class.java) {
            StaticIntervalSimulator.trajectory(poses.subList(0, 1))
        }
        assertThrows(IllegalArgumentException::class.java) {
            StaticIntervalSimulator.trajectory(poses, staticSeconds = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            StaticIntervalSimulator.trajectory(poses, dynamicSeconds = -1.0)
        }
    }

    @Test
    fun trajectory_isStaticAtEachPoseAndContinuousAcrossRotations() {
        val poses = StaticIntervalSimulator.defaultPoses(8)
        val trajectory = StaticIntervalSimulator.trajectory(poses, 2.0, 1.0, 5.0)

        assertEquals(5.0 + 7 * (2.0 + 1.0), trajectory.durationSeconds, 1e-12)
        assertEquals(5.0, trajectory.staticInterval(0).endInclusive, 1e-12)
        assertEquals(6.0, trajectory.staticInterval(1).start, 1e-12)
        assertEquals(8.0, trajectory.staticInterval(1).endInclusive, 1e-12)
        for (i in poses.indices) {
            val interval = trajectory.staticInterval(i)
            for (t in doubleArrayOf(interval.start, (interval.start + interval.endInclusive) / 2.0)) {
                val q = trajectory.truthAt(t).attitude
                assertEquals(0.0, StaticIntervalSimulator.rotationAngle(poses[i], q), 1e-6)
                assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), trajectory.angularRateDevice(t), 1e-12)
            }
        }
        for (i in 0 until poses.size - 1) {
            val dynamic = trajectory.dynamicInterval(i)
            // the rotation starts at pose i and ends at pose i + 1
            assertEquals(
                0.0,
                StaticIntervalSimulator.rotationAngle(poses[i], trajectory.truthAt(dynamic.start).attitude),
                1e-6
            )
            assertEquals(
                0.0,
                StaticIntervalSimulator.rotationAngle(
                    poses[i + 1], trajectory.truthAt(dynamic.endInclusive).attitude
                ),
                1e-6
            )
            // it moves in between
            val middle = (dynamic.start + dynamic.endInclusive) / 2.0
            assertTrue(trajectory.angularRateDevice(middle).any { abs(it) > 0.1 })
        }
        assertEquals(
            0.0,
            StaticIntervalSimulator.rotationAngle(
                poses.last(), trajectory.truthAt(trajectory.durationSeconds).attitude
            ),
            1e-6
        )
    }

    @Test
    fun trajectory_angularRateMatchesTheDerivativeOfTheAttitude() {
        val poses = StaticIntervalSimulator.defaultPoses(8)
        val trajectory = StaticIntervalSimulator.trajectory(poses, 2.0, 1.5)
        val h = 1e-5

        for (i in 0 until poses.size - 1) {
            val interval = trajectory.dynamicInterval(i)
            for (fraction in doubleArrayOf(0.2, 0.5, 0.8)) {
                val t = interval.start + fraction * trajectory.dynamicSeconds
                val q0 = trajectory.truthAt(t).attitude
                val q1 = trajectory.truthAt(t + h).attitude
                val rate = trajectory.angularRateDevice(t + h / 2.0)
                val speed = sqrt(rate[0] * rate[0] + rate[1] * rate[1] + rate[2] * rate[2])
                val angle = StaticIntervalSimulator.rotationAngle(q0, q1)
                assertEquals(speed * h, angle, 1e-7)
            }
        }
    }

    @Test
    fun gyroscopeIntegrationOfADynamicPeriodReachesTheNextPose() {
        val simulation = StaticIntervalSimulator.simulate(
            500, ImuErrorModel.NONE, StaticIntervalSimulator.defaultPoses(8), 1.0, 1.5, 2.0
        )
        val trajectory = simulation.trajectory
        val dt = 1.0 / 500
        var q = simulation.trajectory.poses[0]
        val samples = simulation.samples
        // integrate the whole session as a body-frame rotation: q = q ⊗ exp(w dt) (Groves 5.7)
        for (k in 0 until samples.size - 1) {
            val w = samples[k].gyroscope
            val angle = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) * dt
            if (angle > 0.0) {
                val s = sin(angle / 2.0) / (angle / dt)
                val dq = Quaternion(cos(angle / 2.0), w[0] * s, w[1] * s, w[2] * s)
                val product = Quaternion()
                Quaternion.product(q, dq, product)
                product.normalize()
                q = product
            }
        }

        assertEquals(
            0.0,
            StaticIntervalSimulator.rotationAngle(trajectory.poses.last(), q),
            2e-3
        )
    }

    @Test
    fun simulate_producesTimedSamplesAtEachRate() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val simulation = StaticIntervalSimulator.simulate(
                rate, ImuErrorModel.NONE, StaticIntervalSimulator.defaultPoses(6), 1.0, 0.5, 2.0
            )

            val duration = 2.0 + 5 * (1.0 + 0.5)
            assertEquals((duration * rate).toInt() + 1, simulation.samples.size)
            assertEquals(6, simulation.staticIntervalCount)
            assertEquals(5, simulation.dynamicIntervalCount)
            assertEquals(rate, simulation.sampleRateHz)
            assertEquals(SensorStreamSimulator.START_TIMESTAMP_NS, simulation.samples[0].timestampNs)
            val period = 1.0e9 / rate
            assertEquals(
                period, (simulation.samples[1].timestampNs - simulation.samples[0].timestampNs).toDouble(), 1.0
            )
        }
    }

    @Test
    fun simulate_staticSamplesReadGravityAndDynamicSamplesRotate() {
        val simulation = StaticIntervalSimulator.simulate(
            200, ImuErrorModel.NONE, StaticIntervalSimulator.defaultPoses(8), 1.0, 1.0
        )
        val trajectory = simulation.trajectory

        for ((k, sample) in simulation.samples.withIndex()) {
            val t = k / 200.0
            val norm = sqrt(
                sample.accelerometer[0] * sample.accelerometer[0] +
                        sample.accelerometer[1] * sample.accelerometer[1] +
                        sample.accelerometer[2] * sample.accelerometer[2]
            )
            // no translation: specific force is always gravity, whatever the orientation
            assertEquals(g, norm, 1e-9)
            val moving = (0 until 7).any { t >= trajectory.dynamicInterval(it).start && t <= trajectory.dynamicInterval(it).endInclusive }
            val speed = sqrt(
                sample.gyroscope[0] * sample.gyroscope[0] + sample.gyroscope[1] * sample.gyroscope[1] +
                        sample.gyroscope[2] * sample.gyroscope[2]
            )
            if (!moving) {
                assertEquals(0.0, speed, 1e-12)
            }
        }
    }

    @Test
    fun simulate_appliesErrorModelDeterministically() {
        val a = StaticIntervalSimulator.simulate(
            50, ImuErrorModel.TYPICAL_PHONE, StaticIntervalSimulator.defaultPoses(6), 1.0, 0.5, seed = 7
        )
        val b = StaticIntervalSimulator.simulate(
            50, ImuErrorModel.TYPICAL_PHONE, StaticIntervalSimulator.defaultPoses(6), 1.0, 0.5, seed = 7
        )
        val c = StaticIntervalSimulator.simulate(
            50, ImuErrorModel.TYPICAL_PHONE, StaticIntervalSimulator.defaultPoses(6), 1.0, 0.5, seed = 8
        )
        val ideal = StaticIntervalSimulator.simulate(
            50, ImuErrorModel.NONE, StaticIntervalSimulator.defaultPoses(6), 1.0, 0.5
        )

        assertArrayEquals(a.samples[10].accelerometer, b.samples[10].accelerometer, 0.0)
        assertTrue(a.samples[10].accelerometer.contentEquals(c.samples[10].accelerometer).not())
        // the bias shows on the static gyroscope
        assertEquals(
            ImuErrorModel.TYPICAL_PHONE.gyroscopeBias[0],
            a.samples.take(50).map { it.gyroscope[0] }.average(),
            5e-4
        )
        assertEquals(0.0, ideal.samples[10].gyroscope[0], 0.0)
    }

    companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
