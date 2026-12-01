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
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunResult
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.TruthState
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Ground-truth scenarios of [ComplementaryAttitudeProcessor], one per item of the audit of issue
 * #14 that the filter fixes, plus the noise and lag metrics against a measurement-only reference.
 *
 * Items: 1 (gyroscope increment on the wrong side, visible when the heading is not zero), 3 (Euler
 * singularity with the phone upright), 4 (dead zone for disagreements between the gyroscope and the
 * accelerometer of 63 to 99 degrees), 6 (free fall and magnetic spikes), 7 (reset).
 */
@RunWith(RobolectricTestRunner::class)
class ComplementaryScenariosTest {

    private val xAxis = doubleArrayOf(1.0, 0.0, 0.0)
    private val yAxis = doubleArrayOf(0.0, 1.0, 0.0)

    private fun assertMaxBelow(label: String, result: AttitudeRunResult, limitDeg: Double) {
        assertTrue("$label: no estimate", result.size > 0)
        val maxDeg = Math.toDegrees(result.max())
        assertTrue("$label: max error $maxDeg deg >= $limitDeg deg", maxDeg < limitDeg)
    }

    /**
     * Appends [next] after [previous], shifting its timestamps so they continue the stream.
     */
    private fun concat(
        previous: List<SimulatedSample>,
        next: List<SimulatedSample>
    ): List<SimulatedSample> {
        val period = previous[1].timestampNs - previous[0].timestampNs
        val shift = previous.last().timestampNs + period - next.first().timestampNs
        return previous + next.map { it.copy(timestampNs = it.timestampNs + shift) }
    }

    // item 1

    @Test
    fun item1_bodyAxisTurnFromYaw90AndUprightStarts_trackTruth() {
        val starts = mapOf(
            "yaw90" to ScenarioSupport.axisAngle(doubleArrayOf(0.0, 0.0, 1.0), Math.PI / 2.0),
            "upright" to Trajectories.staticUprightPortrait(1.0).truthAt(0.0).attitude,
            "distinct" to ScenarioSupport.distinctStart()
        )
        for ((name, start) in starts) {
            for (mode in ComplementaryAttitudeProcessor.Mode.values()) {
                for (rate in ScenarioSupport.RATES_HZ) {
                    // 30 degrees about the body x axis in one second
                    val trajectory = Trajectories.rotationAboutBodyAxis(
                        xAxis, Math.toRadians(30.0), start, 1.0
                    )
                    val samples = SensorStreamSimulator.simulate(trajectory, rate)
                    val result = AttitudeRunner.run(samples, AttitudeRunner.complementary(mode))
                    ScenarioSupport.report("item1-$name", rate, "complementary$mode", result)
                    assertMaxBelow("item1 $name $mode $rate Hz", result, 2.0)
                }
            }
        }
    }

    // item 3

    @Test
    fun item3_uprightPhone_hasNoEulerSingularity() {
        val upright = Trajectories.staticUprightPortrait(1.0).truthAt(0.0).attitude
        for (mode in ComplementaryAttitudeProcessor.Mode.values()) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (axis in listOf(xAxis, yAxis, doubleArrayOf(0.0, 0.0, 1.0))) {
                    val trajectory = Trajectories.rotationAboutBodyAxis(
                        axis, Math.toRadians(45.0), upright, 3.0
                    )
                    val samples = SensorStreamSimulator.simulate(trajectory, rate)
                    val result = AttitudeRunner.run(samples, AttitudeRunner.complementary(mode))
                    assertTrue("item3 $mode $rate Hz produced NaN", result.errorsRad.all { it.isFinite() })
                    assertMaxBelow("item3 $mode $rate Hz", result, 2.0)
                }
            }
        }
    }

    // item 4

    @Test
    fun item4_disagreementBetweenGyroscopeAndGravity_isCorrectedNotIgnored() {
        for (disagreementDeg in listOf(30.0, 63.0, 80.0, 99.0, 150.0)) {
            for (rate in intArrayOf(50, 200)) {
                // the gyroscope reports no rotation while the device is actually turned
                val flat = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), rate)
                val turned = SensorStreamSimulator.simulate(
                    Trajectories.staticAt(
                        ScenarioSupport.axisAngle(xAxis, Math.toRadians(disagreementDeg)), 40.0
                    ),
                    rate
                )
                val samples = concat(flat, turned)
                val result = AttitudeRunner.run(samples, AttitudeRunner.complementary())

                val tail = result.errorsRad.takeLast(rate)
                val finalDeg = Math.toDegrees(tail.max())
                ScenarioSupport.report("item4-$disagreementDeg", rate, "complementary", result)
                assertTrue(
                    "item4 $disagreementDeg deg $rate Hz: final error $finalDeg deg",
                    finalDeg < 2.0
                )
                assertTrue(result.errorsRad.all { it.isFinite() })
            }
        }
    }

    // item 6

    @Test
    fun item6_freeFall_holdsAttitudeWithoutNaN() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val flat = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), rate)
            val fall = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.5), rate).map {
                it.copy(accelerometer = DoubleArray(3), gravity = DoubleArray(3))
            }
            val after = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), rate)
            val samples = concat(concat(flat, fall), after)

            val result = AttitudeRunner.run(samples, AttitudeRunner.complementary())

            assertTrue("free fall $rate Hz produced NaN", result.errorsRad.all { it.isFinite() })
            assertMaxBelow("free fall $rate Hz", result, 0.01)
            // samples in free fall have no valid specific force direction, so they are skipped
            assertTrue(result.size < samples.size)
        }
    }

    @Test
    fun item6_magnetometerSpike_isIgnored() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val trajectory = Trajectories.staticFlat(5.0)
            val samples = SensorStreamSimulator.simulate(trajectory, rate).mapIndexed { i, s ->
                if (i in 2 * rate until 3 * rate) {
                    s.copy(magnetometer = doubleArrayOf(150.0, -100.0, 200.0))
                } else {
                    s
                }
            }

            val result = AttitudeRunner.run(samples, AttitudeRunner.complementary())

            assertMaxBelow("magnetometer spike $rate Hz", result, 0.01)
        }
    }

    // item 7

    @Test
    fun item7_reset_reconvergesToNewAttitude() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val processor = ComplementaryAttitudeProcessor()
            val adapter = AttitudeRunner.complementary(processor = processor)
            val first = AttitudeRunner.run(
                SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), rate), adapter
            )
            assertMaxBelow("before reset $rate Hz", first, 0.01)

            processor.reset()
            val turned = Trajectories.staticAt(ScenarioSupport.distinctStart(), 2.0)
            val second = AttitudeRunner.run(
                SensorStreamSimulator.simulate(turned, rate), adapter
            )

            assertMaxBelow("after reset $rate Hz", second, 0.01)
            assertEquals(
                "estimate right after reset", 0.0, Math.toDegrees(second.errorsRad.first()), 0.01
            )
        }
    }

    // metrics (Task 5.2)

    /**
     * At-rest noise with typical phone errors is compared with a measurement-only absolute
     * reference built from the same stream (`GeomagneticAttitudeProcessor`: gravity and
     * magnetometer, no gyroscope, with its own low-pass filters). The Android rotation vector is
     * not available in simulation; the device comparison is documented in the Antora page.
     */
    @Test
    fun noiseAtRest_isNoWorseThanMeasurementOnlyReference() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(20.0), rate, ImuErrorModel.TYPICAL_PHONE
            )
            val reference = AttitudeRunner.run(samples, AttitudeRunner.geomagnetic())
            val result = AttitudeRunner.run(samples, AttitudeRunner.complementary())
            ScenarioSupport.report("noiseAtRest", rate, "geomagneticReference", reference)
            ScenarioSupport.report("noiseAtRest", rate, "complementary", result)

            // at rest both filters reach the floor set by the random walk of the sensor biases
            // (about 0.1 deg), so equal noise is allowed within 10 %
            assertTrue(
                "noise at $rate Hz: ${result.restNoise()} rad > reference ${reference.restNoise()} rad",
                result.restNoise() <= 1.1 * reference.restNoise()
            )
        }
    }

    /**
     * A step of 30 degrees about the body x axis in 0.25 s. Lag is the time between the truth and
     * the estimate reaching 90 % of the step.
     */
    @Test
    fun stepRotationLag_isWithinReferenceLag() {
        val stepDeg = 30.0
        val trajectory = StepTrajectory(Math.toRadians(stepDeg), STEP_START, STEP_DURATION)
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(trajectory, rate)
            val reference = AttitudeRunner.run(samples, AttitudeRunner.geomagnetic())
            val result = AttitudeRunner.run(samples, AttitudeRunner.complementary())

            val referenceLag = lagSeconds(reference, stepDeg)
            val lag = lagSeconds(result, stepDeg)
            val period = 1.0 / rate
            println(
                "SCENARIO|stepLag|%d Hz|complementary=%.4f s|reference=%.4f s".format(
                    rate, lag, referenceLag
                )
            )
            assertTrue("step lag $lag s at $rate Hz", lag <= 1.5 * referenceLag + period)
            assertMaxBelow("step $rate Hz", result, 2.0)
        }
    }

    private fun lagSeconds(result: AttitudeRunResult, stepDeg: Double): Double {
        val target = Math.toRadians(0.9 * stepDeg)
        var startIndex = 0
        while (result.timestampsNs[startIndex] < result.timestampsNs[0] + 500_000_000L) {
            startIndex++
        }
        val estimatedStart = result.estimated[startIndex]
        val truthStart = result.truth[startIndex]
        var estimatedTime = Double.NaN
        var truthTime = Double.NaN
        for (i in startIndex until result.size) {
            if (truthTime.isNaN() &&
                Metrics.attitudeErrorRad(result.truth[i], truthStart) >= target
            ) {
                truthTime = result.timestampsNs[i] * 1e-9
            }
            if (estimatedTime.isNaN() &&
                Metrics.attitudeErrorRad(result.estimated[i], estimatedStart) >= target
            ) {
                estimatedTime = result.timestampsNs[i] * 1e-9
            }
        }
        assertTrue("step not reached", !truthTime.isNaN() && !estimatedTime.isNaN())
        return estimatedTime - truthTime
    }

    /**
     * Rotation about the body x axis at a constant rate during [duration] seconds from [start]
     * until [angle] radians are reached, static otherwise.
     */
    private class StepTrajectory(
        private val angle: Double,
        private val start: Double,
        private val duration: Double
    ) : Trajectory {
        override val durationSeconds = 4.0

        private val rate = angle / duration

        override fun truthAt(t: Double): TruthState {
            val travelled = (t - start).coerceIn(0.0, duration) * rate
            val q: Quaternion = ScenarioSupport.axisAngle(doubleArrayOf(1.0, 0.0, 0.0), travelled)
            return TruthState(q, DoubleArray(3), DoubleArray(3))
        }

        override fun angularRateDevice(t: Double) =
            if (t >= start && t < start + duration) doubleArrayOf(rate, 0.0, 0.0) else DoubleArray(3)

        override fun accelerationEnu(t: Double) = DoubleArray(3)
    }

    // realistic input

    @Test
    fun typicalPhoneErrors_staticAndTremor_staysWithinErrorModelBounds() {
        val trajectories = mapOf(
            "typicalStatic" to Trajectories.staticFlat(20.0),
            "typicalTremor" to Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 20.0)
        )
        for ((scenario, trajectory) in trajectories) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (mode in ComplementaryAttitudeProcessor.Mode.values()) {
                    val samples = SensorStreamSimulator.simulate(
                        trajectory, rate, ImuErrorModel.TYPICAL_PHONE
                    )
                    val result = AttitudeRunner.run(samples, AttitudeRunner.complementary(mode))
                    ScenarioSupport.report(scenario, rate, "complementary$mode", result)
                    // magnetometer bias alone gives about 3.5 deg of heading error in absolute mode;
                    // tilt-only is aligned to the truth at the first estimate and then drifts with
                    // the gyroscope bias only along the vertical axis
                    assertMaxBelow("$scenario $mode $rate Hz", result, 6.0)
                    val noiseDeg = Math.toDegrees(result.restNoise())
                    assertTrue("$scenario $mode $rate Hz: noise $noiseDeg deg", noiseDeg < 1.0)
                }
            }
        }
    }

    private companion object {
        const val STEP_START = 1.0
        const val STEP_DURATION = 0.25
    }
}
