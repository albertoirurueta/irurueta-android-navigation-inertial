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

import com.irurueta.android.navigation.inertial.processors.attitude.GeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Ground-truth scenarios of [GeomagneticAttitudeProcessor] (absolute attitude from gravity and
 * magnetometer, no gyroscope): constant field at several headings and magnetometer spikes.
 *
 * The simulator field has about -1° of declination that the processor ignores without the world
 * magnetic model, so the tolerance is 2°.
 */
@RunWith(RobolectricTestRunner::class)
class GeomagneticScenariosTest {

    @Test
    fun constantField_atYaw0_90_180_givesAbsoluteYawWithin2Degrees() {
        for (rate in ScenarioSupport.RATES_HZ) {
            for (yaw in doubleArrayOf(0.0, 90.0, 180.0)) {
                val samples = SensorStreamSimulator.simulate(Trajectories.staticYaw(yaw), rate)

                val result = AttitudeRunner.run(samples, AttitudeRunner.geomagnetic())

                ScenarioSupport.report("geomagnetic-yaw$yaw", rate, "geomagnetic", result)
                val maxDeg = Math.toDegrees(result.max())
                assertTrue("yaw $yaw at $rate Hz: max error $maxDeg deg", maxDeg < 2.0)
            }
        }
    }

    @Test
    fun magnetometerSpikes_doNotMoveOutput() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val clean = SensorStreamSimulator.simulate(Trajectories.staticYaw(90.0), rate)
            // every 25th sample after the first second is a spike with 5x norm and wrong heading
            val spiked = clean.mapIndexed { i, sample ->
                if (i >= rate && i % 25 == 0) {
                    sample.copy(
                        magnetometer = doubleArrayOf(
                            -5.0 * sample.magnetometer[1],
                            5.0 * sample.magnetometer[0],
                            5.0 * sample.magnetometer[2]
                        )
                    )
                } else {
                    sample
                }
            }

            val result = AttitudeRunner.run(spiked, AttitudeRunner.geomagnetic())

            val maxDeg = Math.toDegrees(result.max())
            assertTrue("spikes at $rate Hz: max error $maxDeg deg", maxDeg < 2.0)
        }
    }
}
