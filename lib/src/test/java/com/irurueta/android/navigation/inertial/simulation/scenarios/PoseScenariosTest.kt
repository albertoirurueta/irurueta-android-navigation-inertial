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

import android.location.Location
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.pose.FusedLocalPoseProcessor
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGravityGyroscopeMagnetometer
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Pose-level scenarios for [FusedLocalPoseProcessor] on static and translation-and-return
 * trajectories, at 50, 200 and 500 Hz.
 *
 * Only quantities that are currently valid are asserted: the attitude error (below 1°, the
 * simulator magnetic field differs from the processor world magnetic model by about 0.94° of
 * heading) and finiteness of the outputs. The velocity at rest and the position error are
 * printed in the `POSE|...` table lines but NOT asserted, because they are known to be wrong
 * (accelerometer bias sign, frames and zero-velocity handling).
 *
 * TODO(#16): assert position error against the truth once the local pose pipeline is rebuilt.
 * TODO(#17): assert drift bounds and zero-velocity noise at rest once zero-velocity updates are fixed.
 */
@RunWith(RobolectricTestRunner::class)
class PoseScenariosTest {

    private fun check(scenario: String, trajectory: Trajectory) {
        for (rate in ScenarioSupport.RATES_HZ) {
            val location = Location("simulation").apply {
                latitude = 40.0
                longitude = -3.0
                altitude = 600.0
            }
            val processor = FusedLocalPoseProcessor(location)
            var maxAttitudeError = 0.0
            var maxSpeed = 0.0
            var finalSpeed = 0.0
            var count = 0
            for (sample in SensorStreamSimulator.simulate(trajectory, rate)) {
                if (!processor.process(sample.toSyncedAccelerometerGravityGyroscopeMagnetometer())) {
                    continue
                }
                count++
                val frame = processor.currentNedFrame
                val ned = Quaternion()
                frame.getCoordinateTransformationRotation(ned)
                val enu = Quaternion()
                ENUtoNEDConverter.convert(ned, enu)
                maxAttitudeError = maxOf(
                    maxAttitudeError, Metrics.attitudeErrorRad(enu, sample.truth.attitude)
                )
                finalSpeed = Math.sqrt(frame.vn * frame.vn + frame.ve * frame.ve + frame.vd * frame.vd)
                maxSpeed = maxOf(maxSpeed, finalSpeed)
                assertTrue("$scenario $rate Hz: non finite speed", finalSpeed.isFinite())
            }
            println(
                "POSE|%s|%d Hz|n=%d|attitude max=%.4f deg|speed max=%.4f m/s|final speed=%.4f m/s"
                    .format(scenario, rate, count, Math.toDegrees(maxAttitudeError), maxSpeed, finalSpeed)
            )
            assertTrue("$scenario $rate Hz produced no pose", count > 0)
            assertTrue(
                "$scenario $rate Hz: attitude error ${Math.toDegrees(maxAttitudeError)} deg",
                Math.toDegrees(maxAttitudeError) < 1.0
            )
        }
    }

    @Test
    fun static_attitudeTracksTruth() {
        check("poseStatic", Trajectories.staticFlat(5.0))
    }

    @Test
    fun translationAndReturn_attitudeTracksTruth() {
        check("poseTranslation", Trajectories.slowTranslationAndReturn(1.0, 4.0))
    }
}
