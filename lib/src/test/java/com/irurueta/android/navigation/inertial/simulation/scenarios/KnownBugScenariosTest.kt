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

import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Scenarios that assert the CORRECT behaviour of code that is known to be wrong today, so they
 * fail until the bug of this milestone is fixed. They are `@Ignore`d to keep CI green; the fixing
 * issue removes the `@Ignore`.
 */
@RunWith(RobolectricTestRunner::class)
class KnownBugScenariosTest {

    /**
     * Starting at yaw 90° (flat), rotates the device about its own y axis (a body-frame
     * rotation, i.e. pitching) at 45°/s for 2 s at 200 Hz. The fused attitude must track the
     * truth within 2°.
     *
     * The processor left-multiplies the gyroscope increment (`q_new = dq ⊗ q`) instead of
     * right-multiplying it (`q_new = q ⊗ dq_body`), so a body-axis rotation is applied about
     * the wrong world axis as soon as the heading is not zero (issue #14).
     *
     * The plan suggested a rotation about the body z axis from yaw 90°, but that does not
     * reproduce the bug: with a pure yaw start the body z axis coincides with the world up axis,
     * both multiplication orders commute, and the error stays at the 0.94° heading offset. The
     * scenario matrix (start attitude x body axis) shows errors of 11° to 31° whenever the
     * rotation axis is not the vertical one.
     */
    @Ignore("fails until #14")
    @Test
    fun fusedAttitude_rotationFromYaw90Start_tracksTruth() {
        val start = ScenarioSupport.axisAngle(doubleArrayOf(0.0, 0.0, 1.0), Math.PI / 2.0)
        val trajectory = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(0.0, 1.0, 0.0), Math.toRadians(45.0), start, 2.0
        )
        val samples = SensorStreamSimulator.simulate(trajectory, 200)

        val result = AttitudeRunner.run(samples, AttitudeRunner.fusedGeomagnetic())

        val finalErrorDeg = Math.toDegrees(result.errorsRad.last())
        assertTrue("final attitude error $finalErrorDeg deg >= 2 deg", finalErrorDeg < 2.0)
    }
}
