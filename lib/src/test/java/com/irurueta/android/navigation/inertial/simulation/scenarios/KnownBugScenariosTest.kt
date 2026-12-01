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
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Scenarios that assert the CORRECT behaviour of code that is known to be wrong today, so they
 * fail until the bug of this milestone is fixed. They are `@Ignore`d to keep CI green; the fixing
 * issue removes the `@Ignore`. Both scenarios of issue #14 are fixed, so none is ignored now.
 */
@RunWith(RobolectricTestRunner::class)
class KnownBugScenariosTest {

    /**
     * Fixed in #14: the scenario now runs the right-multiplying `ComplementaryAttitudeProcessor`
     * that replaces the fused processors.
     *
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
     * both multiplication orders commute, and the error does not grow. The
     * scenario matrix (start attitude x body axis) shows errors of 11° to 31° whenever the
     * rotation axis is not the vertical one.
     */
    @Test
    fun fusedAttitude_rotationFromYaw90Start_tracksTruth() {
        val start = ScenarioSupport.axisAngle(doubleArrayOf(0.0, 0.0, 1.0), Math.PI / 2.0)
        val trajectory = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(0.0, 1.0, 0.0), Math.toRadians(45.0), start, 2.0
        )
        val samples = SensorStreamSimulator.simulate(trajectory, 200)

        val result = AttitudeRunner.run(samples, AttitudeRunner.complementary())

        val finalErrorDeg = Math.toDegrees(result.errorsRad.last())
        assertTrue("final attitude error $finalErrorDeg deg >= 2 deg", finalErrorDeg < 2.0)
    }

    /**
     * `RelativeGyroscopeAttitudeProcessor` multiplies the gyroscope increment on the left
     * (`delta ⊗ q`), while a body-frame increment must multiply on the right (issue #14, point 2).
     * Both orders agree for single-axis rotation, so the rotation scenarios pass; under multi-axis
     * hand tremor the error stops shrinking with the sample rate (0.64° at 200 Hz, 0.59° at
     * 500 Hz), whereas the right-multiplied reference integrator of [ScenarioSupport] keeps
     * improving (0.44° and 0.18°). The left-multiplied reference reproduces the processor exactly.
     * Fixed in #14: the processor now multiplies on the right.
     */
    @Test
    fun relativeGyroscope_handHeldTremorAt500Hz_tracksTruth() {
        val trajectory = Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 5.0)
        val samples = SensorStreamSimulator.simulate(trajectory, 500)

        val result = AttitudeRunner.run(samples, AttitudeRunner.relativeGyroscope())
        val reference = AttitudeRunner.run(
            samples, ScenarioSupport.referenceGyroscopeIntegrator()
        )

        val maxDeg = Math.toDegrees(result.max())
        val limitDeg = 1.2 * Math.toDegrees(reference.max())
        assertTrue("max attitude error $maxDeg deg > $limitDeg deg", maxDeg <= limitDeg)
    }
}
