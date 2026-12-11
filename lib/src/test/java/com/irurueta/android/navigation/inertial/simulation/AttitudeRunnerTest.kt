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

import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.geometry.Quaternion
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.cos
import kotlin.math.sin

@RunWith(RobolectricTestRunner::class)
class AttitudeRunnerTest {
    private val samples = SensorStreamSimulator.simulate(
        Trajectories.rotationAboutBodyAxis(doubleArrayOf(0.0, 0.0, 1.0), 0.5, Quaternion(), 4.0), 50
    )

    @Test
    fun run_perfectAdapter_hasZeroError() {
        val result = AttitudeRunner.run(samples) { Quaternion(it.truth.attitude) }

        assertEquals(samples.size, result.size)
        assertEquals(0.0, result.rmse(), 1e-9)
        assertEquals(0.0, result.max(), 1e-9)
        assertEquals(0.0, result.restNoise(), 1e-9)
        assertEquals(0.0, result.convergenceTime(1e-3)!!, 1e-12)
        assertEquals(samples[0].timestampNs, result.timestampsNs[0])
    }

    @Test
    fun run_fixedOffsetAdapter_measuresOffset() {
        val offset = 0.2
        val result = AttitudeRunner.run(samples) { s ->
            val q = Quaternion()
            Quaternion.product(rotZ(offset), s.truth.attitude, q)
            q
        }

        assertEquals(offset, result.rmse(), 1e-9)
        assertEquals(offset, result.max(), 1e-9)
        assertEquals(0.0, result.restNoise(), 1e-9)
        assertNull(result.convergenceTime(0.1))
        assertEquals(0.0, result.convergenceTime(0.3)!!, 1e-12)
    }

    @Test
    fun run_skipsSamplesWithoutEstimate() {
        var count = 0
        val result = AttitudeRunner.run(samples) {
            if (count++ < 10) null else Quaternion(it.truth.attitude)
        }

        assertEquals(samples.size - 10, result.size)
        assertEquals(samples[10].timestampNs, result.timestampsNs[0])
    }

    @Test
    fun run_convergingAdapter_reportsConvergenceTime() {
        var i = 0
        val result = AttitudeRunner.run(samples) { s ->
            val err = if (i++ < 50) 0.5 else 0.0
            val q = Quaternion()
            Quaternion.product(rotZ(err), s.truth.attitude, q)
            q
        }

        assertEquals(1.0, result.convergenceTime(0.1, 0.5)!!, 1e-6)
    }

    @Test
    fun adapters_processStaticStream() {
        val static = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), 50)

        val fused = AttitudeRunner.run(static, AttitudeRunner.complementary(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING))
        val gyro = AttitudeRunner.run(static, AttitudeRunner.relativeGyroscope())
        val kalman = AttitudeRunner.run(static, AttitudeRunner.kalmanRelative())
        val kalmanAbsolute = AttitudeRunner.run(static, AttitudeRunner.kalmanAbsolute())

        assertTrue(fused.size > 0)
        assertTrue(gyro.size > 0)
        assertTrue(kalman.size > 0)
        assertTrue(kalmanAbsolute.size > 0)
        // relative processors are aligned at the first estimate
        assertEquals(0.0, gyro.errorsRad[0], 1e-6)
        assertEquals(0.0, kalman.errorsRad[0], 1e-6)
        assertNotNull(fused.estimated[0])
        // the absolute Kalman filter needs no alignment
        assertEquals(0.0, kalmanAbsolute.errorsRad[0], 1e-3)
    }

    @Test
    fun headingOnly_firstEstimateDuringAcceleration_doesNotFreezeTiltError() {
        // the first estimate is levelled while the device accelerates, so its tilt is wrong; a
        // full alignment freezes that error into the offset, a heading-only one does not
        val samples = SensorStreamSimulator.simulate(
            Trajectories.slowTranslationAndReturn(1.0, 10.0, rotZ(0.7)), 200
        )

        for ((full, headingOnly) in listOf(
            AttitudeRunner.kalmanRelative() to AttitudeRunner.kalmanRelative(headingOnly = true),
            AttitudeRunner.complementary(
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY, useAccelerometer = true
            ) to AttitudeRunner.complementary(
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY,
                useAccelerometer = true,
                headingOnly = true
            )
        )) {
            val fullRun = AttitudeRunner.run(samples, full)
            val headingOnlyRun = AttitudeRunner.run(samples, headingOnly)

            // the full alignment hides the tilt error of the first estimate...
            assertEquals(0.0, fullRun.errorsRad[0], 1e-9)
            assertTrue(headingOnlyRun.errorsRad[0] > 1e-3)
            // ...and re-injects it once the filter converges, so its mean error is larger
            val fullMean = fullRun.errorsRad.average()
            val headingOnlyMean = headingOnlyRun.errorsRad.average()
            assertTrue(
                "heading-only $headingOnlyMean rad, full $fullMean rad",
                headingOnlyMean < fullMean
            )
        }
    }

    @Test(expected = IllegalStateException::class)
    fun kalmanRelative_withMagnetometerEnabled_throws() {
        AttitudeRunner.kalmanRelative(KalmanAbsoluteAttitudeProcessor(useMagnetometer = true))
    }

    @Test(expected = IllegalStateException::class)
    fun kalmanAbsolute_withMagnetometerDisabled_throws() {
        AttitudeRunner.kalmanAbsolute(KalmanAbsoluteAttitudeProcessor(useMagnetometer = false))
    }

    private fun rotZ(angle: Double) = Quaternion(cos(angle / 2), 0.0, 0.0, sin(angle / 2))
}
