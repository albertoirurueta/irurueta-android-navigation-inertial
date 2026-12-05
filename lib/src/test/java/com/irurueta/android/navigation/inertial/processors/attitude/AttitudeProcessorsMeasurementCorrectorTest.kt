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

package com.irurueta.android.navigation.inertial.processors.attitude

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunResult
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.scenarios.ScenarioSupport
import com.irurueta.android.navigation.inertial.simulation.toFrame
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.AccelerationUnit
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Tests the optional `measurementCorrector` of the attitude processors: with a corrector built from
 * the very errors injected in a simulated stream the attitude error is smaller than when only the
 * Android-reported bias (none in these streams) is compensated, and a neutral corrector does not
 * change the output.
 */
@RunWith(RobolectricTestRunner::class)
class AttitudeProcessorsMeasurementCorrectorTest {

    @Test
    fun measurementCorrector_defaultsToNullAndIsSettable() {
        val corrector = MeasurementCorrector()

        val complementary = ComplementaryAttitudeProcessor()
        assertNull(complementary.measurementCorrector)
        complementary.measurementCorrector = corrector
        assertSame(corrector, complementary.measurementCorrector)

        val kalman = KalmanAbsoluteAttitudeProcessor()
        assertNull(kalman.measurementCorrector)
        kalman.measurementCorrector = corrector
        assertSame(corrector, kalman.measurementCorrector)

        val relative = RelativeGyroscopeAttitudeProcessor()
        assertNull(relative.measurementCorrector)
        relative.measurementCorrector = corrector
        assertSame(corrector, relative.measurementCorrector)

        val gravity = AccelerometerGravityProcessor()
        assertNull(gravity.measurementCorrector)
        gravity.measurementCorrector = corrector
        assertSame(corrector, gravity.measurementCorrector)

        val geomagnetic = GeomagneticAttitudeProcessor()
        assertNull(geomagnetic.measurementCorrector)
        geomagnetic.measurementCorrector = corrector
        assertSame(corrector, geomagnetic.measurementCorrector)
    }

    @Test
    fun complementary_withCorrector_hasSmallerAttitudeErrorThanWithout() {
        for (rate in RATES_HZ) {
            val samples = staticSamples(rate)
            val without = AttitudeRunner.run(
                samples, AttitudeRunner.complementary(
                    processor = ComplementaryAttitudeProcessor(), useAccelerometer = true
                )
            )
            val processor = ComplementaryAttitudeProcessor()
            processor.measurementCorrector = correctorFor(ERRORS)
            val with = AttitudeRunner.run(
                samples, AttitudeRunner.complementary(
                    processor = processor, useAccelerometer = true
                )
            )

            assertCorrectionHelps("complementary", rate, without, with)
        }
    }

    @Test
    fun complementary_withGyroscopeCorrector_hasSmallerAttitudeErrorThanWithout() {
        for (rate in RATES_HZ) {
            val samples = rotatingSamples(rate)
            val without = AttitudeRunner.run(
                samples, AttitudeRunner.complementary(
                    ComplementaryAttitudeProcessor.Mode.TILT_ONLY,
                    useAccelerometer = true
                )
            )
            val processor = ComplementaryAttitudeProcessor(
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY
            )
            processor.measurementCorrector = correctorFor(ERRORS)
            val with = AttitudeRunner.run(
                samples, AttitudeRunner.complementary(
                    processor = processor, useAccelerometer = true
                )
            )

            assertCorrectionHelps("complementary-rotating", rate, without, with)
        }
    }

    @Test
    fun complementary_withNeutralCorrector_isEquivalentToNoCorrector() {
        val samples = staticSamples(200, ImuErrorModel.NONE)
        val without = AttitudeRunner.run(
            samples, AttitudeRunner.complementary(
                processor = ComplementaryAttitudeProcessor(), useAccelerometer = true
            )
        )
        val processor = ComplementaryAttitudeProcessor()
        processor.measurementCorrector = MeasurementCorrector()
        val with = AttitudeRunner.run(
            samples, AttitudeRunner.complementary(processor = processor, useAccelerometer = true)
        )

        assertSameEstimates(without, with)
    }

    @Test
    fun kalmanAbsolute_withCorrector_hasSmallerAttitudeErrorThanWithout() {
        for (rate in RATES_HZ) {
            val samples = staticSamples(rate)
            val without = AttitudeRunner.run(
                samples, AttitudeRunner.kalmanAbsolute(KalmanAbsoluteAttitudeProcessor())
            )
            val processor = KalmanAbsoluteAttitudeProcessor()
            processor.measurementCorrector = correctorFor(ERRORS)
            val with = AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(processor))

            assertCorrectionHelps("kalman", rate, without, with)
        }
    }

    @Test
    fun kalmanAbsolute_withNeutralCorrector_isEquivalentToNoCorrector() {
        val samples = staticSamples(200, ImuErrorModel.NONE)
        val without = AttitudeRunner.run(
            samples, AttitudeRunner.kalmanAbsolute(KalmanAbsoluteAttitudeProcessor())
        )
        val processor = KalmanAbsoluteAttitudeProcessor()
        processor.measurementCorrector = MeasurementCorrector()
        val with = AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(processor))

        assertSameEstimates(without, with)
    }

    @Test
    fun geomagnetic_withMagnetometerCorrector_hasSmallerAttitudeErrorThanWithout() {
        val errors = ImuErrorModel(
            magnetometerBias = ERRORS.magnetometerBias,
            magnetometerScaleFactor = ERRORS.magnetometerScaleFactor,
            magnetometerCrossCoupling = ERRORS.magnetometerCrossCoupling
        )
        for (rate in RATES_HZ) {
            val samples = staticSamples(rate, errors)
            val without = AttitudeRunner.run(
                samples, AttitudeRunner.geomagnetic(GeomagneticAttitudeProcessor())
            )
            val processor = GeomagneticAttitudeProcessor()
            processor.measurementCorrector = correctorFor(errors)
            val with = AttitudeRunner.run(samples, AttitudeRunner.geomagnetic(processor))

            assertCorrectionHelps("geomagnetic", rate, without, with)
        }
    }

    @Test
    fun geomagnetic_withNeutralCorrector_isEquivalentToNoCorrector() {
        val samples = staticSamples(200, ImuErrorModel.NONE)
        val without = AttitudeRunner.run(
            samples, AttitudeRunner.geomagnetic(GeomagneticAttitudeProcessor())
        )
        val processor = GeomagneticAttitudeProcessor()
        processor.measurementCorrector = MeasurementCorrector()
        val with = AttitudeRunner.run(samples, AttitudeRunner.geomagnetic(processor))

        assertSameEstimates(without, with)
    }

    @Test
    fun accelerometerGeomagnetic_withCorrector_hasSmallerAttitudeErrorThanWithout() {
        for (rate in RATES_HZ) {
            val samples = staticSamples(rate)
            val without = AttitudeRunner.run(
                samples, accelerometerGeomagnetic(AccelerometerGeomagneticAttitudeProcessor())
            )
            val processor = AccelerometerGeomagneticAttitudeProcessor()
            processor.measurementCorrector = correctorFor(ERRORS)
            val with = AttitudeRunner.run(samples, accelerometerGeomagnetic(processor))

            assertCorrectionHelps("accelerometer-geomagnetic", rate, without, with)
        }
    }

    @Test
    fun relativeGyroscope_withCorrector_hasSmallerAttitudeErrorThanWithout() {
        for (rate in RATES_HZ) {
            val samples = rotatingSamples(rate)
            val without = AttitudeRunner.run(
                samples, AttitudeRunner.relativeGyroscope(RelativeGyroscopeAttitudeProcessor())
            )
            val processor = RelativeGyroscopeAttitudeProcessor()
            processor.measurementCorrector = correctorFor(ERRORS)
            val with = AttitudeRunner.run(samples, AttitudeRunner.relativeGyroscope(processor))

            assertCorrectionHelps("relative-gyroscope", rate, without, with)
        }
    }

    @Test
    fun relativeGyroscope_withNeutralCorrector_isEquivalentToNoCorrector() {
        val samples = rotatingSamples(200, ImuErrorModel.NONE)
        val without = AttitudeRunner.run(
            samples, AttitudeRunner.relativeGyroscope(RelativeGyroscopeAttitudeProcessor())
        )
        val processor = RelativeGyroscopeAttitudeProcessor()
        processor.measurementCorrector = MeasurementCorrector()
        val with = AttitudeRunner.run(samples, AttitudeRunner.relativeGyroscope(processor))

        assertSameEstimates(without, with)
    }

    @Test
    fun accelerometerGravity_withCorrector_hasSmallerGravityDirectionErrorThanWithout() {
        for (rate in RATES_HZ) {
            val samples = staticSamples(rate)
            val without = gravityDirectionError(AccelerometerGravityProcessor(), samples)
            val processor = AccelerometerGravityProcessor()
            processor.measurementCorrector = correctorFor(ERRORS)
            val with = gravityDirectionError(processor, samples)

            println("GRAVITY|$rate Hz|without=$without rad|with=$with rad")
            assertTrue("without=$without must be significant", without > 1e-3)
            assertTrue("$rate Hz: with=$with, without=$without", with < without * 0.1)
        }
    }

    @Test
    fun accelerometerGravity_withNeutralCorrector_isEquivalentToNoCorrector() {
        val samples = staticSamples(200, ImuErrorModel.NONE)
        val without = gravityDirectionError(AccelerometerGravityProcessor(), samples)
        val processor = AccelerometerGravityProcessor()
        processor.measurementCorrector = MeasurementCorrector()
        val with = gravityDirectionError(processor, samples)

        assertEquals(without, with, 0.0)
    }

    private fun staticSamples(rate: Int, errors: ImuErrorModel = ERRORS): List<SimulatedSample> =
        SensorStreamSimulator.simulate(
            Trajectories.staticAt(ScenarioSupport.distinctStart(), 20.0), rate, errors
        )

    private fun rotatingSamples(rate: Int, errors: ImuErrorModel = ERRORS): List<SimulatedSample> {
        val trajectory: Trajectory = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(1.0, 1.0, 1.0), 0.5, ScenarioSupport.distinctStart(), 20.0
        )
        return SensorStreamSimulator.simulate(trajectory, rate, errors)
    }

    private fun accelerometerGeomagnetic(
        processor: AccelerometerGeomagneticAttitudeProcessor
    ) = AttitudeRunnerAdapter { sample ->
        val synced = sample.toFrame().toAccelerometerGyroscopeMagnetometer()
        val converted = AccelerometerAndMagnetometerSyncedSensorMeasurement(
            synced.accelerometerMeasurement,
            synced.magnetometerMeasurement,
            synced.timestamp
        )
        if (processor.process(converted)) {
            nedToEnu(processor.fusedAttitude)
        } else {
            null
        }
    }

    private fun nedToEnu(ned: Quaternion): Quaternion {
        val result = Quaternion()
        ENUtoNEDConverter.convert(ned, result)
        return result
    }

    /**
     * Final angle, in radians, between the NED gravity estimated by [processor] and the true one.
     */
    private fun gravityDirectionError(
        processor: AccelerometerGravityProcessor,
        samples: List<SimulatedSample>
    ): Double {
        var error = Double.NaN
        val result = AccelerationTriad(AccelerationUnit.METERS_PER_SQUARED_SECOND)
        for (sample in samples) {
            val synced = sample.toFrame().toAccelerometerGyroscope()
            if (processor.process(checkNotNull(synced.accelerometerMeasurement))) {
                processor.getGravity(result)
                // NED gravity of the simulated static device is the one of the first truth
                // attitude rotated to the body frame, expressed in NED body axes
                val truth = SensorStreamSimulator.gravityInDevice(sample.truth.attitude)
                // device frame -> NED body frame: swap x and y, negate z
                val tx = truth[1]
                val ty = truth[0]
                val tz = -truth[2]
                val dot = result.valueX * tx + result.valueY * ty + result.valueZ * tz
                val norm = Math.sqrt(
                    result.valueX * result.valueX + result.valueY * result.valueY +
                            result.valueZ * result.valueZ
                ) * Math.sqrt(tx * tx + ty * ty + tz * tz)
                error = Math.acos((dot / norm).coerceIn(-1.0, 1.0))
            }
        }
        return error
    }

    private fun assertCorrectionHelps(
        name: String,
        rate: Int,
        without: AttitudeRunResult,
        with: AttitudeRunResult
    ) {
        assertNotNull(without)
        val withoutRmse = without.rmse()
        val withRmse = with.rmse()
        println(
            "CORRECTOR|%s|%d Hz|without=%.4f deg|with=%.4f deg".format(
                name, rate, Math.toDegrees(withoutRmse), Math.toDegrees(withRmse)
            )
        )
        assertTrue("$name $rate Hz: error without corrector is not significant", withoutRmse > 1e-3)
        assertTrue(
            "$name $rate Hz: with=${Math.toDegrees(withRmse)} deg, " +
                    "without=${Math.toDegrees(withoutRmse)} deg",
            withRmse < withoutRmse * 0.5
        )
    }

    private fun assertSameEstimates(expected: AttitudeRunResult, actual: AttitudeRunResult) {
        assertEquals(expected.size, actual.size)
        for (i in 0 until expected.size) {
            // magnetometer values go through microtesla -> tesla -> microtesla conversions
            assertEquals(expected.errorsRad[i], actual.errorsRad[i], 1e-9)
            val e = expected.estimated[i]
            val a = actual.estimated[i]
            assertEquals(e.a, a.a, 1e-9)
            assertEquals(e.b, a.b, 1e-9)
            assertEquals(e.c, a.c, 1e-9)
            assertEquals(e.d, a.d, 1e-9)
        }
    }

    companion object {
        private val RATES_HZ = intArrayOf(50, 200)

        // device frame (Android) -> NED body frame permutation: swap x and y, negate z
        private val PERMUTATION = intArrayOf(1, 0, 2)
        private val SIGN = doubleArrayOf(1.0, 1.0, -1.0)

        private val ERRORS = ImuErrorModel(
            accelerometerBias = doubleArrayOf(0.3, -0.4, 0.5),
            accelerometerScaleFactor = doubleArrayOf(0.01, -0.01, 0.005),
            accelerometerCrossCoupling = crossCoupling(0.01),
            gyroscopeBias = doubleArrayOf(0.01, -0.02, 0.015),
            gyroscopeScaleFactor = doubleArrayOf(0.01, 0.005, -0.01),
            gyroscopeCrossCoupling = crossCoupling(0.01),
            magnetometerBias = doubleArrayOf(5.0, -8.0, 4.0),
            magnetometerScaleFactor = doubleArrayOf(0.05, -0.05, 0.03),
            magnetometerCrossCoupling = crossCoupling(0.03)
        )

        private fun crossCoupling(value: Double) = doubleArrayOf(
            0.0, value, -value,
            -value, 0.0, value,
            value, -value, 0.0
        )

        /**
         * Builds a corrector equivalent to the errors injected by the simulator. The simulator
         * works in the device frame and the processors in the NED body frame, so biases are
         * permuted (`P b`) and matrices transformed (`P M P`). The magnetometer bias is converted
         * from microtesla to tesla.
         */
        private fun correctorFor(errors: ImuErrorModel): MeasurementCorrector {
            val corrector = MeasurementCorrector()
            corrector.setAccelerometer(
                toNed(errors.accelerometerBias)[0],
                toNed(errors.accelerometerBias)[1],
                toNed(errors.accelerometerBias)[2],
                matrix(errors.accelerometerScaleFactor, errors.accelerometerCrossCoupling)
            )
            val gyroscopeBias = toNed(errors.gyroscopeBias)
            corrector.setGyroscope(
                gyroscopeBias[0], gyroscopeBias[1], gyroscopeBias[2],
                matrix(errors.gyroscopeScaleFactor, errors.gyroscopeCrossCoupling)
            )
            val hardIron = toNed(errors.magnetometerBias)
            corrector.setMagnetometer(
                hardIron[0] * 1e-6, hardIron[1] * 1e-6, hardIron[2] * 1e-6,
                matrix(errors.magnetometerScaleFactor, errors.magnetometerCrossCoupling)
            )
            return corrector
        }

        private fun toNed(device: DoubleArray) =
            DoubleArray(3) { SIGN[it] * device[PERMUTATION[it]] }

        /** Returns `P (I + S + C) P` row-major. */
        private fun matrix(scale: DoubleArray, cross: DoubleArray): DoubleArray {
            val m = DoubleArray(9) { cross[it] }
            for (i in 0 until 3) {
                m[i * 4] += 1.0 + scale[i]
            }
            return DoubleArray(9) {
                val i = it / 3
                val j = it % 3
                SIGN[i] * SIGN[j] * m[PERMUTATION[i] * 3 + PERMUTATION[j]]
            }
        }
    }
}
