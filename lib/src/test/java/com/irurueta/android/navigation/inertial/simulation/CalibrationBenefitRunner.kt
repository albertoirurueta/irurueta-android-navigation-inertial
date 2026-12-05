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

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.simulation.scenarios.ScenarioSupport

/**
 * Measures what applying a sensor calibration changes in the attitude and 6DoF results, in
 * simulation, by running the same simulated stream with three ways of treating the sensor errors
 * ([Variant]):
 *
 * - [Variant.ANDROID_BIAS_ONLY]: no corrector. The processors use the measurements as Android
 *   delivers them. The simulated streams do not report a bias, so the whole simulated error
 *   remains: this is the worst case of "what Android leaves", not Android's real residual.
 * - [Variant.CALIBRATED]: the [MeasurementCorrector] built from a [CalibrationResult] solved by
 *   the library's own calibrator (accelerometer, gyroscope and magnetometer together) on a
 *   simulated static-interval session ([StaticIntervalSimulator]) of the same error model and
 *   sampling rate. It carries the calibration error (the antisymmetric cross-coupling is
 *   unobservable, magnetometer soft iron only up to scale).
 * - [Variant.ORACLE]: the corrector built from the injected error model itself, i.e. the best any
 *   calibration could do.
 *
 * Every run uses [ImuErrorModel.TYPICAL_PHONE], the stream seed [STREAM_SEED] and the same
 * default settings of the processors; only the corrector changes. Scenarios:
 *
 * - [attitudeAtRest]: device at rest in a tilted attitude, attitude error at the end of
 *   [AT_REST_SECONDS] and its maximum.
 * - [attitudeAfterRotation]: a [ROTATION_DEGREES] rotation about a skew body axis, error at its end.
 * - [poseAtRest]: 6DoF displacement error after [POSE_REST_SECONDS] at rest.
 * - [poseMoveAndStop]: 6DoF displacement error after a [MOVE_DISTANCE] m move and stop.
 *
 * The 6DoF runs feed [LocalPoseProcessor] (the processor of `LocalPoseEstimator`, which only adds
 * the collector) with default [PoseFilterSettings] and an injected attitude, as the pose
 * scenarios do.
 *
 * Processors log through `android.util.Log` and the calibration run uses Android classes, so
 * callers need Robolectric.
 */
object CalibrationBenefitRunner {

    /**
     * Sampling rates, in Hz.
     */
    val RATES_HZ = ScenarioSupport.RATES_HZ

    /**
     * Duration of the attitude scenario at rest, in seconds.
     */
    const val AT_REST_SECONDS = 300.0

    /**
     * Duration of the 6DoF scenario at rest, in seconds.
     */
    const val POSE_REST_SECONDS = 60.0

    /**
     * Angle of the known rotation, in degrees.
     */
    const val ROTATION_DEGREES = 90.0

    /**
     * Length of the 6DoF move, in meters.
     */
    const val MOVE_DISTANCE = 0.5

    /**
     * Seed of the sensor noise of every run.
     */
    const val STREAM_SEED = 17L

    /**
     * Builds the corrector of a variant.
     *
     * @param variant variant.
     * @param rateHz sampling rate of the calibration session, used by [Variant.CALIBRATED].
     * @return corrector, or `null` for [Variant.ANDROID_BIAS_ONLY].
     * @throws IllegalStateException if the calibrator does not solve.
     */
    fun corrector(variant: Variant, rateHz: Int): MeasurementCorrector? = when (variant) {
        Variant.ANDROID_BIAS_ONLY -> null
        Variant.CALIBRATED -> calibration(rateHz).toMeasurementCorrector()
        Variant.ORACLE -> oracleCorrector(ImuErrorModel.TYPICAL_PHONE)
    }

    /**
     * Solves (once per rate: runs are deterministic) the combined accelerometer, gyroscope and
     * magnetometer calibration on a simulated static-interval session with
     * [ImuErrorModel.TYPICAL_PHONE].
     *
     * @param rateHz sampling rate of the session.
     * @return calibration result.
     * @throws IllegalStateException if the calibrator does not solve.
     */
    fun calibration(rateHz: Int): CalibrationResult = CALIBRATIONS.getOrPut(rateHz) {
        val simulation = StaticIntervalSimulator.simulate(rateHz, ImuErrorModel.TYPICAL_PHONE)
        val calibrator = StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(
            CalibrationSimulationRunner.newContext(),
            location = CalibrationSimulationRunner.defaultLocation()
        )
        val run = CalibrationSimulationRunner.run(calibrator, simulation)
        check(run.solved) { "calibration did not solve at $rateHz Hz: ${run.errorReason}" }
        checkNotNull(
            CalibrationResult.fromAccelerometerGyroscopeAndMagnetometerCalibrator(calibrator)
        ) { "calibrator has no result at $rateHz Hz" }
    }

    /**
     * Builds the exact corrector of an error model: the one a perfect calibration would give.
     *
     * @param errors injected errors.
     * @return corrector undoing exactly [errors] (NED frame, SI units, tesla).
     */
    fun oracleCorrector(errors: ImuErrorModel): MeasurementCorrector {
        val truth = CalibrationSimulationRunner.CalibrationTruth.fromErrorModel(errors)
        val corrector = MeasurementCorrector()
        corrector.setAccelerometer(
            truth.accelerometer.bias[0], truth.accelerometer.bias[1], truth.accelerometer.bias[2],
            identityPlus(truth.accelerometer.scaleAndCrossCoupling)
        )
        corrector.setGyroscope(
            truth.gyroscope.bias[0], truth.gyroscope.bias[1], truth.gyroscope.bias[2],
            identityPlus(truth.gyroscope.scaleAndCrossCoupling)
        )
        corrector.setMagnetometer(
            truth.magnetometer.bias[0], truth.magnetometer.bias[1], truth.magnetometer.bias[2],
            identityPlus(truth.magnetometer.scaleAndCrossCoupling)
        )
        return corrector
    }

    /**
     * Runs an attitude filter with the device at rest for [AT_REST_SECONDS].
     *
     * @param filter attitude filter.
     * @param variant variant.
     * @param rateHz sampling rate.
     * @return attitude errors.
     */
    fun attitudeAtRest(filter: AttitudeFilter, variant: Variant, rateHz: Int): AttitudeOutcome =
        attitude(
            Trajectories.staticAt(ScenarioSupport.distinctStart(), AT_REST_SECONDS),
            filter, variant, rateHz
        )

    /**
     * Runs an attitude filter through a [ROTATION_DEGREES] rotation at 30 °/s about a skew body
     * axis.
     *
     * @param filter attitude filter.
     * @param variant variant.
     * @param rateHz sampling rate.
     * @return attitude errors; the final one is the error right after the rotation.
     */
    fun attitudeAfterRotation(
        filter: AttitudeFilter,
        variant: Variant,
        rateHz: Int
    ): AttitudeOutcome {
        val rate = Math.toRadians(ROTATION_RATE_DEG_PER_SECOND)
        val duration = ROTATION_DEGREES / ROTATION_RATE_DEG_PER_SECOND
        return attitude(
            Trajectories.rotationAboutBodyAxis(
                doubleArrayOf(1.0, 2.0, 3.0), rate, ScenarioSupport.distinctStart(), duration
            ),
            filter, variant, rateHz
        )
    }

    /**
     * Runs the 6DoF pipeline with the device at rest for [POSE_REST_SECONDS].
     *
     * @param source attitude source injected into the pose processor.
     * @param variant variant.
     * @param rateHz sampling rate.
     * @return position errors.
     */
    fun poseAtRest(source: PoseAttitudeSource, variant: Variant, rateHz: Int): PoseOutcome =
        pose(
            Trajectories.staticAt(ScenarioSupport.distinctStart(), POSE_REST_SECONDS),
            source, variant, rateHz
        )

    /**
     * Runs the 6DoF pipeline through 2 s at rest, a [MOVE_DISTANCE] m move east in 1.5 s and rest
     * until 30 s.
     *
     * @param source attitude source injected into the pose processor.
     * @param variant variant.
     * @param rateHz sampling rate.
     * @return position errors; the final one is the error at 30 s.
     */
    fun poseMoveAndStop(source: PoseAttitudeSource, variant: Variant, rateHz: Int): PoseOutcome =
        pose(
            Trajectories.moveAndStop(
                MOVE_DISTANCE, MOVE_SECONDS, MOVE_REST_SECONDS, MOVE_TOTAL_SECONDS,
                orientation = Trajectories.staticAt(
                    ScenarioSupport.distinctStart(), MOVE_TOTAL_SECONDS
                )
            ),
            source, variant, rateHz
        )

    private fun attitude(
        trajectory: Trajectory,
        filter: AttitudeFilter,
        variant: Variant,
        rateHz: Int
    ): AttitudeOutcome {
        val samples = SensorStreamSimulator.simulate(
            trajectory, rateHz, ImuErrorModel.TYPICAL_PHONE, seed = STREAM_SEED
        )
        val adapter = attitudeAdapter(filter, corrector(variant, rateHz))
        val result = AttitudeRunner.run(samples, adapter)
        check(result.size > 0) { "no attitude produced" }
        return AttitudeOutcome(
            result.errorsRad[result.size - 1], result.max(), result.rmse()
        )
    }

    private fun attitudeAdapter(
        filter: AttitudeFilter,
        corrector: MeasurementCorrector?
    ): AttitudeRunnerAdapter = when (filter) {
        AttitudeFilter.COMPLEMENTARY -> {
            val processor = ComplementaryAttitudeProcessor(
                ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
            )
            processor.measurementCorrector = corrector
            AttitudeRunner.complementary(processor = processor, useAccelerometer = true)
        }
        AttitudeFilter.KALMAN -> {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            processor.measurementCorrector = corrector
            AttitudeRunner.kalmanAbsolute(processor)
        }
    }

    /**
     * Feeds a stream to a new [LocalPoseProcessor] with default [PoseFilterSettings] and compares
     * its NED displacement with the truth after every sample. The truth is taken relative to the
     * first sample for which the attitude source has an attitude.
     */
    private fun pose(
        trajectory: Trajectory,
        source: PoseAttitudeSource,
        variant: Variant,
        rateHz: Int
    ): PoseOutcome {
        val samples = SensorStreamSimulator.simulate(
            trajectory, rateHz, ImuErrorModel.TYPICAL_PHONE, seed = STREAM_SEED
        )
        val corrector = corrector(variant, rateHz)
        val attitudeSource = when (source) {
            PoseAttitudeSource.TRUE_ATTITUDE -> AttitudeRunnerAdapter { it.truth.attitude }
            PoseAttitudeSource.KALMAN_ABSOLUTE -> attitudeAdapter(AttitudeFilter.KALMAN, corrector)
        }
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        processor.measurementCorrector = corrector

        val estimated = DoubleArray(3)
        val truth = DoubleArray(3)
        var origin: DoubleArray? = null
        var finalError = 0.0
        var maxError = 0.0
        for (sample in samples) {
            val attitude = attitudeSource.process(sample) ?: continue
            val start = origin ?: sample.truth.positionEnu.copyOf().also { origin = it }
            val synced = sample.toSyncedAccelerometerGyroscope()
            processor.process(
                ENUtoNEDConverter.convertAndReturnNew(attitude),
                checkNotNull(synced.accelerometerMeasurement),
                checkNotNull(synced.gyroscopeMeasurement),
                sample.timestampNs
            )
            processor.getNedDisplacement(estimated)

            val position = sample.truth.positionEnu
            truth[0] = position[1] - start[1]
            truth[1] = position[0] - start[0]
            truth[2] = -(position[2] - start[2])
            finalError = Metrics.positionError(estimated, truth)
            maxError = maxOf(maxError, finalError)
        }
        return PoseOutcome(finalError, maxError)
    }

    private fun identityPlus(m: DoubleArray) = DoubleArray(9) {
        m[it] + if (it % 4 == 0) 1.0 else 0.0
    }

    private const val ROTATION_RATE_DEG_PER_SECOND = 30.0

    private const val MOVE_SECONDS = 1.5

    private const val MOVE_REST_SECONDS = 2.0

    private const val MOVE_TOTAL_SECONDS = 30.0

    /** Solved calibrations by sampling rate. */
    private val CALIBRATIONS = HashMap<Int, CalibrationResult>()

    /**
     * Way the sensor errors are treated.
     */
    enum class Variant {
        /** No corrector: measurements as Android delivers them (no bias reported). */
        ANDROID_BIAS_ONLY,

        /** Corrector from a calibration solved on a simulated static-interval session. */
        CALIBRATED,

        /** Corrector built from the injected errors. */
        ORACLE
    }

    /**
     * Attitude filter under test.
     */
    enum class AttitudeFilter {
        /** `ComplementaryAttitudeProcessor` in `TILT_AND_HEADING` mode with the accelerometer. */
        COMPLEMENTARY,

        /** `KalmanAbsoluteAttitudeProcessor` with the magnetometer. */
        KALMAN
    }

    /**
     * Attitude injected into the 6DoF processor.
     */
    enum class PoseAttitudeSource {
        /** Ground truth: isolates the effect of the accelerometer correction. */
        TRUE_ATTITUDE,

        /** `KalmanAbsoluteAttitudeProcessor` with the magnetometer, run with the same corrector. */
        KALMAN_ABSOLUTE
    }

    /**
     * Attitude errors of a run.
     *
     * @property finalErrorRad attitude error at the last sample, in radians.
     * @property maxErrorRad largest attitude error, in radians.
     * @property rmseRad root mean square attitude error, in radians.
     */
    class AttitudeOutcome(val finalErrorRad: Double, val maxErrorRad: Double, val rmseRad: Double) {
        /** Final error in degrees. */
        val finalErrorDeg: Double
            get() = Math.toDegrees(finalErrorRad)

        /** Maximum error in degrees. */
        val maxErrorDeg: Double
            get() = Math.toDegrees(maxErrorRad)
    }

    /**
     * Position errors of a run.
     *
     * @property finalErrorM distance between the estimated and the true displacement at the last
     * sample, in meters.
     * @property maxErrorM largest such distance, in meters.
     */
    class PoseOutcome(val finalErrorM: Double, val maxErrorM: Double)
}
