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

import android.content.Context
import android.hardware.SensorManager
import android.location.Location
import android.os.Handler
import android.os.Looper
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.BaseStaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalCalibrator
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerAndGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.calibration.intervals.IntervalDetector
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.AccelerometerAndGyroscopeMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.AccelerometerGyroscopeAndMagnetometerMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.AccelerometerMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.CalibrationMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.GyroscopeMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.MagnetometerMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.collectors.AccelerometerSensorCollector
import com.irurueta.android.navigation.inertial.collectors.MagnetometerSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.navigation.inertial.calibration.Triad
import com.irurueta.units.Measurement
import io.mockk.every
import io.mockk.mockk
import java.lang.reflect.Field
import java.util.concurrent.Executor
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Drives the static-interval calibrators with the samples of a [StaticIntervalSimulator] session
 * and compares what they estimate with what was injected.
 *
 * Samples are pushed exactly where the sensor collectors would push them:
 *
 * - generator based calibrators (accelerometer, magnetometer, gyroscope, accelerometer and
 *   gyroscope, and the three sensors together): into the measurement generator processor that the
 *   calibrator's internal generator owns, in the order the collectors use (gyroscope and
 *   magnetometer first, accelerometer last, since the accelerometer sample drives the interval
 *   detector and the other sensors are the latest value at that time). The calibrator's own
 *   listeners then collect measurements, stop it when enough have been gathered and build and
 *   solve the internal calibrator.
 * - single sensor calibrators: into the measurement listener of the calibrator's interval
 *   detector.
 *
 * So the real interval detection, measurement generation, initial bias seeding
 * (`InitialBiasSeeder`) and solve path run. Only the Android sensor registration is skipped: the
 * calibrator is marked as running without calling `start()`, which would register sensor
 * listeners.
 *
 * The robust solve runs on the calibrator's `solveExecutor`, replaced here with a direct executor
 * so [run] returns when the result is available, and events are posted to `callbackHandler`
 * (the main looper). Calls must therefore be made from a Robolectric test (Android classes such
 * as `Handler`, `Location` and `Log` are used) and on the test thread.
 *
 * Typical use:
 *
 * ```
 * val simulation = StaticIntervalSimulator.simulate(200, ImuErrorModel.TYPICAL_PHONE)
 * val calibrator = StaticIntervalAccelerometerCalibrator(
 *     CalibrationSimulationRunner.newContext(),
 *     location = CalibrationSimulationRunner.defaultLocation()
 * )
 * val result = CalibrationSimulationRunner.run(calibrator, simulation)
 * val error = result.accelerometer!!.maxBiasError(result.truth.accelerometer)
 * ```
 *
 * Every estimate and truth is expressed like the calibrators do: local plane NED frame, bias in
 * m/s² (accelerometer), rad/s (gyroscope) and tesla (magnetometer hard iron), and a row-major
 * 3x3 matrix of unit-less scale factors (diagonal) and cross-couplings, i.e. `M = S + C` of the
 * `m = b + (I + M) x + n` model.
 */
object CalibrationSimulationRunner {

    /**
     * Magnetometer values reported by Android are in microtesla, calibrators work in tesla.
     */
    const val MICROTESLA_TO_TESLA = 1.0e-6

    /**
     * Default latitude of the location used to obtain the local gravity norm, in degrees.
     */
    const val DEFAULT_LATITUDE_DEGREES = 40.4

    /**
     * Default longitude of the location used to obtain the local gravity norm, in degrees.
     */
    const val DEFAULT_LONGITUDE_DEGREES = -3.7

    /**
     * Default altitude of the location used to obtain the local gravity norm, in meters.
     */
    const val DEFAULT_ALTITUDE_METERS = 650.0

    private const val WINDOW_SECONDS = 0.4

    private const val MIN_WINDOW = 11

    /**
     * Creates a context whose sensor manager is a relaxed mock, enough to build calibrators.
     * Sensors are never registered by [run].
     *
     * @return mocked context.
     */
    fun newContext(): Context {
        val context = mockk<Context>()
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(
            mockk<SensorManager>(relaxed = true)
        )
        return context
    }

    /**
     * Creates the location to give to calibrators so gravity norm is known and no gravity sensor
     * is needed.
     *
     * @return location with the default latitude, longitude and altitude.
     */
    fun defaultLocation(): Location {
        val location = Location("simulation")
        location.latitude = DEFAULT_LATITUDE_DEGREES
        location.longitude = DEFAULT_LONGITUDE_DEGREES
        location.altitude = DEFAULT_ALTITUDE_METERS
        return location
    }

    /**
     * Drives an accelerometer calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the accelerometer estimate.
     */
    fun run(
        calibrator: StaticIntervalAccelerometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveGenerator(calibrator, simulation, options)
        val estimate = estimateOf(
            calibrator.estimatedAccelerometerBiasX,
            calibrator.estimatedAccelerometerBiasY,
            calibrator.estimatedAccelerometerBiasZ,
            calibrator.estimatedAccelerometerSx,
            calibrator.estimatedAccelerometerSy,
            calibrator.estimatedAccelerometerSz,
            calibrator.estimatedAccelerometerMxy,
            calibrator.estimatedAccelerometerMxz,
            calibrator.estimatedAccelerometerMyx,
            calibrator.estimatedAccelerometerMyz,
            calibrator.estimatedAccelerometerMzx,
            calibrator.estimatedAccelerometerMzy,
            calibrator.estimatedAccelerometerCovariance
        )
        return result(probe, simulation, estimate, null, null)
    }

    /**
     * Drives a single sensor accelerometer calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the accelerometer estimate.
     */
    fun run(
        calibrator: SingleSensorStaticIntervalAccelerometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveSingleSensor(calibrator, simulation, options)
        val estimate = estimateOf(
            calibrator.estimatedBiasX,
            calibrator.estimatedBiasY,
            calibrator.estimatedBiasZ,
            calibrator.estimatedSx,
            calibrator.estimatedSy,
            calibrator.estimatedSz,
            calibrator.estimatedMxy,
            calibrator.estimatedMxz,
            calibrator.estimatedMyx,
            calibrator.estimatedMyz,
            calibrator.estimatedMzx,
            calibrator.estimatedMzy,
            calibrator.estimatedCovariance
        )
        return result(probe, simulation, estimate, null, null)
    }

    /**
     * Drives a magnetometer calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the magnetometer estimate.
     */
    fun run(
        calibrator: StaticIntervalMagnetometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveGenerator(calibrator, simulation, options)
        val estimate = estimateOf(
            calibrator.estimatedMagnetometerHardIronX,
            calibrator.estimatedMagnetometerHardIronY,
            calibrator.estimatedMagnetometerHardIronZ,
            calibrator.estimatedMagnetometerSx,
            calibrator.estimatedMagnetometerSy,
            calibrator.estimatedMagnetometerSz,
            calibrator.estimatedMagnetometerMxy,
            calibrator.estimatedMagnetometerMxz,
            calibrator.estimatedMagnetometerMyx,
            calibrator.estimatedMagnetometerMyz,
            calibrator.estimatedMagnetometerMzx,
            calibrator.estimatedMagnetometerMzy,
            calibrator.estimatedMagnetometerCovariance
        )
        return result(probe, simulation, null, null, estimate)
    }

    /**
     * Drives a single sensor magnetometer calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the magnetometer estimate.
     */
    fun run(
        calibrator: SingleSensorStaticIntervalMagnetometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveSingleSensor(calibrator, simulation, options)
        val estimate = estimateOf(
            calibrator.estimatedHardIronX,
            calibrator.estimatedHardIronY,
            calibrator.estimatedHardIronZ,
            calibrator.estimatedSx,
            calibrator.estimatedSy,
            calibrator.estimatedSz,
            calibrator.estimatedMxy,
            calibrator.estimatedMxz,
            calibrator.estimatedMyx,
            calibrator.estimatedMyz,
            calibrator.estimatedMzx,
            calibrator.estimatedMzy,
            calibrator.estimatedCovariance
        )
        return result(probe, simulation, null, null, estimate)
    }

    /**
     * Drives a gyroscope calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the gyroscope estimate.
     */
    fun run(
        calibrator: StaticIntervalGyroscopeCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveGenerator(calibrator, simulation, options)
        val estimate = estimateOf(
            calibrator.estimatedGyroscopeBiasX,
            calibrator.estimatedGyroscopeBiasY,
            calibrator.estimatedGyroscopeBiasZ,
            calibrator.estimatedGyroscopeSx,
            calibrator.estimatedGyroscopeSy,
            calibrator.estimatedGyroscopeSz,
            calibrator.estimatedGyroscopeMxy,
            calibrator.estimatedGyroscopeMxz,
            calibrator.estimatedGyroscopeMyx,
            calibrator.estimatedGyroscopeMyz,
            calibrator.estimatedGyroscopeMzx,
            calibrator.estimatedGyroscopeMzy,
            calibrator.estimatedGyroscopeCovariance
        )
        return result(probe, simulation, null, estimate, null)
    }

    /**
     * Drives an accelerometer and gyroscope calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the accelerometer and gyroscope estimates.
     */
    fun run(
        calibrator: StaticIntervalAccelerometerAndGyroscopeCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveGenerator(calibrator, simulation, options)
        val accelerometer = estimateOf(
            calibrator.estimatedAccelerometerBiasX,
            calibrator.estimatedAccelerometerBiasY,
            calibrator.estimatedAccelerometerBiasZ,
            calibrator.estimatedAccelerometerSx,
            calibrator.estimatedAccelerometerSy,
            calibrator.estimatedAccelerometerSz,
            calibrator.estimatedAccelerometerMxy,
            calibrator.estimatedAccelerometerMxz,
            calibrator.estimatedAccelerometerMyx,
            calibrator.estimatedAccelerometerMyz,
            calibrator.estimatedAccelerometerMzx,
            calibrator.estimatedAccelerometerMzy,
            calibrator.estimatedAccelerometerCovariance
        )
        val gyroscope = estimateOf(
            calibrator.estimatedGyroscopeBiasX,
            calibrator.estimatedGyroscopeBiasY,
            calibrator.estimatedGyroscopeBiasZ,
            calibrator.estimatedGyroscopeSx,
            calibrator.estimatedGyroscopeSy,
            calibrator.estimatedGyroscopeSz,
            calibrator.estimatedGyroscopeMxy,
            calibrator.estimatedGyroscopeMxz,
            calibrator.estimatedGyroscopeMyx,
            calibrator.estimatedGyroscopeMyz,
            calibrator.estimatedGyroscopeMzx,
            calibrator.estimatedGyroscopeMzy,
            calibrator.estimatedGyroscopeCovariance
        )
        return result(probe, simulation, accelerometer, gyroscope, null)
    }

    /**
     * Drives an accelerometer, gyroscope and magnetometer calibrator.
     *
     * @param calibrator calibrator to drive, not started.
     * @param simulation simulated session.
     * @param options run options.
     * @return outcome, with the three estimates.
     */
    fun run(
        calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions = RunOptions()
    ): CalibrationRunResult {
        val probe = driveGenerator(calibrator, simulation, options)
        val accelerometer = estimateOf(
            calibrator.estimatedAccelerometerBiasX,
            calibrator.estimatedAccelerometerBiasY,
            calibrator.estimatedAccelerometerBiasZ,
            calibrator.estimatedAccelerometerSx,
            calibrator.estimatedAccelerometerSy,
            calibrator.estimatedAccelerometerSz,
            calibrator.estimatedAccelerometerMxy,
            calibrator.estimatedAccelerometerMxz,
            calibrator.estimatedAccelerometerMyx,
            calibrator.estimatedAccelerometerMyz,
            calibrator.estimatedAccelerometerMzx,
            calibrator.estimatedAccelerometerMzy,
            calibrator.estimatedAccelerometerCovariance
        )
        val gyroscope = estimateOf(
            calibrator.estimatedGyroscopeBiasX,
            calibrator.estimatedGyroscopeBiasY,
            calibrator.estimatedGyroscopeBiasZ,
            calibrator.estimatedGyroscopeSx,
            calibrator.estimatedGyroscopeSy,
            calibrator.estimatedGyroscopeSz,
            calibrator.estimatedGyroscopeMxy,
            calibrator.estimatedGyroscopeMxz,
            calibrator.estimatedGyroscopeMyx,
            calibrator.estimatedGyroscopeMyz,
            calibrator.estimatedGyroscopeMzx,
            calibrator.estimatedGyroscopeMzy,
            calibrator.estimatedGyroscopeCovariance
        )
        val magnetometer = estimateOf(
            calibrator.estimatedMagnetometerHardIronX,
            calibrator.estimatedMagnetometerHardIronY,
            calibrator.estimatedMagnetometerHardIronZ,
            calibrator.estimatedMagnetometerSx,
            calibrator.estimatedMagnetometerSy,
            calibrator.estimatedMagnetometerSz,
            calibrator.estimatedMagnetometerMxy,
            calibrator.estimatedMagnetometerMxz,
            calibrator.estimatedMagnetometerMyx,
            calibrator.estimatedMagnetometerMyz,
            calibrator.estimatedMagnetometerMzx,
            calibrator.estimatedMagnetometerMzy,
            calibrator.estimatedMagnetometerCovariance
        )
        return result(probe, simulation, accelerometer, gyroscope, magnetometer)
    }

    private fun result(
        probe: Probe,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        accelerometer: SensorEstimate?,
        gyroscope: SensorEstimate?,
        magnetometer: SensorEstimate?
    ) = CalibrationRunResult(
        probe.completed,
        probe.errorReason,
        probe.readyToSolve,
        probe.fedSamples,
        if (probe.completed) accelerometer else null,
        if (probe.completed) gyroscope else null,
        if (probe.completed) magnetometer else null,
        CalibrationTruth.fromErrorModel(simulation.errors),
        simulation
    )

    private fun <C : StaticIntervalWithMeasurementGeneratorCalibrator<C, I>, I,
            P : CalibrationMeasurementGeneratorProcessor<I>> driveGenerator(
        calibrator: BaseStaticIntervalWithMeasurementGeneratorCalibrator<C, I, P>,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions
    ): Probe {
        val probe = Probe()
        calibrator.solveExecutor = Executor { it.run() }
        calibrator.callbackHandler = Handler(Looper.getMainLooper())

        val previousCompleted = calibrator.calibrationCompletedListener
        calibrator.calibrationCompletedListener =
            StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener<C> {
                probe.completed = true
                previousCompleted?.onCalibrationCompleted(it)
            }
        val previousError = calibrator.errorListener
        calibrator.errorListener =
            StaticIntervalWithMeasurementGeneratorCalibrator.OnErrorListener<C> { c, reason ->
                probe.errorReason = reason
                previousError?.onError(c, reason)
            }
        val previousReady = calibrator.readyToSolveCalibrationListener
        calibrator.readyToSolveCalibrationListener =
            StaticIntervalWithMeasurementGeneratorCalibrator.OnReadyToSolveCalibrationListener<C> {
                probe.readyToSolve = true
                previousReady?.onReadyToSolveCalibration(it)
            }

        val generator = fieldValue(calibrator, "generator")
        val processor = fieldValue(generator, "processor")
        val feeder = Feeder(processor, reportedBias(simulation, options))

        if (options.autoTune) {
            calibrator.windowSize = windowSize(simulation)
            calibrator.initialStaticSamples = initialStaticSamples(simulation)
            val generatorProcessor = processor as CalibrationMeasurementGeneratorProcessor<*>
            generatorProcessor.minStaticSamples = minStaticSamples(simulation)
            generatorProcessor.maxDynamicSamples = maxDynamicSamples(simulation)
        }
        setRunning(calibrator, true)
        for (sample in simulation.samples) {
            if (!calibrator.running) {
                break
            }
            feeder.feed(sample)
            probe.fedSamples++
        }
        if (calibrator.running) {
            calibrator.stop()
        }
        if (calibrator.isReadyToSolveCalibration && !probe.completed &&
            probe.errorReason == null && !calibrator.solveCalibrationWhenEnoughMeasurements
        ) {
            calibrator.calibrate()
        }
        probe.readyToSolve = calibrator.isReadyToSolveCalibration
        return probe
    }

    private fun <C : SingleSensorStaticIntervalCalibrator<C, R, I, U, M, T>, R,
            I : IntervalDetector<I, *, U, M, T, *, *>, U : Enum<*>, M : Measurement<U>,
            T : Triad<U, M, T>> driveSingleSensor(
        calibrator: SingleSensorStaticIntervalCalibrator<C, R, I, U, M, T>,
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions
    ): Probe {
        val probe = Probe()
        calibrator.solveExecutor = Executor { it.run() }
        calibrator.callbackHandler = Handler(Looper.getMainLooper())

        val previousCompleted = calibrator.calibrationCompletedListener
        calibrator.calibrationCompletedListener =
            SingleSensorStaticIntervalCalibrator.OnCalibrationCompletedListener<C> {
                probe.completed = true
                previousCompleted?.onCalibrationCompleted(it)
            }
        val previousError = calibrator.errorListener
        calibrator.errorListener =
            SingleSensorStaticIntervalCalibrator.OnErrorListener<C> { c, reason ->
                probe.errorReason = reason
                previousError?.onError(c, reason)
            }
        val previousReady = calibrator.readyToSolveCalibrationListener
        calibrator.readyToSolveCalibrationListener =
            SingleSensorStaticIntervalCalibrator.OnReadyToSolveCalibrationListener<C> {
                probe.readyToSolve = true
                previousReady?.onReadyToSolveCalibration(it)
            }

        val detector = fieldValue(calibrator, "intervalDetector")
        val collector = fieldValue(detector, "collector")
        val listener = fieldValue(detector, "measurementListener")
        val feeder = Feeder(SingleSensorSink(collector, listener), reportedBias(simulation, options))

        if (options.autoTune) {
            calibrator.windowSize = windowSize(simulation)
            calibrator.initialStaticSamples = initialStaticSamples(simulation)
        }
        setRunning(calibrator, true)
        for (sample in simulation.samples) {
            if (!calibrator.running) {
                break
            }
            feeder.feed(sample)
            probe.fedSamples++
        }
        if (calibrator.running) {
            calibrator.stop()
        }
        if (calibrator.isReadyToSolveCalibration && !probe.completed &&
            probe.errorReason == null && !calibrator.solveCalibrationWhenEnoughMeasurements
        ) {
            calibrator.calibrate()
        }
        probe.readyToSolve = calibrator.isReadyToSolveCalibration
        return probe
    }

    private fun windowSize(simulation: StaticIntervalSimulator.StaticIntervalSimulation): Int {
        val size = (WINDOW_SECONDS * simulation.sampleRateHz).toInt().coerceAtLeast(MIN_WINDOW)
        return if (size % 2 == 0) size + 1 else size
    }

    private fun initialStaticSamples(
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ) = (0.5 * simulation.trajectory.initialStaticSeconds * simulation.sampleRateHz).toInt()

    private fun minStaticSamples(
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ) = simulation.sampleRateHz

    private fun maxDynamicSamples(
        simulation: StaticIntervalSimulator.StaticIntervalSimulation
    ) = (3.0 * simulation.trajectory.dynamicSeconds * simulation.sampleRateHz).toInt()

    private fun reportedBias(
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        options: RunOptions
    ) = if (options.reportAndroidBias) {
        ReportedBias(
            simulation.errors.accelerometerBias,
            simulation.errors.gyroscopeBias,
            simulation.errors.magnetometerBias
        )
    } else {
        null
    }

    private fun estimateOf(
        biasX: Double?,
        biasY: Double?,
        biasZ: Double?,
        sx: Double?,
        sy: Double?,
        sz: Double?,
        mxy: Double?,
        mxz: Double?,
        myx: Double?,
        myz: Double?,
        mzx: Double?,
        mzy: Double?,
        covariance: Matrix?
    ): SensorEstimate? {
        if (biasX == null || biasY == null || biasZ == null || sx == null || sy == null ||
            sz == null
        ) {
            return null
        }
        return SensorEstimate(
            doubleArrayOf(biasX, biasY, biasZ),
            doubleArrayOf(
                sx, mxy ?: 0.0, mxz ?: 0.0,
                myx ?: 0.0, sy, myz ?: 0.0,
                mzx ?: 0.0, mzy ?: 0.0, sz
            ),
            covariance
        )
    }

    private fun setRunning(calibrator: Any, value: Boolean) {
        val field = findField(calibrator.javaClass, "running")
        field.setBoolean(calibrator, value)
    }

    private fun fieldValue(target: Any, name: String): Any {
        val field = findField(target.javaClass, name)
        return requireNotNull(field.get(target)) { "$name of ${target.javaClass} is null" }
    }

    private fun findField(type: Class<*>, name: String): Field {
        var current: Class<*>? = type
        while (current != null) {
            try {
                return current.getDeclaredField(name).also { it.isAccessible = true }
            } catch (ignore: NoSuchFieldException) {
                current = current.superclass
            }
        }
        throw NoSuchFieldException("$name not found in $type")
    }

    /**
     * Options of a calibration run.
     *
     * @property reportAndroidBias when true, the measurements carry, as the uncalibrated Android
     * sensors do, the true bias of the error model as the bias that Android itself removed
     * (`bx, by, bz` and hard iron), so `InitialBiasSeeder` seeds the initial bias of the
     * calibrator from it. When false the bias is not reported and the seeded value is zero. The
     * measured values are the same in both cases.
     * @property autoTune when true, the detection parameters that count samples are scaled to the
     * sampling rate and the session before running, because their defaults (`windowSize` 101,
     * `initialStaticSamples` 5000, `minStaticSamples` 202 and `maxDynamicSamples` 3030) are a
     * fixed number of samples that does not suit 50, 200 and 500 Hz alike: `windowSize` of 0.4 s
     * (odd, at least 11 samples), `initialStaticSamples` of half the first static period,
     * `minStaticSamples` of 1 s and `maxDynamicSamples` of three times the rotation duration.
     * When false the calibrator is run with the values it already has.
     */
    class RunOptions(
        val reportAndroidBias: Boolean = false,
        val autoTune: Boolean = true
    )

    /**
     * Estimate of one sensor, in the NED frame and calibrator units.
     *
     * @property bias estimated bias (m/s², rad/s) or hard iron (tesla) `[x, y, z]`.
     * @property scaleAndCrossCoupling estimated `M = S + C` row-major 3x3 (unit-less): diagonal
     * scale factors, off-diagonal cross-couplings. Values the calibrator does not estimate are 0.
     * @property covariance covariance matrix reported by the calibrator, or null. When the bias is
     * estimated, its first three diagonal elements are the bias variances.
     */
    class SensorEstimate(
        val bias: DoubleArray,
        val scaleAndCrossCoupling: DoubleArray,
        val covariance: Matrix?
    ) {
        /**
         * Gets the bias error against the truth.
         *
         * @param truth injected values.
         * @return `estimated - true` per axis.
         */
        fun biasError(truth: SensorTruth) = DoubleArray(3) { bias[it] - truth.bias[it] }

        /**
         * Gets the largest absolute bias error against the truth.
         *
         * @param truth injected values.
         * @return largest absolute component of [biasError].
         */
        fun maxBiasError(truth: SensorTruth) = biasError(truth).maxOf { abs(it) }

        /**
         * Gets the error of `M` against the truth.
         *
         * @param truth injected values.
         * @return `estimated - true` for the 9 row-major elements.
         */
        fun scaleAndCrossCouplingError(truth: SensorTruth) =
            DoubleArray(9) { scaleAndCrossCoupling[it] - truth.scaleAndCrossCoupling[it] }

        /**
         * Gets the largest absolute error of `M` against the truth.
         *
         * @param truth injected values.
         * @return largest absolute component of [scaleAndCrossCouplingError].
         */
        fun maxScaleAndCrossCouplingError(truth: SensorTruth) =
            scaleAndCrossCouplingError(truth).maxOf { abs(it) }

        /**
         * Gets the standard deviation of one covariance diagonal element.
         *
         * @param index index in the covariance diagonal (for an estimated bias: `bx, by, bz, sx,
         * sy, sz, mxy, mxz, myx, myz, mzx, mzy`).
         * @return square root of the diagonal element, or null if there is no covariance or
         * [index] is out of range.
         */
        fun standardDeviation(index: Int): Double? {
            val c = covariance ?: return null
            if (index < 0 || index >= c.rows || index >= c.columns) {
                return null
            }
            return sqrt(c.getElementAt(index, index))
        }
    }

    /**
     * Injected error of one sensor, in the NED frame and calibrator units.
     *
     * @property bias injected bias (m/s², rad/s) or hard iron (tesla) `[x, y, z]`.
     * @property scaleAndCrossCoupling injected `M = S + C` row-major 3x3 (unit-less).
     */
    class SensorTruth(val bias: DoubleArray, val scaleAndCrossCoupling: DoubleArray)

    /**
     * Injected errors of the three sensors, converted to what calibrators estimate.
     *
     * @property accelerometer accelerometer truth.
     * @property gyroscope gyroscope truth.
     * @property magnetometer magnetometer truth (hard iron in tesla).
     */
    class CalibrationTruth(
        val accelerometer: SensorTruth,
        val gyroscope: SensorTruth,
        val magnetometer: SensorTruth
    ) {
        companion object {
            // device index of each NED axis and its sign: x <-> y, z negated
            private val PERMUTATION = intArrayOf(1, 0, 2)
            private val SIGN = doubleArrayOf(1.0, 1.0, -1.0)

            /**
             * Converts the device frame error model into the NED frame values calibrators
             * estimate: bias `P b` and `M = P (S + C) P` with `P` the ENU/NED permutation (swap x
             * and y, negate z). Magnetometer bias is converted from µT to tesla.
             *
             * @param errors error model injected by the simulator.
             * @return equivalent truth.
             */
            fun fromErrorModel(errors: ImuErrorModel) = CalibrationTruth(
                SensorTruth(
                    bias(errors.accelerometerBias, 1.0),
                    matrix(errors.accelerometerScaleFactor, errors.accelerometerCrossCoupling)
                ),
                SensorTruth(
                    bias(errors.gyroscopeBias, 1.0),
                    matrix(errors.gyroscopeScaleFactor, errors.gyroscopeCrossCoupling)
                ),
                SensorTruth(
                    bias(errors.magnetometerBias, MICROTESLA_TO_TESLA),
                    matrix(errors.magnetometerScaleFactor, errors.magnetometerCrossCoupling)
                )
            )

            private fun bias(device: DoubleArray, factor: Double) =
                DoubleArray(3) { SIGN[it] * device[PERMUTATION[it]] * factor }

            private fun matrix(scale: DoubleArray, coupling: DoubleArray) = DoubleArray(9) {
                val i = it / 3
                val j = it % 3
                val di = PERMUTATION[i]
                val dj = PERMUTATION[j]
                val value = coupling[di * 3 + dj] + if (di == dj) scale[di] else 0.0
                SIGN[i] * SIGN[j] * value
            }
        }
    }

    /**
     * Outcome of a calibration run.
     *
     * @property solved true if the calibrator notified a completed calibration.
     * @property errorReason error notified by the calibrator (for instance during initialization,
     * or because solving was numerically unstable), or null.
     * @property readyToSolve true if the calibrator collected enough measurements.
     * @property fedSamples number of simulated samples pushed before the calibrator stopped
     * collecting measurements.
     * @property accelerometer accelerometer estimate, or null if not solved or not estimated by
     * the calibrator.
     * @property gyroscope gyroscope estimate, or null if not solved or not estimated by the
     * calibrator.
     * @property magnetometer magnetometer estimate, or null if not solved or not estimated by the
     * calibrator.
     * @property truth injected errors in the units of the estimates.
     * @property simulation simulated session that was used.
     */
    class CalibrationRunResult(
        val solved: Boolean,
        val errorReason: CalibratorErrorReason?,
        val readyToSolve: Boolean,
        val fedSamples: Int,
        val accelerometer: SensorEstimate?,
        val gyroscope: SensorEstimate?,
        val magnetometer: SensorEstimate?,
        val truth: CalibrationTruth,
        val simulation: StaticIntervalSimulator.StaticIntervalSimulation
    )

    private class Probe {
        var completed = false
        var errorReason: CalibratorErrorReason? = null
        var readyToSolve = false
        var fedSamples = 0
    }

    private class ReportedBias(
        val accelerometer: DoubleArray,
        val gyroscope: DoubleArray,
        val magnetometer: DoubleArray
    )

    private class SingleSensorSink(val collector: Any, val listener: Any)

    /**
     * Converts simulated samples into sensor measurements and pushes them to the right place.
     */
    private class Feeder(private val target: Any, private val bias: ReportedBias?) {

        private val accelerometer = AccelerometerSensorMeasurement()
        private val gyroscope = GyroscopeSensorMeasurement()
        private val magnetometer = MagnetometerSensorMeasurement()

        fun feed(sample: SimulatedSample) {
            when (target) {
                is AccelerometerMeasurementGeneratorProcessor -> {
                    target.processAccelerometerMeasurement(accelerometer(sample, bias))
                }
                is MagnetometerMeasurementGeneratorProcessor -> {
                    target.processMagnetometerMeasurement(magnetometer(sample, bias))
                    target.processAccelerometerMeasurement(accelerometer(sample, bias))
                }
                is GyroscopeMeasurementGeneratorProcessor -> {
                    target.processGyroscopeMeasurement(gyroscope(sample, bias))
                    target.processAccelerometerMeasurement(accelerometer(sample, bias))
                }
                is AccelerometerAndGyroscopeMeasurementGeneratorProcessor -> {
                    target.processGyroscopeMeasurement(gyroscope(sample, bias))
                    target.processAccelerometerMeasurement(accelerometer(sample, bias))
                }
                is AccelerometerGyroscopeAndMagnetometerMeasurementGeneratorProcessor -> {
                    target.processGyroscopeMeasurement(gyroscope(sample, bias))
                    target.processMagnetometerMeasurement(magnetometer(sample, bias))
                    target.processAccelerometerMeasurement(accelerometer(sample, bias))
                }
                is SingleSensorSink -> feedDetector(target, sample, bias)
                else -> throw IllegalArgumentException("unsupported target ${target.javaClass}")
            }
        }

        @Suppress("UNCHECKED_CAST")
        private fun feedDetector(sink: SingleSensorSink, sample: SimulatedSample, bias: ReportedBias?) {
            // the detector is the one of an accelerometer or of a magnetometer calibrator
            if (sink.collector.javaClass.simpleName.startsWith("Magnetometer")) {
                val listener = sink.listener as SensorCollector.OnMeasurementListener<
                        MagnetometerSensorMeasurement, *>
                invoke<MagnetometerSensorMeasurement, MagnetometerSensorCollector>(listener, sink.collector, magnetometer(sample, bias))
            } else {
                val listener = sink.listener as SensorCollector.OnMeasurementListener<
                        AccelerometerSensorMeasurement, *>
                invoke<AccelerometerSensorMeasurement, AccelerometerSensorCollector>(listener, sink.collector, accelerometer(sample, bias))
            }
        }

        @Suppress("UNCHECKED_CAST")
        private fun <M : SensorMeasurement<M>, C : SensorCollector<M, C>> invoke(
            listener: SensorCollector.OnMeasurementListener<M, *>,
            collector: Any,
            measurement: M
        ) {
            (listener as SensorCollector.OnMeasurementListener<M, C>)
                .onMeasurement(collector as C, measurement)
        }

        private fun accelerometer(sample: SimulatedSample, bias: ReportedBias?): AccelerometerSensorMeasurement {
            val m = accelerometer
            m.ax = sample.accelerometer[0].toFloat()
            m.ay = sample.accelerometer[1].toFloat()
            m.az = sample.accelerometer[2].toFloat()
            m.timestamp = sample.timestampNs
            m.bx = bias?.accelerometer?.get(0)?.toFloat()
            m.by = bias?.accelerometer?.get(1)?.toFloat()
            m.bz = bias?.accelerometer?.get(2)?.toFloat()
            return m
        }

        private fun gyroscope(sample: SimulatedSample, bias: ReportedBias?): GyroscopeSensorMeasurement {
            val m = gyroscope
            m.wx = sample.gyroscope[0].toFloat()
            m.wy = sample.gyroscope[1].toFloat()
            m.wz = sample.gyroscope[2].toFloat()
            m.timestamp = sample.timestampNs
            m.bx = bias?.gyroscope?.get(0)?.toFloat()
            m.by = bias?.gyroscope?.get(1)?.toFloat()
            m.bz = bias?.gyroscope?.get(2)?.toFloat()
            return m
        }

        private fun magnetometer(sample: SimulatedSample, bias: ReportedBias?): MagnetometerSensorMeasurement {
            val m = magnetometer
            m.bx = sample.magnetometer[0].toFloat()
            m.by = sample.magnetometer[1].toFloat()
            m.bz = sample.magnetometer[2].toFloat()
            m.timestamp = sample.timestampNs
            m.hardIronX = bias?.magnetometer?.get(0)?.toFloat()
            m.hardIronY = bias?.magnetometer?.get(1)?.toFloat()
            m.hardIronZ = bias?.magnetometer?.get(2)?.toFloat()
            return m
        }
    }
}
