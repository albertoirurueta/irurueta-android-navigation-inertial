/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.calibration

import android.content.Context
import android.os.Handler
import android.util.Log
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationSolvingStartedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnDynamicIntervalDetectedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnDynamicIntervalSkippedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnErrorListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationStartedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnReadyToSolveCalibrationListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStaticIntervalDetectedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStaticIntervalSkippedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStoppedListener
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.CalibrationMeasurementGenerator
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.CalibrationMeasurementGeneratorProcessor
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector
import com.irurueta.units.Acceleration
import com.irurueta.navigation.NavigationException
import com.irurueta.units.Time
import java.util.concurrent.Executor

/**
 * Base class for static interval calibrators, which detects static period of accelerometer
 * measurements along with other sensors (if needed) to solve calibration.
 *
 * @property context Android context.
 * @property accelerometerSensorType One of the supported accelerometer sensor types.
 * @property accelerometerSensorDelay Delay of sensor between samples.
 * @property solveCalibrationWhenEnoughMeasurements true to automatically solve calibration once
 * enough measurements are available, false otherwise.
 * @property initializationStartedListener listener to notify when initialization starts.
 * @property initializationCompletedListener listener to notify when initialization completes.
 * @property errorListener listener to notify errors.
 * @property staticIntervalDetectedListener listener to notify when a static interval is detected.
 * @property dynamicIntervalDetectedListener listener to notify when a dynamic interval is detected.
 * @property staticIntervalSkippedListener listener to notify when a static interval is skipped if
 * its duration is too short.
 * @property dynamicIntervalSkippedListener listener to notify when a dynamic interval is skipped if
 * its duration is too long.
 * @property readyToSolveCalibrationListener listener to notify when enough measurements have been
 * collected and calibrator is ready to solve calibration.
 * @property calibrationSolvingStartedListener listener to notify when calibration solving starts.
 * @property calibrationCompletedListener listener to notify when calibration solving completes.
 * @property stoppedListener listener to notify when calibrator is stopped.
 * @param C an implementation of [StaticIntervalWithMeasurementGeneratorCalibrator].
 * @param I type of input data to be processed by internal generator.
 * @param P type of processor to be used by internal generator.
 */
abstract class BaseStaticIntervalWithMeasurementGeneratorCalibrator<
        C : StaticIntervalWithMeasurementGeneratorCalibrator<C, I>,
        I,
        P : CalibrationMeasurementGeneratorProcessor<I>>(
    override val context: Context,
    override val accelerometerSensorType: AccelerometerSensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    override val accelerometerSensorDelay: SensorDelay = SensorDelay.FASTEST,
    override val solveCalibrationWhenEnoughMeasurements: Boolean = true,
    override var initializationStartedListener: OnInitializationStartedListener<C>? = null,
    override var initializationCompletedListener: OnInitializationCompletedListener<C>? = null,
    override var errorListener: OnErrorListener<C>? = null,
    override var staticIntervalDetectedListener: OnStaticIntervalDetectedListener<C>? = null,
    override var dynamicIntervalDetectedListener: OnDynamicIntervalDetectedListener<C>? = null,
    override var staticIntervalSkippedListener: OnStaticIntervalSkippedListener<C>? = null,
    override var dynamicIntervalSkippedListener: OnDynamicIntervalSkippedListener<C>? = null,
    override var readyToSolveCalibrationListener: OnReadyToSolveCalibrationListener<C>? = null,
    override var calibrationSolvingStartedListener: OnCalibrationSolvingStartedListener<C>? = null,
    override var calibrationCompletedListener: OnCalibrationCompletedListener<C>? = null,
    override var stoppedListener: OnStoppedListener<C>? = null
) : StaticIntervalWithMeasurementGeneratorCalibrator<C, I> {

    /**
     * Internal generator to generate measurements for calibration.
     */
    protected abstract val generator: CalibrationMeasurementGenerator<I, P>

    /**
     * Indicates whether enough measurements have been picked at static intervals so that the
     * calibration process can be solved.
     */
    abstract override val isReadyToSolveCalibration: Boolean

    /**
     * Indicates whether calibrator is running, that is, collecting measurements.
     * While calibrator is running, calibrator parameters cannot be changed.
     * Once enough measurements are collected and calibrator stops automatically, this is false and
     * calibration can be solved with [calibrate] without calling [stop].
     */
    @Volatile
    override var running: Boolean = false
        protected set

    private val solveDispatcher = CalibrationSolveDispatcher()

    private val solveLock = Any()

    private val solveToken = ThreadLocal<Int>()

    /**
     * Indicates whether a calibration solve is currently in progress. A solve discarded by
     * [stop] is not in progress.
     * While solving, calibrator cannot be started and [solveExecutor] and [callbackHandler]
     * cannot be changed.
     */
    val isSolving: Boolean
        get() = solveDispatcher.solving

    /**
     * Gets or sets the executor where the (potentially slow) calibration solving is run, so that
     * the thread where results are notified is never blocked.
     * By default a single daemon thread is used, which is created on demand and released when
     * calibrator is stopped while idle.
     *
     * @throws IllegalStateException if set while a solve is in progress.
     */
    var solveExecutor: Executor
        get() = solveDispatcher.executor
        @Throws(IllegalStateException::class)
        set(value) {
            solveDispatcher.executor = value
        }

    /**
     * Gets or sets the handler where ready to solve, stopped, solving started, completed and
     * error (when solving) events are notified. By default it is bound to the main looper.
     *
     * @throws IllegalStateException if set while a solve is in progress.
     */
    var callbackHandler: Handler
        get() = solveDispatcher.handler
        @Throws(IllegalStateException::class)
        set(value) {
            solveDispatcher.handler = value
        }

    /**
     * Gets or sets length of number of samples to keep within the window being processed to
     * determine instantaneous sensor noise level during initialization of the internal calibrator
     * measurement generator. Window size must always be larger than allowed minimum value, which
     * is 2 and must have an odd value.
     *
     * @throws IllegalArgumentException if provided value is not valid.
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var windowSize
        get() = generator.windowSize
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            check(!running)
            generator.windowSize = value
        }

    /**
     * Gets or sets number of samples to be processed initially by the internal
     * measurement generator, while keeping the sensor static in order to find the base noise level
     * when device is static.
     *
     * @throws IllegalArgumentException if provided value is less than
     * [TriadStaticIntervalDetector.MINIMUM_INITIAL_STATIC_SAMPLES].
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var initialStaticSamples
        get() = generator.initialStaticSamples
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            check(!running)
            generator.initialStaticSamples = value
        }

    /**
     * Gets or sets factor to be applied to detected base noise level in order to determine a
     * threshold for static/dynamic period changes. This factor is unit-less.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var thresholdFactor
        get() = generator.thresholdFactor
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            check(!running)
            generator.thresholdFactor = value
        }

    /**
     * Gets or sets factor to determine that a sudden movement has occurred during initialization if
     * instantaneous noise level exceeds accumulated noise level by this factor amount. This factor
     * is unit-less.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var instantaneousNoiseLevelFactor
        get() = generator.instantaneousNoiseLevelFactor
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            check(!running)
            generator.instantaneousNoiseLevelFactor = value
        }

    /**
     * Gets or sets overall absolute threshold to determine whether there has been excessive motion
     * during the whole initialization phase. Failure will be detected if estimated base noise level
     * exceeds this threshold when initialization completes.
     *
     * This raw value is variance based, like the base noise level it is compared with: the norm of the
     * per-axis variances, `sqrt(varX^2 + varY^2 + varZ^2)`, over the initial static samples (in the
     * squared sensor unit, e.g. (m/s^2)^2 for acceleration). It defaults to
     * `TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD` (`Double.MAX_VALUE`),
     * i.e. no limit.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var baseNoiseLevelAbsoluteThreshold
        get() = generator.baseNoiseLevelAbsoluteThreshold
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            check(!running)
            generator.baseNoiseLevelAbsoluteThreshold = value
        }

    /**
     * Gets or sets overall absolute threshold to determine whether there has been excessive motion
     * during the whole initialization phase. Failure will be detected if estimated base noise level
     * exceeds this threshold when initialization completes.
     *
     * The measurement is the square root of the raw `baseNoiseLevelAbsoluteThreshold`, expressed in
     * the sensor unit (for example m/s^2 for acceleration), so by default it reads
     * `sqrt(Double.MAX_VALUE)`.
     * Setting it stores the square of the provided value as the raw threshold.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var baseNoiseLevelAbsoluteThresholdAsMeasurement
        get() = generator.baseNoiseLevelAbsoluteThresholdAsMeasurement
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            check(!running)
            generator.baseNoiseLevelAbsoluteThresholdAsMeasurement = value
        }

    /**
     * Gets overall absolute threshold to determine whether there has been excessive motion during
     * the whole initialization phase. Failure will be detected if estimated base noise level
     * exceeds this threshold when initialization completes.
     *
     * The measurement is the square root of the raw `baseNoiseLevelAbsoluteThreshold`, expressed in
     * the sensor unit (for example m/s^2 for acceleration), so by default it reads
     * `sqrt(Double.MAX_VALUE)`.
     *
     * @param result instance where result will be stored.
     */
    override fun getBaseNoiseLevelAbsoluteThresholdAsMeasurement(result: Acceleration) {
        generator.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(result)
    }

    /**
     * Gets accelerometer measurement base noise level that has been detected during initialization
     * expressed in meters per squared second (m/s^2).
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerBaseNoiseLevel
        get() = generator.accelerometerBaseNoiseLevel

    /**
     * Gets accelerometer measurement base noise level that has been detected during initialization.
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerBaseNoiseLevelAsMeasurement
        get() = generator.accelerometerBaseNoiseLevelAsMeasurement

    /**
     * Gets sensor measurement base noise level that has been detected during initialization.
     * This is only available once detector completes initialization.
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    override fun getAccelerometerBaseNoiseLevelAsMeasurement(result: Acceleration): Boolean {
        return generator.getAccelerometerBaseNoiseLevelAsMeasurement(result)
    }

    /**
     * Gets measurement base noise level PSD (Power Spectral Density) expressed in (m^2 * s^-3).
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerBaseNoiseLevelPsd
        get() = generator.accelerometerBaseNoiseLevelPsd

    /**
     * Gets measurement base noise level root PSD (Power Spectral Density) expressed
     * in (m * s^-1.5).
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerBaseNoiseLevelRootPsd
        get() = generator.accelerometerBaseNoiseLevelRootPsd

    /**
     * Gets estimated threshold to determine static/dynamic period changes expressed in meters per
     * squared second (m/s^2).
     * This is only available once internal generator completes initialization.
     */
    override val threshold
        get() = generator.threshold

    /**
     * Gets estimated threshold to determine static/dynamic period changes.
     * This is only available once internal generator completes initialization.
     */
    override val thresholdAsMeasurement
        get() = generator.thresholdAsMeasurement

    /**
     * Gets estimated threshold to determine static/dynamic period changes.
     * This is only available once internal generator completes initialization.
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    override fun getThresholdAsMeasurement(result: Acceleration): Boolean {
        return generator.getThresholdAsMeasurement(result)
    }

    /**
     * Gets number of samples that have been processed in a static period so far.
     */
    override val processedStaticSamples
        get() = generator.processedStaticSamples

    /**
     * Gets number of samples that have been processed in a dynamic period so far.
     */
    override val processedDynamicSamples
        get() = generator.processedDynamicSamples

    /**
     * Indicates whether last static interval must be skipped.
     */
    override val isStaticIntervalSkipped
        get() = generator.isStaticIntervalSkipped

    /**
     * Indicates whether last dynamic interval must be skipped.
     */
    override val isDynamicIntervalSkipped
        get() = generator.isDynamicIntervalSkipped

    /**
     * Gets average time interval between accelerometer samples expressed in seconds (s).
     * This is only available once the internal generator completes initialization.
     */
    override val accelerometerAverageTimeInterval
        get() = generator.accelerometerAverageTimeInterval

    /**
     * Gets average time interval between accelerometer samples.
     * This is only available once the internal generator completes initialization.
     */
    override val accelerometerAverageTimeIntervalAsTime
        get() = generator.accelerometerAverageTimeIntervalAsTime

    /**
     * Gets average time interval between accelerometer measurements.
     * This is only available once the internal generator completes initialization.
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    override fun getAccelerometerAverageTimeIntervalAsTime(result: Time): Boolean {
        return generator.getAccelerometerAverageTimeIntervalAsTime(result)
    }

    /**
     * Gets estimated variance of time interval between accelerometer measurements expressed in
     * squared seconds (s^2).
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerTimeIntervalVariance
        get() = generator.accelerometerTimeIntervalVariance

    /**
     * Gets estimated standard deviation of time interval between accelerometer measurements
     * expressed in seconds (s).
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerTimeIntervalStandardDeviation
        get() = generator.accelerometerTimeIntervalStandardDeviation

    /**
     * Gets estimated standard deviation of time interval between accelerometer measurements.
     * This is only available once internal generator completes initialization.
     */
    override val accelerometerTimeIntervalStandardDeviationAsTime
        get() = generator.accelerometerTimeIntervalStandardDeviationAsTime

    /**
     * Gets estimated standard deviation of time interval between accelerometer measurements.
     * This is only available once internal generator completes initialization.
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    override fun getAccelerometerTimeIntervalStandardDeviationAsTime(result: Time): Boolean {
        return generator.getAccelerometerTimeIntervalStandardDeviationAsTime(result)
    }

    /**
     * Gets minimum number of required measurements to start calibration.
     * Each time that the device is kept static, a new measurement is collected.
     * When the required number of measurements is collected, calibration can start.
     */
    abstract override val minimumRequiredMeasurements: Int

    /**
     * Required number of measurements to be collected before calibration can start.
     * The number of required measurements must be greater than [minimumRequiredMeasurements],
     * otherwise at least [minimumRequiredMeasurements] will be collected before calibration can
     * start.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws IllegalStateException if calibrator is currently running.
     */
    override var requiredMeasurements: Int = 0
        @Throws(IllegalArgumentException::class, IllegalStateException::class)
        set(value) {
            require(value > 0)
            check(!running)
            field = value
        }

    /**
     * Number of accelerometer measurements that have been processed.
     */
    override val numberOfProcessedAccelerometerMeasurements
        get() = generator.numberOfProcessedAccelerometerMeasurements

    /**
     * Starts calibrator.
     * This method starts collecting sensor measurements.
     * When calibrator is started, it begins with an initialization stage where sensor noise
     * is estimated while device remains static.
     * Once initialization is completed, calibrator determines intervals where device remains static
     * when device has different poses, so that measurements are collected to solve calibration.
     * If [solveCalibrationWhenEnoughMeasurements] is true, calibration is automatically solved
     * once enough measurements are collected, otherwise a call to [calibrate] must be done to solve
     * calibration.
     *
     * Starting is atomic: if it fails, calibrator is left stopped, with nothing registered.
     *
     * @throws IllegalStateException if calibrator is already running, a calibration solve is in
     * progress or a sensor is missing.
     */
    @Throws(IllegalStateException::class)
    override fun start() {
        check(!running)
        check(!isSolving)

        // a cancelled solve that is still executing cannot publish into this run
        synchronized(solveLock) {
            reset()
        }

        running = true
        try {
            generator.start()
        } catch (e: Exception) {
            // start must be atomic: leave nothing running or registered
            generator.stop()
            running = false
            throw e
        }
    }

    /**
     * Stops calibrator.
     * When this is called, no more sensor measurements are collected.
     * If a calibration solve is in progress, its result is discarded and neither completion nor
     * error is notified.
     * The discarded solve is not considered in progress anymore, so calibrator can be started
     * again right away (a discarded solve that is already executing finishes silently).
     * The default solve executor is released when idle.
     */
    override fun stop() {
        // a solve in progress is discarded: its result is never notified nor exposed
        synchronized(solveLock) {
            val discarded = isSolving
            solveDispatcher.cancel()
            if (discarded) {
                discardSolveResults()
            }
        }
        internalStop(false)
        solveDispatcher.shutdownIfIdle()
    }

    /**
     * Starts solving calibration using collected measurements on [solveExecutor], so that the
     * calling thread is not blocked.
     * This must be explicitly called after enough measurements are collected if
     * [solveCalibrationWhenEnoughMeasurements] is false.
     * Solving started, completion and numerical errors are notified on [callbackHandler] using
     * [calibrationSolvingStartedListener], [calibrationCompletedListener] and [errorListener].
     * Calibration can be solved whenever enough measurements have been collected and calibrator is
     * not collecting measurements anymore (either because [stop] was called or because calibrator
     * automatically stopped once enough measurements were collected), without needing to call
     * [stop] first.
     *
     * @return true when solving has been started. Its outcome is notified using listeners.
     *
     * @throws IllegalStateException if calibrator is still collecting measurements ([running]),
     * not enough measurements have been collected or a solve is already in progress, or if no
     * suitable internal calibrator can be built with current settings (for instance when gravity
     * norm or location is still unknown).
     */
    @Throws(IllegalStateException::class)
    override fun calibrate(): Boolean {
        check(!running)
        check(isReadyToSolveCalibration)
        check(!isSolving)

        return solve()
    }

    /**
     * Solves calibration on [solveExecutor] while keeping track that a solve is in progress, so
     * that it cannot be reentered nor calibrator started meanwhile.
     *
     * @return true if solving has been started, false if a solve was already in progress.
     */
    protected fun solve(): Boolean {
        // a solve is checked, prepared and dispatched atomically, so that a second request (for
        // instance calibrate() called from the ready listener when calibration is also solved
        // automatically) cannot replace the internal calibrators of a solve already dispatched
        synchronized(solveLock) {
            if (isSolving) {
                return false
            }

            // internal calibrators are built now, so that settings changed after measurements were
            // collected are taken into account
            prepareToSolve()

            @Suppress("UNCHECKED_CAST")
            val calibrator = this as C
            return solveDispatcher.start({ token ->
                solveToken.set(token)
                try {
                    internalCalibrate()
                    true
                } catch (e: NavigationException) {
                    Log.e(this::class.qualifiedName, "Calibration estimation failed", e)
                    false
                } finally {
                    solveToken.remove()
                }
            }, {
                calibrationSolvingStartedListener?.onCalibrationSolvingStarted(calibrator)
            }, { success ->
                if (success) {
                    calibrationCompletedListener?.onCalibrationCompleted(calibrator)
                } else {
                    errorListener?.onError(
                        calibrator,
                        CalibratorErrorReason.NUMERICAL_INSTABILITY_DURING_CALIBRATION
                    )
                }
            })
        }
    }

    /**
     * Indicates whether the solve being executed on the current thread has been cancelled (by
     * [stop]). Must only be called from [internalCalibrate].
     *
     * @return true if the solve has been cancelled and its results must not be published.
     */
    protected fun isSolveCancelled(): Boolean {
        val token = solveToken.get() ?: return false
        return solveDispatcher.isCancelled(token)
    }

    /**
     * Publishes intermediate state of the solve being executed on the current thread, unless
     * it has been cancelled. This cannot interleave with the reset made by [start], so a
     * cancelled solve never writes into a later run.
     *
     * @param publication assignments to be made.
     * @return true if the publication was made, false if the solve was cancelled.
     */
    protected fun publishUnlessSolveCancelled(publication: () -> Unit): Boolean {
        synchronized(solveLock) {
            if (isSolveCancelled()) {
                return false
            }
            publication()
            return true
        }
    }

    /**
     * Notifies an event on [callbackHandler] (immediately if already on its thread).
     *
     * @param event event to be notified.
     */
    protected fun notifyOnCallbackThread(event: () -> Unit) {
        solveDispatcher.post(event)
    }

    /**
     * Stops calibrator.
     * When this is called, no more magnetometer measurements are collected.
     *
     * After this call [running] is always false, since it only means "collecting measurements".
     *
     * @param automatic true when stop occurs internally during measurement collection because
     * enough measurements were collected (calibrator is then stopped and ready to solve), false
     * when calling public [stop] method.
     */
    protected open fun internalStop(automatic: Boolean) {
        generator.stop()
        running = false

        @Suppress("UNCHECKED_CAST")
        val calibrator = this as C
        if (automatic) {
            // notified once collection has stopped, so that calibrate() can be called from the
            // listener
            notifyOnCallbackThread {
                readyToSolveCalibrationListener?.onReadyToSolveCalibration(calibrator)
            }
        }
        notifyOnCallbackThread { stoppedListener?.onStopped(calibrator) }
    }

    /**
     * Drops the internal calibrators of a solve that has been discarded by [stop], so that
     * estimated values of a discarded solve are never exposed. Collected measurements are kept,
     * so calibration can be solved again with [calibrate].
     */
    protected abstract fun discardSolveResults()

    /**
     * Builds the internal calibrators using collected measurements and current settings.
     * This is executed on the thread starting the solve, right before [internalCalibrate] is
     * dispatched to the solve executor.
     *
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    protected abstract fun prepareToSolve()

    /**
     * Internally solves calibration using collected measurements without checking pre-requisites
     * (if either calibrator is already running or enough measurements are available).
     * This is executed on [solveExecutor], so it must not notify listeners.
     *
     * @throws NavigationException if a numerical error occurs while solving.
     */
    @Throws(NavigationException::class)
    protected abstract fun internalCalibrate()

    /**
     * Resets calibrator to its initial state.
     */
    protected abstract fun reset()
}