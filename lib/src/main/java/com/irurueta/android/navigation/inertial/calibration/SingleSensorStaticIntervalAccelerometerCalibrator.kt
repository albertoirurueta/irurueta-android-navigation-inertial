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
import android.location.Location
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.GravityHelper
import com.irurueta.android.navigation.inertial.calibration.builder.InternalAccelerometerCalibratorBuilder
import com.irurueta.android.navigation.inertial.calibration.intervals.AccelerometerIntervalDetector
import com.irurueta.android.navigation.inertial.calibration.intervals.IntervalDetector
import com.irurueta.android.navigation.inertial.calibration.noise.AccumulatedMeasurementEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GravityNormEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.StopMode
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.navigation.NavigationException
import com.irurueta.navigation.inertial.BodyKinematics
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AccelerometerBiasUncertaintySource
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator
import com.irurueta.navigation.inertial.calibration.accelerometer.KnownBiasAccelerometerCalibrator
import com.irurueta.navigation.inertial.calibration.accelerometer.UnknownBiasAccelerometerCalibrator
import com.irurueta.navigation.inertial.calibration.intervals.thresholdfactor.DefaultAccelerometerQualityScoreMapper
import com.irurueta.navigation.inertial.calibration.intervals.thresholdfactor.QualityScoreMapper
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationConverter
import com.irurueta.units.AccelerationUnit
import kotlin.math.pow
import kotlin.math.sqrt

/**
 * Collects accelerometer measurements by detecting periods when device remains static,
 * and using such static periods, measurements are obtained to solve calibration parameters.
 * This calibrator converts sensor measurements from device ENU coordinates to local plane NED
 * coordinates. Thus, all values referring to a given x-y-z coordinates refers to local plane
 * NED system of coordinates.
 *
 * NOTE: This implementation usually doesn't yield good results.
 * StaticIntervalAccelerometerCalibrator should be used instead for better results.
 *
 * @property context Android context.
 * @property sensorType One of the supported accelerometer sensor types.
 * @property sensorDelay Delay of sensor between samples.
 * @property solveCalibrationWhenEnoughMeasurements true to automatically solve calibration once
 * enough measurements are available, false otherwise.
 * @property initializationStartedListener listener to notify when initialization starts.
 * @property initializationCompletedListener listener to notify when initialization completes.
 * @property errorListener listener to notify errors.
 * @property unreliableGravityNormEstimationListener listener to notify when gravity norm estimation
 * becomes unreliable. This is only used if no location is provided.
 * @property newCalibrationMeasurementAvailableListener listener to notify when a new calibration
 * measurement is obtained.
 * @property readyToSolveCalibrationListener listener to notify when calibrator is ready to be
 * solved.
 * @property calibrationSolvingStartedListener listener to notify when calibration solving starts.
 * @property calibrationCompletedListener listener to notify when calibration is successfully
 * completed.
 * @property stoppedListener listener to notify when measurement collection stops.
 * @property qualityScoreMapper mapper to convert collected measurements into quality scores,
 * based on the amount of standard deviation (the larger the variability, the worse the score
 * will be).
 * @see StaticIntervalAccelerometerCalibrator
 * @see "Calibrators" page (calibrators.adoc) of the documentation site.
 * @see "Calibration" page (calibration.adoc) of the documentation site.
 */
class SingleSensorStaticIntervalAccelerometerCalibrator private constructor(
    context: Context,
    val sensorType: AccelerometerSensorType,
    sensorDelay: SensorDelay,
    solveCalibrationWhenEnoughMeasurements: Boolean,
    initializationStartedListener: OnInitializationStartedListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    initializationCompletedListener: OnInitializationCompletedListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    errorListener: OnErrorListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    var unreliableGravityNormEstimationListener: OnUnreliableGravityEstimationListener?,
    newCalibrationMeasurementAvailableListener: OnNewCalibrationMeasurementAvailableListener<SingleSensorStaticIntervalAccelerometerCalibrator, StandardDeviationBodyKinematics>?,
    readyToSolveCalibrationListener: OnReadyToSolveCalibrationListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    calibrationSolvingStartedListener: OnCalibrationSolvingStartedListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    calibrationCompletedListener: OnCalibrationCompletedListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    stoppedListener: OnStoppedListener<SingleSensorStaticIntervalAccelerometerCalibrator>?,
    qualityScoreMapper: QualityScoreMapper<StandardDeviationBodyKinematics>
) : SingleSensorStaticIntervalCalibrator<
        SingleSensorStaticIntervalAccelerometerCalibrator,
        StandardDeviationBodyKinematics,
        AccelerometerIntervalDetector,
        AccelerationUnit,
        Acceleration,
        AccelerationTriad>(
    context, sensorDelay, solveCalibrationWhenEnoughMeasurements, initializationStartedListener,
    initializationCompletedListener, errorListener, newCalibrationMeasurementAvailableListener,
    readyToSolveCalibrationListener, calibrationSolvingStartedListener,
    calibrationCompletedListener, stoppedListener, qualityScoreMapper
) {

    /**
     * Constructor.
     *
     * @param context Android context.
     * @param sensorType One of the supported accelerometer sensor types.
     * @param sensorDelay Delay of sensor between samples.
     * @param solveCalibrationWhenEnoughMeasurements true to automatically solve calibration once
     * enough measurements are available, false otherwise.
     * @param isGroundTruthInitialBias true if estimated bias is assumed to be the true value,
     * false if estimated bias is assumed to be only an initial guess. When [sensorType] is
     * [AccelerometerSensorType.ACCELEROMETER], bias guess is zero,
     * otherwise when it is [AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED],
     * bias guess is the device calibrated values.
     * @param location location where device is located at. When location is provided, gravity norm
     * is assumed to be the theoretical value determined by WGS84 Earth model, otherwise, if no
     * location is provided, gravity norm is estimated using a gravity sensor.
     * @param initializationStartedListener listener to notify when initialization starts.
     * @param initializationCompletedListener listener to notify when initialization completes.
     * @param errorListener listener to notify errors.
     * @param unreliableGravityNormEstimationListener listener to notify when gravity norm
     * estimation becomes unreliable. This is only used if no location is provided.
     * @param newCalibrationMeasurementAvailableListener listener to notify when a new calibration
     * measurement is obtained.
     * @param readyToSolveCalibrationListener listener to notify when calibrator is ready to be
     * solved.
     * @param calibrationSolvingStartedListener listener to notify when calibration solving starts.
     * @param calibrationCompletedListener listener to notify when calibration is successfully
     * completed.
     * @param stoppedListener listener to notify when measurement collection stops.
     * @param qualityScoreMapper mapper to convert collected measurements into quality scores,
     * based on the amount of standard deviation (the larger the variability, the worse the score
     * will be).
     */
    constructor(
        context: Context,
        sensorType: AccelerometerSensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
        sensorDelay: SensorDelay = SensorDelay.FASTEST,
        solveCalibrationWhenEnoughMeasurements: Boolean = true,
        isGroundTruthInitialBias: Boolean = false,
        location: Location? = null,
        initializationStartedListener: OnInitializationStartedListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        initializationCompletedListener: OnInitializationCompletedListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        errorListener: OnErrorListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        unreliableGravityNormEstimationListener: OnUnreliableGravityEstimationListener? = null,
        newCalibrationMeasurementAvailableListener: OnNewCalibrationMeasurementAvailableListener<SingleSensorStaticIntervalAccelerometerCalibrator, StandardDeviationBodyKinematics>? = null,
        readyToSolveCalibrationListener: OnReadyToSolveCalibrationListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        calibrationSolvingStartedListener: OnCalibrationSolvingStartedListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        calibrationCompletedListener: OnCalibrationCompletedListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        stoppedListener: OnStoppedListener<SingleSensorStaticIntervalAccelerometerCalibrator>? = null,
        qualityScoreMapper: QualityScoreMapper<StandardDeviationBodyKinematics> = DefaultAccelerometerQualityScoreMapper()
    ) : this(
        context,
        sensorType,
        sensorDelay,
        solveCalibrationWhenEnoughMeasurements,
        initializationStartedListener,
        initializationCompletedListener,
        errorListener,
        unreliableGravityNormEstimationListener,
        newCalibrationMeasurementAvailableListener,
        readyToSolveCalibrationListener,
        calibrationSolvingStartedListener,
        calibrationCompletedListener,
        stoppedListener,
        qualityScoreMapper
    ) {
        this.isGroundTruthInitialBias = isGroundTruthInitialBias
        this.location = location
        requiredMeasurements = minimumRequiredMeasurements
        robustPreliminarySubsetSize = minimumRequiredMeasurements
    }

    /**
     * Listener used by internal interval detector to handle events when initialization is
     * completed.
     */
    override val intervalDetectorInitializationCompletedListener =
        IntervalDetector.OnInitializationCompletedListener<AccelerometerIntervalDetector> { _, _ ->
            // gravity norm obtained from a location is kept, sensor is only used otherwise
            if (isGravityNormEstimated) {
                gravityNorm = gravityNormEstimator.averageNorm
            }
            this@SingleSensorStaticIntervalAccelerometerCalibrator.initializationCompletedListener?.onInitializationCompleted(
                this@SingleSensorStaticIntervalAccelerometerCalibrator
            )
        }

    /**
     * Listener used by the internal interval detector when a static period ends and a dynamic
     * period starts. This listener contains accumulated accelerometer average values during static
     * period, that will be used as a measurement to solve calibration.
     */
    private val intervalDetectorDynamicIntervalDetectedListener =
        IntervalDetector.OnDynamicIntervalDetectedListener<AccelerometerIntervalDetector> { _, _, _, _, _, _, _, accumulatedAvgX, accumulatedAvgY, accumulatedAvgZ, accumulatedStdX, accumulatedStdY, accumulatedStdZ ->
            // add one measurement
            val kinematics = BodyKinematics(accumulatedAvgX, accumulatedAvgY, accumulatedAvgZ)
            val stdNorm = sqrt(
                accumulatedStdX.pow(2.0) + accumulatedStdY.pow(2.0) + accumulatedStdZ.pow(2.0)
            )
            val measurement = StandardDeviationBodyKinematics(kinematics, stdNorm, 0.0)
            measurements.add(measurement)

            val reqMeasurements =
                requiredMeasurements.coerceAtLeast(minimumRequiredMeasurements)
            val measurementsSize = measurements.size

            this@SingleSensorStaticIntervalAccelerometerCalibrator.newCalibrationMeasurementAvailableListener?.onNewCalibrationMeasurementAvailable(
                this@SingleSensorStaticIntervalAccelerometerCalibrator,
                measurement,
                measurementsSize,
                reqMeasurements
            )

            // check if enough measurements have been collected
            val isReadyToCalibrate = measurementsSize >= reqMeasurements
            if (isReadyToCalibrate) {
                // stop collecting since no more measurements are needed. This also notifies
                // that calibrator is ready to solve calibration, once it is actually stopped
                internalStop(true)

                if (solveCalibrationWhenEnoughMeasurements) {
                    // execute calibration
                    solve()
                }
            }
        }

    /**
     * Listener for gravity norm estimator.
     * This is used to approximately estimate gravity when no location is provided, by using the
     * gravity sensor provided by the device.
     */
    private val gravityNormCompletedListener =
        AccumulatedMeasurementEstimator.OnEstimationCompletedListener<GravityNormEstimator> { estimator ->
            // gravity norm obtained from a location is kept, sensor is only used otherwise
            if (isGravityNormEstimated) {
                gravityNorm = estimator.averageNorm
            }
        }

    /**
     * Listener to handle events when gravity sensor becomes unreliable.
     * When this happens, result of calibration is marked as unreliable and should probably be
     * discarded.
     */
    private val gravityNormUnreliableListener =
        AccumulatedMeasurementEstimator.OnUnreliableListener<GravityNormEstimator> {
            resultUnreliable = true
            this@SingleSensorStaticIntervalAccelerometerCalibrator.unreliableGravityNormEstimationListener?.onUnreliableGravityEstimation(
                this@SingleSensorStaticIntervalAccelerometerCalibrator
            )
        }

    /**
     * Seeds initial biases from the bias reported by Android with the first measurement of
     * each sensor, unless they have been explicitly set.
     */
    private val initialBiasSeeder = InitialBiasSeeder()

    /**
     * Internal interval detector to detect periods when device remains static.
     */
    override val intervalDetector = AccelerometerIntervalDetector(
        context,
        sensorType,
        sensorDelay,
        intervalDetectorInitializationStartedListener,
        intervalDetectorInitializationCompletedListener,
        intervalDetectorErrorListener,
        dynamicIntervalDetectedListener = intervalDetectorDynamicIntervalDetectedListener
    )

    init {
        intervalDetector.initialBiasSeeder = initialBiasSeeder
        // detect motion during the whole initialization (disabled upstream by default)
        intervalDetector.baseNoiseLevelAbsoluteThreshold = DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD
    }

    /**
     * Gravity norm estimator. It is used to estimate gravity norm when no location is provided.
     */
    private val gravityNormEstimator: GravityNormEstimator =
        GravityNormEstimator(
            context,
            sensorDelay,
            initialStaticSamples,
            stopMode = StopMode.MAX_SAMPLES_ONLY,
            completedListener = gravityNormCompletedListener,
            unreliableListener = gravityNormUnreliableListener
        )

    /**
     * Internal calibrator used to solve the calibration parameters once enough measurements are
     * collected at static intervals.
     */
    private var internalCalibrator: AccelerometerNonLinearCalibrator? = null

    /**
     * Contains gravity norm (either obtained by the gravity sensor, or determined by current
     * location using WGS84 Earth model). Expressed in meters per squared second (m/s^2).
     */
    var gravityNorm: Double? = null
        private set

    /**
     * Indicates if result is unreliable. This can happen if no location is provided and gravity
     * estimation becomes unreliable. When this happens result of calibration should probably be
     * discarded.
     */
    var resultUnreliable = false
        private set

    /**
     * Gets or sets X-coordinate of bias used as an initial guess and expressed in meters per
     * squared second (m/s^2).
     * If not set explicitly, it is seeded once the calibrator starts from the bias reported by the
     * first measurement of the sensor and expressed in NED coordinates. A value set explicitly
     * takes precedence and is kept when the calibrator is started or reset.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasX] will be equal to this value, otherwise [estimatedBiasX] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasX].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasX: Double = 0.0
        get() = if (initialBiasSeeder.accelerometer.isXExplicit) {
            field
        } else {
            initialBiasSeeder.accelerometer.x ?: field
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            field = value
            initialBiasSeeder.accelerometer.isXExplicit = true
        }

    /**
     * Gets or sets Y-coordinate of bias used as an initial guess and expressed in meters per
     * squared second (m/s^2).
     * If not set explicitly, it is seeded once the calibrator starts from the bias reported by the
     * first measurement of the sensor and expressed in NED coordinates. A value set explicitly
     * takes precedence and is kept when the calibrator is started or reset.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasY] will be equal to this value, otherwise [estimatedBiasY] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasY].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasY: Double = 0.0
        get() = if (initialBiasSeeder.accelerometer.isYExplicit) {
            field
        } else {
            initialBiasSeeder.accelerometer.y ?: field
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            field = value
            initialBiasSeeder.accelerometer.isYExplicit = true
        }

    /**
     * Gets or sets Z-coordinate of bias used as an initial guess and expressed in meters per
     * squared second (m/s^2).
     * If not set explicitly, it is seeded once the calibrator starts from the bias reported by the
     * first measurement of the sensor and expressed in NED coordinates. A value set explicitly
     * takes precedence and is kept when the calibrator is started or reset.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasZ] will be equal to this value, otherwise [estimatedBiasZ] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasZ].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasZ: Double = 0.0
        get() = if (initialBiasSeeder.accelerometer.isZExplicit) {
            field
        } else {
            initialBiasSeeder.accelerometer.z ?: field
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            field = value
            initialBiasSeeder.accelerometer.isZExplicit = true
        }

    /**
     * Gets or sets X-coordinate of bias used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasX] will be equal to this value, otherwise [estimatedBiasX] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasX].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasXAsMeasurement: Acceleration
        get() {
            return Acceleration(initialBiasX, AccelerationUnit.METERS_PER_SQUARED_SECOND)
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            initialBiasX = AccelerationConverter.convert(
                value.value.toDouble(),
                value.unit,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
        }

    /**
     * Gets X-coordinate of bias used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasX] will be equal to this value, otherwise [estimatedBiasX] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasX].
     *
     * @param result instance where result will be stored.
     */
    fun getInitialBiasXAsMeasurement(result: Acceleration) {
        result.value = initialBiasX
        result.unit = AccelerationUnit.METERS_PER_SQUARED_SECOND
    }

    /**
     * Gets or sets Y-coordinate of bias used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasY] will be equal to this value, otherwise [estimatedBiasY] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasY].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasYAsMeasurement: Acceleration
        get() {
            return Acceleration(
                initialBiasY,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            initialBiasY = AccelerationConverter.convert(
                value.value.toDouble(),
                value.unit,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
        }

    /**
     * Gets Y-coordinate of bias used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasY] will be equal to this value, otherwise [estimatedBiasY] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasY].
     *
     * @param result instance where the y-coordinate of the initial bias will be stored, in meters
     * per squared second (m/s^2).
     */
    fun getInitialBiasYAsMeasurement(result: Acceleration) {
        result.value = initialBiasY
        result.unit = AccelerationUnit.METERS_PER_SQUARED_SECOND
    }

    /**
     * Gets or sets Z-coordinate of bias used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasZ] will be equal to this value, otherwise [estimatedBiasZ] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasZ].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasZAsMeasurement: Acceleration
        get() {
            return Acceleration(
                initialBiasZ,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            initialBiasZ = AccelerationConverter.convert(
                value.value.toDouble(),
                value.unit,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
        }

    /**
     * Gets Z-coordinate of bias used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasZ] will be equal to this value, otherwise [estimatedBiasZ] will be the
     * estimated bias after solving calibration, which will differ from [estimatedBiasZ].
     *
     * @param result instance where the z-coordinate of the initial bias will be stored, in meters
     * per squared second (m/s^2).
     */
    fun getInitialBiasZAsMeasurement(result: Acceleration) {
        result.value = initialBiasZ
        result.unit = AccelerationUnit.METERS_PER_SQUARED_SECOND
    }

    /**
     * Gets or sets initial bias coordinates used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasAsTriad] will be equal to this value, otherwise [estimatedBiasAsTriad] will be
     * the estimated bias after solving calibration, which will differ from [estimatedBiasAsTriad].
     *
     * @throws IllegalStateException if calibrator is currently running.
     */
    var initialBiasAsTriad: AccelerationTriad
        get() {
            return AccelerationTriad(
                AccelerationUnit.METERS_PER_SQUARED_SECOND,
                initialBiasX,
                initialBiasY,
                initialBiasZ
            )
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            initialBiasX = AccelerationConverter.convert(
                value.valueX,
                value.unit,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
            initialBiasY = AccelerationConverter.convert(
                value.valueY,
                value.unit,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
            initialBiasZ = AccelerationConverter.convert(
                value.valueZ,
                value.unit,
                AccelerationUnit.METERS_PER_SQUARED_SECOND
            )
        }

    /**
     * Gets initial bias coordinates used as an initial guess.
     * If [isGroundTruthInitialBias] is true, this is assumed to be the true bias, and
     * [estimatedBiasAsTriad] will be equal to this value, otherwise [estimatedBiasAsTriad] will be
     * the estimated bias after solving calibration, which will differ from [estimatedBiasAsTriad].
     *
     * @param result instance where result will be stored.
     */
    fun getInitialBiasAsTriad(result: AccelerationTriad) {
        result.setValueCoordinatesAndUnit(
            initialBiasX,
            initialBiasY,
            initialBiasZ,
            AccelerationUnit.METERS_PER_SQUARED_SECOND
        )
    }

    /**
     * Indicates whether initial bias is considered a ground-truth known bias.
     * When true, estimated biases are exactly equal to initial biases, otherwise
     * initial biases are just an initial guess and estimated ones might differ after
     * solving calibration.
     *
     * @throws IllegalStateException if calibrator is already running.
     */
    var isGroundTruthInitialBias: Boolean = false
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            field = value
        }

    /**
     * Location of device when running calibration.
     * If location is provided, WGS84 Earth model is used to determine gravity norm
     * at such location, otherwise gravity norm is estimated during initialization by using the
     * gravity sensor of device.
     *
     * @throws IllegalStateException if calibrator is already running.
     */
    var location: Location? = null
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)
            field = value
            if (value != null) {
                // set gravity norm based on provided location
                gravityNorm = GravityHelper.getGravityNormForLocation(value)
            }
        }

    /**
     * Indicates whether gravity norm is estimated during initialization.
     * If location is provided, gravity is not estimated and instead theoretical
     * gravity for provided location is used.
     */
    val isGravityNormEstimated
        get() = location == null

    /**
     * Gets accelerometer sensor being used for interval detection.
     * This can be used to obtain additional information about the sensor.
     */
    val accelerometerSensor
        get() = intervalDetector.sensor

    /**
     * Gets gravity sensor being used for gravity estimation.
     * This can be used to obtain additional information about the sensor.
     */
    val gravitySensor
        get() = gravityNormEstimator.sensor

    /**
     * Gets or sets initial scaling factors and cross couping errors matrix.
     *
     * @throws IllegalStateException if calibrator is currently running.
     * @throws IllegalArgumentException if provided matrix is not 3x3.
     */
    var initialMa: Matrix
        get() {
            val result = Matrix(BodyKinematics.COMPONENTS, BodyKinematics.COMPONENTS)
            getInitialMa(result)
            return result
        }
        @Throws(IllegalStateException::class, IllegalArgumentException::class)
        set(value) {
            check(!running)
            require(value.rows == BodyKinematics.COMPONENTS && value.columns == BodyKinematics.COMPONENTS)

            initialSx = value.getElementAtIndex(0)
            initialMyx = value.getElementAtIndex(1)
            initialMzx = value.getElementAtIndex(2)

            initialMxy = value.getElementAtIndex(3)
            initialSy = value.getElementAtIndex(4)
            initialMzy = value.getElementAtIndex(5)

            initialMxz = value.getElementAtIndex(6)
            initialMyz = value.getElementAtIndex(7)
            initialSz = value.getElementAtIndex(8)
        }

    /**
     * Gets initial scale factors and cross coupling errors matrix.
     *
     * @param result instance where data will be stored.
     * @throws IllegalArgumentException if provided result matrix is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun getInitialMa(result: Matrix) {
        require(result.rows == BodyKinematics.COMPONENTS && result.columns == BodyKinematics.COMPONENTS)

        result.setElementAtIndex(0, initialSx)
        result.setElementAtIndex(1, initialMyx)
        result.setElementAtIndex(2, initialMzx)

        result.setElementAtIndex(3, initialMxy)
        result.setElementAtIndex(4, initialSy)
        result.setElementAtIndex(5, initialMzy)

        result.setElementAtIndex(6, initialMxz)
        result.setElementAtIndex(7, initialMyz)
        result.setElementAtIndex(8, initialSz)
    }

    /**
     * Gets minimum number of required measurements to start calibration.
     * Each time that the device is kept static, a new measurement is collected.
     * When the required number of measurements is collected, calibration can start.
     */
    override val minimumRequiredMeasurements: Int
        get() = if (isCommonAxisUsed) {
            if (isGroundTruthInitialBias) {
                KNOWN_BIAS_MINIMUM_MEASUREMENTS_COMMON_Z_AXIS
            } else {
                UNKNOWN_BIAS_MINIMUM_MEASUREMENTS_COMMON_Z_AXIS
            }
        } else {
            if (isGroundTruthInitialBias) {
                KNOWN_BIAS_MINIMUM_MEASUREMENTS_GENERAL
            } else {
                UNKNOWN_BIAS_MINIMUM_MEASUREMENTS_GENERAL
            }
        }

    /**
     * Gets estimated average of gravity norm expressed in meters per squared second (m/s^2).
     * This is only available if no location is provided and initialization has completed.
     */
    val averageGravityNorm
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.averageNorm
        } else {
            null
        }

    /**
     * Gets estimated average gravity norm as Acceleration.
     * This is only available if no location is provided and initialization has completed.
     */
    val averageGravityNormAsMeasurement
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.averageNormAsMeasurement
        } else {
            null
        }

    /**
     * Gets estimated average gravity norm as Acceleration.
     * This is only available if no location is provided and initialization has completed.
     *
     * @param result instance where the estimated average gravity norm will be stored, in meters per
     * squared second (m/s^2).
     * @return true if the gravity norm is estimated (no location is provided) and a value is
     * available, in which case result is updated; false otherwise, leaving result unmodified.
     */
    fun getAverageGravityNormAsMeasurement(result: Acceleration): Boolean {
        return if (isGravityNormEstimated) {
            gravityNormEstimator.getAverageNormAsMeasurement(result)
        } else {
            false
        }
    }

    /**
     * Gets estimated variance of gravity norm expressed in (m^2/s^4).
     * This is only available if no location is provided and initialization has completed.
     */
    val gravityNormVariance
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.normVariance
        } else {
            null
        }

    /**
     * Gets estimated standard deviation of gravity norm expressed in meters per squared second
     * (m/s^2).
     * This is only available if no location is provided and initialization has completed.
     */
    val gravityNormStandardDeviation
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.normStandardDeviation
        } else {
            null
        }

    /**
     * Gets estimated standard deviation of gravity norm as Acceleration.
     * This is only available if no location is provided and initialization has completed.
     */
    val gravityNormStandardDeviationAsMeasurement
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.normStandardDeviationAsMeasurement
        } else {
            null
        }

    /**
     * Gets estimated standard deviation of gravity norm as Acceleration.
     * This is only available if no location is provided and initialization has completed.
     *
     * @param result instance where result will be stored.
     * @return true i result is available, false otherwise.
     */
    fun getGravityNormStandardDeviationAsMeasurement(result: Acceleration): Boolean {
        return if (isGravityNormEstimated) {
            gravityNormEstimator.getNormStandardDeviationAsMeasurement(result)
        } else {
            false
        }
    }

    /**
     * Gets PSD (Power Spectral Density) of gravity norm expressed in (m^2 * s^-3).
     * This is only available if no location is provided and initialization has completed.
     */
    val gravityPsd
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.psd
        } else {
            null
        }

    /**
     * Gets root PSD (Power Spectral Density) of gravity norm expressed in (m * s^-1.5).
     * This is only available if no location is provided and initialization has completed.
     */
    val gravityRootPsd
        get() = if (isGravityNormEstimated) {
            gravityNormEstimator.rootPsd
        } else {
            null
        }

    /**
     * Gets estimated accelerometer scale factors and cross coupling errors, or null if not
     * available.
     * This is the product of matrix Ta containing cross coupling errors and Ka
     * containing scaling factors.
     * So tat:
     * <pre>
     *     Ma = [sx    mxy  mxz] = Ta*Ka
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Ka = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Ta = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Ma = [sx    mxy  mxz] = Ta*Ka =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix however, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the accelerometer z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Ma matrix
     * becomes upper diagonal:
     * <pre>
     *     Ma = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     */
    val estimatedMa
        get() = internalCalibrator?.estimatedMa

    /**
     * Gets estimated x-axis scale factor or null if not available.
     */
    override val estimatedSx
        get() = internalCalibrator?.estimatedSx

    /**
     * Gets estimated y-axis scale factor or null if not available.
     */
    override val estimatedSy
        get() = internalCalibrator?.estimatedSy

    /**
     * Gets estimated z-axis scale factor or null if not available.
     */
    override val estimatedSz
        get() = internalCalibrator?.estimatedSz

    /**
     * Gets estimated x-y cross-coupling error or null if not available.
     */
    override val estimatedMxy
        get() = internalCalibrator?.estimatedMxy

    /**
     * Gets estimated x-z cross-coupling error or null if not available.
     */
    override val estimatedMxz
        get() = internalCalibrator?.estimatedMxz

    /**
     * Gets estimated y-x cross-coupling error or null if not available.
     */
    override val estimatedMyx
        get() = internalCalibrator?.estimatedMyx

    /**
     * Gets estimated y-z cross-coupling error or null if not available.
     */
    override val estimatedMyz
        get() = internalCalibrator?.estimatedMyz

    /**
     * Gets estimated z-x cross-coupling error or null if not available.
     */
    override val estimatedMzx
        get() = internalCalibrator?.estimatedMzx

    /**
     * Gets estimated z-y cross-coupling error or null if not available.
     */
    override val estimatedMzy
        get() = internalCalibrator?.estimatedMzy

    /**
     * Gets estimated covariance matrix for estimated accelerometer parameters or null if not
     * available.
     * When bias is known, diagonal elements of the covariance matrix contains variance for the
     * following parameters (following indicated order): sx, sy, sz, mxy, mxz, myx, myz, mzx,
     * mzy.
     * When bias is not known, diagonal elements of the covariance matrix contains variance for
     * the following parameters (following indicated order): bx, by, bz, sx, sy, sz, mxy, mxz,
     * myx, myz, mzx, mzy.
     */
    override val estimatedCovariance
        get() = internalCalibrator?.estimatedCovariance

    /**
     * Gets estimated chi square value or null if not available.
     */
    override val estimatedChiSq
        get() = internalCalibrator?.estimatedChiSq

    /**
     * Gets estimated chi square degrees of freedom. Degrees of freedom is equal to the number of
     * sampled data minus the number of estimated parameters.
     */
    override val estimatedChiSqDegreesOfFreedom
        get() = internalCalibrator?.estimatedChiSqDegreesOfFreedom

    /**
     * Gets estimated reduced chi square value. This is equal to estimated chi square value divided
     * by its degrees of freedom. Ideally this value should be close to 1.0, indicating that fit is
     * optimal. A value larger than 1.0 indicates that fit is not good or noise has been
     * underestimated, and a value smaller than 1.0 indicates that there is overfitting or noise has
     * been overestimated.
     */
    override val estimatedReducedChiSq
        get() = internalCalibrator?.estimatedReducedChiSq

    /**
     * Gets estimated probability of finding a smaller chi square value expressed as a value between
     * 0.0 and 1.0. The smaller the found chi square value is, the better the fit of the estimated
     * result and covariances. Thus, the smaller the chance of finding a smaller chi
     * square value, then the better the estimated result and covariance is.
     */
    override val estimatedP
        get() = internalCalibrator?.estimatedP

    /**
     * Gets estimated measure of quality of estimated fit as a value between 0.0 and 1.0. The larger
     * the quality value is, the better the result and covariance that has been estimated.
     */
    override val estimatedQ
        get() = internalCalibrator?.estimatedQ

    /**
     * Gets estimated mean square error respect to provided measurements or null if not available.
     */
    override val estimatedMse
        get() = internalCalibrator?.estimatedMse

    /**
     * Gets x coordinate of estimated accelerometer bias expressed in meters per squared second
     * (m/s^2).
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasX], otherwise it
     * will be the estimated value obtained after solving calibration, that might differ from
     * [initialBiasX].
     */
    val estimatedBiasX: Double?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasFx
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasX
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets y coordinate of estimated accelerometer bias expressed in meters per squared second
     * (m/s^2).
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasY], otherwise it
     * will be the estimated value obtained after solving calibration, that might differ from
     * [initialBiasY].
     */
    val estimatedBiasY: Double?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasFy
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasY
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets z coordinate of estimated accelerometer bias expressed in meters per squared second
     * (m/s^2).
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasZ], otherwise it
     * will be the estimated value obtained after solving calibration, that might differ from
     * [initialBiasZ].
     */
    val estimatedBiasZ: Double?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasFz
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasZ
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets x coordinate of estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasXAsMeasurement],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasXAsMeasurement].
     */
    val estimatedBiasXAsMeasurement: Acceleration?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasFxAsAcceleration
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasXAsAcceleration
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets x coordinate of estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, result will be equal to [initialBiasXAsMeasurement],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasXAsMeasurement].
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    fun getEstimatedBiasXAsMeasurement(result: Acceleration): Boolean {
        return when (val internalCalibrator = this.internalCalibrator) {
            is UnknownBiasAccelerometerCalibrator -> {
                internalCalibrator.getEstimatedBiasFxAsAcceleration(result)
            }

            is KnownBiasAccelerometerCalibrator -> {
                internalCalibrator.getBiasXAsAcceleration(result)
                true
            }

            else -> {
                false
            }
        }
    }

    /**
     * Gets y coordinate of estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasYAsMeasurement],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasYAsMeasurement].
     */
    val estimatedBiasYAsMeasurement: Acceleration?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasFyAsAcceleration
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasYAsAcceleration
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets y coordinate of estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, result will be equal to [initialBiasYAsMeasurement],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasYAsMeasurement].
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    fun getEstimatedBiasYAsMeasurement(result: Acceleration): Boolean {
        return when (val internalCalibrator = this.internalCalibrator) {
            is UnknownBiasAccelerometerCalibrator -> {
                internalCalibrator.getEstimatedBiasFyAsAcceleration(result)
            }

            is KnownBiasAccelerometerCalibrator -> {
                internalCalibrator.getBiasYAsAcceleration(result)
                true
            }

            else -> {
                false
            }
        }
    }

    /**
     * Gets z coordinate of estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasZAsMeasurement],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasZAsMeasurement].
     */
    val estimatedBiasZAsMeasurement: Acceleration?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasFzAsAcceleration
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasZAsAcceleration
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets z coordinate of estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, result will be equal to [initialBiasZAsMeasurement],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasZAsMeasurement].
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    fun getEstimatedBiasZAsMeasurement(result: Acceleration): Boolean {
        return when (val internalCalibrator = this.internalCalibrator) {
            is UnknownBiasAccelerometerCalibrator -> {
                internalCalibrator.getEstimatedBiasFzAsAcceleration(result)
            }

            is KnownBiasAccelerometerCalibrator -> {
                internalCalibrator.getBiasZAsAcceleration(result)
                true
            }

            else -> {
                false
            }
        }
    }

    /**
     * Gets estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, this will be equal to [initialBiasAsTriad],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasAsTriad].
     */
    val estimatedBiasAsTriad: AccelerationTriad?
        get() {
            return when (val internalCalibrator = this.internalCalibrator) {
                is UnknownBiasAccelerometerCalibrator -> {
                    internalCalibrator.estimatedBiasAsTriad
                }

                is KnownBiasAccelerometerCalibrator -> {
                    internalCalibrator.biasAsTriad
                }

                else -> {
                    null
                }
            }
        }

    /**
     * Gets estimated accelerometer bias.
     * If [isGroundTruthInitialBias] is true, result will be equal to [initialBiasAsTriad],
     * otherwise it will be the estimated value obtained after solving calibration, that might
     * differ from [initialBiasAsTriad].
     *
     * @param result instance where result will be stored.
     * @return true if result is available, false otherwise.
     */
    fun getEstimatedBiasAsTriad(result: AccelerationTriad): Boolean {
        return when (val internalCalibrator = this.internalCalibrator) {
            is UnknownBiasAccelerometerCalibrator -> {
                internalCalibrator.getEstimatedBiasAsTriad(result)
            }

            is KnownBiasAccelerometerCalibrator -> {
                internalCalibrator.getBiasAsTriad(result)
                true
            }

            else -> {
                false
            }
        }
    }

    /**
     * Gets norm of estimated standard deviation of accelerometer bias expressed in meters per
     * squared second (m/s^2), or null if not available.
     */
    val estimatedBiasStandardDeviationNorm: Double?
        get() {
            val internalCalibrator = this.internalCalibrator ?: return null
            return if (internalCalibrator is AccelerometerBiasUncertaintySource) {
                internalCalibrator.estimatedBiasStandardDeviationNorm
            } else {
                null
            }
        }

    /**
     * Starts the gravity norm estimator when gravity norm is not known from a location. It is
     * started before measurements are collected, so that a missing gravity sensor leaves nothing
     * running.
     *
     * @throws IllegalStateException if gravity sensor is missing.
     */
    @Throws(IllegalStateException::class)
    override fun startAuxiliaryEstimators() {
        if (isGravityNormEstimated) {
            gravityNormEstimator.start()
        }
    }

    /**
     * Stops the gravity norm estimator if it is running.
     */
    override fun stopAuxiliaryEstimators() {
        if (gravityNormEstimator.running) {
            gravityNormEstimator.stop()
        }
    }

    /**
     * Drops the internal calibrators of a solve that has been discarded, so that its estimated
     * values are never exposed.
     */
    override fun discardSolveResults() {
        internalCalibrator = null
    }

    /**
     * Builds the internal calibrators using collected measurements and current settings.
     * This is executed on the thread starting the solve.
     *
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    override fun prepareToSolve() {
        internalCalibrator = buildInternalCalibrator()
    }

    /**
     * Internally solves calibration using collected measurements without checking pre-requisites
     * (if either calibrator is already running or enough measurements are available).
     * This is called when calibration occurs automatically when enough measurements are collected.
     * When calling [calibrate] method, pre-requisites are checked before calling this method.
     * This is executed on the solve executor and does not notify listeners.
     *
     * @throws NavigationException if the internal calibrator fails to solve, for instance because
     * of numerical instability. The caller reports it as
     * [CalibratorErrorReason.NUMERICAL_INSTABILITY_DURING_CALIBRATION].
     */
    @Throws(NavigationException::class)
    override fun internalCalibrate() {
        internalCalibrator?.calibrate()
    }

    /**
     * Resets calibrator to its initial state.
     */
    override fun reset() {
        super.reset()
        // explicit initial biases are kept, seeded ones are taken again from the first measurement
        initialBiasSeeder.reset()
        // gravity norm obtained from a location is kept, otherwise it is estimated on start
        gravityNorm = location?.let { GravityHelper.getGravityNormForLocation(it) }
        resultUnreliable = false
        internalCalibrator = null
    }

    /**
     * Builds an internal accelerometer calibrator based on all provided parameters.
     *
     * @return an internal accelerometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildInternalCalibrator(): AccelerometerNonLinearCalibrator {
        return InternalAccelerometerCalibratorBuilder(
            measurements,
            robustPreliminarySubsetSize,
            minimumRequiredMeasurements,
            robustMethod,
            robustConfidence,
            robustMaxIterations,
            robustThreshold,
            robustThresholdFactor,
            robustStopThresholdFactor,
            location,
            gravityNorm,
            isGroundTruthInitialBias,
            isCommonAxisUsed,
            initialBiasX,
            initialBiasY,
            initialBiasZ,
            initialSx,
            initialSy,
            initialSz,
            initialMxy,
            initialMxz,
            initialMyx,
            initialMyz,
            initialMzx,
            initialMzy,
            baseNoiseLevel,
            qualityScoreMapper
        ).build()
    }

    companion object {
        /**
         * Default overall absolute threshold of the accelerometer noise level measured during the
         * initialization at rest, in (m/s^2)^2: (0.1 m/s^2)^2, the same as
         * [BaseStaticIntervalWithMeasurementGeneratorCalibrator.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD].
         * Phones at rest read about 0.01 to 0.05 m/s^2 and moving by hand 0.3 m/s^2 or more. It is an
         * order of magnitude, still to be validated on devices.
         */
        const val DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD = 0.01

        /**
         * Number of unknowns when common z-axis is assumed for both the accelerometer and
         * gyroscope and bias is unknown.
         */
        private const val UNKNOWN_BIAS_COMMON_Z_AXIS_UNKNOWNS = 9

        /**
         * Number of unknowns for the general calibration case when bias is unknown.
         */
        private const val UNKNOWN_BIAS_GENERAL_UNKNOWNS = 12

        /**
         * Number of unknowns when common z-axis is assumed for both the accelerometer and
         * gyroscope and bias is known.
         */
        private const val KNOWN_BIAS_COMMON_Z_AXIS_UNKNOWNS = 6

        /**
         * Number of unknowns for the general calibration case when bias is known.
         */
        private const val KNOWN_BIAS_GENERAL_UNKNOWNS = 9

        /**
         * Required minimum number of measurements when common z-axis is assumed and bias is
         * unknown.
         */
        const val UNKNOWN_BIAS_MINIMUM_MEASUREMENTS_COMMON_Z_AXIS =
            UNKNOWN_BIAS_COMMON_Z_AXIS_UNKNOWNS + 1

        /**
         * Required minimum number of measurements for the general case when bias is unknown.
         */
        const val UNKNOWN_BIAS_MINIMUM_MEASUREMENTS_GENERAL = UNKNOWN_BIAS_GENERAL_UNKNOWNS + 1

        /**
         * Required minimum number of measurements when common z-axis is assumed and bias is known.
         */
        const val KNOWN_BIAS_MINIMUM_MEASUREMENTS_COMMON_Z_AXIS =
            KNOWN_BIAS_COMMON_Z_AXIS_UNKNOWNS + 1

        /**
         * Required minimum number of measurements for the general case when bias is known.
         */
        const val KNOWN_BIAS_MINIMUM_MEASUREMENTS_GENERAL = KNOWN_BIAS_GENERAL_UNKNOWNS + 1

        /**
         * Default confidence to find a robust calibration. By default this is 99%.
         */
        const val ROBUST_DEFAULT_CONFIDENCE = 0.99

        /**
         * Default maximum allowed number of iterations to find a robust calibration solution.
         */
        const val ROBUST_DEFAULT_MAX_ITERATIONS = 5000

        /**
         * Default factor to be used respect estimated base noise level to consider a measurement
         * an outlier when using robust calibration methods.
         * By default this is 3.0 times [baseNoiseLevel], which considering the noise level as
         * the standard deviation of a Gaussian distribution, should account for 99% of the cases.
         * Any measurement having an error greater than that in the estimated solution, will be
         * considered an outlier and be discarded.
         */
        const val DEFAULT_ROBUST_THRESHOLD_FACTOR = 3.0

        /**
         * Additional factor for robust methods based on LMedS or PROMedS, where factor is not
         * directly related to LMSE, but to a smaller value.
         */
        const val DEFAULT_ROBUST_STOP_THRESHOLD_FACTOR = 1e-2
    }

    /**
     * Interface to notify when gravity norm estimation is unreliable.
     * This only happens if no location is provided and gravity sensor becomes unreliable.
     */
    fun interface OnUnreliableGravityEstimationListener {
        /**
         * Called when gravity norm estimation becomes unreliable.
         * This only happens if no location is provided and gravity sensor becomes unreliable.
         *
         * @param calibrator calibrator that raised the event.
         */
        fun onUnreliableGravityEstimation(calibrator: SingleSensorStaticIntervalAccelerometerCalibrator)
    }
}