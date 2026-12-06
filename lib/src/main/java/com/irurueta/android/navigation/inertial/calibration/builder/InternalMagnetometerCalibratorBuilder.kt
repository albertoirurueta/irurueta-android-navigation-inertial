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

package com.irurueta.android.navigation.inertial.calibration.builder

import android.location.Location
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyMagneticFluxDensity
import com.irurueta.navigation.inertial.calibration.intervals.thresholdfactor.DefaultMagnetometerQualityScoreMapper
import com.irurueta.navigation.inertial.calibration.intervals.thresholdfactor.QualityScoreMapper
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.LMedSRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.LMedSRobustKnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.LMedSRobustKnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.LMedSRobustKnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.MSACRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.MSACRobustKnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.MSACRobustKnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.MSACRobustKnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.MagnetometerNonLinearCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROMedSRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROMedSRobustKnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROMedSRobustKnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROMedSRobustKnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROSACRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROSACRobustKnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROSACRobustKnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.PROSACRobustKnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RANSACRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RANSACRobustKnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RANSACRobustKnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RANSACRobustKnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RobustKnownHardIronPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RobustKnownMagneticFluxDensityNormMagnetometerCalibrator
import com.irurueta.navigation.inertial.calibration.magnetometer.RobustKnownPositionAndInstantMagnetometerCalibrator
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import com.irurueta.numerical.robust.RobustEstimatorMethod
import java.util.Date

/**
 * Builds a magnetometer calibrator to be used internally by other calibrators.
 *
 * [build] chooses and configures the upstream solver of `irurueta-navigation-inertial` from the
 * settings held by this builder:
 * - hard iron unknown ([isGroundTruthInitialHardIron] false), [location] and [timestamp] given:
 * `KnownPositionAndInstantMagnetometerCalibrator`;
 * - hard iron unknown, otherwise: `KnownMagneticFluxDensityNormMagnetometerCalibrator`, which
 * requires [groundTruthMagneticFluxDensityNorm];
 * - hard iron known, [location] and [timestamp] given:
 * `KnownHardIronPositionAndInstantMagnetometerCalibrator`;
 * - hard iron known, otherwise: `KnownHardIronMagneticFluxDensityNormMagnetometerCalibrator`,
 * which requires [groundTruthMagneticFluxDensityNorm].
 *
 * With a location and a timestamp the solver computes the norm of the Earth's magnetic field
 * itself from [worldMagneticModel], so the equations are the same as with a given norm. When the
 * hard iron is known the initial hard iron is taken as ground truth and is not estimated, so its
 * three coordinates must be available.
 *
 * When [robustMethod] is not null the robust variant of the same solver is created (RANSAC, MSAC,
 * PROSAC, LMedS or PROMedS): it solves many subsets of [robustPreliminarySubsetSize] measurements
 * (never fewer than [minimumRequiredMeasurements]) and keeps the solution that most measurements
 * agree with, so that outliers such as an interval where the device was not really at rest are
 * discarded. The inlier threshold of RANSAC, MSAC and PROSAC is [robustThreshold] when provided,
 * otherwise `robustThresholdFactor * baseNoiseLevel`; LMedS and PROMedS use [robustThreshold], or
 * otherwise `robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel`, as their stop
 * threshold. PROSAC and PROMedS additionally use one quality score per measurement, computed by
 * [qualityScoreMapper].
 *
 * The builder only chooses and configures the solver; it does not solve anything. It is used at
 * configuration time, when a calibrator is about to solve, never per sensor sample.
 *
 * @property measurements List of magnetometer measurements.
 * @property location Location of device when running calibration. Either [location] and
 * [timestamp], or only [groundTruthMagneticFluxDensityNorm] must be provided.
 * @property timestamp Current timestamp. Either [location] and [timestamp], or only
 * [groundTruthMagneticFluxDensityNorm] must be provided.
 * @property robustMethod Indicates robust method used to solve magnetometer calibration.
 * @property isGroundTruthInitialHardIron Indicates whether magnetometer initial hard iron is
 * considered a ground-truth known hard iron.
 * @property isCommonAxisUsed Indicates or specifies whether z-axis is assumed to be common for
 * magnetometer, gyroscope and accelerometer.
 * @property initialHardIronX x-coordinate of magnetometer hard iron used as an initial guess and
 * expressed in Teslas (T).
 * @property initialHardIronY y-coordinate of magnetometer hard iron used as an initial guess and
 * expressed in Teslas (T).
 * @property initialHardIronZ z-coordinate of magnetometer hard iron used as an initial guess and
 * expressed in Teslas (T).
 * @property initialSx initial x scaling factor for magnetometer calibration.
 * @property initialSy initial y scaling factor for magnetometer calibration.
 * @property initialSz initial z scaling factor for magnetometer calibration.
 * @property initialMxy initial x-y cross coupling error for magnetometer calibration.
 * @property initialMxz initial x-z cross coupling error for magnetometer calibration.
 * @property initialMyx initial y-x cross coupling error for magnetometer calibration.
 * @property initialMyz initial y-z cross coupling error for magnetometer calibration.
 * @property initialMzx initial z-x cross coupling error for magnetometer calibration.
 * @property initialMzy initial z-y cross coupling error for magnetometer calibration.
 * @property baseNoiseLevel magnetometer measurement base noise level that has been detected during
 * initialization. It is only used by robust methods when no [robustThreshold] is given, to derive
 * the threshold, and it is used as given. The calibrators that detect intervals with the
 * accelerometer pass the norm of the standard deviations of the magnetometer during
 * initialization, in Teslas (T); the single-sensor magnetometer calibrator passes the base noise
 * level of its magnetometer interval detector, which is variance based and expressed in T^2.
 * @property worldMagneticModel Earth's magnetic model. Null indicates that default model is being
 * used.
 * @property qualityScoreMapper mapper to convert collected magnetometer measurements
 * into quality scores, based on the amount of standard deviation (the larger the variability, the
 * worse the score will be).
 * @see "Calibrators" page (calibrators.adoc, section "Builders") of the documentation site.
 */
class InternalMagnetometerCalibratorBuilder private constructor(
    var measurements: List<StandardDeviationBodyMagneticFluxDensity>,
    var location: Location?,
    var timestamp: Date?,
    var robustMethod: RobustEstimatorMethod?,
    var isGroundTruthInitialHardIron: Boolean,
    var isCommonAxisUsed: Boolean,
    var initialHardIronX: Double?,
    var initialHardIronY: Double?,
    var initialHardIronZ: Double?,
    var initialSx: Double,
    var initialSy: Double,
    var initialSz: Double,
    var initialMxy: Double,
    var initialMxz: Double,
    var initialMyx: Double,
    var initialMyz: Double,
    var initialMzx: Double,
    var initialMzy: Double,
    var baseNoiseLevel: Double?,
    var worldMagneticModel: WorldMagneticModel?,
    var qualityScoreMapper: QualityScoreMapper<StandardDeviationBodyMagneticFluxDensity>
) {
    /**
     * Constructor.
     *
     * @param measurements List of magnetometer measurements.
     * @param groundTruthMagneticFluxDensityNorm Norm of ground truth magnetic flux density norm to
     * be expected at location where measurements have been made, expressed in Teslas (T).
     * @param robustPreliminarySubsetSize Size of preliminary subsets picked while
     * finding a robust magnetometer calibration solution.
     * @param minimumRequiredMeasurements Minimum number of required measurements to
     * start magnetometer calibration.
     * @property location Location of device when running calibration. Either [location] and
     * [timestamp], or only [groundTruthMagneticFluxDensityNorm] must be provided.
     * @property timestamp Current timestamp. Either [location] and [timestamp], or only
     * [groundTruthMagneticFluxDensityNorm] must be provided.
     * @param robustMethod Indicates robust method used to solve magnetometer calibration.
     * @param robustConfidence Confidence of estimated accelerometer calibration result
     * expressed as a value between 0.0 and 1.0.
     * @param robustMaxIterations Maximum number of iterations to attempt to find a
     * robust accelerometer calibration solution. By default this is 5000.
     * @param robustThreshold Threshold to be used to determine whether a measurement is
     * considered an outlier by robust accelerometer calibration algorithms or not.
     * @param robustThresholdFactor Factor to be used respect estimated accelerometer
     * base noise level to consider a measurement an outlier when using robust calibration methods.
     * @param robustStopThresholdFactor Additional factor to be taken into account for
     * robust methods based on LMedS or PROMedS, where factor is not directly related to LMSE, but to a
     * smaller value.
     * @param isGroundTruthInitialHardIron Indicates whether magnetometer initial hard iron is
     * considered a ground-truth known hard iron.
     * @param isCommonAxisUsed Indicates or specifies whether z-axis is assumed to be common for
     * magnetometer, gyroscope and accelerometer.
     * @param initialHardIronX x-coordinate of magnetometer hard iron used as an initial guess and
     * expressed in Teslas (T).
     * @param initialHardIronY y-coordinate of magnetometer hard iron used as an initial guess and
     * expressed in Teslas (T).
     * @param initialHardIronZ z-coordinate of magnetometer hard iron used as an initial guess and
     * expressed in Teslas (T).
     * @param initialSx initial x scaling factor for magnetometer calibration.
     * @param initialSy initial y scaling factor for magnetometer calibration.
     * @param initialSz initial z scaling factor for magnetometer calibration.
     * @param initialMxy initial x-y cross coupling error for magnetometer calibration.
     * @param initialMxz initial x-z cross coupling error for magnetometer calibration.
     * @param initialMyx initial y-x cross coupling error for magnetometer calibration.
     * @param initialMyz initial y-z cross coupling error for magnetometer calibration.
     * @param initialMzx initial z-x cross coupling error for magnetometer calibration.
     * @param initialMzy initial z-y cross coupling error for magnetometer calibration.
     * @param baseNoiseLevel magnetometer measurement base noise level that has been detected during
     * initialization. It is only used by robust methods when no robust threshold is given, to
     * derive the threshold, and it is used as given. The calibrators that detect intervals with
     * the accelerometer pass the norm of the standard deviations of the magnetometer during
     * initialization, in Teslas (T); the single-sensor magnetometer calibrator passes the base
     * noise level of its magnetometer interval detector, which is variance based and expressed in
     * T^2.
     * @param worldMagneticModel Earth's magnetic model. Null indicates that default model is
     * being used.
     * @param qualityScoreMapper mapper to convert collected magnetometer measurements
     * into quality scores, based on the amount of standard deviation (the larger the variability, the
     * worse the score will be).
     * @throws IllegalArgumentException if any of provided parameters is invalid.
     */
    @Throws(IllegalArgumentException::class)
    constructor(
        measurements: List<StandardDeviationBodyMagneticFluxDensity>,
        robustPreliminarySubsetSize: Int,
        minimumRequiredMeasurements: Int,
        groundTruthMagneticFluxDensityNorm: Double? = null,
        location: Location? = null,
        timestamp: Date? = Date(),
        robustMethod: RobustEstimatorMethod? = null,
        robustConfidence: Double = ROBUST_DEFAULT_CONFIDENCE,
        robustMaxIterations: Int =
            ROBUST_DEFAULT_MAX_ITERATIONS,
        robustThreshold: Double? = null,
        robustThresholdFactor: Double =
            DEFAULT_ROBUST_THRESHOLD_FACTOR,
        robustStopThresholdFactor: Double =
            DEFAULT_ROBUST_STOP_THRESHOLD_FACTOR,
        isGroundTruthInitialHardIron: Boolean = false,
        isCommonAxisUsed: Boolean = false,
        initialHardIronX: Double? = null,
        initialHardIronY: Double? = null,
        initialHardIronZ: Double? = null,
        initialSx: Double = 0.0,
        initialSy: Double = 0.0,
        initialSz: Double = 0.0,
        initialMxy: Double = 0.0,
        initialMxz: Double = 0.0,
        initialMyx: Double = 0.0,
        initialMyz: Double = 0.0,
        initialMzx: Double = 0.0,
        initialMzy: Double = 0.0,
        baseNoiseLevel: Double? = null,
        worldMagneticModel: WorldMagneticModel? = null,
        qualityScoreMapper: QualityScoreMapper<StandardDeviationBodyMagneticFluxDensity> =
            DefaultMagnetometerQualityScoreMapper()
    ) : this(
        measurements,
        location,
        timestamp,
        robustMethod,
        isGroundTruthInitialHardIron,
        isCommonAxisUsed,
        initialHardIronX,
        initialHardIronY,
        initialHardIronZ,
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
        worldMagneticModel,
        qualityScoreMapper
    ) {
        this.groundTruthMagneticFluxDensityNorm = groundTruthMagneticFluxDensityNorm
        this.robustPreliminarySubsetSize = robustPreliminarySubsetSize
        this.minimumRequiredMeasurements = minimumRequiredMeasurements
        this.robustConfidence = robustConfidence
        this.robustMaxIterations = robustMaxIterations
        this.robustThreshold = robustThreshold
        this.robustThresholdFactor = robustThresholdFactor
        this.robustStopThresholdFactor = robustStopThresholdFactor
    }

    /**
     * Norm of ground truth magnetic flux density norm to be expected at location where
     * measurements have been made, expressed in Teslas (T).
     *
     * @throws IllegalArgumentException if provided value is less than 0.
     */
    var groundTruthMagneticFluxDensityNorm: Double? = null
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value == null || value >= 0.0)
            field = value
        }

    /**
     * Size of preliminary subsets picked while finding a robust magnetometer calibration solution.
     * This properly is only taken into account if a not-null [robustMethod] is specified.
     *
     * @throws IllegalArgumentException if provided value is less than 0.
     */
    var robustPreliminarySubsetSize: Int = 0
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0)
            field = value
        }

    /**
     * Minimum number of required measurements to start magnetometer calibration.
     *
     * @throws IllegalArgumentException if provided value is less than 0
     */
    var minimumRequiredMeasurements: Int = 0
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0)
            field = value
        }

    /**
     * Confidence of estimated magnetometer calibration result expressed as a value between 0.0
     * and 1.0.
     * By default 99% of confidence is used, which indicates that with a probability of 99%
     * estimation will be accurate because chosen sub-samples will be inliers (in other terms,
     * outliers will be correctly discarded).
     * This property is only taken into account if a not-null [robustMethod] is specified.
     *
     * @throws IllegalArgumentException if provided value is not between 0.0 and 1.0 (both
     * included).
     * @throws IllegalStateException if calibrator is currently running.
     */
    var robustConfidence: Double = ROBUST_DEFAULT_CONFIDENCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value in 0.0..1.0)

            field = value
        }

    /**
     * Maximum number of iterations to attempt to find a robust magnetometer calibration solution.
     * By default this is 5000.
     * This property is only taken into account if a not-null [robustMethod] is
     * specified.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    var robustMaxIterations: Int = ROBUST_DEFAULT_MAX_ITERATIONS
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0)
            field = value
        }

    /**
     * Threshold to be used to determine whether a measurement is considered an outlier by robust
     * magnetometer calibration algorithms or not.
     * Threshold varies depending on chosen [robustMethod].
     * By default, if null is provided, the estimated [baseNoiseLevel] will be used to
     * determine a suitable threshold. Otherwise, if a value is provided, such value will be used
     * instead.
     * This properly is only taken into account if a not-null [robustMethod] is specified.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    var robustThreshold: Double? = null
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value == null || value > 0.0)
            field = value
        }

    /**
     * Factor to be used respect estimated magnetometer base noise level to consider a measurement
     * an outlier when using robust calibration methods.
     * By default this is 3.0 times [baseNoiseLevel], which considering the noise level
     * as the standard deviation of a Gaussian distribution, should account for 99% of the cases.
     * Any measurement having an error greater than that in the estimated solution, will be
     * considered an outlier and be discarded.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    var robustThresholdFactor: Double = DEFAULT_ROBUST_THRESHOLD_FACTOR
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0)
            field = value
        }

    /**
     * Additional factor to be taken into account for robust methods based on LMedS or PROMedS,
     * where factor is not directly related to LMSE, but to a smaller value.
     * This only applies to magnetometer calibration.
     *
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    var robustStopThresholdFactor: Double = DEFAULT_ROBUST_STOP_THRESHOLD_FACTOR
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0)
            field = value
        }

    /**
     * Builds an internal magnetometer calibrator based on all provided parameters.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built, or if the initial
     * hard iron is assumed to be ground truth but no value was provided (it is never replaced by
     * zero).
     */
    @Throws(IllegalStateException::class)
    fun build(): MagnetometerNonLinearCalibrator {
        check(groundTruthMagneticFluxDensityNorm != null || (location != null && timestamp != null))

        return if (location != null && timestamp != null) {
            if (robustMethod == null) {
                buildNonRobustCalibratorLocationAndTimestamp()
            } else {
                buildRobustCalibratorLocationAndTimestamp()
            }
        } else {
            if (robustMethod == null) {
                buildNonRobustCalibratorMagneticFluxNorm()
            } else {
                buildRobustCalibratorMagneticFluxNorm()
            }
        }
    }

    /**
     * Builds a non-robust magnetometer calibrator based on all provided parameters.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildNonRobustCalibratorMagneticFluxNorm(): MagnetometerNonLinearCalibrator {
        return if (isGroundTruthInitialHardIron) {
            val result = KnownHardIronMagneticFluxDensityNormMagnetometerCalibrator(
                groundTruthMagneticFluxDensityNorm,
                measurements,
                isCommonAxisUsed
            )
            result.setHardIronCoordinates(
                requireGroundTruthInitialValue(initialHardIronX),
                requireGroundTruthInitialValue(initialHardIronY),
                requireGroundTruthInitialValue(initialHardIronZ)
            )
            result.setInitialScalingFactorsAndCrossCouplingErrors(
                initialSx,
                initialSy,
                initialSz,
                initialMxy,
                initialMxz,
                initialMyx,
                initialMyz,
                initialMzx,
                initialMzy
            )
            result
        } else {
            val result = KnownMagneticFluxDensityNormMagnetometerCalibrator(
                groundTruthMagneticFluxDensityNorm,
                measurements,
                isCommonAxisUsed
            )
            result.setInitialHardIron(
                initialHardIronX ?: 0.0,
                initialHardIronY ?: 0.0,
                initialHardIronZ ?: 0.0
            )
            result.setInitialScalingFactorsAndCrossCouplingErrors(
                initialSx,
                initialSy,
                initialSz,
                initialMxy,
                initialMxz,
                initialMyx,
                initialMyz,
                initialMzx,
                initialMzy
            )
            result
        }
    }

    /**
     * Builds a non-robust magnetometer calibrator based on all provided parameters.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildNonRobustCalibratorLocationAndTimestamp(): MagnetometerNonLinearCalibrator {
        val location = this.location
        val timestamp = this.timestamp
        check(location != null && timestamp != null)

        return if (isGroundTruthInitialHardIron) {
            val result = KnownHardIronPositionAndInstantMagnetometerCalibrator(
                location.toNEDPosition(),
                measurements,
                isCommonAxisUsed
            )
            result.setTime(timestamp)
            result.setHardIronCoordinates(
                requireGroundTruthInitialValue(initialHardIronX),
                requireGroundTruthInitialValue(initialHardIronY),
                requireGroundTruthInitialValue(initialHardIronZ)
            )
            result.setInitialScalingFactorsAndCrossCouplingErrors(
                initialSx,
                initialSy,
                initialSz,
                initialMxy,
                initialMxz,
                initialMyx,
                initialMyz,
                initialMzx,
                initialMzy
            )
            result.magneticModel = worldMagneticModel
            result
        } else {
            val result = KnownPositionAndInstantMagnetometerCalibrator(
                location.toNEDPosition(),
                measurements,
                isCommonAxisUsed
            )
            result.setTime(timestamp)
            result.setInitialHardIron(
                initialHardIronX ?: 0.0,
                initialHardIronY ?: 0.0,
                initialHardIronZ ?: 0.0
            )
            result.setInitialScalingFactorsAndCrossCouplingErrors(
                initialSx,
                initialSy,
                initialSz,
                initialMxy,
                initialMxz,
                initialMyx,
                initialMyz,
                initialMzx,
                initialMzy
            )
            result.magneticModel = worldMagneticModel
            result
        }
    }

    /**
     * Internally builds a robust magnetometer calibrator based on all provided parameters.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildRobustCalibratorMagneticFluxNorm(): MagnetometerNonLinearCalibrator {
        return if (isGroundTruthInitialHardIron) {
            buildKnownHardIronPositionAndInstantRobustCalibratorMagneticFluxNorm()
        } else {
            buildKnownPositionAndInstantRobustCalibratorMagneticFluxNorm()
        }
    }

    /**
     * Internally builds a robust magnetometer calibrator based on all provided parameters.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildRobustCalibratorLocationAndTimestamp(): MagnetometerNonLinearCalibrator {
        return if (isGroundTruthInitialHardIron) {
            buildKnownHardIronPositionAndInstantRobustCalibratorLocationAndTimestamp()
        } else {
            buildKnownPositionAndInstantRobustCalibratorLocationAndTimestamp()
        }
    }

    /**
     * Internally builds a robust magnetometer calibrator when hard iron is known.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildKnownHardIronPositionAndInstantRobustCalibratorMagneticFluxNorm():
            MagnetometerNonLinearCalibrator {
        val baseNoiseLevel = this.baseNoiseLevel
        val robustThreshold = this.robustThreshold

        val result = RobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator.create(
            groundTruthMagneticFluxDensityNorm,
            measurements,
            isCommonAxisUsed,
            robustMethod
        )
        result.setHardIronCoordinates(
            requireGroundTruthInitialValue(initialHardIronX),
            requireGroundTruthInitialValue(initialHardIronY),
            requireGroundTruthInitialValue(initialHardIronZ)
        )
        result.setInitialScalingFactorsAndCrossCouplingErrors(
            initialSx,
            initialSy,
            initialSz,
            initialMxy,
            initialMxz,
            initialMyx,
            initialMyz,
            initialMzx,
            initialMzy
        )
        result.confidence = robustConfidence
        result.maxIterations = robustMaxIterations
        result.preliminarySubsetSize =
            robustPreliminarySubsetSize.coerceAtLeast(minimumRequiredMeasurements)

        // set threshold and quality scores
        when (result) {
            is RANSACRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is MSACRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is PROSACRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
            is LMedSRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
            }
            is PROMedSRobustKnownHardIronMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
        }
        return result
    }

    /**
     * Internally builds a robust magnetometer calibrator when hard iron is not known.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildKnownPositionAndInstantRobustCalibratorMagneticFluxNorm():
            MagnetometerNonLinearCalibrator {
        val baseNoiseLevel = this.baseNoiseLevel
        val robustThreshold = this.robustThreshold

        val result = RobustKnownMagneticFluxDensityNormMagnetometerCalibrator.create(
            groundTruthMagneticFluxDensityNorm,
            measurements,
            isCommonAxisUsed,
            robustMethod
        )
        result.setInitialHardIron(
            initialHardIronX ?: 0.0,
            initialHardIronY ?: 0.0,
            initialHardIronZ ?: 0.0
        )
        result.setInitialScalingFactorsAndCrossCouplingErrors(
            initialSx,
            initialSy,
            initialSz,
            initialMxy,
            initialMxz,
            initialMyx,
            initialMyz,
            initialMzx,
            initialMzy
        )
        result.confidence = robustConfidence
        result.maxIterations = robustMaxIterations
        result.preliminarySubsetSize =
            robustPreliminarySubsetSize.coerceAtLeast(minimumRequiredMeasurements)

        // set threshold and quality scores
        when (result) {
            is RANSACRobustKnownMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is MSACRobustKnownMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is PROSACRobustKnownMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
            is LMedSRobustKnownMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
            }
            is PROMedSRobustKnownMagneticFluxDensityNormMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
        }
        return result
    }

    /**
     * Internally builds a robust magnetometer calibrator when hard iron is known.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildKnownHardIronPositionAndInstantRobustCalibratorLocationAndTimestamp():
            MagnetometerNonLinearCalibrator {
        val location = this.location
        val timestamp = this.timestamp
        check(location != null && timestamp != null)

        val baseNoiseLevel = this.baseNoiseLevel
        val robustThreshold = this.robustThreshold

        val result = RobustKnownHardIronPositionAndInstantMagnetometerCalibrator.create(
            location.toNEDPosition(),
            measurements,
            isCommonAxisUsed,
            robustMethod
        )
        result.setTime(timestamp)
        result.setHardIronCoordinates(
            requireGroundTruthInitialValue(initialHardIronX),
            requireGroundTruthInitialValue(initialHardIronY),
            requireGroundTruthInitialValue(initialHardIronZ)
        )
        result.setInitialScalingFactorsAndCrossCouplingErrors(
            initialSx,
            initialSy,
            initialSz,
            initialMxy,
            initialMxz,
            initialMyx,
            initialMyz,
            initialMzx,
            initialMzy
        )
        result.magneticModel = worldMagneticModel
        result.confidence = robustConfidence
        result.maxIterations = robustMaxIterations
        result.preliminarySubsetSize =
            robustPreliminarySubsetSize.coerceAtLeast(minimumRequiredMeasurements)

        // set threshold and quality scores
        when (result) {
            is RANSACRobustKnownHardIronPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is MSACRobustKnownHardIronPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is PROSACRobustKnownHardIronPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
            is LMedSRobustKnownHardIronPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
            }
            is PROMedSRobustKnownHardIronPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
        }
        return result
    }

    /**
     * Internally builds a robust magnetometer calibrator when hard iron is not known.
     *
     * @return an internal magnetometer calibrator.
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    private fun buildKnownPositionAndInstantRobustCalibratorLocationAndTimestamp():
            MagnetometerNonLinearCalibrator {
        val location = this.location
        val timestamp = this.timestamp
        check(location != null && timestamp != null)

        val baseNoiseLevel = this.baseNoiseLevel
        val robustThreshold = this.robustThreshold

        val result = RobustKnownPositionAndInstantMagnetometerCalibrator.create(
            location.toNEDPosition(),
            measurements,
            isCommonAxisUsed,
            robustMethod
        )
        result.setTime(timestamp)
        result.setInitialHardIron(
            initialHardIronX ?: 0.0,
            initialHardIronY ?: 0.0,
            initialHardIronZ ?: 0.0
        )
        result.setInitialScalingFactorsAndCrossCouplingErrors(
            initialSx,
            initialSy,
            initialSz,
            initialMxy,
            initialMxz,
            initialMyx,
            initialMyz,
            initialMzx,
            initialMzy
        )
        result.magneticModel = worldMagneticModel
        result.confidence = robustConfidence
        result.maxIterations = robustMaxIterations
        result.preliminarySubsetSize =
            robustPreliminarySubsetSize.coerceAtLeast(minimumRequiredMeasurements)

        // set threshold and quality scores
        when (result) {
            is RANSACRobustKnownPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is MSACRobustKnownPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
            }
            is PROSACRobustKnownPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.threshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.threshold = robustThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
            is LMedSRobustKnownPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
            }
            is PROMedSRobustKnownPositionAndInstantMagnetometerCalibrator -> {
                if (robustThreshold != null) {
                    result.stopThreshold = robustThreshold
                } else {
                    checkNotNull(baseNoiseLevel)
                    result.stopThreshold =
                        robustThresholdFactor * robustStopThresholdFactor * baseNoiseLevel
                }
                result.qualityScores = buildQualityScores()
            }
        }
        return result
    }

    /**
     * Builds required quality scores for PROSAC and PROMedS robust methods used for magnetometer
     * calibration.
     * Quality scores are build for each measurement. By default the standard deviation
     * of each measurement is taken into account, so that the larger the standard deviation
     * the poorer the measurement is considered (lower score).
     *
     * @return build quality score array.
     */
    private fun buildQualityScores(): DoubleArray {
        val size = measurements.size
        val qualityScores = DoubleArray(size)
        measurements.forEachIndexed { index, measurement ->
            qualityScores[index] = qualityScoreMapper.map(measurement)
        }
        return qualityScores
    }

    companion object {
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
         * By default this is 3.0 times the magnetometer base noise level, which considering the noise
         * level as the standard deviation of a Gaussian distribution, should account for 99% of
         * the cases.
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
}