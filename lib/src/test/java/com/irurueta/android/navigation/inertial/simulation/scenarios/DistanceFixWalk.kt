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

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.TruthState
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import java.util.Random
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Walk of the distance between two marks with position fixes (issue #82), shared by
 * `LocalPoseProcessorHeadingAidingRobustnessTest` and `DistanceHeadingAidingScenariosTest`.
 *
 * The device walks north at [SPEED] for [DURATION_SECONDS] with the start of the distance marked
 * at [MARK_SECONDS], before the alignment of the map exists. A position fix of the true position
 * (in a map aligned with `TRUE_YAW`) with an error of `fixSigma` per axis is delivered every
 * [FIX_PERIOD_SECONDS] seconds with [FIX_LATENCY_SECONDS] seconds of latency, after the mark.
 * Two processors take the same samples and fixes in lock step: one with heading aiding (the
 * *aided* one) and one without it (the *unaided* one, which ignores the fixes), so the change
 * that the fixes cause in the distance is `aided − unaided`.
 *
 * The sensors are ideal ([Sensors.EXACT]; the filter is told so) or the samples of
 * [SensorStreamSimulator] with [ImuErrorModel.TYPICAL_PHONE] ([Sensors.TYPICAL_PHONE]; default
 * filter settings), with the true attitude. Only the accelerometer is given to the processor:
 * with the gyroscope the stationarity detector takes the constant velocity (no specific force
 * but gravity) for rest and the zero-velocity updates stop the walk.
 */
internal object DistanceFixWalk {

    /** Sensors of the walk. */
    enum class Sensors {
        /** Ideal sensors, with a filter told that they are exact. */
        EXACT,

        /** [ImuErrorModel.TYPICAL_PHONE] errors, with the default filter settings. */
        TYPICAL_PHONE
    }

    /**
     * Outcome of a walk. All lengths are in meters. The change of the displacement caused by the
     * fixes (aided minus unaided) is the sum of three vectors, given by their north components
     * (the direction of the walk) and their east components (across it):
     *
     * - [positionJump]: sum, over the samples at which a fix was applied, of the change of the
     *   difference between the current position of the aided and of the unaided processor (the
     *   correction that each fix makes to the current position, immediately);
     * - [propagated]: the growth of that difference between the fixes (the velocity, the tilt
     *   and the heading that the fixes corrected, integrated afterwards);
     * - [cloneFeedback]: minus the difference between the positions of the start mark of both
     *   processors (the part of the correction that reaches the mark through the filter).
     *
     * @property error horizontal distance of the aided processor minus the true one.
     * @property sigma reported standard deviation of the horizontal distance of the aided
     * processor.
     * @property aligned whether the aided processor ended aligned.
     * @property distance horizontal distance of the aided processor.
     * @property unaidedDistance horizontal distance of the unaided processor.
     * @property unaidedError horizontal distance of the unaided processor minus the true one.
     * @property unaidedSigma reported standard deviation of the unaided horizontal distance.
     * @property positionJump north component, see above.
     * @property propagated north component, see above.
     * @property cloneFeedback north component, see above.
     * @property positionJumpEast east component of the position jump.
     * @property propagatedEast east component of the growth between the fixes.
     * @property cloneFeedbackEast east component of the share of the marks.
     * @property headingJumpRad sum of the changes of the map heading at the samples at which a
     * fix was applied, in radians.
     * @property alignmentYawErrorRad estimated yaw of the alignment minus the true one, in
     * radians (zero if never aligned).
     * @property appliedFixes number of fixes applied by the aided processor.
     * @property inside whether the error of the horizontal distance is inside `k σ`
     * (`k` = [ConfidenceFactor.perAxis] at 95%).
     * @property insideDisplacement whether the error of the displacement is inside the 95% region
     * of its covariance.
     * @property unaidedInside as [inside] for the unaided processor.
     * @property unaidedInsideDisplacement as [insideDisplacement] for the unaided processor.
     * @property pathLength horizontal path length of the aided processor.
     * @property unaidedPathLength horizontal path length of the unaided processor.
     * @property hasCovariance whether the aided estimate reports a covariance.
     */
    class Result(
        val error: Double,
        val sigma: Double,
        val aligned: Boolean,
        val distance: Double,
        val unaidedDistance: Double,
        val unaidedError: Double,
        val unaidedSigma: Double,
        val positionJump: Double,
        val propagated: Double,
        val cloneFeedback: Double,
        val positionJumpEast: Double,
        val propagatedEast: Double,
        val cloneFeedbackEast: Double,
        val headingJumpRad: Double,
        val alignmentYawErrorRad: Double,
        val appliedFixes: Int,
        val inside: Boolean,
        val insideDisplacement: Boolean,
        val unaidedInside: Boolean,
        val unaidedInsideDisplacement: Boolean,
        val pathLength: Double,
        val unaidedPathLength: Double,
        val hasCovariance: Boolean
    ) {
        /** Change of the horizontal path length caused by the fixes: aided minus unaided. */
        val pathChange: Double
            get() = pathLength - unaidedPathLength

        /** Change of the horizontal distance caused by the fixes: aided minus unaided. */
        val change: Double
            get() = distance - unaidedDistance

        /**
         * First-order part of the change that is the correction of the position ([positionJump]
         * plus the share of the mark), along the walk.
         */
        val positionPart: Double
            get() = positionJump + cloneFeedback

        /**
         * First-order part of the change that is the heading and velocity correction
         * ([propagated]), along the walk.
         */
        val headingPart: Double
            get() = propagated

        /**
         * What the first-order parts leave of the change: the lengthening of the chord by the
         * component of the correction across the walk, about `d⊥² / (2 d)`.
         */
        val secondOrder: Double
            get() = change - positionPart - headingPart

        /** Component across the walk of the change of the displacement caused by the position. */
        val positionPartEast: Double
            get() = positionJumpEast + cloneFeedbackEast

        /** Component across the walk of the change of the displacement caused by the heading. */
        val headingPartEast: Double
            get() = propagatedEast
    }

    /**
     * Runs a walk.
     *
     * @param fixSigma standard deviation of the error of the fixes per horizontal axis.
     * @param fixSeed seed of the errors of the fixes.
     * @param rateHz sampling rate, in Hz.
     * @param sensors sensors of the walk.
     * @param sensorSeed seed of the errors of [Sensors.TYPICAL_PHONE].
     * @param heading settings of the heading aiding of the aided processor.
     * @param distance settings of the distance estimation of both processors.
     * @return the outcome.
     */
    fun run(
        fixSigma: Double = DEFAULT_FIX_SIGMA,
        fixSeed: Long = DEFAULT_FIX_SEED,
        rateHz: Int = DEFAULT_RATE_HZ,
        sensors: Sensors = Sensors.EXACT,
        sensorSeed: Long = 1L,
        heading: HeadingAidingSettings = HeadingAidingSettings(),
        distance: DistanceSettings = DistanceSettings()
    ): Result {
        val count = (DURATION_SECONDS * rateHz).toInt() + 1
        val markIndex = Math.round(MARK_SECONDS * rateHz).toInt()
        val fixPeriod = Math.round(FIX_PERIOD_SECONDS * rateHz).toInt()
        val latency = Math.round(FIX_LATENCY_SECONDS * rateHz).toInt()
        val periodNs = 1e9 / rateHz

        val timestamps = LongArray(count)
        val attitudes = ArrayList<Quaternion>(count)
        val accelerometers = ArrayList<AccelerometerSensorMeasurement>(count)
        if (sensors == Sensors.EXACT) {
            val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
            val level = accelerometer(0.0f, 0.0f, -G.toFloat())
            for (index in 0 until count) {
                timestamps[index] = SensorStreamSimulator.START_TIMESTAMP_NS +
                        Math.round(index * periodNs)
                attitudes.add(attitude)
                accelerometers.add(level)
            }
        } else {
            val samples = SensorStreamSimulator.simulate(
                WalkNorth(), rateHz, ImuErrorModel.TYPICAL_PHONE, seed = sensorSeed
            )
            check(samples.size == count)
            for ((index, sample) in samples.withIndex()) {
                timestamps[index] = sample.timestampNs
                attitudes.add(ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude))
                accelerometers.add(checkNotNull(sample.toSyncedAccelerometerGyroscope().accelerometerMeasurement))
            }
        }

        val filterSettings = if (sensors == Sensors.EXACT) EXACT_INERTIAL else PoseFilterSettings()
        val aided = processor(filterSettings, heading, distance)
        val unaided = processor(filterSettings, null, distance)

        var applied = false
        var appliedFixes = 0
        aided.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            if (it.updateApplied) {
                applied = true
                appliedFixes++
            }
        }

        val random = Random(fixSeed)
        val variance = fixSigma * fixSigma
        val covariance = covarianceMatrix(variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, 1e-4)
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, TRUE_YAW)
        val position = DoubleArray(3)
        val fix = PositionFixMeasurement()
        val aidedPosition = DoubleArray(3)
        val unaidedPosition = DoubleArray(3)
        val previousSeparation = DoubleArray(3)
        val jump = DoubleArray(3)
        var previousHeading = 0.0
        var headingJump = 0.0

        for (index in 0 until count) {
            if (index > markIndex && index % fixPeriod == 0) {
                val north = SPEED * (index - latency) / rateHz
                aided.mapFrame.localNedToMap(north, 0.0, 0.0, truth, position)
                fix.set(
                    timestamps[index - latency],
                    FIX_SOURCE,
                    position[0] + fixSigma * random.nextGaussian(),
                    position[1] + fixSigma * random.nextGaussian(),
                    Double.NaN,
                    covariance
                )
                check(aided.enqueue(fix))
                check(unaided.enqueue(fix))
            }
            aided.process(attitudes[index], accelerometers[index], timestamps[index])
            unaided.process(attitudes[index], accelerometers[index], timestamps[index])
            aided.getNedDisplacement(aidedPosition)
            unaided.getNedDisplacement(unaidedPosition)
            val heading = aided.getMapHeading()
            if (applied) {
                for (i in 0 until 3) {
                    jump[i] += aidedPosition[i] - unaidedPosition[i] - previousSeparation[i]
                }
                headingJump += heading - previousHeading
                applied = false
            }
            for (i in 0 until 3) {
                previousSeparation[i] = aidedPosition[i] - unaidedPosition[i]
            }
            previousHeading = heading
            if (index == markIndex) {
                check(aided.markDistanceStart())
                check(unaided.markDistanceStart())
            }
        }

        val aidedEstimate = DistanceEstimate()
        val unaidedEstimate = DistanceEstimate()
        check(aided.getDistance(aidedEstimate))
        check(unaided.getDistance(unaidedEstimate))
        val expected = SPEED * (count - 1 - markIndex) / rateHz
        val truthDisplacement = doubleArrayOf(expected, 0.0, 0.0)
        val separation = previousSeparation
        // displacement of the aided estimate minus the unaided one (north) is
        // separation − (difference of the start marks): the rest is what the marks absorbed
        val displacementChange = aidedEstimate.displacement[0] - unaidedEstimate.displacement[0]
        val cloneDifference = separation[0] - displacementChange
        val cloneDifferenceEast = separation[1] -
                (aidedEstimate.displacement[1] - unaidedEstimate.displacement[1])
        val aidedError = aidedEstimate.displacement.copyOf()
        val unaidedError = unaidedEstimate.displacement.copyOf()
        for (i in 0 until 3) {
            aidedError[i] -= truthDisplacement[i]
            unaidedError[i] -= truthDisplacement[i]
        }
        val aidedHorizontalError = aidedEstimate.distanceHorizontal - expected
        val unaidedHorizontalError = unaidedEstimate.distanceHorizontal - expected
        return Result(
            error = aidedHorizontalError,
            sigma = aidedEstimate.distanceHorizontalStandardDeviation,
            aligned = aided.headingAidingState == HeadingAidingState.ALIGNED,
            distance = aidedEstimate.distanceHorizontal,
            unaidedDistance = unaidedEstimate.distanceHorizontal,
            unaidedError = unaidedHorizontalError,
            unaidedSigma = unaidedEstimate.distanceHorizontalStandardDeviation,
            positionJump = jump[0],
            propagated = separation[0] - jump[0],
            cloneFeedback = -cloneDifference,
            positionJumpEast = jump[1],
            propagatedEast = separation[1] - jump[1],
            cloneFeedbackEast = -cloneDifferenceEast,
            headingJumpRad = headingJump,
            alignmentYawErrorRad = if (aided.headingAidingState == HeadingAidingState.UNALIGNED) {
                0.0
            } else {
                wrap(aided.mapAlignment.yawRad - TRUE_YAW)
            },
            appliedFixes = appliedFixes,
            inside = abs(aidedHorizontalError) <= K_AXIS * aidedEstimate.distanceHorizontalStandardDeviation,
            insideDisplacement = nees(aidedEstimate.displacementCovariance.covariance, aidedError) <=
                    K_JOINT_3D * K_JOINT_3D,
            unaidedInside = abs(unaidedHorizontalError) <=
                    K_AXIS * unaidedEstimate.distanceHorizontalStandardDeviation,
            unaidedInsideDisplacement = nees(unaidedEstimate.displacementCovariance.covariance, unaidedError) <=
                    K_JOINT_3D * K_JOINT_3D,
            pathLength = aidedEstimate.pathLengthHorizontal,
            unaidedPathLength = unaidedEstimate.pathLengthHorizontal,
            hasCovariance = aidedEstimate.hasCovariance
        )
    }

    /** Speed of the walk north, in m/s. */
    const val SPEED = 1.5

    /** Duration of the walk, in seconds. */
    const val DURATION_SECONDS = 30.0

    /** Time of the start mark, in seconds: before any fix. */
    const val MARK_SECONDS = 0.2

    /** Time between two position fixes, in seconds. */
    const val FIX_PERIOD_SECONDS = 1.0

    /** Time between the time of a fix and its delivery, in seconds. */
    const val FIX_LATENCY_SECONDS = 0.1

    /** Standard deviation of the error of a fix per horizontal axis of the default walk, in meters. */
    const val DEFAULT_FIX_SIGMA = 0.5

    /** Seed of the errors of the fixes of the default walk. */
    const val DEFAULT_FIX_SEED = 11L

    /** Sampling rate of the default walk, in Hz. */
    const val DEFAULT_RATE_HZ = 50

    /** Yaw of the true alignment, in radians. */
    const val TRUE_YAW = 0.7

    /**
     * A filter told that the inertial solution is exact, as it is in the tests of the exact
     * walk: the only uncertainty left is the one of the alignment.
     */
    val EXACT_INERTIAL = PoseFilterSettings(
        gyroscopeNoisePsd = 0.0,
        accelerometerNoisePsd = 0.0,
        accelerometerBiasPsd = 0.0,
        gyroscopeBiasPsd = 0.0,
        initialAttitudeStandardDeviation = 0.0,
        initialVelocityStandardDeviation = 0.0,
        initialPositionStandardDeviation = 0.0,
        initialAccelerometerBiasStandardDeviation = 0.0,
        initialGyroscopeBiasStandardDeviation = 0.0
    )

    private const val G = LocalPoseProcessor.STANDARD_GRAVITY

    private const val FIX_SOURCE = 7

    private const val TRUE_X = 12.0

    private const val TRUE_Y = -7.0

    private val K_AXIS = ConfidenceFactor.perAxis(ConfidenceFactor.DEFAULT_CONFIDENCE)

    private val K_JOINT_3D = ConfidenceFactor.joint(ConfidenceFactor.DEFAULT_CONFIDENCE, 3)

    private fun processor(
        filterSettings: PoseFilterSettings,
        heading: HeadingAidingSettings?,
        distance: DistanceSettings
    ) =
        LocalPoseProcessor(
            initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
            filterSettings = filterSettings,
            distanceSettings = distance,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = heading
        )

    /** Specific force of a level device (NED body axes). */
    private fun accelerometer(north: Float, east: Float, down: Float) =
        AccelerometerSensorMeasurement(
            ax = north,
            ay = east,
            az = down,
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.NED
        )

    private fun wrap(angle: Double) = atan2(sin(angle), cos(angle))

    /**
     * Normalised estimation error squared `eᵀ Σ⁻¹ e` of a 3x3 row-major symmetric covariance,
     * through the adjugate. A singular or non positive definite covariance gives infinity.
     */
    private fun nees(m: DoubleArray, e: DoubleArray): Double {
        val c00 = m[4] * m[8] - m[5] * m[7]
        val c01 = m[5] * m[6] - m[3] * m[8]
        val c02 = m[3] * m[7] - m[4] * m[6]
        val det = m[0] * c00 + m[1] * c01 + m[2] * c02
        if (!(det > 0.0) || m[0] <= 0.0 || c00 <= 0.0) {
            return Double.POSITIVE_INFINITY
        }
        val c11 = m[0] * m[8] - m[2] * m[6]
        val c12 = m[1] * m[6] - m[0] * m[7]
        val c22 = m[0] * m[4] - m[1] * m[3]
        val c10 = m[2] * m[7] - m[1] * m[8]
        val c20 = m[1] * m[5] - m[2] * m[4]
        val c21 = m[2] * m[3] - m[0] * m[5]
        val x = c00 * e[0] + c10 * e[1] + c20 * e[2]
        val y = c01 * e[0] + c11 * e[1] + c21 * e[2]
        val z = c02 * e[0] + c12 * e[1] + c22 * e[2]
        return (e[0] * x + e[1] * y + e[2] * z) / det
    }

    /** Walk north at [SPEED], level, with a constant attitude (device axes along ENU). */
    private class WalkNorth : Trajectory {
        override val durationSeconds = DURATION_SECONDS

        override fun truthAt(t: Double) = TruthState(
            Quaternion(1.0, 0.0, 0.0, 0.0),
            doubleArrayOf(0.0, SPEED * t, 0.0),
            doubleArrayOf(0.0, SPEED, 0.0)
        )

        override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

        override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
    }
}
