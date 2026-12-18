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

package com.irurueta.android.navigation.inertial

import android.content.Context
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame

/**
 * Subset of [LocalPoseEstimator] used by [FusedLocationSession]. It exists so that the session can
 * be unit tested without sensors: [LocalPoseFusionEstimator] adapts the real estimator.
 */
interface FusionEstimator {

    /**
     * Called on the sensor thread after each processed sample with its timestamp in nanoseconds.
     */
    var poseListener: ((timestampNs: Long) -> Unit)?

    /**
     * Called on the sensor thread when an external measurement has been processed. The result is
     * reused by the estimator.
     */
    var externalMeasurementListener: OnExternalMeasurementProcessedListener?

    /** State of the heading aiding. */
    val headingAidingState: HeadingAidingState

    /** Number of external measurements dropped because the queue was full. */
    val droppedCount: Long

    /** Number of external measurements discarded as too old. */
    val staleCount: Long

    /** Number of fixes and ranges rejected by the gate. */
    val rejectedCount: Int

    /** Number of fixes skipped because they were too close to the previous one. */
    val skippedCount: Int

    /**
     * Starts the estimator.
     *
     * @return `true` if started.
     */
    fun start(): Boolean

    /** Stops the estimator. */
    fun stop()

    /**
     * Submits a position fix in the map frame (2D, 2x2 covariance).
     *
     * @param timestampNs time of the fix in nanoseconds (`elapsedRealtimeNanos` base).
     * @param x map x in meters.
     * @param y map y in meters.
     * @param covariance 2x2 covariance in m². It is copied.
     * @param sourceId identifier of the source.
     * @return `true` if queued.
     */
    fun submitPositionFix(
        timestampNs: Long,
        x: Double,
        y: Double,
        covariance: Matrix,
        sourceId: Int
    ): Boolean

    /**
     * Submits a range to a located access point in the map frame.
     *
     * @param timestampNs time of the range in nanoseconds (`elapsedRealtimeNanos` base).
     * @param rangeMeters measured distance in meters.
     * @param rangeStandardDeviation standard deviation of the range in meters.
     * @param x map x of the access point.
     * @param y map y of the access point.
     * @param height height of the access point above the floor.
     * @param locatedPointCovariance optional 3x3 covariance of the access point position.
     * @param sourceId identifier of the access point.
     * @return `true` if queued.
     */
    fun submitRange(
        timestampNs: Long,
        rangeMeters: Double,
        rangeStandardDeviation: Double,
        x: Double,
        y: Double,
        height: Double,
        locatedPointCovariance: Matrix?,
        sourceId: Int
    ): Boolean

    /**
     * Gets the position in the map frame.
     *
     * @param result array of length 3 `(x, y, height)`.
     */
    fun getMapPosition(result: DoubleArray)

    /**
     * Gets the 3x3 covariance of the position in the map frame, row major.
     *
     * @param result array of length 9.
     * @return `true` if available.
     */
    fun getMapPositionCovariance(result: DoubleArray): Boolean

    /**
     * Gets the heading in the map frame in radians.
     *
     * @return heading from the map x axis towards the map y axis.
     */
    fun getMapHeading(): Double

    /**
     * Gets the standard deviation of the heading in radians, or `NaN` when unaligned.
     *
     * @return standard deviation in radians.
     */
    fun getMapYawStandardDeviation(): Double
}

/**
 * Settings the factory needs to build the estimator of a fused location run.
 *
 * @property source which Wi-Fi measurements correct the filter.
 * @property useMagnetometer true to use the magnetometer in the attitude.
 * @property floorConstraint true to enable the floor (constant height) constraint.
 * @property pedestrian true to enable pedestrian dead reckoning. On by default: on a phone, with only two access
 * points answering between Wi-Fi positions, it cut the fused error at five checkpoints from 38.9 m to 5.5 m RMS
 * (see `wifi-fusion.adoc`).
 * @property headingAiding true to estimate the map alignment and heading from the Wi-Fi measurements.
 * @property alignment alignment of the start frame in the map when it is known beforehand.
 * @property alignmentKnown true when [alignment] is trusted and not estimated.
 * @property deviceHeightMeters height of the device above the floor in meters, used by the Wi-Fi only
 * solver and as the start height of the estimator when the alignment is not known.
 * @property solverWindowSeconds age after which the latest range of an access point is not used by
 * the Wi-Fi only solver.
 * @property calibration stored calibration applied to the estimator, or `null` for none. It is
 * ignored by the factory when it cannot be applied to the sensors of the estimator.
 */
data class FusedLocationOptions(
    val source: FusionSource = FusionSource.RANGES,
    val useMagnetometer: Boolean = true,
    val floorConstraint: Boolean = false,
    val pedestrian: Boolean = true,
    val headingAiding: Boolean = true,
    val alignment: MapAlignment = MapAlignment(),
    val alignmentKnown: Boolean = false,
    val deviceHeightMeters: Double = DEFAULT_DEVICE_HEIGHT_METERS,
    val solverWindowSeconds: Double = DEFAULT_SOLVER_WINDOW_SECONDS,
    val calibration: CalibrationResult? = null
) {
    init {
        require(deviceHeightMeters.isFinite()) { "deviceHeightMeters must be finite" }
        require(solverWindowSeconds > 0.0) { "solverWindowSeconds must be positive" }
    }

    /**
     * Options as `(name, value)` pairs, as they are written to a recording (see
     * [SensorRecordingWriter.writeOption]). The replay of the library tests reads these names.
     *
     * @return the options that change how a run is estimated.
     */
    fun recordedValues(): List<Pair<String, String>> = listOf(
        "source" to source.name,
        "magnetometer" to useMagnetometer.toString(),
        "floorConstraint" to floorConstraint.toString(),
        "pedestrian" to pedestrian.toString(),
        "headingAiding" to headingAiding.toString(),
        "alignmentKnown" to alignmentKnown.toString(),
        "deviceHeightMeters" to deviceHeightMeters.toString(),
        "solverWindowSeconds" to solverWindowSeconds.toString(),
        "calibration" to (calibration != null).toString()
    )

    /**
     * Alignment given to the estimator when it starts. An alignment that is not known starts at
     * [deviceHeightMeters]: the fixes are 2D and never correct the height, and from the floor the ranges
     * to near access points would be predicted too long.
     *
     * @return a new instance: [alignment] when [alignmentKnown], else [alignment] at the device height.
     */
    fun startAlignment(): MapAlignment {
        val result = MapAlignment().copyFrom(alignment)
        if (!alignmentKnown) {
            result.height = deviceHeightMeters
        }
        return result
    }

    companion object {
        /** Default height of a hand held device above the floor, in meters. */
        const val DEFAULT_DEVICE_HEIGHT_METERS = 1.2

        /** Default age limit of a range for the Wi-Fi only solver, in seconds. */
        const val DEFAULT_SOLVER_WINDOW_SECONDS = 3.0
    }
}

/**
 * Wi-Fi measurements that correct the filter. Only one kind does, so the information is never counted
 * twice (see `RangeUpdateMode`). The fixes are submitted in both cases, because the alignment of the map is
 * estimated from them.
 */
enum class FusionSource {
    /** Individual ranges to the located access points; the fixes only align the map. */
    RANGES,

    /** Position fixes computed by [WifiPositionSolver]. */
    FIXES
}

/**
 * Creates the estimator of a fused location run.
 */
fun interface FusionEstimatorFactory {
    /**
     * Creates a new estimator.
     *
     * @param plan floor plan, which gives the map frame.
     * @param options options of the run.
     * @return a new estimator, not started.
     */
    fun create(plan: FusedFloorPlan, options: FusedLocationOptions): FusionEstimator
}

/**
 * [FusionEstimator] over a [LocalPoseEstimator].
 *
 * @param estimator adapted estimator, built with [LocalPoseFusionEstimator.Factory].
 */
class LocalPoseFusionEstimator(private val estimator: LocalPoseEstimator) : FusionEstimator {

    /** Reused holder of the covariance of the position in the map frame read from the estimator. */
    private val covariance = PositionCovariance()

    override var poseListener: ((timestampNs: Long) -> Unit)? = null

    override var externalMeasurementListener: OnExternalMeasurementProcessedListener?
        get() = estimator.externalMeasurementListener
        set(value) {
            estimator.externalMeasurementListener = value
        }

    override val headingAidingState: HeadingAidingState
        get() = estimator.headingAidingState

    override val droppedCount: Long
        get() = estimator.externalDroppedCount

    override val staleCount: Long
        get() = estimator.externalStaleCount

    override val rejectedCount: Int
        get() = estimator.rejectedFixCount + estimator.rejectedRangeCount

    override val skippedCount: Int
        get() = estimator.skippedFixCount

    init {
        estimator.estimatePositionCovariance = true
        estimator.poseAvailableListener = LocalPoseEstimator.OnPoseAvailableListener { _, timestamp, _ ->
            poseListener?.invoke(timestamp)
        }
    }

    override fun start(): Boolean = estimator.start()

    override fun stop() = estimator.stop()

    override fun submitPositionFix(
        timestampNs: Long,
        x: Double,
        y: Double,
        covariance: Matrix,
        sourceId: Int
    ): Boolean = estimator.submitPositionFix(timestampNs, x, y, covariance, Double.NaN, sourceId)

    override fun submitRange(
        timestampNs: Long,
        rangeMeters: Double,
        rangeStandardDeviation: Double,
        x: Double,
        y: Double,
        height: Double,
        locatedPointCovariance: Matrix?,
        sourceId: Int
    ): Boolean = estimator.submitRange(
        timestampNs, rangeMeters, rangeStandardDeviation, x, y, height, locatedPointCovariance,
        sourceId
    )

    override fun getMapPosition(result: DoubleArray) = estimator.getMapPosition(result)

    override fun getMapPositionCovariance(result: DoubleArray): Boolean {
        if (!estimator.getPositionCovariance(covariance, PositionFrame.MAP)) {
            return false
        }
        covariance.covariance.copyInto(result, 0, 0, COVARIANCE_SIZE)
        return true
    }

    override fun getMapHeading(): Double = estimator.getMapHeading()

    override fun getMapYawStandardDeviation(): Double = estimator.getMapYawStandardDeviation()

    /**
     * Factory of [LocalPoseFusionEstimator] over a real [LocalPoseEstimator].
     *
     * @param context context used to access the sensors.
     */
    class Factory(private val context: Context) : FusionEstimatorFactory {
        override fun create(plan: FusedFloorPlan, options: FusedLocationOptions): FusionEstimator {
            val filterSettings = PoseFilterSettings(
                rangeUpdateMode = if (options.source == FusionSource.RANGES) {
                    RangeUpdateMode.RANGES
                } else {
                    RangeUpdateMode.FIXES
                },
                floorConstraintEnabled = options.floorConstraint
            )
            val estimator = LocalPoseEstimator(
                context,
                useMagnetometer = options.useMagnetometer,
                poseFilterSettings = filterSettings,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = if (options.headingAiding) {
                    HeadingAidingSettings(alignmentKnown = options.alignmentKnown)
                } else {
                    null
                },
                pedestrianSettings = if (options.pedestrian) PedestrianSettings() else null
            )
            estimator.mapFrame = plan.mapFrame
            estimator.mapAlignment = options.startAlignment()
            options.calibration?.let {
                try {
                    estimator.calibration = it
                } catch (ignored: IllegalArgumentException) {
                    // not applicable to these sensors: the run goes on without calibration
                }
            }
            return LocalPoseFusionEstimator(estimator)
        }
    }

    private companion object {
        /** Size of a 3x3 covariance, row major. */
        const val COVARIANCE_SIZE = 9
    }
}
