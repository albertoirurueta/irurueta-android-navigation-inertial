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

import androidx.compose.runtime.Immutable
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult

/**
 * Sensor configuration compared by the calibration experiment. All variants run at the same time
 * on the same motion, so their metrics are comparable.
 */
enum class ExperimentVariant {
    /** Calibrated Android sensor types (Android removes its own bias estimate). */
    ANDROID_CALIBRATED,

    /** Uncalibrated Android sensor types, compensated with the bias reported by Android. */
    ANDROID_UNCALIBRATED,

    /** Uncalibrated Android sensor types, compensated with the library [CalibrationResult]. */
    LIBRARY_CALIBRATION
}

/**
 * Protocol of one experiment run.
 *
 * @property durationSeconds time the variants run before stopping automatically, in seconds.
 * @property expectedDisplacementMeters length of the move the user must perform, zero at rest.
 */
enum class ExperimentProtocol(val durationSeconds: Double, val expectedDisplacementMeters: Double) {
    /** Device at rest, attitude metrics (300 s). */
    REST_ATTITUDE(300.0, 0.0),

    /** Device at rest, 6DoF metrics (60 s). */
    REST_POSE(60.0, 0.0),

    /** Move 0.5 m and stop (15 s to do it). */
    MOVE(15.0, 0.5)
}

/**
 * Visual state of a [VariantMetricsRow].
 */
enum class VariantStatus {
    /** Metrics are available. */
    DEFAULT,

    /** The variant is running, partial metrics are shown. */
    RUNNING,

    /** No run has produced metrics yet. */
    EMPTY,

    /** The variant could not run or failed. */
    ERROR
}

/**
 * State rendered by a [VariantMetricsRow].
 *
 * @property id stable identifier of the row, used as list key.
 * @property name display name of the variant.
 * @property status visual state.
 * @property attitudeDriftDegrees attitude drift in degrees, or null when unknown.
 * @property positionErrorMeters position error in meters, or null when unknown.
 * @property error reason of the failure, only shown when [status] is [VariantStatus.ERROR].
 */
@Immutable
data class VariantMetricsState(
    val id: String,
    val name: String,
    val status: VariantStatus = VariantStatus.EMPTY,
    val attitudeDriftDegrees: Double? = null,
    val positionErrorMeters: Double? = null,
    val error: String? = null
)

/**
 * Phase of the calibrator of the "Calibrate" region.
 */
enum class CalibratorPhase {
    /** Not started. */
    IDLE,

    /** Collecting static intervals, the user must hold the device still in several poses. */
    RUNNING,

    /** Calibration solved, the result is available. */
    DONE,

    /** The calibrator failed, see [CalibrationExperimentUiState.calibratorError]. */
    ERROR
}

/**
 * State rendered by [CalibrationExperimentScreen].
 *
 * @property calibratorPhase phase of the calibrator.
 * @property calibratorError reason of the calibrator failure, or null.
 * @property hasResult true when a calibration result is in memory and can be saved or used.
 * @property hasSavedResult true when a calibration result is stored in app storage.
 * @property storageError reason why the result could not be saved or restored, or null.
 * @property protocol selected experiment protocol.
 * @property running true while the experiment runs.
 * @property elapsedSeconds seconds elapsed in the current run.
 * @property variants metrics rows, one per variant.
 */
@Immutable
data class CalibrationExperimentUiState(
    val calibratorPhase: CalibratorPhase = CalibratorPhase.IDLE,
    val calibratorError: String? = null,
    val hasResult: Boolean = false,
    val hasSavedResult: Boolean = false,
    val storageError: String? = null,
    val protocol: ExperimentProtocol = ExperimentProtocol.REST_POSE,
    val running: Boolean = false,
    val elapsedSeconds: Int = 0,
    val variants: List<VariantMetricsState> = emptyList()
) {
    /**
     * True when at least one variant has metrics that can be exported.
     */
    val canExport: Boolean
        get() = variants.any { it.status == VariantStatus.DEFAULT }
}

/**
 * Device information attached to an exported report.
 *
 * @property model device model.
 * @property androidVersion Android release and API level.
 * @property timestampMillis time of the report in milliseconds since the epoch.
 * @property batteryTemperatureCelsius battery temperature in degrees Celsius (warm-device proxy),
 * or null when unknown.
 */
data class DeviceInfo(
    val model: String,
    val androidVersion: String,
    val timestampMillis: Long,
    val batteryTemperatureCelsius: Double?
)

/**
 * Runs the calibrator of the "Calibrate" region.
 */
interface CalibrationRunner {
    /**
     * Starts calibrating.
     *
     * @param listener receives the outcome.
     * @return false when the calibrator could not start (for example a missing sensor).
     */
    fun start(listener: Listener): Boolean

    /**
     * Stops calibrating. Does nothing when it is not running.
     */
    fun stop()

    /**
     * Receives the outcome of a calibration.
     */
    interface Listener {
        /**
         * Called when the calibration is solved.
         *
         * @param result solved calibration.
         */
        fun onCompleted(result: CalibrationResult)

        /**
         * Called when the calibrator fails.
         *
         * @param reason description of the failure.
         */
        fun onError(reason: String)
    }
}

/**
 * Runs every [ExperimentVariant] at the same time and notifies the pose of each one.
 */
interface ExperimentEngine {
    /**
     * Starts the given variants.
     *
     * @param variants variants to run.
     * @param calibration calibration used by [ExperimentVariant.LIBRARY_CALIBRATION].
     * @param listener receives the samples. It is called on a sensor thread.
     * @return the variants that could not start with the reason, empty when all of them started.
     */
    fun start(
        variants: Set<ExperimentVariant>,
        calibration: CalibrationResult?,
        listener: Listener
    ): Map<ExperimentVariant, String>

    /**
     * Stops every variant. Does nothing when not running.
     */
    fun stop()

    /**
     * Receives the samples of the variants.
     */
    fun interface Listener {
        /**
         * Called for every pose of a variant, on a sensor thread.
         *
         * @param variant variant that produced the sample.
         * @param timestampNanos time of the sample in nanoseconds.
         * @param attitude attitude quaternion (w, x, y, z). Reused, do not keep it.
         * @param position displacement from the start in meters. Reused, do not keep it.
         */
        fun onSample(
            variant: ExperimentVariant,
            timestampNanos: Long,
            attitude: DoubleArray,
            position: DoubleArray
        )
    }
}
