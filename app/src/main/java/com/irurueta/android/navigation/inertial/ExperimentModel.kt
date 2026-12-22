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
    LIBRARY_CALIBRATION,

    /**
     * Same as [LIBRARY_CALIBRATION] with the noise profile removed from the [CalibrationResult],
     * to measure what the noise profile adds. It needs a result that has a noise profile.
     */
    LIBRARY_CALIBRATION_WITHOUT_NOISE
}

/**
 * Attitude filter used by every [ExperimentVariant] of a run.
 */
enum class ExperimentAttitudeFilter {
    /** Complementary attitude filter. */
    COMPLEMENTARY,

    /** Error-state Kalman attitude filter, which also takes its noise from a noise profile. */
    KALMAN
}

/**
 * Protocol of one experiment run.
 *
 * @property durationSeconds time the variants run before stopping automatically, in seconds.
 * @property expectedDisplacementMeters length of the move the user must perform, zero at rest.
 * @property expectedRotationDegrees angle the user must rotate the device, in degrees between 0
 * and 180, or null when the protocol has no rotation. A protocol with a rotation is judged by its
 * rotation error instead of its attitude drift.
 */
enum class ExperimentProtocol(
    val durationSeconds: Double,
    val expectedDisplacementMeters: Double,
    val expectedRotationDegrees: Double? = null
) {
    /** Device at rest, attitude metrics (300 s). */
    REST_ATTITUDE(300.0, 0.0),

    /** Device at rest, 6DoF metrics (60 s). */
    REST_POSE(60.0, 0.0),

    /** Move 0.5 m and stop (15 s to do it). */
    MOVE(15.0, 0.5),

    /** Rotate the device 90 degrees flat on the table and leave it still (15 s). */
    ROTATION(15.0, 0.0, 90.0),

    /**
     * Turn the device half a turn flat on the table and leave it still (60 s, which gives the
     * heading time to settle).
     */
    HALF_TURN(60.0, 0.0, 180.0)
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
 * @property rotationErrorDegrees difference between the rotated angle and the expected one in
 * degrees, or null when unknown or when the protocol has no rotation.
 * @property error reason of the failure, only shown when [status] is [VariantStatus.ERROR].
 */
@Immutable
data class VariantMetricsState(
    val id: String,
    val name: String,
    val status: VariantStatus = VariantStatus.EMPTY,
    val attitudeDriftDegrees: Double? = null,
    val positionErrorMeters: Double? = null,
    val rotationErrorDegrees: Double? = null,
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
 * Step of a running calibration, shown by the "Calibrate" region to tell the user what to do.
 *
 * The calibrator first measures the sensor noise at rest ([INITIALIZING]); after that the user
 * moves the device into several different positions and holds each one still. A position is
 * counted when the device moves away from it, so the steps alternate between [STILL] and
 * [MOVING] until enough positions are recorded and the calibrator solves ([SOLVING]).
 */
enum class CalibrationStep {
    /** The calibrator measures the noise at rest: keep the device completely still. */
    INITIALIZING,

    /**
     * Initialization is done and the device has not moved yet: move the device to a new
     * position and hold it still. The library reports the device as still right after
     * initialization; the step stays here until the first movement.
     */
    WAITING_FOR_POSITION,

    /** The device is moving between positions. */
    MOVING,

    /** The device is holding a position; it is counted when the device moves away. */
    STILL,

    /** Enough positions were recorded and the calibrator is solving the calibration. */
    SOLVING
}

/**
 * State rendered by [CalibrationExperimentScreen].
 *
 * @property calibratorPhase phase of the calibrator.
 * @property calibratorError reason of the calibrator failure, or null.
 * @property calibrationStep step of the running calibration, meaningful while [calibratorPhase]
 * is [CalibratorPhase.RUNNING].
 * @property initializationProgress fraction of the initialization at rest completed, from 0 to 1.
 * @property measurementsFound number of positions recorded so far.
 * @property measurementsRequired number of positions required to solve the calibration, zero
 * while unknown.
 * @property lastPositionSkipped true when the last still interval was too short to be counted
 * as a position. It stays set until the next position is recorded, so the note is still shown
 * once the device is held still again.
 * @property lastPositionRecorded true when a position was recorded and no new still interval has
 * started since. The library records a position when the device starts moving away from it, so
 * the moving step shows that the position was recorded instead of the generic moving text.
 * @property resultSummary calibration result in memory (solved or restored), in device axes, or
 * null when there is none. It is the one the library variant of the experiment uses.
 * @property resultSaved true when the result in memory is the one stored in app storage (it was
 * saved or restored), false when it is a new result that has not been saved.
 * @property hasResult true when a calibration result is in memory and can be saved or used.
 * @property hasSavedResult true when a calibration result is stored in app storage.
 * @property storageError reason why the result could not be saved or restored, or null.
 * @property protocol selected experiment protocol.
 * @property attitudeFilter selected attitude filter of the variants.
 * @property running true while the experiment runs.
 * @property elapsedSeconds seconds elapsed in the current run.
 * @property variants metrics rows, one per variant.
 */
@Immutable
data class CalibrationExperimentUiState(
    val calibratorPhase: CalibratorPhase = CalibratorPhase.IDLE,
    val calibratorError: String? = null,
    val calibrationStep: CalibrationStep = CalibrationStep.INITIALIZING,
    val initializationProgress: Float = 0f,
    val measurementsFound: Int = 0,
    val measurementsRequired: Int = 0,
    val lastPositionSkipped: Boolean = false,
    val lastPositionRecorded: Boolean = false,
    val resultSummary: CalibrationResultSummary? = null,
    val resultSaved: Boolean = false,
    val hasResult: Boolean = false,
    val hasSavedResult: Boolean = false,
    val storageError: String? = null,
    val protocol: ExperimentProtocol = ExperimentProtocol.REST_POSE,
    val attitudeFilter: ExperimentAttitudeFilter = ExperimentAttitudeFilter.COMPLEMENTARY,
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
     * Receives the progress and the outcome of a calibration.
     *
     * Every method, including [onCompleted] and [onError], is called on the main thread, so an
     * implementation can update UI state directly. The progress methods have empty default
     * bodies, so an implementation only overrides the events it needs.
     */
    interface Listener {
        /**
         * Called on the main thread when the calibration is solved.
         *
         * @param result solved calibration.
         */
        fun onCompleted(result: CalibrationResult)

        /**
         * Called on the main thread when the calibrator fails.
         *
         * @param reason description of the failure.
         */
        fun onError(reason: String)

        /**
         * Called on the main thread when the calibrator starts measuring the noise at rest.
         * The device must stay completely still until [onInitialized].
         */
        fun onInitializing() {
            // optional event
        }

        /**
         * Called on the main thread, periodically during initialization, with the number of
         * samples processed so far.
         *
         * @param processed number of samples processed so far.
         * @param total number of samples needed to finish the initialization.
         */
        fun onInitializationProgress(processed: Int, total: Int) {
            // optional event
        }

        /**
         * Called on the main thread when the initialization at rest finishes. From then on the
         * device must be moved into several different positions, holding each one still.
         */
        fun onInitialized() {
            // optional event
        }

        /**
         * Called on the main thread when the device becomes still.
         */
        fun onStill() {
            // optional event
        }

        /**
         * Called on the main thread when the device starts moving.
         */
        fun onMoving() {
            // optional event
        }

        /**
         * Called on the main thread when the still interval just left was too short to be
         * counted as a position.
         */
        fun onPositionSkipped() {
            // optional event
        }

        /**
         * Called on the main thread when a position is recorded, that is when the device moves
         * away after holding a position long enough.
         *
         * @param found number of positions recorded so far.
         * @param required number of positions required to solve the calibration.
         */
        fun onPositionRecorded(found: Int, required: Int) {
            // optional event
        }

        /**
         * Called on the main thread when enough positions are recorded and the calibrator
         * starts solving the calibration.
         */
        fun onSolving() {
            // optional event
        }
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
     * @param calibration calibration used by [ExperimentVariant.LIBRARY_CALIBRATION] and, without
     * its noise profile, by [ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE].
     * @param attitudeFilter attitude filter of every variant.
     * @param listener receives the samples. It is called on a sensor thread.
     * @return the variants that could not start with the reason, empty when all of them started.
     */
    fun start(
        variants: Set<ExperimentVariant>,
        calibration: CalibrationResult?,
        attitudeFilter: ExperimentAttitudeFilter,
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
