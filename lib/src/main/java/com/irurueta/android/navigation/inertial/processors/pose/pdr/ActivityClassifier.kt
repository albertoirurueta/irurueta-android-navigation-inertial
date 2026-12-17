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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import kotlin.math.abs

/**
 * Classifies the activity of the person carrying the device as at rest, walking or moving the
 * device without walking (context-adaptive moding, Groves 16.1.10).
 *
 * ## Inputs
 *
 * On every sample the caller gives the verdict of a stationarity detector (rest) and whether a
 * [StepDetector] reported a step, with the time of the step. Steps reported while at rest are
 * ignored.
 *
 * ## Rules
 *
 * Let `t_1 < … < t_n` be the steps of the last `windowSeconds`, `Δ_i = t_{i+1} − t_i` and
 * `Δ̄` their mean. The steps are regular when, for all i,
 *
 * - `1 / maximumCadenceHz ≤ Δ_i ≤ 1 / minimumCadenceHz`, and
 * - `|Δ_i − Δ̄| ≤ maximumIntervalVariation · Δ̄`.
 *
 * A step that breaks this starts the history again: it is not a *valid walking step*, but the ones
 * after it are not blamed for it. A step is valid when the history is regular and has
 * `minimumSteps` steps or, while already walking, 2 steps whose interval is also within
 * `maximumIntervalVariation` of that of the gait. One missed or spurious step therefore costs
 * that step, and not the recognition of the gait. [isWalkingStep] tells whether the last sample had
 * a valid step.
 *
 * The state is then
 *
 * - [ActivityState.AT_REST] once the rest verdict has held for `restEnterSeconds`;
 * - [ActivityState.WALKING] from the first valid walking step until `walkingExitTimeoutSeconds`
 *   pass without another one;
 * - [ActivityState.HANDHELD_MOTION] when the device is not at rest and there is no walking, once
 *   the data cover a window (after a reset) or immediately after leaving rest or walking;
 * - [ActivityState.UNKNOWN] only at the start.
 *
 * The thresholds are time based, so the behavior does not depend on the sampling rate. Leaving
 * rest is immediate. Not thread-safe; nothing is allocated per sample.
 *
 * ## Limits
 *
 * A device carried in a pocket or while running may be reported as walking or not depending on
 * its cadence; the cadence limits are the only discrimination. A person who walks slowly (below
 * the minimum cadence) is reported as [ActivityState.HANDHELD_MOTION].
 *
 * @param settings classifier settings.
 * @see ActivityClassifierSettings
 */
class ActivityClassifier(settings: ActivityClassifierSettings = ActivityClassifierSettings()) {

    /**
     * Classifier settings. New settings apply from the next sample.
     */
    var settings: ActivityClassifierSettings = settings

    /**
     * Current activity.
     */
    var state: ActivityState = ActivityState.UNKNOWN
        private set

    /**
     * Number of steps accepted as part of a walking gait since the last [reset].
     */
    var walkingStepCount: Int = 0
        private set

    /**
     * Whether the last processed sample had a step that belongs to a walking gait, so that its
     * duration is that of one step. It is false for samples without a step, for the steps before
     * the gait is recognised and for the step after a missed or a spurious one.
     */
    var isWalkingStep: Boolean = false
        private set

    /**
     * Times of the steps of the history, oldest first, in nanoseconds; the first [count] are valid.
     */
    private val stepTimes = LongArray(MAX_STEPS)
    /** Number of steps in [stepTimes]. */
    private var count = 0
    /** Whether a sample has been processed, so that [startNs] is valid. */
    private var hasStart = false
    /** Timestamp of the first sample, in nanoseconds. */
    private var startNs = 0L
    /** Timestamp of the last sample, in nanoseconds. */
    private var lastTimestamp = 0L
    /** Timestamp at which the current rest verdict started, in nanoseconds. */
    private var restSinceNs = 0L
    /** Whether the last sample was reported at rest. */
    private var isResting = false
    /** Time of the last valid walking step, in nanoseconds. */
    private var lastValidStepNs = 0L
    /** Mean step interval of the recognised gait, in seconds. */
    private var gaitInterval = 0.0

    /**
     * Processes one sample.
     *
     * @param atRest true if the stationarity detector reports rest.
     * @param stepDetected true if a step was detected in this sample.
     * @param stepTimeNs time of the detected step, in nanoseconds (ignored if no step).
     * @param timestampNs timestamp of the sample, in nanoseconds. A timestamp before the previous
     * one resets the classifier.
     * @return the activity after this sample.
     */
    fun process(
        atRest: Boolean,
        stepDetected: Boolean,
        stepTimeNs: Long,
        timestampNs: Long
    ): ActivityState {
        if (hasStart && timestampNs < lastTimestamp) {
            reset()
        }
        if (!hasStart) {
            hasStart = true
            startNs = timestampNs
        }
        lastTimestamp = timestampNs
        isWalkingStep = false
        val current = settings

        if (atRest) {
            if (!isResting) {
                isResting = true
                restSinceNs = timestampNs
            }
        } else {
            isResting = false
        }

        if (isResting) {
            count = 0
            if (seconds(timestampNs - restSinceNs) >= current.restEnterSeconds) {
                state = ActivityState.AT_REST
            } else if (state == ActivityState.WALKING) {
                // rest not confirmed yet: keep walking until the timeout
                checkWalkingTimeout(current, timestampNs)
            }
            return state
        }

        if (stepDetected) {
            if (addStep(current, stepTimeNs) && isWalkingGait(current)) {
                isWalkingStep = true
                lastValidStepNs = stepTimeNs
                walkingStepCount++
                state = ActivityState.WALKING
            }
        }

        when (state) {
            ActivityState.WALKING -> checkWalkingTimeout(current, timestampNs)
            ActivityState.AT_REST -> state = ActivityState.HANDHELD_MOTION
            ActivityState.UNKNOWN -> if (seconds(timestampNs - startNs) >= current.windowSeconds) {
                state = ActivityState.HANDHELD_MOTION
            }
            ActivityState.HANDHELD_MOTION -> Unit
        }
        return state
    }

    /**
     * Discards the state and the history of steps, as after construction. Settings are kept.
     */
    fun reset() {
        state = ActivityState.UNKNOWN
        isWalkingStep = false
        walkingStepCount = 0
        count = 0
        hasStart = false
        startNs = 0L
        lastTimestamp = 0L
        restSinceNs = 0L
        isResting = false
        lastValidStepNs = 0L
        gaitInterval = 0.0
    }

    /**
     * Leaves walking when the last valid step is older than the timeout.
     *
     * @param current settings in use.
     * @param timestampNs time of the sample, in nanoseconds.
     */
    private fun checkWalkingTimeout(current: ActivityClassifierSettings, timestampNs: Long) {
        if (seconds(timestampNs - lastValidStepNs) > current.walkingExitTimeoutSeconds) {
            state = ActivityState.HANDHELD_MOTION
            count = 0
        }
    }

    /**
     * Adds a step to the history and drops those out of the window.
     *
     * @param current settings in use.
     * @param timeNs time of the step, in nanoseconds.
     * @return false if the step is not after the last one, and then it is ignored.
     */
    private fun addStep(current: ActivityClassifierSettings, timeNs: Long): Boolean {
        if (count > 0 && timeNs <= stepTimes[count - 1]) {
            return false
        }
        // drop the steps out of the window
        var first = 0
        while (first < count && seconds(timeNs - stepTimes[first]) > current.windowSeconds) {
            first++
        }
        if (first == 0 && count == MAX_STEPS) {
            first = 1
        }
        if (first > 0) {
            System.arraycopy(stepTimes, first, stepTimes, 0, count - first)
            count -= first
        }
        stepTimes[count++] = timeNs
        return true
    }

    /**
     * Whether the last step of the history is a valid walking step. A history that is not regular
     * is reduced to its last step.
     *
     * @param current settings in use.
     * @return true if the step belongs to a walking gait.
     */
    private fun isWalkingGait(current: ActivityClassifierSettings): Boolean {
        if (count < 2) {
            return false
        }
        val mean = seconds(stepTimes[count - 1] - stepTimes[0]) / (count - 1)
        if (!isRegular(current, mean)) {
            stepTimes[0] = stepTimes[count - 1]
            count = 1
            return false
        }
        if (count < current.minimumSteps && (state != ActivityState.WALKING ||
                    abs(mean - gaitInterval) > current.maximumIntervalVariation * gaitInterval)
        ) {
            return false
        }
        gaitInterval = mean
        return true
    }

    /**
     * Whether every interval of the history is within the cadence limits and close to the mean.
     *
     * @param current settings in use.
     * @param mean mean interval of the history, in seconds.
     * @return true if the steps are regular.
     */
    private fun isRegular(current: ActivityClassifierSettings, mean: Double): Boolean {
        val minInterval = 1.0 / current.maximumCadenceHz
        val maxInterval = 1.0 / current.minimumCadenceHz
        for (i in 1 until count) {
            val interval = seconds(stepTimes[i] - stepTimes[i - 1])
            if (interval < minInterval || interval > maxInterval ||
                abs(interval - mean) > current.maximumIntervalVariation * mean
            ) {
                return false
            }
        }
        return true
    }

    /**
     * Converts a time to seconds.
     *
     * @param nanos time, in nanoseconds.
     * @return the time, in seconds.
     */
    private fun seconds(nanos: Long): Double = nanos * NANOS_TO_SECONDS

    companion object {
        /**
         * Maximum number of steps kept in the window.
         */
        const val MAX_STEPS = 32

        /** Nanoseconds to seconds. */
        private const val NANOS_TO_SECONDS = 1e-9
    }
}
