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

import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState

/**
 * Position of an estimate in the map frame with its horizontal covariance.
 *
 * @property x map x in meters.
 * @property y map y in meters.
 * @property covarianceXx variance of x in m².
 * @property covarianceXy covariance of x and y in m².
 * @property covarianceYy variance of y in m².
 */
data class MapEstimate(
    val x: Double = Double.NaN,
    val y: Double = Double.NaN,
    val covarianceXx: Double = Double.NaN,
    val covarianceXy: Double = Double.NaN,
    val covarianceYy: Double = Double.NaN
) {
    /** True when [x] and [y] are finite. */
    val isAvailable: Boolean
        get() = x.isFinite() && y.isFinite()
}

/**
 * Counters of the fusion health.
 *
 * @property accepted measurements whose update was applied to the filter.
 * @property rejected measurements rejected by the gate.
 * @property skipped fixes skipped for arriving too close to the previous one.
 * @property stale measurements discarded as too old.
 * @property dropped measurements dropped because the queue was full.
 */
data class FusionHealth(
    val accepted: Long = 0L,
    val rejected: Long = 0L,
    val skipped: Long = 0L,
    val stale: Long = 0L,
    val dropped: Long = 0L
)

/**
 * Error summary at checkpoints of one source, in meters.
 *
 * @property count number of checkpoints scored.
 * @property rms horizontal root mean square error.
 * @property percentile95 95th percentile of the horizontal error.
 * @property maximum maximum horizontal error.
 */
data class CheckpointSummary(
    val count: Int = 0,
    val rms: Double = 0.0,
    val percentile95: Double = 0.0,
    val maximum: Double = 0.0
)

/**
 * Immutable snapshot of a fused location run, published by [FusedLocationSession] at a coalesced
 * rate for the screen.
 *
 * @property running true while the session runs.
 * @property wifi Wi-Fi only position from [WifiPositionSolver]; not available until enough ranges
 * were received.
 * @property fused fused position in the map frame with its covariance; not available until the map is
 * aligned.
 * @property fusedHeightMeters fused height above the floor.
 * @property headingRad fused heading in the map frame in radians.
 * @property headingSigmaRad standard deviation of the heading in radians, `NaN` while unaligned.
 * @property headingAidingState state of the heading aiding.
 * @property health counters of the fusion health.
 * @property lastRangeInnovation last normalised innovation squared of a range, `NaN` if none.
 * @property lastFixInnovation last normalised innovation squared of a fix, `NaN` if none.
 * @property secondsSinceLastMeasurement seconds since the last Wi-Fi range was received, `NaN` if
 * none.
 * @property outputRateHz rate of the fused output in hertz, `NaN` until measured.
 * @property rangeCount number of ranges received since start.
 * @property checkpointWifi checkpoint errors of the Wi-Fi only position.
 * @property checkpointFused checkpoint errors of the fused position.
 * @property answeringCount access points of the plan that gave a range in the last seconds (the window of
 * [WifiPositionSolver], see [FusedLocationOptions.solverWindowSeconds]).
 * @property recordingErrorCount lines of the recording that could not be written.
 */
data class FusedLocationUiState(
    val running: Boolean = false,
    val wifi: MapEstimate = MapEstimate(),
    val fused: MapEstimate = MapEstimate(),
    val fusedHeightMeters: Double = Double.NaN,
    val headingRad: Double = Double.NaN,
    val headingSigmaRad: Double = Double.NaN,
    val headingAidingState: HeadingAidingState = HeadingAidingState.UNALIGNED,
    val health: FusionHealth = FusionHealth(),
    val lastRangeInnovation: Double = Double.NaN,
    val lastFixInnovation: Double = Double.NaN,
    val secondsSinceLastMeasurement: Double = Double.NaN,
    val outputRateHz: Double = Double.NaN,
    val rangeCount: Long = 0L,
    val checkpointWifi: CheckpointSummary = CheckpointSummary(),
    val checkpointFused: CheckpointSummary = CheckpointSummary(),
    val answeringCount: Int = 0,
    val recordingErrorCount: Long = 0L
)
