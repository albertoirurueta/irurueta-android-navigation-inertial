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
import kotlin.math.cos
import kotlin.math.sin

/**
 * Data of the fused location screen tests: plans of a few, a typical and many access points, and
 * states of a run without signal, in progress and with a long trail.
 */
object FusedLocationFixtures {

    /** Number of access points of the `minimal` size. */
    const val MINIMAL_ACCESS_POINTS = 1

    /** Number of access points of the `typical` size. */
    const val TYPICAL_ACCESS_POINTS = 4

    /** Number of access points of the `many` size. */
    const val MANY_ACCESS_POINTS = 40

    /** Sizes of the fixtures, by name. */
    val SIZES = linkedMapOf(
        "minimal" to MINIMAL_ACCESS_POINTS,
        "typical" to TYPICAL_ACCESS_POINTS,
        "many" to MANY_ACCESS_POINTS
    )

    /**
     * Builds a plan of 20 m x 10 m with access points spread along its perimeter and four
     * checkpoints.
     *
     * @param accessPoints number of access points.
     * @param yDown whether the y axis of the map points down.
     * @return the plan.
     */
    fun plan(accessPoints: Int, yDown: Boolean = false): FusedFloorPlan {
        val aps = List(accessPoints) {
            val t = 2.0 * Math.PI * it / accessPoints
            FusedAccessPoint(bssid(it), 10.0 + 10.0 * cos(t), 5.0 + 5.0 * sin(t), 2.5, 0.1)
        }
        val checkpoints = listOf(
            FusedCheckpoint("c1", 2.0, 2.0), FusedCheckpoint("c2", 18.0, 2.0),
            FusedCheckpoint("c3", 18.0, 8.0), FusedCheckpoint("c4", 2.0, 8.0)
        )
        return FusedFloorPlan(
            com.irurueta.android.navigation.inertial.processors.external.MapFrame(yDown = yDown),
            aps, checkpoints
        )
    }

    /**
     * Address of an access point of [plan].
     *
     * @param index index in the plan.
     * @return invented address, of the range reserved for local use.
     */
    fun bssid(index: Int): String = "02:00:00:00:00:%02x".format(index)

    /**
     * Scan that finds every access point of a plan and one more without Wi-Fi RTT.
     *
     * @param count number of access points of the plan.
     * @return access points, strongest first.
     */
    fun nearby(count: Int): List<NearbyAccessPoint> =
        List(count) { NearbyAccessPoint(bssid(it), "office", -40 - it, true) } +
            NearbyAccessPoint("02:00:00:00:01:00", "", -90, false)

    /**
     * Builds the trail of a walk along a line with a lateral wobble.
     *
     * @param count number of points.
     * @return trail points.
     */
    fun trail(count: Int): List<MapPoint> = List(count) {
        val f = it.toDouble() / maxOf(count - 1, 1)
        MapPoint(2.0 + 16.0 * f, 2.0 + 6.0 * f + 0.5 * sin(f * 40.0))
    }

    /**
     * State of a run that started and has not received any range.
     *
     * @return the state.
     */
    fun noSignal() = FusedLocationUiState(running = true)

    /**
     * State of a run in progress.
     *
     * @return the state.
     */
    fun running() = FusedLocationUiState(
        running = true,
        wifi = MapEstimate(10.5, 5.5, 1.2, 0.4, 0.6),
        fused = MapEstimate(10.0, 5.0, 0.25, -0.05, 0.1),
        fusedHeightMeters = 0.0,
        headingRad = Math.PI / 4.0,
        headingSigmaRad = 0.08,
        headingAidingState = HeadingAidingState.ALIGNED,
        health = FusionHealth(accepted = 340, rejected = 12, skipped = 3, stale = 1, dropped = 0),
        lastRangeInnovation = 0.9,
        lastFixInnovation = Double.NaN,
        secondsSinceLastMeasurement = 0.4,
        outputRateHz = 198.0,
        rangeCount = 355,
        checkpointWifi = CheckpointSummary(2, 1.1, 1.4, 1.5),
        checkpointFused = CheckpointSummary(2, 0.6, 0.8, 0.85)
    )

    /**
     * State of a screen over a plan with a trail.
     *
     * @param plan floor plan, or `null`.
     * @param ui state of the run.
     * @param trailPoints number of points of the trail.
     * @return the state.
     */
    fun screen(
        plan: FusedFloorPlan?,
        ui: FusedLocationUiState,
        trailPoints: Int = 0
    ) = FusedLocationScreenState(
        plan = plan,
        planName = if (plan == null) "" else "Sample plan",
        ui = ui,
        trail = trail(trailPoints),
        calibrationAvailable = true,
        nearby = plan?.let { nearby(it.accessPoints.size) },
        recording = ui.running && ui.rangeCount > 0,
        recordingPath = if (ui.running && ui.rangeCount > 0) "/sdcard/recordings/run1_fused.csv" else null,
        nextCheckpointId = plan?.checkpoints?.getOrNull(if (ui.rangeCount > 0) 2 else 0)?.id,
        markedCheckpointIds = if (ui.rangeCount > 0) setOf("c1", "c2") else emptySet()
    )
}
