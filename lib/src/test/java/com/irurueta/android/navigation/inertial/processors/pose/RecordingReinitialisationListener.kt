/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.processors.pose

/**
 * [OnReinitialisationListener] that keeps the arguments of every event.
 */
internal class RecordingReinitialisationListener : OnReinitialisationListener {

    /** Arguments of each position re-initialisation, in declaration order. */
    val positions = mutableListOf<List<Number>>()

    /** Arguments of each range covariance re-initialisation, in declaration order. */
    val ranges = mutableListOf<List<Number>>()

    override fun onPositionReinitialised(
        timestampNs: Long,
        sourceId: Int,
        profile: Int,
        deltaNorthMeters: Double,
        deltaEastMeters: Double,
        deltaDownMeters: Double
    ) {
        positions += listOf(
            timestampNs, sourceId, profile, deltaNorthMeters, deltaEastMeters, deltaDownMeters
        )
    }

    override fun onRangeCovarianceReinitialised(
        timestampNs: Long,
        sourceId: Int,
        positionStandardDeviationMeters: Double
    ) {
        ranges += listOf(timestampNs, sourceId, positionStandardDeviationMeters)
    }
}
