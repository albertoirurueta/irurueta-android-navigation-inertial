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

package com.irurueta.android.navigation.inertial.processors.pose

/**
 * Decides when an attitude filter must stop correcting its tilt with the accelerometer because
 * the device is moving.
 *
 * An attitude filter takes the direction of the specific force as the vertical, which is only
 * right at rest: the acceleration of a move looks like tilt. Even a wrong tilt of 0.2 degrees that
 * changes during a move of 3 s moves the end point by centimetres, because the pose is integrated
 * with it and gravity leaks into the horizontal acceleration. While the pause lasts the tilt is
 * given by the gyroscope alone, whose drift over a few seconds is smaller.
 *
 * The correction is paused since the last rest, as soon as the device is not at rest any more,
 * and for at most a given time: longer than that the drift of the gyroscope would be worse than
 * the error it avoids, so the correction is resumed until the next rest. Before the first rest
 * it is never paused, so the attitude can converge.
 *
 * It does not allocate and is not thread safe.
 *
 * @see "Pose estimators" page (pose-estimators.adoc) of the documentation site.
 */
internal class TiltCorrectionPause {

    /**
     * Timestamp of the last sample at rest, in nanoseconds. Only meaningful when [rested].
     */
    private var lastRestTimestamp = 0L

    /**
     * Whether the device has been at rest since the last [reset].
     */
    private var rested = false

    /**
     * Updates the state with a sample and tells whether the tilt correction must be paused for it.
     *
     * @param stationary whether the device is at rest, as detected with the samples so far.
     * @param timestamp time of the sample in nanoseconds.
     * @param maximumSeconds longest pause in seconds. Zero never pauses.
     * @return `true` when the tilt must not be corrected with this sample.
     */
    fun update(stationary: Boolean, timestamp: Long, maximumSeconds: Double): Boolean {
        if (stationary) {
            rested = true
            lastRestTimestamp = timestamp
            return false
        }
        return rested && (timestamp - lastRestTimestamp) * NANOS_TO_SECONDS < maximumSeconds
    }

    /**
     * Forgets the last rest.
     */
    fun reset() {
        rested = false
        lastRestTimestamp = 0L
    }

    private companion object {
        const val NANOS_TO_SECONDS = 1e-9
    }
}
