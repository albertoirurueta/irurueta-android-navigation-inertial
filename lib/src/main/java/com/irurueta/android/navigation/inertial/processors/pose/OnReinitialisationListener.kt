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
 * Listener notified when the built-in updater of the external measurements re-initialises part of
 * the state because its gate has dropped too many of them (see "Position fix gating" and the range
 * updates in [LocalPoseProcessor]). A re-initialisation is not a correction weighted by the
 * uncertainties: it is the moment at which the published position can jump, so an application
 * can animate the change, mark it on the track, discard what it accumulated over it, or ignore
 * it.
 *
 * Each re-initialisation raises exactly one event, counted by
 * [LocalPoseProcessor.reinitialisationCount] (position) or
 * [LocalPoseProcessor.rangeReinitialisationCount] (ranges). Measurements that are applied,
 * inflated, skipped or rejected without re-initialising raise none. The other re-initialisations
 * of the filter raise none either: the height and vertical velocity replaced by the floor
 * constraint, the estimation of the map alignment, and the covariance restored after a filter
 * fault.
 *
 * **Thread and time of the call.** The event is raised on the thread that processes the samples,
 * as soon as the measurement has been processed: after the sample has been integrated and
 * [LocalPoseProcessor.OnProcessedListener] notified, and before
 * [com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener]
 * receives the result of the measurement that caused it. Only primitives are passed, so nothing
 * is allocated. Return quickly and do not feed the processor from inside the call. An exception
 * thrown by the listener is not caught: it reaches the code that feeds the samples, with the
 * re-initialisation already complete.
 *
 * `timestampNs` is the time of the last processed sample, in nanoseconds on the clock of the
 * inertial samples, which is the state that was changed. It is not the time of the measurement,
 * which can be older and is reported by the external measurement listener that follows.
 */
interface OnReinitialisationListener {

    /**
     * Called when the position has been replaced by a position fix after
     * [PoseFilterSettings.positionFixReinitialisationCount] consecutive rejections of its source
     * (or the count of its profile).
     *
     * The deltas are the change of the displacement in the local navigation frame (North, East,
     * Down axes fixed at the start position), in meters, new minus old: the change of
     * [LocalPoseProcessor.getNedDisplacement]. They are not in map axes.
     *
     * Inside the call the displacement, map and global positions and the position covariance
     * already hold the new values. [LocalPoseProcessor.poseTransformation], and so the pose
     * delivered for this sample, still holds the old position: the jump reaches it with the next
     * sample, together with the motion of that sample. The history of past positions
     * ([LocalPoseProcessor.getMapPositionAt]) has already been shifted too.
     *
     * @param timestampNs time of the sample whose state changed, in nanoseconds.
     * @param sourceId source of the fix that replaced the position.
     * @param profile profile of that fix.
     * @param deltaNorthMeters change of the north displacement, in meters.
     * @param deltaEastMeters change of the east displacement, in meters.
     * @param deltaDownMeters change of the down displacement, in meters; 0 for a horizontal-only
     * fix, which does not change the height.
     */
    fun onPositionReinitialised(
        timestampNs: Long,
        sourceId: Int,
        profile: Int,
        deltaNorthMeters: Double,
        deltaEastMeters: Double,
        deltaDownMeters: Double
    )

    /**
     * Called when the ranges of at least two access points have been dropped often enough
     * ([PoseFilterSettings.rangeReinitialisationCount]) that the covariance of the horizontal
     * position, horizontal velocity and tilt is made large again.
     *
     * The position does not change at this moment: the following ranges (or fixes) move it with a
     * large gain, so an application can expect the published position to move quickly from now on
     * and, for example, show it as uncertain.
     *
     * @param timestampNs time of the sample whose state changed, in nanoseconds.
     * @param sourceId source of the range that completed the run. The run includes ranges of
     * other sources too.
     * @param positionStandardDeviationMeters root mean square of the innovations of the dropped
     * ranges of the run, in meters. It is the standard deviation given to the north and to the
     * east position errors; an axis whose standard deviation was already larger keeps it, so read
     * [LocalPoseProcessor.getPositionStandardDeviations] for the resulting values.
     */
    fun onRangeCovarianceReinitialised(
        timestampNs: Long,
        sourceId: Int,
        positionStandardDeviationMeters: Double
    )
}
