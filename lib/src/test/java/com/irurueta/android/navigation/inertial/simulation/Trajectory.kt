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
package com.irurueta.android.navigation.inertial.simulation

/**
 * Analytic ground truth trajectory of a device.
 *
 * Every quantity is a closed-form function of time, so no numerical integration drift exists in
 * the reference. Frames: attitude is device-to-ENU; angular rate is expressed in the device frame;
 * position, velocity and acceleration are expressed in the ENU frame. Time is in seconds from the
 * start of the trajectory.
 */
interface Trajectory {
    /**
     * Total duration of the trajectory, in seconds.
     */
    val durationSeconds: Double

    /**
     * Gets the ground truth (attitude device-to-ENU, position in m and velocity in m/s, both ENU)
     * at time [t].
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return ground truth at [t].
     */
    fun truthAt(t: Double): TruthState

    /**
     * Gets the angular rate of the device with respect to the ENU frame, expressed in the device
     * frame, at time [t].
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return angular rate `[x, y, z]` in rad/s.
     */
    fun angularRateDevice(t: Double): DoubleArray

    /**
     * Gets the kinematic (coordinate) acceleration of the device in the ENU frame at time [t].
     * This excludes gravity: a static device has zero acceleration.
     *
     * @param t time in seconds, in `[0, durationSeconds]`.
     * @return acceleration `[east, north, up]` in m/s².
     */
    fun accelerationEnu(t: Double): DoubleArray
}
