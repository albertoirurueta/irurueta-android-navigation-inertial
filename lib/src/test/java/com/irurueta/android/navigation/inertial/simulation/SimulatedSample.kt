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

import com.irurueta.geometry.Quaternion

/**
 * Ground truth state of a simulated device at one instant.
 *
 * All values are expressed with respect to the local East-North-Up (ENU) world frame, which is the
 * frame used by Android sensors.
 *
 * @property attitude device-to-ENU rotation (Hamilton quaternion, body-to-navigation): it
 * transforms vectors expressed in the device frame into the ENU frame.
 * @property positionEnu device position in the ENU frame, in meters (east, north, up).
 * @property velocityEnu device velocity in the ENU frame, in meters per second (east, north, up).
 */
data class TruthState(
    val attitude: Quaternion,
    val positionEnu: DoubleArray,
    val velocityEnu: DoubleArray
)

/**
 * One simulated sample of the three inertial sensors plus the ground truth at the same instant.
 *
 * Sensor values are expressed in the Android device frame (x right, y up along the screen, z out
 * of the screen) using Android sensor units.
 *
 * @property timestampNs sample timestamp, in nanoseconds.
 * @property accelerometer specific force measured by the accelerometer `[x, y, z]`, in m/s². At
 * rest and flat it reads `+g` on z.
 * @property gyroscope angular speed of the device with respect to the ENU frame, expressed in
 * the device frame `[x, y, z]`, in rad/s.
 * @property magnetometer magnetic flux density `[x, y, z]`, in microtesla (µT).
 * @property gravity reading of the gravity sensor `[x, y, z]`, in m/s². Android derives it from the
 * accelerometer, so it is `Rᵀ [0, 0, g]ᵀ` corrupted by the accelerometer errors (bias, scale factor,
 * cross-coupling and noise) but free of linear acceleration. It is never taken from the truth
 * unmodified unless the error model is [ImuErrorModel.NONE].
 * @property truth ground truth at [timestampNs].
 */
data class SimulatedSample(
    val timestampNs: Long,
    val accelerometer: DoubleArray,
    val gyroscope: DoubleArray,
    val magnetometer: DoubleArray,
    val gravity: DoubleArray,
    val truth: TruthState
)
