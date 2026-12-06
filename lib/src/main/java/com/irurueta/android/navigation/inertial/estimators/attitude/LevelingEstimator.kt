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

package com.irurueta.android.navigation.inertial.estimators.attitude

import android.content.Context
import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.processors.attitude.LevelingProcessor
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit

/**
 * Estimates leveling of device (roll and pitch angle ignoring yaw angle) by estimating gravity
 * vector using accelerometer measurements only, or by using Android's gravity sensor.
 * This estimator does not estimate attitude yaw angle, as either a magnetometer or very accurate
 * gyroscope would be needed.
 * When device is placed vertically (pitch values close to 90 degrees), this estimator might become
 * unreliable. If device is expected to be in this orientation, avoid using this estimator and use
 * a complementary attitude estimator (which also uses the gyroscope) instead.
 *
 * How it works: the gravity direction in the body frame is taken either from the accelerometer,
 * low-pass filtered with [accelerometerAveragingFilter] to remove the linear acceleration of the
 * device, or from the Android gravity sensor, which is already filtered by the platform. Roll
 * and pitch then follow from the components of that vector `(gx, gy, gz)` in NED body axes
 * (Groves eq. 5.101):
 * ```
 * roll = atan2(-gy, -gz)
 * pitch = atan(gx / sqrt(gy² + gz²))
 * ```
 * and the attitude is the quaternion of the Euler angles (roll, pitch, 0): yaw is set to zero,
 * not estimated. Only the direction of the vector matters, not its norm.
 *
 * Limits: the equations hold at rest. A linear acceleration `a` is read as a tilt of about
 * `atan(a / g)` while it lasts, the accelerometer path lags a rotation by the time constant of
 * the filter, and a horizontal accelerometer bias is indistinguishable from tilt.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @property sensorDelay Delay of accelerometer or gravity sensor between samples.
 * @property useAccelerometer true to use accelerometer sensor, false to use system gravity sensor.
 * @property accelerometerSensorType One of the supported accelerometer sensor types.
 * @property accelerometerAveragingFilter an averaging filter for accelerometer samples to obtain
 * sensed gravity component of specific force.
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property levelingAvailableListener listener to notify when a new leveling measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @property location Device location.
 * @property adjustGravityNorm indicates whether gravity norm must be adjusted to either Earth
 * standard norm, or norm at provided location. If no location is provided, this should only be
 * enabled when device is close to sea level.
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
class LevelingEstimator(
    context: Context,
    sensorDelay: SensorDelay = SensorDelay.GAME,
    useAccelerometer: Boolean = true,
    accelerometerSensorType: AccelerometerSensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> = LowPassAveragingFilter(),
    estimateCoordinateTransformation: Boolean = false,
    estimateEulerAngles: Boolean = true,
    levelingAvailableListener: OnLevelingAvailableListener<LevelingEstimator>? = null,
    accuracyChangedListener: OnAccuracyChangedListener<LevelingEstimator>? = null,
    location: Location? = null,
    adjustGravityNorm: Boolean = true
) : BaseLevelingEstimator<LevelingEstimator>(
    context,
    sensorDelay,
    useAccelerometer,
    accelerometerSensorType,
    accelerometerAveragingFilter,
    estimateCoordinateTransformation,
    estimateEulerAngles,
    levelingAvailableListener,
    accuracyChangedListener,
    adjustGravityNorm
) {
    /**
     * Internal processor to estimate leveled attitude from accelerometer or gravity measurements.
     */
    override val levelingProcessor = LevelingProcessor()

    /**
     * Gets or sets device location.
     * Location can be updated while this estimator is running to obtain more accurate attitude
     * estimations.
     */
    var location: Location? = location
        set(value) {
            field = value
            gravityProcessor.location = value
            accelerometerGravityProcessor.location = value
        }

    // initializes gravity processor
    init {
        gravityProcessor.location = location
        accelerometerGravityProcessor.location = location

        gravityProcessor.adjustGravityNorm = adjustGravityNorm
        accelerometerGravityProcessor.adjustGravityNorm = adjustGravityNorm
    }
}