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
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.processors.attitude.RelativeGyroscopeAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.RelativeGyroscopeAttitudeProcessor.StepType

/**
 * Estimates relative attitude respect to start attitude by integrating gyroscope sensor data
 * without using any additional sensors.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @param context Android context.
 * @param sensorType One of the supported gyroscope sensor types.
 * @param sensorDelay Delay of gyroscope between samples.
 * @param estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @param estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @param attitudeAvailableListener listener to notify when a new attitude measurement is
 * available.
 * @param accuracyChangedListener listener to notify changes in accuracy.
 * @param stepType integration scheme used on each step (Runge-Kutta by default).
 */
class RelativeGyroscopeAttitudeEstimator(
    context: Context,
    sensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    sensorDelay: SensorDelay = SensorDelay.FASTEST,
    estimateCoordinateTransformation: Boolean = false,
    estimateEulerAngles: Boolean = true,
    attitudeAvailableListener: OnAttitudeAvailableListener<RelativeGyroscopeAttitudeEstimator>? = null,
    accuracyChangedListener: OnAccuracyChangedListener<RelativeGyroscopeAttitudeEstimator>? = null,
    stepType: StepType = StepType.RUNGE_KUTTA
) : BaseRelativeGyroscopeAttitudeEstimator<RelativeGyroscopeAttitudeEstimator>(
    context,
    sensorType,
    sensorDelay,
    estimateCoordinateTransformation,
    estimateEulerAngles,
    attitudeAvailableListener,
    accuracyChangedListener
) {
    /**
     * Internal processor in charge of estimating attitude based on gyroscope measurements.
     */
    override val processor = RelativeGyroscopeAttitudeProcessor(stepType = stepType)

    /**
     * Integration scheme used on each step. Changing it takes effect on the next sample.
     */
    var stepType: StepType
        get() = processor.stepType
        set(value) {
            processor.stepType = value
        }
}