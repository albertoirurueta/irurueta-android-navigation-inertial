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

package com.irurueta.android.navigation.inertial.processors.attitude

import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegrator
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegratorType

/**
 * Estimates relative attitude of device respect to an arbitrary initial attitude using gyroscope
 * measurements only.
 *
 * Attitude is a body-to-navigation (NED) Hamilton quaternion. A gyroscope measurement is a rotation
 * of the body frame, so each integration step is composed on the right:
 * `q_k = q_(k-1) ⊗ dq_body(ω, Δt)` (Groves, eq. 5.7), where `Δt` is the time between samples.
 *
 * Two integration schemes are available, see [StepType]. Runge-Kutta (default) uses the angular
 * speed of the previous and the current samples and is more accurate at the expense of some
 * additional cpu usage. On the first sample there is no previous angular speed, so the current one
 * is used as previous value of the following step.
 *
 * Assumptions and limits: no bias or noise compensation is done (other than the bias provided by
 * the sensor measurement), so error grows with time, and heading is arbitrary.
 *
 * @param processorListener listener to notify new relative attitudes.
 * @param stepType integration scheme used on each step.
 */
class RelativeGyroscopeAttitudeProcessor(
    processorListener: OnProcessedListener? = null,
    stepType: StepType = StepType.RUNGE_KUTTA
) : BaseRelativeGyroscopeAttitudeProcessor(processorListener) {

    /**
     * Integration scheme used on each step. Changing it takes effect on the next sample.
     */
    var stepType: StepType = stepType
        set(value) {
            field = value
            quaternionStepIntegrator = createIntegrator(value)
        }

    /**
     * Previous x-coordinate angular speed expressed in radians per second (rad/s).
     */
    private var previousWx = 0.0

    /**
     * Previous y-coordinate angular speed expressed in radians per second (rad/s).
     */
    private var previousWy = 0.0

    /**
     * Previous z-coordinate angular speed expressed in radians per second (rad/s).
     */
    private var previousWz = 0.0

    /**
     * Integrates new gyroscope measurements into existing attitude.
     */
    private var quaternionStepIntegrator = createIntegrator(stepType)

    /**
     * Processes a gyroscope sensor measurement to integrate angular speed values to obtain
     * an accumulated attitude from an arbitrary attitude of origin.
     *
     * @param measurement gyroscope measurement expressed in ENU android coordinates system to be
     * processed
     * @param timestamp optional timestamp that can be provided to override timestamp associated to
     * gyroscope measurement. If not set, the timestamp from gyroscope measurement is used.
     * @return true if a new relative attitude is estimated, false otherwise.
     */
    override fun process(
        measurement: GyroscopeSensorMeasurement,
        timestamp: Long
    ): Boolean {
        val isFirst = updateTimeInterval(timestamp)

        updateTriad(measurement)
        val wx = triad.valueX
        val wy = triad.valueY
        val wz = triad.valueZ

        val result = if (!isFirst) {
            quaternionStepIntegrator.integrate(
                internalAttitude,
                previousWx,
                previousWy,
                previousWz,
                wx,
                wy,
                wz,
                timeIntervalSeconds,
                internalAttitude
            )

            internalAttitude.copyTo(attitude)

            processorListener?.onProcessed(this, attitude, measurement.accuracy)
            true
        } else {
            false
        }

        previousWx = wx
        previousWy = wy
        previousWz = wz

        return result
    }

    /**
     * Resets this processor to its initial state, including previous angular speed.
     */
    override fun reset() {
        super.reset()
        previousWx = 0.0
        previousWy = 0.0
        previousWz = 0.0
    }

    /**
     * Integration scheme used to propagate attitude between gyroscope samples.
     */
    enum class StepType {
        /**
         * First order Euler integration using angular speed of the current sample.
         */
        EULER,

        /**
         * Fourth order Runge-Kutta integration using previous and current angular speeds.
         */
        RUNGE_KUTTA
    }

    private companion object {
        /**
         * Creates the library integrator matching the requested step type.
         *
         * @param type step type.
         * @return integrator.
         */
        fun createIntegrator(type: StepType): QuaternionStepIntegrator =
            QuaternionStepIntegrator.create(
                when (type) {
                    StepType.EULER -> QuaternionStepIntegratorType.EULER_METHOD
                    StepType.RUNGE_KUTTA -> QuaternionStepIntegratorType.RUNGE_KUTTA
                }
            )
    }
}
