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
 * Two integration schemes of the upstream irurueta-navigation-inertial library are available, see
 * [StepType]. Runge-Kutta (default) uses the angular speed of the previous and the current samples
 * and is more accurate at the expense of some additional cpu usage; Euler uses the angular speed
 * of the previous sample only. The first sample produces no attitude: there is no previous
 * angular speed nor time interval yet, so it is only stored as the previous sample of the
 * following step.
 *
 * Assumptions and limits: no bias or noise compensation is done (other than the bias provided by
 * the sensor measurement or the `measurementCorrector`), so error grows with time, and heading is
 * arbitrary. The time step is not validated, so a gap between samples is integrated as a single
 * step with the angular speeds at its two ends.
 *
 * @param processorListener listener notified, on the calling thread, of each new relative
 * attitude, or `null` for none.
 * @param stepType integration scheme used on each step. Defaults to [StepType.RUNGE_KUTTA].
 * @see "Gyroscope integration" page (gyroscope-integration.adoc) of the documentation site.
 */
class RelativeGyroscopeAttitudeProcessor(
    processorListener: OnProcessedListener? = null,
    stepType: StepType = StepType.RUNGE_KUTTA
) : BaseRelativeGyroscopeAttitudeProcessor(processorListener) {

    /**
     * Integration scheme used on each step. Changing it replaces the integrator and takes effect
     * on the next sample; the accumulated attitude is kept.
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
     * Integrates a gyroscope measurement into the accumulated `attitude` with the selected
     * [stepType], over the time elapsed since the previous sample, and notifies the listener.
     *
     * @param measurement gyroscope measurement in radians per second (rad/s), in ENU (as
     * collected) or NED coordinates, with the bias reported by Android when the sensor is
     * uncalibrated. It is not modified.
     * @param timestamp time of the sample in nanoseconds, used to derive the integration step.
     * Defaults to the timestamp of the measurement; a synced collector may provide the common
     * timestamp instead.
     * @return `true` if a new relative attitude was estimated and notified; `false` for the first
     * sample, which only stores the timestamp and the angular speed.
     * @throws com.irurueta.geometry.RotationException if the upstream integrator fails
     * numerically.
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
     * Integration scheme used to propagate the attitude between two consecutive gyroscope
     * samples. Both schemes integrate the quaternion kinematics `dq/dt = ½·q ⊗ [0, ω]` over the
     * interval and normalise the result.
     */
    enum class StepType {
        /**
         * First order Euler integration (`QuaternionStepIntegratorType.EULER_METHOD`). The
         * upstream integrator holds the angular speed measured at the start of the interval, that
         * is, the one of the previous sample, and ignores the current one. Its error is
         * proportional to the sampling period.
         */
        EULER,

        /**
         * Fourth order Runge-Kutta integration (`QuaternionStepIntegratorType.RUNGE_KUTTA`) using
         * the angular speeds of the previous and the current samples, between which the rate is
         * assumed to change linearly. More accurate than [EULER], most of all at low sample rates
         * and under fast changing rotation.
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
