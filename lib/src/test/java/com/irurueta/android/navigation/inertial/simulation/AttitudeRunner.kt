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

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.GeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.RelativeGyroscopeAttitudeProcessor
import com.irurueta.geometry.Quaternion

/**
 * Feeds one simulated sample to an attitude processor.
 */
fun interface AttitudeRunnerAdapter {
    /**
     * Processes a sample.
     *
     * @param sample sample to process (sensor values plus ground truth; adapters must only use
     * the truth for alignment of processors that have no absolute reference).
     * @return estimated device-to-ENU attitude, or null if the processor produced no new attitude.
     */
    fun process(sample: SimulatedSample): Quaternion?
}

/**
 * Runs attitude processors over simulated streams and compares them with the ground truth.
 *
 * Adapters convert the NED attitude produced by the processors to the ENU device attitude with
 * [ENUtoNEDConverter], so estimates and truth are compared in the same frames. Relative
 * processors have an arbitrary heading, so their adapters align them once, at the first estimate,
 * with a constant world rotation `q_align = q_truth ⊗ q_est⁻¹` applied on the left; any error
 * afterwards is drift or a wrong integration, not a heading offset. With `headingOnly` the
 * alignment keeps only the rotation about the vertical (up) axis of `q_align` (its swing-twist
 * twist), so a tilt error of the first estimate is not frozen into the offset: use it when the
 * tilt of the processor is absolute (gravity) and only its heading is arbitrary.
 *
 * Processors log through `android.util.Log`, so tests that run them need Robolectric.
 */
object AttitudeRunner {

    /**
     * Runs an adapter over a list of samples.
     *
     * @param samples simulated samples, in chronological order.
     * @param adapter adapter wrapping the processor under test. Use a new one per run.
     * @return estimates, truth and errors for every sample that produced an estimate.
     */
    fun run(samples: List<SimulatedSample>, adapter: AttitudeRunnerAdapter): AttitudeRunResult {
        val timestamps = ArrayList<Long>()
        val estimated = ArrayList<Quaternion>()
        val truth = ArrayList<Quaternion>()
        val errors = ArrayList<Double>()
        for (sample in samples) {
            val q = adapter.process(sample) ?: continue
            val t = Quaternion(sample.truth.attitude)
            timestamps.add(sample.timestampNs)
            estimated.add(Quaternion(q))
            truth.add(t)
            errors.add(Metrics.attitudeErrorRad(q, t))
        }
        return AttitudeRunResult(
            timestamps.toLongArray(),
            estimated,
            truth,
            errors.toDoubleArray()
        )
    }

    /**
     * Adapter for [GeomagneticAttitudeProcessor] (gravity + magnetometer, no gyroscope). Output is
     * absolute, so no alignment is needed.
     *
     * @param processor processor to wrap; configure it before the run.
     * @return adapter.
     */
    fun geomagnetic(
        processor: GeomagneticAttitudeProcessor = GeomagneticAttitudeProcessor()
    ) = AttitudeRunnerAdapter { sample ->
        if (processor.process(sample.toSyncedGravityMagnetometer())) {
            nedToEnu(processor.fusedAttitude)
        } else {
            null
        }
    }

    /**
     * Adapter for [RelativeGyroscopeAttitudeProcessor] (gyroscope only). Aligned to the truth
     * at the first estimate.
     *
     * @param processor processor to wrap; configure it before the run.
     * @return adapter.
     */
    fun relativeGyroscope(
        processor: RelativeGyroscopeAttitudeProcessor = RelativeGyroscopeAttitudeProcessor()
    ): AttitudeRunnerAdapter {
        val aligner = Aligner()
        return AttitudeRunnerAdapter { sample ->
            val gyroscope = checkNotNull(
                sample.toSyncedAccelerometerGyroscope().gyroscopeMeasurement
            )
            if (processor.process(gyroscope, sample.timestampNs)) {
                aligner.align(nedToEnu(processor.attitude), sample)
            } else {
                null
            }
        }
    }

    /**
     * Adapter for [KalmanAbsoluteAttitudeProcessor] with the magnetometer disabled
     * ([KalmanAbsoluteAttitudeProcessor.useMagnetometer] false, accelerometer + gyroscope). Aligned
     * to the truth at the first estimate, since its heading is arbitrary.
     *
     * @param processor processor to wrap; configure it before the run.
     * @param headingOnly true to align only the heading (rotation about the vertical axis),
     * false (default) to align the whole first estimate.
     * @return adapter.
     */
    fun kalmanRelative(
        processor: KalmanAbsoluteAttitudeProcessor =
            KalmanAbsoluteAttitudeProcessor(useMagnetometer = false),
        headingOnly: Boolean = false
    ): AttitudeRunnerAdapter {
        check(!processor.useMagnetometer) { "processor must have the magnetometer disabled" }
        val aligner = Aligner(headingOnly)
        return AttitudeRunnerAdapter { sample ->
            if (processor.process(sample.toSyncedAccelerometerGyroscope())) {
                aligner.align(nedToEnu(processor.bodyAttitude), sample)
            } else {
                null
            }
        }
    }

    /**
     * Adapter for [KalmanAbsoluteAttitudeProcessor] with the magnetometer enabled
     * (accelerometer + gyroscope + magnetometer). Output is absolute, so no alignment is applied.
     *
     * @param processor processor to wrap; configure it before the run.
     * @return adapter.
     */
    fun kalmanAbsolute(
        processor: KalmanAbsoluteAttitudeProcessor =
            KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
    ): AttitudeRunnerAdapter {
        check(processor.useMagnetometer) { "processor must have the magnetometer enabled" }
        return AttitudeRunnerAdapter { sample ->
            if (processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())) {
                nedToEnu(processor.bodyAttitude)
            } else {
                null
            }
        }
    }

    /**
     * Adapter for [ComplementaryAttitudeProcessor]. In
     * [ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING] the output is absolute and no
     * alignment is applied. In [ComplementaryAttitudeProcessor.Mode.TILT_ONLY] the heading is
     * arbitrary, so the output is aligned to the truth at the first estimate.
     *
     * @param mode filter mode, used only when [processor] is not provided.
     * @param processor processor to wrap; configure it before the run.
     * @param useAccelerometer true to feed the raw accelerometer, false to feed the gravity sensor.
     * @param headingOnly true to align only the heading (rotation about the vertical axis) in
     * [ComplementaryAttitudeProcessor.Mode.TILT_ONLY], false (default) to align the whole first
     * estimate.
     * @return adapter.
     */
    fun complementary(
        mode: ComplementaryAttitudeProcessor.Mode = ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING,
        processor: ComplementaryAttitudeProcessor = ComplementaryAttitudeProcessor(mode),
        useAccelerometer: Boolean = false,
        headingOnly: Boolean = false
    ): AttitudeRunnerAdapter {
        val aligner = Aligner(headingOnly)
        val heading = processor.mode == ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
        return AttitudeRunnerAdapter { sample ->
            val processed = if (heading) {
                if (useAccelerometer) {
                    processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())
                } else {
                    processor.process(sample.toSyncedGravityGyroscopeMagnetometer())
                }
            } else {
                if (useAccelerometer) {
                    processor.process(sample.toSyncedAccelerometerGyroscope())
                } else {
                    processor.process(sample.toSyncedGravityGyroscope())
                }
            }
            if (processed) {
                val enu = nedToEnu(processor.fusedAttitude)
                if (heading) enu else aligner.align(enu, sample)
            } else {
                null
            }
        }
    }

    private fun nedToEnu(ned: Quaternion): Quaternion {
        val result = Quaternion()
        ENUtoNEDConverter.convert(ned, result)
        return result
    }

    /**
     * Computes the constant left rotation that aligns the first estimate with the truth.
     *
     * @param headingOnly true to keep only the twist of the alignment about the vertical axis
     * (ENU z), so that a tilt error of the first estimate is not frozen into the offset.
     */
    private class Aligner(private val headingOnly: Boolean = false) {
        private var offset: Quaternion? = null

        fun align(estimate: Quaternion, sample: SimulatedSample): Quaternion {
            val current = offset ?: run {
                val inverse = estimate.inverseAndReturnNew()
                val o = Quaternion()
                Quaternion.product(sample.truth.attitude, inverse, o)
                if (headingOnly) {
                    // swing-twist decomposition: the twist about z keeps the scalar and z parts
                    o.b = 0.0
                    o.c = 0.0
                }
                o.normalize()
                offset = o
                o
            }
            val result = Quaternion()
            Quaternion.product(current, estimate, result)
            result.normalize()
            return result
        }
    }
}
