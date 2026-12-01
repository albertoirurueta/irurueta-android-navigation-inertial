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
import com.irurueta.android.navigation.inertial.processors.attitude.AccelerometerFusedGeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.DoubleFusedGeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.FusedGeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanRelativeAttitudeProcessor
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
 * afterwards is drift or a wrong integration, not a heading offset.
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
     * Adapter for [FusedGeomagneticAttitudeProcessor] (gravity + gyroscope + magnetometer).
     * Output is absolute, so no alignment is needed.
     *
     * @param processor processor to wrap; configure it before the run.
     * @return adapter.
     */
    fun fusedGeomagnetic(
        processor: FusedGeomagneticAttitudeProcessor = FusedGeomagneticAttitudeProcessor()
    ) = AttitudeRunnerAdapter { sample ->
        if (processor.process(sample.toSyncedGravityGyroscopeMagnetometer())) {
            nedToEnu(processor.fusedAttitude)
        } else {
            null
        }
    }

    /**
     * Adapter for [DoubleFusedGeomagneticAttitudeProcessor] (gravity + gyroscope +
     * magnetometer). Output is absolute, so no alignment is needed.
     *
     * @param processor processor to wrap; configure it before the run.
     * @return adapter.
     */
    fun doubleFusedGeomagnetic(
        processor: DoubleFusedGeomagneticAttitudeProcessor = DoubleFusedGeomagneticAttitudeProcessor()
    ) = AttitudeRunnerAdapter { sample ->
        if (processor.process(sample.toSyncedGravityGyroscopeMagnetometer())) {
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
     * Adapter for [KalmanRelativeAttitudeProcessor] (accelerometer + gyroscope). Aligned to the
     * truth at the first estimate, since its heading is arbitrary.
     *
     * @param processor processor to wrap; configure it before the run.
     * @return adapter.
     */
    fun kalmanRelative(
        processor: KalmanRelativeAttitudeProcessor = KalmanRelativeAttitudeProcessor()
    ): AttitudeRunnerAdapter {
        val aligner = Aligner()
        return AttitudeRunnerAdapter { sample ->
            if (processor.process(sample.toSyncedAccelerometerGyroscope())) {
                aligner.align(nedToEnu(processor.nedAttitude), sample)
            } else {
                null
            }
        }
    }

    /**
     * Adapter for [AccelerometerFusedGeomagneticAttitudeProcessor], which estimates gravity from
     * the raw accelerometer instead of the gravity sensor, so linear acceleration and
     * accelerometer errors reach its leveling.
     *
     * @param processor processor to drive.
     * @return adapter returning the fused ENU device attitude.
     */
    fun accelerometerFusedGeomagnetic(
        processor: AccelerometerFusedGeomagneticAttitudeProcessor =
            AccelerometerFusedGeomagneticAttitudeProcessor()
    ) = AttitudeRunnerAdapter { sample ->
        if (processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())) {
            nedToEnu(processor.fusedAttitude)
        } else {
            null
        }
    }

    private fun nedToEnu(ned: Quaternion): Quaternion {
        val result = Quaternion()
        ENUtoNEDConverter.convert(ned, result)
        return result
    }

    /**
     * Computes the constant left rotation that aligns the first estimate with the truth.
     */
    private class Aligner {
        private var offset: Quaternion? = null

        fun align(estimate: Quaternion, sample: SimulatedSample): Quaternion {
            val current = offset ?: run {
                val inverse = estimate.inverseAndReturnNew()
                val o = Quaternion()
                Quaternion.product(sample.truth.attitude, inverse, o)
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
