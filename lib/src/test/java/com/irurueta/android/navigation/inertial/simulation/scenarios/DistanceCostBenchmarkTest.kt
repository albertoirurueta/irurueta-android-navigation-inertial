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

package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.lang.management.ManagementFactory

/**
 * Cost of the distance measurement (issue #53) per call of [LocalPoseProcessor.process], at 500 Hz.
 *
 * The benchmark replays one simulated stream (a 0.5 m move between two rests, true attitude,
 * [ImuErrorModel.TYPICAL_PHONE]) through processors configured with the feature off, with only
 * the start and end clones, with only the path length (velocity and chord mode) and with
 * everything on. The start is marked while the device rests and the segment stays open until
 * well after the move, so the timed loop is the one of an open segment. After [WARM_UP_RUNS]
 * warm-up runs, the median of [RUNS] repetitions is printed as `COST|` lines, in nanoseconds per
 * sample and relative to the processor without the feature.
 *
 * **Timings are printed, never asserted**: they depend on the machine. The allocation of the
 * processing loop is measured with `com.sun.management.ThreadMXBean` (bytes allocated by the
 * thread while the segment is open, per sample); the excess over the processor without the
 * feature is asserted to be almost zero, when the JVM supports it.
 */
@RunWith(RobolectricTestRunner::class)
class DistanceCostBenchmarkTest {

    @Test
    fun cost_printsNanosecondsPerSampleOfEveryConfiguration() {
        val stream = Stream.build()
        var offMedian = 0.0
        for (configuration in CONFIGURATIONS) {
            repeat(WARM_UP_RUNS) { run(configuration, stream) }
            val times = DoubleArray(RUNS) { run(configuration, stream).nanosPerSample }
            times.sort()
            val median = times[RUNS / 2]
            if (configuration.settings == null) {
                offMedian = median
            }
            println(
                "COST|%s|%d Hz|columns=%d|median=%.0f ns/sample|min=%.0f|max=%.0f|relativeToOff=%.2f".format(
                    configuration.name, RATE_HZ, configuration.settings?.augmentedColumnCount ?: 0,
                    median, times.first(), times.last(), if (offMedian > 0.0) median / offMedian else Double.NaN
                )
            )
            assertTrue(median > 0.0)
        }
    }

    @Test
    fun allocation_whileTheSegmentIsOpen_isNegligiblePerSample() {
        val bean = ManagementFactory.getThreadMXBean() as? com.sun.management.ThreadMXBean
        val supported = bean != null && bean.isThreadAllocatedMemorySupported
        val stream = Stream.build()
        // The bound is on the excess over the feature-off configuration. Classes mocked by other
        // tests of the same JVM stay instrumented by MockK and allocate on every call, so when the
        // feature-off configuration allocates (the whole suite) the bound is looser. The best run
        // is used: a real allocation is in every run, while those that the JIT removes are not.
        var baseline = Double.NaN
        for (configuration in CONFIGURATIONS) {
            repeat(WARM_UP_RUNS) { run(configuration, stream) }
            var best = Double.MAX_VALUE
            repeat(RUNS) {
                best = minOf(best, run(configuration, stream).bytesPerSample)
            }
            println(
                "COST|allocation|%s|supported=%s|best=%.2f bytes/sample".format(
                    configuration.name, supported, best
                )
            )
            if (baseline.isNaN()) {
                baseline = best
            }
            if (supported) {
                val limit = if (baseline <= MAX_BYTES_PER_SAMPLE) {
                    MAX_BYTES_PER_SAMPLE
                } else {
                    MAX_BYTES_PER_SAMPLE_INSTRUMENTED
                }
                assertTrue(
                    "${configuration.name}: $best bytes per sample (off: $baseline)",
                    best <= baseline + limit
                )
            }
        }
    }

    private fun run(configuration: Configuration, stream: Stream): Result {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            distanceSettings = configuration.settings
        )
        val estimate = DistanceEstimate()
        val bean = ManagementFactory.getThreadMXBean() as? com.sun.management.ThreadMXBean
        val measureBytes = bean != null && bean.isThreadAllocatedMemorySupported
        val threadId = Thread.currentThread().id
        val marks = configuration.settings != null
        var elapsed = 0L
        var timedSamples = 0
        var bytes = 0L
        for (i in 0 until stream.size) {
            if (marks && i == stream.startIndex) {
                processor.markDistanceStart()
            }
            val open = i in stream.startIndex until stream.queryIndex
            val bytesBefore = if (measureBytes && open) bean.getThreadAllocatedBytes(threadId) else 0L
            val t0 = System.nanoTime()
            processor.process(
                stream.attitudes[i], stream.accelerometers[i], stream.gyroscopes[i],
                stream.timestamps[i]
            )
            elapsed += System.nanoTime() - t0
            timedSamples++
            if (measureBytes && open) {
                bytes += bean.getThreadAllocatedBytes(threadId) - bytesBefore
            }
            if (marks && i == stream.endIndex) {
                processor.markDistanceEnd()
            }
        }
        if (marks) {
            processor.getDistance(estimate)
        }
        val openSamples = stream.queryIndex - stream.startIndex
        return Result(
            elapsed.toDouble() / timedSamples,
            if (measureBytes) bytes.toDouble() / openSamples else 0.0
        )
    }

    private class Result(val nanosPerSample: Double, val bytesPerSample: Double)

    private class Configuration(val name: String, val settings: DistanceSettings?)

    /**
     * Pre-converted input, so that the timed loop contains only [LocalPoseProcessor.process].
     */
    private class Stream(
        val attitudes: Array<Quaternion>,
        val accelerometers: Array<AccelerometerSensorMeasurement>,
        val gyroscopes: Array<GyroscopeSensorMeasurement>,
        val timestamps: LongArray,
        val startIndex: Int,
        val endIndex: Int,
        val queryIndex: Int
    ) {
        val size: Int
            get() = timestamps.size

        companion object {
            fun build(): Stream {
                val orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), DURATION_S)
                val trajectory = Trajectories.moveAndStop(0.5, 1.5, 10.0, DURATION_S, orientation = orientation)
                val samples = SensorStreamSimulator.simulate(
                    trajectory, RATE_HZ, ImuErrorModel.TYPICAL_PHONE, seed = 1
                )
                val synced = samples.map { it.toSyncedAccelerometerGyroscope() }
                val first = samples.first().timestampNs
                fun indexAt(seconds: Double) =
                    samples.indexOfFirst { (it.timestampNs - first) * 1e-9 >= seconds }
                return Stream(
                    Array(samples.size) { ENUtoNEDConverter.convertAndReturnNew(samples[it].truth.attitude) },
                    Array(samples.size) { checkNotNull(synced[it].accelerometerMeasurement) },
                    Array(samples.size) { checkNotNull(synced[it].gyroscopeMeasurement) },
                    LongArray(samples.size) { samples[it].timestampNs },
                    indexAt(9.5), indexAt(14.0), indexAt(24.0)
                )
            }
        }
    }

    private companion object {
        const val RATE_HZ = 500
        const val DURATION_S = 30.0
        const val WARM_UP_RUNS = 3
        const val RUNS = 7

        /** Bound of the excess allocation per sample while the segment is open, in bytes. */
        const val MAX_BYTES_PER_SAMPLE = 16.0

        /** The same bound when the code is instrumented by the mocks of other tests, in bytes. */
        const val MAX_BYTES_PER_SAMPLE_INSTRUMENTED = 512.0

        val CONFIGURATIONS = listOf(
            Configuration("off (distanceSettings = null)", null),
            Configuration(
                "start/end only, interval 0",
                DistanceSettings(pathLengthEnabled = false, pathLengthInterval = 0.0)
            ),
            Configuration(
                "start/end only, interval 0.1",
                DistanceSettings(pathLengthEnabled = false)
            ),
            Configuration(
                "path only, velocity (interval 0)",
                DistanceSettings(straightLineEnabled = false, pathLengthInterval = 0.0)
            ),
            Configuration(
                "path only, chord 0.1",
                DistanceSettings(straightLineEnabled = false)
            ),
            Configuration(
                "everything on, velocity (interval 0)",
                DistanceSettings(pathLengthInterval = 0.0)
            ),
            Configuration("everything on, chord 0.1 (defaults)", DistanceSettings()),
            Configuration(
                "everything on, no uncertainty",
                DistanceSettings(uncertaintyEnabled = false)
            )
        )
    }
}
