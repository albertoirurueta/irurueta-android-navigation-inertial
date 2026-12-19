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
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import java.util.Random
import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * What the heading aiding scenarios of #58 share (`HeadingAidingScenariosTest` and
 * `HeadingHypothesisBankScenariosTest`): the streams of one realisation of
 * [WalkingWifiScenario.standard] as a processor takes them, its truth in the map, the attitude
 * of each source and the position fixes with the seeds of both tests, so that a run of one test
 * can be compared with the same run of the other.
 */
internal object HeadingAidingFixture {

    /** Factor that converts a time in nanoseconds to seconds. */
    const val NANOS_TO_SECONDS = 1e-9

    /**
     * Nanoseconds in a second: multiplies a time in seconds to get nanoseconds, and divides a
     * time in nanoseconds where the result in seconds has to be exact.
     */
    const val NANOS_PER_SECOND = 1e9

    /**
     * Yaw of the alignment of a true NED start frame in the map of the office (x east,
     * y north): north is 90° counter-clockwise from the map x axis.
     */
    const val TRUE_NED_ALIGNMENT_YAW_RAD = PI / 2.0

    /** Number of scenario seeds (1 to this value) that have a seed in [INDEPENDENT_FIX_SEEDS]. */
    const val SEED_COUNT = 40

    /**
     * Seed of the fixes of each scenario seed for [FixNoise.INDEPENDENT]: consecutive values
     * of one generator, which are not correlated as the generators of consecutive seeds are.
     */
    val INDEPENDENT_FIX_SEEDS: LongArray = Random(FIX_MASTER_SEED).let { master ->
        LongArray(SEED_COUNT) { master.nextLong() }
    }

    /** Truth speed below which the walker is at rest, in m/s. */
    const val REST_SPEED = 1e-9

    /** Start of the interval in which the stop of the scenario is looked for, in seconds. */
    const val STOP_SEARCH_FROM_SECONDS = 20.0

    /** End of the interval in which the stop of the scenario is looked for, in seconds. */
    const val STOP_SEARCH_TO_SECONDS = 35.0

    /** Source identifier set in the measurement of every position fix. */
    const val FIX_SOURCE_ID = 100

    /** Seed of the generator of [INDEPENDENT_FIX_SEEDS]. */
    const val FIX_MASTER_SEED = 58L

    /**
     * Streams of one realisation of the scenario.
     *
     * @param rate sampling rate, in Hz.
     * @param seed seed of the scenario, 1 to [SEED_COUNT].
     * @param idealSensors `true` for inertial sensors without errors ([ImuErrorModel.NONE])
     * instead of [ImuErrorModel.TYPICAL_PHONE].
     * @param untilSeconds time after which the samples are left out, in seconds.
     * @return the streams.
     */
    fun streams(
        rate: Int,
        seed: Long,
        idealSensors: Boolean,
        untilSeconds: Double = Double.POSITIVE_INFINITY
    ) = Streams(
        WalkingWifiScenario.standard(
            rate, seed, if (idealSensors) ImuErrorModel.NONE else ImuErrorModel.TYPICAL_PHONE
        ),
        untilSeconds
    )

    /**
     * Attitude source whose output, turned by the yaw offset, is injected in the processor.
     *
     * @property label name of the source in the printed tables.
     */
    enum class Source(val label: String) {
        /** The true attitude of each sample. */
        TRUE("true"),
        /** Output of a [KalmanAbsoluteAttitudeProcessor] that uses the magnetometer. */
        KALMAN("kalman"),
        /** Output of the complementary attitude filter that uses the accelerometer. */
        COMPLEMENTARY("complementary")
    }

    /**
     * Seeds of the error of the position fixes.
     *
     * The scenario seeds its synthetic fixes with `seed xor mask` in a `java.util.Random`, and
     * the first values of generators with consecutive seeds are correlated: over the seeds 1 to
     * 40 the east error of the first fix (taken at 0 s) has a mean of +1.3 sigma instead of 0.
     * That fix is one end of the short track of the coarse initialisation, so the runs of
     * consecutive seeds are not independent realisations of it. [INDEPENDENT] keeps everything
     * of the scenario but draws the seed of the fixes of each run from one master generator.
     *
     * @property label name of the set of seeds in the printed tables.
     */
    enum class FixNoise(val label: String) {
        /** [WalkingWifiScenario.Data.syntheticFixes] as they are. */
        FIXTURE("fixture seeds"),

        /** The same fixes with a seed drawn from a master generator. */
        INDEPENDENT("independent seeds")
    }

    /**
     * A fix of the scenario as the measurement that is enqueued, with its delivery time.
     *
     * @property deliveryNs delivery timestamp in the clock of the samples, in nanoseconds.
     * @property deliverySeconds delivery time from the start of the scenario, in seconds.
     * @property measurement the fix in the map, with the timestamp at which it was taken.
     */
    class Fix(
        val deliveryNs: Long,
        val deliverySeconds: Double,
        val measurement: PositionFixMeasurement
    )

    /**
     * What every run of a rate and seed shares: the measurements of each sample, the truth and
     * the attitude of each source (body to NED, computed the first time it is asked for).
     *
     * @param scenario realisation of the scenario.
     * @param untilSeconds time after which the samples are left out, in seconds.
     */
    class Streams(scenario: WalkingWifiScenario.Data, untilSeconds: Double) {
        /** Samples of the scenario with a timestamp up to `untilSeconds` after its start. */
        private val samples = if (untilSeconds.isInfinite()) {
            scenario.samples
        } else {
            val limit =
                SensorStreamSimulator.START_TIMESTAMP_NS + (untilSeconds * NANOS_PER_SECOND).toLong()
            scenario.samples.filter { it.timestampNs <= limit }
        }

        /**
         * Simulated samples of the scenario with a timestamp up to `untilSeconds` after its start,
         * read-only. A closed-loop run feeds an attitude filter with them sample by sample.
         */
        val simulatedSamples: List<SimulatedSample> = samples

        /** Timestamp of each sample, in nanoseconds. */
        val timestamps = LongArray(samples.size) { samples[it].timestampNs }

        /** Time of each sample from the start of the scenario, in seconds. */
        val times = DoubleArray(samples.size) {
            (samples[it].timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS
        }

        /** Accelerometer measurement of each sample, as a processor takes it. */
        val accelerometer: List<AccelerometerSensorMeasurement>

        /** Gyroscope measurement of each sample, as a processor takes it. */
        val gyroscope: List<GyroscopeSensorMeasurement>

        /** True heading of the device: twist of its body-to-NED attitude about down. */
        val trueHeading = DoubleArray(samples.size)

        /** True x coordinate of the device in the map at each sample, in meters. */
        val trueMapX = DoubleArray(samples.size)

        /** True y coordinate of the device in the map at each sample, in meters. */
        val trueMapY = DoubleArray(samples.size)

        /** True velocity at the first sample as north, east and down components, in m/s. */
        val startVelocityNed: DoubleArray

        /** Height of the device above the floor at the first sample, in meters. */
        val startHeight: Double

        /**
         * Time of the first sample at which the walker is at the stop, in seconds from the start
         * of the scenario; `NaN` if the samples have no stop.
         */
        val stopStartSeconds: Double

        /**
         * Time of the last sample at which the walker is at the stop, in seconds from the start
         * of the scenario; `NaN` if the samples have no stop.
         */
        val stopEndSeconds: Double

        /** Fixes of the scenario for each set of seeds of their error, ordered by time. */
        private val fixes: Map<FixNoise, List<Fix>>

        /**
         * Whether the walker is at the stop at each sample: its true horizontal speed is below
         * [REST_SPEED] between [STOP_SEARCH_FROM_SECONDS] and [STOP_SEARCH_TO_SECONDS].
         */
        private val stop = BooleanArray(samples.size)

        /** Attitudes of the sources that were asked for, kept by [attitudes]. */
        private val sources = HashMap<Source, List<Quaternion?>>()

        init {
            val accelerometers = ArrayList<AccelerometerSensorMeasurement>(samples.size)
            val gyroscopes = ArrayList<GyroscopeSensorMeasurement>(samples.size)
            val ned = Quaternion()
            var stopStart = Double.NaN
            var stopEnd = Double.NaN
            for ((i, sample) in samples.withIndex()) {
                val synced = sample.toSyncedAccelerometerGyroscope()
                accelerometers.add(checkNotNull(synced.accelerometerMeasurement))
                gyroscopes.add(checkNotNull(synced.gyroscopeMeasurement))
                ENUtoNEDConverter.convert(sample.truth.attitude, ned)
                trueHeading[i] = atan2(2.0 * ned.a * ned.d, ned.a * ned.a - ned.d * ned.d)
                val map = scenario.floorPlan.frame.enuToMap(sample.truth.positionEnu)
                trueMapX[i] = map[0]
                trueMapY[i] = map[1]
                val velocity = sample.truth.velocityEnu
                val atRest = hypot(velocity[0], velocity[1]) < REST_SPEED &&
                        times[i] > STOP_SEARCH_FROM_SECONDS && times[i] < STOP_SEARCH_TO_SECONDS
                stop[i] = atRest
                if (atRest) {
                    if (stopStart.isNaN()) {
                        stopStart = times[i]
                    }
                    stopEnd = times[i]
                }
            }
            accelerometer = accelerometers
            gyroscope = gyroscopes
            stopStartSeconds = stopStart
            stopEndSeconds = stopEnd
            val origin = samples.first().truth
            startVelocityNed =
                doubleArrayOf(origin.velocityEnu[1], origin.velocityEnu[0], -origin.velocityEnu[2])
            startHeight = scenario.floorPlan.frame.enuToMap(origin.positionEnu)[2]
            val independent = PositionFixSimulator.synthetic(
                scenario.trajectory, scenario.floorPlan, WalkingWifiScenario.syntheticFixSettings(),
                INDEPENDENT_FIX_SEEDS[(scenario.seed - 1).toInt()]
            )
            fixes = mapOf(
                FixNoise.FIXTURE to measurements(scenario.syntheticFixes),
                FixNoise.INDEPENDENT to measurements(independent)
            )
        }

        /** Whether the walker is at the stop of the scenario at a sample. */
        fun isStop(index: Int) = stop[index]

        /** Fixes of the scenario with the error of a set of seeds, ordered by time. */
        fun fixes(noise: FixNoise): List<Fix> = checkNotNull(fixes[noise])

        /**
         * Attitude of a source at each sample, body to NED; `null` where the source gave none.
         * Computed the first time, so it must be asked for from one thread at a time.
         */
        fun attitudes(source: Source): List<Quaternion?> = sources.getOrPut(source) {
            val adapter = when (source) {
                Source.TRUE -> AttitudeRunnerAdapter { it.truth.attitude }
                Source.KALMAN -> AttitudeRunner.kalmanAbsolute(
                    KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
                )
                Source.COMPLEMENTARY -> AttitudeRunner.complementary(useAccelerometer = true)
            }
            samples.map { sample ->
                adapter.process(sample)?.let { ENUtoNEDConverter.convertAndReturnNew(it) }
            }
        }

        /**
         * Converts simulated fixes into the measurements that are enqueued, with the source
         * identifier [FIX_SOURCE_ID] and their delivery times.
         */
        private fun measurements(simulated: List<SimulatedPositionFix>): List<Fix> =
            simulated.map {
                val measurement = PositionFixMeasurement()
                measurement.set(
                    it.timestampNs, FIX_SOURCE_ID, it.positionMap[0], it.positionMap[1],
                    it.positionMap[2], covarianceMatrix(*it.covariance)
                )
                Fix(
                    it.deliveryTimestampNs,
                    (it.deliveryTimestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS,
                    measurement
                )
            }
    }
}
