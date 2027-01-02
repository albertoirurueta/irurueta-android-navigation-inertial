/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GlobalCovarianceAxes
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.simulation.FixAvailability
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.GeodeticTruth
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import com.irurueta.android.navigation.inertial.simulation.WalkSegment
import com.irurueta.android.navigation.inertial.simulation.WalkingParameters
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter
import kotlin.math.PI

/**
 * A straight walk of several kilometres on the ellipsoid (#118), with the fixes of a satellite
 * receiver in the open given in geodetic coordinates.
 *
 * ## Streams
 *
 * - **Truth**: [GeodeticTruth] of a straight [WalkingTrajectory] at its default speed (1.4 m/s,
 *   from rest, with its gait oscillation): a line of constant azimuth on the ellipsoid.
 * - **Samples**: [SensorStreamSimulator.stream] of the flat trajectory, computed as they are read
 *   ([Data.samples]); see [GeodeticTruth] for what they leave out. The magnetic field is constant
 *   relative to local north.
 * - **Attitude**: the true one (the Kalman attitude diverges at 50 Hz, #99), relative to local
 *   level and local true north.
 * - **Fixes**: the errors of the fixes of #112 ([SyntheticFixSettings.outdoor], always available),
 *   drawn with [PositionFixSimulator.synthetic] and added to the true position along its local
 *   east, north and up axes; given as geodetic fixes with a diagonal NED covariance (the processor
 *   reads it in the NED axes of its map origin, which differ by a fraction of a degree: the
 *   horizontal variances are equal, so nothing changes).
 *
 * A run of 5 km lasts about 3572 s, 178 600 samples at 50 Hz and 3573 fixes. Only the fixes (less
 * than 1 MB) and the steps of the truth are kept.
 */
internal object LongWalkScenario {

    /** Length of the walk of #118, in meters. */
    const val LENGTH_METERS = 5000.0

    /** Sampling rate of the walk of #118, in hertz. */
    const val RATE_HZ = 50

    /** Azimuth of the walk from local true north, clockwise, in degrees. */
    const val AZIMUTH_DEGREES = 45.0

    /** Latitude of the start, in degrees. */
    const val LATITUDE_DEGREES = 45.0

    /** Longitude of the start, in degrees. */
    const val LONGITUDE_DEGREES = 2.0

    /** Height above the ellipsoid of the ground under the start, in meters. */
    const val HEIGHT_METERS = 500.0

    /** Name of the random stream of the fixes. */
    private const val FIX_STREAM_NAME = "long-walk"

    /** Index of the random stream of the fixes. */
    private const val FIX_STREAM = 1L

    /** Nanoseconds in one second. */
    private const val NANOS_PER_SECOND = 1.0e9

    /**
     * Creates a run.
     *
     * @param seed seed of the sensor errors and of the fixes.
     * @param lengthMeters length of the walk, in meters.
     * @param rateHz rate of the inertial samples, in hertz.
     * @param azimuthDegrees azimuth from local true north, clockwise, in degrees.
     * @param latitudeDegrees latitude of the start, in degrees.
     * @param errors errors of the inertial sensors; [ImuErrorModel.NONE] for a noise-free walk.
     * @return the run.
     */
    fun create(
        seed: Long = 1,
        lengthMeters: Double = LENGTH_METERS,
        rateHz: Int = RATE_HZ,
        azimuthDegrees: Double = AZIMUTH_DEGREES,
        latitudeDegrees: Double = LATITUDE_DEGREES,
        errors: ImuErrorModel = ImuErrorModel.TYPICAL_PHONE
    ): Data {
        // heading of the trajectory: from east, counterclockwise
        val trajectory = WalkingTrajectory(
            listOf(WalkSegment.Straight(lengthMeters)),
            WalkingParameters(startHeadingRad = PI / 2.0 - Math.toRadians(azimuthDegrees))
        )
        val truth = GeodeticTruth(
            trajectory,
            Math.toRadians(latitudeDegrees),
            Math.toRadians(LONGITUDE_DEGREES),
            HEIGHT_METERS
        )
        return Data(truth, rateHz, seed, errors)
    }

    /**
     * A geodetic fix of a run.
     *
     * @property timestampNs instant the position refers to, in the time base of the samples.
     * @property deliveryTimestampNs instant the application receives it, in nanoseconds.
     * @property latitudeRadians latitude, in radians.
     * @property longitudeRadians longitude, in radians.
     * @property heightMeters height above the ellipsoid, in meters.
     * @property varianceNorth reported variance towards north, in m².
     * @property varianceEast reported variance towards east, in m².
     * @property varianceDown reported variance downwards, in m².
     * @property errorNed error of the position against the truth, `[north, east, down]`, in meters.
     */
    class Fix(
        val timestampNs: Long,
        val deliveryTimestampNs: Long,
        val latitudeRadians: Double,
        val longitudeRadians: Double,
        val heightMeters: Double,
        val varianceNorth: Double,
        val varianceEast: Double,
        val varianceDown: Double,
        val errorNed: DoubleArray
    ) {
        /**
         * Builds the measurement that is enqueued.
         *
         * @param sourceId identifier of the source.
         * @return a new measurement.
         */
        fun toMeasurement(sourceId: Int = 0): GlobalPositionFixMeasurement {
            val covariance = Matrix(3, 3)
            covariance.setElementAt(0, 0, varianceNorth)
            covariance.setElementAt(1, 1, varianceEast)
            covariance.setElementAt(2, 2, varianceDown)
            val result = GlobalPositionFixMeasurement()
            result.setGeodetic(
                timestampNs, sourceId, latitudeRadians, longitudeRadians, covariance,
                heightMeters, GlobalCovarianceAxes.NED
            )
            return result
        }
    }

    /**
     * One run. The fixes are simulated when first read and kept; the samples are never kept.
     *
     * @property truth ground truth on the ellipsoid.
     * @property rateHz rate of the inertial samples, in hertz.
     * @property seed seed of the run.
     * @property errors errors of the inertial sensors.
     */
    class Data(
        val truth: GeodeticTruth,
        val rateHz: Int,
        val seed: Long,
        val errors: ImuErrorModel
    ) {
        /** Duration of the walk, in seconds. */
        val durationSeconds: Double
            get() = truth.trajectory.durationSeconds

        /**
         * Inertial samples, computed as they are read. Every iteration gives the same values. Their
         * `truth` is that of the flat trajectory; the position on the Earth is that of [truth].
         */
        val samples: Sequence<SimulatedSample>
            get() = SensorStreamSimulator.stream(
                truth.trajectory, rateHz, errors, seed = seed
            )

        /** Fixes, ordered by time. */
        val fixes: List<Fix> by lazy { simulateFixes() }

        /**
         * Time of the trajectory of a timestamp of a sample or a fix.
         *
         * @param timestampNs timestamp, in nanoseconds.
         * @return time in seconds.
         */
        fun secondsOf(timestampNs: Long): Double =
            (timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND

        /**
         * Creates a processor that builds its map from the first fix, with a magnetic (here true)
         * heading, so that it is aligned from that fix. The walk starts at rest, which is the
         * initial velocity of the processor.
         *
         * @param reanchoringDistanceMeters distance of re-anchoring, or `null` to keep the map.
         * @return a new processor.
         */
        fun processor(reanchoringDistanceMeters: Double? = null): LocalPoseProcessor =
            LocalPoseProcessor(
                filterSettings = PoseFilterSettings(),
                externalSettings = ExternalMeasurementSettings(
                    createGeoReferenceFromFirstFix = true,
                    reanchoringDistanceMeters = reanchoringDistanceMeters
                ),
                headingAidingSettings = HeadingAidingSettings(useMagneticHeading = true)
            )

        /**
         * Feeds a processor with the samples of the run and their true attitude, enqueuing every
         * fix before the first sample at or after its delivery.
         *
         * @param processor processor.
         * @param untilSeconds time after which the samples are left out, in seconds.
         * @param onSample called after each sample is processed, with its time in seconds and the
         * sample.
         * @return number of samples processed.
         * @throws IllegalStateException if the processor does not queue a fix.
         */
        fun run(
            processor: LocalPoseProcessor,
            untilSeconds: Double = Double.POSITIVE_INFINITY,
            onSample: (Double, SimulatedSample) -> Unit = { _, _ -> }
        ): Int {
            val attitude = Quaternion()
            var next = 0
            var count = 0
            for (sample in samples) {
                val time = secondsOf(sample.timestampNs)
                if (time > untilSeconds) break
                while (next < fixes.size &&
                    fixes[next].deliveryTimestampNs <= sample.timestampNs
                ) {
                    check(processor.enqueue(fixes[next].toMeasurement())) {
                        "fix not queued at $time s"
                    }
                    next++
                }
                ENUtoNEDConverter.convert(sample.truth.attitude, attitude)
                val synced = sample.toSyncedAccelerometerGyroscope()
                processor.process(
                    attitude,
                    checkNotNull(synced.accelerometerMeasurement),
                    checkNotNull(synced.gyroscopeMeasurement),
                    sample.timestampNs
                )
                onSample(time, sample)
                count++
            }
            return count
        }

        /**
         * Draws the errors of the fixes on the flat trajectory and adds them to the true positions
         * on the ellipsoid.
         *
         * @return fixes ordered by time.
         */
        private fun simulateFixes(): List<Fix> {
            val settings = SyntheticFixSettings.outdoor()
            val flat = PositionFixSimulator.synthetic(
                truth.trajectory,
                FloorPlans.office(),
                settings,
                RttRangeSimulator.streamSeed(seed, FIX_STREAM_NAME, FIX_STREAM),
                FixAvailability.ALWAYS
            )
            val geodetic = NEDPosition()
            val ecef = ECEFPosition()
            val result = NEDPosition()
            return flat.map { fix ->
                // the map of the floor plan is x east, y north, height up
                val errorNed = doubleArrayOf(
                    fix.positionMap[1] - fix.truePositionMap[1],
                    fix.positionMap[0] - fix.truePositionMap[0],
                    fix.truePositionMap[2] - fix.positionMap[2]
                )
                truth.geodeticAt(secondsOf(fix.timestampNs), geodetic)
                NEDtoECEFPositionConverter.convertNEDtoECEF(geodetic, ecef)
                val toNed = CoordinateTransformation.ecefToNedMatrix(
                    geodetic.latitude, geodetic.longitude
                )
                val offset = DoubleArray(3) { row ->
                    (0 until 3).sumOf { column ->
                        toNed.getElementAt(column, row) * errorNed[column]
                    }
                }
                ECEFtoNEDPositionConverter.convertECEFtoNED(
                    ecef.x + offset[0], ecef.y + offset[1], ecef.z + offset[2], result
                )
                Fix(
                    fix.timestampNs,
                    fix.deliveryTimestampNs,
                    result.latitude,
                    result.longitude,
                    result.height,
                    fix.covariance[4],
                    fix.covariance[0],
                    fix.covariance[8],
                    errorNed
                )
            }
        }
    }
}
