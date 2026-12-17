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

import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.RecordedCheckpoint
import com.irurueta.android.navigation.inertial.simulation.RecordedAccessPoint
import com.irurueta.android.navigation.inertial.simulation.RecordedPositionFix
import com.irurueta.android.navigation.inertial.simulation.RecordedRange
import com.irurueta.android.navigation.inertial.simulation.Recording
import com.irurueta.android.navigation.inertial.simulation.RecordingReader
import com.irurueta.android.navigation.inertial.simulation.RecordingReplay
import com.irurueta.android.navigation.inertial.simulation.RecordingWriter
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.RecordedEvent
import com.irurueta.android.navigation.inertial.simulation.RecordedOption
import com.irurueta.android.navigation.inertial.simulation.RecordedSensorType
import com.irurueta.geometry.Quaternion
import java.io.File
import java.util.zip.GZIPInputStream
import java.io.StringReader
import java.io.StringWriter
import java.util.logging.Logger
import kotlin.math.hypot
import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Replays recordings of the fused location screen (inertial samples, access points, Wi-Fi RTT
 * ranges, position fixes and checkpoint taps; see [RecordingReader]) through
 * [LocalPoseProcessor] and scores them at each `CHECKPOINT` line (issue #63).
 *
 * ## Scoring
 *
 * For every checkpoint two horizontal errors are computed against its surveyed position, in
 * meters in the map frame:
 *
 * - **Wi-Fi alone**: the latest recorded position fix delivered at or before the tap, if it is at
 *   most [MAX_FIX_AGE_SECONDS] old. The fixes of a recording are the output of the solver of the
 *   recorder, so this is what the Wi-Fi alone gives.
 * - **Fused**: the map position of the processor at the first sample at or after the tap, once the
 *   map is aligned (before that it is not a position in the map).
 *
 * The truth of a checkpoint is the surveyed position given in a file next to the recording,
 * `<name>.truth.csv`, with one `id,x,y` line per checkpoint (map frame, meters). Without it the
 * positions are logged and not scored. Per source the root mean square, the 95th percentile and
 * the maximum, with the number of checkpoints scored, the rate of the samples (which is the output
 * rate), the mean latency of the ranges (delivery minus measurement) and the time at which the map
 * was aligned are logged (the definitions of [Metrics]) with a [Logger], in lines that start
 * with `WIFI_FUSION|`.
 *
 * ## Replay
 *
 * The attitude is the one of [KalmanAbsoluteAttitudeProcessor] with the magnetometer, ranges and
 * fixes are enqueued at their delivery time and the heading is aligned from the fixes
 * ([HeadingAidingSettings]), as the screen does. Each device recording is replayed twice, with
 * the filter corrected with the ranges (the default of the screen) and with the fixes; the fixes
 * align the map in both. The experiment names of [EXPERIMENTS] select the other settings (see
 * [Experiment]).
 *
 * ## Recordings
 *
 * Each experiment is looked up as the classpath resource `recordings/<name>.csv`
 * (`lib/src/test/resources/recordings`, see its `README.md`), or the file named by the system
 * property or environment variable `WIFI_FUSION_<NAME>` (name in capitals); the test is skipped
 * when no recording exists, so the regular suite does not depend on them. A synthetic recording
 * of [WalkingWifiScenario.standard] is written with [RecordingWriter], including checkpoints, and
 * replayed on every run, so the harness is always exercised.
 */
@RunWith(RobolectricTestRunner::class)
class WifiDeviceRecordingReplayTest {

    @Test
    fun experiments_tableNamesTheExperimentsOfTheIssue() {
        assertEquals(
            listOf(
                "corridor", "loop", "stops", "few_aps", "magnetometer_on", "magnetometer_off",
                "floor_on", "floor_off", "pdr_on", "pdr_off"
            ),
            EXPERIMENTS.map { it.name }
        )
        assertEquals("recordings/loop.csv", resourceOf("loop"))
        assertEquals("WIFI_FUSION_FEW_APS", propertyOf("few_aps"))
    }

    @Test
    fun experiments_everyExperiment_resolvesItsRecordingAndIsSkippedWithoutFile() {
        var replayed = 0
        for (experiment in EXPERIMENTS) {
            val file = findRecording(experiment.name) ?: continue
            replayAll(experiment.name, read(file), experiment, truthOf(file))
            replayed++
        }
        assumeTrue("no Wi-Fi fusion recording of any experiment", replayed > 0)
    }

    /**
     * Replays every walk recorded at home on a Pixel 7a with the fused location screen (`recordings/home`,
     * December 2026), with ranges and with fixes, and scores the ones that have checkpoints. They were made
     * with plan.txt of the same folder, while the app was being fixed, so they are data for analysis, not a
     * measure of the current app. The first checkpoint walk has one Wi-Fi position recent enough at a tap (at
     * `dormitorio`, 1.86 m away) and no fused score: the map was never aligned. The second one aligned the map
     * in the attic first and scores the fused position at the five checkpoints (36 m RMS with the defaults of
     * the screen, 6.3 m with pedestrian dead reckoning, logged and not asserted). The third one, made with the
     * pedestrian dead reckoning switch on, aligned only at 126 s and scores one checkpoint of each source. The
     * fourth one records its options (pedestrian dead reckoning on): 5.5 m RMS on the phone, and its replay with
     * those options must score the five checkpoints within 10 m RMS (5.9 m when it was added; 12.2 m without
     * pedestrian dead reckoning).
     */
    @Test
    fun homeRecordings_areReplayedAndTheCheckpointWalkIsScored() {
        val folder = WifiDeviceRecordingReplayTest::class.java.classLoader?.getResource(HOME_FOLDER)
        assertTrue("missing $HOME_FOLDER", folder != null)
        val files = File(checkNotNull(folder).toURI()).listFiles { f -> f.name.endsWith(GZIP_SUFFIX) }.orEmpty()
            .sortedBy { it.name }
        assertEquals(6, files.size)
        for (file in files) {
            val recording = read(file)
            val truth = truthOf(file)
            assertEquals("Pixel 7a", recording.deviceModel)
            for (useRanges in listOf(true, false)) {
                val result = replay(recording, EXPERIMENTS.first(), truth, useRanges)
                assertTrue("${file.name}: non finite position", result.finite)
                log("home/${file.name.removeSuffix(GZIP_SUFFIX)}/${sourceName(useRanges)}", recording, result)
                if (file.name == "checkpoints-20261217.csv.gz") {
                    assertEquals(5, recording.checkpoints.size)
                    assertEquals(1, result.wifiCount)
                    assertEquals(1.86, result.wifiRms, 0.01)
                    assertEquals(0, result.fusedCount)
                }
                if (file.name == "checkpoints-pdr-20261217.csv.gz") {
                    assertEquals(1, result.fusedCount)
                    assertEquals(3.18, result.wifiRms, 0.01)
                }
                if (file.name == "checkpoints-attic-first-20261217.csv.gz") {
                    assertEquals(5, result.fusedCount)
                }
            }
            recordedSettings(recording)?.let { settings ->
                val result = replay(recording, settings.experiment, truth, settings.useRanges)
                log("home/${file.name.removeSuffix(GZIP_SUFFIX)}/$RECORDED", recording, result)
                assertTrue(settings.experiment.pedestrian)
                assertEquals(5, result.fusedCount)
                assertTrue("fused rms ${result.fusedRms}", result.fusedRms < MAX_PEDESTRIAN_RMS_METERS)
            }
            if (truth != null) {
                val pedestrian = EXPERIMENTS.first { it.pedestrian }
                log(
                    "home/${file.name.removeSuffix(GZIP_SUFFIX)}/ranges+pdr", recording,
                    replay(recording, pedestrian, truth, useRanges = true)
                )
            }
        }
    }

    @Test
    fun deviceRecording_property_isReplayedAndScored() {
        val path = System.getProperty(PROPERTY) ?: System.getenv(PROPERTY)
        val file = path?.let { File(it) }
        assumeTrue("no recording: set $PROPERTY", file != null && file.isFile)
        replayAll("device", read(checkNotNull(file)), EXPERIMENTS.first(), truthOf(file))
    }

    @Test
    fun syntheticRecording_roundTrip_equalsTheSimulationAndScoresEveryCheckpoint() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val truth = checkpointTruth(scenario)
        val checkpoints = truth.keys.map { id ->
            RecordedCheckpoint(SensorStreamSimulator.START_TIMESTAMP_NS + id.toLong() * NS_PER_S, id)
        }

        // the recording as the simulation gives it, without text
        val direct = Recording(
            RecordingReader.SUPPORTED_FORMAT, "simulated", RATE_HZ,
            scenario.samples.flatMap { s ->
                listOf(
                    RecordedEvent(RecordedSensorType.ACCELEROMETER, s.timestampNs, s.accelerometer),
                    RecordedEvent(RecordedSensorType.MAGNETOMETER, s.timestampNs, s.magnetometer),
                    RecordedEvent(RecordedSensorType.GRAVITY, s.timestampNs, s.gravity),
                    RecordedEvent(RecordedSensorType.GYROSCOPE, s.timestampNs, s.gyroscope)
                )
            },
            scenario.ranges.map {
                RecordedRange(
                    it.accessPointId, it.timestampNs, it.deliveryTimestampNs, it.distanceMeters,
                    it.reportedStdMeters
                )
            },
            scenario.rangeFixes.map {
                RecordedPositionFix(
                    it.timestampNs, it.deliveryTimestampNs, it.floor, it.positionMap, it.covariance
                )
            },
            scenario.floorPlan.accessPoints.map {
                RecordedAccessPoint(
                    it.id, it.positionMap, it.positionStdMeters
                )
            },
            checkpoints
        )

        // the same recording written and parsed back
        val text = StringWriter()
        RecordingWriter(text, "simulated", RATE_HZ).use { writer ->
            writer.writeFloorPlan(scenario.floorPlan)
            for (event in direct.events) writer.write(event)
            writer.writeRanges(scenario.ranges)
            writer.writeFixes(scenario.rangeFixes)
            for (checkpoint in checkpoints) writer.write(checkpoint)
        }
        val parsed = RecordingReader.read(StringReader(text.toString()))

        assertEquals(direct.events.size, parsed.events.size)
        assertEquals(direct.ranges.size, parsed.ranges.size)
        assertEquals(direct.fixes.size, parsed.fixes.size)
        assertEquals(direct.accessPoints.size, parsed.accessPoints.size)
        assertEquals(checkpoints.size, parsed.checkpoints.size)

        val experiment = EXPERIMENTS.first()
        val expected = replay(direct, experiment, truth)
        val actual = replay(parsed, experiment, truth)
        log("synthetic", parsed, actual)

        assertTrue(actual.finite)
        assertEquals(RATE_HZ.toDouble(), actual.sampleRateHz, 0.1)
        assertTrue(actual.latencySeconds >= 0.0)
        assertEquals(checkpoints.size, actual.fused.size)
        assertEquals(actual.fused.size, actual.wifi.size)
        assertEquals(expected.fusedRms, actual.fusedRms, TOLERANCE)
        assertEquals(expected.wifiRms, actual.wifiRms, TOLERANCE)
        assertEquals(expected.fusedMax, actual.fusedMax, TOLERANCE)
        // the fixes carry the offsets of the ranges: a few meters at most
        assertTrue("wifi rms ${actual.wifiRms}", actual.wifiRms < MAX_RMS_METERS)
        // no bound on the fused error: with the Kalman attitude the heading error of the source
        // gives 16 m rms here (known limit of heading aiding, see CLAUDE.md); the harness only
        // has to give the same figures from the parsed recording as from the simulation
        assertTrue("fused rms ${actual.fusedRms}", actual.fusedRms.isFinite())
        // the Wi-Fi errors of the recording are the ones of the simulated fixes
        for ((i, checkpoint) in checkpoints.withIndex()) {
            val fix = scenario.rangeFixes.last { it.deliveryTimestampNs <= checkpoint.timestampNs }
            val t = truth.getValue(checkpoint.id)
            assertEquals(hypot(fix.positionMap[0] - t[0], fix.positionMap[1] - t[1]), actual.wifi[i], TOLERANCE)
        }
    }

    @Test
    fun replay_withoutTruth_logsPositionsAndDoesNotScore() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val recording = syntheticRecording(scenario, listOf(RecordedCheckpoint(
            SensorStreamSimulator.START_TIMESTAMP_NS + 30L * NS_PER_S, "p1"
        )))
        val result = replay(recording, EXPERIMENTS.first(), null)
        assertTrue(result.fused.isEmpty())
        assertFalse(result.wifiRms.isFinite())
        assertEquals(1, result.fusedPositions.size)
        assertTrue(result.finite)
    }

    @Test
    fun replay_withRanges_usesThemOnceTheFixesAlignTheMap() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val truth = checkpointTruth(scenario)
        val checkpoints = truth.keys.map {
            RecordedCheckpoint(SensorStreamSimulator.START_TIMESTAMP_NS + it.toLong() * NS_PER_S, it)
        }
        val recording = syntheticRecording(scenario, checkpoints)
        val ranges = replay(recording, EXPERIMENTS.first(), truth, useRanges = true)
        log("synthetic/ranges", recording, ranges)
        assertTrue(ranges.finite)
        assertEquals(checkpoints.size, ranges.fused.size)
        assertTrue("no range was applied", ranges.appliedRanges > 0)

        // without fixes the map is never aligned and every range is ignored
        val noFixes = Recording(
            recording.formatVersion, recording.deviceModel, recording.rateHz, recording.events,
            recording.ranges, emptyList(), recording.accessPoints, recording.checkpoints
        )
        assertEquals(0, replay(noFixes, EXPERIMENTS.first(), truth, useRanges = true).appliedRanges)
    }

    @Test
    fun recordedOptions_areReadAndUsedByTheReplay() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val start = SensorStreamSimulator.START_TIMESTAMP_NS
        val written = StringWriter()
        RecordingWriter(written, "simulated", RATE_HZ).use { writer ->
            for ((name, value) in listOf(
                "source" to "FIXES", "magnetometer" to "false", "floorConstraint" to "false",
                "pedestrian" to "true", "deviceHeightMeters" to "1.4"
            )) {
                writer.write(RecordedOption(start, name, value))
            }
            // a later change is not used
            writer.write(RecordedOption(start + NS_PER_S, "pedestrian", "false"))
            writer.writeFloorPlan(scenario.floorPlan)
            writer.writeSamples(scenario.samples)
            writer.writeRanges(scenario.ranges)
            writer.writeFixes(scenario.rangeFixes)
        }
        val recording = RecordingReader.read(StringReader(written.toString()))

        val settings = checkNotNull(recordedSettings(recording))
        assertTrue(settings.experiment.pedestrian)
        assertFalse(settings.experiment.magnetometer)
        assertFalse(settings.useRanges)
        assertEquals(1.4, settings.experiment.deviceHeightMeters, 0.0)
        assertEquals(listOf("ranges", "fixes", RECORDED), replayAll("options", recording, EXPERIMENTS.first(), null).keys.toList())
        assertEquals(null, recordedSettings(syntheticRecording(scenario, emptyList())))
    }

    @Test
    fun replay_floorOnAndPdrOn_runWithoutFailure() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val truth = checkpointTruth(scenario)
        val checkpoints = truth.keys.map {
            RecordedCheckpoint(SensorStreamSimulator.START_TIMESTAMP_NS + it.toLong() * NS_PER_S, it)
        }
        val recording = syntheticRecording(scenario, checkpoints)
        for (name in listOf("floor_on", "pdr_on", "magnetometer_off")) {
            val experiment = EXPERIMENTS.first { it.name == name }
            assertTrue(name, replay(recording, experiment, truth).finite)
        }
    }

    private fun syntheticRecording(
        scenario: WalkingWifiScenario.Data,
        checkpoints: List<RecordedCheckpoint>
    ): Recording {
        val text = StringWriter()
        RecordingWriter(text, "simulated", RATE_HZ).use { writer ->
            writer.writeFloorPlan(scenario.floorPlan)
            writer.writeSamples(scenario.samples)
            writer.writeRanges(scenario.ranges)
            writer.writeFixes(scenario.rangeFixes)
            for (checkpoint in checkpoints) writer.write(checkpoint)
        }
        return RecordingReader.read(StringReader(text.toString()))
    }

    /** Surveyed positions: the true map position of the walker every 10 s, keyed by second. */
    private fun checkpointTruth(scenario: WalkingWifiScenario.Data): Map<String, DoubleArray> {
        val truth = LinkedHashMap<String, DoubleArray>()
        for (second in CHECKPOINT_SECONDS) {
            val enu = scenario.trajectory.truthAt(second.toDouble()).positionEnu
            truth[second.toString()] = scenario.floorPlan.frame.enuToMap(enu)
        }
        return truth
    }

    private fun replay(
        recording: Recording,
        experiment: Experiment,
        truth: Map<String, DoubleArray>?,
        useRanges: Boolean = false
    ): Result {
        val frames = RecordingReplay.toFrames(recording)
        assertTrue("recording has no complete frame", frames.isNotEmpty())
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(
                rangeUpdateMode = if (useRanges) RangeUpdateMode.RANGES else RangeUpdateMode.FIXES,
                floorConstraintEnabled = experiment.floor
            ),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(useMagneticHeading = experiment.magnetometer),
            pedestrianSettings = if (experiment.pedestrian) PedestrianSettings() else null
        )
        // the app starts the alignment at the height of the device when it is not known
        processor.mapAlignment = MapAlignment().also { it.height = experiment.deviceHeightMeters }
        val kalman = KalmanAbsoluteAttitudeProcessor(
            useMagnetometer = experiment.magnetometer,
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false
        )
        kalman.useWorldMagneticModel = false
        val aps = recording.accessPoints.associateBy { it.id }
        val pending = ArrayList<Pending>()
        for (fix in recording.fixes) {
            val m = PositionFixMeasurement()
            m.set(
                fix.timestampNs, FIX_SOURCE_ID, fix.positionMap[0], fix.positionMap[1],
                fix.positionMap[2], covarianceMatrix(*fix.covariance)
            )
            pending.add(Pending(fix.deliveryTimestampNs, m, null))
        }
        for (range in recording.ranges) {
            val ap = aps[range.accessPointId] ?: continue
            val m = RangeMeasurement()
            m.set(
                range.timestampNs, range.accessPointId.hashCode(), range.distanceMeters,
                range.stdMeters, ap.positionMap[0], ap.positionMap[1], ap.positionMap[2]
            )
            pending.add(Pending(range.deliveryTimestampNs, null, m))
        }
        pending.sortBy { it.deliveryNs }

        val checkpoints = recording.checkpoints
        val result = Result()
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            if (it.kind == ExternalMeasurementKind.RANGE && it.updateApplied) result.appliedRanges++
        }
        var next = 0
        var nextCheckpoint = 0
        val position = DoubleArray(3)
        if (frames.size > 1) {
            result.sampleRateHz =
                (frames.size - 1) * 1e9 / (frames.last().timestampNs - frames.first().timestampNs)
        }
        if (recording.ranges.isNotEmpty()) {
            result.latencySeconds =
                recording.ranges.map { (it.deliveryTimestampNs - it.timestampNs) * 1e-9 }.average()
        }
        for (frame in frames) {
            val attitude = attitudeOf(kalman, frame) ?: continue
            while (next < pending.size && pending[next].deliveryNs <= frame.timestampNs) {
                pending[next].fix?.let { processor.enqueue(it) }
                pending[next].range?.let { processor.enqueue(it) }
                next++
            }
            val measurement = frame.toAccelerometerGyroscope()
            processor.process(
                attitude,
                checkNotNull(measurement.accelerometerMeasurement),
                checkNotNull(measurement.gyroscopeMeasurement),
                frame.timestampNs
            )
            processor.getMapPosition(position)
            if (!position.all { it.isFinite() }) result.finite = false
            if (result.alignedAtSeconds.isNaN() && processor.headingAidingState != HeadingAidingState.UNALIGNED) {
                result.alignedAtSeconds = (frame.timestampNs - frames.first().timestampNs) * 1e-9
            }
            while (nextCheckpoint < checkpoints.size &&
                checkpoints[nextCheckpoint].timestampNs <= frame.timestampNs
            ) {
                val checkpoint = checkpoints[nextCheckpoint]
                nextCheckpoint++
                result.fusedPositions.add(doubleArrayOf(position[0], position[1]))
                val t = truth?.get(checkpoint.id) ?: continue
                result.fused.add(
                    if (processor.headingAidingState == HeadingAidingState.UNALIGNED) {
                        Double.NaN
                    } else {
                        hypot(position[0] - t[0], position[1] - t[1])
                    }
                )
                val fix = recording.fixes.lastOrNull { it.deliveryTimestampNs <= checkpoint.timestampNs }
                if (fix != null &&
                    (checkpoint.timestampNs - fix.timestampNs) * 1e-9 <= MAX_FIX_AGE_SECONDS
                ) {
                    result.wifi.add(hypot(fix.positionMap[0] - t[0], fix.positionMap[1] - t[1]))
                } else {
                    result.wifi.add(Double.NaN)
                }
            }
        }
        return result
    }

    /**
     * Reads the settings of the run from the options of a recording.
     *
     * @param recording recording.
     * @return the settings, or `null` if the recording has no options.
     */
    private fun recordedSettings(recording: Recording): RecordedSettings? {
        if (recording.options.isEmpty()) return null
        val first = LinkedHashMap<String, String>()
        for (option in recording.options) first.putIfAbsent(option.name, option.value)
        val experiment = Experiment(
            RECORDED,
            magnetometer = first["magnetometer"]?.toBoolean() ?: true,
            floor = first["floorConstraint"]?.toBoolean() ?: false,
            pedestrian = first["pedestrian"]?.toBoolean() ?: false,
            deviceHeightMeters = first["deviceHeightMeters"]?.toDouble() ?: DEFAULT_DEVICE_HEIGHT_METERS
        )
        return RecordedSettings(experiment, first["source"] != "FIXES")
    }

    /**
     * Replays a recording with the ranges and with the fixes, and also with its recorded settings when it has them,
     * and logs each result.
     *
     * @param name name logged.
     * @param recording recording.
     * @param experiment settings of the first two replays.
     * @param truth surveyed checkpoints, or `null`.
     * @return results by `ranges`, `fixes` and, with options, `recorded`.
     */
    private fun replayAll(
        name: String,
        recording: Recording,
        experiment: Experiment,
        truth: Map<String, DoubleArray>?
    ): Map<String, Result> {
        val results = LinkedHashMap<String, Result>()
        for (useRanges in listOf(true, false)) {
            results[sourceName(useRanges)] = replay(recording, experiment, truth, useRanges)
        }
        recordedSettings(recording)?.let {
            results[RECORDED] = replay(recording, it.experiment, truth, it.useRanges)
        }
        for ((source, result) in results) {
            assertTrue("$name/$source: non finite position", result.finite)
            log("$name/$source", recording, result)
        }
        return results
    }

    private fun attitudeOf(kalman: KalmanAbsoluteAttitudeProcessor, frame: SensorFrame): Quaternion? =
        if (kalman.process(frame.toAccelerometerGyroscopeMagnetometer())) {
            Quaternion(kalman.bodyAttitude)
        } else {
            null
        }

    private fun log(name: String, recording: Recording, result: Result) {
        LOGGER.info(
            "WIFI_FUSION|%s|device=%s|rate=%d Hz|output=%.1f Hz|range latency=%.3f s|aligned at=%.1f s|checkpoints=%d|wifi n=%d|rms=%.3f m|p95=%.3f m|max=%.3f m|fused n=%d|rms=%.3f m|p95=%.3f m|max=%.3f m".format(
                name, recording.deviceModel, recording.rateHz, result.sampleRateHz,
                result.latencySeconds, result.alignedAtSeconds, recording.checkpoints.size,
                result.wifiCount, result.wifiRms, result.wifiP95, result.wifiMax,
                result.fusedCount, result.fusedRms, result.fusedP95, result.fusedMax
            )
        )
    }

    private fun findRecording(name: String): File? {
        val path = System.getProperty(propertyOf(name)) ?: System.getenv(propertyOf(name))
        if (path != null) {
            val file = File(path)
            return if (file.isFile) file else null
        }
        val url = WifiDeviceRecordingReplayTest::class.java.classLoader?.getResource(resourceOf(name))
        return url?.let { File(it.toURI()) }
    }

    /**
     * Reads a recording, compressed with gzip when its name ends with `.gz` (device recordings are large).
     *
     * @param file recording.
     * @return the recording.
     */
    private fun read(file: File): Recording =
        if (file.name.endsWith(".gz")) {
            GZIPInputStream(file.inputStream()).reader(Charsets.UTF_8).use { RecordingReader.read(it) }
        } else {
            RecordingReader.read(file)
        }

    /** Surveyed positions of `<recording>.truth.csv` (`id,x,y` per line), or `null` if absent. */
    private fun truthOf(recording: File): Map<String, DoubleArray>? {
        val base = recording.name.removeSuffix(".gz").removeSuffix(".csv")
        val file = File(recording.parentFile, "$base.truth.csv")
        if (!file.isFile) return null
        val truth = LinkedHashMap<String, DoubleArray>()
        for (line in file.readLines()) {
            val fields = line.trim().split(',')
            if (line.isBlank() || line.startsWith("#") || fields.size != 3) continue
            truth[fields[0]] = doubleArrayOf(fields[1].toDouble(), fields[2].toDouble())
        }
        return truth
    }

    private fun sourceName(useRanges: Boolean) = if (useRanges) "ranges" else "fixes"

    private fun resourceOf(name: String) = "recordings/$name.csv"

    private fun propertyOf(name: String) = "WIFI_FUSION_${name.uppercase()}"

    private class Pending(val deliveryNs: Long, val fix: PositionFixMeasurement?, val range: RangeMeasurement?)

    /** Horizontal errors at the checkpoints, in meters, per source, and the positions at them. */
    private class Result {
        var finite = true
        var appliedRanges = 0
        var alignedAtSeconds = Double.NaN
        var sampleRateHz = Double.NaN
        var latencySeconds = Double.NaN
        val wifi = ArrayList<Double>()
        val fused = ArrayList<Double>()
        val fusedPositions = ArrayList<DoubleArray>()

        val wifiCount get() = valid(wifi).size
        val fusedCount get() = valid(fused).size
        val wifiRms get() = rms(wifi)
        val wifiP95 get() = percentile(wifi)
        val wifiMax get() = valid(wifi).maxOrNull() ?: Double.NaN
        val fusedRms get() = rms(fused)
        val fusedP95 get() = percentile(fused)
        val fusedMax get() = valid(fused).maxOrNull() ?: Double.NaN

        private fun valid(values: List<Double>) = values.filter { it.isFinite() }

        private fun rms(values: List<Double>): Double {
            val v = valid(values)
            return if (v.isEmpty()) Double.NaN else sqrt(v.sumOf { it * it } / v.size)
        }

        private fun percentile(values: List<Double>): Double {
            val v = valid(values)
            return if (v.isEmpty()) Double.NaN else Metrics.percentile(v.toDoubleArray(), 0.95)
        }
    }

    /**
     * Configuration of one experiment.
     *
     * @property name name of the experiment, also the name of its recording.
     * @property magnetometer `true` to use the magnetometer for the attitude and the heading.
     * @property floor `true` to apply the floor constraint.
     * @property pedestrian `true` to enable pedestrian dead reckoning.
     * @property deviceHeightMeters height of the device above the floor at the start, in meters: the height of the
     * map alignment, as the app sets it when the alignment is not known.
     */
    private class Experiment(
        val name: String,
        val magnetometer: Boolean = true,
        val floor: Boolean = false,
        val pedestrian: Boolean = false,
        val deviceHeightMeters: Double = DEFAULT_DEVICE_HEIGHT_METERS
    )

    /**
     * Settings of the run of a recording, from its `OPTION` lines (the first value of each option; a later change
     * restarts the run on the phone, which the replay does not model).
     *
     * @property experiment settings of the filter.
     * @property useRanges `true` if the ranges corrected the filter, `false` for the fixes.
     */
    private class RecordedSettings(val experiment: Experiment, val useRanges: Boolean)

    private companion object {
        val LOGGER: Logger = Logger.getLogger(WifiDeviceRecordingReplayTest::class.java.name)

        const val PROPERTY = "WIFI_FUSION_RECORDING"
        const val HOME_FOLDER = "recordings/home"
        const val GZIP_SUFFIX = ".csv.gz"
        const val RECORDED = "recorded"

        /** Largest fused RMS accepted for the home walk with pedestrian dead reckoning, in meters. */
        const val MAX_PEDESTRIAN_RMS_METERS = 10.0

        /** Height of the device above the floor that the app assumes (`FusedLocationOptions`), in meters. */
        const val DEFAULT_DEVICE_HEIGHT_METERS = 1.2
        const val RATE_HZ = 50
        const val NS_PER_S = 1_000_000_000L
        const val FIX_SOURCE_ID = 100
        const val MAX_FIX_AGE_SECONDS = 10.0
        const val MAX_RMS_METERS = 15.0
        const val TOLERANCE = 1e-6
        val CHECKPOINT_SECONDS = intArrayOf(10, 20, 30, 40, 50)

        val EXPERIMENTS = listOf(
            Experiment("corridor"),
            Experiment("loop"),
            Experiment("stops"),
            Experiment("few_aps"),
            Experiment("magnetometer_on", magnetometer = true),
            Experiment("magnetometer_off", magnetometer = false),
            Experiment("floor_on", floor = true),
            Experiment("floor_off", floor = false),
            Experiment("pdr_on", pedestrian = true),
            Experiment("pdr_off", pedestrian = false)
        )
    }
}
