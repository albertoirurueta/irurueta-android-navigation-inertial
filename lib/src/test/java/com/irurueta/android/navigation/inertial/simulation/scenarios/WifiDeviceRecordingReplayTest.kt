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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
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
import java.util.zip.GZIPOutputStream
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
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
 * A replay feeds the filter what the screen fed it, so that it reproduces the position of the phone:
 * the attitude is the recorded rotation vector of Android (the attitude source of the screen; see
 * [attitudeSource] for the recordings without it), each range carries the covariance of the surveyed
 * position of its access point ([accessPointCovariance]), the fixes are horizontal only, ranges and
 * fixes are enqueued at their delivery time and the heading is aligned from the fixes
 * ([HeadingAidingSettings]). On a walk at home (26 December 2026) the screen scored a fused RMS of
 * 2.74 m (maximum 4.63 m) and this replay 2.73 m (4.64 m); without the covariance of the access
 * points, with the Kalman attitude and with a height in the fixes it was 38.95 m. Each device recording is replayed twice, with
 * the filter corrected with the ranges (the default of the screen) and with the fixes; the fixes
 * align the map in both. The experiment names of [EXPERIMENTS] select the other settings (see
 * [Experiment]): they are the ones of the screen, with pedestrian dead reckoning on, except where
 * the name of the experiment says otherwise. The home walks and the synthetic recordings are
 * replayed with [BASELINE] (pedestrian dead reckoning off), so that their figures do not depend on
 * the defaults of the screen. A recording with `OPTION` lines is replayed a third time with its own
 * options.
 *
 * ## Recordings
 *
 * An experiment takes every file of the classpath folder `recordings`
 * (`lib/src/test/resources/recordings`, see its `README.md`) named `<name>.csv`, `<name>.csv.gz`
 * or, for other devices, `<name>-<device>.csv[.gz]` (experiment names only use `_`, so `-`
 * separates the device), in the order of their file names. The system property or environment
 * variable `WIFI_FUSION_<NAME>` (name in capitals) replaces them with the one file it names. Each
 * recording is logged under its file name without extensions (its base name, for example
 * `corridor-wifi7/ranges`), and its truth is `<base>.truth.csv`. The test is skipped
 * when no recording exists, so the regular suite does not depend on them.
 *
 * A recording of a named experiment whose `OPTION` lines contradict its name (the magnetometer,
 * floor constraint or pedestrian dead reckoning switch of `*_on` and `*_off`), or that was made with
 * a calibration (which the replay does not apply), fails the test; every value of the recording is
 * checked, so a switch changed while recording fails too.
 *
 * A synthetic recording
 * of [WalkingWifiScenario.standard] is written with [RecordingWriter], including checkpoints, and
 * replayed on every run, so the harness is always exercised.
 */
@RunWith(RobolectricTestRunner::class)
class WifiDeviceRecordingReplayTest {

    /** Folder of the recordings written by the tests of the lookup and of the named experiments. */
    @get:Rule
    val temporaryFolder = TemporaryFolder()

    @Test
    fun experiments_tableNamesTheExperimentsOfTheIssue() {
        assertEquals(
            listOf(
                "corridor", "loop", "stops", "few_aps", "magnetometer_on", "magnetometer_off",
                "floor_on", "floor_off", "pdr_on", "pdr_off"
            ),
            EXPERIMENTS.map { it.name }
        )
        // experiment names leave `-` to the device suffix of the file names
        assertTrue(EXPERIMENTS.none { '-' in it.name })
        // the screen has pedestrian dead reckoning on
        assertEquals(listOf("pdr_off"), EXPERIMENTS.filterNot { it.pedestrian }.map { it.name })
        assertFalse(BASELINE.pedestrian)
        assertEquals("WIFI_FUSION_FEW_APS", propertyOf("few_aps"))
    }

    @Test
    fun experiments_everyExperiment_resolvesItsRecordingAndIsSkippedWithoutFile() {
        var replayed = 0
        val folder = recordingsFolder()
        for (experiment in EXPERIMENTS) {
            replayed += replayExperiment(experiment, findRecordings(experiment.name, folder)).size
        }
        assumeTrue("no Wi-Fi fusion recording of any experiment", replayed > 0)
    }

    /**
     * Replays every walk recorded at home on a Pixel 7a with the fused location screen (`recordings/home`,
     * December 2026), with ranges and with fixes, and scores the ones that have checkpoints. They were made
     * with plan.txt of the same folder, while the app was being fixed, so they are data for analysis, not a
     * measure of the current app. The first checkpoint walk has one Wi-Fi position recent enough at a tap (at
     * `dormitorio`, 1.86 m away) and no fused score: the map was never aligned. The second one aligned the map
     * in the attic first and scores the fused position at the five checkpoints (28.0 m RMS without pedestrian
     * dead reckoning, 8.2 m with it, logged and not asserted). The third one, made with the pedestrian dead
     * reckoning switch on, aligned only at 126 s and scores one checkpoint of each source. The fourth one
     * records its options (pedestrian dead reckoning on): 5.5 m RMS on the phone, and its replay with those
     * options must score the five checkpoints with the RMS of the phone within [PHONE_RMS_TOLERANCE_METERS]
     * (5.69 m; 15.1 m at three checkpoints without pedestrian dead reckoning). The figures are those of the
     * replay since it feeds the filter what the screen did (see the class documentation); before, they were
     * 36 m, 6.3 m, 5.9 m and 12.2 m.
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
                val result = replay(recording, BASELINE, truth, useRanges)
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
                assertEquals(PHONE_OPTIONS_WALK_RMS_METERS, result.fusedRms, PHONE_RMS_TOLERANCE_METERS)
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

        val experiment = BASELINE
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
        val result = replay(recording, BASELINE, null)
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
        val ranges = replay(recording, BASELINE, truth, useRanges = true)
        log("synthetic/ranges", recording, ranges)
        assertTrue(ranges.finite)
        assertEquals(checkpoints.size, ranges.fused.size)
        assertTrue("no range was applied", ranges.appliedRanges > 0)

        // without fixes the map is never aligned and every range is ignored
        val noFixes = Recording(
            recording.formatVersion, recording.deviceModel, recording.rateHz, recording.events,
            recording.ranges, emptyList(), recording.accessPoints, recording.checkpoints
        )
        assertEquals(0, replay(noFixes, BASELINE, truth, useRanges = true).appliedRanges)
    }

    @Test
    fun replay_yDownRecording_isReplayedInTheMapFrameOfItsPlan() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val truth = checkpointTruth(scenario)
        val checkpoints = truth.keys.map {
            RecordedCheckpoint(SensorStreamSimulator.START_TIMESTAMP_NS + it.toLong() * NS_PER_S, it)
        }
        val recording = syntheticRecording(scenario, checkpoints)
        val expected = replay(recording, BASELINE, truth, useRanges = true)

        // the same walk on a plan whose y axis points down: y changes sign everywhere
        val mirroredTruth = truth.mapValues { doubleArrayOf(it.value[0], -it.value[1]) }
        val yDown = RecordedOption(SensorStreamSimulator.START_TIMESTAMP_NS, Y_DOWN_OPTION, "true")
        val actual = replay(mirrored(recording, listOf(yDown)), BASELINE, mirroredTruth, useRanges = true)

        assertTrue(expected.appliedRanges > 0)
        assertEquals(expected.appliedRanges, actual.appliedRanges)
        assertEquals(expected.fused.size, actual.fused.size)
        for (i in expected.fused.indices) {
            assertEquals(expected.fused[i], actual.fused[i], TOLERANCE)
            assertEquals(expected.wifi[i], actual.wifi[i], TOLERANCE)
        }

        // without the option the replay takes the mirrored map as a right-handed one, which is another run:
        // the error at some checkpoint changes. By how much depends on the walk and on the source (the ranges
        // and the fixes hold the position, so the RMS can even be similar), so only the difference is asserted
        val unflagged = replay(mirrored(recording, emptyList()), BASELINE, mirroredTruth, useRanges = true)
        assertTrue(unflagged.finite)
        assertEquals(expected.fused.size, unflagged.fused.size)
        // a checkpoint before the alignment has no fused error (NaN) in either replay
        val change = expected.fused.indices
            .map { abs(expected.fused[it] - unflagged.fused[it]) }
            .filter { it.isFinite() }
            .max()
        assertTrue("largest change $change m", change > UNFLAGGED_Y_DOWN_CHANGE_METERS)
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
        assertEquals(listOf("ranges", "fixes", RECORDED), replayAll("options", recording, BASELINE, null).keys.toList())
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

    @Test
    fun findRecordings_compressedAndDeviceVariants_areReturnedSortedByFileName() {
        val folder = temporaryFolder.root
        for (name in listOf(
            "corridor.csv", "corridor.csv.gz", "corridor-wifi7.csv.gz", "corridor-pixel.csv",
            "corridor.truth.csv", "corridor-wifi7.truth.csv", "corridor_2.csv", "corridors.csv",
            "corridor.txt", "corridor.csv.bak", "corridor-.csv", "loop.csv", "floor_on-a.csv", "floor_off.csv"
        )) {
            temporaryFolder.newFile(name)
        }
        temporaryFolder.newFolder("corridor-folder.csv")

        assertEquals(
            listOf("corridor-pixel.csv", "corridor-wifi7.csv.gz", "corridor.csv", "corridor.csv.gz"),
            findRecordings("corridor", folder, override = null).map { it.name }
        )
        assertEquals(listOf("floor_on-a.csv"), findRecordings("floor_on", folder, override = null).map { it.name })
        assertTrue(findRecordings("stops", folder, override = null).isEmpty())
        assertTrue(findRecordings("corridor", null, override = null).isEmpty())
    }

    @Test
    fun findRecordings_override_replacesTheFolder() {
        temporaryFolder.newFile("corridor.csv")
        val other = temporaryFolder.newFile("walk.csv")

        assertEquals(listOf(other), findRecordings("corridor", temporaryFolder.root, other.path))
        val missing = File(temporaryFolder.root, "missing.csv").path
        assertTrue(findRecordings("corridor", temporaryFolder.root, missing).isEmpty())
    }

    @Test
    fun replayExperiment_deviceVariants_areScoredAgainstTheirOwnTruth() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val checkpoint = RecordedCheckpoint(SensorStreamSimulator.START_TIMESTAMP_NS + 30L * NS_PER_S, "p1")
        val text = syntheticText(scenario, listOf(checkpoint), listOf("pedestrian" to "true"))
        temporaryFolder.newFile("pdr_on.csv").writeText(text)
        GZIPOutputStream(temporaryFolder.newFile("pdr_on-wifi7.csv.gz").outputStream())
            .writer(Charsets.UTF_8).use { it.write(text) }
        temporaryFolder.newFile("pdr_on-wifi7.truth.csv").writeText("p1,0.0,0.0\n")

        val results = replayExperiment(
            experimentOf("pdr_on"), findRecordings("pdr_on", temporaryFolder.root, override = null)
        )

        assertEquals(listOf("pdr_on-wifi7", "pdr_on"), results.keys.toList())
        assertEquals(listOf("ranges", "fixes", RECORDED), results.getValue("pdr_on").keys.toList())
        assertEquals(1, results.getValue("pdr_on-wifi7").getValue("ranges").wifi.size)
        assertTrue(results.getValue("pdr_on").getValue("ranges").wifi.isEmpty())
    }

    @Test
    fun replayExperiment_optionsContradictingTheName_failNamingTheFile() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val cases = listOf(
            "magnetometer_on" to ("magnetometer" to "false"),
            "magnetometer_off" to ("magnetometer" to "true"),
            "floor_on" to ("floorConstraint" to "false"),
            "floor_off" to ("floorConstraint" to "true"),
            "pdr_on" to ("pedestrian" to "false"),
            "pdr_off" to ("pedestrian" to "true"),
            "corridor" to ("calibration" to "true")
        )
        for ((name, option) in cases) {
            val file = temporaryFolder.newFile("$name-phone.csv")
            file.writeText(syntheticText(scenario, emptyList(), listOf(option)))

            val error = assertThrows(AssertionError::class.java) {
                replayExperiment(experimentOf(name), listOf(file))
            }

            val message = error.message.orEmpty()
            assertTrue(message, file.name in message && option.first in message)
        }
    }

    @Test
    fun requireMatchingOptions_checksOnlyTheSwitchOfTheExperimentAndEveryValueOfIt() {
        val scenario = WalkingWifiScenario.standard(RATE_HZ)
        val file = File("walk.csv")
        fun recording(vararg options: Pair<String, String>) =
            RecordingReader.read(StringReader(syntheticText(scenario, emptyList(), options.toList())))

        // matching switches, and switches the experiment is not about
        requireMatchingOptions("floor_on", recording("floorConstraint" to "true", "pedestrian" to "false"), file)
        requireMatchingOptions("corridor", recording("magnetometer" to "false", "calibration" to "false"), file)
        // old recordings have no options
        requireMatchingOptions("pdr_off", recording(), file)
        // a switch changed while recording
        assertThrows(AssertionError::class.java) {
            requireMatchingOptions("pdr_on", recording("pedestrian" to "true", "pedestrian" to "false"), file)
        }
    }

    /**
     * Writes a synthetic recording as text.
     *
     * @param scenario simulated walk.
     * @param checkpoints checkpoint taps.
     * @param options options of the run, written in order, one second apart from the start.
     * @return the recording.
     */
    private fun syntheticText(
        scenario: WalkingWifiScenario.Data,
        checkpoints: List<RecordedCheckpoint>,
        options: List<Pair<String, String>> = emptyList()
    ): String {
        val text = StringWriter()
        RecordingWriter(text, "simulated", RATE_HZ).use { writer ->
            for ((i, option) in options.withIndex()) {
                val timestampNs = SensorStreamSimulator.START_TIMESTAMP_NS + i * NS_PER_S
                writer.write(RecordedOption(timestampNs, option.first, option.second))
            }
            writer.writeFloorPlan(scenario.floorPlan)
            writer.writeSamples(scenario.samples)
            writer.writeRanges(scenario.ranges)
            writer.writeFixes(scenario.rangeFixes)
            for (checkpoint in checkpoints) writer.write(checkpoint)
        }
        return text.toString()
    }

    /**
     * Copy of a recording as made on a plan whose y axis points down: the y of the access points and of
     * the fixes changes sign, with the covariance terms that have one y index.
     *
     * @param recording recording on a right-handed map.
     * @param options options of the copy.
     * @return the mirrored recording.
     */
    private fun mirrored(recording: Recording, options: List<RecordedOption>): Recording {
        val accessPoints = recording.accessPoints.map {
            val p = it.positionMap
            RecordedAccessPoint(it.id, doubleArrayOf(p[0], -p[1], p[2]), it.positionStdMeters)
        }
        val fixes = recording.fixes.map {
            val p = it.positionMap
            val c = it.covariance.copyOf()
            for (i in intArrayOf(1, 3, 5, 7)) c[i] = -c[i]
            RecordedPositionFix(it.timestampNs, it.deliveryTimestampNs, it.floor, doubleArrayOf(p[0], -p[1], p[2]), c)
        }
        return Recording(
            recording.formatVersion, recording.deviceModel, recording.rateHz, recording.events,
            recording.ranges, fixes, accessPoints, recording.checkpoints, options
        )
    }

    /**
     * Writes a synthetic recording without options and reads it back.
     *
     * @param scenario simulated walk.
     * @param checkpoints checkpoint taps.
     * @return the parsed recording.
     */
    private fun syntheticRecording(
        scenario: WalkingWifiScenario.Data,
        checkpoints: List<RecordedCheckpoint>
    ): Recording = RecordingReader.read(StringReader(syntheticText(scenario, checkpoints)))

    /** Experiment of [EXPERIMENTS] with the given name. */
    private fun experimentOf(name: String) = EXPERIMENTS.first { it.name == name }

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
            headingAidingSettings = HeadingAidingSettings(),
            pedestrianSettings = if (experiment.pedestrian) PedestrianSettings() else null
        )
        // the app starts the alignment at the height of the device when it is not known
        processor.mapAlignment = MapAlignment().also { it.height = experiment.deviceHeightMeters }
        // the access points, fixes and truth of a recording are in the map frame of its plan
        processor.mapFrame = MapFrame(yDown = recordedYDown(recording))
        val attitudeOf = attitudeSource(frames, experiment)
        val aps = recording.accessPoints.associateBy { it.id }
        val pending = ArrayList<Pending>()
        for (fix in recording.fixes) {
            val m = PositionFixMeasurement()
            // horizontal only, as the screen submits them: the height and its variance of a recorded
            // fix are the assumed height of the device, written to complete the line, not a measurement
            val horizontal = fix.covariance.copyOf()
            horizontal[HEIGHT_VARIANCE_INDEX] = 0.0
            m.set(
                fix.timestampNs, FIX_SOURCE_ID, fix.positionMap[0], fix.positionMap[1],
                Double.NaN, covarianceMatrix(*horizontal)
            )
            pending.add(Pending(fix.deliveryTimestampNs, m, null))
        }
        for (range in recording.ranges) {
            val ap = aps[range.accessPointId] ?: continue
            val m = RangeMeasurement()
            m.set(
                range.timestampNs, range.accessPointId.hashCode(), range.distanceMeters,
                range.stdMeters, ap.positionMap[0], ap.positionMap[1], ap.positionMap[2],
                accessPointCovariance(ap)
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
            val attitude = attitudeOf(frame) ?: continue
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
     * Reads whether the y axis of the map of a recording points down (option `yDown`, the first value).
     *
     * @param recording recording.
     * @return `true` when the plan of the run had `yDown=true`; `false` for recordings without the option
     * (made before the app wrote it), which were all made with `yDown=false` plans.
     */
    private fun recordedYDown(recording: Recording): Boolean =
        recording.options.firstOrNull { it.name == Y_DOWN_OPTION }?.value.toBoolean()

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

    /**
     * Replays the recordings of a named experiment, after checking that their options agree with it.
     *
     * @param experiment experiment.
     * @param files its recordings.
     * @return results of [replayAll] by base name of the recording.
     * @throws AssertionError if the options of a recording contradict the experiment.
     */
    private fun replayExperiment(experiment: Experiment, files: List<File>): Map<String, Map<String, Result>> {
        val results = LinkedHashMap<String, Map<String, Result>>()
        for (file in files) {
            val recording = read(file)
            requireMatchingOptions(experiment.name, recording, file)
            val base = baseNameOf(file)
            results[base] = replayAll(base, recording, experiment, truthOf(file))
        }
        return results
    }

    /**
     * Fails when a recorded option contradicts the experiment: the switch named by a `*_on` or `*_off`
     * experiment, or a calibration, which the replay does not apply. Recordings without options pass.
     *
     * @param experiment name of the experiment.
     * @param recording recording.
     * @param file file of the recording, named in the message.
     * @throws AssertionError if an option contradicts the experiment.
     */
    private fun requireMatchingOptions(experiment: String, recording: Recording, file: File) {
        val expected = LinkedHashMap<String, Boolean>()
        expected["calibration"] = false
        val option = SWITCH_OPTIONS[experiment.substringBeforeLast('_')]
        if (option != null) expected[option] = experiment.endsWith("_on")
        for (recorded in recording.options) {
            val value = expected[recorded.name] ?: continue
            assertEquals(
                "${file.name}: option ${recorded.name} contradicts experiment $experiment",
                value.toString(), recorded.value
            )
        }
    }

    /**
     * Attitude of a replay, the one the screen ran with where the recording has it. The screen uses the
     * default attitude source of `LocalPoseEstimator`, the rotation vector of Android, which the
     * recorder writes; a replay with another attitude is another run, and on a phone walk it did not
     * reproduce the position the screen computed. Without the magnetometer the screen uses the game
     * rotation vector, which is not recorded, and synthetic recordings have no rotation vector: both
     * are replayed with [KalmanAbsoluteAttitudeProcessor].
     *
     * @param frames frames of the recording.
     * @param experiment settings of the run.
     * @return function that gives the body to NED attitude of a frame, or `null` when it has none yet.
     */
    private fun attitudeSource(frames: List<SensorFrame>, experiment: Experiment): (SensorFrame) -> Quaternion? {
        if (experiment.magnetometer && frames.any { it.rotationVector != null }) {
            return { frame ->
                frame.rotationVector?.let { ENUtoNEDConverter.convertAndReturnNew(toQuaternion(it)) }
            }
        }
        val kalman = KalmanAbsoluteAttitudeProcessor(
            useMagnetometer = experiment.magnetometer,
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false
        )
        kalman.useWorldMagneticModel = false
        return { frame ->
            if (kalman.process(frame.toAccelerometerGyroscopeMagnetometer())) {
                Quaternion(kalman.bodyAttitude)
            } else {
                null
            }
        }
    }

    /**
     * Converts a recorded Android rotation vector to a quaternion.
     *
     * @param rv components `[x, y, z]` of the unit quaternion of the device attitude in ENU.
     * @return the unit quaternion, with a non-negative real part.
     */
    private fun toQuaternion(rv: DoubleArray): Quaternion {
        val w2 = 1.0 - rv[0] * rv[0] - rv[1] * rv[1] - rv[2] * rv[2]
        val q = Quaternion(if (w2 > 0.0) sqrt(w2) else 0.0, rv[0], rv[1], rv[2])
        q.normalize()
        return q
    }

    /**
     * Covariance of the surveyed position of an access point, which the screen gives to the filter with
     * every range so that the survey error is part of the range noise. Without it the filter trusts the
     * plan to the precision of the ranges and rejects those that disagree with it.
     *
     * @param accessPoint recorded access point.
     * @return its variance on each axis, or `null` when the recording gives no standard deviation.
     */
    private fun accessPointCovariance(accessPoint: RecordedAccessPoint): Matrix? {
        val variance = accessPoint.positionStdMeters * accessPoint.positionStdMeters
        return if (variance > 0.0) {
            covarianceMatrix(variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, variance)
        } else {
            null
        }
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

    /** Folder `recordings` of the test resources, or `null` if absent. */
    private fun recordingsFolder(): File? =
        WifiDeviceRecordingReplayTest::class.java.classLoader?.getResource(RECORDINGS_FOLDER)
            ?.let { File(it.toURI()) }

    /**
     * Recordings of an experiment: `<name>[-<device>].csv[.gz]` in a folder, or the file of the override.
     *
     * @param name name of the experiment.
     * @param folder folder of the recordings, or `null` if there is none.
     * @param override path that replaces the folder, by default the system property or environment
     * variable `WIFI_FUSION_<NAME>`.
     * @return the existing files, sorted by file name.
     */
    private fun findRecordings(
        name: String,
        folder: File?,
        override: String? = System.getProperty(propertyOf(name)) ?: System.getenv(propertyOf(name))
    ): List<File> {
        if (override != null) return listOf(File(override)).filter { it.isFile }
        val pattern = Regex("${Regex.escape(name)}(-.+)?\\.csv(\\.gz)?")
        return folder?.listFiles { f ->
            f.isFile && pattern.matches(f.name) && !baseNameOf(f).endsWith(TRUTH_SUFFIX)
        }.orEmpty().sortedBy { it.name }
    }

    /** File name of a recording without the `.csv` and `.gz` extensions. */
    private fun baseNameOf(recording: File) = recording.name.removeSuffix(".gz").removeSuffix(".csv")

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
        val file = File(recording.parentFile, "${baseNameOf(recording)}$TRUTH_SUFFIX.csv")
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
     * @property name name of the experiment, also the start of the names of its recordings.
     * @property magnetometer `true` to use the magnetometer for the attitude and the heading.
     * @property floor `true` to apply the floor constraint.
     * @property pedestrian `true` to enable pedestrian dead reckoning, on by default as in the screen.
     * @property deviceHeightMeters height of the device above the floor at the start, in meters: the height of the
     * map alignment, as the app sets it when the alignment is not known.
     */
    private class Experiment(
        val name: String,
        val magnetometer: Boolean = true,
        val floor: Boolean = false,
        val pedestrian: Boolean = true,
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
        const val RECORDINGS_FOLDER = "recordings"
        const val HOME_FOLDER = "recordings/home"

        /** Index of the height variance in the row-major 3x3 covariance of a recorded fix. */
        const val HEIGHT_VARIANCE_INDEX = 8
        const val TRUTH_SUFFIX = ".truth"
        const val GZIP_SUFFIX = ".csv.gz"
        const val RECORDED = "recorded"

        /**
         * Least change of the fused error at some checkpoint of a mirrored map replayed without its flag, in
         * meters.
         */
        const val UNFLAGGED_Y_DOWN_CHANGE_METERS = 0.1

        /** Option with the `yDown` flag of the map frame of the plan of a recording. */
        const val Y_DOWN_OPTION = "yDown"

        /** Fused RMS that the phone showed in the home walk that records its options, in meters. */
        const val PHONE_OPTIONS_WALK_RMS_METERS = 5.5

        /**
         * Largest difference between the fused RMS of a replay and the one the phone showed, in meters: the
         * phone ran at about 470 Hz and the recording has the sensors at 200 Hz, so they are not equal.
         */
        const val PHONE_RMS_TOLERANCE_METERS = 0.3

        /** Height of the device above the floor that the app assumes (`FusedLocationOptions`), in meters. */
        const val DEFAULT_DEVICE_HEIGHT_METERS = 1.2
        const val RATE_HZ = 50
        const val NS_PER_S = 1_000_000_000L
        const val FIX_SOURCE_ID = 100
        const val MAX_FIX_AGE_SECONDS = 10.0
        const val MAX_RMS_METERS = 15.0
        const val TOLERANCE = 1e-6
        val CHECKPOINT_SECONDS = intArrayOf(10, 20, 30, 40, 50)

        /** Option of the run that the experiments named `<key>_on` and `<key>_off` are about. */
        val SWITCH_OPTIONS = mapOf(
            "magnetometer" to "magnetometer", "floor" to "floorConstraint", "pdr" to "pedestrian"
        )

        /** Settings of the home walks and synthetic recordings: pedestrian dead reckoning off. */
        val BASELINE = Experiment("baseline", pedestrian = false)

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
