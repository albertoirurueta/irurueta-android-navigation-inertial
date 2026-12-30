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
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalCovarianceAxes
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FixNoise
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Acceptance scenarios of the position fixes and positions in global coordinates (#114).
 *
 * Every run is one realisation of [WalkingWifiScenario.standard] (seeds 1 to 10, 50 / 200 /
 * 500 Hz, `TYPICAL_PHONE` inertial errors, true attitude) with its synthetic position fixes of
 * independent seeds. The world is the map of the office placed at latitude 45° (x east, y north,
 * origin height 500 m, floor 3 m above the origin).
 *
 * - **Equivalence of the inputs.** A run fed with map fixes is the reference of the runs fed with
 *   the same fixes as geodetic and ECEF fixes, with the covariance given in NED and in ECEF axes,
 *   both 3D and horizontal-only (the reference then has 2D map fixes). The covariance of every fix
 *   is replaced by a correlated, anisotropic one so that the rotations are exercised.
 * - **Read back.** At every sample of all those runs, the current global position and the one
 *   1 s old are converted back to the map with [GeodeticMapConverter] and compared with the map
 *   position, and both covariances with the rotated map covariance.
 * - **Geo-reference from the first fix**, with a magnetic heading, and with an attitude whose yaw
 *   is wrong by [YAW_OFFSET_RAD] and no absolute heading.
 * - **Global fixes on a map without geo-reference**: the state of the run is compared, bit for bit,
 *   with that of the same run without them.
 *
 * ## Measured maxima (JVM, arm64; simulation, not measured on a device)
 *
 * Largest 3D distance between the positions of a run with global fixes and the run with map fixes,
 * over all samples and seeds, in meters (criterion: below 1 mm). "geo" and "ECEF" are the
 * coordinates of the fix, followed by the axes of its covariance.
 *
 * | fixes | rate | geo, NED | geo, ECEF | ECEF, NED | ECEF, ECEF |
 * |---|---|---|---|---|---|
 * | 3D | 50 Hz | 7.7e-9 | 7.7e-9 | 2.7e-9 | 2.7e-9 |
 * | 3D | 200 Hz | 7.7e-9 | 7.7e-9 | 2.7e-9 | 2.7e-9 |
 * | 3D | 500 Hz | 7.7e-9 | 7.7e-9 | 2.7e-9 | 2.7e-9 |
 * | horizontal | 50 Hz | 8.6e-9 | 8.6e-9 | 3.7e-5 | 3.7e-5 |
 * | horizontal | 200 Hz | 8.6e-9 | 8.6e-9 | 3.7e-5 | 3.7e-5 |
 * | horizontal | 500 Hz | 8.6e-9 | 8.6e-9 | 3.7e-5 | 3.7e-5 |
 *
 * Every run applies the same 20 fixes as its reference. The larger figure of the horizontal-only
 * ECEF fixes is that of their input: they are given at the height of the 3D fix, which is replaced
 * by that of the floor along the vertical of the point, not along that of the map origin.
 *
 * Read back, largest values over all samples, seeds and the ten runs of each (position in meters,
 * criterion below 1 mm; covariance difference relative to the largest element, criterion 1e-9):
 *
 * | rate | position, current | position, 1 s old | covariance, current | covariance, 1 s old |
 * |---|---|---|---|---|
 * | 50 Hz | 6.1e-9 | 5.8e-9 | 0 | 0 |
 * | 200 Hz | 6.9e-9 | 6.4e-9 | 0 | 0 |
 * | 500 Hz | 6.6e-9 | 6.5e-9 | 0 | 0 |
 *
 * Geo-reference from the first fix (not criteria, over the 10 seeds): time from the start at which
 * the position became available, and horizontal error of the global position against the truth
 * (RMS over all available samples).
 *
 * | rate | heading | available from | horizontal RMS | worst seed |
 * |---|---|---|---|---|
 * | 50 Hz | magnetic | 0.5 s | 5.69 m | 6.72 m |
 * | 50 Hz | not absolute | 9.5 s | 5.27 m | 7.49 m |
 * | 200 Hz | magnetic | 0.5 s | 5.68 m | 6.68 m |
 * | 200 Hz | not absolute | 9.5 s | 5.25 m | 7.54 m |
 * | 500 Hz | magnetic | 0.5 s | 5.69 m | 6.72 m |
 * | 500 Hz | not absolute | 9.5 s | 5.28 m | 7.62 m |
 *
 * The first fix is accepted at 0.5 s, the delivery of the fix taken at the start, in every run, and
 * the created origin equals it exactly. The two columns of errors cover different intervals.
 *
 * The fixes on a map without geo-reference leave every compared value identical (difference 0).
 */
class GlobalPositionFixScenariosTest {

    @Test
    fun enqueue_3dGeodeticAndEcefFixes_givesThePositionOfTheMapFixes() {
        assertEquivalent(horizontalOnly = false)
    }

    @Test
    fun enqueue_horizontalOnlyGeodeticAndEcefFixes_givesThePositionOfTheMapFixes() {
        assertEquivalent(horizontalOnly = true)
    }

    @Test
    fun getGlobalPosition_convertedToTheMap_givesTheMapPositionAndCovariance() {
        for (outcome in EQUIVALENCE) {
            val label = "${outcome.rate} Hz, seed ${outcome.seed}"
            val current = outcome.current
            assertTrue(label, current.count > 0)
            assertTrue("$label: ${current.position} m", current.position < POSITION_TOLERANCE)
            assertTrue("$label: ${current.covariance}", current.covariance < COVARIANCE_TOLERANCE)
        }
    }

    @Test
    fun getGlobalPositionAt_oneSecondAgo_givesTheMapPositionAndCovariance() {
        for (outcome in EQUIVALENCE) {
            val label = "${outcome.rate} Hz, seed ${outcome.seed}"
            val past = outcome.past
            assertTrue(label, past.count > 0)
            assertTrue("$label: ${past.position} m", past.position < POSITION_TOLERANCE)
            assertTrue("$label: ${past.covariance}", past.covariance < COVARIANCE_TOLERANCE)
        }
    }

    @Test
    fun getGlobalPosition_mapCreatedWithMagneticHeading_isAvailableFromTheFirstAcceptedFix() {
        for (outcome in CREATED.filter { it.magnetic }) {
            val label = "${outcome.rate} Hz, seed ${outcome.seed}"
            assertEquals(label, 0, outcome.statusMismatches)
            assertTrue(label, outcome.samplesBeforeFirstFix > 0)
            assertTrue(label, outcome.availableSamples > 0)
            assertEquals(label, outcome.firstAcceptedSeconds, outcome.availableSeconds, 0.0)
            assertEquals(label, 0.0, outcome.originError, ORIGIN_TOLERANCE)
            assertTrue(label, outcome.originIsFirstFix)
            assertTrue(label, outcome.mapCreatedOnce)
        }
    }

    @Test
    fun getGlobalPosition_mapCreatedWithoutAbsoluteHeading_isNotAvailableUntilAligned() {
        for (outcome in CREATED.filter { !it.magnetic }) {
            val label = "${outcome.rate} Hz, seed ${outcome.seed}"
            assertEquals(label, 0, outcome.statusMismatches)
            assertTrue(label, outcome.samplesBeforeFirstFix > 0)
            assertTrue("$label: never unaligned", outcome.unalignedSamples > 0)
            assertTrue("$label: never aligned", outcome.availableSamples > 0)
            assertTrue(label, outcome.availableSeconds > outcome.firstAcceptedSeconds)
            assertEquals(label, 0.0, outcome.originError, ORIGIN_TOLERANCE)
            assertTrue(label, outcome.originIsFirstFix)
            assertTrue(label, outcome.mapCreatedOnce)
        }
    }

    @Test
    fun enqueue_globalFixesOnAMapWithoutGeoReference_areRejectedAndLeaveTheStateUnchanged() {
        for (outcome in UNREFERENCED) {
            val label = "${outcome.rate} Hz, seed ${outcome.seed}"
            assertTrue(label, outcome.submitted > 0)
            assertEquals(label, outcome.submitted, outcome.rejected)
            assertEquals(label, outcome.submitted.toLong(), outcome.invalidCount)
            assertTrue(label, outcome.mapUnchanged)
            assertTrue(label, outcome.mapFixesApplied > 0)
            assertEquals(label, 0.0, outcome.stateDifference, 0.0)
        }
    }

    /**
     * Checks that every run with global fixes of a kind has the positions of the run with map
     * fixes, applying as many of them.
     *
     * @param horizontalOnly kind of fixes to check.
     */
    private fun assertEquivalent(horizontalOnly: Boolean) {
        for (outcome in EQUIVALENCE) {
            val kind = if (horizontalOnly) outcome.horizontal else outcome.full
            for ((variant, run) in Variant.values().zip(kind.variants)) {
                val label = "${outcome.rate} Hz, seed ${outcome.seed}, ${variant.label}"
                assertTrue(label, kind.applied > 0)
                assertEquals(label, kind.applied, run.applied)
                assertTrue("$label: ${run.difference} m", run.difference < POSITION_TOLERANCE)
            }
        }
    }

    /**
     * Form in which the global fixes of a run are given.
     *
     * @property label name of the form.
     * @property ecef whether the position is in ECEF coordinates instead of geodetic ones.
     * @property axes axes of the covariance.
     */
    private enum class Variant(
        val label: String,
        val ecef: Boolean,
        val axes: GlobalCovarianceAxes
    ) {
        /** Geodetic position, NED covariance. */
        GEODETIC_NED("geo, NED", false, GlobalCovarianceAxes.NED),

        /** Geodetic position, ECEF covariance. */
        GEODETIC_ECEF("geo, ECEF", false, GlobalCovarianceAxes.ECEF),

        /** ECEF position, NED covariance. */
        ECEF_NED("ECEF, NED", true, GlobalCovarianceAxes.NED),

        /** ECEF position and covariance. */
        ECEF_ECEF("ECEF, ECEF", true, GlobalCovarianceAxes.ECEF)
    }

    /**
     * Largest differences found when global positions are converted back to the map.
     */
    private class ReadBack {
        /** Number of compared positions. */
        var count = 0

        /** Largest distance to the map position, in meters. */
        var position = 0.0

        /** Largest difference of a covariance element, relative to the largest element. */
        var covariance = 0.0
    }

    /**
     * A run with global fixes compared with the run with map fixes.
     *
     * @property difference largest distance between their positions, in meters.
     * @property applied number of fixes that updated the filter.
     */
    private class VariantOutcome(val difference: Double, val applied: Int)

    /**
     * The runs of one kind of fixes (3D or horizontal-only).
     *
     * @property applied number of map fixes that updated the filter of the reference run.
     * @property variants outcome of each [Variant], in order.
     */
    private class KindOutcome(val applied: Int, val variants: List<VariantOutcome>)

    /**
     * The equivalence runs of a rate and seed.
     *
     * @property rate sampling rate, in Hz.
     * @property seed seed of the scenario.
     * @property full runs with 3D fixes.
     * @property horizontal runs with horizontal-only fixes.
     * @property current read back of the current position, over all the runs.
     * @property past read back of the position 1 s old, over all the runs.
     */
    private class EquivalenceOutcome(
        val rate: Int,
        val seed: Long,
        val full: KindOutcome,
        val horizontal: KindOutcome,
        val current: ReadBack,
        val past: ReadBack
    )

    /**
     * A run that creates its map from the first global fix.
     */
    private class CreatedOutcome(val rate: Int, val seed: Long, val magnetic: Boolean) {
        /** Samples processed before the first accepted fix. */
        var samplesBeforeFirstFix = 0

        /** Samples at which the map existed and the heading was not aligned. */
        var unalignedSamples = 0

        /** Samples at which the global position was available. */
        var availableSamples = 0

        /** Samples at which a status differs from the expected one. */
        var statusMismatches = 0

        /** Time of the sample that processed the first accepted fix, in seconds. */
        var firstAcceptedSeconds = Double.NaN

        /** Time of the first sample with an available position, in seconds. */
        var availableSeconds = Double.NaN

        /** Largest difference between the created origin and the first fix (rad, rad, m). */
        var originError = Double.NaN

        /** Whether the first accepted fix is the first one submitted. */
        var originIsFirstFix = false

        /** Whether the map frame was replaced only once. */
        var mapCreatedOnce = true

        /** Sum of the squared horizontal errors of the available positions, in m². */
        var sumSquares = 0.0
    }

    /**
     * A run with global fixes on a map without geo-reference compared with one without them.
     */
    private class UnreferencedOutcome(val rate: Int, val seed: Long) {
        /** Global fixes submitted. */
        var submitted = 0

        /** Results with [MeasurementStatus.REJECTED_NO_GEO_REFERENCE]. */
        var rejected = 0

        /** Invalid measurement counter of the run with global fixes. */
        var invalidCount = 0L

        /** Map fixes that updated the filter of the run with global fixes. */
        var mapFixesApplied = 0

        /** Whether the map frame is still the one given to the processor. */
        var mapUnchanged = false

        /** Largest absolute difference of any compared state value. */
        var stateDifference = 0.0
    }

    private companion object {
        /** Sampling rates, in Hz. */
        val RATES = listOf(50, 200, 500)

        /** Number of seeds. */
        const val SEEDS = 10L

        /** Largest accepted position difference, in meters. */
        const val POSITION_TOLERANCE = 1e-3

        /** Largest accepted covariance difference, relative to the largest element. */
        const val COVARIANCE_TOLERANCE = 1e-9

        /** Tolerance of the created origin, in radians and meters. */
        const val ORIGIN_TOLERANCE = 0.0

        /** Latitude of the map origin, in degrees. */
        const val LATITUDE_DEGREES = 45.0

        /** Longitude of the map origin, in degrees. */
        const val LONGITUDE_DEGREES = 2.0

        /** Height of the map origin above the ellipsoid, in meters. */
        const val ORIGIN_HEIGHT_METERS = 500.0

        /** Height of the floor of the map above its origin, in meters. */
        const val FLOOR_HEIGHT_METERS = 3.0

        /** Age of the past position that is read back, in nanoseconds. */
        const val PAST_NS = 1_000_000_000L

        /** Yaw error of the attitude without absolute heading, in radians. */
        const val YAW_OFFSET_RAD = 2.0

        /** Source identifier of the global fixes of the runs without geo-reference. */
        const val GLOBAL_SOURCE_ID = 7

        /** Number of values that [readState] writes. */
        const val STATE_VALUES = 33

        /** Correlated covariance of every fix, in map axes `(x, y, height)`, m². */
        val MAP_COVARIANCE: DoubleArray =
            doubleArrayOf(16.0, 3.0, 1.0, 3.0, 9.0, 0.5, 1.0, 0.5, 4.0)

        /** Outcomes of the equivalence runs of every rate and seed. */
        val EQUIVALENCE: List<EquivalenceOutcome> by lazy {
            parallel { rate, seed -> equivalence(rate, seed) }
        }

        /** Outcomes of the runs that create their map, with and without magnetic heading. */
        val CREATED: List<CreatedOutcome> by lazy {
            parallel { rate, seed ->
                val streams = streams(rate, seed)
                listOf(created(streams, rate, seed, true), created(streams, rate, seed, false))
            }.flatten()
        }

        /** Outcomes of the runs on a map without geo-reference. */
        val UNREFERENCED: List<UnreferencedOutcome> by lazy {
            parallel { rate, seed -> unreferenced(rate, seed) }
        }

        /**
         * Runs a function for every rate and seed, in parallel.
         */
        fun <T> parallel(run: (Int, Long) -> T): List<T> {
            val executor = Executors.newFixedThreadPool(Runtime.getRuntime().availableProcessors())
            try {
                val tasks = RATES.flatMap { rate ->
                    (1L..SEEDS).map { seed -> Callable { run(rate, seed) } }
                }
                return executor.invokeAll(tasks).map { it.get() }
            } finally {
                executor.shutdown()
            }
        }

        /** Streams of the scenario of a rate and seed. */
        fun streams(rate: Int, seed: Long) =
            HeadingAidingFixture.streams(rate, seed, idealSensors = false)

        /** Geo-referenced map of the world. */
        fun worldFrame() = MapFrame(
            yDown = false,
            floorHeightMeters = FLOOR_HEIGHT_METERS,
            geoReference = MapGeoReference.eastNorth(
                Math.toRadians(LATITUDE_DEGREES),
                Math.toRadians(LONGITUDE_DEGREES),
                ORIGIN_HEIGHT_METERS
            )
        )

        /**
         * Map fixes of the scenario with [MAP_COVARIANCE], 2D if [horizontalOnly].
         */
        fun mapFixes(streams: Streams, horizontalOnly: Boolean): List<Pair<Long, PositionFixMeasurement>> =
            streams.fixes(FixNoise.INDEPENDENT).map {
                val source = it.measurement
                val fix = PositionFixMeasurement()
                fix.set(
                    source.timestampNs, source.sourceId, source.x, source.y,
                    if (horizontalOnly) Double.NaN else source.height,
                    covarianceMatrix(*MAP_COVARIANCE)
                )
                it.deliveryNs to fix
            }

        /**
         * The global fix equivalent to a map fix.
         *
         * A horizontal-only geodetic fix has the latitude and longitude of the point of the floor
         * of the map and no height; a horizontal-only ECEF one is at the height of the original
         * 3D fix, which must be ignored.
         *
         * @param converter converter of the world map.
         * @param mapFix map fix.
         * @param height height above the floor of the 3D fix of the scenario.
         * @param variant form of the global fix.
         * @param sourceId identifier of the source of the global fix.
         * @return the global fix.
         */
        fun globalFix(
            converter: GeodeticMapConverter,
            mapFix: PositionFixMeasurement,
            height: Double,
            variant: Variant,
            sourceId: Int = mapFix.sourceId
        ): GlobalPositionFixMeasurement {
            val horizontalOnly = mapFix.is2D
            val covariance = Matrix(3, 3)
            if (variant.axes == GlobalCovarianceAxes.NED) {
                converter.rotateCovarianceMapToNed(mapFix.covariance, covariance)
            } else {
                converter.rotateCovarianceMapToEcef(mapFix.covariance, covariance)
            }
            val given = if (horizontalOnly && variant.axes == GlobalCovarianceAxes.NED) {
                covariance.getSubmatrix(0, 0, 1, 1)
            } else {
                covariance
            }
            val fix = GlobalPositionFixMeasurement()
            if (variant.ecef) {
                val position = ECEFPosition()
                converter.mapToEcef(mapFix.x, mapFix.y, height, position)
                fix.setEcef(
                    mapFix.timestampNs, sourceId, position, given, variant.axes,
                    horizontalOnly
                )
            } else {
                val position = NEDPosition()
                converter.mapToGeodetic(
                    mapFix.x, mapFix.y, if (horizontalOnly) 0.0 else height, position
                )
                fix.setGeodetic(
                    mapFix.timestampNs, sourceId, position.latitude, position.longitude,
                    given, if (horizontalOnly) Double.NaN else position.height, variant.axes
                )
            }
            return fix
        }

        /** Processor with a known alignment on a map, starting as the scenario does. */
        fun aligned(streams: Streams, frame: MapFrame): LocalPoseProcessor {
            val processor = HistoricMapPositionFixture.processor(
                streams, HistoricMapPositionFixture.Aiding.FIXES
            )
            processor.mapFrame = frame
            return processor
        }

        /** Runs the equivalence and read back cases of a rate and seed. */
        fun equivalence(rate: Int, seed: Long): EquivalenceOutcome {
            val streams = streams(rate, seed)
            val current = ReadBack()
            val past = ReadBack()
            val frame = worldFrame()
            val converter = GeodeticMapConverter(frame)
            val heights = mapFixes(streams, false).map { it.second.height }

            val kinds = listOf(false, true).map { horizontalOnly ->
                val fixes = mapFixes(streams, horizontalOnly)
                val reference = DoubleArray(streams.timestamps.size * 3)
                val applied = replay(
                    streams, aligned(streams, frame), fixes, reference, null, current, past
                )
                val variants = Variant.values().map { variant ->
                    val global = fixes.mapIndexed { i, (deliveryNs, fix) ->
                        deliveryNs to globalFix(converter, fix, heights[i], variant)
                    }
                    val positions = DoubleArray(reference.size)
                    val count = replay(
                        streams, aligned(streams, frame), null, positions, global, current, past
                    )
                    var difference = 0.0
                    for (i in positions.indices step 3) {
                        val dx = positions[i] - reference[i]
                        val dy = positions[i + 1] - reference[i + 1]
                        val dh = positions[i + 2] - reference[i + 2]
                        difference = max(difference, sqrt(dx * dx + dy * dy + dh * dh))
                    }
                    VariantOutcome(difference, count)
                }
                KindOutcome(applied, variants)
            }
            return EquivalenceOutcome(rate, seed, kinds[0], kinds[1], current, past)
        }

        /**
         * Runs a processor over the streams with map or global fixes, stores its map position at
         * every sample and reads back its global positions.
         *
         * @return number of fixes that updated the filter.
         */
        fun replay(
            streams: Streams,
            processor: LocalPoseProcessor,
            mapFixes: List<Pair<Long, PositionFixMeasurement>>?,
            positions: DoubleArray,
            globalFixes: List<Pair<Long, GlobalPositionFixMeasurement>>?,
            current: ReadBack,
            past: ReadBack
        ): Int {
            var applied = 0
            processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
                if (it.updateApplied) {
                    applied++
                }
            }
            val converter = GeodeticMapConverter(processor.mapFrame)
            val attitudes = streams.attitudes(Source.TRUE)
            val position = DoubleArray(3)
            val global = GlobalPosition()
            val covariance = PositionCovariance()
            val historic = HistoricMapPosition()
            val count = mapFixes?.size ?: checkNotNull(globalFixes).size
            var next = 0
            for (i in streams.timestamps.indices) {
                val timestampNs = streams.timestamps[i]
                while (next < count) {
                    val queued = if (mapFixes != null) {
                        if (mapFixes[next].first > timestampNs) break
                        processor.enqueue(mapFixes[next].second)
                    } else {
                        val item = checkNotNull(globalFixes)[next]
                        if (item.first > timestampNs) break
                        processor.enqueue(item.second)
                    }
                    assertTrue("fix not queued at ${streams.times[i]} s", queued)
                    next++
                }
                processor.process(
                    checkNotNull(attitudes[i]), streams.accelerometer[i], streams.gyroscope[i],
                    timestampNs
                )
                processor.getMapPosition(position)
                position.copyInto(positions, i * 3)

                assertEquals(GlobalPositionStatus.AVAILABLE, processor.getGlobalPosition(global))
                assertTrue(processor.getPositionCovariance(covariance, PositionFrame.MAP))
                compare(converter, position, covariance, global, current)

                val pastNs = timestampNs - PAST_NS
                if (processor.getMapPositionAt(pastNs, historic) ==
                    HistoricPositionStatus.AVAILABLE
                ) {
                    assertEquals(
                        GlobalPositionStatus.AVAILABLE,
                        processor.getGlobalPositionAt(pastNs, global)
                    )
                    assertEquals(pastNs, global.timestampNs)
                    compare(converter, historic.position, historic.covariance, global, past)
                }
            }
            return applied
        }

        /**
         * Converts a global position back to the map and keeps the largest differences with the
         * map position and covariance.
         */
        fun compare(
            converter: GeodeticMapConverter,
            position: DoubleArray,
            covariance: PositionCovariance,
            global: GlobalPosition,
            result: ReadBack
        ) {
            result.count++
            val point = DoubleArray(3)
            for (useEcef in listOf(false, true)) {
                if (useEcef) {
                    converter.ecefToMap(global.x, global.y, global.z, point)
                } else {
                    converter.geodeticToMap(
                        global.latitudeRadians, global.longitudeRadians, global.heightMeters,
                        point
                    )
                }
                val dx = point[0] - position[0]
                val dy = point[1] - position[1]
                val dh = point[2] - position[2]
                result.position = max(result.position, sqrt(dx * dx + dy * dy + dh * dh))
            }

            assertTrue(global.hasCovariance)
            val map = Matrix(3, 3)
            covariance.getCovariance(map)
            val expected = Matrix(3, 3)
            val actual = Matrix(3, 3)
            for (useEcef in listOf(false, true)) {
                if (useEcef) {
                    converter.rotateCovarianceMapToEcef(map, expected)
                    global.covarianceEcef.getCovariance(actual)
                } else {
                    converter.rotateCovarianceMapToNed(map, expected)
                    global.covarianceNed.getCovariance(actual)
                }
                var largest = 0.0
                var difference = 0.0
                for (i in 0 until 9) {
                    largest = max(largest, abs(expected.getElementAtIndex(i)))
                    difference = max(
                        difference,
                        abs(expected.getElementAtIndex(i) - actual.getElementAtIndex(i))
                    )
                }
                assertTrue(largest > 0.0)
                result.covariance = max(result.covariance, difference / largest)
            }
        }

        /**
         * Runs a processor without a map that creates it from the first global fix.
         *
         * @param streams streams of the scenario.
         * @param rate sampling rate, in Hz.
         * @param seed seed of the scenario.
         * @param magnetic `true` for the true attitude used as a magnetic heading, `false` for an
         * attitude with a yaw error of [YAW_OFFSET_RAD] and no absolute heading.
         */
        fun created(streams: Streams, rate: Int, seed: Long, magnetic: Boolean): CreatedOutcome {
            val outcome = CreatedOutcome(rate, seed, magnetic)
            val world = GeodeticMapConverter(worldFrame())
            val fixes = mapFixes(streams, false).map { (deliveryNs, fix) ->
                deliveryNs to globalFix(world, fix, fix.height, Variant.GEODETIC_NED)
            }
            val offset = if (magnetic) 0.0 else YAW_OFFSET_RAD
            val vn = streams.startVelocityNed[0]
            val ve = streams.startVelocityNed[1]
            val processor = LocalPoseProcessor(
                initialVelocity = NEDVelocity(
                    cos(offset) * vn - sin(offset) * ve,
                    sin(offset) * vn + cos(offset) * ve,
                    streams.startVelocityNed[2]
                ),
                filterSettings = PoseFilterSettings(),
                externalSettings = ExternalMeasurementSettings(
                    createGeoReferenceFromFirstFix = true
                ),
                headingAidingSettings = HeadingAidingSettings(useMagneticHeading = magnetic)
            )
            val initialFrame = processor.mapFrame
            var createdFrame: MapFrame? = null
            var firstAccepted: ExternalMeasurementResult? = null
            processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
                if (firstAccepted == null && it.status == MeasurementStatus.ACCEPTED) {
                    firstAccepted = ExternalMeasurementResult().apply { copyFrom(it) }
                }
            }
            val attitudes = streams.attitudes(Source.TRUE)
            val injected = Quaternion()
            val global = GlobalPosition()
            val past = GlobalPosition()
            val point = DoubleArray(3)
            var next = 0
            for (i in streams.timestamps.indices) {
                val timestampNs = streams.timestamps[i]
                while (next < fixes.size && fixes[next].first <= timestampNs) {
                    assertTrue(processor.enqueue(fixes[next].second))
                    next++
                }
                HeadingOffsets.rotateAboutDown(checkNotNull(attitudes[i]), offset, injected)
                processor.process(
                    injected, streams.accelerometer[i], streams.gyroscope[i], timestampNs
                )

                if (firstAccepted == null) {
                    outcome.samplesBeforeFirstFix++
                } else if (outcome.firstAcceptedSeconds.isNaN()) {
                    outcome.firstAcceptedSeconds = streams.times[i]
                    val geoReference = checkNotNull(processor.mapFrame.geoReference)
                    val first = fixes.first().second
                    outcome.originIsFirstFix = firstAccepted.timestampNs == first.timestampNs
                    outcome.originError = maxOf(
                        abs(geoReference.latitudeRadians - first.latitudeRadians),
                        abs(geoReference.longitudeRadians - first.longitudeRadians),
                        abs(geoReference.heightMeters - first.heightMeters)
                    )
                    createdFrame = processor.mapFrame
                }
                if (processor.mapFrame !== (createdFrame ?: initialFrame)) {
                    outcome.mapCreatedOnce = false
                }

                val expected = when {
                    firstAccepted == null -> GlobalPositionStatus.NO_GEO_REFERENCE
                    processor.headingAidingState == HeadingAidingState.UNALIGNED -> {
                        outcome.unalignedSamples++
                        GlobalPositionStatus.NOT_ALIGNED
                    }
                    else -> GlobalPositionStatus.AVAILABLE
                }
                val status = processor.getGlobalPosition(global)
                if (status != expected ||
                    processor.getGlobalPositionAt(timestampNs, past) != expected
                ) {
                    outcome.statusMismatches++
                }
                if (status == GlobalPositionStatus.AVAILABLE) {
                    if (outcome.availableSamples == 0) {
                        outcome.availableSeconds = streams.times[i]
                    }
                    outcome.availableSamples++
                    world.geodeticToMap(
                        global.latitudeRadians, global.longitudeRadians, global.heightMeters,
                        point
                    )
                    val error = hypot(point[0] - streams.trueMapX[i], point[1] - streams.trueMapY[i])
                    outcome.sumSquares += error * error
                }
            }
            return outcome
        }

        /**
         * Runs a map without geo-reference with map fixes, with and without global fixes, and
         * compares the state of both processors at every sample.
         */
        fun unreferenced(rate: Int, seed: Long): UnreferencedOutcome {
            val outcome = UnreferencedOutcome(rate, seed)
            val streams = streams(rate, seed)
            val world = GeodeticMapConverter(worldFrame())
            val mapFixes = mapFixes(streams, false)
            val globalFixes = mapFixes.mapIndexed { i, (deliveryNs, fix) ->
                val variant = Variant.values()[i % Variant.values().size]
                deliveryNs to globalFix(world, fix, fix.height, variant, GLOBAL_SOURCE_ID)
            }
            val frame = MapFrame()
            val reference = aligned(streams, MapFrame())
            val processor = aligned(streams, frame)
            processor.externalMeasurementListener = OnExternalMeasurementProcessedListener {
                if (it.status == MeasurementStatus.REJECTED_NO_GEO_REFERENCE) {
                    outcome.rejected++
                } else if (it.updateApplied) {
                    outcome.mapFixesApplied++
                }
            }
            val attitudes = streams.attitudes(Source.TRUE)
            val expected = DoubleArray(STATE_VALUES)
            val actual = DoubleArray(STATE_VALUES)
            var next = 0
            for (i in streams.timestamps.indices) {
                val timestampNs = streams.timestamps[i]
                while (next < mapFixes.size && mapFixes[next].first <= timestampNs) {
                    assertTrue(processor.enqueue(globalFixes[next].second))
                    outcome.submitted++
                    assertTrue(processor.enqueue(mapFixes[next].second))
                    assertTrue(reference.enqueue(mapFixes[next].second))
                    next++
                }
                val attitude = checkNotNull(attitudes[i])
                val accelerometer = streams.accelerometer[i]
                val gyroscope = streams.gyroscope[i]
                reference.process(attitude, accelerometer, gyroscope, timestampNs)
                processor.process(attitude, accelerometer, gyroscope, timestampNs)
                readState(reference, expected)
                readState(processor, actual)
                for (k in expected.indices) {
                    outcome.stateDifference =
                        max(outcome.stateDifference, abs(expected[k] - actual[k]))
                }
            }
            outcome.invalidCount = processor.externalInvalidCount
            outcome.mapUnchanged = processor.mapFrame === frame
            return outcome
        }

        /**
         * Writes the state of a processor: map position and velocity, position covariance, velocity
         * standard deviations, both biases and the attitude covariance.
         */
        fun readState(processor: LocalPoseProcessor, result: DoubleArray) {
            val vector = DoubleArray(3)
            val covariance = PositionCovariance()
            val attitude = AttitudeCovariance()
            processor.getMapPosition(vector)
            vector.copyInto(result, 0)
            processor.getMapVelocity(vector)
            vector.copyInto(result, 3)
            assertTrue(processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED))
            covariance.covariance.copyInto(result, 6)
            assertTrue(processor.getVelocityStandardDeviations(vector))
            vector.copyInto(result, 15)
            processor.getAccelerometerBias(vector)
            vector.copyInto(result, 18)
            processor.getGyroscopeBias(vector)
            vector.copyInto(result, 21)
            assertTrue(processor.getFilterAttitudeCovariance(attitude))
            attitude.covariance.copyInto(result, 24)
        }
    }
}
