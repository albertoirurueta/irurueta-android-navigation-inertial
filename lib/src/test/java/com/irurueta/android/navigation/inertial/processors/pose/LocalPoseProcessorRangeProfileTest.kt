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
package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetPrior
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * Range profiles of [LocalPoseProcessor] (issue #93): own noise inflation, gate and offset model per profile, one
 * offset state per (`sourceId`, profile) and a rejection score that counts located points.
 *
 * The device is at rest at the origin; the access points are [AP] metres north and south of it.
 */
class LocalPoseProcessorRangeProfileTest {

    @Test
    fun profileZero_withProfilesConfigured_isIdenticalToTheSettingsWithoutProfiles() {
        val plain = processor(profiles = emptyList())
        val configured = processor(profiles = listOf(RangeProfileSettings(rangeNoiseInflation = 9.0)))

        run(plain, listOf(Range(SOURCE, 0, 1.0)))
        run(configured, listOf(Range(SOURCE, 0, 1.0)))

        assertEquals(north(plain), north(configured), 0.0)
        assertTrue(abs(north(plain)) > 0.01)
    }

    @Test
    fun profileOne_withLargerNoiseInflation_movesThePositionLess() {
        val processor = processor(profiles = listOf(RangeProfileSettings(rangeNoiseInflation = 25.0)))
        val reference = processor(profiles = listOf(RangeProfileSettings(rangeNoiseInflation = 25.0)))

        run(processor, listOf(Range(SOURCE, 1, 1.0)))
        run(reference, listOf(Range(SOURCE, 0, 1.0)))

        assertTrue(abs(north(processor)) < 0.7 * abs(north(reference)))
    }

    @Test
    fun profileOne_withPositiveInnovationInflation_isInflatedOnlyForThatProfile() {
        val profiles = listOf(RangeProfileSettings(positiveRangeInnovationInflation = 50.0))
        val onProfile = processor(profiles = profiles, positiveInflation = 1.0)
        val onDefault = processor(profiles = profiles, positiveInflation = 1.0)

        // measured longer than predicted, a positive innovation
        run(onProfile, listOf(Range(SOURCE, 1, 1.0)))
        run(onDefault, listOf(Range(SOURCE, 0, 1.0)))

        assertTrue(abs(north(onProfile)) < 0.5 * abs(north(onDefault)))
    }

    @Test
    fun profileOne_withOwnGate_acceptsWhatTheDefaultGateRejects() {
        val profiles = listOf(RangeProfileSettings(rangeGateConfidence = 0.999999999999))
        val onProfile = processor(profiles = profiles)
        val onDefault = processor(profiles = profiles)

        // an innovation of 6 m against a standard deviation of the position of 1 m
        run(onProfile, listOf(Range(SOURCE, 1, 6.0)))
        run(onDefault, listOf(Range(SOURCE, 0, 6.0)))

        assertEquals(0, onProfile.rejectedRangeCount)
        assertEquals(1, onDefault.rejectedRangeCount)
    }

    @Test
    fun rangesOfTwoProfilesOfTheSameSource_haveIndependentOffsetStates() {
        val processor = processor(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profiles = listOf(RangeProfileSettings())
        )

        run(processor, listOf(Range(SOURCE, 0, 1.0), Range(SOURCE, 1, -1.0)), every = 4, samples = 400)

        val rtt = RangeOffsetEstimate()
        val power = RangeOffsetEstimate()
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, rtt))
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, power, 1))
        assertEquals(0, rtt.profile)
        assertEquals(1, power.profile)
        assertNotEquals(rtt.offsetMeters, power.offsetMeters, 0.05)
        assertTrue(rtt.numUpdates > 10)
        assertTrue(power.numUpdates > 10)
        assertFalse(processor.getRangeOffsetEstimate(SOURCE, RangeOffsetEstimate(), 2))
    }

    @Test
    fun priorOfAProfile_initialisesOnlyTheStateOfThatProfile() {
        val processor = processor(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profiles = listOf(RangeProfileSettings())
        )
        val prior = RangeOffsetPrior()
        prior.set(SOURCE, 1.25, 0.01, 1)
        assertTrue(processor.setRangeOffsetPrior(prior))

        run(processor, listOf(Range(SOURCE, 0, 0.0), Range(SOURCE, 1, 1.25)), every = 10, samples = 100)

        val rtt = RangeOffsetEstimate()
        val power = RangeOffsetEstimate()
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, rtt, 0))
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, power, 1))
        assertEquals(1.25, power.offsetMeters, 0.05)
        assertTrue(abs(rtt.offsetMeters) < 0.5)
    }

    @Test
    fun profileWithoutOffsetModel_doesNotUseAnOffsetState() {
        val processor = processor(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profiles = listOf(RangeProfileSettings(rangeOffsetModel = RangeOffsetModel.NONE))
        )

        run(processor, listOf(Range(SOURCE, 1, 1.0)), every = 4, samples = 200)

        assertFalse(processor.getRangeOffsetEstimate(SOURCE, RangeOffsetEstimate(), 1))
        assertFalse(processor.getRangeOffsetEstimate(SOURCE, RangeOffsetEstimate(), 0))
    }

    @Test
    fun onlyAProfileEstimatesOffsets_theDefaultRangesDoNotUseTheStates() {
        val processor = processor(
            model = RangeOffsetModel.NONE,
            profiles = listOf(RangeProfileSettings(rangeOffsetModel = RangeOffsetModel.GAUSS_MARKOV))
        )

        run(processor, listOf(Range(SOURCE, 0, 1.0), Range(SOURCE, 1, 1.0)), every = 4, samples = 200)

        assertFalse(processor.getRangeOffsetEstimate(SOURCE, RangeOffsetEstimate(), 0))
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, RangeOffsetEstimate(), 1))
    }

    @Test
    fun rejectionScore_countsLocatedPointsNotSlots() {
        // wrong ranges of two profiles of ONE located point never trigger the re-initialisation ...
        val onePoint = processor(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profiles = listOf(RangeProfileSettings())
        )
        run(onePoint, listOf(Range(SOURCE, 0, 12.0), Range(SOURCE, 1, 12.0)), every = 2, samples = 100)

        assertTrue(onePoint.rejectedRangeCount > 10)
        assertEquals(0, onePoint.rangeReinitialisationCount)

        // ... and wrong ranges of two located points do
        val twoPoints = processor(
            model = RangeOffsetModel.RANDOM_CONSTANT,
            profiles = listOf(RangeProfileSettings())
        )
        run(twoPoints, listOf(Range(SOURCE, 0, 12.0), Range(SOURCE_SOUTH, 0, 12.0)), every = 2, samples = 100)

        assertTrue(twoPoints.rangeReinitialisationCount > 0)
    }

    @Test
    fun rejectionScore_profileThatDoesNotCount_neverTriggersTheReinitialisation() {
        // wrong ranges of two located points re-initialise the filter with the default profile settings ...
        val counting = processor(profiles = listOf(RangeProfileSettings()))
        run(counting, listOf(Range(SOURCE, 1, 12.0), Range(SOURCE_SOUTH, 1, 12.0)), every = 2, samples = 100)

        assertTrue(counting.rangeReinitialisationCount > 0)

        // ... and never when their profile keeps its rejections out of the score
        val excluded = processor(profiles = listOf(RangeProfileSettings(countsForReinitialisation = false)))
        run(excluded, listOf(Range(SOURCE, 1, 12.0), Range(SOURCE_SOUTH, 1, 12.0)), every = 2, samples = 100)

        assertTrue(excluded.rejectedRangeCount > 10)
        assertEquals(0, excluded.rangeReinitialisationCount)
    }

    @Test
    fun listenerResult_carriesTheProfileOfTheRange() {
        val processor = processor(profiles = listOf(RangeProfileSettings()))
        val profiles = ArrayList<Int>()
        processor.externalMeasurementListener =
            OnExternalMeasurementProcessedListener { profiles.add(it.profile) }

        run(processor, listOf(Range(SOURCE, 0, 0.1), Range(SOURCE, 1, 0.1)))

        assertEquals(listOf(0, 1), profiles.sorted())
    }

    /** Creates a processor with range-only updates, the given offset [model], [profiles] and positive inflation. */
    private fun processor(
        model: RangeOffsetModel = RangeOffsetModel.NONE,
        profiles: List<RangeProfileSettings>,
        positiveInflation: Double = 1.0
    ) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(
            initialPositionStandardDeviation = 1.0,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = 0.0,
            rangeUpdateMode = RangeUpdateMode.RANGES,
            rangeNoiseInflation = 1.0,
            positiveRangeInnovationInflation = positiveInflation,
            rangeGateConfidence = 0.9999,
            rangeOffsetModel = model,
            maxRangeOffsetSlots = 4,
            rangeOffsetInitialSd = 1.0,
            rangeOffsetProcessNoise = 1.0e-8,
            rangeProfiles = profiles
        ),
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
    )

    /**
     * Feeds [samples] samples of a device at rest, with the [ranges] enqueued at the samples [FIRST], [FIRST] + [every],
     * and so on.
     */
    private fun run(processor: LocalPoseProcessor, ranges: List<Range>, every: Int = 1000, samples: Int = 60) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = AccelerometerSensorMeasurement(
            ax = 0.0f,
            ay = 0.0f,
            az = -LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.NED
        )
        val mapFrame = MapFrame()
        val position = DoubleArray(3)
        for (index in 0 until samples) {
            if (index >= FIRST && (index - FIRST) % every == 0) {
                for (range in ranges) {
                    val side = if (range.sourceId == SOURCE_SOUTH) -AP else AP
                    mapFrame.localNedToMap(side, 0.0, 0.0, processor.mapAlignment, position)
                    val measurement = RangeMeasurement()
                    measurement.set(
                        timestamp(index - 1), range.sourceId, AP + range.error, SIGMA, position[0], position[1]
                    )
                    measurement.setProfile(range.profile)
                    assertTrue(processor.enqueue(measurement))
                }
            }
            processor.process(attitude, accelerometer, timestamp(index))
        }
    }

    /** Returns the northern component of the NED displacement of [processor], in metres. */
    private fun north(processor: LocalPoseProcessor): Double {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        return displacement[0]
    }

    /** Returns the timestamp in nanoseconds of the sample with the given [index]. */
    private fun timestamp(index: Int) = START + index * INTERVAL

    /** A range of an access point, [error] metres longer than the true distance. */
    private class Range(val sourceId: Int, val profile: Int, val error: Double)

    private companion object {
        /** Timestamp of the first sample, in nanoseconds. */
        const val START = 1_000_000_000L
        /** Interval between samples (50 Hz), in nanoseconds. */
        const val INTERVAL = 20_000_000L
        /** Identifier of the northern access point. */
        const val SOURCE = 7
        /** Identifier of the southern access point. */
        const val SOURCE_SOUTH = 8
        /** Index of the first sample at which ranges are enqueued. */
        const val FIRST = 50
        /** Distance from the origin to each access point, in metres. */
        const val AP = 30.0
        /** Standard deviation of the ranges, in metres. */
        const val SIGMA = 0.3
    }
}
