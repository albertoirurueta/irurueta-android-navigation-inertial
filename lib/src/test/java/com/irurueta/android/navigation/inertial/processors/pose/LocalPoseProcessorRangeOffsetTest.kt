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
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetPrior
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * Range offset states of [LocalPoseProcessor]: prior, estimate getter, convergence of a constant
 * offset and the default behaviour without offset states.
 *
 * The device is at rest at the origin; the access point is [AP] metres north of it.
 */
class LocalPoseProcessorRangeOffsetTest {

    @Test
    fun setRangeOffsetPrior_withoutOffsetStates_returnsFalse() {
        val processor = processor(RangeOffsetModel.NONE)
        val prior = RangeOffsetPrior()
        prior.set(SOURCE, 1.0, 0.5)
        val estimate = RangeOffsetEstimate()
        estimate.set(1, 2.0, 3.0, 4, true)

        assertFalse(processor.setRangeOffsetPrior(prior))
        assertFalse(processor.getRangeOffsetEstimate(SOURCE, estimate))

        assertFalse(estimate.active)
        assertEquals(SOURCE, estimate.sourceId)
        assertEquals(0.0, estimate.offsetMeters, 0.0)
    }

    @Test
    fun setRangeOffsetPrior_whenInvalid_returnsFalse() {
        val processor = processor(RangeOffsetModel.RANDOM_CONSTANT)
        val prior = RangeOffsetPrior()
        prior.set(SOURCE, 1.0, 0.0)

        assertFalse(processor.setRangeOffsetPrior(prior))
        prior.set(SOURCE, 1.0, 0.5)
        assertTrue(processor.setRangeOffsetPrior(prior))
    }

    @Test
    fun range_withoutOffsetStates_movesThePositionByTheWholeOffset() {
        val processor = processor(RangeOffsetModel.NONE)

        run(processor, 60, 50, OFFSET)

        assertTrue(north(processor) < -0.3)
    }

    @Test
    fun range_withTightPriorOfTheOffset_doesNotMoveThePosition() {
        val processor = processor(RangeOffsetModel.RANDOM_CONSTANT)
        val prior = RangeOffsetPrior()
        prior.set(SOURCE, OFFSET, 0.01)
        assertTrue(processor.setRangeOffsetPrior(prior))

        run(processor, 60, 50, OFFSET)

        assertEquals(0.0, north(processor), 0.05)
        val estimate = RangeOffsetEstimate()
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, estimate))
        assertEquals(OFFSET, estimate.offsetMeters, 0.05)
        assertEquals(1, estimate.numUpdates)
    }

    @Test
    fun range_withAccessPointsOnBothSides_estimatesTheConstantOffset() {
        val processor = processor(RangeOffsetModel.RANDOM_CONSTANT, offsetSd = 2.0)

        // the south access point has a calibrated offset (zero, tight prior), so it fixes the
        // position along the line of sight and the offset of the north one is observable
        val prior = RangeOffsetPrior()
        prior.set(SOURCE_SOUTH, 0.0, 0.01)
        assertTrue(processor.setRangeOffsetPrior(prior))
        run(processor, 1500, 20, OFFSET, every = 5, southSource = SOURCE_SOUTH)

        val estimate = RangeOffsetEstimate()
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, estimate))
        assertEquals(OFFSET, estimate.offsetMeters, 0.3)
        assertTrue(estimate.offsetStandardDeviation < 0.5)
        assertTrue(estimate.numUpdates > 100)
        assertEquals(0.0, north(processor), 0.3)
        val south = RangeOffsetEstimate()
        assertTrue(processor.getRangeOffsetEstimate(SOURCE_SOUTH, south))
        assertEquals(0.0, south.offsetMeters, 0.3)
    }

    @Test
    fun range_shorterThanPredictedWithItsPositiveOffset_isNotInflated() {
        // the raw innovation is +1.2 m and the one without the offset -0.3 m
        val expected = northWithPrior(1.5, 1.2, positiveInflation = 1.0)
        assertTrue(abs(expected) > 0.1)
        assertEquals(expected, northWithPrior(1.5, 1.2, positiveInflation = 9.0), 0.0)
    }

    @Test
    fun range_longerThanPredictedWithItsNegativeOffset_isInflated() {
        // the raw innovation is -1.2 m and the one without the offset +0.3 m
        val reference = northWithPrior(-1.5, -1.2, positiveInflation = 1.0)
        assertTrue(abs(reference) > 0.1)
        assertTrue(abs(northWithPrior(-1.5, -1.2, positiveInflation = 9.0)) < 0.8 * abs(reference))
    }

    @Test
    fun reset_emptiesTheSlotsButKeepsThePrior() {
        val processor = processor(RangeOffsetModel.GAUSS_MARKOV)
        val prior = RangeOffsetPrior()
        prior.set(SOURCE, OFFSET, 0.2)
        processor.setRangeOffsetPrior(prior)
        run(processor, 60, 50, OFFSET)
        val estimate = RangeOffsetEstimate()
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, estimate))

        processor.reset()

        assertFalse(processor.getRangeOffsetEstimate(SOURCE, estimate))
        run(processor, 60, 50, OFFSET)
        assertTrue(processor.getRangeOffsetEstimate(SOURCE, estimate))
        assertEquals(OFFSET, estimate.offsetMeters, 0.1)
    }

    private fun processor(
        model: RangeOffsetModel,
        positionSd: Double = 1.0,
        offsetSd: Double = 1.0,
        positiveInflation: Double = 1.0
    ) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(
            initialPositionStandardDeviation = positionSd,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = 0.0,
            rangeUpdateMode = RangeUpdateMode.RANGES,
            rangeNoiseInflation = 1.0,
            positiveRangeInnovationInflation = positiveInflation,
            rangeGateConfidence = 0.9999,
            rangeOffsetModel = model,
            maxRangeOffsetSlots = 2,
            rangeOffsetInitialSd = offsetSd,
            rangeOffsetProcessNoise = 1.0e-8
        ),
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
    )

    /**
     * Feeds [to] samples of a device at rest, with a range to the access point at the samples
     * [first], [first] + [every], and so on, [offset] metres longer than the true distance.
     */
    private fun run(
        processor: LocalPoseProcessor,
        to: Int,
        first: Int,
        offset: Double,
        every: Int = 1000,
        southSource: Int? = null
    ) {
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
        for (index in 0 until to) {
            if (index >= first && (index - first) % every == 0) {
                mapFrame.localNedToMap(AP, 0.0, 0.0, processor.mapAlignment, position)
                val measurement = RangeMeasurement()
                measurement.set(
                    timestamp(index - 1), SOURCE, AP + offset, SIGMA, position[0], position[1]
                )
                assertTrue(processor.enqueue(measurement))
                if (southSource != null) {
                    mapFrame.localNedToMap(-AP, 0.0, 0.0, processor.mapAlignment, position)
                    val south = RangeMeasurement()
                    south.set(timestamp(index - 1), southSource, AP, SIGMA, position[0], position[1])
                    assertTrue(processor.enqueue(south))
                }
            }
            processor.process(attitude, accelerometer, timestamp(index))
        }
    }

    /**
     * North displacement after one range [error] metres longer than the true distance to an access
     * point whose offset has a tight prior of [offset].
     */
    private fun northWithPrior(offset: Double, error: Double, positiveInflation: Double): Double {
        val processor = processor(RangeOffsetModel.RANDOM_CONSTANT, positiveInflation = positiveInflation)
        val prior = RangeOffsetPrior()
        prior.set(SOURCE, offset, 0.01)
        assertTrue(processor.setRangeOffsetPrior(prior))
        run(processor, 60, 50, error)
        return north(processor)
    }

    private fun north(processor: LocalPoseProcessor): Double {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        return displacement[0]
    }

    private fun timestamp(index: Int) = START + index * INTERVAL

    private companion object {
        const val START = 1_000_000_000L
        const val INTERVAL = 20_000_000L
        const val SOURCE = 7
        const val SOURCE_SOUTH = 8
        const val AP = 30.0
        const val SIGMA = 0.3
        const val OFFSET = 1.5
    }
}
