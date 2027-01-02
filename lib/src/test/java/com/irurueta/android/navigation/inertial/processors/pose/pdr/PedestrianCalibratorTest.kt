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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of [PedestrianCalibrator] with a synthetic walk: 6 steps of `0.1 + c0` m between fixes every
 * 3 s, on a straight line or turning.
 */
class PedestrianCalibratorTest {

    @Test
    fun constructor_startsAtTheSettings() {
        val walk = Walk(
            PedestrianSettings(
                boresight = BoresightSettings(initialAngle = 0.3, initialStandardDeviation = 0.2)
            )
        )

        assertEquals(0.3, walk.calibrator.boresight, 1e-15)
        assertEquals(0.04, walk.calibrator.boresightVariance, 1e-15)
        assertEquals(0, walk.calibrator.acceptedCount)
        assertEquals(0, walk.calibrator.rejectedCount)
        // it is not estimated, so it is taken as exact
        assertTrue(walk.calibrator.isBoresightUsable)
        assertFalse(Walk(PedestrianSettings(estimateBoresight = true)).calibrator.isBoresightUsable)
    }

    @Test
    fun addFix_whenNothingIsEstimated_changesNothing() {
        val walk = Walk(PedestrianSettings())

        walk.run(fixes = 50, sigma = 0.5)

        assertEquals(0, walk.calibrator.acceptedCount)
        assertEquals(StepLengthSettings.DEFAULT_C0, walk.model.c0, 0.0)
        assertEquals(0.0, walk.calibrator.boresight, 0.0)
    }

    @Test
    fun addFix_preciseFixes_findStepLengthAndBoresight() {
        for (turn in doubleArrayOf(0.0, 0.05)) {
            for (degrees in doubleArrayOf(0.0, 35.0, -120.0, 179.0)) {
                val boresight = Math.toRadians(degrees)
                val walk = Walk(BOTH, boresight = boresight, turnPerStep = turn)

                walk.run(fixes = 30, sigma = 0.05)

                assertEquals(TRUE_C0, walk.model.c0, 0.01)
                assertEquals(
                    0.0, PedestrianCalibrator.wrap(walk.calibrator.boresight - boresight), 0.01
                )
                assertTrue(walk.calibrator.isBoresightUsable)
                assertTrue(walk.model.c0Variance < StepLengthSettings.DEFAULT_C0_VARIANCE)
            }
        }
    }

    @Test
    fun addFix_noisyFixesForHalfAnHour_doesNotDriftUpwards() {
        // the length of the displacement between fixes gave 1.17 m after 30 minutes
        for (turn in doubleArrayOf(0.0, 0.05)) {
            for (settings in listOf(STEP_LENGTH, BOTH)) {
                val mean = (1L..RUNS).map { seed ->
                    val walk = Walk(settings, turnPerStep = turn, seed = seed)
                    walk.run(fixes = 600, sigma = 4.0)
                    walk.model.c0
                }.average()

                assertEquals("turn $turn", TRUE_C0, mean, 0.02)
            }
        }
    }

    @Test
    fun addFix_noisyFixes_errorMatchesTheVariance() {
        var boresightNees = 0.0
        var c0Nees = 0.0
        for (seed in 1L..RUNS) {
            val walk = Walk(BOTH, boresight = 0.6, turnPerStep = 0.05, seed = seed)
            walk.run(fixes = 100, sigma = 4.0)
            val angle = PedestrianCalibrator.wrap(walk.calibrator.boresight - 0.6)
            boresightNees += angle * angle / walk.calibrator.boresightVariance / RUNS
            val error = walk.model.c0 - TRUE_C0
            c0Nees += error * error / walk.model.c0Variance / RUNS
        }

        assertTrue("boresight $boresightNees", boresightNees in 0.4..1.8)
        assertTrue("c0 $c0Nees", c0Nees in 0.4..1.8)
    }

    @Test
    fun addFix_unknownBoresight_leavesStepLength() {
        val settings = PedestrianSettings(
            estimateStepLength = true, estimateBoresight = true,
            boresight = BoresightSettings(maximumStandardDeviation = 1e-6)
        )
        val walk = Walk(settings)

        walk.run(fixes = 30, sigma = 1.0)

        assertFalse(walk.calibrator.isBoresightUsable)
        assertEquals(StepLengthSettings.DEFAULT_C0, walk.model.c0, 0.0)
    }

    @Test
    fun addFix_outlier_isIgnored() {
        val walk = Walk(BOTH)
        walk.run(fixes = 30, sigma = 0.1)
        val c0 = walk.model.c0

        assertFalse(walk.calibrator.addFix(walk.north + 30.0, walk.east, 0.01, walk.timeNs))

        assertEquals(1, walk.calibrator.rejectedCount)
        assertEquals(c0, walk.model.c0, 0.0)
    }

    @Test
    fun addFix_afterAJumpOfTheFixes_startsANewOrigin() {
        val walk = Walk(BOTH)
        walk.run(fixes = 30, sigma = 0.1)
        walk.north += 100.0

        walk.run(fixes = 30, sigma = 0.1)

        assertEquals(
            PedestrianCalibrator.MAXIMUM_REJECTED_FIXES, walk.calibrator.rejectedCount
        )
        assertEquals(TRUE_C0, walk.model.c0, 0.02)
    }

    @Test
    fun interrupt_afterMotionWithoutSteps_keepsTheEstimateRight() {
        val walk = Walk(STEP_LENGTH)
        repeat(20) {
            walk.run(fixes = 5, sigma = 0.5)
            // three steps that are detected but not used
            walk.north += 3.0 * (TRUE_C0 + REST)
            walk.calibrator.interrupt()
        }

        assertEquals(TRUE_C0, walk.model.c0, 0.02)
    }

    @Test
    fun addFix_whenTheWayOfHoldingChanges_followsIt() {
        val walk = Walk(BOTH)
        walk.run(fixes = 200, sigma = 1.0)
        assertEquals(0.0, walk.calibrator.boresight, 0.1)

        walk.boresight = PI / 2.0
        walk.run(fixes = 600, sigma = 1.0)

        assertEquals(PI / 2.0, walk.calibrator.boresight, 0.1)
    }

    @Test
    fun addFix_invalid_isIgnored() {
        val calibrator = Walk(BOTH).calibrator

        assertFalse(calibrator.addFix(Double.NaN, 0.0, 1.0, 0L))
        assertFalse(calibrator.addFix(0.0, Double.POSITIVE_INFINITY, 1.0, 0L))
        assertFalse(calibrator.addFix(0.0, 0.0, 0.0, 0L))
        assertFalse(calibrator.addFix(0.0, 0.0, Double.NaN, 0L))
        assertEquals(0, calibrator.acceptedCount)
    }

    @Test
    fun addFix_absurdFixes_keepStepLengthInRange() {
        val settings = PedestrianSettings(
            stepLength = StepLengthSettings(c0Variance = 100.0), estimateStepLength = true
        )
        val walk = Walk(settings, trueC0 = 5.0)

        walk.run(fixes = 30, sigma = 0.1)

        assertEquals(PedestrianCalibrator.MAXIMUM_C0, walk.model.c0, 0.0)
    }

    @Test
    fun reset_returnsToTheSettings() {
        val walk = Walk(BOTH, boresight = 0.5)
        walk.run(fixes = 30, sigma = 0.1)
        assertTrue(walk.calibrator.acceptedCount > 0)

        walk.calibrator.reset()

        assertEquals(0, walk.calibrator.acceptedCount)
        assertEquals(0.0, walk.calibrator.boresight, 0.0)
        assertEquals(PI, sqrt(walk.calibrator.boresightVariance), 1e-12)
        assertEquals(StepLengthSettings.DEFAULT_C0, walk.model.c0, 0.0)
    }

    @Test
    fun transform_identity_keepsEverything() {
        val reference = Walk(BOTH, boresight = 0.5, turnPerStep = 0.05)
        val walk = Walk(BOTH, boresight = 0.5, turnPerStep = 0.05)
        reference.run(fixes = 30, sigma = 1.0)
        walk.run(fixes = 30, sigma = 1.0)

        walk.calibrator.transform(tilt(0.0, 0.0), DoubleArray(3))
        reference.run(fixes = 1, sigma = 1.0)
        walk.run(fixes = 1, sigma = 1.0)

        assertEquals(reference.model.c0, walk.model.c0, 0.0)
        assertEquals(reference.calibrator.boresight, walk.calibrator.boresight, 0.0)
    }

    @Test
    fun transform_nextEstimatesEqualThoseOfTheUntransformedRunWithTransformedFixes() {
        // a move of 1.1 km tilts the frame by 1.76e-4 rad, whose second order is 1.6e-8
        assertSameEstimatesAfterTransform(down = 0.0, tolerance = 1e-6)
    }

    @Test
    fun transform_fixesAtAnotherHeight_differNegligibly() {
        // the height is not stored: fixes 50 m below the origin are off by 9 mm, against 1 m of noise
        assertSameEstimatesAfterTransform(down = 50.0, tolerance = 1e-3)
    }

    @Test
    fun wrap_isWithinPi() {
        assertEquals(PI, PedestrianCalibrator.wrap(-PI), 1e-12)
        assertEquals(0.5, PedestrianCalibrator.wrap(0.5 + 4.0 * PI), 1e-9)
    }

    /**
     * Runs two equal walks, moves the frame of one of them, and checks that both give the same
     * estimates with the following fixes.
     *
     * @param down down position of the fixes in the old frame, in meters.
     * @param tolerance largest difference of the estimates.
     */
    private fun assertSameEstimatesAfterTransform(down: Double, tolerance: Double) {
        val rotation = tilt(1.76e-4, 0.7)
        val translation = doubleArrayOf(-900.0, -650.0, 0.1)
        val reference = Walk(BOTH, boresight = 0.6, turnPerStep = 0.05)
        val walk = Walk(BOTH, boresight = 0.6, turnPerStep = 0.05)
        reference.run(fixes = 20, sigma = 1.0)
        walk.run(fixes = 20, sigma = 1.0)

        walk.calibrator.transform(rotation, translation)
        walk.frame = { north, east ->
            doubleArrayOf(
                rotation[0] * north + rotation[1] * east + rotation[2] * down + translation[0],
                rotation[3] * north + rotation[4] * east + rotation[5] * down + translation[1]
            )
        }

        repeat(10) {
            reference.run(fixes = 1, sigma = 1.0)
            walk.run(fixes = 1, sigma = 1.0)

            assertEquals(reference.model.c0, walk.model.c0, tolerance)
            assertEquals(reference.model.c0Variance, walk.model.c0Variance, tolerance)
            assertEquals(
                reference.calibrator.boresight, walk.calibrator.boresight, tolerance
            )
            assertEquals(
                reference.calibrator.boresightVariance, walk.calibrator.boresightVariance,
                tolerance
            )
        }
        // fixes in the new frame would be 1.1 km outliers without the transform
        assertEquals(30, walk.calibrator.acceptedCount)
        assertEquals(0, walk.calibrator.rejectedCount)
    }

    /**
     * Rotation by a small angle about a horizontal axis, so without rotation about down.
     *
     * @param angle angle of the tilt, in rad.
     * @param direction azimuth of the horizontal axis, in rad.
     * @return row-major 3x3 rotation matrix.
     */
    private fun tilt(angle: Double, direction: Double): DoubleArray {
        val x = cos(direction)
        val y = sin(direction)
        val c = cos(angle)
        val s = sin(angle)
        return doubleArrayOf(
            c + (1.0 - c) * x * x, (1.0 - c) * x * y, s * y,
            (1.0 - c) * x * y, c + (1.0 - c) * y * y, -s * x,
            -s * y, s * x, c
        )
    }

    /** A person who walks with a constant step and a boresight, and the calibrator that sees it. */
    private class Walk(
        settings: PedestrianSettings,
        var boresight: Double = 0.0,
        private val turnPerStep: Double = 0.0,
        private val trueC0: Double = TRUE_C0,
        seed: Long = 1L
    ) {
        val model = StepLengthModel().also { it.settings = settings.stepLength }
        val calibrator = PedestrianCalibrator(settings, model)
        var north = 5.0
        var east = -3.0
        var timeNs = 0L
        /** Local frame in which the fixes are given: north and east of a position. */
        var frame: (Double, Double) -> DoubleArray = { n, e -> doubleArrayOf(n, e) }
        private var heading = 0.4
        private val random = Random(seed * 7919L)

        fun run(fixes: Int, sigma: Double) {
            repeat(fixes) {
                repeat(6) {
                    heading += turnPerStep
                    calibrator.addStep(model.c0 + REST, cos(heading), sin(heading))
                    north += (trueC0 + REST) * cos(heading + boresight)
                    east += (trueC0 + REST) * sin(heading + boresight)
                }
                timeNs += 3_000_000_000L
                val fix = frame(
                    north + sigma * random.nextGaussian(), east + sigma * random.nextGaussian()
                )
                calibrator.addFix(fix[0], fix[1], sigma * sigma, timeNs)
            }
        }
    }

    private companion object {
        const val TRUE_C0 = 0.64
        const val REST = 0.1
        const val RUNS = 40L
        val STEP_LENGTH = PedestrianSettings(estimateStepLength = true)
        val BOTH = PedestrianSettings(estimateStepLength = true, estimateBoresight = true)
    }
}
