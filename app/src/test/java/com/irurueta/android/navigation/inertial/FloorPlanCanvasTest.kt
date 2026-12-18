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

package com.irurueta.android.navigation.inertial

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of the maths of [FloorPlanCanvas]: the map to canvas transform, the covariance ellipse, the
 * ellipse outline, the trail and the texts. The drawing itself is checked by the screenshot tests.
 */
class FloorPlanCanvasTest {

    @Test
    fun fit_withFlip_putsMapOriginAtTheBottomLeft() {
        val bounds = FloorPlanBounds(0.0, 0.0, 20.0, 10.0)

        val t = FloorPlanTransform.fit(bounds, 240f, 140f, 20f, flipY = true)

        assertEquals(10.0, t.scale, 1e-9)
        assertEquals(20f, t.canvasX(0.0), 1e-4f)
        assertEquals(220f, t.canvasX(20.0), 1e-4f)
        // y up: the larger y is nearer the top
        assertEquals(120f, t.canvasY(0.0), 1e-4f)
        assertEquals(20f, t.canvasY(10.0), 1e-4f)
    }

    @Test
    fun fit_withoutFlip_drawsTheMapAsIs() {
        val bounds = FloorPlanBounds(0.0, 0.0, 20.0, 10.0)

        val t = FloorPlanTransform.fit(bounds, 240f, 140f, 20f, flipY = false)

        assertEquals(20f, t.canvasY(0.0), 1e-4f)
        assertEquals(120f, t.canvasY(10.0), 1e-4f)
    }

    @Test
    fun fit_keepsAspectRatioAndCentresTheContent() {
        val bounds = FloorPlanBounds(0.0, 0.0, 10.0, 10.0)

        val t = FloorPlanTransform.fit(bounds, 300f, 120f, 10f, flipY = true)

        // limited by the height: 100 px for 10 m
        assertEquals(10.0, t.scale, 1e-9)
        val left = t.canvasX(0.0)
        val right = t.canvasX(10.0)
        assertEquals(100f, right - left, 1e-3f)
        assertEquals(150f, (left + right) / 2f, 1e-3f)
        assertEquals(t.canvasY(0.0) - t.canvasY(10.0), right - left, 1e-3f)
    }

    @Test
    fun fit_withASinglePoint_doesNotDivideByZero() {
        val t = FloorPlanTransform.fit(FloorPlanBounds(3.0, 4.0, 3.0, 4.0), 100f, 100f, 10f, true)

        assertTrue(t.scale.isFinite() && t.scale > 0.0)
        assertEquals(50f, t.canvasX(3.0), 1e-3f)
        assertEquals(50f, t.canvasY(4.0), 1e-3f)
    }

    @Test
    fun offset_matchesTheCoordinates() {
        val t = FloorPlanTransform.fit(FloorPlanBounds(0.0, 0.0, 4.0, 4.0), 100f, 100f, 0f, true)

        val o = t.offset(1.0, 3.0)

        assertEquals(t.canvasX(1.0), o.x, 0f)
        assertEquals(t.canvasY(3.0), o.y, 0f)
    }

    @Test
    fun bounds_includesPlanEstimatesAndTrailAndIgnoresMissingValues() {
        val plan = FusedLocationFixtures.plan(4)

        val b = FloorPlanTransform.bounds(
            plan, listOf(MapEstimate(30.0, -2.0), MapEstimate()), listOf(MapPoint(-5.0, 12.0))
        )

        assertNotNull(b)
        assertEquals(-5.0, b!!.minX, 1e-9)
        assertEquals(30.0, b.maxX, 1e-9)
        assertEquals(-2.0, b.minY, 1e-9)
        assertEquals(12.0, b.maxY, 1e-9)
    }

    @Test
    fun bounds_withNothing_isNull() {
        assertNull(FloorPlanTransform.bounds(null, listOf(MapEstimate()), emptyList()))
    }

    @Test
    fun covarianceEllipse_ofADiagonalCovariance_hasAxesAlignedWithTheMap() {
        val e = covarianceEllipse(4.0, 0.0, 1.0, chiSquare = 1.0)!!

        assertEquals(2.0, e.semiMajor, 1e-12)
        assertEquals(1.0, e.semiMinor, 1e-12)
        assertEquals(0.0, e.angleRad, 1e-12)
    }

    @Test
    fun covarianceEllipse_ofATallCovariance_hasTheMajorAxisAlongY() {
        val e = covarianceEllipse(1.0, 0.0, 4.0, chiSquare = 1.0)!!

        assertEquals(2.0, e.semiMajor, 1e-12)
        assertEquals(1.0, e.semiMinor, 1e-12)
        assertEquals(Math.PI / 2.0, e.angleRad, 1e-12)
    }

    @Test
    fun covarianceEllipse_ofACorrelatedCovariance_isRotated45Degrees() {
        // eigenvalues 3 and 1 along (1, 1) and (1, -1)
        val e = covarianceEllipse(2.0, 1.0, 2.0, chiSquare = 1.0)!!

        assertEquals(sqrt(3.0), e.semiMajor, 1e-12)
        assertEquals(1.0, e.semiMinor, 1e-12)
        assertEquals(Math.PI / 4.0, e.angleRad, 1e-12)
    }

    @Test
    fun covarianceEllipse_withNegativeCorrelation_pointsTheOtherWay() {
        val e = covarianceEllipse(2.0, -1.0, 2.0, chiSquare = 1.0)!!

        assertEquals(-Math.PI / 4.0, e.angleRad, 1e-12)
    }

    @Test
    fun covarianceEllipse_default_uses95PercentOfTwoDegreesOfFreedom() {
        val e = covarianceEllipse(1.0, 0.0, 1.0)!!

        // the 95 % radius of a unit 2D Gaussian is sqrt(5.991) = 2.4477
        assertEquals(2.4477, e.semiMajor, 1e-4)
        assertEquals(e.semiMajor, e.semiMinor, 1e-12)
    }

    @Test
    fun covarianceEllipse_withARoundingNegativeEigenvalue_clampsItToZero() {
        val e = covarianceEllipse(1.0, 1.0, 1.0 - 1e-15, chiSquare = 1.0)!!

        assertEquals(0.0, e.semiMinor, 1e-6)
    }

    @Test
    fun covarianceEllipse_withNotFiniteOrIndefiniteInput_isNull() {
        assertNull(covarianceEllipse(Double.NaN, 0.0, 1.0))
        assertNull(covarianceEllipse(1.0, Double.POSITIVE_INFINITY, 1.0))
        // eigenvalues 3 and -1
        assertNull(covarianceEllipse(1.0, 2.0, 1.0))
        assertNull(covarianceEllipse(1.0, 0.0, 1.0, chiSquare = 0.0))
    }

    @Test
    fun ellipseOutline_pointsLieOnTheEllipseOfTheCovariance() {
        val xx = 2.0
        val xy = 0.7
        val yy = 1.0
        val e = covarianceEllipse(xx, xy, yy)!!

        val points = ellipseOutline(10.0, -3.0, e, 36)

        assertEquals(36, points.size)
        val det = xx * yy - xy * xy
        for (p in points) {
            val dx = p.x - 10.0
            val dy = p.y + 3.0
            // Mahalanobis squared distance equals the chi square of the ellipse
            val d2 = (yy * dx * dx - 2.0 * xy * dx * dy + xx * dy * dy) / det
            assertEquals(CHI_SQUARE_95_TWO_DOF, d2, 1e-9)
        }
    }

    @Test
    fun ellipseOutline_withLessThanThreePoints_throws() {
        val e = CovarianceEllipse(1.0, 1.0, 0.0)
        try {
            ellipseOutline(0.0, 0.0, e, 2)
            fail("expected an exception")
        } catch (ignored: IllegalArgumentException) {
            // expected
        }
    }

    @Test
    fun ellipseOutline_throughTheFlippedTransform_keepsTheOrientation() {
        // an ellipse along +x +y in the map is along +x -y on a canvas drawn with y up
        val e = covarianceEllipse(2.0, 1.0, 2.0)!!
        val t = FloorPlanTransform.fit(FloorPlanBounds(-5.0, -5.0, 5.0, 5.0), 100f, 100f, 0f, true)
        val tip = ellipseOutline(0.0, 0.0, e, 4)[0]

        val o = t.offset(tip.x, tip.y)
        val c = t.offset(0.0, 0.0)

        assertTrue(o.x > c.x)
        assertTrue(o.y < c.y)
        assertEquals(cos(Math.PI / 4.0) * e.semiMajor * t.scale, (o.x - c.x).toDouble(), 1e-3)
        assertEquals(sin(Math.PI / 4.0) * e.semiMajor * t.scale, (c.y - o.y).toDouble(), 1e-3)
    }

    @Test
    fun positionTrail_dropsNearPointsAndTheOldestWhenFull() {
        val trail = PositionTrail(capacity = 3, minStepMeters = 0.5)

        assertTrue(trail.add(0.0, 0.0))
        assertFalse(trail.add(0.1, 0.1))
        assertFalse(trail.add(Double.NaN, 0.0))
        assertTrue(trail.add(1.0, 0.0))
        assertTrue(trail.add(2.0, 0.0))
        assertTrue(trail.add(3.0, 0.0))

        assertEquals(3, trail.size)
        assertEquals(listOf(1.0, 2.0, 3.0), trail.snapshot().map { it.x })
        trail.clear()
        assertEquals(0, trail.size)
    }

    @Test
    fun positionTrail_snapshotIsACopy() {
        val trail = PositionTrail()
        trail.add(1.0, 1.0)

        val snapshot = trail.snapshot()
        trail.add(5.0, 5.0)

        assertEquals(1, snapshot.size)
    }

    @Test
    fun positionTrail_withInvalidArguments_throws() {
        for (build in listOf({ PositionTrail(0) }, { PositionTrail(1, -1.0) })) {
            try {
                build()
                fail("expected an exception")
            } catch (ignored: IllegalArgumentException) {
                // expected
            }
        }
    }

    @Test
    fun floorPlanStatus_coversEveryCase() {
        val plan = FusedLocationFixtures.plan(2)

        assertEquals(FloorPlanStatus.NO_PLAN, floorPlanStatus(null, FusedLocationUiState()))
        assertEquals(FloorPlanStatus.NO_SIGNAL, floorPlanStatus(plan, FusedLocationFixtures.noSignal()))
        assertEquals(FloorPlanStatus.SHOWING, floorPlanStatus(plan, FusedLocationUiState()))
        assertEquals(FloorPlanStatus.SHOWING, floorPlanStatus(plan, FusedLocationFixtures.running()))
    }

    @Test
    fun floorPlanDescription_summarisesPlanAndPositions() {
        val plan = FusedLocationFixtures.plan(4)

        assertEquals("Floor plan: not loaded", floorPlanDescription(null, FusedLocationUiState()))
        assertEquals(
            "Floor plan: 4 access points, 4 checkpoints",
            floorPlanDescription(plan, FusedLocationUiState())
        )
        assertEquals(
            "Floor plan: 4 access points, 4 checkpoints, fused position 10.0, 5.0 m, " +
                "Wi-Fi position 10.5, 5.5 m",
            floorPlanDescription(plan, FusedLocationFixtures.running())
        )
    }
}
