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

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Fill
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import java.util.Locale
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Point of the map frame, in meters.
 *
 * @property x map x.
 * @property y map y.
 */
data class MapPoint(val x: Double, val y: Double)

/**
 * What [FloorPlanCanvas] has to show besides the drawing.
 */
enum class FloorPlanStatus {
    /** There is no floor plan: only the estimates, if any, are drawn. */
    NO_PLAN,

    /** The run started but no Wi-Fi range has been received yet. */
    NO_SIGNAL,

    /** The plan is drawn together with the estimates available. */
    SHOWING
}

/**
 * Bounding box of what the floor plan canvas draws, in meters.
 *
 * @property minX smallest map x.
 * @property minY smallest map y.
 * @property maxX largest map x.
 * @property maxY largest map y.
 */
data class FloorPlanBounds(
    val minX: Double,
    val minY: Double,
    val maxX: Double,
    val maxY: Double
)

/**
 * Covariance ellipse of a 2D estimate, in the map frame.
 *
 * @property semiMajor semi major axis in meters (at the confidence level of its construction).
 * @property semiMinor semi minor axis in meters.
 * @property angleRad angle of the major axis from the map x axis towards the map y axis, in
 * radians.
 */
data class CovarianceEllipse(
    val semiMajor: Double,
    val semiMinor: Double,
    val angleRad: Double
)

/**
 * Affine transform from the map frame, in meters, to the canvas, in pixels. The scale is the same
 * on both axes (a meter has the same length along x and along y) and the content is centred.
 *
 * The map y axis grows upwards in a right handed map (`yDown` false) while the canvas y axis grows
 * downwards, so [flipY] must be true in that case: `canvasY = offsetY + (maxY - y) * scale`.
 * Without the flip the map is drawn as is, which is what a map with `yDown` true needs.
 *
 * @property scale pixels per meter.
 * @property flipY true to draw the map y axis upwards.
 * @property minX smallest map x of the centred content box, in meters.
 * @property minY smallest map y of the centred content box, in meters.
 * @property maxY largest map y of the centred content box, in meters.
 * @property offsetX canvas x in pixels at which the content box starts.
 * @property offsetY canvas y in pixels at which the content box starts.
 */
class FloorPlanTransform private constructor(
    val scale: Double,
    val flipY: Boolean,
    private val minX: Double,
    private val minY: Double,
    private val maxY: Double,
    private val offsetX: Double,
    private val offsetY: Double
) {

    /**
     * Converts a map x to a canvas x.
     *
     * @param x map x in meters.
     * @return canvas x in pixels.
     */
    fun canvasX(x: Double): Float = (offsetX + (x - minX) * scale).toFloat()

    /**
     * Converts a map y to a canvas y.
     *
     * @param y map y in meters.
     * @return canvas y in pixels.
     */
    fun canvasY(y: Double): Float =
        (offsetY + (if (flipY) maxY - y else y - minY) * scale).toFloat()

    /**
     * Converts a map point to a canvas offset.
     *
     * @param x map x in meters.
     * @param y map y in meters.
     * @return canvas position in pixels.
     */
    fun offset(x: Double, y: Double): Offset = Offset(canvasX(x), canvasY(y))

    companion object {
        /** Smallest span, in meters, a bounding box is given so a single point can be scaled. */
        const val MIN_SPAN_METERS = 1.0

        /**
         * Fits a bounding box in a canvas keeping the aspect ratio.
         *
         * @param bounds box to show, in meters.
         * @param widthPx canvas width in pixels.
         * @param heightPx canvas height in pixels.
         * @param paddingPx margin kept free on every side, in pixels.
         * @param flipY true to draw the map y axis upwards.
         * @return transform that maps the box inside the canvas.
         */
        fun fit(
            bounds: FloorPlanBounds,
            widthPx: Float,
            heightPx: Float,
            paddingPx: Float,
            flipY: Boolean
        ): FloorPlanTransform {
            val spanX = max(bounds.maxX - bounds.minX, MIN_SPAN_METERS)
            val spanY = max(bounds.maxY - bounds.minY, MIN_SPAN_METERS)
            val availableX = max(widthPx - 2.0 * paddingPx, 1.0)
            val availableY = max(heightPx - 2.0 * paddingPx, 1.0)
            val scale = min(availableX / spanX, availableY / spanY)
            val centreX = (bounds.minX + bounds.maxX) / 2.0
            val centreY = (bounds.minY + bounds.maxY) / 2.0
            val minX = centreX - spanX / 2.0
            val minY = centreY - spanY / 2.0
            return FloorPlanTransform(
                scale, flipY, minX, minY, minY + spanY,
                paddingPx + (availableX - spanX * scale) / 2.0,
                paddingPx + (availableY - spanY * scale) / 2.0
            )
        }

        /**
         * Computes the box that holds the plan, the estimates and the trail.
         *
         * @param plan floor plan, or `null`.
         * @param estimates estimates to include; those that are not available are ignored.
         * @param trail trail to include.
         * @return the box, or `null` if there is nothing to draw.
         */
        fun bounds(
            plan: FusedFloorPlan?,
            estimates: List<MapEstimate>,
            trail: List<MapPoint>
        ): FloorPlanBounds? {
            var minX = Double.POSITIVE_INFINITY
            var minY = Double.POSITIVE_INFINITY
            var maxX = Double.NEGATIVE_INFINITY
            var maxY = Double.NEGATIVE_INFINITY
            fun include(x: Double, y: Double) {
                if (x.isFinite() && y.isFinite()) {
                    minX = min(minX, x)
                    minY = min(minY, y)
                    maxX = max(maxX, x)
                    maxY = max(maxY, y)
                }
            }
            plan?.accessPoints?.forEach { include(it.x, it.y) }
            plan?.checkpoints?.forEach { include(it.x, it.y) }
            estimates.forEach { include(it.x, it.y) }
            trail.forEach { include(it.x, it.y) }
            return if (minX <= maxX) FloorPlanBounds(minX, minY, maxX, maxY) else null
        }
    }
}

/**
 * Bounded list of the positions of a trail. It keeps the most recent points: a point closer than
 * [minStepMeters] to the last one is not added, and when [capacity] is exceeded the oldest points
 * are dropped. The list handed to [FloorPlanCanvas] is an immutable copy ([snapshot]).
 *
 * @property capacity maximum number of points kept.
 * @property minStepMeters smallest distance between consecutive points.
 * @throws IllegalArgumentException if the capacity is not positive or the step is negative.
 */
class PositionTrail(val capacity: Int = DEFAULT_CAPACITY, val minStepMeters: Double = DEFAULT_MIN_STEP_METERS) {

    /** Points kept, oldest first. */
    private val points = ArrayDeque<MapPoint>()

    init {
        require(capacity > 0) { "capacity must be positive" }
        require(minStepMeters >= 0.0) { "minStepMeters must not be negative" }
    }

    /**
     * Number of points kept.
     */
    val size: Int
        get() = points.size

    /**
     * Adds a point if it is finite and far enough from the last one.
     *
     * @param x map x in meters.
     * @param y map y in meters.
     * @return `true` if the point was added.
     */
    fun add(x: Double, y: Double): Boolean {
        if (!x.isFinite() || !y.isFinite()) {
            return false
        }
        val last = points.lastOrNull()
        if (last != null) {
            val dx = x - last.x
            val dy = y - last.y
            if (sqrt(dx * dx + dy * dy) < minStepMeters) {
                return false
            }
        }
        points.addLast(MapPoint(x, y))
        while (points.size > capacity) {
            points.removeFirst()
        }
        return true
    }

    /**
     * Removes every point.
     */
    fun clear() = points.clear()

    /**
     * Copies the points, oldest first.
     *
     * @return immutable copy.
     */
    fun snapshot(): List<MapPoint> = points.toList()

    companion object {
        /** Default number of points kept. */
        const val DEFAULT_CAPACITY = 600

        /** Default smallest distance between consecutive points, in meters. */
        const val DEFAULT_MIN_STEP_METERS = 0.05
    }
}

/**
 * Chi square quantile of 95 % with two degrees of freedom: the squared radius of the region of a
 * 2D Gaussian that holds 95 % of the probability.
 */
const val CHI_SQUARE_95_TWO_DOF = 5.991464547107979

/**
 * Computes the ellipse of a 2×2 covariance from its eigen decomposition. For
 * `[[xx, xy], [xy, yy]]` the eigenvalues are `m ± sqrt(d² + xy²)` with `m = (xx + yy) / 2` and
 * `d = (xx - yy) / 2`, and the major axis is at `atan2(2 xy, xx - yy) / 2`. The semi axes are
 * `sqrt(chiSquare · λ)`.
 *
 * @param xx variance of x in m².
 * @param xy covariance of x and y in m².
 * @param yy variance of y in m².
 * @param chiSquare squared radius that sets the confidence level, by default 95 %.
 * @return the ellipse, or `null` if a term is not finite or the covariance is not positive
 * semidefinite (a negative eigenvalue beyond rounding).
 */
fun covarianceEllipse(
    xx: Double,
    xy: Double,
    yy: Double,
    chiSquare: Double = CHI_SQUARE_95_TWO_DOF
): CovarianceEllipse? {
    if (!xx.isFinite() || !xy.isFinite() || !yy.isFinite() || !(chiSquare > 0.0)) {
        return null
    }
    val mean = (xx + yy) / 2.0
    val half = (xx - yy) / 2.0
    val radius = sqrt(half * half + xy * xy)
    val largest = mean + radius
    val smallest = mean - radius
    if (smallest < -ELLIPSE_TOLERANCE * max(largest, Double.MIN_VALUE)) {
        return null
    }
    return CovarianceEllipse(
        sqrt(chiSquare * max(largest, 0.0)),
        sqrt(chiSquare * max(smallest, 0.0)),
        0.5 * atan2(2.0 * xy, xx - yy)
    )
}

/**
 * Samples the outline of an ellipse in the map frame.
 *
 * @param centreX map x of the centre.
 * @param centreY map y of the centre.
 * @param ellipse ellipse to sample.
 * @param count number of points, at least 3.
 * @return `count` points `(x, y)` in meters, going counter-clockwise in a right handed map.
 */
fun ellipseOutline(
    centreX: Double,
    centreY: Double,
    ellipse: CovarianceEllipse,
    count: Int = ELLIPSE_POINTS
): List<MapPoint> {
    require(count >= 3) { "count must be at least 3" }
    val cosA = cos(ellipse.angleRad)
    val sinA = sin(ellipse.angleRad)
    return List(count) { i ->
        val t = 2.0 * Math.PI * i / count
        val u = ellipse.semiMajor * cos(t)
        val v = ellipse.semiMinor * sin(t)
        MapPoint(centreX + u * cosA - v * sinA, centreY + u * sinA + v * cosA)
    }
}

/**
 * Decides what the canvas has to say besides the drawing.
 *
 * @param plan floor plan, or `null`.
 * @param state state of the run.
 * @return the status.
 */
fun floorPlanStatus(plan: FusedFloorPlan?, state: FusedLocationUiState): FloorPlanStatus = when {
    plan == null -> FloorPlanStatus.NO_PLAN
    state.running && state.rangeCount == 0L -> FloorPlanStatus.NO_SIGNAL
    else -> FloorPlanStatus.SHOWING
}

/**
 * Builds the text read by accessibility services for the canvas.
 *
 * @param plan floor plan, or `null`.
 * @param state state of the run.
 * @return a sentence with the number of access points and the positions available.
 */
fun floorPlanDescription(plan: FusedFloorPlan?, state: FusedLocationUiState): String {
    val builder = StringBuilder("Floor plan")
    if (plan == null) {
        builder.append(": not loaded")
    } else {
        builder.append(": ${plan.accessPoints.size} access points, ${plan.checkpoints.size} checkpoints")
    }
    if (state.fused.isAvailable) {
        builder.append(String.format(Locale.US, ", fused position %.1f, %.1f m", state.fused.x, state.fused.y))
    }
    if (state.wifi.isAvailable) {
        builder.append(String.format(Locale.US, ", Wi-Fi position %.1f, %.1f m", state.wifi.x, state.wifi.y))
    }
    return builder.toString()
}

/**
 * Draws the floor plan, the estimates and the trail on a Compose canvas: access points (triangles),
 * surveyed checkpoints (squares, filled once marked), the Wi-Fi only position with its 95 % ellipse,
 * the fused position with its 95 % ellipse and heading arrow, and the trail of the fused position.
 * The map is scaled to fit and centred; a map with the y axis up is flipped so up is up.
 *
 * It is stateless: everything is given by the arguments. Without plan it draws what is available
 * and says so; while running without ranges it says that it waits for them.
 *
 * @param plan floor plan, or `null`.
 * @param state state of the run.
 * @param trail trail of the fused position, oldest first.
 * @param markedCheckpointIds identifiers of the checkpoints already marked.
 * @param modifier modifier of the canvas container.
 */
@Composable
fun FloorPlanCanvas(
    plan: FusedFloorPlan?,
    state: FusedLocationUiState,
    trail: List<MapPoint>,
    markedCheckpointIds: Set<String>,
    modifier: Modifier = Modifier
) {
    val status = floorPlanStatus(plan, state)
    val colors = MaterialTheme.colorScheme
    val palette = FloorPlanPalette(
        grid = colors.outlineVariant,
        accessPoint = colors.secondary,
        checkpoint = colors.onSurface,
        wifi = colors.tertiary,
        fused = colors.primary,
        trail = colors.primary.copy(alpha = TRAIL_ALPHA)
    )
    val description = floorPlanDescription(plan, state)
    Box(
        modifier = modifier.semantics { contentDescription = description },
        contentAlignment = Alignment.Center
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            drawFloorPlan(plan, state, trail, markedCheckpointIds, palette)
        }
        when (status) {
            FloorPlanStatus.NO_PLAN -> Text(
                text = "No floor plan loaded",
                style = MaterialTheme.typography.bodyMedium,
                modifier = Modifier.padding(16.dp)
            )
            FloorPlanStatus.NO_SIGNAL -> Text(
                text = if (plan != null && !hasRealAccessPoints(plan)) {
                    "Example plan: no range can be received"
                } else {
                    "Waiting for Wi-Fi ranges"
                },
                style = MaterialTheme.typography.bodyMedium,
                modifier = Modifier
                    .align(Alignment.BottomCenter)
                    .padding(8.dp)
            )
            FloorPlanStatus.SHOWING -> Unit
        }
    }
}

/**
 * Colors used to draw the canvas.
 *
 * @property grid color of the border.
 * @property accessPoint color of the access points.
 * @property checkpoint color of the checkpoints.
 * @property wifi color of the Wi-Fi only estimate.
 * @property fused color of the fused estimate and its heading.
 * @property trail color of the trail.
 */
private class FloorPlanPalette(
    val grid: Color,
    val accessPoint: Color,
    val checkpoint: Color,
    val wifi: Color,
    val fused: Color,
    val trail: Color
)

/**
 * Draws the plan, the trail and the estimates, scaled to fit the canvas.
 *
 * @param plan floor plan, or `null`.
 * @param state state of the run.
 * @param trail trail of the fused position.
 * @param marked identifiers of the checkpoints already marked.
 * @param palette colors to draw with.
 */
private fun DrawScope.drawFloorPlan(
    plan: FusedFloorPlan?,
    state: FusedLocationUiState,
    trail: List<MapPoint>,
    marked: Set<String>,
    palette: FloorPlanPalette
) {
    val bounds = FloorPlanTransform.bounds(plan, listOf(state.wifi, state.fused), trail)
    drawRect(palette.grid, style = Stroke(width = 1.dp.toPx()))
    if (bounds == null) {
        return
    }
    val flipY = plan?.mapFrame?.yDown?.not() ?: true
    val transform = FloorPlanTransform.fit(bounds, size.width, size.height, PADDING_DP.dp.toPx(), flipY)
    val marker = MARKER_DP.dp.toPx()

    plan?.checkpoints?.forEach {
        val centre = transform.offset(it.x, it.y)
        val topLeft = Offset(centre.x - marker / 2f, centre.y - marker / 2f)
        val boxSize = androidx.compose.ui.geometry.Size(marker, marker)
        if (it.id in marked) {
            drawRect(palette.checkpoint, topLeft, boxSize, style = Fill)
        } else {
            drawRect(palette.checkpoint, topLeft, boxSize, style = Stroke(width = 1.5.dp.toPx()))
        }
    }
    plan?.accessPoints?.forEach {
        val c = transform.offset(it.x, it.y)
        val path = Path().apply {
            moveTo(c.x, c.y - marker / 2f)
            lineTo(c.x + marker / 2f, c.y + marker / 2f)
            lineTo(c.x - marker / 2f, c.y + marker / 2f)
            close()
        }
        drawPath(path, palette.accessPoint, style = Fill)
    }
    if (trail.size > 1) {
        val path = Path()
        trail.forEachIndexed { i, p ->
            val c = transform.offset(p.x, p.y)
            if (i == 0) path.moveTo(c.x, c.y) else path.lineTo(c.x, c.y)
        }
        drawPath(path, palette.trail, style = Stroke(width = 2.dp.toPx()))
    }
    drawEstimate(state.wifi, transform, palette.wifi, marker / 2f)
    drawEstimate(state.fused, transform, palette.fused, marker / 2f)
    drawHeading(state, transform, palette.fused, marker)
}

/**
 * Draws the 95 % ellipse and the center of an estimate, if it is available.
 *
 * @param estimate estimate to draw.
 * @param transform map to canvas transform.
 * @param color color of the estimate.
 * @param radius radius of the center marker in pixels.
 */
private fun DrawScope.drawEstimate(
    estimate: MapEstimate,
    transform: FloorPlanTransform,
    color: Color,
    radius: Float
) {
    if (!estimate.isAvailable) {
        return
    }
    val ellipse = covarianceEllipse(estimate.covarianceXx, estimate.covarianceXy, estimate.covarianceYy)
    if (ellipse != null) {
        val path = Path()
        ellipseOutline(estimate.x, estimate.y, ellipse).forEachIndexed { i, p ->
            val c = transform.offset(p.x, p.y)
            if (i == 0) path.moveTo(c.x, c.y) else path.lineTo(c.x, c.y)
        }
        path.close()
        drawPath(path, color.copy(alpha = ELLIPSE_FILL_ALPHA), style = Fill)
        drawPath(path, color, style = Stroke(width = 1.dp.toPx()))
    }
    drawCircle(color, radius, transform.offset(estimate.x, estimate.y))
}

/**
 * Draws the heading of the fused estimate as an arrow, if it is available.
 *
 * @param state state of the run.
 * @param transform map to canvas transform, which tells whether the y axis is flipped.
 * @param color color of the arrow.
 * @param marker size of the markers in pixels, which the arrow is proportional to.
 */
private fun DrawScope.drawHeading(
    state: FusedLocationUiState,
    transform: FloorPlanTransform,
    color: Color,
    marker: Float
) {
    if (!state.fused.isAvailable || !state.headingRad.isFinite()) {
        return
    }
    val start = transform.offset(state.fused.x, state.fused.y)
    // direction in the canvas: the map y axis is flipped when it is drawn upwards
    val dx = cos(state.headingRad).toFloat()
    val dy = (if (transform.flipY) -sin(state.headingRad) else sin(state.headingRad)).toFloat()
    val length = marker * ARROW_LENGTH_FACTOR
    val end = Offset(start.x + dx * length, start.y + dy * length)
    val stroke = Stroke(width = 2.dp.toPx())
    val path = Path().apply {
        moveTo(start.x, start.y)
        lineTo(end.x, end.y)
        // head: two short segments at +-150 degrees from the direction
        for (sign in listOf(-1f, 1f)) {
            val a = (ARROW_HEAD_ANGLE * sign).toDouble()
            val hx = (dx * cos(a) - dy * sin(a)).toFloat()
            val hy = (dx * sin(a) + dy * cos(a)).toFloat()
            moveTo(end.x, end.y)
            lineTo(end.x + hx * marker, end.y + hy * marker)
        }
    }
    drawPath(path, color, style = stroke)
}

/** Relative negative eigenvalue accepted as rounding. */
private const val ELLIPSE_TOLERANCE = 1e-9
/** Number of points of an ellipse outline. */
private const val ELLIPSE_POINTS = 48
/** Margin of the drawing, in dp. */
private const val PADDING_DP = 24
/** Size of the markers, in dp. */
private const val MARKER_DP = 12
/** Opacity of the trail. */
private const val TRAIL_ALPHA = 0.5f
/** Opacity of the fill of the ellipses. */
private const val ELLIPSE_FILL_ALPHA = 0.15f
/** Length of the heading arrow in marker sizes. */
private const val ARROW_LENGTH_FACTOR = 3f
/** Angle of the head segments of the heading arrow from its direction, in radians. */
private const val ARROW_HEAD_ANGLE = (5.0 * Math.PI / 6.0).toFloat()
