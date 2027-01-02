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

package com.irurueta.android.navigation.inertial.processors.external

import com.irurueta.algebra.Matrix

/**
 * Re-expresses map-frame measurements of one geo-referenced map in another one, for example when
 * the map moves to a new origin. It changes the measurement in place and allocates nothing after
 * construction.
 *
 * **Equations.** With `M₀` and `M₁` the two maps, each the plane tangent to the ellipsoid at its
 * origin ([GeodeticMapConverter]), a point (the position of a fix, or the located point of a
 * range) goes through ECEF, which does not depend on any map:
 * ```
 * r_e = r₀ + R₀ p₀        p₁ = R₁ᵀ (r_e − r₁)
 * ```
 * and a covariance (the `R` of a fix, or `Σ_ap` of a located point) is rotated the same way,
 * `Σ₁ = (R₁ᵀ R₀) Σ₀ (R₁ᵀ R₀)ᵀ`, with `R` the rotation from map to ECEF axes. The point keeps its
 * geodetic position, and the measured range, the standard deviations, the profile, the source and
 * the timestamp do not change. Global fixes need no conversion.
 *
 * **Measurements without height.** A horizontal fix or point says nothing about the height, but
 * the two planes are tilted by about `d / R` (`d` the distance between the origins, `R` the
 * radius of the Earth), so the new `x` and `y` depend slightly on the height taken: about 0.17 mm
 * per meter of height for origins 1.1 km apart. The height given to [set] is used, which should
 * be that of the device in the old map, because a horizontal fix is a position of the device and
 * a horizontal range is measured at its level. The new height is discarded, so the measurement
 * stays horizontal, and only the upper-left 2x2 block of its covariance is rotated and changed
 * (the other elements are not used by a 2D measurement and may hold any value).
 *
 * The instance has scratch values and is **not thread safe**.
 */
internal class MapMeasurementConverter : PendingMeasurementTransform {

    /**
     * Converter of the map the measurements are expressed in.
     */
    private var from: GeodeticMapConverter? = null

    /**
     * Converter of the map the measurements are converted to.
     */
    private var to: GeodeticMapConverter? = null

    /**
     * Height, in the old map, at which a measurement without height is converted, in meters.
     */
    private var horizontalHeight = 0.0

    /**
     * Scratch coordinates: ECEF and then map coordinates of the point being converted.
     */
    private val point = DoubleArray(COMPONENTS)

    /**
     * Scratch covariance for the horizontal block of a measurement without height.
     */
    private val horizontalCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Sets the maps of the next conversions. It must be called before [transform].
     *
     * @param from converter of the map the measurements are expressed in.
     * @param to converter of the map they are converted to.
     * @param horizontalHeightMeters height in the old map, in meters, used to convert the
     * measurements without height (that of the device); 0, the floor, if it is not finite.
     * @return this instance.
     */
    fun set(
        from: GeodeticMapConverter,
        to: GeodeticMapConverter,
        horizontalHeightMeters: Double
    ): MapMeasurementConverter {
        this.from = from
        this.to = to
        horizontalHeight = if (horizontalHeightMeters.isFinite()) horizontalHeightMeters else 0.0
        return this
    }

    /**
     * Converts a measurement from the old map to the new one, in place.
     *
     * @param measurement a [PositionFixMeasurement] or a [RangeMeasurement]; any other
     * measurement (a global fix) is left as it is.
     * @throws IllegalStateException if [set] has not been called and the measurement is a map one.
     */
    override fun transform(measurement: ExternalMeasurement) {
        if (measurement is PositionFixMeasurement) {
            val is2D = measurement.is2D
            val height = if (is2D) horizontalHeight else measurement.height
            convertPoint(measurement.x, measurement.y, height)
            measurement.setMapCoordinates(point[0], point[1], if (is2D) Double.NaN else point[2])
            convertCovariance(measurement.covariance, is2D)
        } else if (measurement is RangeMeasurement) {
            val is2D = measurement.is2D
            val height = if (is2D) horizontalHeight else measurement.height
            convertPoint(measurement.x, measurement.y, height)
            measurement.setMapCoordinates(point[0], point[1], if (is2D) Double.NaN else point[2])
            convertCovariance(measurement.pointCovariance, is2D)
        }
    }

    /**
     * Converts a point of the old map into [point], in coordinates of the new map.
     *
     * @param x first coordinate in the old map, in meters.
     * @param y second coordinate in the old map, in meters.
     * @param height height in the old map, in meters.
     */
    private fun convertPoint(x: Double, y: Double, height: Double) {
        checkNotNull(from) { MAPS_NOT_SET }.mapToEcef(x, y, height, point)
        checkNotNull(to) { MAPS_NOT_SET }.ecefToMap(point[0], point[1], point[2], point)
    }

    /**
     * Rotates a covariance from the axes of the old map to those of the new one, in place.
     *
     * @param covariance 3x3 covariance in `(x, y, height)`.
     * @param is2D true to rotate and change only the horizontal block.
     */
    private fun convertCovariance(covariance: Matrix, is2D: Boolean) {
        val oldMap = checkNotNull(from) { MAPS_NOT_SET }
        val newMap = checkNotNull(to) { MAPS_NOT_SET }
        val work = if (is2D) horizontalCovariance else covariance
        if (is2D) {
            work.initialize(0.0)
            copyHorizontal(covariance, work)
        }
        oldMap.rotateCovarianceMapToEcef(work, work)
        newMap.rotateCovarianceEcefToMap(work, work)
        if (is2D) {
            copyHorizontal(work, covariance)
        }
    }

    /**
     * Copies the upper-left 2x2 block of a matrix.
     *
     * @param source matrix to copy from.
     * @param destination matrix to copy to.
     */
    private fun copyHorizontal(source: Matrix, destination: Matrix) {
        for (row in 0 until HORIZONTAL) {
            for (column in 0 until HORIZONTAL) {
                destination.setElementAt(row, column, source.getElementAt(row, column))
            }
        }
    }

    /** Constants. */
    private companion object {
        /**
         * Number of components of a vector.
         */
        const val COMPONENTS = 3

        /**
         * Number of horizontal components of a vector.
         */
        const val HORIZONTAL = 2

        /**
         * Message of the exception thrown when the maps have not been set.
         */
        const val MAPS_NOT_SET = "the maps have not been set"
    }
}
