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

/**
 * Applies an external measurement to the state of a filter.
 *
 * The processor aligns the measurement in time with the historic state, computes the innovation
 * and calls this updater, which decides whether and how the filter state is corrected.
 */
fun interface ExternalMeasurementUpdater {

    /**
     * Updates the filter with a measurement.
     *
     * @param innovation innovation in the NED frame, aligned to the measurement time; only the
     * entries that apply to the measurement kind are valid. Do not keep the reference.
     * @param measurement the measurement, a [PositionFixMeasurement] or a [RangeMeasurement].
     * @param state state snapshot at the measurement time.
     * @param transform transform from the map frame to the NED frame.
     * @return true if the updater corrected the state, false otherwise. When it is true the
     * processor adds the change of its nominal position and velocity to every state of the
     * history, so that the next measurement (for example another range of the same epoch) is
     * compared with corrected states and the same error is not corrected twice.
     */
    fun update(
        innovation: DoubleArray,
        measurement: ExternalMeasurement,
        state: ExternalHistoricState,
        transform: ExternalFrameTransform
    ): Boolean
}
