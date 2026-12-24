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
 * Common view of a measurement obtained from a source external to the inertial sensors (for
 * example a position fix or a range to a known point), expressed in the map frame.
 *
 * Implementations are mutable and reusable so that no allocation is needed per measurement.
 */
interface ExternalMeasurement {

    /**
     * Time of the measurement, in nanoseconds, on the same clock as the inertial sensor
     * timestamps.
     */
    val timestampNs: Long

    /**
     * Identifier of the source (for example an access point) that produced the measurement.
     */
    val sourceId: Int

    /**
     * Checks whether the measurement can be used by a filter. An implementation may use temporary
     * storage of the instance, so do not call it concurrently on the same instance.
     *
     * @return true if all the values are finite where required and the covariance is a valid one.
     */
    fun isValid(): Boolean
}
