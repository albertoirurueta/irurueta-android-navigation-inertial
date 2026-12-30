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
 * Outcome of the processing of one external measurement.
 */
enum class MeasurementStatus {
    /**
     * The measurement was processed and passed to the updater.
     */
    ACCEPTED,

    /**
     * The measurement is older than the history window, or its time is in the future beyond the
     * allowed margin.
     */
    REJECTED_STALE,

    /**
     * The measurement is not valid (non finite values or invalid covariance).
     */
    REJECTED_INVALID,

    /**
     * The processor is not ready (not initialised or no map alignment yet) to use measurements.
     */
    REJECTED_NOT_READY,

    /**
     * The measurement is given in global (geodetic or ECEF) coordinates and there is no map with
     * a geo-reference to convert it, nor can one be created from it. The filter is not updated.
     */
    REJECTED_NO_GEO_REFERENCE
}
