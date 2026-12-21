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
 * Outcome of a query of the map position at a past time (see [HistoricMapPosition]).
 *
 * The status is returned by the query. Only [AVAILABLE] means that the result was written: with
 * any other value the result instance is left untouched, so a caller that reuses one instance
 * must check the status before reading it.
 */
enum class HistoricPositionStatus {
    /**
     * The position at the requested time was found in the history and written into the result,
     * expressed with the current map alignment and the current (corrected) history.
     */
    AVAILABLE,

    /**
     * The requested time is before the oldest stored state, or older than the history window
     * ([ExternalMeasurementSettings.historyWindowSeconds]) counted back from the newest sample.
     * The position at that time is no longer kept; a caller that needs older times must raise the
     * window.
     */
    TOO_OLD,

    /**
     * The requested time is after the newest stored state. The history is not extrapolated: the
     * query can be repeated once a sample at or after that time has been processed.
     */
    IN_FUTURE,

    /**
     * The map alignment is not known, so a local position cannot be expressed in the map frame:
     * heading aiding is configured (`headingAidingSettings` given) and its state is
     * [HeadingAidingState.UNALIGNED]. Without heading aiding the alignment is the one the caller
     * wrote in the map alignment, exactly as for the current map position, and this status is
     * never returned.
     */
    NOT_ALIGNED,

    /**
     * There is no history to query: external measurements are not configured (no
     * `externalSettings`), or no sample has been processed yet.
     */
    NOT_AVAILABLE
}
