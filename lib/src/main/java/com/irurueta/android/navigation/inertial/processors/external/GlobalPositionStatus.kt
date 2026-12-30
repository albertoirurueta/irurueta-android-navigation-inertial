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
 * Outcome of a query of the position in global coordinates, current or past (see
 * [GlobalPosition]).
 *
 * The status is returned by the query. Only [AVAILABLE] means that the result was written: with
 * any other value the result instance is left untouched, so a caller that reuses one instance
 * must check the status before reading it.
 */
enum class GlobalPositionStatus {
    /**
     * The position was written into the result.
     */
    AVAILABLE,

    /**
     * The requested past time is older than the history that is kept, see
     * [HistoricPositionStatus.TOO_OLD].
     */
    TOO_OLD,

    /**
     * The requested past time is after the newest stored state; the history is not
     * extrapolated, see [HistoricPositionStatus.IN_FUTURE].
     */
    IN_FUTURE,

    /**
     * The map alignment is not known: heading aiding is configured and its state is
     * [HeadingAidingState.UNALIGNED].
     */
    NOT_ALIGNED,

    /**
     * There is no map with a geo-reference ([MapFrame.geoReference]), so map positions cannot
     * be expressed in global coordinates.
     */
    NO_GEO_REFERENCE,

    /**
     * There is no position to report: no sample has been processed yet, or, for a past position,
     * external measurements are not configured (no `externalSettings`).
     */
    NOT_AVAILABLE
}
