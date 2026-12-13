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
 * Kind of an external measurement.
 */
enum class ExternalMeasurementKind {
    /**
     * A position fix, see [PositionFixMeasurement]; the innovation has 2 or 3 entries.
     */
    POSITION_FIX,

    /**
     * A range to a located point, see [RangeMeasurement]; the innovation has 1 entry.
     */
    RANGE
}
