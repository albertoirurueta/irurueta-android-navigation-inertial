/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.calibration.builder

/**
 * Returns the provided initial value (a coordinate of an initial bias or hard iron) when it is
 * assumed to be ground truth, which requires it to be known.
 *
 * A calibrator that takes its initial bias as ground truth does not estimate it, so a missing
 * value cannot be silently replaced by zero: that would calibrate against a bias that nobody
 * provided.
 *
 * @param value initial value, or null when it has neither been set nor seeded from the sensor.
 * @return the provided value.
 * @throws IllegalStateException if the value is missing.
 * @see "Calibrators" page (calibrators.adoc, section "Builders") of the documentation site.
 */
@Throws(IllegalStateException::class)
internal fun requireGroundTruthInitialValue(value: Double?): Double {
    return checkNotNull(value) {
        "Initial value must be provided when it is assumed to be ground truth"
    }
}
