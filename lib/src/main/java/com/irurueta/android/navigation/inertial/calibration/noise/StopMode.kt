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

package com.irurueta.android.navigation.inertial.calibration.noise

/**
 * Condition that completes a noise or norm estimation.
 *
 * It is checked after each processed sample. The duration is measured with the sensor timestamps
 * (time elapsed between the first and the current sample), not with a clock, so an estimation
 * whose sensor stops delivering samples never completes on its own and must be stopped.
 *
 * @see "Noise estimation" page (noise-estimation.adoc, section "Stopping: StopMode") of the
 * documentation site.
 */
enum class StopMode {
    /**
     * Completes when the number of processed samples reaches the configured maximum number of
     * samples; the maximum duration is ignored.
     */
    MAX_SAMPLES_ONLY,

    /**
     * Completes when the time elapsed between the first and the current sample reaches the
     * configured maximum duration; the maximum number of samples is ignored.
     */
    MAX_DURATION_ONLY,

    /**
     * Completes when either the maximum number of samples or the maximum duration is reached,
     * whichever comes first.
     */
    MAX_SAMPLES_OR_DURATION
}