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

package com.irurueta.android.navigation.inertial.collectors

/**
 * Policy followed by synced sensor collectors when the sensors of a synced measurement do not
 * deliver samples at the same instants.
 *
 * Sensors run at different rates and with jitter, so at the instant a primary sample arrives the
 * other sensors usually have no sample at or after that instant. Two trade-offs exist between
 * latency and staleness of the data (Groves, section 3.3.4, discusses time synchronization and
 * the effect of comparing data with different times of validity).
 *
 * With either policy a synced measurement is only emitted when every sensor of the collector has
 * buffered at least one sample: primary samples that arrive before every sensor has delivered
 * its first sample produce no measurement. From then on no primary sample is dropped (other than
 * a late, out of order event older than the buffered window).
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
 * documentation site.
 */
enum class SyncPolicy {
    /**
     * Emits a synced measurement as soon as the primary sensor delivers a sample.
     * Other sensors contribute a sample interpolated at the primary timestamp when they have
     * samples before and after it (the closest one when interpolation is disabled), or their
     * most recent sample, held from the past, when no later sample is available yet (the usual
     * case). This is the lowest latency option, but held
     * samples can be stale; their age is exposed through
     * [com.irurueta.android.navigation.inertial.collectors.measurements.SyncedSensorMeasurement.sampleAgeNanoseconds].
     */
    HOLD_LAST,

    /**
     * Delays a primary sample until every other sensor has a sample at or after it, so that
     * values are properly interpolated instead of held. The delay is bounded by a maximum emission
     * delay ([SyncedSensorCollector.maxEmissionDelayNanoseconds], measured with sensor
     * timestamps); when exceeded, the measurement is emitted with a held sample instead of being
     * dropped (once every sensor has delivered its first sample) and the reported age reflects it.
     * This adds latency in exchange for lower staleness.
     */
    DELAY_AND_INTERPOLATE
}
