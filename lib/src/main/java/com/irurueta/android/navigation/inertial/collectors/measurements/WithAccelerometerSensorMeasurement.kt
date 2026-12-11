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

package com.irurueta.android.navigation.inertial.collectors.measurements

/**
 * Interface indicating that a [SyncedSensorMeasurement] contains an
 * [AccelerometerSensorMeasurement].
 * Processors and estimators that only need this sensor can accept any synced measurement
 * implementing this interface, whatever other sensors it contains.
 *
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
interface WithAccelerometerSensorMeasurement {

    /**
     * Accelerometer measurement contained in the synced measurement, or null when it has not been
     * set. Synced collectors reuse this instance between consecutive synced measurements.
     */
    var accelerometerMeasurement: AccelerometerSensorMeasurement?
}