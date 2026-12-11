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

package com.irurueta.android.navigation.inertial.collectors.measurements

import java.util.Objects

/**
 * Base class for sensor measurements.
 *
 * A measurement is a mutable holder of one sample of a sensor: the values reported by Android
 * (declared by each subclass, as single precision values in the units Android uses), the
 * timestamp, the accuracy reported by the sensor and the coordinate system the values are
 * expressed in. Collectors reuse a single instance per sensor to avoid allocating on each
 * sample, so an instance received in a listener must be copied ([copy], [copyTo]) to be kept.
 *
 * Measurements are created in the Android ENU-based device frame. [toNed] and [toEnu] convert
 * between coordinate systems by swapping the x and y values and negating z; the `...OrThrow`
 * variants refuse to convert a measurement that is not in the expected source system. Every
 * conversion has a variant that stores its result in a provided instance (no allocation) and
 * one that returns a new instance.
 *
 * @param T type of the concrete sensor measurement extending this class.
 * @property timestamp relative timestamp in nanoseconds at which the measurement was made. Each
 * measurement will be monotonically increasing using the same time base as
 * [android.os.SystemClock.elapsedRealtimeNanos].
 * @property accuracy sensor accuracy.
 * @property sensorCoordinateSystem coordinate system in which sensor measurements are expressed.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
@Suppress("UNCHECKED_CAST")
abstract class SensorMeasurement<T : SensorMeasurement<T>>(
    var timestamp: Long,
    var accuracy: SensorAccuracy?,
    var sensorCoordinateSystem: SensorCoordinateSystem = SensorCoordinateSystem.ENU
) {
    /**
     * Copies values from provided measurement.
     *
     * @param other other measurement to copy from.
     */
    open fun copyFrom(other: T) {
        timestamp = other.timestamp
        accuracy = other.accuracy
        sensorCoordinateSystem = other.sensorCoordinateSystem
    }

    /**
     * Copies values to provided measurement.
     *
     * @param result instance where result will be stored.
     */
    fun copyTo(result: T) {
        result.copyFrom(this as T)
    }

    /**
     * Creates a new copy of this measurement.
     *
     * @return a new copy of this measurement.
     */
    abstract fun copy(): T

    /**
     * Converts this measurement to North-East-Down (NED) coordinates system.
     *
     * @param result instance where converted measurement will be stored.
     * @throws IllegalArgumentException if this measurement is not expressed in ENU coordinates
     * system. Use [toNed] to obtain a copy instead when it is already converted.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toNedOrThrow(result: T)

    /**
     * Converts this measurement to North-East-Down (NED) coordinates system.
     *
     * @return a new instance containing converted measurement.
     * @throws IllegalArgumentException if this measurement is not expressed in ENU coordinates
     * system. Use [toNed] to obtain a copy instead when it is already converted.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toNedOrThrow(): T

    /**
     * Converts this measurement to East-North-Up (ENU) coordinates system.
     *
     * @param result instance where converted measurement will be stored.
     * @throws IllegalArgumentException if this measurement is not expressed in NED coordinates
     * system. Use [toEnu] to obtain a copy instead when it is already converted.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toEnuOrThrow(result: T)

    /**
     * Converts this measurement to East-North-Up (ENU) coordinates system.
     *
     * @return a new instance containing converted measurement.
     * @throws IllegalArgumentException if this measurement is not expressed in NED coordinates
     * system. Use [toEnu] to obtain a copy instead when it is already converted.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toEnuOrThrow(): T

    /**
     * Converts this measurement to North-East-Down (NED) coordinates system and stores the
     * result in the provided output instance.
     * If this measurement is already expressed in NED coordinates system, this measurement
     * is copied into output instance.
     *
     * @param result instance where converted measurement will be stored.
     */
    abstract fun toNed(result: T)

    /**
     * Converts this measurement to North-East-Down (NED) coordinates system and returns a new
     * instance containing the result.
     * If this measurement is already expressed in NED coordinates system, a copy of this
     * measurement is returned.
     *
     * @return a new instance containing converted measurement.
     */
    abstract fun toNed(): T

    /**
     * Converts this measurement to East-North-Up (ENU) coordinates system and stores the
     * result in the provided output instance.
     * If this measurement is already expressed in ENU coordinates system, this measurement
     * is copied into output instance.
     *
     * @param result instance where converted measurement will be stored.
     */
    abstract fun toEnu(result: T)

    /**
     * Converts this measurement to East-North-Up (ENU) coordinates system and returns a new
     * instance containing the result.
     * If this measurement is already expressed in ENU coordinates system, a copy of this
     * measurement is returned.
     *
     * @return a new instance containing converted measurement.
     */
    abstract fun toEnu(): T

    /**
     * Checks whether this measurement is equal to the provided one.
     * At this level two measurements are equal when they have the same timestamp and accuracy;
     * subclasses additionally compare their values, sensor type and coordinate system.
     *
     * @param other other measurement to check against.
     * @return true if both measurements are equal, false otherwise.
     */
    override fun equals(other: Any?): Boolean {
        return this === other || other is SensorMeasurement<*> &&
            timestamp == other.timestamp &&
            accuracy == other.accuracy
    }

    /**
     * Returns a hash code value for the object.
     *
     * @return a hash code value for this object.
     */
    override fun hashCode(): Int {
        return Objects.hash(timestamp, accuracy)
    }
}