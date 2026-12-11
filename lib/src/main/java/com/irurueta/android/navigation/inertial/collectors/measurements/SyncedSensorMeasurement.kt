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

import java.util.Objects

/**
 * Base class for synced sensor measurements, which contains 2 or more [SensorMeasurement]
 * instances that have been synced and assumed to belong to the same timestamp.
 *
 * A synced measurement is built by a synced collector for the timestamp of each sample of its
 * primary sensor. The measurement of every other sensor is interpolated at that timestamp, or
 * held from its closest sample when it cannot be interpolated; [sampleAgeNanoseconds] tells, for
 * each sensor, how old the data actually used is, so a consumer can reject stale samples.
 * Collectors reuse a single instance (and the measurements it contains), so an instance received
 * in a listener must be copied ([copy], [copyTo]) to be kept.
 *
 * @property timestamp timestamp expressed in nanoseconds following
 * [android.os.SystemClock.elapsedRealtimeNanos] monotonic clock when [SensorMeasurement] are
 * assumed to occur.
 * @param T an implementation of [SyncedSensorMeasurement]
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
@Suppress("UNCHECKED_CAST")
abstract class SyncedSensorMeasurement<T: SyncedSensorMeasurement<T>>(
    var timestamp: Long
) {
    /**
     * Age of the sample of each sensor type, indexed by [SensorType.ordinal].
     */
    private val sampleAges = LongArray(SensorType.values().size) { AGE_NOT_AVAILABLE }

    /**
     * Gets the age of the sample of provided sensor type used by this synced measurement.
     *
     * @param sensorType sensor type to query.
     * @return 0 for an exact or properly interpolated sample, a positive value in nanoseconds
     * for a sample held from the past, a negative value in nanoseconds when the only sample
     * available was measured after the timestamp of this measurement, or [AGE_NOT_AVAILABLE] if
     * the sensor is not part of this measurement or the age is unknown.
     */
    fun sampleAgeNanoseconds(sensorType: SensorType): Long {
        return sampleAges[sensorType.ordinal]
    }

    /**
     * Sets the age of the sample of provided sensor type.
     *
     * @param sensorType sensor type to set.
     * @param ageNanoseconds age in nanoseconds, or [AGE_NOT_AVAILABLE].
     */
    internal fun setSampleAgeNanoseconds(sensorType: SensorType, ageNanoseconds: Long) {
        sampleAges[sensorType.ordinal] = ageNanoseconds
    }

    /**
     * Copies values from provided synced sensor measurement.
     *
     * @param other other synced measurement to copy from.
     */
    open fun copyFrom(other: T) {
        timestamp = other.timestamp
        System.arraycopy(other.sampleAges, 0, sampleAges, 0, sampleAges.size)
    }

    /**
     * Copies values to provided synced sensor measurement.
     *
     * @param result instance where result will be stored.
     */
    fun copyTo(result: T) {
        result.copyFrom(this as T)
    }

    /**
     * Creates a new copy of this synced sensor measurement.
     *
     * @return a new copy of this synced sensor measurement.
     */
    abstract fun copy(): T

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * ENU coordinates system. Use [toNed] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toNedOrThrow(result: T)

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system.
     *
     * @return a new instance containing converted synced sensor measurement.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * ENU coordinates system. Use [toNed] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toNedOrThrow(): T

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * NED coordinates system. Use [toEnu] to copy such measurements instead.
     */
    abstract fun toEnuOrThrow(result: T)

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system.
     *
     * @return a new instance containing converted synced sensor measurement.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * NED coordinates system. Use [toEnu] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    abstract fun toEnuOrThrow(): T

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system and
     * stores the result in the provided output instance.
     * If this synced sensor measurement is already expressed in NED coordinates system, this
     * synced sensor measurement is copied into output instance.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     */
    abstract fun toNed(result: T)

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system and
     * returns a new instance containing the result.
     * If this synced sensor measurement is already expressed in NED coordinates system, a copy
     * of this synced sensor measurement is returned.
     *
     * @return a new instance containing converted synced sensor measurement.
     */
    abstract fun toNed(): T

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system and
     * stores the result in the provided output instance.
     * If this synced sensor measurement is already expressed in ENU coordinates system, this
     * synced sensor measurement is copied into output instance.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     */
    abstract fun toEnu(result: T)

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system and
     * returns a new instance containing the result.
     * If this synced sensor measurement is already expressed in ENU coordinates system, a copy
     * of this synced sensor measurement is returned.
     *
     * @return a new instance containing converted synced sensor measurement.
     */
    abstract fun toEnu(): T

    /**
     * Checks whether this synced sensor measurement is equal to the provided one.
     * At this level two synced measurements are equal when they have the same timestamp;
     * subclasses additionally compare the measurements they contain. Sample ages are not
     * compared.
     *
     * @param other other synced sensor measurement to check against.
     * @return true if both synced sensor measurements are equal, false otherwise.
     */
    override fun equals(other: Any?): Boolean {
        return this === other || other is SyncedSensorMeasurement<*> &&
                timestamp == other.timestamp
    }

    /**
     * Returns a hash code value for the object.
     *
     * @return a hash code value for this object.
     */
    override fun hashCode(): Int {
        return Objects.hash(timestamp)
    }

    companion object {
        /**
         * Value returned as sample age when it is not available: the sensor is not part of the
         * synced measurement, or no synced measurement has been built yet.
         */
        const val AGE_NOT_AVAILABLE = Long.MIN_VALUE
    }
}
