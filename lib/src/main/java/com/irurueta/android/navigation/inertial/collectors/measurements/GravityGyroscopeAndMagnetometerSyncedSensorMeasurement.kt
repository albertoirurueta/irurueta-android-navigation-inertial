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
 * Contains synced gravity, gyroscope and magnetometer measurements, which are assumed to
 * belong to the same timestamp.
 *
 * @property gravityMeasurement a gravity measurement. Notice that this instance might
 * be reused between consecutive [GravityGyroscopeAndMagnetometerSyncedSensorMeasurement]
 * measurements, and that its timestamp might differ from the global [timestamp] property of this
 * [SyncedSensorMeasurement].
 * @property gyroscopeMeasurement a gyroscope measurement. Notice that this instance might be reused
 * between consecutive [GravityGyroscopeAndMagnetometerSyncedSensorMeasurement] measurements,
 * and that its timestamp might differ from the global [timestamp] property of this [SyncedSensorMeasurement].
 * @property magnetometerMeasurement a magnetometer measurement. Notice that this instance might
 * be reused between consecutive [GravityGyroscopeAndMagnetometerSyncedSensorMeasurement]
 * measurements, and that its timestamp might differ from the global [timestamp] property of this
 * [SyncedSensorMeasurement].
 * @property timestamp timestamp expressed in nanoseconds following
 * [android.os.SystemClock.elapsedRealtimeNanos] monotonic clock when synced [com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement] are
 * assumed to occur.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Measurements and converters") of
 * the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
class GravityGyroscopeAndMagnetometerSyncedSensorMeasurement(
    override var gravityMeasurement: GravitySensorMeasurement? = null,
    override var gyroscopeMeasurement: GyroscopeSensorMeasurement? = null,
    override var magnetometerMeasurement: MagnetometerSensorMeasurement? = null,
    timestamp: Long = 0L
) : SyncedSensorMeasurement<GravityGyroscopeAndMagnetometerSyncedSensorMeasurement>(
    timestamp
), WithGravitySensorMeasurement, WithGyroscopeSensorMeasurement, WithMagnetometerSensorMeasurement {
    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     */
    constructor(other: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) : this() {
        copyFrom(other)
    }

    /**
     * Copies values from provided synced sensor measurement.
     *
     * @param other other synced measurement to copy from.
     */
    override fun copyFrom(other: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) {
        super.copyFrom(other)
        gravityMeasurement = other.gravityMeasurement?.copy()
        gyroscopeMeasurement = other.gyroscopeMeasurement?.copy()
        magnetometerMeasurement = other.magnetometerMeasurement?.copy()
    }

    /**
     * Creates a new copy of this synced sensor measurement.
     *
     * @return a new copy of this synced sensor measurement.
     */
    override fun copy(): GravityGyroscopeAndMagnetometerSyncedSensorMeasurement {
        val result = GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        copyTo(result)
        return result
    }

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * ENU coordinates system. Use [toNed] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    override fun toNedOrThrow(result: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) {
        // check requirements
        val gravityMeasurement = this.gravityMeasurement
        if (gravityMeasurement != null) {
            SensorMeasurementCoordinateSystemConverterRequirements.requireENUSensorMeasurement(
                gravityMeasurement
            )
        }
        val gyroscopeMeasurement = this.gyroscopeMeasurement
        if (gyroscopeMeasurement != null) {
            SensorMeasurementCoordinateSystemConverterRequirements.requireENUSensorMeasurement(
                gyroscopeMeasurement
            )
        }
        val magnetometerMeasurement = this.magnetometerMeasurement
        if (magnetometerMeasurement != null) {
            SensorMeasurementCoordinateSystemConverterRequirements.requireENUSensorMeasurement(
                magnetometerMeasurement
            )
        }

        // copy current values (in case they are not null)
        result.copyFrom(this)

        // convert measurements
        val resultGravityMeasurement = result.gravityMeasurement
        if (resultGravityMeasurement != null) {
            gravityMeasurement?.toNedOrThrow(resultGravityMeasurement)
        }
        val resultGyroscopeMeasurement = result.gyroscopeMeasurement
        if (resultGyroscopeMeasurement != null) {
            gyroscopeMeasurement?.toNedOrThrow(resultGyroscopeMeasurement)
        }
        val resultMagnetometerMeasurement = result.magnetometerMeasurement
        if (resultMagnetometerMeasurement != null) {
            magnetometerMeasurement?.toNedOrThrow(resultMagnetometerMeasurement)
        }
    }

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system.
     *
     * @return a new instance containing converted synced sensor measurement.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * ENU coordinates system. Use [toNed] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    override fun toNedOrThrow(): GravityGyroscopeAndMagnetometerSyncedSensorMeasurement {
        val output = GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        toNedOrThrow(output)
        return output
    }

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * NED coordinates system. Use [toEnu] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    override fun toEnuOrThrow(result: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) {
        // check requirements
        val gravityMeasurement = this.gravityMeasurement
        if (gravityMeasurement != null) {
            SensorMeasurementCoordinateSystemConverterRequirements.requireNEDSensorMeasurement(
                gravityMeasurement
            )
        }
        val gyroscopeMeasurement = this.gyroscopeMeasurement
        if (gyroscopeMeasurement != null) {
            SensorMeasurementCoordinateSystemConverterRequirements.requireNEDSensorMeasurement(
                gyroscopeMeasurement
            )
        }
        val magnetometerMeasurement = this.magnetometerMeasurement
        if (magnetometerMeasurement != null) {
            SensorMeasurementCoordinateSystemConverterRequirements.requireNEDSensorMeasurement(
                magnetometerMeasurement
            )
        }

        // copy current values (in case they are not null)
        result.copyFrom(this)

        // convert measurements
        val resultGravityMeasurement = result.gravityMeasurement
        if (resultGravityMeasurement != null) {
            gravityMeasurement?.toEnuOrThrow(resultGravityMeasurement)
        }
        val resultGyroscopeMeasurement = result.gyroscopeMeasurement
        if (resultGyroscopeMeasurement != null) {
            gyroscopeMeasurement?.toEnuOrThrow(resultGyroscopeMeasurement)
        }
        val resultMagnetometerMeasurement = result.magnetometerMeasurement
        if (resultMagnetometerMeasurement != null) {
            magnetometerMeasurement?.toEnuOrThrow(resultMagnetometerMeasurement)
        }
    }

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system.
     *
     * @return a new instance containing converted synced sensor measurement.
     * @throws IllegalArgumentException if any of the contained measurements is not expressed in
     * NED coordinates system. Use [toEnu] to copy such measurements instead.
     */
    @Throws(IllegalArgumentException::class)
    override fun toEnuOrThrow(): GravityGyroscopeAndMagnetometerSyncedSensorMeasurement {
        val output = GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        toEnuOrThrow(output)
        return output
    }

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system and
     * stores the result in the provided output instance.
     * If this synced sensor measurement is already expressed in NED coordinates system, this
     * synced sensor measurement is copied into output instance.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     */
    override fun toNed(result: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) {
        val gravityMeasurement = this.gravityMeasurement
        val gyroscopeMeasurement = this.gyroscopeMeasurement
        val magnetometerMeasurement = this.magnetometerMeasurement

        // copy current values (in case they are not null)
        result.copyFrom(this)

        // convert measurements
        val resultGravityMeasurement = result.gravityMeasurement
        if (resultGravityMeasurement != null) {
            gravityMeasurement?.toNed(resultGravityMeasurement)
        }
        val resultGyroscopeMeasurement = result.gyroscopeMeasurement
        if (resultGyroscopeMeasurement != null) {
            gyroscopeMeasurement?.toNed(resultGyroscopeMeasurement)
        }
        val resultMagnetometerMeasurement = result.magnetometerMeasurement
        if (resultMagnetometerMeasurement != null) {
            magnetometerMeasurement?.toNed(resultMagnetometerMeasurement)
        }
    }

    /**
     * Converts this synced sensor measurement to North-East-Down (NED) coordinates system and
     * returns a new instance containing the result.
     * If this synced sensor measurement is already expressed in NED coordinates system, a copy
     * of this synced sensor measurement is returned.
     *
     * @return a new instance containing converted synced sensor measurement.
     */
    override fun toNed(): GravityGyroscopeAndMagnetometerSyncedSensorMeasurement {
        val output = GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        toNed(output)
        return output
    }

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system and
     * stores the result in the provided output instance.
     * If this synced sensor measurement is already expressed in ENU coordinates system, this
     * synced sensor measurement is copied into output instance.
     *
     * @param result instance where converted synced sensor measurement will be stored.
     */
    override fun toEnu(result: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) {
        val gravityMeasurement = this.gravityMeasurement
        val gyroscopeMeasurement = this.gyroscopeMeasurement
        val magnetometerMeasurement = this.magnetometerMeasurement

        // copy current values (in case they are not null)
        result.copyFrom(this)

        // convert measurements
        val resultGravityMeasurement = result.gravityMeasurement
        if (resultGravityMeasurement != null) {
            gravityMeasurement?.toEnu(resultGravityMeasurement)
        }
        val resultGyroscopeMeasurement = result.gyroscopeMeasurement
        if (resultGyroscopeMeasurement != null) {
            gyroscopeMeasurement?.toEnu(resultGyroscopeMeasurement)
        }
        val resultMagnetometerMeasurement = result.magnetometerMeasurement
        if (resultMagnetometerMeasurement != null) {
            magnetometerMeasurement?.toEnu(resultMagnetometerMeasurement)
        }
    }

    /**
     * Converts this synced sensor measurement to East-North-Up (ENU) coordinates system and
     * returns a new instance containing the result.
     * If this synced sensor measurement is already expressed in ENU coordinates system, a copy
     * of this synced sensor measurement is returned.
     *
     * @return a new instance containing converted synced sensor measurement.
     */
    override fun toEnu(): GravityGyroscopeAndMagnetometerSyncedSensorMeasurement {
        val output = GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        toEnu(output)
        return output
    }

    /**
     * Checks whether this synced sensor measurement is equal to the provided one.
     *
     * @param other other synced sensor measurement to check against.
     * @return true if both synced sensor measurements are equal, false otherwise.
     */
    override fun equals(other: Any?): Boolean {
        return super.equals(other) && (other is GravityGyroscopeAndMagnetometerSyncedSensorMeasurement) &&
                gravityMeasurement == other.gravityMeasurement &&
                gyroscopeMeasurement == other.gyroscopeMeasurement &&
                magnetometerMeasurement == other.magnetometerMeasurement
    }

    /**
     * Returns a hash code value for the object.
     *
     * @return a hash code value for this object.
     */
    override fun hashCode(): Int {
        return Objects.hash(
            super.hashCode(),
            gravityMeasurement,
            gyroscopeMeasurement,
            magnetometerMeasurement
        )
    }
}