/*
 * Copyright (C) 2022 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.android.navigation.inertial

import android.location.Location
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionVelocityConverter
import com.irurueta.navigation.inertial.ECEFGravity
import com.irurueta.navigation.inertial.estimators.ECEFGravityEstimator

/**
 * Computes the expected gravity at a given Earth location.
 *
 * The position (latitude, longitude and height) is converted to ECEF coordinates and evaluated
 * with `ECEFGravityEstimator` of irurueta-navigation-inertial, which implements the gravity model
 * of Groves (section 2.4.7): the gravitational acceleration plus the centripetal term due to
 * Earth rotation (Groves eq. 2.133). The result is the acceleration due to gravity resolved along
 * the ECEF axes, in m/s²; its norm is the value an accelerometer at rest should measure, which is
 * what attitude processors and calibrators use as a reference instead of the standard gravity
 * constant.
 *
 * Every call allocates its result and intermediate objects, so it is meant to be used when a
 * location becomes available, not per sensor sample.
 *
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
object GravityHelper {

    /**
     * Gets gravity at provided Android location.
     * Latitude, longitude (degrees) and altitude (meters) of the location are used; any other
     * field (accuracy, speed, time) is ignored.
     *
     * @param location Earth location where gravity needs to be found.
     * @return new instance containing the expected gravity resolved along ECEF axes and expressed
     * in meters per squared second (m/s²).
     */
    fun getGravityForLocation(location: Location): ECEFGravity {
        return getGravityForPosition(location.toNEDPosition())
    }

    /**
     * Gets gravity at provided NED position.
     * The position is converted to ECEF coordinates (with zero velocity) before evaluating the
     * gravity model.
     *
     * @param nedPosition Earth position expressed as curvilinear coordinates: latitude and
     * longitude in radians and height in meters.
     * @return new instance containing the expected gravity resolved along ECEF axes and expressed
     * in meters per squared second (m/s²).
     */
    fun getGravityForPosition(nedPosition: NEDPosition): ECEFGravity {
        val nedVelocity = NEDVelocity()
        val ecefPosition = ECEFPosition()
        val ecefVelocity = ECEFVelocity()
        NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(
            nedPosition,
            nedVelocity,
            ecefPosition,
            ecefVelocity
        )
        return ECEFGravityEstimator.estimateGravityAndReturnNew(
            ecefPosition.x,
            ecefPosition.y,
            ecefPosition.z
        )
    }

    /**
     * Gets gravity norm at provided location expressed in meters per squared second (m/s^2).
     * This is the magnitude of the specific force an accelerometer at rest measures at that
     * location (about 9.78 m/s² at the equator and 9.83 m/s² at the poles, at sea level).
     *
     * @param location Earth location where gravity needs to be found.
     * @return expected gravity norm expressed in meters per squared second (m/s²).
     */
    fun getGravityNormForLocation(location: Location): Double {
        return getGravityForLocation(location).norm
    }
}