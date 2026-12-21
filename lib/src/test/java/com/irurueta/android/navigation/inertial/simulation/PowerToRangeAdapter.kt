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
package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import kotlin.math.abs
import kotlin.math.ln
import kotlin.math.max

/**
 * Converts a received power into a range, as the caller of the library does with **option 1** of
 * issue #93: the pose filter only takes ranges and position fixes, so the application inverts the
 * path loss model and submits the distance with a standard deviation.
 *
 * **Distance.** `d = PathLossModel.distance(Pr)` with the nominal model of the adapter. A Gaussian
 * error of `σ` dB in the power is a log-normal factor in the distance, `d = d0 · e^(s w)`,
 * `w ~ N(0, 1)`, `s = ln(10) σ / (10 n)`: it is asymmetric (mean `d0 e^(s²/2)`, which is larger than
 * `d0`) and proportional to `d0`.
 *
 * **Standard deviation.** The first order propagation of `σ` dB is `σ_d = ln(10) σ d / (10 n) = s d`.
 * The distance `d` it is evaluated at decides how well the filter weights the range:
 *
 * - [Evaluation.REFERENCE] (the default, the recommendation of the issue): a fixed
 *   [referenceDistanceMeters] that does not depend on the measured power;
 * - [Evaluation.PREDICTED]: the distance that the caller predicts from its current position
 *   estimate (the filter's own), passed to [toRange] and falling back to the reference one when it
 *   is not known;
 * - [Evaluation.MEASURED]: the distance the power itself gives (the **naive** propagation). A power
 *   that is too strong gives a short distance and so a small standard deviation, so the short
 *   distances look more precise and weigh more than the long ones. An average of the distances
 *   with these weights (`1 / σ_d²`) is `d0 · e^(−1.5 s²)`, 27 % short for `n = 2`, `σ = 4` dB and
 *   `d0 = 10` m (the figures of the issue: 7.3 m against 10 m, a mean of 11.1 m and a standard
 *   deviation of 5.4 m of the distances themselves, 4.6 m from the linear propagation).
 *
 * The standard deviation of a range is never below [MIN_STANDARD_DEVIATION_METERS].
 *
 * **Source identifier.** By default the range of a power uses its own source identifier,
 * [sourceIdOf] = [SOURCE_ID_OFFSET] plus the number of the access point (`ap-3` gives 1003), so that
 * it does not share the state of the filter (offsets, rejection score) with the RTT ranges of the
 * same access point, whose identifier is the number itself. With the profile of #93 (Task 8) the
 * rule is the one of the library: `sourceId` identifies the located point, so the range of a power
 * may take the number of the access point as its `sourceId` ([toRange] with `sourceId` and a
 * `profile`), and the filter keeps its offset apart from that of the RTT ranges and counts both
 * kinds as one access point.
 *
 * Only the equations of [PathLossModel] are used; there is no dependency on
 * `irurueta-navigation-indoor`. Not part of the library: it is the documented adapter of the
 * caller, in the test fixture so that the scenarios can compare it with option 2.
 *
 * @property pathLoss nominal path loss model of the caller (not necessarily that of the sources).
 * @property evaluation distance at which the standard deviation is evaluated.
 * @property referenceDistanceMeters distance of [Evaluation.REFERENCE], in meters. Finite and
 * positive.
 * @throws IllegalArgumentException if [referenceDistanceMeters] is not finite and positive.
 */
class PowerToRangeAdapter(
    val pathLoss: PathLossModel = PathLossModel(),
    val evaluation: Evaluation = Evaluation.REFERENCE,
    val referenceDistanceMeters: Double = DEFAULT_REFERENCE_DISTANCE_METERS
) {
    init {
        require(referenceDistanceMeters.isFinite() && referenceDistanceMeters > 0.0) {
            "referenceDistanceMeters must be finite and positive"
        }
    }

    /**
     * Gets the distance that a power gives with the nominal model.
     *
     * @param powerDbm received power, in dBm.
     * @return distance, in meters.
     */
    fun distanceMeters(powerDbm: Double): Double = pathLoss.distance(powerDbm)

    /**
     * Gets the standard deviation of the distance for a standard deviation of the power, evaluated
     * at `d`: `ln(10) σ d / (10 n)`, not below [MIN_STANDARD_DEVIATION_METERS].
     *
     * @param powerStdDb standard deviation of the power, in dB. Not negative.
     * @param atDistanceMeters distance the propagation is evaluated at, in meters. Positive.
     * @return standard deviation of the distance, in meters.
     */
    fun standardDeviationMeters(powerStdDb: Double, atDistanceMeters: Double): Double =
        max(
            MIN_STANDARD_DEVIATION_METERS,
            abs(LN_10 * powerStdDb * atDistanceMeters / (10.0 * pathLoss.pathLossExponent))
        )

    /**
     * Gets the standard deviation of the distance of a power, at the distance that [evaluation]
     * selects.
     *
     * @param powerDbm received power, in dBm.
     * @param powerStdDb standard deviation of the power, in dB.
     * @param predictedDistanceMeters distance predicted by the caller, `NaN` if unknown; only used by
     * [Evaluation.PREDICTED].
     * @return standard deviation of the distance, in meters.
     */
    fun standardDeviationOfPower(
        powerDbm: Double,
        powerStdDb: Double,
        predictedDistanceMeters: Double = Double.NaN
    ): Double {
        val at = when (evaluation) {
            Evaluation.MEASURED -> distanceMeters(powerDbm)
            Evaluation.PREDICTED ->
                if (predictedDistanceMeters.isFinite() && predictedDistanceMeters > 0.0) {
                    predictedDistanceMeters
                } else {
                    referenceDistanceMeters
                }
            Evaluation.REFERENCE -> referenceDistanceMeters
        }
        return standardDeviationMeters(powerStdDb, at)
    }

    /**
     * Converts a power into a range of the library.
     *
     * @param power simulated power.
     * @param accessPoint access point the power was received from (its position in the map frame).
     * @param predictedDistanceMeters distance predicted by the caller, `NaN` if unknown.
     * @param sourceId identifier of the located point given to the measurement, [sourceIdOf] by default.
     * @param profile profile of the range (`RangeMeasurement.profile`), 0 by default.
     * @return measurement with the time of the power, the identifier [sourceId] and no uncertainty
     * of the position of the access point.
     */
    fun toRange(
        power: SimulatedPower,
        accessPoint: AccessPoint,
        predictedDistanceMeters: Double = Double.NaN,
        sourceId: Int = sourceIdOf(power.sourceId),
        profile: Int = 0
    ): RangeMeasurement {
        val measurement = RangeMeasurement()
        measurement.set(
            power.timestampNs,
            sourceId,
            distanceMeters(power.powerDbm),
            standardDeviationOfPower(power.powerDbm, power.reportedStdDb, predictedDistanceMeters),
            accessPoint.positionMap[0],
            accessPoint.positionMap[1],
            accessPoint.positionMap[2]
        )
        measurement.setProfile(profile)
        return measurement
    }

    /**
     * Converts a power into a simulated range, to feed the same ranges to
     * [PositionFixSimulator.fromRanges] (the fixes of the same ranges).
     *
     * @param power simulated power.
     * @param predictedDistanceMeters distance predicted by the caller, `NaN` if unknown.
     * @return range with the identifier of the access point of the power, the same timestamps, no
     * line-of-sight or outlier flags and the true distance of the power.
     */
    fun toSimulatedRange(
        power: SimulatedPower,
        predictedDistanceMeters: Double = Double.NaN
    ): SimulatedRange = SimulatedRange(
        power.sourceId,
        power.timestampNs,
        power.deliveryTimestampNs,
        distanceMeters(power.powerDbm),
        standardDeviationOfPower(power.powerDbm, power.reportedStdDb, predictedDistanceMeters),
        power.trueDistanceMeters,
        nonLineOfSight = false,
        outlier = false
    )

    companion object {
        /** Added to the number of an access point to get the source identifier of its power. */
        const val SOURCE_ID_OFFSET = 1000

        /** Default [referenceDistanceMeters], in meters (a typical distance in an office). */
        const val DEFAULT_REFERENCE_DISTANCE_METERS = 10.0

        /** Smallest standard deviation of a range, in meters. */
        const val MIN_STANDARD_DEVIATION_METERS = 0.01

        /** Natural logarithm of 10. */
        private val LN_10 = ln(10.0)

        /**
         * Gets the source identifier of the range of the power of an access point.
         *
         * @param accessPointId identifier of the access point, `ap-<number>`.
         * @return [SOURCE_ID_OFFSET] plus the number of the access point.
         */
        fun sourceIdOf(accessPointId: String): Int =
            SOURCE_ID_OFFSET + accessPointId.removePrefix("ap-").toInt()
    }

    /**
     * Distance at which the standard deviation of a range is evaluated.
     */
    enum class Evaluation {
        /** A fixed distance, [referenceDistanceMeters]. */
        REFERENCE,

        /** The distance predicted by the caller, the reference one if it is unknown. */
        PREDICTED,

        /** The distance of the measured power itself: the naive propagation, biased short. */
        MEASURED
    }
}
