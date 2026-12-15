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
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Fix
import java.util.Random
import kotlin.math.exp
import kotlin.math.sqrt

/**
 * Reusable corruptions of a list of position fixes ([HeadingAidingFixture.Fix]) for the
 * robustness scenarios of #59: outliers, bursts of outliers, a persistent non-line-of-sight
 * bias and a measurement latency.
 *
 * Every function returns a new list and leaves its input untouched; the fixes it changes are
 * copies, so the same clean list can be corrupted several ways. Offsets are in the map frame,
 * in meters, and are added to the x and y of the fix without changing its covariance (a
 * corrupted fix keeps reporting the accuracy of a clean one, which is what makes it an outlier
 * or a bias and not merely a noisier fix). Times are seconds from the start of the scenario at
 * which the fix was taken (its measurement timestamp). All of them are deterministic: the
 * random part of [nonLineOfSightBias] comes from a scenario seed through
 * [HeadingAidingFixture.INDEPENDENT_FIX_SEEDS].
 */
internal object FixCorruptions {

    /** Default latency of [delayed], in seconds. */
    const val DEFAULT_LATENCY_SECONDS = 0.5

    /** Default correlation time of the random part of [nonLineOfSightBias], in seconds. */
    const val DEFAULT_CORRELATION_SECONDS = 3.0

    /** Default standard deviation of the random part of [nonLineOfSightBias], in meters. */
    const val DEFAULT_BIAS_SIGMA_METERS = 1.0

    /**
     * Moves the first fix taken at or after a time.
     *
     * @param fixes fixes ordered by time.
     * @param timeSeconds time from which the fix is chosen, in seconds.
     * @param offsetX offset added to the map x coordinate, in meters.
     * @param offsetY offset added to the map y coordinate, in meters.
     * @return the fixes with one of them moved; unchanged if none was taken at or after the time.
     */
    fun outlier(
        fixes: List<Fix>,
        timeSeconds: Double,
        offsetX: Double,
        offsetY: Double
    ): List<Fix> = burst(fixes, timeSeconds, 1, offsetX, offsetY)

    /**
     * Moves a number of consecutive fixes, the first of them the first taken at or after a time,
     * by the same offset.
     *
     * @param fixes fixes ordered by time.
     * @param timeSeconds time from which the first fix is chosen, in seconds.
     * @param count number of consecutive fixes to move, at least 1.
     * @param offsetX offset added to the map x coordinate, in meters.
     * @param offsetY offset added to the map y coordinate, in meters.
     * @return the fixes with up to [count] of them moved.
     * @throws IllegalArgumentException if [count] is less than 1.
     */
    fun burst(
        fixes: List<Fix>,
        timeSeconds: Double,
        count: Int,
        offsetX: Double,
        offsetY: Double
    ): List<Fix> {
        require(count >= 1)
        val first = fixes.indexOfFirst { takenSeconds(it) >= timeSeconds }
        return fixes.mapIndexed { i, fix ->
            if (first >= 0 && i >= first && i < first + count) {
                moved(fix, offsetX, offsetY)
            } else {
                fix
            }
        }
    }

    /**
     * Adds to every fix taken in an interval a persistent offset that is correlated in time:
     * the constant offset plus a first order Gauss-Markov process (the same one for the whole
     * interval), as the multipath of a position that does not change much between fixes.
     *
     * @param fixes fixes ordered by time.
     * @param startSeconds start of the interval, in seconds.
     * @param durationSeconds duration of the interval, in seconds, greater than 0.
     * @param offsetX constant offset added to the map x coordinate, in meters.
     * @param offsetY constant offset added to the map y coordinate, in meters.
     * @param seed scenario seed, 1 to [HeadingAidingFixture.SEED_COUNT]; it selects the random
     * part.
     * @param correlationSeconds correlation time of the random part, in seconds, greater than 0.
     * @param sigmaMeters standard deviation of the random part of each axis, in meters, not
     * negative (0 gives a constant offset).
     * @return the fixes with those of the interval offset.
     * @throws IllegalArgumentException if an argument is out of range.
     */
    fun nonLineOfSightBias(
        fixes: List<Fix>,
        startSeconds: Double,
        durationSeconds: Double,
        offsetX: Double,
        offsetY: Double,
        seed: Long,
        correlationSeconds: Double = DEFAULT_CORRELATION_SECONDS,
        sigmaMeters: Double = DEFAULT_BIAS_SIGMA_METERS
    ): List<Fix> {
        require(durationSeconds > 0.0 && correlationSeconds > 0.0 && sigmaMeters >= 0.0)
        require(seed in 1..HeadingAidingFixture.SEED_COUNT.toLong())
        val random = Random(HeadingAidingFixture.INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()])
        var noiseX = random.nextGaussian() * sigmaMeters
        var noiseY = random.nextGaussian() * sigmaMeters
        var previous = Double.NaN
        return fixes.map { fix ->
            val t = takenSeconds(fix)
            if (t < startSeconds || t >= startSeconds + durationSeconds) {
                fix
            } else {
                if (!previous.isNaN()) {
                    val a = exp(-(t - previous) / correlationSeconds)
                    val drive = sigmaMeters * sqrt(1.0 - a * a)
                    noiseX = a * noiseX + drive * random.nextGaussian()
                    noiseY = a * noiseY + drive * random.nextGaussian()
                }
                previous = t
                moved(fix, offsetX + noiseX, offsetY + noiseY)
            }
        }
    }

    /**
     * Delays the delivery of every fix, keeping the time at which it was taken: the fix reaches
     * the pipeline later than its measurement timestamp.
     *
     * @param fixes fixes ordered by time.
     * @param latencySeconds delay of the delivery, in seconds, not negative.
     * @return the fixes with the delivery time delayed; they stay ordered.
     * @throws IllegalArgumentException if [latencySeconds] is negative.
     */
    fun delayed(fixes: List<Fix>, latencySeconds: Double = DEFAULT_LATENCY_SECONDS): List<Fix> {
        require(latencySeconds >= 0.0)
        val delayNs = (latencySeconds * HeadingAidingFixture.NANOS_PER_SECOND).toLong()
        return fixes.map {
            Fix(it.deliveryNs + delayNs, it.deliverySeconds + latencySeconds, copyOf(it.measurement))
        }
    }

    /** Time at which a fix was taken, in seconds from the start of the scenario. */
    private fun takenSeconds(fix: Fix) =
        (fix.measurement.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) *
                HeadingAidingFixture.NANOS_TO_SECONDS

    /** Copy of a fix with its position moved by an offset. */
    private fun moved(fix: Fix, offsetX: Double, offsetY: Double): Fix {
        val source = fix.measurement
        val measurement = PositionFixMeasurement()
        measurement.set(
            source.timestampNs, source.sourceId, source.x + offsetX, source.y + offsetY,
            source.height, source.covariance
        )
        return Fix(fix.deliveryNs, fix.deliverySeconds, measurement)
    }

    /** Copy of a measurement. */
    private fun copyOf(measurement: PositionFixMeasurement) =
        PositionFixMeasurement().also { it.copyFrom(measurement) }
}
