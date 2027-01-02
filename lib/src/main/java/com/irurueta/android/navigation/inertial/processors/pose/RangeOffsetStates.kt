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

package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Range offsets (systematic range errors) of a few access points, estimated together with the 15
 * error states of [PoseErrorStateKalmanFilter].
 *
 * ## Model
 *
 * A measured range is `r = ‖p − a‖ + o + noise`, with `o` the offset of the access point (for
 * example the delay of its radio chain, which Wi-Fi RTT ranging does not remove). Each offset is
 * one extra state of a block of at most [maxSlots] states. With the offset error defined as
 * `δo = o − ô` (truth minus estimate, so that the observation matrix is `+1`, not `−1`) the
 * innovation of a range, `δz = r − (ĥ + ô)` with `ĥ = ‖p̂ − a‖`, is
 *
 * ```
 * δz = H δx + δo + noise,     H = (0 0 −uᵀ 0 0)
 * ```
 *
 * where `δx` are the 15 error states of the filter (error = estimate − truth, see
 * [PoseErrorStateKalmanFilter.updateRange]). The offset dynamics, per slot, are
 *
 * - [RangeOffsetModel.RANDOM_CONSTANT]: `o_{k+1} = o_k + w`, variance added per step
 *   `S dt` with `S` = [processNoise] (m²/s);
 * - [RangeOffsetModel.GAUSS_MARKOV]: `o_{k+1} = f o_k + w` with `f = exp(−dt / τ)`, `τ` =
 *   [timeConstantSeconds], and the variance added per step `S τ (1 − f²) / 2`, whose steady state
 *   is `S τ / 2`.
 *
 * The offset states do not influence the 15 states, so `Φ_a = [[Φ, 0], [0, f I]]`.
 *
 * ## Joint covariance
 *
 * ```
 * P_a = [ P    C ]      C: 15 × n cross covariance, Σ: n × n covariance of the offsets
 *       [ Cᵀ   Σ ]
 * ```
 *
 * Only `C` and `Σ` are stored; `P` belongs to the filter and is passed to the updates, which must
 * receive it **before** its own update. Propagation is `C ← f Φ C`, `Σ ← f² Σ + Q_o` (see
 * [propagate]).
 *
 * ## Updates
 *
 * For any scalar or block measurement with observation `H_a = [H, H_o]`, innovation covariance
 * `S` and the gain `K_x` the filter applies to its 15 states (possibly with the heading row zeroed),
 * the Joseph form `P_a ← (I − K H_a) P_a (I − K H_a)ᵀ + K R Kᵀ` with the optimal offset gain
 * `K_o = g_o S⁻¹`, `g = P_a H_aᵀ = [g_x; g_o]`, reduces to
 *
 * ```
 * C ← C − g_x K_oᵀ            (independent of K_x)
 * Σ ← Σ − K_o S K_oᵀ = Σ − K_o g_oᵀ
 * ô ← ô + K_o δz
 * ```
 *
 * - [updateBlock] covers the measurements that do not observe the offsets (`H_o = 0`): the
 *   zero-velocity, zero position-displacement and position updates, with `g_x = −P[:, b]` and
 *   `g_o = −C[b, :]ᵀ` on the measured block `b`. They keep the correlation of the offsets with the
 *   other states.
 * - [updateRange] covers a range, `H_o = 1` on the slot of its access point, and updates every
 *   offset that is correlated with it.
 *
 * ## Slots
 *
 * Offsets are kept by the pair (`sourceId`, `profile`) in [maxSlots] slots: `sourceId` identifies the located
 * point and `profile` how its range was obtained (`RangeMeasurement.profile`; for example RTT and ranges converted
 * from received power), so one access point that gives two kinds of range has two independent offsets and never
 * shares a slot between them. A pair without slot takes a free one or,
 * when all are used, the least recently used one ([acquire]; "use" is the last range applied to
 * it). The dynamics of a slot are those of the model of its profile ([modelOf]). A new or recycled slot starts from its [setPrior] or, without one, from offset zero with
 * standard deviation [initialSd], uncorrelated with every other state. The offset of an evicted
 * access point is forgotten (an access point that comes back starts again from its prior).
 *
 * ## Limits
 *
 * - The offsets are not correlated with the distance clones of `FilterAugmentation`; their update
 *   keeps the first-order consistency of the clones with the gain of the filter only.
 * - With more visible access points than slots the offsets are evicted continuously and do not
 *   converge; with a prior of a tight standard deviation they behave as calibrated values.
 *
 * ## Cost
 *
 * Nothing is allocated after construction. Every operation costs `O(15 · n)` per update plus
 * `O(15² · n)` per propagation (the product `Φ C`), with `n` the occupied slots.
 *
 * The class is not thread safe.
 *
 * @property maxSlots number of slots (access points estimated at the same time), at least 1.
 * @property model dynamics of the offsets of profile 0 and of the profiles without model of their own, not
 * [RangeOffsetModel.NONE].
 * @property profileModels dynamics of the offsets of profile `k >= 1` at index `k - 1`; an element
 * [RangeOffsetModel.NONE] (a profile that does not estimate offsets, which must not be acquired) or a missing one
 * means [model].
 * @property initialSd initial standard deviation of an offset without prior, in m, positive.
 * @property processNoise power spectral density of the driving noise, in m²/s, not negative.
 * @property timeConstantSeconds time constant of the Gauss-Markov model, in s, positive.
 * @throws IllegalArgumentException if a parameter is out of range.
 */
internal class RangeOffsetStates(
    val maxSlots: Int,
    val model: RangeOffsetModel,
    val initialSd: Double,
    val processNoise: Double,
    val timeConstantSeconds: Double,
    val profileModels: List<RangeOffsetModel> = emptyList()
) {

    /**
     * Number of slots in use.
     */
    var occupiedCount: Int = 0
        private set

    /**
     * Identifier of the access point of each slot, valid while the slot is occupied.
     */
    private val sourceIds = IntArray(maxSlots)

    /**
     * Profile of the offset of each slot, valid while the slot is occupied.
     */
    private val profiles = IntArray(maxSlots)

    /**
     * Whether the dynamics of each slot are Gauss-Markov (otherwise a random constant).
     */
    private val gaussMarkov = BooleanArray(maxSlots)

    /**
     * Whether each slot holds an access point.
     */
    private val occupied = BooleanArray(maxSlots)

    /**
     * Use counter of the last range applied to each slot, to find the least recently used one.
     */
    private val lastUsed = LongArray(maxSlots)

    /**
     * Number of range updates applied to each slot since it was assigned.
     */
    private val updateCounts = IntArray(maxSlots)

    /**
     * Offset estimates `ô`, one per slot, in m.
     */
    private val estimates = DoubleArray(maxSlots)

    /**
     * Cross covariance `C` between the 15 error states (rows) and the offset errors (columns),
     * 15 × [maxSlots] row-major. Columns of free slots are zero.
     */
    private val cross = DoubleArray(STATE_SIZE * maxSlots)

    /**
     * Covariance `Σ` of the offset errors, [maxSlots] × [maxSlots] row-major. Rows and columns of
     * free slots are zero.
     */
    private val sigma = DoubleArray(maxSlots * maxSlots)

    /**
     * Identifiers of the stored priors, of which the first [priorCount] are meaningful.
     */
    private val priorIds = IntArray(MAX_PRIORS)

    /**
     * Profiles of the stored priors.
     */
    private val priorProfiles = IntArray(MAX_PRIORS)

    /**
     * Offsets of the stored priors, in m.
     */
    private val priorOffsets = DoubleArray(MAX_PRIORS)

    /**
     * Standard deviations of the stored priors, in m.
     */
    private val priorSds = DoubleArray(MAX_PRIORS)

    /**
     * Number of stored priors.
     */
    private var priorCount = 0

    /**
     * Counter of uses, increased with every range applied.
     */
    private var clock = 0L

    /**
     * Gain `K_x` term `g_x` of the update in progress, 15 × 3 row-major.
     */
    private val gx = DoubleArray(STATE_SIZE * MEASUREMENT_SIZE)

    /**
     * `g_o` of the update in progress, one row of 3 elements per slot.
     */
    private val go = DoubleArray(maxSlots * MEASUREMENT_SIZE)

    /**
     * Offset gain `K_o` of the update in progress, one row of 3 elements per slot.
     */
    private val ko = DoubleArray(maxSlots * MEASUREMENT_SIZE)

    /**
     * Scratch column of 15 elements.
     */
    private val tmp = DoubleArray(STATE_SIZE)

    init {
        require(maxSlots >= 1) { "maxSlots must be at least 1, but was $maxSlots" }
        require(model != RangeOffsetModel.NONE) { "model must not be NONE" }
        require(initialSd.isFinite() && initialSd > 0.0) { "initialSd must be finite and positive" }
        require(processNoise.isFinite() && processNoise >= 0.0) {
            "processNoise must be finite and not negative"
        }
        require(timeConstantSeconds.isFinite() && timeConstantSeconds > 0.0) {
            "timeConstantSeconds must be finite and positive"
        }
    }

    /**
     * Finds the slot of the offset of an access point and profile.
     *
     * @param sourceId identifier of the access point.
     * @param profile profile of the ranges, 0 by default.
     * @return the slot, or -1 when it has none.
     */
    fun findSlot(sourceId: Int, profile: Int = 0): Int {
        for (s in 0 until maxSlots) {
            if (occupied[s] && sourceIds[s] == sourceId && profiles[s] == profile) {
                return s
            }
        }
        return -1
    }

    /**
     * Gets the slot of an access point, assigning one when it has none: a free slot or, when all
     * are in use, the least recently used one, which is recycled (its offset is forgotten and the
     * slot starts from the prior of the new access point, uncorrelated). The slot is marked as
     * used now.
     *
     * @param sourceId identifier of the access point.
     * @param profile profile of the ranges, 0 by default.
     * @return the slot.
     */
    fun acquire(sourceId: Int, profile: Int = 0): Int {
        var slot = findSlot(sourceId, profile)
        if (slot < 0) {
            slot = freeOrLeastRecentlyUsed()
            initialise(slot, sourceId, profile)
        }
        lastUsed[slot] = ++clock
        return slot
    }

    /**
     * Dynamics of the offsets of a profile.
     *
     * @param profile profile of the ranges, 0 for the default one.
     * @return the model of the profile, or [model] when it has none of its own.
     */
    fun modelOf(profile: Int): RangeOffsetModel {
        if (profile >= 1 && profile <= profileModels.size) {
            val own = profileModels[profile - 1]
            if (own != RangeOffsetModel.NONE) {
                return own
            }
        }
        return model
    }

    /**
     * Stores the prior of the offset of an access point. It initialises the slot when the access
     * point gets one; when it already has one, the slot is re-initialised from the prior now
     * (uncorrelated with the other states). A new prior of the same access point replaces the
     * previous one.
     *
     * @param sourceId identifier of the access point.
     * @param offsetMeters offset, in m, finite.
     * @param standardDeviation standard deviation of the offset, in m, finite and positive.
     * @param profile profile of the ranges, 0 by default.
     * @return `true` when stored, `false` when the values are not valid or the table of
     * [MAX_PRIORS] priors is full.
     */
    fun setPrior(sourceId: Int, offsetMeters: Double, standardDeviation: Double, profile: Int = 0): Boolean {
        if (!offsetMeters.isFinite() || !standardDeviation.isFinite() || standardDeviation <= 0.0) {
            return false
        }
        var index = -1
        for (i in 0 until priorCount) {
            if (priorIds[i] == sourceId && priorProfiles[i] == profile) {
                index = i
                break
            }
        }
        if (index < 0) {
            if (priorCount == MAX_PRIORS) {
                return false
            }
            index = priorCount++
        }
        priorIds[index] = sourceId
        priorProfiles[index] = profile
        priorOffsets[index] = offsetMeters
        priorSds[index] = standardDeviation

        val slot = findSlot(sourceId, profile)
        if (slot >= 0) {
            initialise(slot, sourceId, profile)
        }
        return true
    }

    /**
     * Fills the estimate of an access point.
     *
     * @param sourceId identifier of the access point.
     * @param result receives the estimate; for an access point without slot it is set to offset 0
     * and standard deviation 0 with `active = false`.
     * @param profile profile of the ranges, 0 by default.
     * @return `true` when the access point has a slot.
     */
    fun getEstimate(sourceId: Int, result: RangeOffsetEstimate, profile: Int = 0): Boolean {
        val slot = findSlot(sourceId, profile)
        if (slot < 0) {
            result.set(sourceId, 0.0, 0.0, 0, false, profile)
            return false
        }
        result.set(
            sourceId,
            estimates[slot],
            sqrt(max(0.0, sigma[slot * maxSlots + slot])),
            updateCounts[slot],
            true,
            profile
        )
        return true
    }

    /**
     * Offset a range of an access point would be corrected with: its estimate or, without slot,
     * its prior (zero by default). Nothing is assigned.
     *
     * @param sourceId identifier of the access point.
     * @param profile profile of the ranges, 0 by default.
     * @return the offset, in m.
     */
    fun offsetOf(sourceId: Int, profile: Int = 0): Double {
        val slot = findSlot(sourceId, profile)
        if (slot >= 0) {
            return estimates[slot]
        }
        val prior = findPrior(sourceId, profile)
        return if (prior >= 0) priorOffsets[prior] else 0.0
    }

    /**
     * Variance of the offset of an access point: that of its slot or, without slot, the one a new
     * slot would start with. Nothing is assigned.
     *
     * @param sourceId identifier of the access point.
     * @param profile profile of the ranges, 0 by default.
     * @return the variance, in m².
     */
    fun varianceOf(sourceId: Int, profile: Int = 0): Double {
        val slot = findSlot(sourceId, profile)
        if (slot >= 0) {
            return sigma[slot * maxSlots + slot]
        }
        val prior = findPrior(sourceId, profile)
        return if (prior >= 0) priorSds[prior] * priorSds[prior] else initialSd * initialSd
    }

    /**
     * Covariance of the observation of a range with the offset of its access point,
     * `H C[:, slot]` with `H = (0 0 −uᵀ 0 0)`.
     *
     * @param slot slot of the access point, or -1 when it has none.
     * @param unit unit vector `u` from the access point to the device, at least 3 elements.
     * @return the product, in m², zero for slot -1.
     */
    fun rangeCross(slot: Int, unit: DoubleArray): Double {
        if (slot < 0) {
            return 0.0
        }
        var sum = 0.0
        for (c in 0 until MEASUREMENT_SIZE) {
            sum -= unit[c] * cross[(POSITION_INDEX + c) * maxSlots + slot]
        }
        return sum
    }

    /**
     * Gets an element of the cross covariance `C`.
     *
     * @param row error state, 0 to 14.
     * @param slot slot, or -1 which reads zero.
     * @return the covariance.
     */
    fun getCross(row: Int, slot: Int): Double =
        if (slot < 0) 0.0 else cross[row * maxSlots + slot]

    /**
     * Gets an element of the covariance of the offsets `Σ`.
     *
     * @param slotA first slot.
     * @param slotB second slot.
     * @return the covariance, in m².
     */
    fun getSigma(slotA: Int, slotB: Int): Double = sigma[slotA * maxSlots + slotB]

    /**
     * Frees every slot, which forgets the offsets and their covariance (the priors are kept). To
     * be called when the covariance of the filter is rebuilt, since the cross covariances cannot
     * be recovered.
     */
    fun invalidate() {
        cross.fill(0.0)
        sigma.fill(0.0)
        estimates.fill(0.0)
        occupied.fill(false)
        updateCounts.fill(0)
        lastUsed.fill(0L)
        occupiedCount = 0
        clock = 0L
    }

    /**
     * Clears the cross covariance between some of the 15 error states and every offset, when the
     * filter replaces those states by an independent estimate.
     *
     * @param firstRow first error state.
     * @param count number of consecutive error states.
     */
    fun clearCrossRows(firstRow: Int, count: Int) {
        for (i in firstRow until firstRow + count) {
            for (s in 0 until maxSlots) {
                cross[i * maxSlots + s] = 0.0
            }
        }
    }

    /**
     * Adds a multiple of the cross covariance of one of the 15 error states to that of another,
     * `C[target] ← C[target] + factor · C[source]`: the part of a linear change of variables of the
     * error states that falls on the cross covariance.
     *
     * @param target error state whose row changes.
     * @param source error state whose row is added.
     * @param factor multiple of the source row.
     */
    fun addScaledCrossRow(target: Int, source: Int, factor: Double) {
        val m = maxSlots
        for (c in 0 until m) {
            cross[target * m + c] += factor * cross[source * m + c]
        }
    }

    /**
     * Rotates the cross covariance rows of the horizontal pair of error states that starts at
     * [first] by the rotation `[[cos, −sin], [sin, cos]]`: the part of a rotation of the
     * horizontal error components that falls on the cross covariance.
     *
     * @param first index of the north component of the pair.
     * @param sin sine of the rotation.
     * @param cos cosine of the rotation.
     */
    fun rotateCrossRows(first: Int, sin: Double, cos: Double) {
        val m = maxSlots
        for (c in 0 until m) {
            val north = cross[first * m + c]
            val east = cross[(first + 1) * m + c]
            cross[first * m + c] = cos * north - sin * east
            cross[(first + 1) * m + c] = sin * north + cos * east
        }
    }

    /**
     * Expresses the cross covariance in a rotated navigation frame: `C ← diag(C_r, C_r, C_r, I, I) C`,
     * with `C_r` the rotation, on the attitude, velocity and position rows. The offsets are scalar
     * range errors, so `ô`, `Σ` and the priors do not depend on the frame. Nothing is allocated.
     *
     * `PoseErrorStateKalmanFilter.rotateFrame` calls it, do not call it again after that.
     *
     * @param rotation rotation matrix `C_r`, 9 elements row-major. Not modified.
     * @throws IllegalArgumentException if [rotation] does not have 9 elements.
     */
    fun transform(rotation: DoubleArray) {
        require(rotation.size == MEASUREMENT_SIZE * MEASUREMENT_SIZE) {
            "rotation must have 9 elements"
        }
        for (block in ATTITUDE_INDEX..POSITION_INDEX step MEASUREMENT_SIZE) {
            for (s in 0 until maxSlots) {
                rotateTriple(cross, block * maxSlots + s, maxSlots, rotation)
            }
        }
    }

    /**
     * Propagates the offsets over one step: `C ← f Φ C`, `Σ ← f_a f_b Σ + Q_o`, `ô ← f ô`, with `f = 1`
     * and `Q_o = S dt` for [RangeOffsetModel.RANDOM_CONSTANT], and `f = exp(−dt/τ)` and
     * `Q_o = S τ (1 − f²) / 2` for [RangeOffsetModel.GAUSS_MARKOV], the model being that of each slot
     * ([modelOf] of its profile; `f_a`, `f_b` are those of the two slots of an element of `Σ`).
     *
     * @param phi transition matrix `Φ` of the 15 states, 15 × 15 row-major.
     * @param dt step, in seconds, positive.
     */
    fun propagate(phi: DoubleArray, dt: Double) {
        if (occupiedCount == 0) {
            return
        }
        val markovDecay = exp(-dt / timeConstantSeconds)
        val markovNoise = processNoise * timeConstantSeconds * (1.0 - markovDecay * markovDecay) * 0.5
        val constantNoise = processNoise * dt

        for (s in 0 until maxSlots) {
            if (!occupied[s]) {
                continue
            }
            val decay = if (gaussMarkov[s]) markovDecay else 1.0
            for (i in 0 until STATE_SIZE) {
                var sum = 0.0
                for (j in 0 until STATE_SIZE) {
                    sum += phi[i * STATE_SIZE + j] * cross[j * maxSlots + s]
                }
                tmp[i] = sum * decay
            }
            for (i in 0 until STATE_SIZE) {
                cross[i * maxSlots + s] = tmp[i]
            }
            estimates[s] *= decay
        }
        for (a in 0 until maxSlots) {
            if (!occupied[a]) {
                continue
            }
            val decayA = if (gaussMarkov[a]) markovDecay else 1.0
            for (b in 0 until maxSlots) {
                if (occupied[b]) {
                    val decayB = if (gaussMarkov[b]) markovDecay else 1.0
                    sigma[a * maxSlots + b] *= decayA * decayB
                }
            }
            sigma[a * maxSlots + a] += if (gaussMarkov[a]) markovNoise else constantNoise
        }
    }

    /**
     * Applies a measurement of the 15 states that does not observe the offsets (`H = −I` on the
     * block of [size] states starting at [offset]) to the offsets, see the class documentation.
     *
     * @param offset first measured state (3 for velocity, 6 for position).
     * @param size number of measured components, 2 or 3.
     * @param p covariance `P` of the filter **before** the update, 15 × 15 and symmetric.
     * @param innovationInverse inverse `S⁻¹` of the innovation covariance, 3 × 3 row-major (the
     * leading [size] × [size] block is used).
     * @param innovation innovation `δz`, at least [size] elements.
     */
    fun updateBlock(
        offset: Int,
        size: Int,
        p: Matrix,
        innovationInverse: DoubleArray,
        innovation: DoubleArray
    ) {
        if (occupiedCount == 0) {
            return
        }
        val pBuffer = p.buffer
        for (i in 0 until STATE_SIZE) {
            for (m in 0 until size) {
                gx[i * MEASUREMENT_SIZE + m] = -pBuffer[i * STATE_SIZE + offset + m]
            }
        }
        for (s in 0 until maxSlots) {
            if (!occupied[s]) {
                continue
            }
            for (m in 0 until size) {
                go[s * MEASUREMENT_SIZE + m] = -cross[(offset + m) * maxSlots + s]
            }
            for (m in 0 until size) {
                var sum = 0.0
                for (k in 0 until size) {
                    sum += go[s * MEASUREMENT_SIZE + k] * innovationInverse[k * MEASUREMENT_SIZE + m]
                }
                ko[s * MEASUREMENT_SIZE + m] = sum
            }
        }
        apply(size, innovation)
    }

    /**
     * Applies a range to the offsets: `H_a = [(0 0 −uᵀ 0 0), e_slot]`, with `g_x = P Hᵀ + C e_slot`
     * supplied by the caller, `g_o = Cᵀ Hᵀ + Σ e_slot`, so the filter and the offsets use the same
     * gain. Every offset correlated with the range is corrected, and the slot counts the update.
     *
     * @param slot slot of the access point of the range.
     * @param unit unit vector `u` from the access point to the device, at least 3 elements.
     * @param gainTerm `g_x`, 15 elements, computed before the update of `P`.
     * @param innovationVariance innovation variance `S` of the range, in m², positive.
     * @param innovation innovation already corrected with the estimated offset, `δz = r − ĥ − ô`.
     */
    fun updateRange(
        slot: Int,
        unit: DoubleArray,
        gainTerm: DoubleArray,
        innovationVariance: Double,
        innovation: Double
    ) {
        for (i in 0 until STATE_SIZE) {
            gx[i * MEASUREMENT_SIZE] = gainTerm[i]
        }
        val inverse = 1.0 / innovationVariance
        for (s in 0 until maxSlots) {
            if (!occupied[s]) {
                continue
            }
            var dot = sigma[s * maxSlots + slot]
            for (c in 0 until MEASUREMENT_SIZE) {
                dot -= unit[c] * cross[(POSITION_INDEX + c) * maxSlots + s]
            }
            go[s * MEASUREMENT_SIZE] = dot
            ko[s * MEASUREMENT_SIZE] = dot * inverse
        }
        tmp[0] = innovation
        apply(1, tmp)
        updateCounts[slot]++
    }

    /**
     * Applies a range that does not observe any offset (`H = (0 0 −uᵀ 0 0)`, no offset column) to
     * the offsets: `g_x = P Hᵀ`, `g_o = Cᵀ Hᵀ` and `K_o = g_o / S`, the scalar form of
     * [updateBlock]. It is what keeps the joint covariance consistent when a range without offset
     * state (a profile that does not estimate offsets) is applied while other offsets exist.
     *
     * @param unit unit vector `u` from the located point to the device, at least 3 elements.
     * @param p covariance `P` of the filter **before** the update, 15 × 15 row-major and symmetric.
     * @param innovationVariance innovation variance `S` of the range, in m², positive.
     * @param innovation innovation `δz = r − ĥ`.
     */
    fun updateRangeWithoutOffset(
        unit: DoubleArray,
        p: DoubleArray,
        innovationVariance: Double,
        innovation: Double
    ) {
        if (occupiedCount == 0) {
            return
        }
        for (i in 0 until STATE_SIZE) {
            var sum = 0.0
            for (c in 0 until MEASUREMENT_SIZE) {
                sum -= p[i * STATE_SIZE + POSITION_INDEX + c] * unit[c]
            }
            gx[i * MEASUREMENT_SIZE] = sum
        }
        val inverse = 1.0 / innovationVariance
        for (s in 0 until maxSlots) {
            if (!occupied[s]) {
                continue
            }
            var dot = 0.0
            for (c in 0 until MEASUREMENT_SIZE) {
                dot -= unit[c] * cross[(POSITION_INDEX + c) * maxSlots + s]
            }
            go[s * MEASUREMENT_SIZE] = dot
            ko[s * MEASUREMENT_SIZE] = dot * inverse
        }
        tmp[0] = innovation
        apply(1, tmp)
    }

    /**
     * Applies `C ← C − g_x K_oᵀ`, `Σ ← Σ − K_o g_oᵀ` and `ô ← ô + K_o δz` with the buffers
     * [gx], [go] and [ko] already filled, symmetrising `Σ`.
     *
     * @param size number of components of the measurement.
     * @param innovation innovation, [size] elements.
     */
    private fun apply(size: Int, innovation: DoubleArray) {
        for (s in 0 until maxSlots) {
            if (!occupied[s]) {
                continue
            }
            for (i in 0 until STATE_SIZE) {
                var sum = 0.0
                for (m in 0 until size) {
                    sum += gx[i * MEASUREMENT_SIZE + m] * ko[s * MEASUREMENT_SIZE + m]
                }
                cross[i * maxSlots + s] -= sum
            }
            var correction = 0.0
            for (m in 0 until size) {
                correction += ko[s * MEASUREMENT_SIZE + m] * innovation[m]
            }
            estimates[s] += correction
        }
        for (a in 0 until maxSlots) {
            if (!occupied[a]) {
                continue
            }
            for (b in a until maxSlots) {
                if (!occupied[b]) {
                    continue
                }
                var sum = 0.0
                for (m in 0 until size) {
                    sum += ko[a * MEASUREMENT_SIZE + m] * go[b * MEASUREMENT_SIZE + m] +
                            ko[b * MEASUREMENT_SIZE + m] * go[a * MEASUREMENT_SIZE + m]
                }
                val value = sigma[a * maxSlots + b] - 0.5 * sum
                sigma[a * maxSlots + b] = value
                sigma[b * maxSlots + a] = value
            }
        }
    }

    /**
     * Finds a free slot or, when there is none, the least recently used one.
     *
     * @return the slot.
     */
    private fun freeOrLeastRecentlyUsed(): Int {
        var oldest = 0
        for (s in 0 until maxSlots) {
            if (!occupied[s]) {
                return s
            }
            if (lastUsed[s] < lastUsed[oldest]) {
                oldest = s
            }
        }
        return oldest
    }

    /**
     * Starts a slot for an access point and profile: prior (or zero and [initialSd]), uncorrelated.
     *
     * @param slot slot to initialise.
     * @param sourceId identifier of the access point.
     * @param profile profile of the ranges.
     */
    private fun initialise(slot: Int, sourceId: Int, profile: Int) {
        if (!occupied[slot]) {
            occupied[slot] = true
            occupiedCount++
        }
        sourceIds[slot] = sourceId
        profiles[slot] = profile
        gaussMarkov[slot] = modelOf(profile) == RangeOffsetModel.GAUSS_MARKOV
        updateCounts[slot] = 0
        for (i in 0 until STATE_SIZE) {
            cross[i * maxSlots + slot] = 0.0
        }
        for (b in 0 until maxSlots) {
            sigma[slot * maxSlots + b] = 0.0
            sigma[b * maxSlots + slot] = 0.0
        }
        val prior = findPrior(sourceId, profile)
        if (prior >= 0) {
            estimates[slot] = priorOffsets[prior]
            sigma[slot * maxSlots + slot] = priorSds[prior] * priorSds[prior]
        } else {
            estimates[slot] = 0.0
            sigma[slot * maxSlots + slot] = initialSd * initialSd
        }
    }

    /**
     * Finds the prior of an access point and profile.
     *
     * @param sourceId identifier of the access point.
     * @param profile profile of the ranges.
     * @return index in the prior table, or -1.
     */
    private fun findPrior(sourceId: Int, profile: Int): Int {
        for (i in 0 until priorCount) {
            if (priorIds[i] == sourceId && priorProfiles[i] == profile) {
                return i
            }
        }
        return -1
    }

    companion object {
        /**
         * Number of priors that can be stored.
         */
        const val MAX_PRIORS = 32

        /**
         * Identifier meaning "no access point": a range with it does not use offset states.
         */
        const val NO_SOURCE = Int.MIN_VALUE

        private const val STATE_SIZE = PoseErrorStateKalmanFilter.STATE_SIZE

        /**
         * Index of the first attitude error state `δψ` of the filter.
         */
        private const val ATTITUDE_INDEX = PoseErrorStateKalmanFilter.ATTITUDE_INDEX

        private const val POSITION_INDEX = PoseErrorStateKalmanFilter.POSITION_INDEX

        private const val MEASUREMENT_SIZE = 3
    }
}
