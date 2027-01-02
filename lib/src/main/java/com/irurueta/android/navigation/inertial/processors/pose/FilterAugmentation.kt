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

/**
 * Augmentation of the 15-state error-state Kalman filter with a few extra error states, used to
 * obtain covariances that involve positions at two different instants (distance between two
 * marked points) and the uncertainty of an accumulated quantity (path length).
 *
 * ## Augmented states
 *
 * The filter keeps the 15 error states `δx` with covariance `P`. This class adds `m` augmented
 * error states `δa` and keeps their joint covariance with the filter:
 *
 * ```
 * P_a = [ P    C ]      C: 15 × m cross covariance, Σ: m × m covariance of the augmented states
 *       [ Cᵀ   Σ ]
 * ```
 *
 * Only `C` and `Σ` are stored: `P` belongs to the filter and is passed to [propagate], [update]
 * and [getDisplacementCovariance] when needed. The augmented states live in four slots:
 *
 * - [START], [END] and [ROLLING]: *clones* of the position error `δp` (states 6 to 8) taken at
 *   a mark with [cloneCurrentPosition]. A clone has no dynamics and no noise: after the mark
 *   `δa = δp(t_mark)` stays constant, and only its correlation with the evolving states changes.
 *   At the mark `C = P[:, 6..8]`, `Σ = P[6..8, 6..8]`, and the cross terms with every other active
 *   augmented state are `Σ[a, b] = C[6..8, b]`.
 * - [PATH]: the error `δs` of the path length `s`, one state, whose dynamics are
 *   `δs_{k+1} = δs_k + g δx_k` with a row `g` (1 × 15) supplied with [setPathStep] (in velocity
 *   mode `g = [0, τ u_vᵀ, 0, 0, 0]` with `u_v = v̂/‖v̂‖`). It starts at exactly zero at the mark, so
 *   its variance and cross covariance are zero.
 *
 * The slots that are in use are *active*; the columns of inactive slots are zero and are skipped
 * in every product, so the cost depends on the number of active columns, not on the configured
 * ones.
 *
 * ## Propagation
 *
 * With `Φ_a = [[Φ, 0], [G, I]]`, `G` the `m × 15` matrix that is zero except for the row `g` of
 * the path state, and `Q_a = diag(Q, 0)`, the filter propagates
 * `P_a ← Φ_a (P_a + Q_a/2) Φ_aᵀ + Q_a/2`. Writing `P̃ = P + Q/2` and expanding the blocks:
 *
 * ```
 * C ← Φ C                     (clone columns)
 * C_s ← Φ (C_s + P̃ gᵀ)       (path column s)
 * Σ_ab ← Σ_ab                 (clone block, unchanged)
 * Σ_sb ← Σ_sb + g C_b          (and symmetrically Σ_bs), for every active column b
 * Σ_ss ← Σ_ss + 2 g C_s + g P̃ gᵀ
 * ```
 *
 * where all right-hand sides use the values *before* the step. Hence [propagate] must be given the
 * covariance `P` of the filter before its own propagation.
 *
 * ## Update
 *
 * A measurement `δz = H δx + noise` with `H = −I` on a 3-element block of the states, noise
 * variance `r` per axis and innovation covariance `S = P_bb + r I`, has the gain
 * `K = −P[:, block] S⁻¹`. The filter applies `K_x` (the first 15 rows) after zeroing the row of
 * the heading state (a consider state: heading is not observable from zero updates). The
 * augmented rows are `K_a = −C[block, :]ᵀ S⁻¹` (`m × 3`). With `A = I − K_x H`
 * (`A = I + K_x E`, `E` selecting the block columns) and `B = −K_a H` (`m × 15`, the entries of
 * `K_a` on the block columns), the Joseph form `P_a ← M P_a Mᵀ + K R Kᵀ` with
 * `M = [[A, 0], [B, I]]` is reduced to:
 *
 * ```
 * C' = A (C + P Bᵀ) + r K_x K_aᵀ
 * Σ' = Σ + B C + Cᵀ Bᵀ + B P Bᵀ + r K_a K_aᵀ
 * â ← â + K_a δz
 * ```
 *
 * A position update of the filter measures only the first 2 or 3 states of the position block
 * and has a full noise covariance `R` instead of `r I`. The reduction is the same with
 * `S = P_bb + R`, sums over the measured components only, and `R` in place of `r`:
 *
 * ```
 * C' = A (C + P Bᵀ) + K_x R K_aᵀ
 * Σ' = Σ + B C + Cᵀ Bᵀ + B P Bᵀ + K_a R K_aᵀ
 * ```
 *
 * It is the second overload of [update]; there the filter may keep the heading row of `K_x`.
 *
 * The gain `K_x` actually applied by the filter, with the heading row zeroed, must be used in `A`:
 * the Joseph form is valid for any gain, but only if it is the one used to correct the state.
 * Using the optimal gain instead would claim a heading correction the filter never makes and
 * make `C` inconsistent with `P`. The augmented gain `K_a` is not zeroed: the clones carry no
 * heading state.
 *
 * ## Alignment of a map and turns of the frame
 *
 * A clone is a point of the start frame. When the filter receives the uncertainty of a map
 * alignment (a yaw error about a pivot and a translation), [addAlignmentUncertainty] gives the
 * clones their share, so that a later position fix corrects the clones and the current position
 * together. When the nominal state is turned about the down axis by a finite angle,
 * [rotateCrossRows] and [rotateClones] turn the horizontal components of the errors in `C` and
 * `Σ` (`PoseErrorStateKalmanFilter.rotateHorizontalErrors`).
 *
 * When the local frame itself is replaced by a rotated one (`PoseErrorStateKalmanFilter.rotateFrame`),
 * [transform] turns everything that is expressed in it.
 *
 * ## Estimates
 *
 * [estimates] holds one value per column, accumulated as `â ← â + K_a δz` at every [update], in
 * the same convention as the corrections of the filter. A clone is seeded with the estimate given
 * to [cloneCurrentPosition] (zero by default).
 *
 * ## Storage
 *
 * The covariance `P` is received as a [Matrix]. Its products are written on [Matrix.getBuffer],
 * which costs the same as a `DoubleArray`, while [Matrix.getElementAt] in the inner loops of a
 * 15 × 15 product is about 25% slower. The buffer is column-major, but `P` is symmetric (the filter
 * symmetrises it after every step), so `row * 15 + column` reads the same element.
 *
 * ## Cost
 *
 * No method allocates. With `m` active columns a propagation costs about `15² · m`
 * multiplications (the product `Φ C`) plus `15² ` more for the path column, and an update about
 * `15 · 3 · m + m² · 9`, against `15³` of the filter itself.
 *
 * The class is not thread safe.
 */
internal class FilterAugmentation {

    /**
     * Number of configured augmented columns `m`.
     */
    var columnCount: Int = 0
        private set

    /**
     * Whether the joint covariance is meaningful. It is `true` after [configure] and becomes
     * `false` after [invalidate] (the covariance `P` of the filter was rebuilt, so the cross
     * covariances are lost) until a slot is cloned again.
     */
    var valid: Boolean = true
        private set

    /**
     * Estimates of the augmented states, one per column, accumulated by [update]. Only the first
     * [columnCount] elements are meaningful.
     */
    val estimates = DoubleArray(MAX_COLUMNS)

    /**
     * Cross covariance `C` between the 15 error states (rows) and the augmented states (columns),
     * 15 × [columnCount] row-major, with the storage of [MAX_COLUMNS] columns allocated.
     */
    private val cross = DoubleArray(STATE_SIZE * MAX_COLUMNS)

    /**
     * Covariance `Σ` of the augmented states, [columnCount] × [columnCount] row-major and symmetric,
     * with the storage of [MAX_COLUMNS] columns allocated.
     */
    private val sigma = DoubleArray(MAX_COLUMNS * MAX_COLUMNS)

    /**
     * First column of each slot ([START], [END], [ROLLING] and [PATH]), or -1 when the slot is not
     * configured. Set by [configure].
     */
    private val offsets = IntArray(SLOT_COUNT) { -1 }

    /**
     * Whether each slot, indexed by slot, has been cloned and is in use. Set by [cloneCurrentPosition]
     * and cleared by [release] and [invalidate].
     */
    private val active = BooleanArray(SLOT_COUNT)

    /**
     * Columns of the active slots in slot order, of which the first [activeCount] elements are
     * meaningful. Rebuilt whenever a slot is activated or released, so that every product skips the
     * inactive columns.
     */
    private val activeColumns = IntArray(MAX_COLUMNS)

    /**
     * Number of active augmented columns, that is, of valid elements of [activeColumns].
     */
    private var activeCount = 0

    /**
     * Row `g` that drives the path state (15 elements), used by [propagate] while [hasPathStep] is
     * `true`. Set by [setPathStep].
     */
    private val pathStep = DoubleArray(STATE_SIZE)

    /**
     * Whether [pathStep] has been set and is used by [propagate]. Cleared by [clearPathStep] and
     * [invalidate].
     */
    private var hasPathStep = false

    /**
     * Scratch vector of 15 elements for the cross covariance columns of [update] and
     * [applyPathChord].
     */
    private val tmp = DoubleArray(STATE_SIZE)

    /**
     * Scratch vector of 15 elements holding `(P + Q/2) gᵀ` in [propagate].
     */
    private val tmp2 = DoubleArray(STATE_SIZE)

    /**
     * Scratch dot products per augmented column, indexed by column: `g C_b` in [propagate] and the
     * projections on the chord direction in [applyPathChord].
     */
    private val columnDots = DoubleArray(MAX_COLUMNS)

    /**
     * Augmented gain `K_a = −C[block, :]ᵀ S⁻¹` of the update in progress, one row of 3 elements per
     * column (row-major, indexed by column).
     */
    private val augmentedGain = DoubleArray(MAX_COLUMNS * MEASUREMENT_SIZE)

    /**
     * Product `P Bᵀ` of the update in progress, 15 × [columnCount] row-major, with the storage of
     * [MAX_COLUMNS] columns allocated.
     */
    private val pbt = DoubleArray(STATE_SIZE * MAX_COLUMNS)

    /** Product `R K_aᵀ` of one augmented column in the update with a full noise covariance. */
    private val noiseGain = DoubleArray(MEASUREMENT_SIZE)

    /**
     * Configures the columns and clears everything. Slots are laid out in the order
     * [START], [END], [ROLLING], [PATH], skipping those not requested.
     *
     * @param startEnd whether the [START] and [END] clones (6 columns) are available.
     * @param rolling whether the [ROLLING] clone (3 columns) is available.
     * @param path whether the [PATH] state (1 column) is available.
     */
    fun configure(startEnd: Boolean, rolling: Boolean, path: Boolean) {
        var next = 0
        offsets.fill(-1)
        if (startEnd) {
            offsets[START] = next
            offsets[END] = next + CLONE_SIZE
            next += 2 * CLONE_SIZE
        }
        if (rolling) {
            offsets[ROLLING] = next
            next += CLONE_SIZE
        }
        if (path) {
            offsets[PATH] = next
            next += 1
        }
        columnCount = next
        clearAll()
        valid = true
    }

    /**
     * Gets the first column of a slot.
     *
     * @param slot one of [START], [END], [ROLLING] or [PATH].
     * @return the first column of the slot or -1 when the slot is not configured.
     */
    fun getColumn(slot: Int): Int = offsets[slot]

    /**
     * Indicates whether a slot is in use.
     *
     * @param slot one of [START], [END], [ROLLING] or [PATH].
     * @return `true` when the slot is active.
     */
    fun isActive(slot: Int): Boolean = active[slot]

    /**
     * Clones the current position error into a slot. The columns of the slot are overwritten by
     * `C = P[:, 6..8]`, `Σ = P[6..8, 6..8]` and the cross terms with every other active augmented
     * state `Σ[a, b] = C[6..8, b]`. For [PATH] the state is activated at exactly zero (no
     * covariance), and [p] and [positionEstimate] are ignored.
     *
     * @param slot one of [START], [END], [ROLLING] or [PATH].
     * @param p covariance `P` of the filter, 15 × 15 and symmetric.
     * @param positionEstimate 3 elements that seed the estimates of the clone, or `null` for zero.
     * @return `true` when done, `false` when the slot is not configured.
     */
    fun cloneCurrentPosition(slot: Int, p: Matrix, positionEstimate: DoubleArray? = null): Boolean {
        val offset = offsets[slot]
        if (offset < 0) {
            return false
        }
        val pBuffer = p.buffer
        val size = if (slot == PATH) 1 else CLONE_SIZE
        val m = columnCount

        // cross terms with the other active states are read before the slot columns change
        clearColumns(offset, size)
        if (slot != PATH) {
            for (i in 0 until CLONE_SIZE) {
                val row = POSITION_INDEX + i
                for (j in 0 until STATE_SIZE) {
                    cross[j * m + offset + i] = pBuffer[j * STATE_SIZE + POSITION_INDEX + i]
                }
                for (j in 0 until CLONE_SIZE) {
                    sigma[(offset + i) * m + offset + j] =
                        pBuffer[row * STATE_SIZE + POSITION_INDEX + j]
                }
                for (k in 0 until activeCount) {
                    val b = activeColumns[k]
                    if (b < offset || b >= offset + size) {
                        val value = cross[row * m + b]
                        sigma[(offset + i) * m + b] = value
                        sigma[b * m + offset + i] = value
                    }
                }
                estimates[offset + i] = positionEstimate?.get(i) ?: 0.0
            }
        } else {
            estimates[offset] = 0.0
        }
        active[slot] = true
        valid = true
        rebuildActiveColumns()
        return true
    }

    /**
     * Releases a slot: its columns are cleared and skipped from now on.
     *
     * @param slot one of [START], [END], [ROLLING] or [PATH].
     */
    fun release(slot: Int) {
        val offset = offsets[slot]
        if (offset < 0) {
            return
        }
        clearColumns(offset, if (slot == PATH) 1 else CLONE_SIZE)
        active[slot] = false
        if (slot == PATH) {
            clearPathStep()
        }
        rebuildActiveColumns()
    }

    /**
     * Clears the cross covariance `C` between some of the 15 error states and every augmented
     * state. It keeps the joint covariance consistent when the filter replaces those states by an
     * independent estimate (see `PoseErrorStateKalmanFilter.reinitialisePosition`): the new
     * values are uncorrelated with the clones and with the path state, which keep their own
     * covariance `Σ` and estimates.
     *
     * @param firstRow index of the first error state whose cross covariance is cleared.
     * @param count number of consecutive error states to clear.
     */
    fun clearCrossRows(firstRow: Int, count: Int) {
        val m = columnCount
        for (i in firstRow until firstRow + count) {
            for (c in 0 until m) {
                cross[i * m + c] = 0.0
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
        val m = columnCount
        for (c in 0 until m) {
            cross[target * m + c] += factor * cross[source * m + c]
        }
    }

    /**
     * Shares the uncertainty of a map alignment with the active clones. See
     * `PoseErrorStateKalmanFilter.addAlignmentUncertainty`: a yaw error `ε` of variance
     * [yawVariance] moves the 15 states by `ε j` and the augmented states by `ε j_a`, and a
     * translation error of variance [translationVariance] per horizontal axis moves the
     * horizontal position and every position clone alike. Hence
     *
     * ```
     * C ← C + σ_yaw² j j_aᵀ + σ_t² (position rows, same axis of every clone)
     * Σ ← Σ + σ_yaw² j_a j_aᵀ + σ_t² (same horizontal axis of every pair of clones)
     * ```
     *
     * @param yawVariance variance of the yaw of the alignment, in rad².
     * @param sensitivity sensitivity `j` of the 15 error states to the yaw error.
     * @param augmentedSensitivity sensitivity `j_a` of every augmented column (for a clone at
     * `a`, `ẑ × (a − pivot)`; zero for the path state and for inactive columns).
     * @param translationVariance variance of the translation per horizontal axis, in m².
     */
    fun addAlignmentUncertainty(
        yawVariance: Double,
        sensitivity: DoubleArray,
        augmentedSensitivity: DoubleArray,
        translationVariance: Double
    ) {
        val m = columnCount
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            val ja = augmentedSensitivity[a]
            for (r in 0 until STATE_SIZE) {
                cross[r * m + a] += yawVariance * sensitivity[r] * ja
            }
            for (l in 0 until activeCount) {
                val b = activeColumns[l]
                sigma[a * m + b] += yawVariance * ja * augmentedSensitivity[b]
            }
        }
        for (slot in START..ROLLING) {
            val offset = offsets[slot]
            if (offset < 0 || !active[slot]) {
                continue
            }
            for (i in 0 until HORIZONTAL_SIZE) {
                cross[(POSITION_INDEX + i) * m + offset + i] += translationVariance
                for (other in START..ROLLING) {
                    val otherOffset = offsets[other]
                    if (otherOffset >= 0 && active[other]) {
                        sigma[(offset + i) * m + otherOffset + i] += translationVariance
                    }
                }
            }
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
        val m = columnCount
        for (c in 0 until m) {
            val north = cross[first * m + c]
            val east = cross[(first + 1) * m + c]
            cross[first * m + c] = cos * north - sin * east
            cross[(first + 1) * m + c] = sin * north + cos * east
        }
    }

    /**
     * Rotates the horizontal components of every active position clone by the rotation
     * `[[cos, −sin], [sin, cos]]` in the cross covariance `C` (columns) and in `Σ` (rows and
     * columns): the clones are vectors of the frame that was rotated.
     *
     * @param sin sine of the rotation.
     * @param cos cosine of the rotation.
     */
    fun rotateClones(sin: Double, cos: Double) {
        val m = columnCount
        for (slot in START..ROLLING) {
            val offset = offsets[slot]
            if (offset < 0 || !active[slot]) {
                continue
            }
            val n = offset
            val e = offset + 1
            for (r in 0 until STATE_SIZE) {
                val north = cross[r * m + n]
                val east = cross[r * m + e]
                cross[r * m + n] = cos * north - sin * east
                cross[r * m + e] = sin * north + cos * east
            }
            for (b in 0 until m) {
                val north = sigma[n * m + b]
                val east = sigma[e * m + b]
                sigma[n * m + b] = cos * north - sin * east
                sigma[e * m + b] = sin * north + cos * east
            }
            for (b in 0 until m) {
                val north = sigma[b * m + n]
                val east = sigma[b * m + e]
                sigma[b * m + n] = cos * north - sin * east
                sigma[b * m + e] = sin * north + cos * east
            }
        }
    }

    /**
     * Expresses the augmented states in a rotated navigation frame, `p' = C p + t`: the joint
     * covariance becomes `T_a P_a T_aᵀ` with `T_a = diag(C, C, C, I, I, C_clones, 1)`, that is,
     *
     * ```
     * C' = diag(C, C, C, I, I) C diag(C, C, C, 1)        (a C per active clone, 1 for the path)
     * Σ' = diag(C, C, C, 1) Σ diag(Cᵀ, Cᵀ, Cᵀ, 1)
     * ```
     *
     * The estimates of the clones are errors of positions and turn with `C`; a translation does not
     * change an error, and this class stores no position (the marks belong to the caller), so `t` is
     * not an argument. The path length and its estimate are scalars and do not change. The path row
     * `g` set by [setPathStep] multiplies the errors of the frame, so it becomes `g Tᵀ`. Distances
     * between clones and their variances are unchanged. The estimate a caller seeded with
     * [cloneCurrentPosition] is turned too. Nothing is allocated.
     *
     * `PoseErrorStateKalmanFilter.rotateFrame` calls it, do not call it again after that.
     *
     * @param rotation rotation matrix `C`, 9 elements row-major. Not modified.
     * @throws IllegalArgumentException if [rotation] does not have 9 elements.
     */
    fun transform(rotation: DoubleArray) {
        require(rotation.size == CLONE_SIZE * CLONE_SIZE) { "rotation must have 9 elements" }
        for (block in ATTITUDE_INDEX..POSITION_INDEX step CLONE_SIZE) {
            rotateTriple(pathStep, block, 1, rotation)
        }
        val m = columnCount
        // cross covariance rows of the frame, every column
        for (block in ATTITUDE_INDEX..POSITION_INDEX step CLONE_SIZE) {
            for (c in 0 until m) {
                rotateTriple(cross, block * m + c, m, rotation)
            }
        }
        for (slot in START..ROLLING) {
            val offset = offsets[slot]
            if (offset < 0 || !active[slot]) {
                continue
            }
            for (r in 0 until STATE_SIZE) {
                rotateTriple(cross, r * m + offset, 1, rotation)
            }
            for (b in 0 until m) {
                rotateTriple(sigma, offset * m + b, m, rotation)
            }
            for (b in 0 until m) {
                rotateTriple(sigma, b * m + offset, 1, rotation)
            }
            rotateTriple(estimates, offset, 1, rotation)
        }
        for (a in 0 until m) {
            for (b in a + 1 until m) {
                val mean = 0.5 * (sigma[a * m + b] + sigma[b * m + a])
                sigma[a * m + b] = mean
                sigma[b * m + a] = mean
            }
        }
    }

    /**
     * Marks the augmented covariance as lost and clears every slot. To be called when the
     * covariance `P` of the filter is rebuilt (reset), since the cross covariances cannot be
     * recovered. [valid] stays `false` until a slot is cloned again.
     */
    fun invalidate() {
        clearAll()
        valid = false
    }

    /**
     * Sets the row `g` that drives the path state, used by every following [propagate] until it
     * is changed or cleared.
     *
     * @param g 15 elements, the increment of `δs` per unit of each error state.
     * @throws IllegalArgumentException if [g] does not have 15 elements.
     */
    fun setPathStep(g: DoubleArray) {
        require(g.size == STATE_SIZE) { "g must have $STATE_SIZE elements" }
        System.arraycopy(g, 0, pathStep, 0, STATE_SIZE)
        hasPathStep = true
    }

    /**
     * Clears the path row so that the path state has no dynamics (`g = 0`).
     */
    fun clearPathStep() {
        pathStep.fill(0.0)
        hasPathStep = false
    }

    /**
     * Propagates the cross covariance and the covariance of the augmented states over one step,
     * following the reduced equations of the class documentation.
     *
     * @param phi transition matrix `Φ` of the step, 15 × 15 row-major.
     * @param p covariance `P` of the filter **before** its own propagation, 15 × 15 and symmetric.
     * @param halfQ diagonal of `Q/2` of the step, 15 elements.
     */
    fun propagate(phi: DoubleArray, p: Matrix, halfQ: DoubleArray) {
        if (activeCount == 0) {
            return
        }
        val m = columnCount
        val pBuffer = p.buffer
        val path = offsets[PATH]
        val pathActive = active[PATH] && hasPathStep

        if (pathActive) {
            // q = (P + Q/2) gᵀ
            for (i in 0 until STATE_SIZE) {
                var sum = halfQ[i] * pathStep[i]
                for (k in 0 until STATE_SIZE) {
                    sum += pBuffer[i * STATE_SIZE + k] * pathStep[k]
                }
                tmp2[i] = sum
            }
            var gPg = 0.0
            for (i in 0 until STATE_SIZE) {
                gPg += pathStep[i] * tmp2[i]
            }
            // w_b = g C_b with the cross covariance before the step
            for (k in 0 until activeCount) {
                val b = activeColumns[k]
                var sum = 0.0
                for (i in 0 until STATE_SIZE) {
                    sum += pathStep[i] * cross[i * m + b]
                }
                columnDots[b] = sum
            }
            for (k in 0 until activeCount) {
                val b = activeColumns[k]
                sigma[path * m + b] += columnDots[b]
                sigma[b * m + path] += columnDots[b]
            }
            sigma[path * m + path] += gPg
        }

        for (k in 0 until activeCount) {
            val b = activeColumns[k]
            for (i in 0 until STATE_SIZE) {
                tmp[i] = cross[i * m + b] + if (pathActive && b == path) tmp2[i] else 0.0
            }
            for (i in 0 until STATE_SIZE) {
                var sum = 0.0
                for (j in 0 until STATE_SIZE) {
                    sum += phi[i * STATE_SIZE + j] * tmp[j]
                }
                cross[i * m + b] = sum
            }
        }
    }

    /**
     * Applies a measurement update with `H = −I` on the 3-element block at [offset], following the
     * reduced Joseph form of the class documentation, and corrects the estimates.
     *
     * @param offset first state of the measured block (3 for velocity, 6 for position).
     * @param p covariance `P` of the filter **before** the update, 15 × 15 and symmetric.
     * @param gainX gain `K_x` applied by the filter (15 × 3 row-major, heading row zeroed).
     * @param innovationInverse inverse of the innovation covariance `S⁻¹`, 3 × 3 row-major.
     * @param r measurement noise variance per axis.
     * @param innovation innovation `δz`, 3 elements.
     * @param corrections receives `K_a δz`, [columnCount] elements (zero in inactive columns).
     */
    fun update(
        offset: Int,
        p: Matrix,
        gainX: DoubleArray,
        innovationInverse: DoubleArray,
        r: Double,
        innovation: DoubleArray,
        corrections: DoubleArray
    ) {
        val m = columnCount
        corrections.fill(0.0, 0, m)
        if (activeCount == 0) {
            return
        }

        val pBuffer = p.buffer

        // K_a = −C[block, :]ᵀ S⁻¹ and corrections K_a δz
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            var correction = 0.0
            for (c in 0 until MEASUREMENT_SIZE) {
                var sum = 0.0
                for (d in 0 until MEASUREMENT_SIZE) {
                    sum += cross[(offset + d) * m + a] * innovationInverse[d * MEASUREMENT_SIZE + c]
                }
                augmentedGain[a * MEASUREMENT_SIZE + c] = -sum
                correction -= sum * innovation[c]
            }
            corrections[a] = correction
            estimates[a] += correction
        }

        // Σ' = Σ + B C + Cᵀ Bᵀ + B P Bᵀ + r K_a K_aᵀ, with the cross covariance before the update
        for (ka in 0 until activeCount) {
            val a = activeColumns[ka]
            for (kb in 0 until activeCount) {
                val b = activeColumns[kb]
                var sum = 0.0
                for (c in 0 until MEASUREMENT_SIZE) {
                    val gainA = augmentedGain[a * MEASUREMENT_SIZE + c]
                    val gainB = augmentedGain[b * MEASUREMENT_SIZE + c]
                    sum += gainA * cross[(offset + c) * m + b] +
                            gainB * cross[(offset + c) * m + a] +
                            r * gainA * gainB
                    for (d in 0 until MEASUREMENT_SIZE) {
                        sum += gainA * pBuffer[(offset + c) * STATE_SIZE + offset + d] *
                                augmentedGain[b * MEASUREMENT_SIZE + d]
                    }
                }
                sigma[a * m + b] += sum
            }
        }

        // P Bᵀ, 15 × m
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            for (i in 0 until STATE_SIZE) {
                var sum = 0.0
                for (c in 0 until MEASUREMENT_SIZE) {
                    sum += pBuffer[i * STATE_SIZE + offset + c] * augmentedGain[a * MEASUREMENT_SIZE + c]
                }
                pbt[i * m + a] = sum
            }
        }

        // C' = A (C + P Bᵀ) + r K_x K_aᵀ with A = I + K_x E
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            for (i in 0 until STATE_SIZE) {
                tmp[i] = cross[i * m + a] + pbt[i * m + a]
            }
            for (i in 0 until STATE_SIZE) {
                var sum = tmp[i]
                for (c in 0 until MEASUREMENT_SIZE) {
                    sum += gainX[i * MEASUREMENT_SIZE + c] *
                            (tmp[offset + c] + r * augmentedGain[a * MEASUREMENT_SIZE + c])
                }
                cross[i * m + a] = sum
            }
        }
    }

    /**
     * Applies a measurement update with `H = −I` on the first [size] states of the 3-element
     * block at [offset] and a full noise covariance `R`, following the reduced Joseph form of the
     * class documentation, and corrects the estimates:
     *
     * ```
     * K_a = −C[b, :]ᵀ S⁻¹                          (m × size, b the measured states)
     * Σ' = Σ + B C + Cᵀ Bᵀ + B P Bᵀ + K_a R K_aᵀ
     * C' = A (C + P Bᵀ) + K_x R K_aᵀ               (A = I + K_x E, B = K_a E)
     * â ← â + K_a δz
     * ```
     *
     * The 3 × 3 arguments keep their row-major layout whatever [size] is: with 2 components only
     * their upper-left 2 × 2 block, and the first 2 columns of [gainX], are read.
     *
     * @param offset first state of the measured block (6 for position).
     * @param size number of measured components, 2 or 3.
     * @param p covariance `P` of the filter **before** the update, 15 × 15 and symmetric.
     * @param gainX gain `K_x` applied by the filter (15 × 3 row-major), with the heading row as
     * the filter applied it (zeroed or not).
     * @param innovationInverse inverse of the innovation covariance `S⁻¹`, 3 × 3 row-major.
     * @param noise measurement noise covariance `R`, 3 × 3 row-major and symmetric.
     * @param innovation innovation `δz`, at least [size] elements.
     * @param corrections receives `K_a δz`, [columnCount] elements (zero in inactive columns).
     */
    fun update(
        offset: Int,
        size: Int,
        p: Matrix,
        gainX: DoubleArray,
        innovationInverse: DoubleArray,
        noise: DoubleArray,
        innovation: DoubleArray,
        corrections: DoubleArray
    ) {
        val m = columnCount
        corrections.fill(0.0, 0, m)
        if (activeCount == 0) {
            return
        }

        val pBuffer = p.buffer

        // K_a = −C[block, :]ᵀ S⁻¹ and corrections K_a δz
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            var correction = 0.0
            for (c in 0 until size) {
                var sum = 0.0
                for (d in 0 until size) {
                    sum += cross[(offset + d) * m + a] * innovationInverse[d * MEASUREMENT_SIZE + c]
                }
                augmentedGain[a * MEASUREMENT_SIZE + c] = -sum
                correction -= sum * innovation[c]
            }
            corrections[a] = correction
            estimates[a] += correction
        }

        // Σ' = Σ + B C + Cᵀ Bᵀ + B P Bᵀ + K_a R K_aᵀ, with the cross covariance before the update
        for (ka in 0 until activeCount) {
            val a = activeColumns[ka]
            for (kb in 0 until activeCount) {
                val b = activeColumns[kb]
                var sum = 0.0
                for (c in 0 until size) {
                    val gainA = augmentedGain[a * MEASUREMENT_SIZE + c]
                    val gainB = augmentedGain[b * MEASUREMENT_SIZE + c]
                    sum += gainA * cross[(offset + c) * m + b] +
                            gainB * cross[(offset + c) * m + a]
                    for (d in 0 until size) {
                        sum += gainA * (
                                pBuffer[(offset + c) * STATE_SIZE + offset + d] +
                                        noise[c * MEASUREMENT_SIZE + d]
                                ) * augmentedGain[b * MEASUREMENT_SIZE + d]
                    }
                }
                sigma[a * m + b] += sum
            }
        }

        // P Bᵀ, 15 × m
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            for (i in 0 until STATE_SIZE) {
                var sum = 0.0
                for (c in 0 until size) {
                    sum += pBuffer[i * STATE_SIZE + offset + c] * augmentedGain[a * MEASUREMENT_SIZE + c]
                }
                pbt[i * m + a] = sum
            }
        }

        // C' = A (C + P Bᵀ) + K_x R K_aᵀ with A = I + K_x E
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            for (i in 0 until STATE_SIZE) {
                tmp[i] = cross[i * m + a] + pbt[i * m + a]
            }
            // R K_aᵀ of this column
            for (c in 0 until size) {
                var sum = 0.0
                for (d in 0 until size) {
                    sum += noise[c * MEASUREMENT_SIZE + d] * augmentedGain[a * MEASUREMENT_SIZE + d]
                }
                noiseGain[c] = sum
            }
            for (i in 0 until STATE_SIZE) {
                var sum = tmp[i]
                for (c in 0 until size) {
                    sum += gainX[i * MEASUREMENT_SIZE + c] * (tmp[offset + c] + noiseGain[c])
                }
                cross[i * m + a] = sum
            }
        }
    }

    /**
     * Applies a scalar measurement update with `H = −uᵀ` on the 3-element block at [offset] (a
     * range), following the reduced Joseph form of the class documentation, and corrects the
     * estimates. With `w = H C` (1 × m), `S = H P Hᵀ + R`, `K_a = Cᵀ Hᵀ / S`, `g = P Hᵀ` and `K_x`
     * the gain applied by the filter:
     *
     * ```
     * Σ' = Σ − K_a w − wᵀ K_aᵀ + S K_a K_aᵀ
     * C' = (I − K_x H) (C − g K_aᵀ) + R K_x K_aᵀ
     * â ← â + K_a δz
     * ```
     *
     * @param offset first state of the measured block (6 for position).
     * @param unit unit vector `u` (at least 3 elements); `H = −uᵀ` on the block.
     * @param p covariance `P` of the filter **before** the update, 15 × 15 and symmetric.
     * @param gainX gain `K_x` applied by the filter: column 0 of a 15 × 3 row-major array (heading
     * row as the filter applied it).
     * @param s innovation variance `S`.
     * @param r measurement noise variance `R`.
     * @param innovation innovation `δz`.
     * @param corrections receives `K_a δz`, [columnCount] elements (zero in inactive columns).
     */
    fun updateRange(
        offset: Int,
        unit: DoubleArray,
        p: Matrix,
        gainX: DoubleArray,
        s: Double,
        r: Double,
        innovation: Double,
        corrections: DoubleArray
    ) {
        val m = columnCount
        corrections.fill(0.0, 0, m)
        if (activeCount == 0) {
            return
        }

        val pBuffer = p.buffer

        // w = H C and K_a = Cᵀ Hᵀ / S = w ᵀ / S (stored in augmentedGain, column 0)
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            var w = 0.0
            for (c in 0 until MEASUREMENT_SIZE) {
                w -= unit[c] * cross[(offset + c) * m + a]
            }
            val ka = w / s
            augmentedGain[a * MEASUREMENT_SIZE] = ka
            augmentedGain[a * MEASUREMENT_SIZE + 1] = w
            val correction = ka * innovation
            corrections[a] = correction
            estimates[a] += correction
        }

        // Σ' = Σ − K_a w − wᵀ K_aᵀ + S K_a K_aᵀ
        for (ka in 0 until activeCount) {
            val a = activeColumns[ka]
            val gainA = augmentedGain[a * MEASUREMENT_SIZE]
            val wA = augmentedGain[a * MEASUREMENT_SIZE + 1]
            for (kb in 0 until activeCount) {
                val b = activeColumns[kb]
                val gainB = augmentedGain[b * MEASUREMENT_SIZE]
                val wB = augmentedGain[b * MEASUREMENT_SIZE + 1]
                sigma[a * m + b] += -gainA * wB - wA * gainB + s * gainA * gainB
            }
        }

        // C' = (I − K_x H) (C − g K_aᵀ) + R K_x K_aᵀ, with g = P Hᵀ
        for (k in 0 until activeCount) {
            val a = activeColumns[k]
            val gainA = augmentedGain[a * MEASUREMENT_SIZE]
            for (i in 0 until STATE_SIZE) {
                var g = 0.0
                for (c in 0 until MEASUREMENT_SIZE) {
                    g -= pBuffer[i * STATE_SIZE + offset + c] * unit[c]
                }
                tmp[i] = cross[i * m + a] - g * gainA
            }
            var hTmp = 0.0
            for (c in 0 until MEASUREMENT_SIZE) {
                hTmp -= unit[c] * tmp[offset + c]
            }
            for (i in 0 until STATE_SIZE) {
                val kx = gainX[i * MEASUREMENT_SIZE]
                cross[i * m + a] = tmp[i] - kx * hTmp + r * kx * gainA
            }
        }
    }

    /**
     * Closes a chord of the path length in the chord mode: the path error state jumps by
     * `δs ← δs + uᵀ (δp − δr)`, where `δp` is the position error of the filter, `δr` the error of
     * the [ROLLING] clone taken at the start of the chord and `u` the unit direction of the chord
     * (`(p̂ − r̂) / ‖p̂ − r̂‖`).
     *
     * With `ℓ` the linear combination that the jump adds to `δs` (`u` on the position states, `−u`
     * on the rolling columns), the joint covariance becomes `(I + e_s ℓᵀ) P_a (I + e_s ℓᵀ)ᵀ`,
     * which only changes the path row and column:
     *
     * ```
     * w = P_a ℓ
     * C_s  ← C_s + w_x           (15 states)
     * Σ_sb ← Σ_sb + w_b          (every other active column b, and symmetrically Σ_bs)
     * Σ_ss ← Σ_ss + 2 w_s + ℓᵀ w
     * ```
     *
     * The caller re-clones the rolling slot afterwards with [cloneCurrentPosition].
     *
     * @param p covariance `P` of the filter, 15 × 15 and symmetric.
     * @param direction unit direction `u` of the chord, at least 3 elements (north, east, down).
     * @return `true` when applied, `false` when the augmentation is not valid or the [PATH] or
     * [ROLLING] slots are not active (nothing changes).
     * @throws IllegalArgumentException if [direction] has fewer than 3 elements.
     */
    fun applyPathChord(p: Matrix, direction: DoubleArray): Boolean {
        require(direction.size >= CLONE_SIZE) { "direction must have 3 elements" }
        if (!valid || !active[PATH] || !active[ROLLING]) {
            return false
        }
        val m = columnCount
        val pBuffer = p.buffer
        val s = offsets[PATH]
        val r = offsets[ROLLING]

        // w_x = P[:, 6..8] u − C[:, rolling] u
        for (i in 0 until STATE_SIZE) {
            var sum = 0.0
            for (k in 0 until CLONE_SIZE) {
                sum += direction[k] * (pBuffer[i * STATE_SIZE + POSITION_INDEX + k] - cross[i * m + r + k])
            }
            tmp[i] = sum
        }
        // w_b = C[position, b]ᵀ u − Σ[b, rolling] u
        var q = 0.0
        for (k in 0 until activeCount) {
            val b = activeColumns[k]
            var sum = 0.0
            for (j in 0 until CLONE_SIZE) {
                sum += direction[j] * (cross[(POSITION_INDEX + j) * m + b] - sigma[b * m + r + j])
            }
            columnDots[b] = sum
        }
        for (j in 0 until CLONE_SIZE) {
            q += direction[j] * (tmp[POSITION_INDEX + j] - columnDots[r + j])
        }

        for (i in 0 until STATE_SIZE) {
            cross[i * m + s] += tmp[i]
        }
        for (k in 0 until activeCount) {
            val b = activeColumns[k]
            if (b != s) {
                sigma[s * m + b] += columnDots[b]
                sigma[b * m + s] += columnDots[b]
            }
        }
        sigma[s * m + s] += 2.0 * columnDots[s] + q
        return true
    }

    /**
     * Gets the covariance `Σ_Δ = Σ_EE + Σ_SS − Σ_SE − Σ_ES` of the displacement between the
     * start clone and the end clone, or, while the end is not cloned, between the start clone and
     * the current position, replacing `Σ_EE` by `P_pp` and `Σ_SE` by the cross covariance `C_p`.
     *
     * @param p covariance `P` of the filter, 15 × 15 and symmetric.
     * @param result 3 × 3 matrix that receives the covariance.
     * @return `true` when the covariance is valid and the start clone is active, `false`
     * otherwise (and [result] is untouched).
     */
    fun getDisplacementCovariance(p: Matrix, result: Matrix): Boolean {
        if (!valid || !active[START]) {
            return false
        }
        val m = columnCount
        val pBuffer = p.buffer
        val s = offsets[START]
        val endActive = active[END]
        val e = offsets[END]
        for (i in 0 until CLONE_SIZE) {
            for (j in 0 until CLONE_SIZE) {
                val ee: Double
                val se: Double
                val es: Double
                if (endActive) {
                    ee = sigma[(e + i) * m + e + j]
                    se = sigma[(s + i) * m + e + j]
                    es = sigma[(e + i) * m + s + j]
                } else {
                    ee = pBuffer[(POSITION_INDEX + i) * STATE_SIZE + POSITION_INDEX + j]
                    se = cross[(POSITION_INDEX + j) * m + s + i]
                    es = cross[(POSITION_INDEX + i) * m + s + j]
                }
                result.setElementAt(i, j, ee + sigma[(s + i) * m + s + j] - se - es)
            }
        }
        return true
    }

    /**
     * Gets the variance `σ_s²` of the path length error.
     *
     * @return the variance, or `NaN` when the path state is not active or not valid.
     */
    fun getPathVariance(): Double {
        if (!valid || !active[PATH]) {
            return Double.NaN
        }
        val path = offsets[PATH]
        return sigma[path * columnCount + path]
    }

    /**
     * Copies the cross covariance `C` (15 × m).
     *
     * @param result receives `15 · columnCount` elements row-major.
     */
    fun copyCrossCovarianceTo(result: DoubleArray) {
        System.arraycopy(cross, 0, result, 0, STATE_SIZE * columnCount)
    }

    /**
     * Copies the covariance `Σ` (m × m).
     *
     * @param result receives `columnCount²` elements row-major.
     */
    fun copyCovarianceTo(result: DoubleArray) {
        System.arraycopy(sigma, 0, result, 0, columnCount * columnCount)
    }

    /**
     * Clears the cross covariance, the rows and columns of `Σ` and the estimates of the columns
     * `offset until offset + size`.
     *
     * @param offset first column to clear.
     * @param size number of columns to clear.
     */
    private fun clearColumns(offset: Int, size: Int) {
        val m = columnCount
        for (c in offset until offset + size) {
            for (i in 0 until STATE_SIZE) {
                cross[i * m + c] = 0.0
            }
            for (j in 0 until m) {
                sigma[c * m + j] = 0.0
                sigma[j * m + c] = 0.0
            }
            estimates[c] = 0.0
        }
    }

    /**
     * Clears every column, the estimates and the path step, and deactivates every slot.
     */
    private fun clearAll() {
        cross.fill(0.0)
        sigma.fill(0.0)
        estimates.fill(0.0)
        active.fill(false)
        clearPathStep()
        activeCount = 0
    }

    /**
     * Rebuilds [activeColumns] and [activeCount] from the active slots, in slot order.
     */
    private fun rebuildActiveColumns() {
        var count = 0
        for (slot in 0 until SLOT_COUNT) {
            if (active[slot]) {
                val size = if (slot == PATH) 1 else CLONE_SIZE
                for (c in 0 until size) {
                    activeColumns[count++] = offsets[slot] + c
                }
            }
        }
        activeCount = count
    }

    companion object {
        /**
         * Slot of the clone taken at the start mark.
         */
        const val START = 0

        /**
         * Slot of the clone taken at the end mark.
         */
        const val END = 1

        /**
         * Slot of the rolling clone used by the chord path length.
         */
        const val ROLLING = 2

        /**
         * Slot of the path length state.
         */
        const val PATH = 3

        /**
         * Maximum number of augmented columns (start, end, rolling clones and path).
         */
        const val MAX_COLUMNS = 10

    /**
     * Number of slots: [START], [END], [ROLLING] and [PATH].
     */
        private const val SLOT_COUNT = 4
    /**
     * Number of position error states of a clone.
     */
        private const val CLONE_SIZE = 3

        /** Number of horizontal components of a position. */
        private const val HORIZONTAL_SIZE = 2
    /**
     * Size of the measured block of the filter and of every innovation.
     */
        private const val MEASUREMENT_SIZE = 3
    /**
     * Number of error states of the filter.
     */
        private const val STATE_SIZE = PoseErrorStateKalmanFilter.STATE_SIZE
    /**
     * Index of the first attitude error state `δψ` of the filter.
     */
        private const val ATTITUDE_INDEX = PoseErrorStateKalmanFilter.ATTITUDE_INDEX
    /**
     * Index of the first position error state `δp` of the filter.
     */
        private const val POSITION_INDEX = PoseErrorStateKalmanFilter.POSITION_INDEX
    }
}
