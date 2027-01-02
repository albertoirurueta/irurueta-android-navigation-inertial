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
import com.irurueta.android.navigation.inertial.processors.external.CovarianceChecks
import com.irurueta.geometry.Quaternion
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Covariance and gain computation of a 15-state error-state (indirect) Kalman filter for a
 * strapdown inertial navigation solution in a local, Cartesian, north-east-down (NED) frame.
 *
 * The filter does not integrate the IMU. A strapdown mechanisation (the *nominal state*: attitude
 * `C_b^n`, velocity `v`, position `p` and the bias estimates `b_a`, `b_g` it subtracts from the
 * sensors) runs outside. This class tracks how uncertain that solution is and, when a measurement
 * arrives, returns the estimated errors so the caller can remove them from the nominal state
 * (closed loop). After that feedback the error state is zero again, which is why no state vector
 * is stored here: only the covariance `P` survives between calls.
 *
 * ## State vector
 *
 * Groves' order (eq. 15.29), 15 elements:
 *
 * | Index | Symbol | Meaning | Unit |
 * |---|---|---|---|
 * | 0..2 | `δψ` | attitude error, small rotation vector resolved in the NED frame | rad |
 * | 3..5 | `δv` | velocity error, NED | m/s |
 * | 6..8 | `δp` | position error, Cartesian NED | m |
 * | 9..11 | `b_a` | residual accelerometer bias, body frame | m/s² |
 * | 12..14 | `b_g` | residual gyroscope bias, body frame | rad/s |
 *
 * ## Sign convention
 *
 * Errors follow Groves: **error = estimate − truth**. Hence `v̂ = v + δv`, `p̂ = p + δp`,
 * `Ĉ_b^n = (I + [δψ∧]) C_b^n` and the bias-compensated sensor outputs still contain the residual
 * biases, `f̂_b = f_b + b_a`, `ω̂_b = ω_b + b_g`. The 15 values returned by the update methods are
 * the estimated errors `x̂ = K δz`, and the caller removes them like this:
 *
 * ```
 * C_b^n ← (I − [δψ∧]) C_b^n      (then re-orthonormalise)
 * v     ← v − δv
 * p     ← p − δp
 * b_a   ← b_a + x̂[9..11]         (bias estimate that is subtracted from the accelerometer)
 * b_g   ← b_g + x̂[12..14]        (bias estimate that is subtracted from the gyroscope)
 * ```
 *
 * The body frame uses NED-style axes (Android device x and y swapped, z negated) and `C_b^n` is
 * the body-to-navigation rotation. The accelerometer measures specific force: at rest and level
 * it reads `[0, 0, −g]` in this body frame.
 *
 * ## System model
 *
 * Groves eq. 14.73, the consumer-grade approximation that neglects Earth rate and transport rate
 * (far below phone gyroscope errors), written for a Cartesian position error:
 *
 * ```
 * δψ' = C_b^n b_g                              + gyroscope noise
 * δv' = −[(C_b^n f_b)∧] δψ + C_b^n b_a         + accelerometer noise
 * δp' = δv
 * b_a' = accelerometer bias variation noise
 * b_g' = gyroscope bias variation noise
 * ```
 *
 * so the system matrix has the blocks `F(ψ, b_g) = C_b^n`, `F(v, ψ) = F21 = −[(C_b^n f_b)∧]`
 * (eq. 14.67), `F(v, b_a) = C_b^n` and `F(p, v) = I`. The gravity-gradient block `F23'` of
 * eq. 14.73 (about 3·10⁻⁶ s⁻²) is neglected.
 *
 * ## Propagation ([predict])
 *
 * First order transition matrix (eq. 14.72), system noise (eq. 14.82) and covariance propagation
 * (eq. 3.46), for a propagation interval `τ`:
 *
 * ```
 * Φ = I + F τ
 * Q = diag(S_rg I, S_ra I, 0, S_bad I, S_bgd I) τ
 * P ← Φ (P + Q/2) Φᵀ + Q/2
 * ```
 *
 * Both approximations hold for `τ ≤ 0.2 s` ([MAX_PROPAGATION_INTERVAL_SECONDS]); the filter is
 * meant to be propagated on every IMU sample (2 to 20 ms). A longer gap must be split by the
 * caller.
 *
 * The noise power spectral densities come from the sensor noise standard deviation `σ` and the
 * sampling interval `τ_i` as `S = σ² τ_i` (eq. 14.83), and for the bias variation from
 * `S = σ_b² / τ_b` (eq. 14.84).
 *
 * ## Measurement updates
 *
 * Every measurement observes one block of the state with `H = −I` on that block. The two zero
 * updates have uncorrelated noise `R = σ² I` and never correct the heading; the position update
 * takes a full `R` and is the only one that may correct it (see "Heading" below):
 *
 * | Method | Innovation `δz` | `H` | Groves |
 * |---|---|---|---|
 * | [updateZeroVelocity] | `−v̂` | `(0 −I 0 0 0)` | eq. 15.31, 15.33 |
 * | [updateZeroPositionDisplacement] | `p̂(t0) − p̂(t)` | `(0 0 −I 0 0)` | eq. 15.26, 15.30 |
 * | [updatePosition] | `p_fix − p̂` | `(0 0 −I 0 0)`, 2 or 3 rows | eq. 16.70; §14.3.4 |
 *
 * ```
 * S = H P Hᵀ + R                     (3×3, inverted in closed form)
 * K = P Hᵀ S⁻¹
 * x̂ = K δz                           (returned)
 * P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ   (Joseph form, then re-symmetrised)
 * ```
 *
 * A zero-velocity update also corrects position, tilt and biases through the off-diagonal
 * terms of `P` that propagation builds up (Groves §15.3.2).
 *
 * ## Position update
 *
 * [updatePosition] takes an absolute position measurement (a position fix expressed in the local
 * NED frame) with the innovation `δz = p_fix − p̂`. It observes the first 2 (north, east) or 3
 * position states with `H = −I` on them and a full noise covariance `R` (the leading 2×2 or 3×3
 * block of the given matrix), so the equations are the ones above with `S = P_pp + R` inverted
 * in closed form and the Joseph term `K R Kᵀ` computed with the whole `R`. It is the only update
 * that may apply the heading row of the gain (see below); the zero updates never do.
 *
 * ## Heading: consider state for zero updates, corrected by absolute position updates
 *
 * **Zero updates.** For [updateZeroVelocity] and [updateZeroPositionDisplacement] the attitude
 * error about the down axis ([HEADING_INDEX]) is a *consider* state (Schmidt-Kalman): it is
 * propagated, so its uncertainty and its coupling with the other states are accounted for, but
 * its row of the gain is set to zero and the element returned for it is always zero. Gravity
 * gives no heading information, so a zero update at rest cannot observe it; a correction would
 * only be the residual of a move attributed to heading, and it made the heading of the corrected
 * attitude wander by degrees. The Joseph form used for `P` is valid for any gain, so the
 * covariance stays consistent with the gain actually applied.
 *
 * **Absolute position updates.** A position fix does observe the heading, indirectly (Groves
 * §14.3.4 for INS/GNSS, §16.3.1 for position fixes of any other source): no element of `H`
 * couples the measurement to the attitude, but a heading error `δψ_d` turns every horizontal
 * displacement the device makes, so the position error it produces grows with the distance
 * travelled. That coupling is in the off-diagonal terms of `P`, and the gain `K = P Hᵀ S⁻¹`
 * turns a position innovation into a heading correction. Two mechanisms build those terms:
 *
 * - propagation, through `F(v, ψ) = −[(C f)∧]`: only while there is a horizontal specific force
 *   (the device accelerates horizontally), so at constant velocity the heading is not observable
 *   from this term alone;
 * - [addAlignmentUncertainty], which states the correlation geometrically at the instant the local
 *   frame is aligned with the frame of the fixes: a yaw error `ε` of that alignment rotates the
 *   whole estimated track about a pivot, so the position error is `ε ẑ × (p̂ − p̄)` and the
 *   velocity error `ε ẑ × v̂`, fully correlated with the heading error. After it, a fix at a lever
 *   arm `l` from the pivot observes the yaw with a standard deviation of about `σ_fix / |l|`.
 *
 * A constant yaw error of the alignment and a constant heading error of the attitude rotate the
 * trajectory in the same way, so for this filter they are one quantity, carried by the heading
 * state. The heading is therefore only observable while the device moves away from the pivot
 * (or accelerates horizontally), and only about the vertical: a fix says nothing of it at rest
 * at the pivot.
 *
 * [updatePosition] applies the heading row of the gain only when asked to
 * (`applyHeadingGain = true`); otherwise the heading stays a consider state there too.
 *
 * **Large heading errors.** The model is linear in `δψ` (small-angle approximation). Groves
 * §14.4.4 notes that the heading, unlike roll and pitch, is hard to initialise, that a linearised
 * filter is not suited to a very large heading error because the attitude errors are observed
 * through the linearised propagation of `P`, and that a conventional closed-loop filter has
 * nevertheless been shown to work for initial attitude uncertainties of up to 30°. Here the
 * error of the linear model of a rotation by `ε` at a lever arm `l` is `(1 − cos ε) |l|` along
 * the lever and `(ε − sin ε) |l|` across it (0.13 `|l|` and 0.02 `|l|` at 30°), and with
 * closed-loop feedback it shrinks at every fix. A completely unknown heading needs a coarse
 * initialisation before this filter, not a larger `σ_yaw`.
 *
 * **Measured, in simulation only** (`HeadingAidingScenariosTest`: a walk of 60 s with position
 * fixes of 4 m every 3 s, the coarse initialisation of `LocalPoseProcessor` before this filter).
 * Handed a yaw with an error of 24.2° rms (above 45° in 3 of 40 runs), the filter did not
 * diverge and, with the true attitude, its heading standard deviation covers the error. But it
 * corrects the heading slowly: 19.4 to 19.8° rms at 30 s and 15.5 to 15.9° at 60 s, about twice
 * the information bound of the fixes (9.77° and 7.50°), and the same with ideal sensors, so the
 * cause is the use this filter makes of the fixes, which has not been explained. With an
 * attitude that takes the acceleration of walking as tilt (the Kalman attitude filter) the error
 * is larger, biased and not covered by the standard deviation. A bank of 12 hypotheses selected
 * by their innovations was evaluated in test code and does not do better
 * (`HeadingHypothesisBankScenariosTest`). Not measured on a device.
 *
 * ## Limits
 *
 * - Heading error and the gyroscope bias about the vertical are weakly observable from
 *   zero-velocity updates (Groves §15.3.2). The zero updates never correct the heading (see
 *   above) and, without position updates that do, the component of the gyroscope bias estimate
 *   about the vertical is not meaningful.
 * - With a constant attitude, a horizontal accelerometer bias cannot be told apart from a tilt
 *   error: zero-velocity updates only fix the combination `−[(C f)∧] δψ + C b_a`.
 * - The attitude error must stay small (a few degrees) for the linear model to hold. The heading
 *   after a coarse alignment is the exception described above: it did not diverge in simulation
 *   and converges slowly.
 * - [updatePosition] has no gating and no outlier rejection: a wrong fix is applied as it is.
 * - All sensors of a triad are assumed to have the same noise.
 * - Nothing here observes a device that moves at constant velocity: the zero updates are only as
 *   right as the decision that the device is at rest, which is taken outside this class.
 *
 * ## Augmented states
 *
 * Optionally the filter carries a few extra error states (clones of the position error taken at
 * two marked instants and an accumulated path length error) so that the covariance of the
 * displacement between two points, and the variance of a path length, can be read from the joint
 * covariance. They are off by default: while [augmentation] is `null` the code path is the one
 * described above, with no extra work and bit-identical results. When configured, the augmented
 * states never alter the 15 states (`P` and the corrections are the same with and without them);
 * the cost is about `15² · m` multiplications per propagation and `15 · 3 · m + 9 m²` per update
 * for `m` augmented columns (at most [FilterAugmentation.MAX_COLUMNS]). The clones are taken
 * with [markClone] and released with [releaseClone], the displacement covariance is read with
 * [getDisplacementCovariance] and the variance of the path length with [getAugmentedVariance].
 * [reset] rebuilds `P`, so the cross covariances are lost and the augmentation is invalidated.
 * See the "Distance estimation" page (distance-estimation.adoc) of the documentation site.
 *
 * ## Status
 *
 * The filter has only been checked on simulated sensor streams; nothing has been validated on a
 * device. It is a local implementation: `irurueta-navigation-inertial` has a loosely coupled
 * ECEF filter that lacks the velocity-only zero-velocity update, and this class is meant to be
 * replaced by the upstream one once it has it (issue #35).
 *
 * ## Usage
 *
 * No method allocates. The class is not thread-safe.
 *
 * Reference: P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation
 * Systems*, 2nd ed., sections 3.2, 14.2.4 to 14.2.6, 14.3.4, 14.4.4, 15.2 to 15.3 and 16.3.1.
 *
 * ## Defaults
 *
 * This class has no default values of its own: every constructor parameter defaults to the
 * constant of the same name of [PoseFilterSettings], which is the single documented set of
 * consumer-grade values (see its companion object for what each number stands for).
 *
 * @param gyroscopeNoisePsd power spectral density `S_rg` of the gyroscope noise, in rad²/s.
 * @param accelerometerNoisePsd power spectral density `S_ra` of the accelerometer noise, in
 * m²/s³.
 * @param accelerometerBiasPsd power spectral density `S_bad` of the accelerometer bias variation,
 * in m²/s⁵.
 * @param gyroscopeBiasPsd power spectral density `S_bgd` of the gyroscope bias variation, in
 * rad²/s³.
 * @param initialAttitudeStandardDeviation initial standard deviation of each attitude error
 * component, in rad.
 * @param initialVelocityStandardDeviation initial standard deviation of each velocity error
 * component, in m/s.
 * @param initialPositionStandardDeviation initial standard deviation of each position error
 * component, in m.
 * @param initialAccelerometerBiasStandardDeviation initial standard deviation of each
 * accelerometer bias component, in m/s².
 * @param initialGyroscopeBiasStandardDeviation initial standard deviation of each gyroscope bias
 * component, in rad/s.
 * @throws IllegalArgumentException if any value is negative or not finite.
 * @see PoseFilterSettings
 * @see LocalPoseProcessor
 * @see "Pose error-state Kalman filter" page (pose-error-state-filter.adoc) of the documentation
 * site.
 * @see "Stationarity detection and zero updates" page (stationarity-zero-updates.adoc, section
 * "Zero updates") of the documentation site.
 * @see "Distance estimation" page (distance-estimation.adoc) of the documentation site.
 */
class PoseErrorStateKalmanFilter(
    gyroscopeNoisePsd: Double = PoseFilterSettings.DEFAULT_GYROSCOPE_NOISE_PSD,
    accelerometerNoisePsd: Double = PoseFilterSettings.DEFAULT_ACCELEROMETER_NOISE_PSD,
    accelerometerBiasPsd: Double = PoseFilterSettings.DEFAULT_ACCELEROMETER_BIAS_PSD,
    gyroscopeBiasPsd: Double = PoseFilterSettings.DEFAULT_GYROSCOPE_BIAS_PSD,
    initialAttitudeStandardDeviation: Double =
        PoseFilterSettings.DEFAULT_INITIAL_ATTITUDE_STANDARD_DEVIATION,
    initialVelocityStandardDeviation: Double =
        PoseFilterSettings.DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION,
    initialPositionStandardDeviation: Double =
        PoseFilterSettings.DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION,
    initialAccelerometerBiasStandardDeviation: Double =
        PoseFilterSettings.DEFAULT_INITIAL_ACCELEROMETER_BIAS_STANDARD_DEVIATION,
    initialGyroscopeBiasStandardDeviation: Double =
        PoseFilterSettings.DEFAULT_INITIAL_GYROSCOPE_BIAS_STANDARD_DEVIATION
) {
    /**
     * Power spectral density `S_rg` of the gyroscope noise, in rad²/s. Drives the growth of the
     * attitude error variance: `S_rg τ` per propagation. From a measured noise standard deviation
     * `σ` at a sampling interval `τ_i`, `S_rg = σ² τ_i` (Groves eq. 14.83).
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var gyroscopeNoisePsd: Double = gyroscopeNoisePsd
        set(value) {
            field = requireNonNegative(value, "gyroscopeNoisePsd")
        }

    /**
     * Power spectral density `S_ra` of the accelerometer noise, in m²/s³. Drives the growth of
     * the velocity error variance: `S_ra τ` per propagation. From a measured noise standard
     * deviation `σ` at a sampling interval `τ_i`, `S_ra = σ² τ_i` (Groves eq. 14.83).
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var accelerometerNoisePsd: Double = accelerometerNoisePsd
        set(value) {
            field = requireNonNegative(value, "accelerometerNoisePsd")
        }

    /**
     * Power spectral density `S_bad` of the accelerometer bias variation, in m²/s⁵
     * (Groves eq. 14.84). A larger value lets the bias estimate follow a changing bias faster and
     * makes it noisier.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var accelerometerBiasPsd: Double = accelerometerBiasPsd
        set(value) {
            field = requireNonNegative(value, "accelerometerBiasPsd")
        }

    /**
     * Power spectral density `S_bgd` of the gyroscope bias variation, in rad²/s³
     * (Groves eq. 14.84). A larger value lets the bias estimate follow a changing bias faster and
     * makes it noisier.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var gyroscopeBiasPsd: Double = gyroscopeBiasPsd
        set(value) {
            field = requireNonNegative(value, "gyroscopeBiasPsd")
        }

    /**
     * Initial standard deviation of each attitude error component, in rad. Used by [reset]; a
     * change does not alter the current covariance.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var initialAttitudeStandardDeviation: Double = initialAttitudeStandardDeviation
        set(value) {
            field = requireNonNegative(value, "initialAttitudeStandardDeviation")
        }

    /**
     * Initial standard deviation of each velocity error component, in m/s. Used by [reset]; a
     * change does not alter the current covariance.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var initialVelocityStandardDeviation: Double = initialVelocityStandardDeviation
        set(value) {
            field = requireNonNegative(value, "initialVelocityStandardDeviation")
        }

    /**
     * Initial standard deviation of each position error component, in m. Used by [reset]; a
     * change does not alter the current covariance.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var initialPositionStandardDeviation: Double = initialPositionStandardDeviation
        set(value) {
            field = requireNonNegative(value, "initialPositionStandardDeviation")
        }

    /**
     * Initial standard deviation of each accelerometer bias component, in m/s². Used by [reset];
     * a change does not alter the current covariance.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var initialAccelerometerBiasStandardDeviation: Double =
        initialAccelerometerBiasStandardDeviation
        set(value) {
            field = requireNonNegative(value, "initialAccelerometerBiasStandardDeviation")
        }

    /**
     * Initial standard deviation of each gyroscope bias component, in rad/s. Used by [reset]; a
     * change does not alter the current covariance.
     *
     * @throws IllegalArgumentException if set to a negative or non-finite value.
     */
    var initialGyroscopeBiasStandardDeviation: Double = initialGyroscopeBiasStandardDeviation
        set(value) {
            field = requireNonNegative(value, "initialGyroscopeBiasStandardDeviation")
        }

    /**
     * Error covariance `P`, 15×15, as handed to the [augmentation].
     */
    private val covariance = Matrix(STATE_SIZE, STATE_SIZE)

    /**
     * Elements of [covariance]: the internal buffer of the matrix, not a copy. `P` is kept
     * symmetric, so the column-major order of the buffer is also its row-major order.
     */
    private val p = covariance.buffer

    /**
     * Transition matrix `Φ`, 15×15 row-major, rebuilt on every propagation.
     */
    private val phi = DoubleArray(STATE_SIZE * STATE_SIZE)

    /**
     * Scratch 15×15 matrix for the products of the propagation and of the Joseph update.
     */
    private val scratch = DoubleArray(STATE_SIZE * STATE_SIZE)

    /**
     * Kalman gain `K`, 15×3 row-major.
     */
    private val gain = DoubleArray(STATE_SIZE * MEASUREMENT_SIZE)

    /**
     * Innovation covariance `S` of the update in progress, 3×3 row-major. A 2-component position
     * update only uses its upper-left 2×2 block.
     */
    private val innovationCovariance = DoubleArray(MEASUREMENT_SIZE * MEASUREMENT_SIZE)

    /**
     * Inverse of the innovation covariance `S`, 3×3 row-major.
     */
    /** Column of `H` for the heading in a horizontal velocity update, north and east. */
    private val headingSensitivity = DoubleArray(HORIZONTAL_SIZE)

    private val innovationCovarianceInverse = DoubleArray(MEASUREMENT_SIZE * MEASUREMENT_SIZE)

    /**
     * Measurement innovation `δz`.
     */
    private val innovation = DoubleArray(MEASUREMENT_SIZE)

    /**
     * Estimated errors `x̂ = K δz` returned by the update methods.
     */
    private val corrections = DoubleArray(STATE_SIZE)

    /**
     * Measurement noise covariance `R` of the last position update, 3×3 row-major, symmetrised.
     * Only its leading block of the size of the measurement is meaningful.
     */
    private val noise = DoubleArray(MEASUREMENT_SIZE * MEASUREMENT_SIZE)

    /**
     * Product `K R` of the last position update, 15×3 row-major.
     */
    private val gainNoise = DoubleArray(STATE_SIZE * MEASUREMENT_SIZE)

    /**
     * Body-to-navigation rotation matrix built from a quaternion, 3×3 row-major.
     */
    private val rotation = DoubleArray(MEASUREMENT_SIZE * MEASUREMENT_SIZE)

    /**
     * Half of the diagonal of `Q` of the last propagation, 15 elements, handed to the
     * augmentation. Only filled when an [augmentation] is set.
     */
    private val halfNoise = DoubleArray(STATE_SIZE)

    /**
     * Augmented states carried along with the 15 states, or `null` (default) for none. When set
     * it is propagated and updated together with `P`, see the "Augmented states" section of the
     * class documentation. Set it before the first propagation of the segment it observes; the
     * filter owns no other reference to it.
     */
    internal var augmentation: FilterAugmentation? = null

    /**
     * Corrections `K_a δz` of the augmented estimates produced by the last update, one per
     * augmented column (the first [FilterAugmentation.columnCount] elements are meaningful).
     * Zero when there is no [augmentation] or after [reset].
     */
    internal val augmentedCorrections = DoubleArray(FilterAugmentation.MAX_COLUMNS)

    /** Scratch of [addAlignmentUncertainty]: sensitivity of the 15 states to the yaw error. */
    private val alignmentSensitivities = DoubleArray(STATE_SIZE)

    /**
     * Range offsets of the access points estimated together with the 15 states, or `null`
     * (default) for none. When set it is propagated and updated together with `P`, and the ranges
     * that name their access point (`sourceId` of [updateRange]) are corrected with the estimated
     * offset. Reset empties it, see [RangeOffsetStates].
     */
    internal var rangeOffsets: RangeOffsetStates? = null

    /**
     * PSD added by [predict] to the one of the accelerometer noise, in m²/s³, finite and not
     * negative. It stands for the acceleration error left by an attitude source whose tilt error
     * is larger than the tilt states account for (a tilt error `δθ` leaves `g δθ`). 0 (the
     * default) adds nothing. It is a setting of the caller, so [reset] keeps it.
     */
    internal var additionalAccelerationNoisePsd = 0.0

    /**
     * Term `g_x = P Hᵀ + C e_s` of the range update with an offset state, 15 elements.
     */
    private val rangeGainTerm = DoubleArray(STATE_SIZE)

    init {
        requireNonNegative(gyroscopeNoisePsd, "gyroscopeNoisePsd")
        requireNonNegative(accelerometerNoisePsd, "accelerometerNoisePsd")
        requireNonNegative(accelerometerBiasPsd, "accelerometerBiasPsd")
        requireNonNegative(gyroscopeBiasPsd, "gyroscopeBiasPsd")
        requireNonNegative(initialAttitudeStandardDeviation, "initialAttitudeStandardDeviation")
        requireNonNegative(initialVelocityStandardDeviation, "initialVelocityStandardDeviation")
        requireNonNegative(initialPositionStandardDeviation, "initialPositionStandardDeviation")
        requireNonNegative(
            initialAccelerometerBiasStandardDeviation,
            "initialAccelerometerBiasStandardDeviation"
        )
        requireNonNegative(
            initialGyroscopeBiasStandardDeviation,
            "initialGyroscopeBiasStandardDeviation"
        )
        reset()
    }

    /**
     * Restores the covariance to its initial value: a diagonal matrix with the squares of the
     * five initial standard deviations, each repeated on the three axes of its block.
     */
    fun reset() {
        p.fill(0.0)
        setDiagonalBlock(ATTITUDE_INDEX, initialAttitudeStandardDeviation)
        setDiagonalBlock(VELOCITY_INDEX, initialVelocityStandardDeviation)
        setDiagonalBlock(POSITION_INDEX, initialPositionStandardDeviation)
        setDiagonalBlock(ACCELEROMETER_BIAS_INDEX, initialAccelerometerBiasStandardDeviation)
        setDiagonalBlock(GYROSCOPE_BIAS_INDEX, initialGyroscopeBiasStandardDeviation)
        corrections.fill(0.0)
        augmentedCorrections.fill(0.0)
        augmentation?.invalidate()
        rangeOffsets?.invalidate()
    }

    /**
     * Propagates the covariance over one IMU interval: `P ← Φ (P + Q/2) Φᵀ + Q/2` with
     * `Φ = I + F dt` (Groves eq. 14.72) and `Q = diag(S_rg, S_ra, 0, S_bad, S_bgd) dt`
     * (eq. 14.82).
     *
     * Call it once per sample, with the attitude and the bias-compensated specific force the
     * mechanisation used for that same interval.
     *
     * @param dt propagation interval in seconds. Zero leaves the covariance unchanged. The model
     * is valid up to [MAX_PROPAGATION_INTERVAL_SECONDS]; split longer gaps.
     * @param bodyToNav body-to-navigation rotation matrix `C_b^n`, 9 elements row-major, body
     * and navigation frames with NED-style axes. Not modified.
     * @param specificForceBody specific force `f_b` measured by the accelerometer in the body
     * frame (NED-style axes), bias compensated, in m/s². At rest and level it is `[0, 0, −g]`.
     * Not modified.
     * @throws IllegalArgumentException if [dt] is negative or not finite, [bodyToNav] does not
     * have 9 elements or [specificForceBody] does not have 3.
     */
    fun predict(dt: Double, bodyToNav: DoubleArray, specificForceBody: DoubleArray) {
        require(dt.isFinite() && dt >= 0.0) { "dt must be finite and not negative" }
        require(bodyToNav.size == MEASUREMENT_SIZE * MEASUREMENT_SIZE) {
            "bodyToNav must have 9 elements"
        }
        require(specificForceBody.size == MEASUREMENT_SIZE) {
            "specificForceBody must have 3 elements"
        }
        if (dt == 0.0) {
            return
        }

        buildTransition(dt, bodyToNav, specificForceBody)
        rangeOffsets?.propagate(phi, dt)

        val halfGyroscopeNoise = 0.5 * gyroscopeNoisePsd * dt
        val halfAccelerometerNoise =
                0.5 * (accelerometerNoisePsd + additionalAccelerationNoisePsd) * dt
        val halfAccelerometerBias = 0.5 * accelerometerBiasPsd * dt
        val halfGyroscopeBias = 0.5 * gyroscopeBiasPsd * dt

        // the augmented states need P as it is before this propagation
        augmentation?.let {
            fillHalfNoise(
                halfGyroscopeNoise,
                halfAccelerometerNoise,
                halfAccelerometerBias,
                halfGyroscopeBias
            )
            it.propagate(phi, covariance, halfNoise)
        }

        // P + Q/2
        addToDiagonalBlock(ATTITUDE_INDEX, halfGyroscopeNoise)
        addToDiagonalBlock(VELOCITY_INDEX, halfAccelerometerNoise)
        addToDiagonalBlock(ACCELEROMETER_BIAS_INDEX, halfAccelerometerBias)
        addToDiagonalBlock(GYROSCOPE_BIAS_INDEX, halfGyroscopeBias)

        // scratch = Φ (P + Q/2)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = 0.0
                for (k in 0 until STATE_SIZE) {
                    sum += phi[i * STATE_SIZE + k] * p[k * STATE_SIZE + j]
                }
                scratch[i * STATE_SIZE + j] = sum
            }
        }
        // P = scratch Φᵀ
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = 0.0
                for (k in 0 until STATE_SIZE) {
                    sum += scratch[i * STATE_SIZE + k] * phi[j * STATE_SIZE + k]
                }
                p[i * STATE_SIZE + j] = sum
            }
        }

        // + Q/2
        addToDiagonalBlock(ATTITUDE_INDEX, halfGyroscopeNoise)
        addToDiagonalBlock(VELOCITY_INDEX, halfAccelerometerNoise)
        addToDiagonalBlock(ACCELEROMETER_BIAS_INDEX, halfAccelerometerBias)
        addToDiagonalBlock(GYROSCOPE_BIAS_INDEX, halfGyroscopeBias)

        symmetrise()
    }

    /**
     * Propagates the covariance over one IMU interval, taking the attitude as a quaternion. It
     * is converted to `C_b^n` and passed to the array overload.
     *
     * @param dt propagation interval in seconds. Zero leaves the covariance unchanged. The model
     * is valid up to [MAX_PROPAGATION_INTERVAL_SECONDS]; split longer gaps.
     * @param bodyToNav body-to-navigation attitude (Hamilton quaternion), body and navigation
     * frames with NED-style axes. It does not need to be normalised and is not modified.
     * @param specificForceBody specific force `f_b` measured by the accelerometer in the body
     * frame (NED-style axes), bias compensated, in m/s². Not modified.
     * @throws IllegalArgumentException if [dt] is negative or not finite, [bodyToNav] has a zero
     * or non-finite norm, or [specificForceBody] does not have 3 elements.
     */
    fun predict(dt: Double, bodyToNav: Quaternion, specificForceBody: DoubleArray) {
        val norm = sqrt(
            bodyToNav.a * bodyToNav.a + bodyToNav.b * bodyToNav.b +
                    bodyToNav.c * bodyToNav.c + bodyToNav.d * bodyToNav.d
        )
        // a NaN here would end in the covariance and stay there
        require(norm.isFinite() && norm > 0.0) { "bodyToNav must have a finite, non-zero norm" }
        val a = bodyToNav.a / norm
        val b = bodyToNav.b / norm
        val c = bodyToNav.c / norm
        val d = bodyToNav.d / norm
        rotation[0] = 1.0 - 2.0 * (c * c + d * d)
        rotation[1] = 2.0 * (b * c - a * d)
        rotation[2] = 2.0 * (b * d + a * c)
        rotation[3] = 2.0 * (b * c + a * d)
        rotation[4] = 1.0 - 2.0 * (b * b + d * d)
        rotation[5] = 2.0 * (c * d - a * b)
        rotation[6] = 2.0 * (b * d - a * c)
        rotation[7] = 2.0 * (c * d + a * b)
        rotation[8] = 1.0 - 2.0 * (b * b + c * c)
        predict(dt, rotation, specificForceBody)
    }

    /**
     * Zero-velocity update (Groves eq. 15.31, 15.33): the device is known to be at rest, so the
     * whole velocity of the nominal state is error. Innovation `δz = −v̂`, `H = (0 −I 0 0 0)`.
     *
     * @param velocityNed velocity `v̂` of the nominal state in the NED frame, in m/s. Not modified.
     * @param noiseSd standard deviation per axis of the residual velocity while "at rest", in
     * m/s. It must reflect the motion the stationarity detector lets through (§15.3.2).
     * @return the 15 estimated errors `[δψ, δv, δp, b_a, b_g]` (error = estimate − truth) to feed
     * back: subtract `δψ`, `δv`, `δp` from the nominal state and add the bias elements to the
     * bias estimates (see the class documentation). The array is owned by the filter and
     * overwritten by the next update or [reset].
     * @throws IllegalArgumentException if [velocityNed] does not have 3 elements or [noiseSd] is
     * not finite and positive.
     * @throws IllegalStateException if the innovation covariance is not invertible, which means
     * the covariance is no longer positive semi-definite.
     */
    fun updateZeroVelocity(velocityNed: DoubleArray, noiseSd: Double): DoubleArray {
        require(velocityNed.size == MEASUREMENT_SIZE) { "velocityNed must have 3 elements" }
        for (i in 0 until MEASUREMENT_SIZE) {
            innovation[i] = -velocityNed[i]
        }
        return update(VELOCITY_INDEX, noiseSd)
    }

    /**
     * Zero position-displacement update (Groves eq. 15.26, 15.30): the device has not moved since
     * a position was held, so any displacement from it is error. Innovation
     * `δz = p̂(t0) − p̂(t)`, `H = (0 0 −I 0 0)`. Suited to long rests (§15.3.2).
     *
     * @param positionNed current position `p̂(t)` of the nominal state in the NED frame, in m.
     * Not modified.
     * @param heldPositionNed position `p̂(t0)` of the nominal state when the rest began, in m.
     * Not modified.
     * @param noiseSd standard deviation per axis of the residual displacement while "at rest",
     * in m.
     * @return the 15 estimated errors `[δψ, δv, δp, b_a, b_g]` (error = estimate − truth) to feed
     * back: subtract `δψ`, `δv`, `δp` from the nominal state and add the bias elements to the
     * bias estimates (see the class documentation). The array is owned by the filter and
     * overwritten by the next update or [reset].
     * @throws IllegalArgumentException if [positionNed] or [heldPositionNed] does not have 3
     * elements or [noiseSd] is not finite and positive.
     * @throws IllegalStateException if the innovation covariance is not invertible, which means
     * the covariance is no longer positive semi-definite.
     */
    fun updateZeroPositionDisplacement(
        positionNed: DoubleArray,
        heldPositionNed: DoubleArray,
        noiseSd: Double
    ): DoubleArray {
        require(positionNed.size == MEASUREMENT_SIZE) { "positionNed must have 3 elements" }
        require(heldPositionNed.size == MEASUREMENT_SIZE) {
            "heldPositionNed must have 3 elements"
        }
        for (i in 0 until MEASUREMENT_SIZE) {
            innovation[i] = heldPositionNed[i] - positionNed[i]
        }
        return update(POSITION_INDEX, noiseSd)
    }

    /**
     * Position update: an absolute position measurement, already expressed in the local NED frame
     * of the nominal state, observes the first [size] position error states.
     *
     * With the convention error = estimate − truth, the innovation `δz = p_fix − p̂` equals
     * `−δp + noise`, hence `H = −I` on the measured position states (the same sign as
     * [updateZeroPositionDisplacement]). With `b` the measured block (`δp_n, δp_e` for a
     * horizontal fix, `δp_n, δp_e, δp_d` otherwise) and `R` the leading [size]×[size] block of
     * [noiseCovarianceNed]:
     *
     * ```
     * S = P[b, b] + R                       (2×2 or 3×3, inverted in closed form)
     * K = −P[:, b] S⁻¹                       (15×size)
     * K[heading, :] = 0                     unless applyHeadingGain
     * x̂ = K δz                              (returned)
     * P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ    (Joseph form with the full R, then re-symmetrised)
     * ```
     *
     * The Joseph form is valid for any gain, so `P` stays consistent with the gain applied in
     * both cases. With [applyHeadingGain] the heading error ([HEADING_INDEX]) is corrected through
     * its correlation with the position error, which propagation builds while the device
     * accelerates horizontally (`F(v, ψ) = −[(C f)∧]`): the element returned for it is then not
     * zero and its variance shrinks. Without it the heading stays a consider state, exactly as in
     * the zero updates: its element is `0.0` and its variance does not decrease. A 2-component
     * update only changes the down position through its correlations with the measured states.
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param innovationNed innovation `δz = p_fix − p̂` in the NED frame, in m: at least [size]
     * elements, of which the first [size] are used. Not modified.
     * @param size number of measured components: 2 (north and east) or 3 (north, east, down).
     * @param noiseCovarianceNed 3×3 covariance of the measurement noise in the NED frame, in m².
     * Only its leading [size]×[size] block is read, which must be finite, symmetric and positive
     * semi-definite. Not modified.
     * @param applyHeadingGain `true` to keep the heading row of the gain, so the update corrects
     * the heading; `false` to zero it (heading as a consider state).
     * @return the 15 estimated errors `[δψ, δv, δp, b_a, b_g]` (error = estimate − truth) to feed
     * back: subtract `δψ`, `δv`, `δp` from the nominal state and add the bias elements to the
     * bias estimates (see the class documentation). The array is owned by the filter and
     * overwritten by the next update or [reset].
     * @throws IllegalArgumentException if [size] is not 2 or 3, [innovationNed] has fewer than
     * [size] elements or one of the used ones is not finite, or [noiseCovarianceNed] is not 3×3
     * or its leading block is not a finite, symmetric, positive semi-definite matrix.
     * @throws IllegalStateException if the innovation covariance is not invertible: `R` is
     * singular and so is the measured block of `P`, or the covariance is no longer positive
     * semi-definite. Nothing is modified.
     */
    fun updatePosition(
        innovationNed: DoubleArray,
        size: Int,
        noiseCovarianceNed: Matrix,
        applyHeadingGain: Boolean
    ): DoubleArray {
        requirePositionMeasurement(innovationNed, size, noiseCovarianceNed)
        loadNoise(noiseCovarianceNed, size)

        invertPositionInnovationCovariance(size)

        for (m in 0 until size) {
            innovation[m] = innovationNed[m]
        }

        // K = P Hᵀ S⁻¹ = −P[:, block] S⁻¹
        val offset = POSITION_INDEX
        val inverse = innovationCovarianceInverse
        for (i in 0 until STATE_SIZE) {
            for (m in 0 until size) {
                var sum = 0.0
                for (k in 0 until size) {
                    sum += p[i * STATE_SIZE + offset + k] * inverse[k * MEASUREMENT_SIZE + m]
                }
                gain[i * MEASUREMENT_SIZE + m] = -sum
            }
        }

        if (!applyHeadingGain) {
            // heading stays a consider state, as in the zero updates
            for (m in 0 until size) {
                gain[HEADING_INDEX * MEASUREMENT_SIZE + m] = 0.0
            }
        }

        // x̂ = K δz and K R
        for (i in 0 until STATE_SIZE) {
            var sum = 0.0
            for (m in 0 until size) {
                sum += gain[i * MEASUREMENT_SIZE + m] * innovation[m]
                var product = 0.0
                for (k in 0 until size) {
                    product += gain[i * MEASUREMENT_SIZE + k] * noise[k * MEASUREMENT_SIZE + m]
                }
                gainNoise[i * MEASUREMENT_SIZE + m] = product
            }
            corrections[i] = sum
        }

        // the augmented states use P and the gain actually applied, before P is overwritten
        augmentation?.update(
            offset,
            size,
            covariance,
            gain,
            inverse,
            noise,
            innovation,
            augmentedCorrections
        )
        rangeOffsets?.updateBlock(offset, size, covariance, inverse, innovation)

        // scratch = (I − K H) P, with −K H = K on the columns of the block
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = p[i * STATE_SIZE + j]
                for (m in 0 until size) {
                    sum += gain[i * MEASUREMENT_SIZE + m] * p[(offset + m) * STATE_SIZE + j]
                }
                scratch[i * STATE_SIZE + j] = sum
            }
        }
        // P = scratch (I − K H)ᵀ + (K R) Kᵀ
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = scratch[i * STATE_SIZE + j]
                for (m in 0 until size) {
                    val gainJm = gain[j * MEASUREMENT_SIZE + m]
                    sum += scratch[i * STATE_SIZE + offset + m] * gainJm +
                            gainNoise[i * MEASUREMENT_SIZE + m] * gainJm
                }
                p[i * STATE_SIZE + j] = sum
            }
        }

        symmetrise()
        return corrections
    }

    /**
     * Computes the normalised innovation squared (NIS) of a position fix,
     * `d² = δzᵀ S⁻¹ δz` with `S = P[b, b] + R` (`b` the first [size] position states), the
     * statistic that [updatePosition] would use as its innovation covariance. Under the filter
     * model it follows a chi-squared distribution with [size] degrees of freedom, so it is the
     * quantity to compare with a gate before accepting a fix (threshold `k²`, `k` the standard
     * deviation factor of the joint region of the chosen confidence; Groves 14.3.1 and 17.3.1).
     *
     * `S⁻¹` is computed with the same closed form (2×2 or 3×3) as [updatePosition]. Nothing of
     * the filter is modified (neither `P`, nor the augmentation, nor the arrays returned by the
     * updates); only scratch buffers that every update rebuilds before use are overwritten. Nothing
     * is allocated, not even to report a failure.
     *
     * @param innovationNed innovation `δz = p_fix − p̂` in the NED frame, in m: at least [size]
     * elements, of which the first [size] are used. Not modified.
     * @param size number of measured components: 2 (north and east) or 3 (north, east, down).
     * @param noiseCovarianceNed 3×3 covariance of the measurement noise in the NED frame, in m².
     * Only its leading [size]×[size] block is read, which must be finite, symmetric and positive
     * semi-definite. Not modified.
     * @return the statistic, in the unit of a squared number of standard deviations, or
     * [Double.NaN] when `S` is not positive definite.
     * @throws IllegalArgumentException if [size] is not 2 or 3, [innovationNed] has fewer than
     * [size] elements or one of the used ones is not finite, or [noiseCovarianceNed] is not 3×3
     * or its leading block is not a finite, symmetric, positive semi-definite matrix.
     */
    fun positionInnovationStatistic(
        innovationNed: DoubleArray,
        size: Int,
        noiseCovarianceNed: Matrix
    ): Double {
        requirePositionMeasurement(innovationNed, size, noiseCovarianceNed)
        loadNoise(noiseCovarianceNed, size)

        if (!tryInvertPositionInnovationCovariance(size)) {
            return Double.NaN
        }

        val inverse = innovationCovarianceInverse
        var statistic = 0.0
        for (m in 0 until size) {
            var sum = 0.0
            for (n in 0 until size) {
                sum += inverse[m * MEASUREMENT_SIZE + n] * innovationNed[n]
            }
            statistic += innovationNed[m] * sum
        }
        return statistic
    }

    /**
     * Range update: a distance to a located point (for example a Wi-Fi RTT access point), already
     * compared with the nominal state, observes the position error along the line of sight.
     *
     * With the convention error = estimate − truth (`δp = p̂ − p`), the point `a` and the unit
     * vector `u = (p̂ − a) / ‖p̂ − a‖` from the point to the device, the predicted range is
     * `ĥ = ‖p̂ − a‖` and the true one is `‖p − a‖ ≈ ĥ − uᵀ δp`. The innovation `δz = r − ĥ` therefore
     * equals `−uᵀ δp + noise`, hence the 1×15 observation matrix
     *
     * `H = (0 0 −uᵀ 0 0)`
     *
     * (the same sign as [updatePosition], with `−uᵀ` instead of `−I`). The update is scalar, so no
     * matrix is inverted:
     *
     * ```
     * S = uᵀ P[δp, δp] u + R                 (scalar)
     * K = P Hᵀ / S                           (15×1, K = −P[:, δp] u / S)
     * K[heading] = 0                         unless applyHeadingGain
     * x̂ = K δz                               (returned)
     * P ← (I − K H) P (I − K H)ᵀ + R K Kᵀ    (Joseph form, then re-symmetrised)
     * ```
     *
     * Several ranges of the same epoch applied one after the other give the same result as the
     * batch update with a diagonal `R`. [applyHeadingGain] has the meaning it has in
     * [updatePosition]. Active augmented states ([augmentation]) are updated with the same gain.
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param innovation innovation `δz = r − ĥ`, in m: finite.
     * @param unitNed unit vector `u` from the located point to the estimated position, in the NED
     * frame: at least 3 finite elements, of which the first 3 are used; it is expected to have unit
     * norm. Not modified.
     * @param variance variance `R` of the range noise (including the uncertainty of the point
     * projected on `u`), in m²: finite and positive.
     * @param applyHeadingGain `true` to keep the heading row of the gain, so the update corrects
     * the heading; `false` to zero it (heading as a consider state).
     * @param sourceId identifier of the access point, or [RangeOffsetStates.NO_SOURCE] (default)
     * for none. With a [rangeOffsets] set and an identifier, [innovation] is corrected with the
     * estimated offset of the access point (`δz − ô`, a slot is assigned if it has none, see
     * [RangeOffsetStates.acquire]) and the update is the joint one of the 15 states and the
     * offsets: with `g_x = P Hᵀ + C e_s`, `S = H P Hᵀ + 2 H C_s + Σ_ss + R`, the gain is
     * `K = g_x / S` and `P ← P − K g_xᵀ − g_x Kᵀ + S K Kᵀ` (Joseph form with the heading row of
     * `K` possibly zeroed). The distance clones of the [augmentation] receive the gain of the
     * filter but keep no correlation with the offsets (first-order approximation).
     * @param profile profile of the range (`RangeMeasurement.profile`), 0 by default: with offset states the
     * offset is that of the pair ([sourceId], [profile]), so two kinds of range of one access point do not share it.
     * @return the 15 estimated errors `[δψ, δv, δp, b_a, b_g]` (error = estimate − truth) to feed
     * back: subtract `δψ`, `δv`, `δp` from the nominal state and add the bias elements to the
     * bias estimates (see the class documentation). The array is owned by the filter and
     * overwritten by the next update or [reset].
     * @throws IllegalArgumentException if [innovation] is not finite, [unitNed] has fewer than 3
     * elements or one of the used ones is not finite, or [variance] is not finite and positive.
     * @throws IllegalStateException if the innovation variance is not positive, which means the
     * covariance is no longer positive semi-definite. Nothing is modified.
     */
    fun updateRange(
        innovation: Double,
        unitNed: DoubleArray,
        variance: Double,
        applyHeadingGain: Boolean,
        sourceId: Int = RangeOffsetStates.NO_SOURCE,
        profile: Int = 0
    ): DoubleArray {
        requireRange(innovation, unitNed, variance)
        val offsets = rangeOffsets
        if (offsets != null && sourceId != RangeOffsetStates.NO_SOURCE) {
            return updateRangeWithOffset(
                offsets,
                sourceId,
                profile,
                innovation,
                unitNed,
                variance,
                applyHeadingGain
            )
        }
        val s = rangeInnovationVariance(unitNed, variance)
        check(s > 0.0 && s.isFinite()) { "innovation covariance is not positive definite" }

        val offset = POSITION_INDEX
        val u0 = unitNed[0]
        val u1 = unitNed[1]
        val u2 = unitNed[2]

        // K = P Hᵀ / S = −P[:, δp] u / S in column 0 of gain, w = H P in column 1
        for (i in 0 until STATE_SIZE) {
            val base = i * STATE_SIZE + offset
            gain[i * MEASUREMENT_SIZE] =
                -(p[base] * u0 + p[base + 1] * u1 + p[base + 2] * u2) / s
            gain[i * MEASUREMENT_SIZE + 1] = -(
                    u0 * p[offset * STATE_SIZE + i] +
                            u1 * p[(offset + 1) * STATE_SIZE + i] +
                            u2 * p[(offset + 2) * STATE_SIZE + i]
                    )
        }
        if (!applyHeadingGain) {
            gain[HEADING_INDEX * MEASUREMENT_SIZE] = 0.0
        }

        for (i in 0 until STATE_SIZE) {
            corrections[i] = gain[i * MEASUREMENT_SIZE] * innovation
        }

        // the augmented states use P and the gain actually applied, before P is overwritten
        augmentation?.updateRange(
            offset,
            unitNed,
            covariance,
            gain,
            s,
            variance,
            innovation,
            augmentedCorrections
        )
        // a range without offset state still corrects the offsets it is correlated with
        offsets?.updateRangeWithoutOffset(unitNed, p, s, innovation)

        // scratch = (I − K H) P = P − K w
        for (i in 0 until STATE_SIZE) {
            val k = gain[i * MEASUREMENT_SIZE]
            for (j in 0 until STATE_SIZE) {
                scratch[i * STATE_SIZE + j] =
                    p[i * STATE_SIZE + j] - k * gain[j * MEASUREMENT_SIZE + 1]
            }
        }
        // P = scratch (I − K H)ᵀ + R K Kᵀ = scratch − (scratch Hᵀ) Kᵀ + R K Kᵀ
        for (i in 0 until STATE_SIZE) {
            val scratchH = -(
                    scratch[i * STATE_SIZE + offset] * u0 +
                            scratch[i * STATE_SIZE + offset + 1] * u1 +
                            scratch[i * STATE_SIZE + offset + 2] * u2
                    )
            val k = gain[i * MEASUREMENT_SIZE]
            for (j in 0 until STATE_SIZE) {
                val kj = gain[j * MEASUREMENT_SIZE]
                p[i * STATE_SIZE + j] =
                    scratch[i * STATE_SIZE + j] - scratchH * kj + variance * k * kj
            }
        }

        symmetrise()
        return corrections
    }

    /**
     * Computes the normalised innovation squared (NIS) of a range, `d² = δz² / S` with
     * `S = uᵀ P[δp, δp] u + R`, the statistic that [updateRange] would use as its innovation
     * covariance. Under the filter model it follows a chi-squared distribution with one degree of
     * freedom, so it is the quantity to compare with a gate before accepting a range (Groves 14.3.1
     * and 17.3.1).
     *
     * Nothing of the filter is modified. Nothing is allocated.
     *
     * @param innovation innovation `δz = r − ĥ`, in m: finite.
     * @param unitNed unit vector `u` from the located point to the estimated position, in the NED
     * frame: at least 3 finite elements. Not modified.
     * @param variance variance `R` of the range noise, in m²: finite and positive.
     * @param sourceId identifier of the access point, or [RangeOffsetStates.NO_SOURCE] (default);
     * with [rangeOffsets] set the innovation is corrected with the estimated offset and `S`
     * includes its variance and its covariance with the position (see [updateRange]). No slot is
     * assigned.
     * @param profile profile of the range, 0 by default (see [updateRange]).
     * @return the statistic, unitless, or [Double.NaN] when `S` is not positive.
     * @throws IllegalArgumentException if [innovation] is not finite, [unitNed] has fewer than 3
     * elements or one of the used ones is not finite, or [variance] is not finite and positive.
     */
    fun rangeInnovationStatistic(
        innovation: Double,
        unitNed: DoubleArray,
        variance: Double,
        sourceId: Int = RangeOffsetStates.NO_SOURCE,
        profile: Int = 0
    ): Double {
        requireRange(innovation, unitNed, variance)
        val offsets = rangeOffsets
        if (offsets != null && sourceId != RangeOffsetStates.NO_SOURCE) {
            val slot = offsets.findSlot(sourceId, profile)
            val s = rangeInnovationVariance(unitNed, variance) +
                    2.0 * offsets.rangeCross(slot, unitNed) + offsets.varianceOf(sourceId, profile)
            val delta = innovation - offsets.offsetOf(sourceId, profile)
            return if (s > 0.0 && s.isFinite()) delta * delta / s else Double.NaN
        }
        val s = rangeInnovationVariance(unitNed, variance)
        return if (s > 0.0 && s.isFinite()) innovation * innovation / s else Double.NaN
    }

    /**
     * Vertical position update: a measurement of the down coordinate of the position in the local
     * NED frame, for example the height of a floor the device is known to stay on. With the
     * convention error = estimate − truth, the innovation `δz = d_ref − d̂` equals `−δp_d + noise`,
     * hence `H = (0 0 0 0 0 −1 0 0 0 0 0 0 0 0 0)`, the same sign as [updatePosition]. It is
     * the down row of [updateZeroPositionDisplacement] and of a 3-component [updatePosition]
     * without the horizontal rows:
     *
     * ```
     * S = P[d, d] + R                        (scalar)
     * K = −P[:, d] / S                        (15×1, optimal gain)
     * K[i] = 0 for i ∉ {v_d, p_d}            (consider states)
     * x̂ = K δz                              (returned)
     * P ← (I − K H) P (I − K H)ᵀ + R K Kᵀ    (Joseph form, valid for the restricted K)
     * ```
     *
     * Only the down velocity and the down position are corrected. The tilt, the biases, the
     * horizontal position and velocity and the heading are consider states: a vertical measurement
     * of a hand-held device (the hand bounces) is read through their correlation with the down
     * position as their error, and the optimal gain made a flat walk 4 to 4.6 times worse
     * horizontally. Their covariance still shrinks consistently through the Joseph form (their
     * correlation with the down position is kept, not removed). The augmented states
     * ([augmentation]) use the gain actually applied, and the range offsets ([rangeOffsets]),
     * which are estimated states, keep their own optimal gain (their cross covariance with the
     * filter is independent of the filter gain applied).
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param innovationDown innovation `δz = d_ref − d̂`, in m: finite.
     * @param variance variance `R` of the measurement, in m²: finite and positive.
     * @return the 15 estimated errors `[δψ, δv, δp, b_a, b_g]` (error = estimate − truth) to feed
     * back, as in [updatePosition]. The array is owned by the filter and overwritten by the next
     * update or [reset].
     * @throws IllegalArgumentException if [innovationDown] is not finite or [variance] is not
     * finite and positive.
     * @throws IllegalStateException if the innovation variance is not positive, which means the
     * covariance is no longer positive semi-definite. Nothing is modified.
     */
    fun updateVerticalPosition(innovationDown: Double, variance: Double): DoubleArray {
        return updateScalar(POSITION_INDEX + 2, innovationDown, variance)
    }

    /**
     * Vertical velocity update: a measurement of the down component of the velocity in the local
     * NED frame, for example zero while the device stays on a floor. With error = estimate −
     * truth, the innovation `δz = v_ref − v̂_d` equals `−δv_d + noise`, hence
     * `H = (0 0 0 0 0 0 0 −1 0 0 0 0 0 0 0)` on the down velocity state. The gain, the Joseph
     * form, the restriction of the gain to the down velocity and the down position, the augmented
     * states and the range offsets are handled as in [updateVerticalPosition], with `S = P[v_d, v_d] + R`.
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param velocityDown innovation `δz = v_ref − v̂_d`, in m/s: finite.
     * @param variance variance `R` of the measurement, in (m/s)²: finite and positive.
     * @return the 15 estimated errors, owned by the filter, as in [updateVerticalPosition].
     * @throws IllegalArgumentException if [velocityDown] is not finite or [variance] is not finite
     * and positive.
     * @throws IllegalStateException if the innovation variance is not positive. Nothing is
     * modified.
     */
    fun updateVerticalVelocity(velocityDown: Double, variance: Double): DoubleArray {
        return updateScalar(VELOCITY_INDEX + 2, velocityDown, variance)
    }

    /**
     * Computes the normalised innovation squared `d² = δz² / S` of a vertical position
     * measurement, with `S = P[d, d] + R`, the statistic that [updateVerticalPosition] would use.
     * Under the filter model it follows a chi-squared distribution with one degree of freedom.
     *
     * Nothing of the filter is modified. Nothing is allocated.
     *
     * @param innovationDown innovation `δz = d_ref − d̂`, in m: finite.
     * @param variance variance `R` of the measurement, in m²: finite and positive.
     * @return the statistic, unitless, or [Double.NaN] when `S` is not positive.
     * @throws IllegalArgumentException if [innovationDown] is not finite or [variance] is not
     * finite and positive.
     */
    fun verticalPositionInnovationStatistic(innovationDown: Double, variance: Double): Double {
        requireScalar(innovationDown, variance)
        val down = POSITION_INDEX + 2
        val s = p[down * STATE_SIZE + down] + variance
        return if (s > 0.0 && s.isFinite()) innovationDown * innovationDown / s else Double.NaN
    }

    /**
     * Horizontal velocity update: a measurement of the horizontal velocity, given in a frame
     * rotated about the down axis (the walking frame of a pedestrian dead reckoning: along the
     * direction of walking and across it), already compared with the nominal state.
     *
     * Let `u = (alongNorth, alongEast) / ‖·‖` be the unit vector of the along axis in the local NED
     * frame and `c = (−u_E, u_N)` the across axis (90° to the right of `u`, seen from above). The
     * innovations of both axes `δz_a = v_a − v̂·u` and `δz_c = v_c − v̂·c` (measurement minus
     * estimate) are rotated to north and east,
     *
     * ```
     * δz = δz_a u + δz_c c                                  (2×1, north and east)
     * R  = σ_a² u uᵀ + σ_c² c cᵀ                            (2×2)
     * ```
     *
     * With error = estimate − truth (`δv = v̂ − v`), `δz = −δv_{N,E} + noise`, hence
     * `H = (0 0 0 −I₂ 0 0 0 0 0 0 0 0 0)` on the north and east velocity states (same sign as
     * [updatePosition]).
     *
     * **Dependence on the heading.** When the direction `u` of the measurement comes from the
     * heading of the nominal state, a heading error `δψ_d` turns the measured velocity by the same
     * angle: `δz = −δv_{N,E} + v c δψ_d + noise`, with `v` the [headingSpeed], the speed that is
     * measured along `u`. Then `H` has `h = v c` on [HEADING_INDEX]. Leaving it out would state that
     * the velocity is known whatever the heading is, which destroys the correlation between both
     * that a position fix needs to correct the heading: with fixes every 3 s the heading of a
     * simulated walk of 5 minutes turned by more than 100 degrees.
     *
     * The update is the one of [updatePosition] with a restricted gain:
     *
     * ```
     * S = H P Hᵀ + R                          (2×2, inverted in closed form)
     * K = P Hᵀ S⁻¹                            (15×2)
     * K[i] = 0 for i ∉ {δv, δp}               (consider states: attitude and heading, biases)
     * x̂ = K δz                                (returned)
     * P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ     (Joseph form, valid for the restricted K)
     * ```
     *
     * Only the velocity and the position are corrected. A pedestrian velocity is a model (steps
     * times a stride length), not a measurement of the inertial velocity: reading its error
     * through the correlations as tilt, biases or heading error would make the filter follow the
     * model errors. Their covariance still shrinks consistently through the Joseph form. The
     * augmented states ([augmentation]) use the gain actually applied and the range offsets
     * ([rangeOffsets]) keep their own optimal gain, as in [updateVerticalPosition].
     * One of the variances may be much larger than the other to observe a single axis (for
     * example across-track `σ_c²` large when only the step length is trusted).
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param alongNorth north component of the along axis in the NED frame: finite.
     * @param alongEast east component of the along axis in the NED frame: finite. Both cannot be
     * zero; the vector is normalised.
     * @param alongInnovation innovation of the along axis, in m/s: finite.
     * @param acrossInnovation innovation of the across axis, in m/s: finite.
     * @param alongVariance variance of the along measurement, in (m/s)²: finite and positive.
     * @param acrossVariance variance of the across measurement, in (m/s)²: finite and positive.
     * @param headingSpeed speed `v` measured along the along axis, in m/s, when the direction of
     * that axis comes from the heading of the nominal state; 0 (the default) when the direction is
     * known independently of it. Finite.
     * @return the 15 estimated errors `[δψ, δv, δp, b_a, b_g]` (error = estimate − truth) to feed
     * back, as in [updatePosition]. The array is owned by the filter and overwritten by the next
     * update or [reset].
     * @throws IllegalArgumentException if an argument is not finite, the along axis is zero or a
     * variance is not positive.
     * @throws IllegalStateException if the innovation covariance is not positive definite.
     * Nothing is modified.
     */
    fun updateHorizontalVelocity(
        alongNorth: Double,
        alongEast: Double,
        alongInnovation: Double,
        acrossInnovation: Double,
        alongVariance: Double,
        acrossVariance: Double,
        headingSpeed: Double = 0.0
    ): DoubleArray {
        requireHorizontalVelocity(
            alongNorth, alongEast, alongInnovation, acrossInnovation, alongVariance, acrossVariance,
            headingSpeed
        )
        check(
            prepareHorizontalVelocity(
                alongNorth, alongEast, alongInnovation, acrossInnovation, alongVariance,
                acrossVariance, headingSpeed
            )
        ) { "innovation covariance is not positive definite" }

        val size = HORIZONTAL_SIZE
        val offset = VELOCITY_INDEX
        val inverse = innovationCovarianceInverse

        // With the change of variables δv' = δv − h δψ_d the measurement is δz = −δv' + noise, as in
        // the other updates of a block. The gain is the one of the original states; that of the
        // heading is zero, so it is the same in both.
        shearVelocityByHeading(-headingSensitivity[0], -headingSensitivity[1])

        // K = P Hᵀ S⁻¹, restricted to the velocity and the position states
        for (i in 0 until STATE_SIZE) {
            val corrected = i >= VELOCITY_INDEX && i < ACCELEROMETER_BIAS_INDEX
            for (m in 0 until size) {
                var sum = 0.0
                if (corrected) {
                    for (k in 0 until size) {
                        var pht = p[i * STATE_SIZE + offset + k]
                        if (i < offset + size) {
                            // row of the original velocity state
                            pht += headingSensitivity[i - offset] *
                                    p[HEADING_INDEX * STATE_SIZE + offset + k]
                        }
                        sum += pht * inverse[k * MEASUREMENT_SIZE + m]
                    }
                }
                gain[i * MEASUREMENT_SIZE + m] = -sum
            }
        }

        // x̂ = K δz and K R
        for (i in 0 until STATE_SIZE) {
            var sum = 0.0
            for (m in 0 until size) {
                sum += gain[i * MEASUREMENT_SIZE + m] * innovation[m]
                var product = 0.0
                for (k in 0 until size) {
                    product += gain[i * MEASUREMENT_SIZE + k] * noise[k * MEASUREMENT_SIZE + m]
                }
                gainNoise[i * MEASUREMENT_SIZE + m] = product
            }
            corrections[i] = sum
        }

        // the augmented states and offsets use P and the gain actually applied, before P changes
        augmentation?.update(
            offset,
            size,
            covariance,
            gain,
            inverse,
            noise,
            innovation,
            augmentedCorrections
        )
        rangeOffsets?.updateBlock(offset, size, covariance, inverse, innovation)

        // scratch = (I − K H) P, with −K H = K on the columns of the block
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = p[i * STATE_SIZE + j]
                for (m in 0 until size) {
                    sum += gain[i * MEASUREMENT_SIZE + m] * p[(offset + m) * STATE_SIZE + j]
                }
                scratch[i * STATE_SIZE + j] = sum
            }
        }
        // P = scratch (I − K H)ᵀ + (K R) Kᵀ
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = scratch[i * STATE_SIZE + j]
                for (m in 0 until size) {
                    val gainJm = gain[j * MEASUREMENT_SIZE + m]
                    sum += scratch[i * STATE_SIZE + offset + m] * gainJm +
                            gainNoise[i * MEASUREMENT_SIZE + m] * gainJm
                }
                p[i * STATE_SIZE + j] = sum
            }
        }

        shearVelocityByHeading(headingSensitivity[0], headingSensitivity[1])
        symmetrise()
        return corrections
    }

    /**
     * Computes the normalised innovation squared `d² = δzᵀ S⁻¹ δz` of a horizontal velocity
     * measurement, with the `S = H P Hᵀ + R` of the update, the statistic that
     * [updateHorizontalVelocity] would use. Under the filter model it follows a chi-squared
     * distribution with two degrees of freedom, so it is the quantity to compare with a gate.
     *
     * Nothing of the filter is modified (only scratch buffers that every update rebuilds are
     * overwritten). Nothing is allocated.
     *
     * @param alongNorth north component of the along axis in the NED frame: finite.
     * @param alongEast east component of the along axis in the NED frame: finite, not both zero.
     * @param alongInnovation innovation of the along axis, in m/s: finite.
     * @param acrossInnovation innovation of the across axis, in m/s: finite.
     * @param alongVariance variance of the along measurement, in (m/s)²: finite and positive.
     * @param acrossVariance variance of the across measurement, in (m/s)²: finite and positive.
     * @param headingSpeed speed measured along the along axis when its direction comes from the
     * heading of the nominal state, as in [updateHorizontalVelocity], in m/s: finite.
     * @return the statistic, unitless, or [Double.NaN] when `S` is not positive definite.
     * @throws IllegalArgumentException if an argument is not finite, the along axis is zero or a
     * variance is not positive.
     */
    fun horizontalVelocityInnovationStatistic(
        alongNorth: Double,
        alongEast: Double,
        alongInnovation: Double,
        acrossInnovation: Double,
        alongVariance: Double,
        acrossVariance: Double,
        headingSpeed: Double = 0.0
    ): Double {
        requireHorizontalVelocity(
            alongNorth, alongEast, alongInnovation, acrossInnovation, alongVariance, acrossVariance,
            headingSpeed
        )
        if (!prepareHorizontalVelocity(
                alongNorth, alongEast, alongInnovation, acrossInnovation, alongVariance,
                acrossVariance, headingSpeed
            )
        ) {
            return Double.NaN
        }
        val inverse = innovationCovarianceInverse
        val z0 = innovation[0]
        val z1 = innovation[1]
        return z0 * (inverse[0] * z0 + inverse[1] * z1) +
                z1 * (inverse[MEASUREMENT_SIZE] * z0 + inverse[MEASUREMENT_SIZE + 1] * z1)
    }

    /**
     * Re-initialises the down velocity and the down position errors: the caller has just replaced
     * both in the nominal state by values obtained independently of the filter (for example the
     * inertial integration since a known state, or a known height). It is the vertical counterpart
     * of [reinitialisePosition]: the rows and the columns of both states are cleared, also in the
     * cross covariances of the augmented states and the range offsets, and their 2×2 block becomes
     *
     * ```
     * P[v_d, v_d] = velocityVariance      P[v_d, p_d] = covariance
     * P[p_d, v_d] = covariance            P[p_d, p_d] = positionVariance
     * ```
     *
     * Every other element is kept, so `P` is block diagonal in both states and stays positive
     * semi-definite. The propagation builds the correlations with the tilt and the accelerometer
     * bias again.
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param velocityVariance variance of the down velocity, in (m/s)²: finite, not negative.
     * @param positionVariance variance of the down position, in m²: finite, not negative.
     * @param covariance covariance between both, in m²/s, with
     * `covariance² ≤ velocityVariance · positionVariance`.
     * @throws IllegalArgumentException if a variance is negative or not finite or the block is not
     * positive semi-definite.
     */
    fun reinitialiseVertical(
        velocityVariance: Double,
        positionVariance: Double,
        covariance: Double
    ) {
        requireNonNegative(velocityVariance, "velocityVariance")
        requireNonNegative(positionVariance, "positionVariance")
        require(covariance * covariance <= velocityVariance * positionVariance) {
            "the block must be positive semi-definite"
        }
        val v = VELOCITY_INDEX + 2
        val d = POSITION_INDEX + 2
        for (j in 0 until STATE_SIZE) {
            p[v * STATE_SIZE + j] = 0.0
            p[j * STATE_SIZE + v] = 0.0
            p[d * STATE_SIZE + j] = 0.0
            p[j * STATE_SIZE + d] = 0.0
        }
        p[v * STATE_SIZE + v] = velocityVariance
        p[d * STATE_SIZE + d] = positionVariance
        p[v * STATE_SIZE + d] = covariance
        p[d * STATE_SIZE + v] = covariance
        augmentation?.clearCrossRows(v, 1)
        augmentation?.clearCrossRows(d, 1)
        rangeOffsets?.clearCrossRows(v, 1)
        rangeOffsets?.clearCrossRows(d, 1)
    }

    /**
     * Re-initialises the position error with an independent measurement: the filter has just
     * replaced the position of the nominal state by a fix, so the position error is now that of
     * the fix, `R`, and is uncorrelated with the rest of the state. Use it to recover from a
     * position that no longer agrees with the fixes (for example after rejecting many of them),
     * instead of applying a huge innovation (Groves 16.3.1 and 17.3.1).
     *
     * On the covariance `P`:
     * - the leading [size]×[size] block of the position covariance becomes the symmetrised `R`;
     * - the covariance between those position states and every other state, including the
     *   remaining position state of a 2-component fix (the down position), is zeroed;
     * - [velocityStandardDeviation]² is added to the variance of the velocity states of the
     *   replaced axes. A position that left the gate was carried there by a velocity error the
     *   covariance did not cover, and the fix says nothing about the velocity: the added variance
     *   is what lets the next fixes correct it through the correlation the propagation builds
     *   again (`P_pv ≈ P_vv t`). Adding a non-negative diagonal keeps `P` positive semi-definite;
     * - every other element keeps its value, so tilt, heading and the biases keep their
     *   variances and mutual correlations; `P` stays symmetric and, being block diagonal in the
     *   replaced states, positive semi-definite if it was.
     *
     * Augmented states ([augmentation]): the clones and the path state are separate states that
     * were correlated with the replaced position error. Their covariance and estimates are kept,
     * but their cross covariance with the replaced states is cleared (`FilterAugmentation.clearCrossRows`),
     * so the joint covariance stays consistent and a distance in progress is not invalidated.
     * The distance estimate itself (the clone estimates) is not touched: the caller decides
     * whether a re-initialised position still belongs to the same track.
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected.
     *
     * @param noiseCovarianceNed 3×3 covariance of the fix in the NED frame, in m². Only its
     * leading [size]×[size] block is read, which must be finite, symmetric and positive
     * semi-definite. Not modified.
     * @param size number of replaced components: 2 (north and east) or 3 (north, east, down).
     * @param velocityStandardDeviation standard deviation, in m/s, of the velocity error the
     * position error is attributed to; its square is added to the variance of the first [size]
     * velocity states. 0 (the default) leaves the velocity covariance untouched.
     * @throws IllegalArgumentException if [size] is not 2 or 3, [noiseCovarianceNed] is not 3×3
     * or its leading block is not a finite, symmetric, positive semi-definite matrix, or
     * [velocityStandardDeviation] is negative or not finite.
     */
    fun reinitialisePosition(
        noiseCovarianceNed: Matrix,
        size: Int,
        velocityStandardDeviation: Double = 0.0
    ) {
        requirePositionSize(size)
        requirePositionNoise(noiseCovarianceNed, size)
        requireNonNegative(velocityStandardDeviation, "velocityStandardDeviation")

        val first = POSITION_INDEX
        val end = POSITION_INDEX + size
        for (i in first until end) {
            for (j in 0 until STATE_SIZE) {
                p[i * STATE_SIZE + j] = 0.0
                p[j * STATE_SIZE + i] = 0.0
            }
        }
        for (m in 0 until size) {
            for (n in 0 until size) {
                p[(first + m) * STATE_SIZE + first + n] = 0.5 * (
                        noiseCovarianceNed.getElementAt(m, n) +
                                noiseCovarianceNed.getElementAt(n, m)
                        )
            }
        }
        val velocityVariance = velocityStandardDeviation * velocityStandardDeviation
        for (m in 0 until size) {
            p[(VELOCITY_INDEX + m) * STATE_SIZE + VELOCITY_INDEX + m] += velocityVariance
        }
        augmentation?.clearCrossRows(first, size)
        rangeOffsets?.clearCrossRows(first, size)
        symmetrise()
    }

    /**
     * Adds to the covariance the uncertainty of the alignment between the local frame of the
     * nominal state and the frame of the absolute position fixes (the map frame): a yaw error
     * about the down axis and a horizontal translation error. Call it once, at the instant the
     * alignment is set (the coarse map-yaw initialisation), before the first position update that
     * relies on it.
     *
     * ## Model
     *
     * The alignment was fitted to a stretch of track whose centroid is `p̄` (the pivot). If its yaw
     * is wrong by `ε` (estimate − truth, positive about the down axis, i.e. clockwise seen from
     * above: north towards east), the whole estimated track, expressed in the frame of the fixes,
     * is the true one rotated by `ε` about the vertical through the pivot. A constant heading
     * error of the attitude has the same effect on the integrated trajectory, so both are one
     * quantity, carried by the heading state `δψ_d` ([HEADING_INDEX]).
     *
     * ## Derivation of the signs
     *
     * With the convention of the class, error = estimate − truth and `Ĉ = (I + [δψ∧]) C`. For a
     * heading-only error `δψ = (0, 0, ε)`, the estimated attitude is the true one followed by a
     * rotation by `ε` about down, and `[δψ∧] a = δψ × a = ε ẑ × a = ε (−a_e, a_n, 0)` for any
     * vector `a = (a_n, a_e, a_d)`. The mechanisation integrates `v' = Ĉ f + g` and `p' = v`, and
     * gravity is along `ẑ`, which that rotation leaves unchanged, so velocity and displacement
     * from the pivot are rotated in the same way:
     *
     * ```
     * v̂     = (I + [δψ∧]) v             ⇒  δv = v̂ − v = ε ẑ × v
     * p̂ − p̄ = (I + [δψ∧]) (p − p̄)       ⇒  δp = p̂ − p = ε ẑ × (p − p̄)
     * ```
     *
     * To first order in `ε` the true lever arm and velocity can be replaced by the estimated ones,
     * `l = p̂ − p̄` and `v̂`, which are the ones the caller has. Hence
     *
     * ```
     * δψ_d = ε
     * δv_n = −ε v_e      δv_e = ε v_n
     * δp_n = −ε l_e      δp_e = ε l_n
     * ```
     *
     * that is, the error state is `ε j` with the sensitivity vector `j` (zero elsewhere):
     *
     * ```
     * j[HEADING_INDEX]      =  1
     * j[VELOCITY_INDEX]     = −velocityEast
     * j[VELOCITY_INDEX + 1] =  velocityNorth
     * j[POSITION_INDEX]     = −leverEast
     * j[POSITION_INDEX + 1] =  leverNorth
     * ```
     *
     * (`j[δv] = ẑ × v̂`, `j[δp] = ẑ × l`). These signs are checked numerically by a unit test that
     * integrates a track with the true attitude and with `(I + [δψ∧]) C`.
     *
     * ## What is added
     *
     * The yaw error is independent of the errors already in `P`, so its covariance adds:
     *
     * ```
     * P ← P + σ_yaw² j jᵀ + σ_t² (e_pn e_pnᵀ + e_pe e_peᵀ)
     * ```
     *
     * The first term has rank one: heading, horizontal velocity and horizontal position errors
     * become fully correlated through the lever arm, which is what lets a later
     * [updatePosition] with `applyHeadingGain = true` turn a position innovation across the
     * lever into a heading correction (a fix 1 m off across a lever of 10 m is a yaw error of
     * 0.1 rad, see the class documentation). The second term is the variance `σ_t²` of the
     * translation of the alignment on the north and east position states, uncorrelated between
     * them and with everything else. A term that is the sum of two positive semi-definite
     * matrices is added, so `P` stays symmetric and positive semi-definite.
     *
     * The down position, the tilt, the vertical velocity and the biases are not touched.
     *
     * ## Limits
     *
     * - The model is linear in `ε`: see "Large heading errors" in the class documentation. With a
     *   yaw standard deviation of about 24 degrees the filter did not diverge in simulation, and
     *   converged slowly; nothing was measured on a device.
     * - The position clones of the augmented states (see [augmentation]) are points of the same
     *   frame, so the same errors move them. With [augmentedSensitivity] (`ẑ × (a − p̄)` for a
     *   clone at `a`) they receive the yaw term and the translation
     *   (`FilterAugmentation.addAlignmentUncertainty`), and a displacement that starts at a mark
     *   made before the alignment keeps a consistent covariance. With `null` the cross covariances
     *   are left as they are and such a clone does not see the alignment.
     * - A second call adds a second, independent, yaw error: do not call it again for the same
     *   alignment.
     *
     * Nothing is allocated. Nothing is modified when an argument is rejected. A zero standard
     * deviation adds nothing for its term; with both at zero `P` is left bit-identical.
     *
     * @param yawStandardDeviation standard deviation `σ_yaw` of the yaw of the alignment, in rad.
     * @param leverNorth north component of the lever arm `l = p̂ − p̄` from the pivot of the
     * alignment to the current position of the nominal state, in m.
     * @param leverEast east component of the lever arm, in m.
     * @param velocityNorth north component of the velocity `v̂` of the nominal state, in m/s.
     * @param velocityEast east component of the velocity of the nominal state, in m/s.
     * @param translationStandardDeviation standard deviation `σ_t` per horizontal axis of the
     * translation of the alignment, in m.
     * @param augmentedSensitivity sensitivity of every augmented column to the yaw error
     * (`FilterAugmentation.MAX_COLUMNS` elements; zero for the path state and inactive columns), or
     * `null` (the default) to leave the augmented states as they are.
     * @throws IllegalArgumentException if a standard deviation is negative or not finite, a
     * lever arm or velocity component is not finite, or [augmentedSensitivity] is too short.
     */
    fun addAlignmentUncertainty(
        yawStandardDeviation: Double,
        leverNorth: Double,
        leverEast: Double,
        velocityNorth: Double,
        velocityEast: Double,
        translationStandardDeviation: Double,
        augmentedSensitivity: DoubleArray? = null
    ) {
        requireNonNegative(yawStandardDeviation, "yawStandardDeviation")
        requireNonNegative(translationStandardDeviation, "translationStandardDeviation")
        require(leverNorth.isFinite() && leverEast.isFinite()) { "the lever arm must be finite" }
        require(velocityNorth.isFinite() && velocityEast.isFinite()) {
            "the velocity must be finite"
        }
        require(
            augmentedSensitivity == null ||
                    augmentedSensitivity.size >= FilterAugmentation.MAX_COLUMNS
        ) { "augmentedSensitivity must have at least ${FilterAugmentation.MAX_COLUMNS} elements" }

        if (yawStandardDeviation > 0.0) {
            val variance = yawStandardDeviation * yawStandardDeviation
            // j is zero outside the heading and the horizontal velocity and position states
            for (row in HEADING_INDEX..POSITION_INDEX + 1) {
                val rowSensitivity = alignmentSensitivity(
                    row, leverNorth, leverEast, velocityNorth, velocityEast
                )
                for (column in HEADING_INDEX..POSITION_INDEX + 1) {
                    // σ² (j_r j_c): the product of the two sensitivities commutes exactly, so
                    // the term is symmetric to the last bit and P needs no re-symmetrisation
                    p[row * STATE_SIZE + column] += variance * (
                            rowSensitivity * alignmentSensitivity(
                                column, leverNorth, leverEast, velocityNorth, velocityEast
                            )
                            )
                }
            }
        }

        if (translationStandardDeviation > 0.0) {
            val variance = translationStandardDeviation * translationStandardDeviation
            for (i in POSITION_INDEX until POSITION_INDEX + HORIZONTAL_SIZE) {
                p[i * STATE_SIZE + i] += variance
            }
        }

        val augmented = augmentation
        if (augmented != null && augmentedSensitivity != null) {
            for (row in 0 until STATE_SIZE) {
                alignmentSensitivities[row] = alignmentSensitivity(
                    row, leverNorth, leverEast, velocityNorth, velocityEast
                )
            }
            augmented.addAlignmentUncertainty(
                yawStandardDeviation * yawStandardDeviation,
                alignmentSensitivities,
                augmentedSensitivity,
                translationStandardDeviation * translationStandardDeviation
            )
        }
    }

    /**
     * Rotates the horizontal components of the attitude, velocity and position errors about the
     * down axis, each block by its own angle: `P ← G P Gᵀ` with `G` made of the rotations
     * `[[cos θ, −sin θ], [sin θ, cos θ]]` on the north and east components of each block, and the
     * same for the cross covariances of the augmented states (whose position clones turn by
     * [positionRad]) and of the range offsets. It is the reset of the error state after the
     * nominal state was turned about the down axis by finite angles (the heading correction of a
     * position fix applied as a rotation): the error of a vector that was turned is turned with
     * it. A block whose angle is zero is left bit-identical. Nothing is allocated.
     *
     * @param attitudeRad angle of the tilt errors, in radians.
     * @param velocityRad angle of the horizontal velocity errors, in radians.
     * @param positionRad angle of the horizontal position errors and of the position clones, in
     * radians.
     * @throws IllegalArgumentException if an angle is not finite.
     */
    fun rotateHorizontalErrors(attitudeRad: Double, velocityRad: Double, positionRad: Double) {
        require(attitudeRad.isFinite() && velocityRad.isFinite() && positionRad.isFinite()) {
            "the angles must be finite"
        }
        rotateHorizontalBlock(ATTITUDE_INDEX, attitudeRad)
        rotateHorizontalBlock(VELOCITY_INDEX, velocityRad)
        rotateHorizontalBlock(POSITION_INDEX, positionRad)
        if (positionRad != 0.0) {
            augmentation?.rotateClones(sin(positionRad), cos(positionRad))
        }
        symmetrise()
    }

    /**
     * Rotates the north and east components of one block of error states in `P` (rows and
     * columns) and in the cross covariances of the augmented states and the range offsets.
     *
     * @param n index of the north component of the block.
     * @param angle angle of the rotation, in radians; nothing is done when it is zero.
     */
    private fun rotateHorizontalBlock(n: Int, angle: Double) {
        if (angle == 0.0) {
            return
        }
        val sin = sin(angle)
        val cos = cos(angle)
        val e = n + 1
        for (j in 0 until STATE_SIZE) {
            val north = p[n * STATE_SIZE + j]
            val east = p[e * STATE_SIZE + j]
            p[n * STATE_SIZE + j] = cos * north - sin * east
            p[e * STATE_SIZE + j] = sin * north + cos * east
        }
        for (j in 0 until STATE_SIZE) {
            val north = p[j * STATE_SIZE + n]
            val east = p[j * STATE_SIZE + e]
            p[j * STATE_SIZE + n] = cos * north - sin * east
            p[j * STATE_SIZE + e] = sin * north + cos * east
        }
        augmentation?.rotateCrossRows(n, sin, cos)
        rangeOffsets?.rotateCrossRows(n, sin, cos)
    }

    /**
     * Expresses the covariance in a rotated navigation frame: `P ← T P Tᵀ` with
     * `T = diag(C, C, C, I, I)`. It is the change of the error state when the local frame is
     * replaced by another one, for which a position reads `p' = C p + t` and a velocity
     * `v' = C v` (re-anchoring of a map). The attitude, velocity and position errors are vectors of
     * the navigation frame and turn with it; the biases are in the body frame and do not change. A
     * translation does not change an error, so it is not an argument.
     *
     * Unlike [rotateHorizontalErrors], which turns horizontal components about the down axis by an
     * angle per block, [rotation] is a full 3×3 matrix, the same for every block.
     *
     * Everything the filter keeps in the local frame is turned with `P`: the cross covariances,
     * clones, estimates and path row of the [augmentation] ([FilterAugmentation.transform]) and
     * the cross covariances of the [rangeOffsets] ([RangeOffsetStates.transform]), so the caller
     * must not transform them again. The corrections returned by the last update
     * ([augmentedCorrections] included) are outputs of that update and are left as they are, so
     * apply them before calling this. The nominal state belongs to the caller. Nothing is
     * allocated.
     *
     * @param rotation rotation matrix `C` from the old local axes to the new ones, 9 elements
     * row-major. It is expected to be orthonormal, which is not checked. Not modified.
     * @throws IllegalArgumentException if [rotation] does not have 9 finite elements. Nothing is
     * modified.
     */
    fun rotateFrame(rotation: DoubleArray) {
        require(rotation.size == MEASUREMENT_SIZE * MEASUREMENT_SIZE) {
            "rotation must have 9 elements"
        }
        for (i in rotation.indices) {
            require(rotation[i].isFinite()) { "rotation must be finite" }
        }
        // T P, then (T P) Tᵀ; the blocks of the frame are the first three of the state
        for (block in ATTITUDE_INDEX..POSITION_INDEX step MEASUREMENT_SIZE) {
            for (j in 0 until STATE_SIZE) {
                rotateTriple(p, block * STATE_SIZE + j, STATE_SIZE, rotation)
            }
        }
        for (block in ATTITUDE_INDEX..POSITION_INDEX step MEASUREMENT_SIZE) {
            for (i in 0 until STATE_SIZE) {
                rotateTriple(p, i * STATE_SIZE + block, 1, rotation)
            }
        }
        symmetrise()
        augmentation?.transform(rotation)
        rangeOffsets?.transform(rotation)
    }

    /**
     * Copies the error covariance `P`.
     *
     * @param result array of [STATE_SIZE]² elements that receives `P` row-major, in the state
     * order and units of the class documentation.
     * @throws IllegalArgumentException if [result] does not have [STATE_SIZE]² elements.
     */
    fun getCovariance(result: DoubleArray) {
        require(result.size == p.size) { "result must have 225 elements" }
        p.copyInto(result)
    }

    /**
     * Gets one element of the error covariance `P`.
     *
     * @param row row, in `0 until STATE_SIZE`.
     * @param column column, in `0 until STATE_SIZE`.
     * @return `P[row, column]`, in the product of the units of both states.
     * @throws IllegalArgumentException if [row] or [column] is out of range.
     */
    fun getCovarianceAt(row: Int, column: Int): Double {
        require(row in 0 until STATE_SIZE) { "row must be in 0 until 15" }
        require(column in 0 until STATE_SIZE) { "column must be in 0 until 15" }
        return p[row * STATE_SIZE + column]
    }

    /**
     * Gets the standard deviation of every state: the square roots of the diagonal of `P`.
     *
     * @param result array of [STATE_SIZE] elements that receives the standard deviations, in the
     * state order and units of the class documentation.
     * @throws IllegalArgumentException if [result] does not have [STATE_SIZE] elements.
     */
    fun getStandardDeviations(result: DoubleArray) {
        require(result.size == STATE_SIZE) { "result must have 15 elements" }
        for (i in 0 until STATE_SIZE) {
            // rounding can leave a tiny negative variance on a state that is known exactly
            result[i] = sqrt(maxOf(p[i * STATE_SIZE + i], 0.0))
        }
    }

    /**
     * Clones the current position error `δp` into an augmented slot (the cross covariance with
     * every other state is taken from the current joint covariance). Typically called at the
     * instant a point is marked. Without an [augmentation], or with the slot not configured,
     * nothing happens.
     *
     * @param slot one of [FilterAugmentation.START], [FilterAugmentation.END],
     * [FilterAugmentation.ROLLING] or [FilterAugmentation.PATH] (0 to 3).
     * @param positionEstimate 3 elements that seed the estimate of the clone, or `null` for zero.
     * Not modified.
     * @return `true` when the clone was taken, `false` when there is no augmentation or the slot
     * is not configured.
     * @throws IllegalArgumentException if [slot] is not in 0 to 3 or [positionEstimate] is not
     * `null` and does not have 3 elements.
     */
    internal fun markClone(slot: Int, positionEstimate: DoubleArray? = null): Boolean {
        require(slot in FilterAugmentation.START..FilterAugmentation.PATH) {
            "slot must be in 0..3"
        }
        require(positionEstimate == null || positionEstimate.size == MEASUREMENT_SIZE) {
            "positionEstimate must have 3 elements"
        }
        return augmentation?.cloneCurrentPosition(slot, covariance, positionEstimate) ?: false
    }

    /**
     * Releases an augmented slot: its columns are cleared and no longer propagated. Without an
     * [augmentation] nothing happens.
     *
     * @param slot one of [FilterAugmentation.START], [FilterAugmentation.END],
     * [FilterAugmentation.ROLLING] or [FilterAugmentation.PATH] (0 to 3).
     * @throws IllegalArgumentException if [slot] is not in 0 to 3.
     */
    internal fun releaseClone(slot: Int) {
        require(slot in FilterAugmentation.START..FilterAugmentation.PATH) {
            "slot must be in 0..3"
        }
        augmentation?.release(slot)
    }

    /**
     * Closes a chord of the path length (chord mode): the augmented path state jumps by
     * `uᵀ (δp − δr)` where `δr` is the rolling clone, see [FilterAugmentation.applyPathChord].
     * The rolling clone is not re-cloned: call [markClone] afterwards. Without an [augmentation]
     * nothing happens.
     *
     * @param direction unit direction of the chord (north, east, down), at least 3 elements. Not
     * modified.
     * @return `true` when applied, `false` when there is no augmentation, it is not valid or the
     * path or rolling slots are not active.
     * @throws IllegalArgumentException if [direction] has fewer than 3 elements.
     */
    internal fun addPathChord(direction: DoubleArray): Boolean {
        return augmentation?.applyPathChord(covariance, direction) ?: false
    }

    /**
     * Gets the covariance of the displacement between the start clone and the end clone, or the
     * current position while the end is not cloned (`Σ_Δ`, local NED, in m²).
     *
     * @param result 3×3 matrix that receives the covariance.
     * @return `true` when it was written, `false` when there is no augmentation, it is not valid
     * (after [reset]) or the start clone is not active; [result] is then untouched.
     * @throws IllegalArgumentException if [result] is not 3×3.
     */
    internal fun getDisplacementCovariance(result: Matrix): Boolean {
        require(result.rows == MEASUREMENT_SIZE && result.columns == MEASUREMENT_SIZE) {
            "result must be 3x3"
        }
        return augmentation?.getDisplacementCovariance(covariance, result) ?: false
    }

    /**
     * Gets the variance of the augmented path length state.
     *
     * @return the variance in m², or `NaN` when there is no augmentation, the path state is not
     * active or the augmentation is not valid.
     */
    internal fun getAugmentedVariance(): Double = augmentation?.getPathVariance() ?: Double.NaN

    /**
     * Makes the covariance of the horizontal position, the horizontal velocity and the tilt large
     * and independent, keeping the nominal state: used when many measurements of several sources
     * disagree with the state, which shows that the covariance does not describe its error. The
     * next measurements then correct those states with a large gain, as after a start.
     *
     * For the north and east elements of each block the variance becomes the largest of the
     * current one and the square of the given standard deviation, and their covariance with every
     * other state, including the augmented ones ([augmentation], [rangeOffsets]), is zeroed. The
     * down position and velocity, the heading and the biases keep their variances and mutual
     * correlations, so `P` stays symmetric and positive semi-definite. Nothing is allocated.
     *
     * @param positionStandardDeviation standard deviation of the north and east positions, in m,
     * finite and not negative.
     * @param velocityStandardDeviation standard deviation of the north and east velocities, in
     * m/s, finite and not negative.
     * @param tiltStandardDeviation standard deviation of the two tilt errors, in rad, finite and
     * not negative.
     * @throws IllegalArgumentException if an argument is negative or not finite. Nothing is
     * modified.
     */
    internal fun reinitialiseHorizontalCovariance(
        positionStandardDeviation: Double,
        velocityStandardDeviation: Double,
        tiltStandardDeviation: Double
    ) {
        requireNonNegative(positionStandardDeviation, "positionStandardDeviation")
        requireNonNegative(velocityStandardDeviation, "velocityStandardDeviation")
        requireNonNegative(tiltStandardDeviation, "tiltStandardDeviation")
        reinitialiseHorizontalBlock(POSITION_INDEX, positionStandardDeviation)
        reinitialiseHorizontalBlock(VELOCITY_INDEX, velocityStandardDeviation)
        reinitialiseHorizontalBlock(ATTITUDE_INDEX, tiltStandardDeviation)
    }

    /**
     * Offset [updateRange] subtracts from the innovation of a range of an access point: the
     * estimated one or, when the access point has no slot yet, its prior.
     *
     * Nothing of the filter is modified and no slot is assigned.
     *
     * @param sourceId identifier of the access point, or [RangeOffsetStates.NO_SOURCE].
     * @param profile profile of the range, 0 by default.
     * @return the offset `ô`, in m; zero without [rangeOffsets] or without identifier.
     */
    internal fun rangeOffsetOf(sourceId: Int, profile: Int = 0): Double =
        if (sourceId == RangeOffsetStates.NO_SOURCE) 0.0 else rangeOffsets?.offsetOf(sourceId, profile) ?: 0.0

    /**
     * Copies the transition matrix `Φ` built by the last propagation that had a non-zero
     * interval. It exists for tests, so that a reference implementation (for example a dense
     * filter with augmented states) uses exactly the same `Φ` instead of re-deriving it. Before
     * the first propagation it is all zeros.
     *
     * @param result array of [STATE_SIZE]² elements that receives `Φ` row-major.
     * @throws IllegalArgumentException if [result] does not have [STATE_SIZE]² elements.
     */
    internal fun getTransition(result: DoubleArray) {
        require(result.size == phi.size) { "result must have 225 elements" }
        phi.copyInto(result)
    }

    /**
     * Element of the sensitivity `j` of the error state to a yaw error of the alignment, see
     * [addAlignmentUncertainty]: `1` for the heading, `ẑ × v̂` for the velocity and `ẑ × l` for
     * the position.
     *
     * @param index index of the state, in `0 until STATE_SIZE`.
     * @param leverNorth north component of the lever arm, in m.
     * @param leverEast east component of the lever arm, in m.
     * @param velocityNorth north component of the velocity, in m/s.
     * @param velocityEast east component of the velocity, in m/s.
     * @return `j[index]`: rad/rad, m/s per rad or m per rad; zero for every other state.
     */
    private fun alignmentSensitivity(
        index: Int,
        leverNorth: Double,
        leverEast: Double,
        velocityNorth: Double,
        velocityEast: Double
    ): Double = when (index) {
        HEADING_INDEX -> 1.0
        VELOCITY_INDEX -> -velocityEast
        VELOCITY_INDEX + 1 -> velocityNorth
        POSITION_INDEX -> -leverEast
        POSITION_INDEX + 1 -> leverNorth
        else -> 0.0
    }

    /**
     * Builds `Φ = I + F dt` (Groves eq. 14.72 with the system matrix of eq. 14.73).
     *
     * @param dt propagation interval in seconds.
     * @param c body-to-navigation rotation `C_b^n`, 9 elements row-major.
     * @param f bias-compensated specific force in the body frame, in m/s².
     */
    private fun buildTransition(dt: Double, c: DoubleArray, f: DoubleArray) {
        phi.fill(0.0)
        for (i in 0 until STATE_SIZE) {
            phi[i * STATE_SIZE + i] = 1.0
        }

        // specific force resolved in the navigation frame, C f
        val fn = c[0] * f[0] + c[1] * f[1] + c[2] * f[2]
        val fe = c[3] * f[0] + c[4] * f[1] + c[5] * f[2]
        val fd = c[6] * f[0] + c[7] * f[1] + c[8] * f[2]

        // F21 dt = −[(C f)∧] dt
        setTransition(VELOCITY_INDEX, ATTITUDE_INDEX + 1, fd * dt)
        setTransition(VELOCITY_INDEX, ATTITUDE_INDEX + 2, -fe * dt)
        setTransition(VELOCITY_INDEX + 1, ATTITUDE_INDEX, -fd * dt)
        setTransition(VELOCITY_INDEX + 1, ATTITUDE_INDEX + 2, fn * dt)
        setTransition(VELOCITY_INDEX + 2, ATTITUDE_INDEX, fe * dt)
        setTransition(VELOCITY_INDEX + 2, ATTITUDE_INDEX + 1, -fn * dt)

        for (i in 0 until MEASUREMENT_SIZE) {
            // δp' = δv
            setTransition(POSITION_INDEX + i, VELOCITY_INDEX + i, dt)
            for (j in 0 until MEASUREMENT_SIZE) {
                val value = c[i * MEASUREMENT_SIZE + j] * dt
                // δψ' = C b_g
                setTransition(ATTITUDE_INDEX + i, GYROSCOPE_BIAS_INDEX + j, value)
                // δv' = ... + C b_a
                setTransition(VELOCITY_INDEX + i, ACCELEROMETER_BIAS_INDEX + j, value)
            }
        }
    }

    /**
     * Fills [halfNoise] with the diagonal of `Q/2` of the step.
     *
     * @param attitude half noise of each attitude error state.
     * @param velocity half noise of each velocity error state.
     * @param accelerometerBias half noise of each accelerometer bias state.
     * @param gyroscopeBias half noise of each gyroscope bias state.
     */
    private fun fillHalfNoise(
        attitude: Double,
        velocity: Double,
        accelerometerBias: Double,
        gyroscopeBias: Double
    ) {
        halfNoise.fill(0.0)
        for (i in 0 until MEASUREMENT_SIZE) {
            halfNoise[ATTITUDE_INDEX + i] = attitude
            halfNoise[VELOCITY_INDEX + i] = velocity
            halfNoise[ACCELEROMETER_BIAS_INDEX + i] = accelerometerBias
            halfNoise[GYROSCOPE_BIAS_INDEX + i] = gyroscopeBias
        }
    }

    /**
     * Sets one element of the transition matrix `Φ`.
     *
     * @param row row of the element, in `0 until STATE_SIZE`.
     * @param column column of the element, in `0 until STATE_SIZE`.
     * @param value value of the element.
     */
    private fun setTransition(row: Int, column: Int, value: Double) {
        phi[row * STATE_SIZE + column] = value
    }

    /**
     * Joint range update of the 15 states and the range offsets, see [updateRange].
     *
     * @param offsets offset states of the filter.
     * @param sourceId identifier of the access point.
     * @param profile profile of the range.
     * @param rawInnovation innovation `r − ĥ` without the offset.
     * @param unitNed unit vector, at least 3 finite elements.
     * @param variance noise variance `R`, finite and positive.
     * @param applyHeadingGain whether the heading row of the gain is kept.
     * @return the 15 estimated errors, owned by the filter.
     * @throws IllegalStateException if the innovation variance is not positive. Nothing is
     * modified.
     */
    private fun updateRangeWithOffset(
        offsets: RangeOffsetStates,
        sourceId: Int,
        profile: Int,
        rawInnovation: Double,
        unitNed: DoubleArray,
        variance: Double,
        applyHeadingGain: Boolean
    ): DoubleArray {
        val position = POSITION_INDEX
        val u0 = unitNed[0]
        val u1 = unitNed[1]
        val u2 = unitNed[2]
        val delta = rawInnovation - offsets.offsetOf(sourceId, profile)
        val s = rangeInnovationVariance(unitNed, variance) +
                2.0 * offsets.rangeCross(offsets.findSlot(sourceId, profile), unitNed) +
                offsets.varianceOf(sourceId, profile)
        check(s > 0.0 && s.isFinite()) { "innovation covariance is not positive definite" }

        // from here the slot of the access point exists (a new one starts uncorrelated, as assumed)
        val slot = offsets.acquire(sourceId, profile)

        // g_x = P Hᵀ + C e_s, with H = −uᵀ on the position states
        for (i in 0 until STATE_SIZE) {
            val base = i * STATE_SIZE + position
            rangeGainTerm[i] = -(p[base] * u0 + p[base + 1] * u1 + p[base + 2] * u2) +
                    offsets.getCross(i, slot)
        }
        for (i in 0 until STATE_SIZE) {
            gain[i * MEASUREMENT_SIZE] = rangeGainTerm[i] / s
        }
        if (!applyHeadingGain) {
            gain[HEADING_INDEX * MEASUREMENT_SIZE] = 0.0
        }
        for (i in 0 until STATE_SIZE) {
            corrections[i] = gain[i * MEASUREMENT_SIZE] * delta
        }

        augmentation?.updateRange(
            position,
            unitNed,
            covariance,
            gain,
            s,
            variance,
            delta,
            augmentedCorrections
        )
        offsets.updateRange(slot, unitNed, rangeGainTerm, s, delta)

        // P = P − K g_xᵀ − g_x Kᵀ + S K Kᵀ
        for (i in 0 until STATE_SIZE) {
            val ki = gain[i * MEASUREMENT_SIZE]
            val gi = rangeGainTerm[i]
            for (j in 0 until STATE_SIZE) {
                val kj = gain[j * MEASUREMENT_SIZE]
                p[i * STATE_SIZE + j] += -ki * rangeGainTerm[j] - gi * kj + s * ki * kj
            }
        }

        symmetrise()
        return corrections
    }

    /**
     * Innovation variance of a range, `S = uᵀ P[δp, δp] u + R`.
     *
     * @param unitNed unit vector, at least 3 elements.
     * @param variance noise variance `R`, in m².
     * @return the variance, in m².
     */
    private fun rangeInnovationVariance(unitNed: DoubleArray, variance: Double): Double {
        val o = POSITION_INDEX
        var sum = 0.0
        for (a in 0 until MEASUREMENT_SIZE) {
            var row = 0.0
            for (b in 0 until MEASUREMENT_SIZE) {
                row += p[(o + a) * STATE_SIZE + o + b] * unitNed[b]
            }
            sum += unitNed[a] * row
        }
        return sum + variance
    }

    /**
     * Checks the arguments of a range update.
     *
     * @param innovation innovation, must be finite.
     * @param unitNed unit vector, at least 3 finite elements.
     * @param variance noise variance, finite and positive.
     * @throws IllegalArgumentException if an argument is rejected.
     */
    private fun requireRange(innovation: Double, unitNed: DoubleArray, variance: Double) {
        require(innovation.isFinite()) { "innovation must be finite" }
        require(unitNed.size >= MEASUREMENT_SIZE) { "unitNed must have at least 3 elements" }
        for (i in 0 until MEASUREMENT_SIZE) {
            require(unitNed[i].isFinite()) { "unitNed must be finite" }
        }
        require(variance.isFinite() && variance > 0.0) { "variance must be finite and positive" }
    }

    /**
     * Checks the arguments of a scalar update.
     *
     * @param innovation innovation, must be finite.
     * @param variance noise variance, finite and positive.
     * @throws IllegalArgumentException if an argument is rejected.
     */
    private fun requireScalar(innovation: Double, variance: Double) {
        require(innovation.isFinite()) { "innovation must be finite" }
        require(variance.isFinite() && variance > 0.0) { "variance must be finite and positive" }
    }

    /**
     * Checks the arguments of a horizontal velocity update.
     *
     * @throws IllegalArgumentException if an argument is rejected.
     */
    private fun requireHorizontalVelocity(
        alongNorth: Double,
        alongEast: Double,
        alongInnovation: Double,
        acrossInnovation: Double,
        alongVariance: Double,
        acrossVariance: Double,
        headingSpeed: Double
    ) {
        require(alongNorth.isFinite() && alongEast.isFinite()) { "along axis must be finite" }
        require(alongNorth != 0.0 || alongEast != 0.0) { "along axis must not be zero" }
        require(alongInnovation.isFinite() && acrossInnovation.isFinite()) {
            "innovation must be finite"
        }
        require(alongVariance.isFinite() && alongVariance > 0.0) {
            "alongVariance must be finite and positive"
        }
        require(acrossVariance.isFinite() && acrossVariance > 0.0) {
            "acrossVariance must be finite and positive"
        }
        require(headingSpeed.isFinite()) { "headingSpeed must be finite" }
    }

    /**
     * Rotates the walking-frame measurement of a horizontal velocity update to north and east:
     * stores the innovation in [innovation] and `R` in [noise] (2×2, stride [MEASUREMENT_SIZE]),
     * the column `h = v c` of `H` for the heading in [headingSensitivity] and the inverse of
     * `S = H P Hᵀ + R` in [innovationCovarianceInverse].
     *
     * @return `true` when `S` is positive definite, `false` otherwise (the inverse is then not
     * meaningful). Nothing is allocated.
     */
    private fun prepareHorizontalVelocity(
        alongNorth: Double,
        alongEast: Double,
        alongInnovation: Double,
        acrossInnovation: Double,
        alongVariance: Double,
        acrossVariance: Double,
        headingSpeed: Double
    ): Boolean {
        val norm = sqrt(alongNorth * alongNorth + alongEast * alongEast)
        val un = alongNorth / norm
        val ue = alongEast / norm
        // across axis c = (−ue, un)
        innovation[0] = alongInnovation * un - acrossInnovation * ue
        innovation[1] = alongInnovation * ue + acrossInnovation * un
        val rnn = alongVariance * un * un + acrossVariance * ue * ue
        val ree = alongVariance * ue * ue + acrossVariance * un * un
        val rne = (alongVariance - acrossVariance) * un * ue
        noise[0] = rnn
        noise[1] = rne
        noise[MEASUREMENT_SIZE] = rne
        noise[MEASUREMENT_SIZE + 1] = ree

        val offset = VELOCITY_INDEX
        val h0 = -headingSpeed * ue
        val h1 = headingSpeed * un
        headingSensitivity[0] = h0
        headingSensitivity[1] = h1
        val vn = offset * STATE_SIZE
        val ve = (offset + 1) * STATE_SIZE
        val variance = p[HEADING_INDEX * STATE_SIZE + HEADING_INDEX]
        val c0 = p[vn + HEADING_INDEX]
        val c1 = p[ve + HEADING_INDEX]
        val s00 = p[vn + offset] - 2.0 * h0 * c0 + h0 * h0 * variance + rnn
        val s01 = p[vn + offset + 1] - h1 * c0 - h0 * c1 + h0 * h1 * variance + rne
        val s10 = s01
        val s11 = p[ve + offset + 1] - 2.0 * h1 * c1 + h1 * h1 * variance + ree
        val determinant = s00 * s11 - s01 * s10
        if (!(determinant.isFinite() && determinant > 0.0 && s00 > 0.0)) {
            return false
        }
        val inverse = innovationCovarianceInverse
        inverse[0] = s11 / determinant
        inverse[1] = -s01 / determinant
        inverse[MEASUREMENT_SIZE] = -s10 / determinant
        inverse[MEASUREMENT_SIZE + 1] = s00 / determinant
        return true
    }

    /**
     * Replaces the horizontal velocity errors by `δv + (north, east) δψ_d` in the covariance and in
     * the cross covariances of the augmented states and the range offsets (a congruence, undone by
     * the opposite arguments). Nothing is allocated.
     *
     * @param north multiple of the heading error added to the north velocity error, in m/s.
     * @param east multiple of the heading error added to the east velocity error, in m/s.
     */
    private fun shearVelocityByHeading(north: Double, east: Double) {
        if (north == 0.0 && east == 0.0) {
            return
        }
        for (m in 0 until HORIZONTAL_SIZE) {
            val factor = if (m == 0) north else east
            val target = VELOCITY_INDEX + m
            for (j in 0 until STATE_SIZE) {
                p[target * STATE_SIZE + j] += factor * p[HEADING_INDEX * STATE_SIZE + j]
            }
            for (j in 0 until STATE_SIZE) {
                p[j * STATE_SIZE + target] += factor * p[j * STATE_SIZE + HEADING_INDEX]
            }
            augmentation?.addScaledCrossRow(target, HEADING_INDEX, factor)
            rangeOffsets?.addScaledCrossRow(target, HEADING_INDEX, factor)
        }
    }

    /**
     * Scalar measurement update with `H = −1` on the single state [index] (Joseph form), with the
     * gain restricted to the down velocity and the down position (consider-state treatment: the
     * other rows, heading included, are zeroed). The Joseph form is valid for any gain.
     *
     * @param index index of the measured state.
     * @param innovationValue innovation `δz`, finite.
     * @param variance noise variance `R`, finite and positive.
     * @return the estimated errors for all 15 states, owned by the filter.
     * @throws IllegalStateException if the innovation variance is not positive. Nothing is
     * modified.
     */
    private fun updateScalar(index: Int, innovationValue: Double, variance: Double): DoubleArray {
        requireScalar(innovationValue, variance)
        val s = p[index * STATE_SIZE + index] + variance
        check(s > 0.0 && s.isFinite()) { "innovation covariance is not positive definite" }

        // K = −P[:, index] / S in column 0 of gain
        for (i in 0 until STATE_SIZE) {
            gain[i * MEASUREMENT_SIZE] = -p[i * STATE_SIZE + index] / s
        }
        // consider-state treatment: only the down velocity and the down position are corrected
        for (i in 0 until STATE_SIZE) {
            if (i != VELOCITY_INDEX + 2 && i != POSITION_INDEX + 2) {
                gain[i * MEASUREMENT_SIZE] = 0.0
            }
        }

        for (i in 0 until STATE_SIZE) {
            corrections[i] = gain[i * MEASUREMENT_SIZE] * innovationValue
        }

        // the augmented states and offsets use P and the gain actually applied, before P changes
        innovation[0] = innovationValue
        innovationCovarianceInverse[0] = 1.0 / s
        noise[0] = variance
        augmentation?.update(
            index,
            1,
            covariance,
            gain,
            innovationCovarianceInverse,
            noise,
            innovation,
            augmentedCorrections
        )
        rangeOffsets?.updateBlock(index, 1, covariance, innovationCovarianceInverse, innovation)

        // scratch = (I − K H) P = P + K P[index, :]
        for (i in 0 until STATE_SIZE) {
            val k = gain[i * MEASUREMENT_SIZE]
            for (j in 0 until STATE_SIZE) {
                scratch[i * STATE_SIZE + j] = p[i * STATE_SIZE + j] + k * p[index * STATE_SIZE + j]
            }
        }
        // P = scratch (I − K H)ᵀ + R K Kᵀ
        for (i in 0 until STATE_SIZE) {
            val k = gain[i * MEASUREMENT_SIZE]
            val scratchIndex = scratch[i * STATE_SIZE + index]
            for (j in 0 until STATE_SIZE) {
                val kj = gain[j * MEASUREMENT_SIZE]
                p[i * STATE_SIZE + j] =
                    scratch[i * STATE_SIZE + j] + scratchIndex * kj + variance * k * kj
            }
        }

        symmetrise()
        return corrections
    }

    /**
     * Measurement update for `H = −I` on the 3-element block that starts at [offset], with the
     * innovation already stored in [innovation] and `R = noiseSd² I`.
     *
     * @param offset index of the first state of the measured 3-element block.
     * @param noiseSd standard deviation per axis of the measurement noise, in the unit of the
     * measurement.
     * @return the estimated errors `x̂ = K δz` for all 15 states, owned by the filter.
     * @throws IllegalArgumentException if [noiseSd] is not finite and positive.
     * @throws IllegalStateException if the innovation covariance is not invertible.
     */
    private fun update(offset: Int, noiseSd: Double): DoubleArray {
        require(noiseSd.isFinite() && noiseSd > 0.0) { "noiseSd must be finite and positive" }
        val r = noiseSd * noiseSd

        invertInnovationCovariance(offset, r)

        // K = P Hᵀ S⁻¹ = −P[:, block] S⁻¹
        val inverse = innovationCovarianceInverse
        for (i in 0 until STATE_SIZE) {
            for (m in 0 until MEASUREMENT_SIZE) {
                var sum = 0.0
                for (k in 0 until MEASUREMENT_SIZE) {
                    sum += p[i * STATE_SIZE + offset + k] * inverse[k * MEASUREMENT_SIZE + m]
                }
                gain[i * MEASUREMENT_SIZE + m] = -sum
            }
        }

        // heading is a consider state: no gain, so it is never corrected (see class documentation)
        for (m in 0 until MEASUREMENT_SIZE) {
            gain[HEADING_INDEX * MEASUREMENT_SIZE + m] = 0.0
        }

        // x̂ = K δz
        for (i in 0 until STATE_SIZE) {
            var sum = 0.0
            for (m in 0 until MEASUREMENT_SIZE) {
                sum += gain[i * MEASUREMENT_SIZE + m] * innovation[m]
            }
            corrections[i] = sum
        }

        // the augmented states use P and the gain actually applied, before P is overwritten
        augmentation?.update(
            offset,
            covariance,
            gain,
            inverse,
            r,
            innovation,
            augmentedCorrections
        )
        rangeOffsets?.updateBlock(offset, MEASUREMENT_SIZE, covariance, inverse, innovation)

        // scratch = (I − K H) P, with −K H = K on the columns of the block
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = p[i * STATE_SIZE + j]
                for (m in 0 until MEASUREMENT_SIZE) {
                    sum += gain[i * MEASUREMENT_SIZE + m] * p[(offset + m) * STATE_SIZE + j]
                }
                scratch[i * STATE_SIZE + j] = sum
            }
        }
        // P = scratch (I − K H)ᵀ + K R Kᵀ
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = scratch[i * STATE_SIZE + j]
                for (m in 0 until MEASUREMENT_SIZE) {
                    val gainJm = gain[j * MEASUREMENT_SIZE + m]
                    sum += scratch[i * STATE_SIZE + offset + m] * gainJm +
                            r * gain[i * MEASUREMENT_SIZE + m] * gainJm
                }
                p[i * STATE_SIZE + j] = sum
            }
        }

        symmetrise()
        return corrections
    }

    /**
     * Inverts `S = P[block, block] + r I` in closed form (adjugate over determinant) into
     * [innovationCovarianceInverse].
     *
     * @param offset index of the first state of the measured 3-element block.
     * @param r measurement noise variance `noiseSd²`, in the squared unit of the measurement.
     * @throws IllegalStateException if the innovation covariance is not positive definite.
     */
    private fun invertInnovationCovariance(offset: Int, r: Double) {
        val s = innovationCovariance
        s[0] = p[offset * STATE_SIZE + offset] + r
        s[1] = p[offset * STATE_SIZE + offset + 1]
        s[2] = p[offset * STATE_SIZE + offset + 2]
        s[3] = p[(offset + 1) * STATE_SIZE + offset]
        s[4] = p[(offset + 1) * STATE_SIZE + offset + 1] + r
        s[5] = p[(offset + 1) * STATE_SIZE + offset + 2]
        s[6] = p[(offset + 2) * STATE_SIZE + offset]
        s[7] = p[(offset + 2) * STATE_SIZE + offset + 1]
        s[8] = p[(offset + 2) * STATE_SIZE + offset + 2] + r

        invertInnovationCovariance()
    }

    /**
     * Inverts `S = P[b, b] + R` of a position update in closed form into
     * [innovationCovarianceInverse] (3×3 row-major layout; a 2×2 inverse fills its upper-left
     * block), with `b` the first [size] position states and `R` taken from [noise].
     *
     * @param size number of measured components, 2 or 3.
     * @throws IllegalStateException if the innovation covariance is not positive definite.
     */
    private fun invertPositionInnovationCovariance(size: Int) {
        check(tryInvertPositionInnovationCovariance(size)) {
            "innovation covariance is not positive definite"
        }
    }

    /**
     * Requires a position measurement size of 2 or 3.
     *
     * @param size number of measured components.
     * @throws IllegalArgumentException if [size] is not 2 or 3.
     */
    private fun requirePositionSize(size: Int) {
        require(size == HORIZONTAL_SIZE || size == MEASUREMENT_SIZE) { "size must be 2 or 3" }
    }

    /**
     * Requires a valid noise covariance for a position measurement.
     *
     * @param noiseCovarianceNed 3×3 noise covariance.
     * @param size number of measured components, 2 or 3.
     * @throws IllegalArgumentException if it is not 3×3 or its leading block is not a finite,
     * symmetric, positive semi-definite matrix.
     */
    private fun requirePositionNoise(noiseCovarianceNed: Matrix, size: Int) {
        require(CovarianceChecks.isValid(noiseCovarianceNed, size, false)) {
            "noiseCovarianceNed must be 3x3 with a finite, symmetric and positive " +
                    "semi-definite leading block"
        }
    }

    /**
     * Requires a valid position measurement: size, innovation and noise covariance.
     *
     * @param innovationNed innovation, at least [size] finite elements.
     * @param size number of measured components, 2 or 3.
     * @param noiseCovarianceNed 3×3 noise covariance.
     * @throws IllegalArgumentException if any of them is invalid.
     */
    private fun requirePositionMeasurement(
        innovationNed: DoubleArray,
        size: Int,
        noiseCovarianceNed: Matrix
    ) {
        requirePositionSize(size)
        require(innovationNed.size >= size) { "innovationNed must have at least $size elements" }
        for (i in 0 until size) {
            require(innovationNed[i].isFinite()) { "innovationNed must be finite" }
        }
        requirePositionNoise(noiseCovarianceNed, size)
    }

    /**
     * Copies the leading block of a noise covariance into [noise], symmetrised so that `K R Kᵀ`
     * is symmetric up to rounding.
     *
     * @param noiseCovarianceNed 3×3 noise covariance, already validated.
     * @param size number of measured components, 2 or 3.
     */
    private fun loadNoise(noiseCovarianceNed: Matrix, size: Int) {
        for (m in 0 until size) {
            for (n in 0 until size) {
                noise[m * MEASUREMENT_SIZE + n] = 0.5 * (
                        noiseCovarianceNed.getElementAt(m, n) +
                                noiseCovarianceNed.getElementAt(n, m)
                        )
            }
        }
    }

    /**
     * Same as [invertPositionInnovationCovariance] but reports a covariance that is not positive
     * definite instead of throwing, so that it allocates nothing in that case.
     *
     * @param size number of measured components, 2 or 3.
     * @return `true` when [innovationCovarianceInverse] holds the inverse, `false` when `S` is
     * not positive definite (the inverse is then not meaningful).
     */
    private fun tryInvertPositionInnovationCovariance(size: Int): Boolean {
        val offset = POSITION_INDEX
        val s = innovationCovariance
        for (m in 0 until size) {
            for (n in 0 until size) {
                s[m * MEASUREMENT_SIZE + n] = p[(offset + m) * STATE_SIZE + offset + n] +
                        noise[m * MEASUREMENT_SIZE + n]
            }
        }
        if (size == MEASUREMENT_SIZE) {
            return tryInvertInnovationCovariance()
        }

        val s00 = s[0]
        val s01 = s[1]
        val s10 = s[MEASUREMENT_SIZE]
        val s11 = s[MEASUREMENT_SIZE + 1]
        val determinant = s00 * s11 - s01 * s10
        // a positive determinant alone would also accept a negative definite matrix
        if (!(determinant.isFinite() && determinant > 0.0 && s00 > 0.0)) {
            return false
        }
        val inverse = innovationCovarianceInverse
        inverse[0] = s11 / determinant
        inverse[1] = -s01 / determinant
        inverse[MEASUREMENT_SIZE] = -s10 / determinant
        inverse[MEASUREMENT_SIZE + 1] = s00 / determinant
        return true
    }

    /**
     * Inverts the 3×3 matrix held in [innovationCovariance] in closed form (adjugate over
     * determinant) into [innovationCovarianceInverse].
     *
     * @throws IllegalStateException if the matrix is not positive definite.
     */
    private fun invertInnovationCovariance() {
        check(tryInvertInnovationCovariance()) { "innovation covariance is not positive definite" }
    }

    /**
     * Same as [invertInnovationCovariance] but reports a matrix that is not positive definite
     * (a leading principal minor, the determinant included, that is not finite and positive)
     * instead of throwing.
     *
     * @return `true` when [innovationCovarianceInverse] holds the inverse, `false` otherwise (it
     * is then left untouched).
     */
    private fun tryInvertInnovationCovariance(): Boolean {
        val s00 = innovationCovariance[0]
        val s01 = innovationCovariance[1]
        val s02 = innovationCovariance[2]
        val s10 = innovationCovariance[3]
        val s11 = innovationCovariance[4]
        val s12 = innovationCovariance[5]
        val s20 = innovationCovariance[6]
        val s21 = innovationCovariance[7]
        val s22 = innovationCovariance[8]

        val c00 = s11 * s22 - s12 * s21
        val c01 = s12 * s20 - s10 * s22
        val c02 = s10 * s21 - s11 * s20
        val determinant = s00 * c00 + s01 * c01 + s02 * c02
        // Sylvester's criterion: a positive determinant alone would also accept a matrix with two
        // negative eigenvalues, so the leading minors of order 1 and 2 must be positive too
        if (!(determinant.isFinite() && determinant > 0.0 && s00 > 0.0 &&
                    s00 * s11 - s01 * s10 > 0.0)
        ) {
            return false
        }

        val inverse = innovationCovarianceInverse
        inverse[0] = c00 / determinant
        inverse[1] = (s02 * s21 - s01 * s22) / determinant
        inverse[2] = (s01 * s12 - s02 * s11) / determinant
        inverse[3] = c01 / determinant
        inverse[4] = (s00 * s22 - s02 * s20) / determinant
        inverse[5] = (s02 * s10 - s00 * s12) / determinant
        inverse[6] = c02 / determinant
        inverse[7] = (s01 * s20 - s00 * s21) / determinant
        inverse[8] = (s00 * s11 - s01 * s10) / determinant
        return true
    }

    /**
     * Sets the diagonal of a 3-element block of `P` to the square of a standard deviation.
     *
     * @param offset index of the first state of the block.
     * @param standardDeviation standard deviation of each component of the block.
     */
    private fun setDiagonalBlock(offset: Int, standardDeviation: Double) {
        val variance = standardDeviation * standardDeviation
        for (i in offset until offset + MEASUREMENT_SIZE) {
            p[i * STATE_SIZE + i] = variance
        }
    }

    /**
     * Makes the first two states of a block independent of every other state, with at least the
     * given standard deviation, see [reinitialiseHorizontalCovariance].
     *
     * @param offset first state of the block.
     * @param standardDeviation smallest standard deviation of the two states.
     */
    private fun reinitialiseHorizontalBlock(offset: Int, standardDeviation: Double) {
        for (i in offset until offset + HORIZONTAL_SIZE) {
            val variance = max(p[i * STATE_SIZE + i], standardDeviation * standardDeviation)
            for (j in 0 until STATE_SIZE) {
                p[i * STATE_SIZE + j] = 0.0
                p[j * STATE_SIZE + i] = 0.0
            }
            p[i * STATE_SIZE + i] = variance
        }
        augmentation?.clearCrossRows(offset, HORIZONTAL_SIZE)
        rangeOffsets?.clearCrossRows(offset, HORIZONTAL_SIZE)
    }

    /**
     * Adds a value to the diagonal of a 3-element block of `P`.
     *
     * @param offset index of the first state of the block.
     * @param value value added to each diagonal element of the block.
     */
    private fun addToDiagonalBlock(offset: Int, value: Double) {
        for (i in offset until offset + MEASUREMENT_SIZE) {
            p[i * STATE_SIZE + i] += value
        }
    }

    /**
     * Replaces `P` by `(P + Pᵀ) / 2`, removing the asymmetry rounding introduces.
     */
    private fun symmetrise() {
        for (i in 0 until STATE_SIZE) {
            for (j in i + 1 until STATE_SIZE) {
                val mean = 0.5 * (p[i * STATE_SIZE + j] + p[j * STATE_SIZE + i])
                p[i * STATE_SIZE + j] = mean
                p[j * STATE_SIZE + i] = mean
            }
        }
    }

    /**
     * Layout of the 15-element error state (first index of each block, in the order of Groves eq.
     * 15.29), the size of the state and of the zero-update measurements, and the longest
     * propagation interval for which the transition model is valid.
     */
    companion object {
        /**
         * Number of error states.
         */
        const val STATE_SIZE = 15

        /**
         * Index of the first attitude error state `δψ` (rad).
         */
        const val ATTITUDE_INDEX = 0

        /**
         * Index of the heading error state `δψ_d`: the attitude error about the down axis (rad),
         * estimate − truth, positive clockwise seen from above (north towards east). It also
         * stands for a constant yaw error of the alignment with the frame of the position fixes,
         * which rotates the trajectory in the same way ([addAlignmentUncertainty]). The zero
         * updates never correct it (consider state); [updatePosition] does when asked to
         * (`applyHeadingGain`), and the caller then removes the returned value from the heading
         * like any other attitude error.
         */
        const val HEADING_INDEX = ATTITUDE_INDEX + 2

        /**
         * Index of the first velocity error state `δv` (m/s).
         */
        const val VELOCITY_INDEX = 3

        /**
         * Index of the first position error state `δp` (m).
         */
        const val POSITION_INDEX = 6

        /**
         * Index of the first accelerometer bias state `b_a` (m/s²).
         */
        const val ACCELEROMETER_BIAS_INDEX = 9

        /**
         * Index of the first gyroscope bias state `b_g` (rad/s).
         */
        const val GYROSCOPE_BIAS_INDEX = 12

        /**
         * Longest propagation interval, in seconds, for which `Φ = I + F τ` and the system noise
         * of Groves eq. 14.82 are valid.
         */
        const val MAX_PROPAGATION_INTERVAL_SECONDS = 0.2

        /**
         * Size of every measurement and of every block of the state.
         */
        private const val MEASUREMENT_SIZE = 3

        /**
         * Size of a horizontal (north, east) position measurement.
         */
        private const val HORIZONTAL_SIZE = 2

        /**
         * Requires a finite value that is not negative.
         *
         * @param value value to check.
         * @param name name of the value used in the error message.
         * @return [value], unchanged.
         * @throws IllegalArgumentException if the value is negative, NaN or infinite.
         */
        private fun requireNonNegative(value: Double, name: String): Double {
            require(value.isFinite() && value >= 0.0) { "$name must be finite and not negative" }
            return value
        }
    }
}
