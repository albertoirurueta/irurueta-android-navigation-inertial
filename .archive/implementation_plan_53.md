# Implementation plan: distance and path length between two points, with their uncertainty

## Task summary

Issue #53 asks the library to estimate the distance from one point to another, either in a straight line or by
integrating the movement between them (so that curves count), together with an estimate of its error given as a
variance and/or standard deviation. The issue body was rewritten before this plan and already holds the design
(stochastic cloning of the marked points, an augmented path-length state, configuration, API, tests); this plan turns it
into tasks. Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` (`main/`) and
`lib/src/test/java/com/irurueta/android/navigation/inertial` (`test/`) unless stated otherwise.

Source: GitHub issue #53
Base branch: develop

Decisions made on the user's behalf (all are visible and can be challenged at review), on top of the five decisions
already recorded in the issue (3D and horizontal always, points marked "now" only, configurable and off by default with
a user-chosen path-length resolution, no smoother, local filter now and port with #35 / irurueta-navigation-inertial#64):

- **Where the settings live.** `DistanceSettings` is an optional constructor argument with a default (`null` = off) of
  `LocalPoseProcessor` and `LocalPoseEstimator`, exactly like `poseFilterSettings`. The augmentation arrays are therefore
  allocated once, at construction, and the setting cannot change while samples are processed (no thread-safety hazard).
  No new constructor overload is added (Kotlin default argument, `CLAUDE.md` "API design").
- **Where the maths live.** A new package `processors/distance` holds the pure value classes and formulas
  (`DistanceSettings`, `DistanceEstimate`, `DistanceMath`). The augmented covariance bookkeeping is a package-private
  helper of `processors/pose` (`internal class FilterAugmentation`) called by `PoseErrorStateKalmanFilter`, which keeps
  the 15-state code path byte-for-byte as it is when no augmentation is configured (one null check per call).
- **Augmented columns.** At most 10: start clone (3), end clone (3), rolling clone for the chord mode (3) and the path
  length (1), each allocated only if its option is on. Joint covariance of the augmented states is kept as `C` (15 × m)
  and `Σ` (m × m), so that `Σ_Δ = Σ_EE + Σ_SS − Σ_SE − Σ_ES` also works once the end point is marked.
- **No uncertainty requested** (`uncertaintyEnabled = false`) or no filter (`poseFilterSettings = null`): no
  augmentation; distance and path length are plain integrals of the nominal state, deviations are `NaN`.
- **After the end mark** the end clone and the path-length state keep being corrected by the zero updates of the rest
  that follows (their dynamics stop: no more integration, the rolling clone is released).
- **Listener.** A new `OnDistanceAvailableListener` on `LocalPoseEstimator` (the existing SAM interfaces keep their
  signatures, as decided in #51), notified at most every `DistanceSettings.updateInterval` seconds while a segment is
  open, with a reused `DistanceEstimate`.
- **Defaults.** Initial values `pathLengthInterval = 0.1 s`, `minimumSpeed = 0.05 m/s` (changed to 0.01 in Task 11), `resolvedFactor = 3.0`,
  `updateInterval = 0.1 s`; Task 11 may change them according to the simulation and records the evidence.
- **Out of scope.** The smoother (#68), the port to the upstream filter (#35, irurueta-navigation-inertial#64), marking
  by past timestamp, a velocity or attitude counterpart of the clones, device validation.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Straight-line distance (3D and horizontal) between two marked points with variance and standard deviation, using the cross-covariance of the cloned start point (and end point)." | Task 2, Task 4, Task 5, Task 7, Task 10 |
| 2 | "Path length (3D and horizontal) between the same points with variance and standard deviation, from an augmented path-length state corrected by the zero updates." | Task 2, Task 4, Task 5, Task 7, Task 10 |
| 3 | "Configurable with `DistanceSettings`, off by default, with no measurable cost when off; cost with each option on measured and documented." | Task 1, Task 5, Task 7, Task 8, Task 11, Task 13 |
| 4 | "No allocation per sample, no new constructor overloads, thread-safe getters on the estimator." | Task 4, Task 5, Task 7, Task 8, Task 11 |
| 5 | "Exact-algebra tests against a brute-force augmented filter, and simulated scenarios with ground truth showing error and consistency per attitude source and rate; known limits as `@Ignore`d tests." | Task 3, Task 6, Task 9, Task 10 |
| 6 | "Sample app measure mode." | Task 12 |
| 7 | "Antora page and KDoc." | Task 1, Task 2, Task 4, Task 5, Task 7, Task 8, Task 13 |

## Current code state

Findings from the exploration (re-checked while planning). Project type `android-library` (`lib/` + sample `app/`),
Gradle Kotlin DSL, key `android` for all code tasks.

- `main/processors/pose/PoseErrorStateKalmanFilter.kt` (851 lines): 15-state error-state filter, only `P` (row-major,
  `STATE_SIZE = 15`) survives between calls. `predict(dt, bodyToNav, specificForce)` builds `phi` in `buildTransition`,
  adds `Q/2`, does `P ← Φ (P + Q/2) Φᵀ + Q/2` with the scratch arrays and `symmetrise()`. The two public updates
  (`updateZeroVelocity`, `updateZeroPositionDisplacement`) call the private `update(offset, noiseSd)`: inverts
  `S = P[block] + r I` in closed form, `K = −P[:, block] S⁻¹`, zeroes the heading row of the gain (consider state),
  returns the 15 corrections and applies the Joseph form. `reset()` rebuilds `P`. Indexes: `ATTITUDE_INDEX = 0`,
  `VELOCITY_INDEX = 3`, `POSITION_INDEX = 6`, `ACCELEROMETER_BIAS_INDEX = 9`, `GYROSCOPE_BIAS_INDEX = 12`.
  No method allocates; the class is not thread safe.
- `main/processors/pose/LocalPoseProcessor.kt` (1730 lines): trapezoidal integration of `v` and `d` (`vn/ve/vd`,
  `dn/de/dd`) in `processSample`; `propagateCovariance` (splits `dt` in steps ≤ 0.2 s), `applyZeroUpdates`
  (zero-velocity update every stationary sample, optional position-displacement update), `feedBack(errors)` removes the
  corrections from `v`, `d`, the attitude correction and the biases; `private class DriftFilter(filter, detector,
  settings)`; `isStationary`, `stationarityConfidence`, `filterFaultCount` (a fault calls `filter.reset()` and keeps the
  nominal state); `getPositionCovariance(result, frame)` (LOCAL_NED / POSE / ECEF / GEODETIC); `reset()`.
- `main/estimators/pose/LocalPoseEstimator.kt` (1466 lines): constructor arguments with defaults
  (`poseFilterSettings`, ...), `private val lock`, getters under `synchronized(lock)`, `estimatePositionCovariance`,
  `errorMarginConfidence` with cached factors (`errorMarginFactor`, `…2d`, `…3d`), `OnUncertaintyAvailableListener`
  called after the pose listener on the collector thread.
- `main/processors/pose/PoseFilterSettings.kt`: data class with `init` validation (`requireNonNegative`,
  `requirePositive`) and a companion with the documented defaults; the model for `DistanceSettings`.
- `main/processors/uncertainty/`: `PositionCovariance` (3×3, frame, `getMargins`), `ConfidenceFactor.perAxis` (the right
  factor for a one-dimensional distance), `CovarianceTransforms.propagate` (`J Σ Jᵀ` without allocation).
- Tests: `test/processors/pose/PoseErrorStateKalmanFilterTest.kt`, `LocalPoseProcessorTest.kt`,
  `test/processors/uncertainty/PositionCovarianceTest.kt`; simulation fixture in `test/simulation` (`Trajectories`
  with `moveAndStop(distanceMeters, moveSeconds, restSeconds, duration, directionEnu, orientation)`,
  `SensorStreamSimulator.simulate(trajectory, rate, ImuErrorModel.TYPICAL_PHONE, seed)`, `scenarios/UncertaintyScenariosTest`
  as the model for seeds, rates, attitude sources and `@Ignore`d known limits).
- App: `app/src/main/java/.../LocalPoseEstimatorActivity.kt` (XML layout `activity_local_pose_estimator.xml`, ids such as
  `position_margins`, `position_ellipse`, `reset`; `restartEstimator()` sets `estimatePositionCovariance = true`;
  `PoseUiState` + `render(state)`), Robolectric test `LocalPoseEstimatorActivityTest.kt`, Antora page
  `docs/modules/ROOT/pages/ui/screens/LocalPoseEstimatorActivity.adoc`.
- Docs: `docs/modules/ROOT/pages/{uncertainty,pose-error-state-filter,pose-estimators,sample-app,stationarity-zero-updates,
  simulation-tests,performance-and-limits}.adoc`, `docs/modules/ROOT/nav.adoc`, `CHANGELOG.md`.
- Upstream: irurueta-navigation 1.8.3, irurueta-navigation-inertial 1.12.1 and irurueta-geometry 1.6.2 have no distance or
  smoothing utility; the 15-state upstream state is fixed in size (hence irurueta-navigation-inertial#64).
- `.archive/implementation_plan_51.md` (covariance and error margins) and `implementation_plan_17.md` (the filter) are
  the precedents for structure, API rules and `@Ignore`d known limits.
- UI tree (sample app): `LocalPoseEstimatorActivity › Measure region (new: Start, Mark end, Clear buttons; straight-line
  distance 3D and horizontal ± margin; path length 3D and horizontal ± margin; resolved flag; duration)`, and the existing
  regions reused unchanged. No new reusable component.

### Equations used by the tasks (for the KDoc and the tests)

State of a segment: `δx` (15 error states) plus the augmented states `a` with joint covariance
`[[P, C], [Cᵀ, Σ]]`, `C` is 15 × m.

- **Clone** (start `S`, end `E`, rolling `R`): `δa = δp` at the mark. `C = P[:, 6..8]`, `Σ = P[6..8, 6..8]` at the mark.
  No dynamics, no noise.
- **Path length** `s`: `δṡ = u_vᵀ δv` with `u_v = v̂/‖v̂‖` (velocity mode), step row `g = [0, τ u_vᵀ, 0, 0, 0]`.
  Chord mode: `δs ← δs + u_kᵀ (δp_k − δr)` with `u_k = (p̂_k − r̂)/‖p̂_k − r̂‖`, then `r ← p_k`.
- **Propagation** with `Φ_a = [[Φ, 0], [G, I]]` (G is the row of `g` in the `s` row, zero elsewhere):
  `P_a ← Φ_a (P_a + Q_a/2) Φ_aᵀ + Q_a/2`; reduced: `C ← Φ C + (Φ (P + Q/2)) Gᵀ` on the `s` column,
  `Σ_ss ← Σ_ss + 2 G C_s + G (P + Q/2) Gᵀ`, other `Σ` entries unchanged, with the `G Cᵀ` cross terms for the other
  augmented columns.
- **Update** (`H_a = [H 0]`, `H = −I` on the measured block, gain `K_x` with the heading row zero as today,
  `K_a = −C[block, :]ᵀ S⁻¹`): Joseph form `P_a ← M P_a Mᵀ + K R Kᵀ` with `M = [[I − K_x H, 0], [−K_a H, I]]`; reduced:
  `C' = (I − K_x H) C + (I − K_x H) P (−K_a H)ᵀ + K_x R K_aᵀ`,
  `Σ' = Σ + (−K_a H) C + Cᵀ (−K_a H)ᵀ + (−K_a H) P (−K_a H)ᵀ + K_a R K_aᵀ`; estimates `â ← â − K_a δz`.
- **Result**: `Δ = p̂_E − p̂_S` (or `d(t) − p̂_S` before the end mark), `Σ_Δ = Σ_EE + Σ_SS − Σ_SE − Σ_ES`
  (`P_pp` replaces `Σ_EE`, `C_p` replaces `Σ_SE`, before the end mark); `d = ‖Δ‖`, `u = Δ/d`, `σ_d² = uᵀ Σ_Δ u`;
  horizontal: same with the first two components. Small distance: `E‖Δ̂‖² = d² + tr Σ_Δ`, resolved when `d > k σ_d`.

## Implementation steps

### Group 1 — value types, settings and pure formulas (Parallelizable: yes)

Independent new files in the new package `processors/distance` and their tests.

- [x] Task 1. Add `DistanceSettings` _(android)_ — DistanceSettingsTest (10 tests, 100% line / 100% branch unit coverage), Lint clean (Detekt/ktlint not wired)
  - [x] Task 1.1. Create `main/processors/distance/DistanceSettings.kt`: `data class` with `init` validation and a
    companion with documented defaults, same style as `PoseFilterSettings`: `straightLineEnabled: Boolean = true`,
    `pathLengthEnabled: Boolean = true`, `uncertaintyEnabled: Boolean = true`, `pathLengthInterval: Double = 0.1`
    (seconds, `0` = velocity integral on every sample, otherwise chord mode, must be finite and not negative),
    `minimumSpeed: Double = 0.05` (m/s, not negative), `resolvedFactor: Double = 3.0` (positive),
    `updateInterval: Double = 0.1` (seconds, not negative). Computed read-only helpers: `isChordMode`,
    `needsAugmentation` (`uncertaintyEnabled && (straightLineEnabled || pathLengthEnabled)`), and the number of
    augmented columns (`straightLineEnabled → 6`, chord mode → `+3`, `pathLengthEnabled → +1`).
  - [x] Task 1.2. Complete KDoc (what each field costs and does, units, what is lost when `uncertaintyEnabled` is
    `false`) and add `test/processors/distance/DistanceSettingsTest.kt` (defaults, validation of every field,
    column counts, `copy`).
- [x] Task 2. Add `DistanceEstimate` and `DistanceMath` _(android)_ — implemented (DistanceEstimate.kt incl. DistanceKind enum, DistanceMath.kt, DistanceEstimateTest, DistanceMathTest); DistanceEstimateTest (8) + DistanceMathTest (11), 100% line coverage (DistanceMath 93% branch, DistanceEstimate 100%), Lint clean (Detekt/ktlint not wired)
  - [x] Task 2.1. Create `main/processors/distance/DistanceEstimate.kt`: mutable, reusable, not thread safe (like
    `PositionCovariance`). Properties: `startTimestamp`, `endTimestamp` (ns, end = last sample while the end is not
    marked), `isEndMarked`, `isValid` (false after a filter fault), `hasCovariance`, `isResolved`, `duration` (s),
    displacement `DoubleArray(3)` (local NED, m) with its `PositionCovariance` (frame `LOCAL_NED`), and for each of
    `distance3d`, `distanceHorizontal`, `pathLength3d`, `pathLengthHorizontal` a value, a `variance` and a
    `standardDeviation` (`NaN` when no covariance). Functions: `getMargin(kind, standardDeviationFactor)` (`k · σ`, use
    `ConfidenceFactor.perAxis`), `copyTo(result)`, `clear()`.
  - [x] Task 2.2. Create `main/processors/distance/DistanceMath.kt` (object, no allocation): `norm`, `distanceAndVariance(
    delta, covariance3x3, horizontal, result)` implementing `σ_d² = uᵀ Σ u` with the 2×2 block for horizontal, a zero
    distance giving variance `tr Σ / n` (isotropic bound, documented), `resolved(d, variance, factor)`, and
    `biasCorrected(d, covariance)` = `sqrt(max(d² − tr Σ, 0))`; `displacementCovariance(pCurrent, cStart, sigmaStart,
    result)` = `P_pp + Σ_SS − C_p − C_pᵀ`.
  - [x] Task 2.3. Add `DistanceEstimateTest` and `DistanceMathTest`: exact values on a known covariance (isotropic,
    anisotropic along and across `Δ`), rotation invariance of `d` and `σ_d` under a rotation of `Δ` and `Σ`, horizontal
    versus 3D, `d = 0`, small-distance flag and bias correction, margin factors, `copyTo`/`clear`, `NaN` without
    covariance. KDoc on every member.

### Group 2 — the augmented filter (Parallelizable: no — Task 5 extends the class Task 4 introduces and both edit the
filter files; Task 6 tests the result of both)

- [x] Task 3. Test support: expose the transition matrix and add the brute-force reference _(android)_ — implemented (PoseErrorStateKalmanFilter.kt, AugmentedFilterReference.kt, AugmentedFilterReferenceTest.kt); AugmentedFilterReferenceTest (5 tests), PoseErrorStateKalmanFilter 100% line / 97.7% branch, Lint clean
  - [x] Task 3.1. In `main/processors/pose/PoseErrorStateKalmanFilter.kt` add `internal fun getTransition(result:
    DoubleArray)` (copy of the `phi` built by the last `predict`, 225 elements) and document that it exists for tests.
  - [x] Task 3.2. Create `test/processors/pose/AugmentedFilterReference.kt`: a dense, allocation-happy reference
    filter on `(15 + m) × (15 + m)` matrices (irurueta-algebra `Matrix` or plain arrays) with `predict(Φ, Q/2 terms,
    G rows)` and the Joseph update with the heading gain row zeroed, `clone(slot)`, and accessors for `Σ_Δ`, `σ_s²`
    and the estimates. It takes `Φ` from `getTransition`, so it never re-derives the transition matrix.
- [x] Task 4. Add the augmentation engine `FilterAugmentation` _(android)_ — implemented (FilterAugmentation.kt, FilterAugmentationTest.kt); FilterAugmentationTest, FilterAugmentation 100% line / 99.2% branch, Lint clean
  - [x] Task 4.1. Create `main/processors/pose/FilterAugmentation.kt` (`internal class`, preallocated arrays, no
    allocation per call, not thread safe): slots `START`, `END`, `ROLLING`, `PATH` with an `active` flag each, `C`
    (15 × m, row-major), `Σ` (m × m), estimates `DoubleArray`, `valid` flag. Functions: `configure(startEnd, rolling,
    path)`, `cloneCurrentPosition(slot, p)` (copies `P[:, 6..8]`, `P[6..8, 6..8]` and the cross terms with the other
    active augmented states from `C[6..8, :]`), `release(slot)`, `propagate(phi, p, halfQ…)` implementing the reduced
    propagation of the equations above (clones: `C ← Φ C`, `Σ` unchanged; path: step row `g`, set per step with
    `setPathStep(g)` and zero otherwise), `update(offset, gainX, innovationInverse, r, cMeasuredRows…)` implementing the
    reduced Joseph update and returning the augmented corrections `K_a δz` (`DoubleArray`), `invalidate()` (after a
    reset of `P`), `getDisplacementCovariance(p, result)`, `getPathVariance()`.
  - [x] Task 4.2. KDoc with the derivation (propagation and update blocks, why the heading consider state needs the
    gain actually applied, why columns of inactive slots are skipped) and the cost per call
    (`15² · m` multiplications per step).
- [x] Task 5. Integrate the augmentation into `PoseErrorStateKalmanFilter` _(android)_ — implemented (PoseErrorStateKalmanFilter.kt, PoseErrorStateKalmanFilterTest.kt); PoseErrorStateKalmanFilter 100% line / 97.7% branch, Lint clean (Detekt/ktlint not wired)
  - [x] Task 5.1. Add an optional `internal var augmentation: FilterAugmentation?` (`null` by default). In `predict`,
    after `P` is propagated, call `augmentation?.propagate(...)` with the `Φ` and `Q/2` of the step (before `P` is
    overwritten the cross term `Φ (P + Q/2) Gᵀ` is needed: compute the single column `(P + Q/2) Gᵀ` first only when the
    path state is active). In `update`, after `gain` is built and before `P` is overwritten, call
    `augmentation?.update(...)` and expose the augmented corrections through `internal val augmentedCorrections:
    DoubleArray`. Keep the null-augmentation code path unchanged (no extra work, bit-identical results).
  - [x] Task 5.2. `reset()` calls `augmentation?.invalidate()`. Add public, documented accessors that do not leak
    internals: `markClone(slot)`, `releaseClone(slot)`, `getDisplacementCovariance(result)`, `getAugmentedVariance`.
    Update the class KDoc ("Augmented states" section: purpose, off by default, cost, link to
    `distance-estimation.adoc`).
- [x] Task 6. Verify the augmented filter against the brute-force reference _(android)_ — tests added (FilterAugmentationTest.kt, PoseErrorStateKalmanFilterTest.kt); no production bug found; group tests 52 pass, full suite lib 8113 + app 484 pass, Lint clean
  - [x] Task 6.1. Add `test/processors/pose/FilterAugmentationTest.kt`: random `P` (positive definite), `Φ`, inputs and
    innovations (fixed seeds); after sequences of propagations and zero-velocity / zero-position updates with start, end,
    rolling and path columns active, `Σ_Δ`, `Σ_ss`, `C` and the estimates equal the reference to 1e-9 relative; with
    and without the heading gain row zeroed; with each subset of columns; slot release and re-clone; `invalidate`
    after `reset`.
  - [x] Task 6.2. Extend `PoseErrorStateKalmanFilterTest`: with `augmentation == null` and with an augmentation of zero
    columns `P` is bit-identical to the current results after the same sequences; the 15 states are never altered by
    the presence of augmented columns (compare `P` with and without).

### Group 3 — the processor (Parallelizable: yes — a single task)

- [x] Task 7. Distance and path length in `LocalPoseProcessor` _(android)_ — implemented (LocalPoseProcessor.kt, plus FilterAugmentation.applyPathChord and PoseErrorStateKalmanFilter.addPathChord for the chord jump `δs += uᵀ(δp − δr)`, which the Group 2 engine lacked; LocalPoseProcessorDistanceTest 25 tests, FilterAugmentationTest +2); LocalPoseProcessor 100% line / 94.7% branch, FilterAugmentation 100% / 99.4%, PoseErrorStateKalmanFilter 100% / 97.7%; lib suite 8140 tests pass; Lint clean (Detekt/ktlint not wired)
  - [x] Task 7.1. Constructor: add `distanceSettings: DistanceSettings? = null` (documented; the processor exposes it
    as `val distanceSettings`). When `needsAugmentation` and a filter exists, configure the filter's
    `FilterAugmentation` once; otherwise none.
  - [x] Task 7.2. Marks: `fun markDistanceStart(): Boolean`, `fun markDistanceEnd(): Boolean`,
    `fun clearDistance()` acting on the last processed sample (false when the feature is off, before the first
    processed sample, or the order is wrong). The start mark stores `d` as `p̂_S`, resets `ŝ = 0`, clones `S` (and
    `R`, and activates `PATH`) in the filter; the end mark clones `E`, adds the last partial chord, releases `R` and
    freezes the path dynamics. Estimates of the clones and of `ŝ` live in the processor and are corrected in
    `feedBack` with the filter's augmented corrections (`p̂_a ← p̂_a − δ`).
  - [x] Task 7.3. Path length in `processSample`, once per sample, only between the marks and never while
    `isStationary`: velocity mode (`interval == 0`) integrates the rectified speed (`‖v̂‖` below `minimumSpeed` counts as
    zero, optionally `sqrt(max(‖v̂‖² − tr P_vv, 0))` when a filter exists) with `g` set per step; chord mode accumulates
    every `pathLengthInterval` seconds (`dt`-based, rate independent): add `‖p̂ − r̂‖` only when the mean speed over the
    interval exceeds `minimumSpeed`, then re-clone `R`; at rest the rolling clone follows without adding. Horizontal path
    length uses the NE components of the same steps. Path length 3D ≥ distance 3D must hold for the estimates.
  - [x] Task 7.4. `fun getDistance(result: DistanceEstimate): Boolean`: fills displacement, `Σ_Δ` (via
    `DistanceMath.displacementCovariance` / the clone covariances), distances, path lengths, variances, flags and
    timestamps; `false` before a start mark or when the feature is off; `hasCovariance` false without augmentation;
    `isValid` false after a filter fault (`filterFaultCount` increased since the start mark: keep the count at the mark
    and compare). `reset()` clears the segment.
  - [x] Task 7.5. Tests in a new `test/processors/pose/LocalPoseProcessorDistanceTest.kt` (not in
    `LocalPoseProcessorTest.kt`, to keep the files independent): feature off (marks return false, results unchanged and
    bit-identical to a processor without settings), marks before the first sample, straight move on synthetic data
    (distance and path length equal the analytic value without noise), an L-shaped move (path length > distance), rest
    does not grow the path length, chord interval versus velocity mode on a tremor stream, `uncertaintyEnabled = false`
    (values only, `NaN` deviations), end-mark rest refines the end point (variance of `Δ` shrinks after the rest
    begins), result invalid after a forced filter fault, `reset()`, no allocation per sample on the hot path (reuse the
    pattern of the existing processor allocation test if there is one, otherwise assert array identities).

### Group 4 — estimator and simulation (Parallelizable: yes — Task 8 touches only `main/estimators`, Task 9 and Task 10
only `test/simulation`)

- [x] Task 8. Expose the feature in `LocalPoseEstimator` _(android)_ — implemented in `LocalPoseEstimator.kt`, tests in `LocalPoseEstimatorDistanceTest.kt`; group validated: LocalPoseEstimator 99.7% line / 94.7% branch unit coverage, lib suite 8171 tests pass, Lint clean.
  - [x] Task 8.1. Constructor: add `distanceSettings: DistanceSettings? = null` with the same documentation and a
    `val distanceSettings`; pass it to the processor. No new constructor overload.
  - [x] Task 8.2. Add `fun markDistanceStart(): Boolean`, `fun markDistanceEnd(): Boolean`, `fun clearDistance()` and
    `fun getDistance(result: DistanceEstimate): Boolean`, all under `synchronized(lock)`; add
    `fun interface OnDistanceAvailableListener { fun onDistanceAvailable(estimator, timestamp, distance) }` and
    `var distanceListener`, notified from the sample path after the pose and uncertainty listeners, at most every
    `updateInterval` seconds, with a reused `DistanceEstimate` (documented as called with the lock held, like the
    others). `restart`/`start`/`stop` semantics: a restart clears the segment.
  - [x] Task 8.3. Tests in a new `test/estimators/pose/LocalPoseEstimatorDistanceTest.kt` following the existing
    estimator test style: off by default, marks and getter, listener cadence and reuse of the object, thread-safe
    getters from another thread, KDoc on every member.
- [x] Task 9. New trajectories with an analytic path length _(android)_ — implemented, tests added; group validated: lib suite pass, Lint clean (test-only code).
  - [x] Task 9.1. In `test/simulation/Trajectories.kt` add `moveAlongPath(...)`-style builders (same style and
    validation as `moveAndStop`, rests at both ends): an L-shaped move (two perpendicular legs), a circular arc, and an
    out-and-back to the start (path length twice the leg, distance zero). Each exposes its analytic path length and
    displacement (a small data holder next to the trajectory) so scenarios can compare with the truth.
  - [x] Task 9.2. Extend `TrajectoriesTest` (continuity of position, velocity and acceleration, analytic path length
    from numerical integration of the truth velocity, rests at both ends).
- [x] Task 10. Simulated scenarios for distance and path length _(android)_ — implemented in `test/simulation/scenarios/DistanceScenariosTest.kt` (12 tests, 4 `@Ignore`d); group validated: lib suite pass, Lint clean (test-only code).
  - [x] Task 10.1. Create `test/simulation/scenarios/DistanceScenariosTest.kt` following `UncertaintyScenariosTest`:
    20 seeds, 50 / 200 / 500 Hz, `ImuErrorModel.TYPICAL_PHONE`, true / Kalman / complementary attitude, scenarios:
    `moveAndStop` (0.5 m), L-shape, arc, out-and-back, a long rest after the end mark. For each: error of the
    straight-line distance and of the path length against the analytic truth, share of runs with `|d̂ − d| ≤ k σ_d`
    (and for `s`) at 95%, and normalised error squared of `Δ` against `Σ_Δ` (`ConfidenceFactor.joint(0.95, 3)`),
    thresholds as in `UncertaintyScenariosTest`. Print a coverage table test like `coverageTable_printsEveryCombination`.
  - [x] Task 10.2. Report beside the cloned result the two naive estimates (`P₁₁ + P₂₂` and `P₂₂` alone) in the same
    table, and add the tremor scenario (`handHeldTremor`) comparing `pathLengthInterval` values 0, 0.05, 0.1 and 0.5 s.
  - [x] Task 10.3. Failures that are known limits (expected: complementary source, heading-driven path error) are
    `@Ignore`d tests that assert the correct behaviour, each with a comment naming the cause, as in #51.
  **Measured figures (Task 10, 20 seeds, `TYPICAL_PHONE`, ranges over 50 / 200 / 500 Hz; one estimate per run, 5 per run in
  the long rest; all lengths in metres; shares are `|error| <= 1.96 sigma`, Delta is the 95% ellipsoid):**

  | Scenario (truth d / s) | Attitude | mean / max d error | mean s error (bias) | sigma_d / sigma_s | share d / s / Delta | naive P11+P22 / P22 share |
  |---|---|---|---|---|---|---|
  | move 0.5 (0.5 / 0.5) | true | 0.0007-0.0015 / 0.0015-0.0045 | 0.0007-0.0015 (+0.0004..+0.0007) | 0.0045 / 0.0031 | 1.00 / 1.00 / 1.00 | 1.00 / 1.00 |
  | | Kalman | 0.0016-0.0019 / 0.0022-0.0039 | 0.0016-0.0019 (-0.0018..-0.0015) | 0.0045 / 0.0031 | 1.00 / 1.00 / 1.00 | 1.00 / 1.00 |
  | | complementary | 0.241-0.246 / 0.242-0.249 | 0.068-0.071 (-0.071..-0.068) | 0.0045 / 0.0018 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 |
  | L 0.5+0.3 (0.583 / 0.8) | true | 0.0008-0.0030 / 0.0030-0.0069 | 0.0101-0.0105 (-0.0105..-0.0101) | 0.0125 / 0.0063 | 1.00 / 0.85-1.00 / 1.00 | 1.00 / 1.00 |
  | | Kalman | 0.0116-0.0175 / 0.0192-0.0231 | 0.0183-0.0200 (-0.0200..-0.0183) | 0.0134-0.0137 / 0.0067-0.0070 | 1.00 / 0.00-0.10 / 1.00 | 1.00 / 1.00 |
  | | complementary | 0.308-0.314 / 0.310-0.317 | 0.120-0.125 | 0.0106 / 0.0042 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 |
  | arc r 0.5, 90 deg (0.707 / 0.785) | true | 0.0008-0.0029 / 0.0023-0.0067 | 0.0103-0.0107 (-0.0107..-0.0103) | 0.0100 / 0.0072 | 1.00 / 0.95-1.00 / 1.00 | 1.00 / 1.00 |
  | | Kalman | 0.0242-0.0608 / 0.0258-0.0665 | 0.0311-0.0765 (all short) | 0.0100-0.0105 / 0.0069-0.0095 | 0.00 / 0.00 / 0.00 (1.00 at 500 Hz) | 0.00 (1.00 at 500 Hz) |
  | | complementary | 0.413-0.419 / 0.415-0.425 | 0.190-0.194 | 0.0097 / 0.0042 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 |
  | out and back 0.5 (0 / 1.0) | true | 0.0016-0.0055 / 0.0031-0.0084 | 0.0026-0.0028 (-0.0028..-0.0026) | 0.0121-0.0126 / 0.0036 | 1.00 / 1.00 / 1.00 | 1.00 / 1.00 |
  | | Kalman | 0.0062-0.0169 / 0.0132-0.0198 | 0.0078-0.0083 | 0.0108-0.0122 / 0.0036-0.0038 | 1.00 / 0.30-0.50 / 1.00 | 1.00 / 1.00 |
  | | complementary | 0.281-0.286 / 0.288-0.290 | 0.043-0.053 | 0.0105 / 0.0033 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 |
  | move 0.5, long rest (reads at +2, 10, 20, 40, 60 s after the end mark) | true | 0.0007-0.0015 / 0.0015-0.0045 | 0.0007-0.0015 | 0.0044 / 0.0031 | 1.00 / 1.00 / 1.00 | 1.00 / 1.00 |
  | | Kalman | 0.0016-0.0018 / 0.0022-0.0039 | 0.0016-0.0018 | 0.0045 / 0.0031 | 1.00 / 1.00 / 1.00 | 1.00 / 1.00 |
  | | complementary | 0.242-0.247 / 0.244-0.251 | 0.068-0.071 | 0.0045 / 0.0018 | 0.00 / 0.00 / 0.00 | 0.00 / 0.00 |

  Findings: (1) with the true attitude and with the Kalman attitude on the short straight move, error is 1 to 5 mm and
  both margins and the ellipsoid cover (1.00); no drift in the 60 s rest after the end mark (max error 4.5 mm). (2) The
  cloned sigma_d is 3 to 4 times smaller than the naive ones (move: cloned 0.0045, `P22` alone 0.0116, `P11+P22`
  0.0157; L: 0.0125 / 0.0165 / 0.0196; arc: 0.0100 / 0.0146 / 0.0180; out and back: 0.0121-0.0126 / 0.0163-0.0167 /
  0.0194-0.0198), and the naive margins have the same coverage (1.00 wherever the cloned one has 1.00, 0.00 where
  it has 0.00): the cross-covariance gives tighter, still honest margins, so the naive ones are conservative, not
  wrong. Naive shares are identical to the cloned ones in every case. (3) Not covered, `@Ignore`d: complementary source
  (0.24 to 0.42 m error, tilt read from linear acceleration, #17); Kalman on the 3 s L / arc / out-and-back
  paths: path length 0.8 to 7.7 cm short and arc distance 2.4 to 6.1 cm off, margins about 1 cm. A diagnostic run
  showed the Kalman attitude error is constant during the move (about 1.2 and -1.9 degrees tilt, -5.4 degrees heading),
  so the heading error does not change a distance; the tilt error leaks gravity while moving and grows with the move
  time. (4) With the true attitude the path length of the 3 s L / arc moves is 1.0 to 1.1 cm (1.3%) short because the
  default `minimumSpeed` 0.05 m/s drops the slow start and end of the move (diagnostic, 200 Hz, 5 seeds, L shape: bias
  -1.06 cm at 0.05 and -0.05 cm with `minimumSpeed` 0; velocity mode, interval 0, -1.9 cm / -1.2 cm); input for Task 11.
  (5) Tremor (0.2 degrees at 5 Hz, 200 Hz, true / Kalman attitude, move 0.5 m): `pathLengthInterval` 0, 0.05, 0.1 and 0.5 s
  give the same mean path error with the true attitude (0.0009 m, max 0.0022) and 0.0017 / 0.0017 / 0.0017 / 0.0012 m
  with Kalman (sigma_s 0.0041 / 0.0041-0.0042 / 0.0043 / 0.0048); holding still, the path length is 0.3 to 0.4 mm,
  max 0.7 mm, for every interval, with sigma_s reported as 0 (no step was active) - at this tremor the interval does not
  matter; a tremor of 1.15 degrees at 8 Hz (first attempt) is never detected as rest and drifts to 1.1 to 1.5 m in
  12 s for every interval (known limit of the detector, #17, not repeated as a test). Naive shares were computed from the
  position covariance read at the start mark (`P11`) and at the read (`P22`) with `u` the unit estimated displacement.
- [x] Task 11. Cost measurement and defaults _(android)_ — `DistanceCostBenchmarkTest` added, `minimumSpeed` default changed 0.05 to 0.01; group validated: DistanceSettings 100% line / 100% branch, lib suite pass, Lint clean.
  - [x] Task 11.1. Add `test/simulation/scenarios/DistanceCostBenchmarkTest.kt` (prints, never asserts timings): time per
    `LocalPoseProcessor.process` at 500 Hz with the feature off, start/end only, path only (velocity and chord) and
    everything on, plus the allocation check (heap delta around a long run is ~0). Run it and record the figures.
  - [x] Task 11.2. From Task 10 and Task 11.1 confirm or change the defaults of `DistanceSettings` (and its KDoc and
    tests), choosing the smallest `pathLengthInterval` and `minimumSpeed` whose path-length bias at rest is
    negligible; record the evidence in the issue and for Task 13.
  **Cost (Task 11.1, 500 Hz, 30 s stream = 15000 samples, true attitude, `PoseFilterSettings()`, segment open from 9.5 s
  to 24 s; median of 7 runs after 3 warm-ups, JVM on the development machine; ns per `process` call over the whole run):**

  | Configuration | Augmented columns | ns / sample (median; min-max) | Relative to off | Allocation while open |
  |---|---|---|---|---|
  | off (`distanceSettings = null`) | 0 | 2596 (2590-2599) | 1.00 | 0.00 B/sample |
  | start/end only, interval 0 | 6 | 3076 (3070-3083) | 1.18 | 0.00 |
  | start/end only, interval 0.1 (chord clone counted) | 9 | 3072 (3070-3078) | 1.18 | 0.00 |
  | path only, velocity (interval 0) | 1 | 2702 (2695-2712) | 1.04 | 0.00 |
  | path only, chord 0.1 | 4 | 2737 (2732-2750) | 1.05 | 0.00 |
  | everything on, velocity (interval 0) | 7 | 3183 (3173-3186) | 1.23 | 0.00 |
  | everything on, chord 0.1 (defaults) | 10 | 3226 (3208-3228) | 1.24 | 0.00 |
  | everything on, `uncertaintyEnabled = false` | 0 | 2605 (2598-2614) | 1.00 | 0.00 |

  Findings: the feature costs 4 to 24% of a `process` call when on (the start/end clones cost most, 18%; the chord clone
  adds no measurable time over the velocity mode, 0.01 to 0.04 relative); without uncertainty it is free (1.00); with
  `distanceSettings = null` the code path is the 15-state one (the "off" row, and bit-identical results are tested in
  `LocalPoseProcessorDistanceTest`). Allocated bytes per sample while the segment is open (`com.sun.management.ThreadMXBean`
  around each `process` call): 0.00 for every configuration (the test asserts only a generous bound of 512 B/sample).
  Timings are machine dependent (JVM on a laptop, not a phone) and are printed as `COST|` lines, never asserted.

  **Defaults (Task 11.2, 200 Hz, 20 seeds, `TYPICAL_PHONE`; sweep printed by
  `DistanceScenariosTest.pathLengthDefaults_printBiasPerIntervalAndMinimumSpeed` as `DISTANCE|sweep|` lines; path length
  bias in cm):**

  | Case (true attitude) | interval 0, minSpeed 0 / 0.01 / 0.05 | interval 0.05, minSpeed 0 / 0.01 / 0.02 / 0.05 | interval 0.1, minSpeed 0 / 0.005 / 0.01 / 0.02 / 0.05 |
  |---|---|---|---|
  | L 0.5+0.3 (s 0.8) | -1.15 / -1.16 / -1.87 | -0.02 / -0.11 / -0.25 / -0.70 | -0.03 / -0.07 / -0.10 / -0.21 / -1.05 |
  | arc r 0.5, 90 deg (s 0.785) | -1.27 / -1.27 / -1.90 | -0.15 / -0.18 / -0.37 / -1.24 | -0.23 / -0.23 / -0.25 / -0.37 / -1.07 |
  | move 0.5 | +0.04 for all | +0.04 to +0.06 | +0.04 to +0.06 |
  | rest 80 s, no tremor (reads at +2, 10, 20, 40, 60 s; true and Kalman) | +0.01 for all values (max 0.01) | +0.01 | +0.01 |
  | hold with tremor 0.2 deg at 5 Hz (true; Kalman +0.03, max 0.06) | +0.04 for all | +0.04 | +0.04 |

  Evidence: (1) path-length bias **at rest** (sensors of a phone, with and without tremor) does not depend on
  `minimumSpeed` (0 to 0.05) nor on `pathLengthInterval` (0, 0.05, 0.1): 0.01 cm without tremor and 0.04 cm (true) / 0.03 cm
  (Kalman, max 0.06 cm) with tremor, because the zero updates keep the velocity at zero while the detector reports rest.
  So the rest figures cannot justify a high `minimumSpeed`. (2) The bias of slow moves does: 0.05 m/s gives -1.05 to
  -1.87 cm (1.3 to 2.4%) on L / arc; 0.01 m/s gives -0.10 / -0.25 cm in chord mode 0.1, inside `MAX_PATH_BIAS` (0.5 cm).
  (3) The velocity mode (interval 0) has -1.15 to -1.27 cm even with `minimumSpeed` 0 (non-zero velocity error left by the
  zero updates and the speed being a norm, which never cancels), so chord mode stays the default. (4) Interval 0.05 is
  0.1 to 0.2 cm better than 0.1 on curves with true attitude, but with Kalman attitude and tremor all intervals are equal
  within 0.1 cm (Task 10), and there is no rest evidence to prefer it: kept 0.1 (fewer clone updates, a longer chord
  averages more noise on a real device, still unmeasured). The Kalman-attitude L / arc / out and back path length bias
  (0.8 to 7.7 cm, tilt leaking gravity) is unchanged by these values and stays `@Ignore`d.
  **Decision (record for Task 13):** `pathLengthInterval` stays 0.1 s; `minimumSpeed` changes from 0.05 to **0.01 m/s**
  (0 would also pass the rest check; 0.01 keeps a guard against numerical noise on a device, where the rest evidence is
  simulation only, at a cost of 0.1 cm); `resolvedFactor` 3.0, `updateInterval` 0.1 s, `straightLineEnabled`,
  `pathLengthEnabled` and `uncertaintyEnabled` true unchanged. `DistanceScenariosTest.trueAttitude_curvedPaths_pathLengthHasNoBias`
  is no longer `@Ignore`d. Changed files: `DistanceSettings.kt` (default and KDoc), `DistanceSettingsTest`,
  `DistanceScenariosTest` (sweep test, `minimumSpeed` argument of the stats helper), new `DistanceCostBenchmarkTest`.

### Group 5 — sample app (Parallelizable: yes — a single task)

- [x] Task 12. Measure mode in `LocalPoseEstimatorActivity` _(android)_ — app/LocalPoseEstimatorActivity.kt, activity_local_pose_estimator.xml, strings.xml, LocalPoseEstimatorActivityTest (49 tests pass, 12 new measure tests; no new lint issue). UI: 12 new captures (3 states x ltr/rtl x light/dark) under `.ui-screenshots/screen/LocalPoseEstimatorActivity/`, accessibility report: 0 unnamed clickable views, 0 touch targets below 48dp; device stage not run. App line coverage not measured (no coverage tooling wired in `app`).
  - [x] Task 12.1. `app/src/main/res/layout/activity_local_pose_estimator.xml` and `res/values/strings.xml` (and the
    other locales the app has): a Measure region with buttons `measure_start`, `measure_end`, `measure_clear` and text
    fields `distance_straight`, `distance_horizontal`, `path_length`, `path_length_horizontal`, `distance_resolved`,
    `distance_duration`; content descriptions and the accessibility attributes the existing screens use
    (`.ui-quality.yml`: `accessibility: report`).
  - [x] Task 12.2. `LocalPoseEstimatorActivity.kt`: create the estimator with `DistanceSettings()`, wire the buttons to
    `markDistanceStart` / `markDistanceEnd` / `clearDistance`, extend `PoseUiState` and `render(state)` with a distance
    readout formatted as `value ± margin` at `errorMarginConfidence`, a hint to stand still at both points, and
    `—` before the first mark; keep `buildState` allocation-free on the sample path (reuse one `DistanceEstimate`).
  - [x] Task 12.3. Tests: extend `LocalPoseEstimatorActivityTest` (Robolectric): buttons enabled/disabled per phase,
    marks reach the estimator, render with start only, with both marks, resolved and not resolved, invalid; add the
    screenshot capture and the accessibility check the existing activity tests use (`UiScreenshots`, `UiAccessibility`,
    left-to-right and right-to-left, light and dark) writing under `.ui-screenshots/`.

### Group 6 — documentation (Parallelizable: no — depends on the measured figures and screenshots of Groups 4 and 5)

- [x] Task 13. Documentation _(android)_ — new page distance-estimation.adoc, nav, 7 pages + CHANGELOG + CLAUDE.md updated, UI page with 3 measure states (12 captures copied, existing captures refreshed); Dokka clean, lib 8171 tests (15 ignored) / app 496 pass, Lint clean, docs and Mermaid build clean, no new secret.
  - [x] Task 13.1. New page `docs/modules/ROOT/pages/distance-estimation.adoc` (with the "generated with the assistance of
    AI" note like the other pages): purpose, data flow (Mermaid), equations of the section above, parameters and their
    effect (`DistanceSettings` table with defaults and cost), augmented states, rectification and chord mode, assumptions
    and limits (small distance, heading, complementary attitude, rest at both ends), measured simulation figures
    (consistency table, naive versus cloned, tremor versus interval, cost), what is not measured (device), references
    (Roumeliotis and Burdick 2002, Groves chapters 3 and 14, §15.3), link to #35 / irurueta-navigation-inertial#64 and
    #68. Add it to `docs/modules/ROOT/nav.adoc` under Pose (6DoF).
  - [x] Task 13.2. Update `uncertainty.adoc` (table of estimators that report uncertainty, link), `pose-estimators.adoc`
    (new constructor argument, getters, listener), `pose-error-state-filter.adoc` (augmented states), `sample-app.adoc`,
    `simulation-tests.adoc` (new scenarios), `performance-and-limits.adoc` (cost figures) and `CHANGELOG.md`
    (Added). Update the "Known state" paragraph of `CLAUDE.md` for the 6DoF item.
  - [x] Task 13.3. KDoc audit of every new or changed public member with the `iru-kotlin-kdoc` skill, and run
    `/iru-update-docs` so that `ui/screens/LocalPoseEstimatorActivity.adoc` and the screenshots show the new region.
  - [x] Task 13.4. Final validation with `iru-gate-runner`: `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`,
    `:lib:testDebugUnitTest` (new classes by selector, then the full suite), `:app:testDebugUnitTest` for the activity
    test, `:lib:lintDebug`, license headers on the new files (`iru-check-license`), secrets scan (`iru-check-security`)
    and the docs build (`iru-build-docs`).
