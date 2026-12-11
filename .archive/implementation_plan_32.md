# Implementation plan: cross-check the Kalman attitude filter against Suh (2010) via the open implementation

## Task summary

The Kalman attitude filter (`KalmanAbsoluteAttitudeProcessor` + `processors/attitude/kalman/*`) follows Y. S. Suh,
"Orientation estimation using a quaternion-based indirect Kalman filter with adaptive estimation of external
acceleration", IEEE TIM 59(12), 2010, but the paper was never read: the KDoc and `kalman-attitude.adoc` say "not
consulted" and cite no equation numbers. Issue #32 asks to compare four items (yaw-only magnetometer gain,
external-acceleration estimator, noise defaults and `Qd`, accelerometer sign) with the paper, fix or document each
difference, restore the equation numbers and remove the "not consulted" notes.

Choices made (open to challenge in review):
- **Source of truth (user decision).** The 2010 paper is paywalled and not available. The cross-check is done against
  the open MATLAB implementation by L. Bisogni (https://github.com/liviobisogni/quaternion-kalman-filter), which cites
  the paper's equation numbers in every step, and against Dang & Suh, Sensors 21(10), 2021 (PMC8156317).
- **Honest wording.** Equation numbers are restored "as cited by Bisogni's implementation". The phrase "not consulted"
  is removed everywhere, but KDoc and docs state once, plainly, that the numbering and the equations were taken from
  that implementation and Dang & Suh, not read from the paper itself. Claiming the paper was consulted would be false.
- **No algorithm change expected.** The comparison below found no difference that is a bug in the library. Each
  difference is either equivalent (sign, SVD vs. eigen-decomposition) or a deliberate library choice; each is pinned
  by a reference-equation unit test and documented. If a reference test disagrees with the code, fix the code in
  that task and add a simulation check of the effect in `KalmanScenariosTest`.

Source: GitHub issue #32
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`kalman-attitude.adoc` states which equations of the 2010 paper each step implements and lists the deliberate differences." | Task 6 |
| 2 | "No KDoc or page says the paper was not consulted." | Task 5, Task 6, Task 7.2 |
| 3 | "The scenarios in `KalmanScenariosTest` and `AttitudeScenariosTest` still pass at 50, 200 and 500 Hz." | Task 7.1 |
| 4 | derived: every one of the four items of the issue has either a test pinning it to the cited equations or a documented reason for the difference | Task 1, Task 2, Task 3, Task 4, Task 6 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial/processors/attitude` unless stated.

Files carrying "not consulted" or unnumbered Suh references (from `grep -rn "not consulted\|Suh"`):
`kalman/KalmanMagnetometerCorrector.kt`, `kalman/SuhExternalAccelerationCovarianceMatrixEstimator.kt`,
`kalman/KalmanGyroscopePredictor.kt` (line ~53), `kalman/KalmanAccelerometerCorrector.kt` (line ~56),
`kalman/ExternalAccelerationCovarianceMatrixEstimator.kt`, `kalman/SabatiniExternalAccelerationCovarianceMatrixEstimator.kt`,
`KalmanAbsoluteAttitudeProcessor.kt`, `ExternalAccelerationCovarianceMatrixEstimationMethod.kt`,
`estimators/attitude/KalmanAbsoluteAttitudeEstimator.kt`; docs `kalman-attitude.adoc` (line 20 sign note, lines
510–526 "Sources and the Suh decision"), `performance-and-limits.adoc`, `migration.adoc`, `architecture.adoc`,
`conventions.adoc`.

Equation map, as cited by Bisogni's implementation (`scripts/kalmanPredict.m`, `kalmanCorrect_acc.m`,
`kalmanCorrect_mag.m`, `functions/*.m`):

| Step | Suh eq. (via Bisogni) | Library location |
|---|---|---|
| `C_n_b` from quaternion | 1 | all correctors |
| Gravity and magnetic references `g̃`, `m̃` | post-3 | `KalmanAccelerometerCorrector`, `KalmanMagnetometerCorrector` |
| Error quaternion `q̃_e = [1; q_e]`, multiplicative injection | 5, 6 | `KalmanAbsoluteAttitudeProcessor` (injection) |
| System matrix `A = [-[ω×], -½I, 0; 0; 0]` | post-9 | `KalmanGyroscopePredictor.computeProcessEquationMatrix` |
| Continuous `Q = blkdiag(¼R_g, Q_bg, Q_ba)` | post-10 / pre-11 | `KalmanGyroscopePredictor` (`q.multiplyByScalar(0.25)`) |
| Exact `Φ`, `Qd` (matrix exponential / integral) | post-15 | `PrecisePhiMatrixEstimator`, `PreciseProcessNoiseCovarianceIntegrator` |
| Approximate `Φ = I + A dt + ½A²dt²` | 16a | `PhiMatrixEstimator` |
| Approximate `Qd` | 16b | `BetterProcessNoiseCovarianceIntegrator` |
| State and covariance prediction | 17a, 17b | `KalmanGyroscopePredictor` |
| Third-order quaternion integration | 18 | `SuhQuaternionStepIntegrator` (upstream `irurueta-navigation-inertial`) |
| Accelerometer update (`K_a`, residual, state, Joseph covariance, `H_a`, `z_a`) | 19a–19e | `KalmanAccelerometerCorrector` |
| Attitude injection, normalisation, reset of `q_e` | 20a–20d | `KalmanAbsoluteAttitudeProcessor` |
| Magnetometer update (`P_m` attitude block, `K_m`, residual, Joseph covariance) | 21a–21d | `KalmanMagnetometerCorrector` |
| Yaw-only `r_3 = C_n_b·[0,0,1]'`, `H_m`, `z_m` | 22a–22c | `KalmanMagnetometerCorrector` |
| Residual covariance `U`, predicted `μ_i`, mode test, `Q̂_ab` | 30, post-32, pre-34, 34, 35 | `SuhExternalAccelerationCovarianceMatrixEstimator` |
| `M_1 = 3`, `M_2 = 2`, `γ = 0.1` | 36 | same, companion constants |
| Sabatini norm-based `Q̂_ab` (`s = 10`, `ε = 0.25 m/s²`) | 37 | `SabatiniExternalAccelerationCovarianceMatrixEstimator` |

Differences found (to be pinned by tests and documented):
1. **Magnetometer yaw-only update (item 1) — deliberate difference (user decision: keep the #15 form).** Suh
   (eqs. 21b, 22a as cited by Bisogni) pre-multiplies the gain, `K_m = (r_3 r_3' ⊕ 0)·P_m·H_m'·S_m⁻¹`, with the
   unrestricted `H_m` in `S_m` and in the Joseph update. Since #15 (commit 573599e2) the library restricts the
   observation model instead, `H_m ← [2[C m̃×]·r_3 r_3', 0, 0]`, used consistently in `S_m`, the residual and the Joseph
   update, which keeps the full yaw gain for any magnetic dip (Suh's projected gain is shrunk by the tilt terms of
   `S_m`, more so at high dip) and keeps `K_m` the optimal gain for the model it is used with. Gain from the attitude
   block only (`P_m = [P_aa 0; 0 0]`) and the `yawOnlyGain = false` path match Suh's eq. 21 exactly. Library additions
   (norm and dip gates, innovation inflation) are out of scope.
2. **Suh estimator (item 2).** Structure identical to Bisogni's `estimateExtAccCov_Suh.m` / `computeAccMode.m`, with one
   equivalent difference: the library uses SVD of `U` while Bisogni uses `eig`. `U` is symmetric positive semidefinite,
   so singular values equal eigenvalues and the singular vectors are eigenvectors; only their order differs, and each
   `λ_i` stays paired with its own `u_i`, so `Q̂_ab` and the mode test are the same. `M_1 = 3`, `M_2 = 2`, `γ = 0.1`
   match eq. 36. Bisogni's synthetic data run at 200 Hz (`f_sampling = 200`); the paper's own rate stays unknown, so the
   docs give 15 ms / 10 ms at 200 Hz as the implementation's reference and keep the existing note that the library
   scales `R_a` with rate.
3. **Noise defaults and `Qd` (item 3).** The noise values are not from the paper in Bisogni's code either: they are
   per-dataset tuning (synthetic `σ_g = 0.006 rad/s`, `σ_a = 0.048 m/s²`; real data `σ_a = 3 m/s²`, `σ_m = 8 µT`).
   The library's defaults (gyroscope PSD 1e-7, `σ_a = 0.015 m/s²`, `σ_m = 0.5 µT`) stay as library choices validated by
   the simulation scenarios, and are documented as such. Bisogni writes eq. 16b as `Q dt + ½AQ + ½QA'`, which is
   dimensionally inconsistent (the last two terms lack `dt²`); the library's `BetterProcessNoiseCovarianceIntegrator`
   uses `Q dt + ½(AQ + QA')dt²`, the first-order integral of the post-15 expression. Document it as a deliberate
   difference (the probable typo is in the reference implementation). Task 4 also confirms which integrator and `Φ`
   estimator the processor uses by default and states it in the docs (the issue's "`Qd = Qc·dt`" may be outdated).
4. **Sign (item 4).** Bisogni uses `g̃ = [0, 0, +g]` with `z_a = y_a - C g̃` (Suh's `+g` model). The library uses
   specific force with reference `[0, 0, -g]`. Negating both the measurement and the reference leaves `z_a` negated
   and `H_a`'s attitude block negated, so the attitude correction is identical; the accelerometer-bias state changes
   sign (it is the bias of the negated measurement). Pinned by a test in Task 1.
5. **Minor.** Bisogni forces a non-negative quaternion scalar part after injection; the library does not. Cosmetic
   (same rotation); document in one line.

Testing conventions: JUnit 4, tests under `lib/src/test/java/com/irurueta/android/navigation/inertial/...`; run
selectors with `iru-android-test` through the `iru-gate-runner` agent. Ground-truth scenarios live in
`simulation/scenarios`.

## Implementation steps

### Group 1 — Reference-equation tests for the four items
Parallelizable: yes — each task edits a different test file and no production file (unless a test fails, in which
case only that task's production class changes).

- [x] Task 1. Pin the sign convention (item 4) _(android)_ — test added in `KalmanAccelerometerCorrectorTest.kt`, no production change (reference agrees with code); validated: KalmanAccelerometerCorrector 98.3% unit-test line coverage, no new Lint issues (Detekt/ktlint not wired), full suite green.
  - [x] Task 1.1. In `lib/src/test/.../processors/attitude/kalman/KalmanAccelerometerCorrectorTest.kt` add
    `correct_whenSuhPositiveGravityModel_givesSameAttitudeCorrection`: build a random attitude, predicted state and
    covariance, external-acceleration method `NONE`, gates disabled. Compute Suh's update directly in the test with
    eqs. 19a–19e using `g̃ = [0,0,+g]` and measurement `-y` (helper `suhAccelerometerUpdate(...)` written with
    `com.irurueta.algebra.Matrix`). Assert the library's attitude error `q_e` and the 3×3 attitude covariance block
    equal Suh's (abs. tolerance 1e-12), and the accelerometer-bias components equal Suh's with opposite sign.
  - [x] Task 1.2. Run `KalmanAccelerometerCorrectorTest` via `iru-gate-runner` (`iru-android-test`, selector
    `*.KalmanAccelerometerCorrectorTest`). — 12/12 passed.
- [x] Task 2. Pin the yaw-only magnetometer update (item 1) _(android)_ — implemented, tests added in `KalmanMagnetometerCorrectorTest.kt`, `KalmanScenariosTest.kt` and new test helper `MagnetometerUpdateReference.kt`; no production change. Group validated: scoped tests 13/13 and 10/10, full `:lib:testDebugUnitTest` 7,916 passed (8 skipped, pre-existing `@Ignore`), coverage n/a (test-only change), license headers compliant, no new Android Lint issues (0 in module; Detekt/ktlint not wired). High-dip scenario: library form no slower than Suh's projection at 50/200/500 Hz (both reach 1° after the first update; error at 1 s 0.01223° vs 0.01248°, 0.00305° vs 0.00314°, 0.00121° vs 0.00126°).
  - [x] Task 2.1. Resolved (user chose to keep the #15 form). Already done: `correct_whenFullGain_matchesSuhEquations21WithoutYawRestriction`
    (`yawOnlyGain = false`) passes. In `KalmanMagnetometerCorrectorTest.kt`, replace the `@Ignore`d
    `correct_matchesSuhEquations21And22` with `correct_whenYawOnly_matchesRestrictedObservationModel` (no `@Ignore`):
    the test-side reference uses `H_m' = [2[C m̃×]·r_3 r_3', 0, 0]` in `S_m`, the gain `K_m = P_m·H_m''·S_m⁻¹`, the
    residual and the Joseph update with the full covariance; assert equality with the corrector outputs (relative
    tolerance as in Task 3). Add `correct_whenYawOnly_differsFromSuhGainProjection` asserting the library's state
    differs from Suh's eq. 21b/22a form (`K_m = (r_3 r_3' ⊕ 0)·P_m·H_m'·S_m⁻¹`) and that its yaw correction is at
    least as large, so the deliberate difference is pinned.
  - [x] Task 2.2. Add to `lib/src/test/.../simulation/scenarios/KalmanScenariosTest.kt` a high-dip scenario (dip about
    70°, heading offset of 20° at start, static, 50/200/500 Hz) comparing heading convergence of the library form with a
    test-only Suh-projection variant (a subclass or a test helper that runs Suh's gain on the same inputs); assert the
    library form converges no slower. If the scenario shows the opposite, stop and report rather than changing code.
  - [x] Task 2.3. Run `*.KalmanMagnetometerCorrectorTest` and `*.KalmanScenariosTest` via `iru-gate-runner`. — 13/13 and 10/10 passed (run directly with Gradle).
- [x] Task 3. Pin the Suh external-acceleration estimator (item 2) _(android)_ — implemented, tests added in `SuhExternalAccelerationCovarianceMatrixEstimatorTest.kt`; reference agrees with the code (SVD vs eig equivalent, rel. tolerance 1e-12·max|qab|), no production change; validated: SuhExternalAccelerationCovarianceMatrixEstimator 100% unit-test line coverage, no new Lint issues, full suite green.
  - [x] Task 3.1. In `SuhExternalAccelerationCovarianceMatrixEstimatorTest.kt` add
    `estimate_matchesEigenDecompositionReference`: feed a sequence of residual matrices (quiet samples, then a burst
    of large residuals, then quiet again) and the predicted residual covariance; a test-side reference reimplements
    eqs. 30, post-32, pre-34, 34, 35 using an eigen-decomposition (symmetric `U`, e.g. via `EigenDecomposer` or a
    Jacobi helper), keeping its own `λ`/`μ` history of `M_2 + 1` columns. Assert `qab` matches at every step
    (tolerance 1e-12) and that the mode stays external for `M_2` samples after the burst.
  - [x] Task 3.2. Add `constants_matchSuhEquation36` asserting `SUH_M1 == 3`, `SUH_M2 == 2`, `SUH_GAMMA == 0.1`.
  - [x] Task 3.3. Run `*.SuhExternalAccelerationCovarianceMatrixEstimatorTest` via `iru-gate-runner`. — 12/12 passed (run directly with Gradle).
- [x] Task 4. Pin process noise and its discretisation (item 3) _(android)_ — tests added in `KalmanGyroscopePredictorTest.kt` and `BetterProcessNoiseCovarianceIntegratorTest.kt` (no production change); validated: KalmanGyroscopePredictor 99.3%, BetterProcessNoiseCovarianceIntegrator 100% unit-test line coverage, no new Lint issues, full suite green.
  - [x] Task 4.1. Read `KalmanGyroscopePredictor.kt` and `KalmanAbsoluteAttitudeProcessor.kt` to record which `Φ`
    estimator and `ProcessNoiseCovarianceIntegrator` are used by default; note it for Task 6.
    _Finding:_ both default to PRECISE: `Φ` = `PrecisePhiMatrixEstimator` (matrix exponential; `PhiMatrixMethod` has
    only `PRECISE`, so the 16a approximation is not offered) and `Qd` = `PreciseProcessNoiseCovarianceIntegrator`
    (Van Loan, exact post-15). `KalmanAbsoluteAttitudeProcessor.kt:208-209` and `KalmanGyroscopePredictor.kt:83-84`
    default to `PRECISE`; `PhiMatrixEstimator.kt:111` and `ProcessNoiseCovarianceIntegrator.kt:146-151` map them.
    `BetterProcessNoiseCovarianceIntegrator` (16b) is only used with `ProcessNoiseCovarianceMethod.BETTER`.
  - [x] Task 4.2. In `KalmanGyroscopePredictorTest.kt` (create the test method in the existing class) add
    `continuousProcessNoise_matchesSuhPost10`: assert the continuous `Q` equals
    `blkdiag(¼·psd_g·I, psd_bg·I, psd_ba·I)` and `A = [-[ω×], -½I, 0; 0; 0]` (eq. post-9).
  - [x] Task 4.3. In `BetterProcessNoiseCovarianceIntegratorTest.kt` add `integrate_isFirstOrderIntegralOfPost15`:
    assert `Qd = Q dt + ½(AQ + QA')dt²` and that it converges to `PreciseProcessNoiseCovarianceIntegrator` as
    `dt → 0` (relative difference decreasing as `dt³`). _Note:_ the absolute difference falls as `dt³` and matches
    the analytic term `⅙(A²Q + 2AQAᵀ + QAᵀ²)dt³`; the relative difference falls as `dt²` (Qd is O(dt)); the test
    asserts both.
  - [x] Task 4.4. Run `*.KalmanGyroscopePredictorTest` and `*.BetterProcessNoiseCovarianceIntegratorTest` via
    `iru-gate-runner`. _Ran both classes directly with Gradle: 11 + 20 tests, 0 failures._

### Group 2 — KDoc and documentation
Parallelizable: yes — Task 5 edits only Kotlin KDoc, Task 6 only `docs/` pages.

- [x] Task 5. Restore equation numbers in KDoc and remove "not consulted" _(android)_ — implemented (KDoc only, 13 files under `lib/src/main/.../processors/attitude` and `estimators/attitude/KalmanAbsoluteAttitudeEstimator.kt`; no behaviour change, no tests needed). Validated: compile OK; `iru-android-dokka` completed missing KDoc (private members, companion objects) and `:lib:dokkaGenerate` passed; license headers present on all 13 files; full `testDebugUnitTest` green (lib 7,916 run, 8 skipped; app 359); coverage unchanged (no executable code changed); Android Lint 0 issues, no new issues (Detekt/ktlint not wired).
  - [x] Task 5.1. Add the Suh equation numbers from the equation map to the KDoc of each class and method listed there
    (`KalmanGyroscopePredictor`, `PhiMatrixEstimator`, `PrecisePhiMatrixEstimator`,
    `BetterProcessNoiseCovarianceIntegrator`, `PreciseProcessNoiseCovarianceIntegrator`, `KalmanAccelerometerCorrector`,
    `KalmanMagnetometerCorrector`, `SuhExternalAccelerationCovarianceMatrixEstimator`,
    `SabatiniExternalAccelerationCovarianceMatrixEstimator`, `KalmanAbsoluteAttitudeProcessor` injection step), e.g.
    `Accelerometer measurement update, Suh (2010) eqs. 19a–19e.`
  - [x] Task 5.2. Replace every "not consulted" sentence (also in `ExternalAccelerationCovarianceMatrixEstimator`,
    `ExternalAccelerationCovarianceMatrixEstimationMethod`, `KalmanAbsoluteAttitudeEstimator`) with a reference line:
    `Equation numbers as cited by L. Bisogni's open implementation (github.com/liviobisogni/quaternion-kalman-filter)
    and the model as restated by Dang and Suh, Sensors 21(10), 2021 (PMC8156317).`
  - [x] Task 5.3. In `KalmanMagnetometerCorrector.yawOnlyGain` KDoc cite eqs. 21b and 22a and explain the deliberate difference (difference 1: restricted `H_m` instead of a projected gain, and why); in
    `SuhExternalAccelerationCovarianceMatrixEstimator` note the SVD/eigen equivalence and the 200 Hz reference rate;
    in `BetterProcessNoiseCovarianceIntegrator` note the `dt²` difference from Bisogni's eq. 16b.
  - [x] Task 5.4. Compile with `./gradlew :lib:compileDebugKotlin` and run `iru-android-dokka` on the touched classes
    via `iru-gate-runner` to confirm KDoc completeness. _`:lib:compileDebugKotlin` and `:lib:compileDebugUnitTestKotlin` pass; dokka left to the group skill._
- [x] Task 6. Update `docs/modules/ROOT/pages/kalman-attitude.adoc` and related pages _(untagged)_ — `kalman-attitude.adoc` (sign note, BETTER/16b pointer, yaw-only pointer, new sections "Equations of Suh (2010)", "Deliberate differences", "Sources", Bisogni in References), `performance-and-limits.adoc`, `conventions.adoc`; `migration.adoc` and `architecture.adoc` had no "not consulted" text and were left unchanged. Docs-only, no tests or coverage apply; Antora build passes with 0 warnings, Mermaid 22/22, no "not consulted" left in `docs/modules` or the built site.
  - [x] Task 6.1. Add a section "Equations of Suh (2010)" with the equation map table (step → equation → class).
  - [x] Task 6.2. Add a section "Deliberate differences" listing differences 1–5 above: the magnetometer restricted `H_m` (difference 1, with the high-dip result of Task 2.2), sign (with the short
    derivation), SVD vs. eigen-decomposition, noise defaults as library choices, `Qd` with `dt²` and the default
    integrator found in Task 4.1, the non-negative scalar part, and a pointer to the existing list of library
    additions (gates, inflation, rate scaling, relative mode, bias priors, leveling) that are in neither reference.
  - [x] Task 6.3. Rewrite "Sources and the Suh decision" (lines 510–526) and the line 20 sign note: remove "not
    consulted", state the source of the equation numbers, and list Bisogni's implementation under references.
  - [x] Task 6.4. Remove or reword "not consulted" in `performance-and-limits.adoc`, `migration.adoc`,
    `architecture.adoc` and `conventions.adoc`; build the site with `iru-build-docs` via `iru-gate-runner`.

### Group 3 — Verification
Parallelizable: yes — read-only checks.

- [x] Task 7. Final checks _(android)_ — no Kotlin changes; 162/162 tests passed (11 kalman package classes, KalmanScenariosTest 10, AttitudeScenariosTest 19, each looping 50/200/500 Hz); grep clean; CLAUDE.md 3DoF sentence updated. Coverage and Lint not applicable (no source changes; Lint baseline 0).
  - [x] Task 7.1. Run `*.KalmanScenariosTest`, `*.AttitudeScenariosTest` and the `processors.attitude.kalman` package
    via `iru-gate-runner` (`iru-android-test`); all pass at 50, 200 and 500 Hz.
  - [x] Task 7.2. `grep -rn "not consulted" lib/src docs` returns nothing.
  - [x] Task 7.3. Update the "Known state" 3DoF bullet in `CLAUDE.md` to say the filter was cross-checked against
    Suh (2010) through Bisogni's implementation (#32), not against the paper itself.
