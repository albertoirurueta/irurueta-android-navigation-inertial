# Implementation plan: reuse the covariance validity check of irurueta-algebra

## Task summary

Replace the local symmetry and positive semi-definiteness check of `processors/external/CovarianceChecks.kt` with
`com.irurueta.algebra.Utils.isValidCovariance`, released in `irurueta-algebra` 1.7.0 (albertoirurueta/irurueta-algebra#45,
closed and on Maven Central).

Choices made, from the upstream 1.7.0 sources:
- Use the leading-block overload `isValidCovariance(m, n, DEFAULT_COVARIANCE_THRESHOLD, workspace)`. It allocates
  nothing and checks a 2x2 leading block directly, so no 2x2 work matrix is needed.
- Keep `CovarianceChecks.isValid` as a thin wrapper, so that the two rules specific to this library (a 3x3 matrix, and
  the strictly positive diagonal of a position fix) stay in one place.
- Do not use `isSymmetricPositiveDefinite` for position fixes: it rejects singular matrices with a positive diagonal,
  which are accepted today.
- The workspace is owned by each caller instance (no shared buffer), because measurements are validated on caller
  threads and the filter runs on the sensor thread.
- Upstream is deliberately stricter (threshold relative to each pair of variances instead of the largest one). The
  changes of behaviour are accepted, tested and documented (Task 3), as the acceptance criteria allow.

Source: GitHub issue #78
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "No own implementation of symmetry or positive (semi-)definiteness remains in `processors/external` without a documented reason." | Task 2 |
| 2 | "The measurements accepted and rejected by `isValid()` are the same as today (existing tests pass, or each change of behaviour is listed and justified)." | Task 3, Task 4, Task 5 |
| 3 | "No allocation per submitted measurement." | Task 2, Task 3.4 |

## Current code state

- Project: Android library (`lib/`, Kotlin) with sample app. Algorithms under `lib/src/main/java/.../inertial`.
- `processors/external/CovarianceChecks.kt` (internal object): `ROWS`, `isValid(m, n, strictlyPositive)` and `copy`.
- Callers of `isValid` (four, not only the two named in the issue):
  - `processors/external/PositionFixMeasurement.isValid()` (`strictlyPositive = true`).
  - `processors/external/RangeMeasurement.isValid()` (`false`).
  - `processors/pose/PoseErrorStateKalmanFilter.requirePositionNoise` (~line 2470, `false`, throws).
  - `processors/pose/LocalPoseProcessor.updatePositionWithFix` (~line 4753, `false`, drops the fix).
- `irurueta-algebra` 1.4.1 arrives transitively (through `irurueta-navigation` and others). 1.7.0 removes no public
  signature of 1.4.1 (checked with `javap`), is Java 21 as the other irurueta jars, and brings `irurueta-statistics` 1.4.2.
- Tests: `PositionFixMeasurementTest`, `RangeMeasurementTest`, `PoseErrorStateKalmanFilterTest`,
  `AllocationTestSupport` (allocation measurements are skipped under the JaCoCo agent).

## Implementation steps

### Group 1 — dependency (Parallelizable: yes)

- [x] Task 1. Resolve `irurueta-algebra` 1.7.0 _(android)_ — implemented in gradle/libs.versions.toml and lib/build.gradle.kts (algebra 1.7.0 resolves, compile OK); build files only, so no tests or coverage apply; license headers, KDoc and quality gates skipped; unit suite left to Task 3.5.
  - [x] Task 1.1. In `gradle/libs.versions.toml` add `iruruetaAlgebra = "1.7.0"` and the library `irurueta-algebra`
    (`com.irurueta:irurueta-algebra`).
  - [x] Task 1.2. In `lib/build.gradle.kts` add `api(libs.irurueta.algebra)` (`Matrix` is part of the public API).
  - [x] Task 1.3. Verify with `./gradlew :lib:dependencyInsight --configuration releaseRuntimeClasspath --dependency irurueta-algebra`.

### Group 2 — replacement and tests (Parallelizable: no — Task 3 tests Task 2, which needs Task 1)

- [x] Task 2. Delegate the check to upstream _(android)_ — CovarianceChecks delegates to Utils.isValidCovariance with per-instance workspaces; changed lines fully covered, no Lint issues.
  - [x] Task 2.1. `CovarianceChecks.isValid(m, n, strictlyPositive, workspace: DoubleArray)`: keep the `3x3` guard
    and the strictly positive diagonal loop, then return
    `Utils.isValidCovariance(m, n, Utils.DEFAULT_COVARIANCE_THRESHOLD, workspace)`. Remove `TOLERANCE`, the
    finiteness loop, the minors and the determinant. Add `WORKSPACE_SIZE = ROWS * ROWS`.
  - [x] Task 2.2. KDoc: what upstream checks (relative threshold, zero variances, singular matrices accepted), why the
    strictly positive diagonal stays local, and who owns the workspace.
  - [x] Task 2.3. Give a preallocated private workspace to `PositionFixMeasurement`, `RangeMeasurement`,
    `PoseErrorStateKalmanFilter` and the aiding state of `LocalPoseProcessor` that holds `fixCovariance`.
- [x] Task 3. Tests _(android)_ — tests in CovarianceChecksTest (new) and allocation tests in PositionFixMeasurementTest and RangeMeasurementTest; suite 9302 lib + 758 app tests, 0 failures. Newly rejected degenerate cases (for Task 4): a singular covariance rotated so that a horizontal axis gets zero variance (rounding residue), and products that overflowed or underflowed.
  - [x] Task 3.1. New `CovarianceChecksTest`: 3x3 guard, strictly positive against non-negative diagonal, 2x2 block
    ignoring the third row and column, singular matrix with positive diagonal accepted, `NaN`/infinity, indefinite
    matrix with non-negative 2x2 minors.
  - [x] Task 3.2. One test per change of behaviour: (a) asymmetry small against the largest variance but large against
    its own pair is now rejected; (b) a small correlation with a zero variance is now rejected; (c) an indefinite
    matrix hidden by one large variance, accepted before, is now rejected.
  - [x] Task 3.3. Regression for rotated covariances: anisotropic, strongly correlated and singular fix covariances
    rotated with `MapFrame.rotateCovarianceMapToNed` for a sweep of yaws stay accepted. Record which degenerate cases,
    if any, are now rejected (rounding residue on an axis of zero variance) and list them in Task 4.
  - [x] Task 3.4. Keep `PositionFixMeasurementTest` and `RangeMeasurementTest` passing, and add or keep an allocation
    test of `isValid()` for both (run without the JaCoCo agent).
  - [x] Task 3.5. Run `./gradlew :lib:testDebugUnitTest` (whole suite, because every irurueta class now runs on the
    new algebra), `:lib:lintDebug` and `:app:compileDebugKotlin`.

### Group 3 — documentation (Parallelizable: yes)

- [x] Task 4. Document the change — external-measurements.adoc, CHANGELOG.md, installation.adoc, pose-estimators.adoc, pose-error-state-filter.adoc, ExternalMeasurement KDoc and one stale test comment; no coverage applies, Antora build not run.
  - [x] Task 4.1. `docs/modules/ROOT/pages/external-measurements.adoc`, "Types used for covariances": replace the
    "is local until irurueta-algebra offers it" bullet with the upstream method and its acceptance rules.
  - [x] Task 4.2. `CHANGELOG.md`, `[Unreleased]` / `Changed`: the dependency bump and each change of behaviour.
- [x] Task 5. Check that `grep -rn "TOLERANCE\|abs(" lib/src/main/java/com/irurueta/android/navigation/inertial/processors/external/CovarianceChecks.kt`
  shows no own symmetry or definiteness code, and that every listed change of behaviour has a test — grep has no match;
  asymmetry, zero variance, hidden indefinite, huge/tiny entries and rotated singular fix have tests. No dedicated test:
  the general "other near-threshold inputs" case, the filter/range consequences (only through `CovarianceChecksTest`) and
  the thread-safety restriction.

## Blocker (final verification, resolved with a snapshot)

`./gradlew build` failed at `:app:checkDebugDuplicateClasses` and `:app:checkReleaseDuplicateClasses` with
`irurueta-algebra` 1.7.0: `com.irurueta.statistics.package-info` is shipped by both that jar and `irurueta-statistics`
1.4.2. Decision of the user: depend on `irurueta-algebra` 1.8.0-SNAPSHOT, which no longer has that class and brings
`irurueta-statistics` 1.5.0-SNAPSHOT. `settings.gradle.kts` now resolves `com.irurueta` snapshots from
`https://central.sonatype.com/repository/maven-snapshots/`. Pending: a release of `irurueta-algebra` before this library
is released.
