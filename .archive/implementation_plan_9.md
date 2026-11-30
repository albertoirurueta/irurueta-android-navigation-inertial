# Implementation plan: update irurueta dependencies and fix the default-value tests they break

## Task summary

Bring the six upstream irurueta dependencies up to date so later fixes build on them, then make the unit suite
green again. A scratch bump in the ticket showed 261 of 16,438 unit tests failing, all asserting old default
values (new and `old` packages). Also confirm the JDK needed after the GL libraries' toolchain move and align CI.

Approach chosen (open to challenge in review):
- **Follow upstream defaults rather than pinning the old values.** The library does not own these defaults (it
  forwards the upstream detector/generator defaults), the new ones are upstream's deliberate fixes, and pinning
  would add library-side overrides that the goals in `CLAUDE.md` say to avoid. Tests are changed to reference the
  upstream constants (`TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD`, etc.) instead of
  literals such as `Double.MAX_VALUE` or `9.0`.
- **`old` package:** it is scheduled for deletion and must not be fixed or depended on. Its tests are updated
  only as a minimal change to the same constants so the suite stays green until deletion; no behaviour in `old`
  main code is touched.
- **JDK:** determined empirically (Task 7), not assumed; CI is aligned to whatever the bumped build requires.

Source: GitHub issue #9
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "All six dependencies at the versions above (or newer)." | Task 1, Task 10 |
| 2 | "`./gradlew :lib:testDebugUnitTest :app:testDebugUnitTest` passes." | Task 2, Task 3, Task 4, Task 5, Task 6, Task 8 |
| 3 | "CI workflows pass." | Task 7, Task 8, Task 10 |
| 4 | derived: every changed default is decided (follow upstream or pin) and tests reference the upstream constant, not a literal | Task 3, Task 4, Task 5, Task 6 |
| 5 | derived: any failure that is not a default-value assertion is recorded | Task 2, Task 8 |

## Current code state

- Build: Gradle Kotlin DSL, wrapper, version catalog `gradle/libs.versions.toml`; modules `lib` (library,
  `com.irurueta.android.navigation.inertial`) and `app` (Compose sample). Project type: android-library.
- Versions to change in `[versions]`: `iruruetaNavigation` 1.7.1→1.8.3, `iruruetaNavigationInertial` 1.9.0→1.12.1,
  `iruruetaNavigationInertialExtra` 1.7.0→1.9.0, `iruruetaGlUtils` 1.1.11→1.2.0, `iruruetaGlCube` 1.1.7→1.2.0,
  `iruruetaTestUtils` 1.3.2→1.3.3.
- JDK: `lib/build.gradle.kts` and `app/build.gradle.kts` set `sourceCompatibility`/`targetCompatibility` and
  `jvmTarget` to 17; CI (`.github/workflows/develop.yml`, `main.yml`, `security.yml`) uses Temurin 17; local JDK
  is 21.0.10.
- Changed defaults (from the ticket): `baseNoiseLevelAbsoluteThreshold` was `Double.MAX_VALUE`, now
  `sqrt(Double.MAX_VALUE)`; a measurement-generator processor default was `9.0`, now `4.0`
  (`AccelerometerAndGyroscopeMeasurementGeneratorProcessorTest`,
  `AccelerometerGyroscopeAndMagnetometerMeasurementGeneratorProcessorTest`).
- Affected tests under `lib/src/test/java/com/irurueta/android/navigation/inertial/`:
  - `calibration/`: `StaticInterval*CalibratorTest`, `SingleSensorStaticInterval*CalibratorTest`.
  - `calibration/intervals/`: `AccelerometerIntervalDetectorTest`, `GyroscopeIntervalDetectorTest`,
    `MagnetometerIntervalDetectorTest` (some already use `TriadStaticIntervalDetector.DEFAULT_*`; others use
    literals).
  - `calibration/intervals/measurements/`: `*MeasurementGeneratorTest` and `*MeasurementGeneratorProcessorTest`.
  - `old/`: 16 test files referencing `baseNoiseLevelAbsoluteThreshold`.
- Docs: `docs/modules/ROOT/pages/calibration.adoc` mentions `baseNoiseLevelAbsoluteThreshold` tuning;
  `CHANGELOG.md` has an `[Unreleased]` section.
- Upstream fixes pulled in: gyroscope calibrator Jacobian fix (inertial 1.12.1); `RandomWalkEstimator` statistics
  and `KalmanDriftEstimator` filtering fixes (extra 1.9.0). GL libraries have no API changes.

## Implementation steps

### Group 1: bump dependencies — Parallelizable: yes

- [x] Task 1. Bump the six versions and verify the build compiles _(android)_
  - [x] Task 1.1. Edit the six version refs in `gradle/libs.versions.toml` to the versions in the ticket.
  - [x] Task 1.2. Run `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin` and the test-source compile
    (`:lib:compileDebugUnitTestKotlin :app:compileDebugUnitTestKotlin`); confirm no errors or warnings.
    - Done: only `gradle/libs.versions.toml` touched. Main and test sources of `lib` and `app` compile (BUILD SUCCESSFUL). Warnings are pre-existing and unrelated (Kotlin Android plugin deprecation; `old/.../SpeedTriadTest.kt:696` Any usage). No tests run or added (version bump only; runtime failures deferred to Group 2); license/KDoc/coverage/lint gates not applicable.

### Group 2: baseline the failures — Parallelizable: yes

- [x] Task 2. Run the full unit suite on the bumped versions and record every failure _(android)_
  - [x] Task 2.1. Delegate to `iru-gate-runner` (`Skill iru-android-test`, no selector, `:lib:testDebugUnitTest`)
    so the output stays out of the main context; keep the JUnit XML summary.
  - [x] Task 2.2. Classify each failing test as (a) `baseNoiseLevelAbsoluteThreshold` default, (b) generator
    processor `9.0`→`4.0` default, or (c) anything else. Record (c) failures in the PR description and, if they
    are caused by upstream behaviour changes (e.g. the gyroscope Jacobian fix), fix the test to the corrected
    expectation or open a follow-up issue; do not change algorithms.
    _Result: 261 of 16,438 failed (257 baseNoiseLevelAbsoluteThreshold, 4 generator `9.0`->`4.0`); no category (c) failures.
    Finding: raw default constant is still `Double.MAX_VALUE`; only the `...AsMeasurement` getter returns `sqrt(DEFAULT_...)`, so tests expect `sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD)`._

### Group 3: fix default-value tests — Parallelizable: yes (each task edits a disjoint set of test files)

- [x] Task 3. Fix calibrator tests _(android)_
  - [x] Task 3.1. In `calibration/StaticInterval*CalibratorTest.kt` and `SingleSensorStaticInterval*CalibratorTest.kt`,
    replace literal expectations of the old default (`Double.MAX_VALUE`) with the upstream constant
    (`TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD` or the matching constant the
    calibrator re-exports), e.g.
    ```kotlin
    assertEquals(
        TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
        calibrator.baseNoiseLevelAbsoluteThreshold,
        0.0
    )
    ```
  - [x] Task 3.2. Run the affected classes via `iru-gate-runner` (`*.calibration.*CalibratorTest`).
- [x] Task 4. Fix interval-detector tests _(android)_
  - [x] Task 4.1. In `calibration/intervals/{Accelerometer,Gyroscope,Magnetometer}IntervalDetectorTest.kt`, replace
    remaining literal defaults with the upstream constants.
  - [x] Task 4.2. Run `*IntervalDetectorTest` via `iru-gate-runner`.
- [x] Task 5. Fix measurement-generator tests _(android)_
  - [x] Task 5.1. In `calibration/intervals/measurements/*MeasurementGeneratorTest.kt` and
    `*MeasurementGeneratorProcessorTest.kt`, replace the `Double.MAX_VALUE` threshold literals and the `9.0`
    processor default with the upstream constants.
  - [x] Task 5.2. Run `*MeasurementGenerator*Test` via `iru-gate-runner`.
- [x] Task 6. Fix `old` package tests (minimal; do not touch `old` main code) _(android)_
  - [x] Task 6.1. In the 16 `old/**` test files referencing `baseNoiseLevelAbsoluteThreshold`, make the same
    constant substitution so the suite stays green until the package is deleted.
  - [x] Task 6.2. Run `*.old.*` tests via `iru-gate-runner`.
  _Result: test-only edits in 36 files (no main code touched). Measurement-valued getters now expect `sqrt(...)` of the raw value/`TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD`; 4 generator-processor `thresholdFactor` assertions now use `TriadStaticIntervalDetector.DEFAULT_THRESHOLD_FACTOR` (4.0). Full `:lib:testDebugUnitTest`: 16,438 tests, 0 failures. Gates (license/KDoc/coverage/lint) not applicable to test-only edits._

### Group 4: JDK, CI and full validation — Parallelizable: no — Task 8 needs Task 7's final JDK settings

- [x] Task 7. Confirm the JDK after the GL bump and align CI _(android)_
  - [x] Task 7.1. Run `:lib:testDebugUnitTest` (a small selector is enough) under JDK 17 and JDK 21; record which
    work. If JDK 17 fails because the GL libraries need a newer class-file version, bump `jvmTarget`/
    `sourceCompatibility`/`targetCompatibility` in `lib/build.gradle.kts` and `app/build.gradle.kts` only if
    required, and set `java-version` accordingly in `.github/workflows/develop.yml`, `main.yml` and
    `security.yml`.
  - [x] Task 7.2. If JDK 17 still works, leave configuration unchanged and note that in the PR description.
    _Result: JDK 17 fails to compile (irurueta-algebra 1.4.1 / irurueta-numerical 1.7.1 jars are class-file version 65 = Java 21); JDK 21 passes. Source/target compatibility stays 17 (builds on JDK 21); CI `java-version` moved 17 -> 21 in develop.yml, main.yml, security.yml. Mention in PR description._
- [x] Task 8. Full validation _(android)_
  - [x] Task 8.1. Run `./gradlew :lib:testDebugUnitTest :app:testDebugUnitTest` via `iru-gate-runner`; must pass.
  - [x] Task 8.2. Run `./gradlew :lib:lintDebug` and `:lib:dokkaGenerate`; no new issues versus baseline.
  - [x] Task 8.3. Run license-header and KDoc checks only on touched files (tests/gradle: expected no-ops).
    _Result: lib 16,438 tests / app 1 test pass, lint 2 issues = baseline, dokkaGenerate OK. BLOCKER found by the final `./gradlew build`: `:app:checkDebugDuplicateClasses` / `:app:checkReleaseDuplicateClasses` fail because `com.irurueta.navigation.inertial.calibration.package-info` is shipped by both irurueta-navigation-inertial 1.12.1 and irurueta-navigation-inertial-extra 1.9.0 (no newer upstream release exists). Needs an upstream fix (drop one package-info) or a decision on a local workaround; any app consuming the library via `api` of both would hit it._

### Group 5: documentation — Parallelizable: yes

- [x] Task 9. Update docs and changelog (untagged)
  - [x] Task 9.1. Add a `### Changed` entry under `[Unreleased]` in `CHANGELOG.md`: dependency bumps and that the
    library now follows upstream defaults for `baseNoiseLevelAbsoluteThreshold` and the generator processor.
  - [x] Task 9.2. Update `docs/modules/ROOT/pages/calibration.adoc` (near line 74) with the new upstream default for
    `baseNoiseLevelAbsoluteThreshold` and an explanation of its effect; mention version numbers in
    `installation.adoc`/`README.md` only if they currently list dependency versions (none found so far).
  - [x] Task 9.3. Run `/iru-update-docs` to refresh the Antora site for these changes. — `calibration.adoc` checked
    against upstream 1.12.1 constants (no further edit); `installation.adoc` "Building from source" now states the
    JDK 21 requirement. Antora build clean, 4 Mermaid diagrams pass. Docs only: no tests, coverage or code-quality
    gates apply; no license headers on `.adoc` pages.

### Group 6: unblock the build with the fixed upstream release — Parallelizable: yes

- [x] Task 10. Bump `irurueta-navigation-inertial-extra` to 1.9.1 and re-validate the full build _(android)_ —
  `gradle/libs.versions.toml` and `CHANGELOG.md` only; no tests added, coverage/KDoc/license not applicable (no source
  change); `./gradlew build` successful, no new Lint issues (lib 2, app 28 warnings, 0 errors).
  - [x] Task 10.1. Set `iruruetaNavigationInertialExtra = "1.9.1"` in `gradle/libs.versions.toml` (1.9.1 removes the
    duplicate `com.irurueta.navigation.inertial.calibration.package-info` class, see
    albertoirurueta/irurueta-navigation-inertial-extra#41). Update the version mentioned in the `CHANGELOG.md`
    `[Unreleased]` entry from 1.9.0 to 1.9.1. — `gradle/libs.versions.toml` and `CHANGELOG.md` updated, compile-check passed.
  - [x] Task 10.2. Run `./gradlew build` on JDK 21 via `iru-gate-runner`; `:app:checkDebugDuplicateClasses` and
    `:app:checkReleaseDuplicateClasses` must pass. — BUILD SUCCESSFUL on the second run; both duplicate-class checks
    passed on both runs. The first run failed at `:lib:testDebugUnitTest` with 2 failures
    (`GyroscopeNormProcessorTest#process_whenIsCompleteMaxDurationOnly_returnsTrue`,
    `MagnetometerNoiseProcessorTest#process_whenIsCompleteMaxSamplesOrDurationAndMaxDurationExceeded_returnsTrue`,
    bare `AssertionError`); they did not reproduce in 3 isolated re-runs nor in 2 further full-suite runs, so they are
    recorded as intermittent (random-input) tests, not fixed here.
  - [x] Task 10.3. Re-run `./gradlew :lib:testDebugUnitTest :app:testDebugUnitTest` via `iru-gate-runner`; must pass
    (1.9.1 could in principle change behaviour versus 1.9.0; record any new failure). — passed with `--rerun-tasks`:
    lib 16,438 tests (0 failures, 0 errors, 340 skipped), app 1 test (0 failures).
