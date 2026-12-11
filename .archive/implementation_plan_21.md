# Implementation plan: document every remaining algorithm and class, explaining how it works

## Task summary

Issue #21 closes the "Fix and simplify inertial navigation" milestone with documentation. After #14–#20 the library
has one complementary and one error-state Kalman attitude estimator, one local pose pipeline with a 15-state
error-state filter and stationarity detection, calibrators with an applicable `CalibrationResult`, and a sample app.
Part of the documentation was written alongside those issues (pages for the complementary filter, the Kalman attitude
filter, the pose filter, stationarity, calibration application and the simulation tests). This plan completes and
verifies the whole set:

- an explanation page for every algorithm that remains, following one fixed template (problem, inputs and outputs with
  frames and units, equations in MathJax, Mermaid data flow, every tunable parameter with default and effect,
  assumptions and limits, references);
- complete KDoc for every public class, property and method, linked to its page, plus Dokka module and package text;
- rewritten user pages, one conventions page, a consolidated "measured performance and limits" page, migration notes,
  `README.md` and `CHANGELOG.md`;
- a regenerated Dokka site and an Antora build without warnings.

Decisions (mine, to be challenged at review):

- **Audit before writing.** Several mismatches listed in the issue (magnetometer corrector text, three
  `CalibratorErrorReason` values, `old` package, "calibrated sensors" with no way to supply them) look already fixed by
  #14, #16 and #19 according to grep. Task 1 checks each line against the code and fixes what remains, instead of
  rewriting pages that are correct.
- **Existing pages are brought to the template, not replaced.** Task 5 checks the five pages that already explain an
  algorithm against the template and fills only the missing sections.
- **One new page per algorithm that has none today**: leveling, gyroscope integration, noise estimation,
  static-interval detection, the calibrators (one page, one section per calibrator), the pose mechanisation. Sensor
  synchronization already has `sensor-collectors.adoc`; it gains the equations and diagram sections it lacks.
- **No invented numbers.** "Measured" performance means what exists: simulation figures already recorded in the pages
  and in `CLAUDE.md`, and the calibration experiment. Device figures are not measured (nothing here can record on a
  phone), so the page states "not measured on a device" with the procedure to measure, as #17 and #19 did. The page
  also says plainly that the calibration benefit on a device is unknown.
- **KDoc is split by package** so it can run in parallel; every KDoc comment links to its page with `@see` and a
  relative Antora name, not a URL that may change.
- **`nav.adoc`, `reference.adoc` and `index.adoc` are edited once, in the last documentation group**, because every new
  page touches them.
- **UI is unchanged**, so `iru-update-docs` and the `ui/` pages are out of scope.
- No code behaviour changes. If the audit finds a documented behaviour that the code does not have, the doc is fixed
  and, if the code is wrong instead, a follow-up issue is proposed, not fixed here.

Source: GitHub issue #21
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Every remaining algorithm has an explanation page with equations, diagram, parameters and references; every remaining public class has complete KDoc." | Task 1, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10 |
| 2 | "Every class named in the documentation exists." | Task 1.3, Task 14.2 |
| 3 | "The documentation site builds without warnings." | Task 14 |
| 4 | "Limits of IMU-only 6DoF are stated with measured numbers." | Task 11 |
| 5 | derived: the four mismatches listed in the issue context are fixed or confirmed fixed | Task 1.1 |
| 6 | derived: conventions (frames, quaternion direction, specific-force sign, units, bias compensation) are documented in one place | Task 2 |
| 7 | derived: attitude, pose and calibration user pages describe only the estimators that remain | Task 12 |
| 8 | derived: migration notes for removed classes, `README.md` and `CHANGELOG.md` are consistent with the code | Task 13 |
| 9 | derived: Dokka package and module descriptions cover every package | Task 10, Task 14.1 |

## Current code state

Paths under `lib/src/main/java/com/irurueta/android/navigation/inertial` unless stated otherwise. Docs live in
`docs/modules/ROOT/pages` (Antora component `irurueta-android-navigation-inertial`, version 1.1.0, playbook
`docs/antora-playbook.yml`). Project type: `android-library` (Gradle Kotlin DSL, `lib/` plus sample `app/`).

- **Source size**: `collectors` 74 files, `processors` 37, `estimators` 9, `calibration` 61, plus root helpers.
- **Existing pages (4,339 lines)**: `index`, `installation`, `architecture` (121), `sensor-collectors` (231),
  `attitude-estimators` (128), `complementary-attitude` (261), `kalman-attitude` (467), `pose-estimators` (535),
  `pose-error-state-filter` (406), `stationarity-zero-updates` (580), `calibration` (232), `calibration-application`
  (162), `calibration-experiment` (83), `simulation-tests` (583), `sample-app` (309), `reference` (62), and `ui/`.
- **Toolchain**: MathJax through `@djencks/asciidoctor-mathjax` (pages use `:stem: latexmath`), Mermaid through
  `@sntke/antora-mermaid-extension`. Scripts in `docs/package.json`: `build`, `search:index`, `validate:mermaid`,
  `test:nav`, `test:nav:site`. `node_modules` is installed.
- **Algorithms with no dedicated page today**: leveling (`processors/attitude/LevelingProcessor.kt`,
  `BaseLevelingProcessor.kt`, `GravityProcessor.kt`, `AccelerometerGravityProcessor.kt`), gyroscope integration
  (`RelativeGyroscopeAttitudeProcessor.kt`, `BaseRelativeGyroscopeAttitudeProcessor.kt`, `StepType`), noise estimation
  (`calibration/noise/*`, `SensorNoiseProfile`), static-interval detection (`calibration/intervals/*`), each calibrator
  (`calibration/*Calibrator.kt`, `calibration/builder/*`), and the pose mechanisation (`processors/pose/LocalPoseProcessor.kt`,
  currently explained inside `pose-estimators.adoc`).
- **Geomagnetic processors** (`GeomagneticAttitudeProcessor`, `AccelerometerGeomagneticAttitudeProcessor`) remain in
  `processors/attitude`; Task 3 documents them with leveling or records them as part of an absolute-attitude section.
- **KDoc**: `lib/module.md` has module and package text for `collectors`, `collectors.measurements`,
  `collectors.converters`, the root package, `processors.attitude`, `processors.attitude.kalman`, `processors.pose`,
  `processors.pose.zupt`, `estimators.attitude`, `estimators.pose`, `calibration`, `calibration.noise` and
  `processors.correction`. Missing at least `calibration.intervals`, `calibration.intervals.measurements`,
  `calibration.builder` and `processors.filters`. Dokka reads it through `includes.from("module.md")` in
  `lib/build.gradle.kts`. A rough scan finds many public declarations without KDoc, concentrated in
  `ComplementaryAttitudeProcessor`, `LocalPoseProcessor`, the three-sensor and two-sensor calibrators,
  `SyncedSensorCollector`, `KalmanAbsoluteAttitudeProcessor`, `CalibrationResult`, the `Internal*CalibratorBuilder`
  classes, `StationarityDetector` and `PoseErrorStateKalmanFilter`. The scan overcounts (overrides, members of documented
  types); Task 6 starts with a proper audit through `iru-android-dokka`.
- **CHANGELOG**: `CHANGELOG.md` `[Unreleased]` has `Added` entries that name classes later removed
  (`EcefAbsolutePoseEstimator`, `RelativePoseEstimator`) while `Removed` and `Breaking` entries from #16 follow later in
  the file. Task 13 reconciles them and adds the migration table.
- **README**: has project status, documentation links, installation; it must list the four sample screens and the
  experimental limits consistently with the docs.
- **Existing measurements to reuse** (from `CLAUDE.md` and the pages; verify each against its page before quoting):
  rest drift 60 s at most 1.1 cm with the filter versus 51 to 2499 m unfiltered; 0.5 m move and stop settles within
  3 mm with 0.3 to 3.3 cm error at 30 s; complementary-source error 0.27 to 0.30 m; calibration cuts attitude error
  from about 5.9° to 0.7° and the rest drift to about a third in simulation; device figures not measured.

## Implementation steps

### Group 1 — Audit and conventions (Parallelizable: yes)

Independent files: Task 1 edits existing pages, Task 2 creates one page.

- [x] Task 1. Audit existing pages against the code and fix mismatches
  - [x] Task 1.1. Check each mismatch named in the issue against its current text and the code, and fix what is left:
    `attitude-estimators.adoc` (magnetometer corrector of the absolute Kalman estimator versus
    `KalmanAbsoluteAttitudeProcessor` / `KalmanMagnetometerCorrector`), `calibration.adoc` (`CalibratorErrorReason`
    values versus the enum, and the wording of `calibrate()` when ready), `architecture.adoc` (any statement about an
    `old` package; confirm the package is gone with `find lib -type d -name old`), `pose-estimators.adoc` (the
    recommendation of calibrated sensors must point to `calibration-application.adoc`).
  - [x] Task 1.2. Read every other existing page (except `ui/`) and list statements that contradict the code
    (defaults, parameter names, removed classes). Defaults are checked against the settings classes
    (`PoseFilterSettings`, `StationarityDetectorSettings`, the processors' constructors); fix each.
  - [x] Task 1.3. Write a small script in the scratchpad (not committed) that extracts every back-ticked CamelCase
    identifier from the pages and checks it with `grep -rl` over `lib/src/main`, `app/src/main` and the
    irurueta dependency names; fix or remove every name that does not exist. Record the list of external names
    (irurueta libraries, Android classes) that were accepted.
  - Done: pages touched `attitude-estimators`, `calibration-application`, `calibration-experiment`,
    `complementary-attitude`, `kalman-attitude`, `pose-estimators`, `sensor-collectors`, `stationarity-zero-updates`.
    The four issue mismatches were already fixed in the pages (confirmed against the code, no `old` package). Fixed:
    `calibration` cannot be set while running (two pages), tilt-correction sign and Runge-Kutta order, Kalman parameter
    table (processor-only parameters, `ZEROES`, `useWorldMagneticModel` default), detector input with a calibration,
    experiment column meaning, Groves citations (eq. 5.53 not 5.46, section 2.5, section 3.3.4). Identifier check: 235
    names, 0 unresolved; removed classes are kept only in explicit "removed" notes and listed as accepted. Script and
    accepted list in the scratchpad (`check_identifiers.sh`, `accepted_external_names.txt`). No tests or coverage
    (documentation only); Antora build and Mermaid validation pass without warnings. Follow-ups for the KDoc tasks: the
    same wrong Groves citations in `LocalPoseProcessor.kt:79` and `SyncPolicy.kt:25`, an orphan KDoc block in
    `KalmanAbsoluteAttitudeProcessor.kt:243-246`.
- [x] Task 2. Add `docs/modules/ROOT/pages/conventions.adoc` _(untagged, documentation)_
  - Frames: Android device frame and ENU world frame as input, NED used internally (swap x and y, negate z), with the
    converter classes (`ENUtoNEDConverter`, the measurement `toNed` conversions) and a Mermaid diagram of the axes
    change; display rotation handling (`DisplayOrientationHelper`).
  - Attitude: body-to-navigation Hamilton quaternions; gyroscope increment on the right, `q_new = q ⊗ dq_body`
    (Groves eq. 5.7); Euler angle order and ranges as the code returns them.
  - Accelerometer: specific force, at rest `-g` on the NED down axis (Groves eq. 5.100), with the warning about papers
    that use `+g` (Suh).
  - Units: nanosecond timestamps, m/s², rad/s, microtesla for Android magnetometer versus tesla for the world magnetic
    model, and where the library converts.
  - Bias compensation: Android `uncalibrated = calibrated + bias`, so compensation is `uncalibrated - bias`; how
    `MeasurementCorrector` replaces the Android bias with a `CalibrationResult`.
  - Rates: gains as time constants derived from `dt`, never per-sample factors; the 50 to 500 Hz range.
  - References: Groves 2nd ed. sections 2, 5.2 to 5.4, 5.6 as applicable; verify each number against the code comments
    before citing.
  - Done: `docs/modules/ROOT/pages/conventions.adoc` created (not yet in `nav.adoc`, left to the last group). Groves
    eq. 5.7 and 5.100 and sections 2.1.3, 2.2.1, 4.4.1 to 4.4.3, 5.6.2 checked against the code comments and the book;
    Euler order and ranges read from `Quaternion.toEulerAngles` of irurueta-geometry 1.6.2. No tests or coverage
    (documentation only); Antora build and Mermaid validation pass without warnings.

### Group 2 — Algorithm pages (Parallelizable: yes)

Each task creates or edits distinct files. Every page follows the template: problem and inputs/outputs (frames,
units); equations (`:stem: latexmath`) with state, models and noise terms where applicable; a Mermaid data-flow
diagram from sensor to output; a parameter table (name, meaning, default, effect, where it is set); assumptions,
failure modes and limits; references. Tables of defaults are copied from the code, never from memory.

- [x] Task 3. Attitude building blocks pages _(untagged, documentation)_
  - [x] Task 3.1. Create `leveling.adoc`: gravity estimation from the accelerometer
    (`GravityProcessor`, `AccelerometerGravityProcessor`), leveling roll and pitch
    (`LevelingProcessor`, `BaseLevelingProcessor`, `LevelingEstimator`), the geomagnetic and accelerometer-geomagnetic
    absolute attitude (`GeomagneticAttitudeProcessor`, `AccelerometerGeomagneticAttitudeProcessor`), the averaging
    filters of `processors/filters` and when gravity is unreliable (linear acceleration, Groves 5.6 leveling and
    alignment).
  - [x] Task 3.2. Create `gyroscope-integration.adoc`: relative attitude from the gyroscope
    (`RelativeGyroscopeAttitudeProcessor`, `BaseRelativeGyroscopeAttitudeProcessor`, `RelativeGyroscopeAttitudeEstimator`),
    `StepType.EULER` versus `RUNGE_KUTTA` with the equations, the quaternion integration on the right, normalisation,
    why it drifts and the bias effect, `dt` handling and timestamp gaps.
  - [x] Task 3.3. Extend `sensor-collectors.adoc` with the sections it lacks: equations of the interpolation used by
    `DELAY_AND_INTERPOLATE` and the hold rule of `HOLD_LAST`, a Mermaid diagram of the buffer, synchronisation and
    notification flow (`SyncedSensorCollector`, `SyncedSensorMeasurement`), and a parameter table (`SyncPolicy`,
    `maxEmissionDelayNanoseconds`, buffer retention, `stalledSensorTimeoutNanoseconds`, `listenerHandler`).
  - Done: created `leveling.adoc`, `gyroscope-integration.adoc`; extended `sensor-collectors.adoc` (interpolation and
    emission rules, data flow, parameters, limits; the "never dropped" sentence now says "once every sensor has
    delivered its first sample"). Upstream read at irurueta-navigation-inertial 1.12.1. No tests or coverage (documentation only); no license headers (no source files); Antora build without warnings, 21 Mermaid diagrams pass, identifier check 324 names, 0 unresolved (run once for the group).
    Follow-up candidates (code/KDoc, not changed): `StepType.EULER` KDoc says current sample, upstream uses the
    previous one (`RelativeGyroscopeAttitudeProcessor.kt:140`, `ComplementaryAttitudeProcessor.kt:828`); `dt` not
    validated in `BaseRelativeGyroscopeAttitudeProcessor.updateTimeInterval`; `LowPassAveragingFilter` KDoc cutoff
    wrong and its `process()` unused by `AccelerometerGravityProcessor`; default time constant 0.5 s (processor)
    versus 0.1 s (estimators); `BaseLevelingEstimator.start()` does not reset the gravity processors; averaging
    filters allocate per sample; primary sample dropped before every sensor has a sample despite the KDoc
    (`SyncedSensorCollector.kt:56,570-575`, `SyncPolicy.kt:41-42`); `Quaternion.slerp` allocates and normalises
    buffered inputs in place (upstream). Not verified: Groves numbers taken from code comments (PDF not opened).
- [x] Task 4. Calibration algorithm pages _(untagged, documentation)_
  - [x] Task 4.1. Create `noise-estimation.adoc`: accumulated mean and variance estimators and processors
    (`AccumulatedMeasurementEstimator`, `AccumulatedTriadEstimator`, `BaseAccumulatedProcessor`, the accelerometer,
    gyroscope, magnetometer, gravity and norm estimators), `StopMode`, `SensorNoiseProfile` (PSD versus standard
    deviation, scaling with sample rate, derivation of filter settings), equations of the running statistics and of
    `S = σ² τ`, and how the profile feeds the filters (cross-link `stationarity-zero-updates.adoc`).
  - [x] Task 4.2. Create `static-interval-detection.adoc`: `IntervalDetector` and the accelerometer, gyroscope and
    magnetometer detectors, `Status` and `ErrorReason`, the initialisation phase, the thresholds and their
    meaning, the measurement generators that turn intervals into calibration inputs, and failure modes (movement during
    initialisation).
  - [x] Task 4.3. Create `calibrators.adoc`: one section per calibrator (`StaticIntervalAccelerometerCalibrator`,
    `StaticIntervalGyroscopeCalibrator`, `StaticIntervalMagnetometerCalibrator`,
    `StaticIntervalAccelerometerAndGyroscopeCalibrator`, `StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator`,
    `SingleSensorStaticInterval*`), each with its measurement model (bias, scale, cross-coupling,
    `y = b + (I + M) x`), the unknowns, which are observable and which are not (soft-iron global scale, antisymmetric
    cross-coupling, gyroscope needing the accelerometer bias and Ma), the initial-bias seeding (`InitialBiasSeeder`,
    `InitialBias`, `GroundTruthInitialValue`), the builders, the covariance and its known inconsistency (the
    `@Ignore`d single-sensor test), and the data flow to a `CalibrationResult`. Cross-link `calibration.adoc`
    (lifecycle) instead of repeating it.
  - Done: created `noise-estimation.adoc`, `static-interval-detection.adoc`, `calibrators.adoc`. No tests or coverage (documentation only); no license headers (no source files); Antora build without warnings, 21 Mermaid diagrams pass, identifier check 324 names, 0 unresolved (run once for the group).
    Follow-up candidates (not changed): `resultUnreliable` never cleared by `reset()`/`start()` in the accumulated
    estimators; mean sample interval biased low by (N-2)/(N-1) (`BaseAccumulatedProcessor.handleTimestamp`);
    `maxSamples = 0` accepted but fails on start; `baseNoiseLevel`/`threshold` KDoc units wrong (squared units)
    in `IntervalDetector.kt:247-258,312-323,987-989` and the generators; `initialTimestamp` never assigned (dead
    branch); `GyroscopeMeasurementsGenerator.flush()` never called; detector lengths are sample counts, not
    durations; single-sensor calibrators weight measurements with `sqrt(stdX²+stdY²+stdZ²)` instead of the
    standard deviation of the average (untested candidate cause of the `@Ignore`d covariance test); KDoc
    covariance order omits `myx`; KDoc copy-paste nits. Not verified: the Tedaldi ICRA 2014 venue, the gyroscope
    residual rotation convention, usage snippet not compiled.
- [x] Task 5. Bring the pages that already explain an algorithm to the template
  - [x] Task 5.1. Compare `complementary-attitude.adoc`, `kalman-attitude.adoc`, `pose-error-state-filter.adoc` and
    `stationarity-zero-updates.adoc` with the template section by section; add only what is missing (typically a
    Mermaid diagram, a complete default table, a references list with Groves equation numbers).
  - [x] Task 5.2. Create `pose-mechanisation.adoc` by moving the strapdown part out of `pose-estimators.adoc`:
    `LocalPoseProcessor` equations (`a_n = C_b^n f_b + [0 0 g]`, trapezoidal integration, initial heading and
    velocity, local NED frame, ECEF frame getters), data flow, parameters, drift without a filter and the exact
    integration result for ideal data. Leave in `pose-estimators.adoc` the estimator usage and a link to the new page.
  - Done: `complementary-attitude`, `kalman-attitude` (ASCII flow replaced by a Mermaid diagram), `pose-error-state-filter`
    and `stationarity-zero-updates` gained inputs/outputs tables, the missing parameter rows, where settings are set
    and the conventions link; created `pose-mechanisation.adoc` and reduced `pose-estimators.adoc` to estimator usage
    (anchors `#accuracy`, `#limits`, `#drift-bounding`, `#fusion` kept). No tests or coverage (documentation only); no license headers (no source files); Antora build without warnings, 21 Mermaid diagrams pass, identifier check 324 names, 0 unresolved (run once for the group).
    For Task 14.1: optional retargets to `pose-mechanisation.adoc` in `simulation-tests.adoc:221`,
    `architecture.adoc:106`, `conventions.adoc:78`. KDoc follow-ups for Group 3: `gyroscopeNoisePsd` unit
    (`KalmanAbsoluteAttitudeProcessor.kt:164`), `LocalPoseProcessor.kt:79` (5.46 → 5.53), `:237` (section 2.2 → 2.5),
    `:729` ("weakly observable").

### Group 3 — KDoc and Dokka (Parallelizable: yes)

One task per package tree, files are disjoint. Each task runs the `iru-android-dokka` rules: complete KDoc (summary,
`@param`, `@property`, `@return`, `@throws`, enum entries, companion members), behaviour explained rather than named,
and an `@see` to the Antora page (for example `@see` "Complementary attitude filter" page). No code behaviour changes.

- [x] Task 6. KDoc for `processors` _(android)_ — KDoc comments only in the 37 files of `processors/**`, no tests
  changed; validated for the group: full `:lib` unit suite passes (7,907 tests, 8 ignored), module coverage unchanged at 99.21% line / 94.46% branch, no new Lint issue (1 pre-existing `ObsoleteSdkInt`), license headers compliant, `dokkaGenerate` without warnings, comment-stripped diff identical to `HEAD`.
  - [x] Task 6.1. Run an audit of public declarations without KDoc in `processors/**` (use `iru-android-dokka`
    on the scope) and list them per file. — done: 475 non-private declarations audited, 4 formal gaps
    (`BaseLevelingProcessor.getGravity` and `BaseGeomagneticAttitudeProcessor.getGravity` without `@param result`,
    `GeomagneticAttitudeProcessor` constructor parameter, `KalmanAccelerometerCorrector.restrictHeadingCorrection`
    behind an orphan block), 0 remain.
  - [x] Task 6.2. Document `processors/attitude/**`, `processors/attitude/kalman/**`, `processors/filters/**`,
    `processors/correction/**`, linking to `leveling.adoc`, `gyroscope-integration.adoc`, `complementary-attitude.adoc`,
    `kalman-attitude.adoc`. — done (32 files; listed KDoc errors fixed).
  - [x] Task 6.3. Document `processors/pose/**` and `processors/pose/zupt/**`, linking to `pose-mechanisation.adoc`,
    `pose-error-state-filter.adoc`, `stationarity-zero-updates.adoc`; include units and frames of every property.
    — done (5 files; Groves references of `LocalPoseProcessor` fixed).
- [x] Task 7. KDoc for `collectors`, `estimators` and the root package _(android)_ — KDoc completed in 91 files (74 `collectors/**`, 9 `estimators/**`, 8 root; comments only, no tests); validated for the group: full `:lib` unit suite passes (7,907 tests, 8 ignored), module coverage unchanged at 99.21% line / 94.46% branch, no new Lint issue (1 pre-existing `ObsoleteSdkInt`), license headers compliant, `dokkaGenerate` without warnings, comment-stripped diff identical to `HEAD`.
  - [x] Task 7.1. Document `collectors/**` (synced collectors, measurements, converters, interpolators), linking to
    `sensor-collectors.adoc` and `conventions.adoc`.
  - [x] Task 7.2. Document `estimators/**` and the root helpers (`ENUtoNEDConverter`, `GravityHelper`,
    `QuaternionHelper`, `DisplayOrientationHelper`, location and sensor-availability services), linking to
    `attitude-estimators.adoc`, `pose-estimators.adoc`, `conventions.adoc`.
- [x] Task 8. KDoc for `calibration` _(android)_ — KDoc completed in the 61 files of `calibration/**` (comments only, no tests); validated for the group: full `:lib` unit suite passes (7,907 tests, 8 ignored), module coverage unchanged at 99.21% line / 94.46% branch, no new Lint issue (1 pre-existing `ObsoleteSdkInt`), license headers compliant, `dokkaGenerate` without warnings, comment-stripped diff identical to `HEAD`.
  - [x] Task 8.1. Document the calibrators, `CalibrationResult`, `CalibratorErrorReason`, `BackgroundSolvingCalibrator`,
    `CalibrationSolveDispatcher` and `calibration/builder/**` (the largest gaps), linking to `calibrators.adoc` and
    `calibration.adoc`.
  - [x] Task 8.2. Document `calibration/intervals/**` and `calibration/noise/**`, linking to
    `static-interval-detection.adoc` and `noise-estimation.adoc`.
- [x] Task 9. Dokka package and module descriptions _(untagged)_ — `lib/module.md` only (no tests, no coverage); all 18 packages of `lib/src/main` have a section, `dokkaGenerate` passes without warnings.
  - [x] Task 9.1. Extend `lib/module.md` with the packages that lack text (`calibration.intervals`,
    `calibration.intervals.measurements`, `calibration.builder`, `processors.filters`, any other the audit finds),
    each stating what the package does and linking to its explanation page. — added `collectors.interpolators`,
    `processors.filters`, `calibration.builder`, `calibration.intervals`, `calibration.intervals.measurements`; every
    section now names its documentation page.
  - [x] Task 9.2. Refresh the existing package texts that still describe removed classes; check
    `includes.from("module.md")` in `lib/build.gradle.kts` still resolves. — no section named a removed class; the root
    package, `processors.attitude`, `estimators.attitude` and `calibration` texts were extended with the classes they
    omitted (root helpers, Kalman processor and estimator, calibrators); the include resolves.
- [x] Task 10. Verify KDoc completeness — 0 undocumented public declarations, compile successful.
  - [x] Task 10.1. Run `/iru-android-dokka` over `lib/src/main` and confirm no public class, property or method is
    reported undocumented; run it through the `iru-gate-runner` agent so the report does not fill the main context.
    — 1,231 public/protected declarations audited: 5 gaps found (4 public companion objects without KDoc, 1 missing
    type-parameter tag) and fixed, 0 remain; one unresolved KDoc link fixed. Follow-up: the `@see` page references use
    three text variants (189/86/42 occurrences), rendered verbatim by Dokka without warnings; not normalised.
  - [x] Task 10.2. Run `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin` to confirm comments broke nothing
    (delegate to `iru-gate-runner`). — BUILD SUCCESSFUL, 0 Kotlin compiler warnings.

### Group 4 — Performance, user pages, migration, project files (Parallelizable: no — Tasks 12 and 13 edit `index.adoc` or `reference.adoc` together with Task 11's links, and Task 14 edits `nav.adoc` for all new pages)

- [x] Task 11. Add `docs/modules/ROOT/pages/performance-and-limits.adoc` _(untagged, documentation)_ — created `performance-and-limits.adoc` (attitude, 6DoF, calibration, device summary); every figure copied from and cited by its page or test, device figures stated as "not measured on a device". No tests or coverage (documentation only); build validated in Task 14.2.
  - Attitude: noise and lag versus the Android rotation vector from the simulation scenarios (50/200/500 Hz) and from
    `AttitudeActivity`'s on-screen angle (a distance to Android, not an error); say what it measures and what it does
    not.
  - 6DoF: drift at rest, move-and-stop, per-attitude-source figures, and each known limit from `CLAUDE.md` (complementary
    source error, drift only corrected at rest, constant velocity undetectable, slow move detected as rest, tremor
    limit, heading not observable, gyroscope-bias state meaning, defaults being unvalidated orders of magnitude), each
    with its `@Ignore`d test or page reference.
  - Calibration: simulation benefit (about 5.9° to 0.7°, rest drift to about a third, 0.7 to 0.8° remaining) and the
    explicit statement that the device benefit is not measured, with the rule of `calibration-experiment.adoc`.
  - Every number is copied from a page or test and cited by it; where a figure is unavailable the page says
    "not measured on a device".
- [x] Task 12. Rewrite the user pages for the estimators that remain — `attitude-estimators.adoc` rewritten (decision diagram, table with algorithm links, one snippet per estimator), `pose-estimators.adoc` (links to the algorithm, performance and migration pages; new "Supplying a calibration" section), `calibration.adoc` and `calibration-application.adoc` reduced to usage and lifecycle (correction equations moved to `calibrators.adoc#correction`, threshold and `S = σ² τ` detail linked to `static-interval-detection.adoc` and `noise-estimation.adoc`; usage snippet added). Every snippet was compiled against the current API in a temporary test source file (`:lib:compileDebugUnitTestKotlin` successful; file deleted). No tests or coverage (documentation only).
  - [x] Task 12.1. `attitude-estimators.adoc`: how to choose among relative gyroscope, leveling, geomagnetic,
    complementary and Kalman estimators, with usage snippets that compile against the current API (check each
    against the class), and links to the algorithm pages.
  - [x] Task 12.2. `pose-estimators.adoc`: `LocalPoseEstimator` usage, attitude source choice, filter on by default,
    how to supply a `CalibrationResult`, links to `pose-mechanisation.adoc` and `performance-and-limits.adoc`.
  - [x] Task 12.3. `calibration.adoc` and `calibration-application.adoc`: usage and lifecycle only; move equations
    to `calibrators.adoc`, `noise-estimation.adoc`, `static-interval-detection.adoc` and link them.
- [x] Task 13. Migration notes, README and CHANGELOG _(untagged)_ — created `migration.adoc` (attitude, pose, zero-velocity, collectors/helpers/numerical, behaviour changes, sample app; built from `git log --diff-filter=D` and the changelog, every replacement checked to exist); the "was removed" notes of `kalman-attitude.adoc`, `stationarity-zero-updates.adoc` and `attitude-estimators.adoc` now point to it without naming removed classes; `CHANGELOG.md` `[Unreleased]` reconciled (history kept, entries marked "removed in #N", documentation entry for #21, pointer to the migration page); `README.md` lists the four sample screens, the experimental status with measured limits and links to conventions, performance and migration (badges and installation unchanged). No tests or coverage (documentation only).
  - [x] Task 13.1. Add a "Migration" section (new page `migration.adoc`) with a table of removed classes and
    replacements: the fused, leveled-relative and double-fused attitude processors and estimators →
    `ComplementaryAttitudeProcessor` / `ComplementaryAttitudeEstimator`; `EcefAbsolutePoseEstimator`,
    `RelativePoseEstimator` and the ECEF and relative pose families → `LocalPoseEstimator` (#16); `ZuptSettings`,
    `ZuptProcessorType`, `ZuptProcessorBuilder` and the five processors → `PoseFilterSettings` /
    `StationarityDetector` (#17); the old `Zupt*` estimator property → `LocalPoseEstimator` filter settings;
    `minimumUnreliableDurationSeconds`; the removed sample activities. Build the table from `git log --diff-filter=D`
    and the `Removed` entries of `CHANGELOG.md`, and check every replacement exists.
  - [x] Task 13.2. `CHANGELOG.md`: reconcile `[Unreleased]` so `Added` no longer presents removed classes as current
    (keep the history, mark with "removed in #16" or merge the entries), add the documentation entry for this issue and
    a pointer to the migration page.
  - [x] Task 13.3. `README.md`: list the four sample screens, the experimental status with the measured limits and
    links to `conventions`, `performance-and-limits` and `migration`; keep the badges and installation text unchanged.
- [x] Task 14. Navigation, regenerate API docs, build the site — `nav.adoc` (grouped by attitude, pose, calibration; all nine new pages), `reference.adoc` (table of the 18 packages with their pages), `index.adoc` and `architecture.adoc` (xref retarget) updated. `:lib:dokkaGenerate` successful, 0 warnings (up to date: no Kotlin or `module.md` change in this group), all 18 packages carry their description. Antora 3.2.2 build: exit 0, 0 warnings; Pagefind index built; 22 Mermaid diagrams pass static, parse and render checks; `test:nav` 42/42; `test:nav:site` 34 pages, no dead ends or broken nav links; 0 broken in-page fragment links. Identifier check: 315 names outside `migration.adoc`, 0 unresolved, no removed class named; in `migration.adoc` the 69 unresolved names are the removed classes of its "Removed" columns. Task 14.3: only comments and docs changed in this issue, no Kotlin file changed in this group, so lint and tests were not re-run. Task 14.4: license check skipped (no new source file); `/iru-check-security` unscoped: 0 new findings, the same 15 pre-existing unaudited entries under `.claude/skills/**` (baseline unchanged, nothing labelled).
  - [x] Task 14.1. Update `docs/modules/ROOT/nav.adoc`, `reference.adoc` (package table for every package, no removed
    class) and `index.adoc` with the new pages (`conventions`, `leveling`, `gyroscope-integration`,
    `noise-estimation`, `static-interval-detection`, `calibrators`, `pose-mechanisation`, `performance-and-limits`,
    `migration`); regenerate Dokka (`./gradlew :lib:dokkaGenerate`, task name checked in `lib/build.gradle.kts`) and
    confirm the output has every package description.
  - [x] Task 14.2. Build the site with `/iru-build-docs` (`npm run build` in `docs/`), then run
    `npm run validate:mermaid`, `npm run test:nav` and `npm run test:nav:site`; fix every Antora warning (broken
    xrefs, unknown attributes, MathJax or Mermaid errors) until the build is clean. Re-run the class-name check of
    Task 1.3 on the final pages.
  - [x] Task 14.3. Run `./gradlew :lib:lintDebug` and the touched-test selector through `iru-gate-runner` only if a
    Kotlin file changed beyond comments; otherwise record that only comments and docs changed.
  - [x] Task 14.4. No new source files are added, so the license check is not needed. Run `/iru-check-security`
    before the PR; the working tree has an untracked `.secrets.baseline` that it maintains.
