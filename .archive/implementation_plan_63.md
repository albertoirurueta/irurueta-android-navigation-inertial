# Implementation plan: device validation and sample app screen for Wi-Fi and inertial fused location

## Task summary

Issue #63 is the last sub-issue of #55 (fuse Wi-Fi RTT location with inertial navigation). All evidence so far is simulation.
This plan builds, in the sample app and its docs, everything needed to measure fusion on a phone and to replay those runs in
unit tests: a fifth screen (floor plan, Wi-Fi-only and fused positions with uncertainty ellipses, heading, fusion health), a
recorder that also writes access points, RTT ranges and fixes (format of #56), a checkpoint ground-truth protocol with error
metrics, a replay harness, an instrumented smoke test, and the documentation (`wifi-fusion.adoc`, `sample-app.adoc`, UI pages).
`lib/` production code does not change (it must not depend on a Wi-Fi library); the app calls `WifiRttManager` directly.

Paths are relative to `app/src/main/java/com/irurueta/android/navigation/inertial` (`main/`),
`app/src/test/java/com/irurueta/android/navigation/inertial` (`test/`), `app/src/androidTest/java/com/irurueta/android/navigation/inertial`
(`androidTest/`) and `lib/src/test/java/com/irurueta/android/navigation/inertial/simulation` (`sim/`) unless stated otherwise.

Source: GitHub issue #63
Base branch: develop

Decisions made (user answers) and on the user's behalf:

- **Wi-Fi-only position (user).** An app-side weighted Gauss-Newton solver over RTT ranges and access point positions
  (`WifiPositionSolver`), no new dependency; it mirrors `sim/PositionFixSimulator`. The app feeds the estimator ranges
  (`submitRange`) and, optionally, the solver fixes (`submitPositionFix`), selectable on screen (`BOTH` double counts, so the
  default is ranges only, as the `rangeUpdateMode` default of #60 is `FIXES`: the screen sets the mode to match).
- **UI (user).** Compose Canvas for the floor plan, in the style of `SensorRecorderScreen` / `CalibrationExperimentScreen`;
  Robolectric-testable.
- **Device work (user).** The plan builds tooling and leaves "not measured" slots in the docs (as `calibration-experiment.adoc`
  does). Device runs, recordings and measured figures are a manual follow-up. Replay tests are `assumeTrue`-skipped without
  recordings (as `DeviceRecordingReplayTest`, `PedestrianRecordingReplayTest`). Acceptance criteria 1 and 2 can therefore only be
  met after the manual runs; the plan covers the harness and the round trip.
- **Floor plan file.** A small text format (UTF-8, `key=value` header, `AP,id,x,y,z[,sigma]` and `CHECKPOINT,id,x,y` lines in the
  map frame, metres) read from app storage or the app's assets; a sample file is bundled. No JSON dependency.
- **Recording format stays `format=1`.** New line types `ACCESS_POINT`, `RANGE`, `FIX`, as the fixture already defines. A
  checkpoint tap is a new `CHECKPOINT,timestampNs,id` line, added to the fixture reader/writer and to the app writer, so a run
  can be scored offline. The app writer and `sim/RecordingWriter` must stay byte-compatible (tested).
- **Metrics reuse.** Errors at checkpoints use the same definitions as `sim/Metrics` (horizontal RMS, 95th percentile, maximum);
  the app has its own small pure-Kotlin `CheckpointErrors` (the test fixture is not on the app classpath).
- **Permissions.** `NEARBY_WIFI_DEVICES` (API 33+, `neverForLocation`), `ACCESS_FINE_LOCATION` already declared (RTT up to API 32),
  `ACCESS_WIFI_STATE`, `CHANGE_WIFI_STATE` and the optional `android.hardware.wifi.rtt` feature. The screen shows a clear message
  when RTT is unsupported or the permission is denied and keeps working with recorded replay off.
- **Foreground ranging.** Ranging is requested by the foreground activity in a loop respecting `RangingRequest.getMaxPeers()`
  (chunks) and Android's background throttling; timestamps use `RangingResult.getRangingTimestampMillis()` converted to
  nanoseconds in the `elapsedRealtimeNanos` base (as #55 requires).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The documentation records measured device figures for Wi-Fi alone versus fused for each experiment, whatever they show." | Task 12 (results table with "not measured" slots and the procedure; figures are a manual follow-up), Task 9 |
| 2 | "At least one recording per experiment is replayable in a unit test." | Task 4, Task 10 (harness and round trip; recordings themselves are the manual follow-up) |
| 3 | derived: the recorder writes access points, ranges, fixes and checkpoints that `sim/RecordingReader` reads back to the same values | Task 4, Task 5 |
| 4 | derived: the fused location screen shows floor plan, access points, Wi-Fi-only and fused positions with ellipses, heading and fusion health | Task 6, Task 7, Task 8 |
| 5 | derived: checkpoint errors (RMS, 95 %, maximum, per source) are computed from taps and a surveyed path (tested with hand-computed cases) | Task 3, Task 9 |
| 6 | derived: a smoke test of the new screen exists in `app/src/androidTest` (compiled; not run here) | Task 11 |
| 7 | derived: `wifi-fusion.adoc`, `sample-app.adoc`, UI pages and nav document the screen, the format, the protocol, the experiments and the limits | Task 12, Task 13 |

## Current code state

- `main/MainActivity.kt` starts four screens from `res/layout/activity_main.xml`; `AndroidManifest.xml` declares each activity and only
  location and `HIGH_SAMPLING_RATE_SENSORS` permissions.
- `main/LocalPoseEstimatorActivity.kt` (1,434 lines) builds a `LocalPoseEstimator` (attitude source, calibration, `GLTextureView` scene) and
  shows rate, velocity, stationarity, position sigma, time since reset (`UncertaintyReadout.kt`, `SampleRateMeter.kt`, `RateLimiter.kt`,
  `UiThreadCoalescer.kt`). `SensorRecorderScreen.kt` / `SensorRecorderActivity.kt` / `SensorRecordingWriter.kt` (format 1, sensor lines only) /
  `SensorRecordingFiles.kt` record raw events; Compose screens use `CalibrationExperimentViewModel`.
- `lib/.../estimators/pose/LocalPoseEstimator.kt`: `submitPositionFix`, `submitRange`, `mapFrame`, `mapAlignment`, `getMapPosition`,
  `getMapVelocity`, `getMapHeading`, `getMapYawStandardDeviation`, `headingAidingState`, `externalMeasurementListener`
  (`OnExternalMeasurementProcessedListener`), counters (`rejectedFixCount`, `rejectedRangeCount`, `skippedFixCount`, `externalProcessedCount`,
  `externalDroppedCount`, `externalStaleCount`, `floorConstraintState`, `stepCount`), settings (`ExternalMeasurementSettings`,
  `HeadingAidingSettings`, `PedestrianSettings`, `PoseFilterSettings` with `rangeUpdateMode`, floor constraint). Types in
  `processors/external` (`MapFrame`, `MapAlignment`, `PositionFixMeasurement`, `RangeMeasurement`).
- `sim/RecordingWriter.kt`, `RecordingReader.kt`, `RecordingReplay.kt`, `WifiMeasurements.kt` (`RecordedRange`, fixes, access points),
  `FloorPlan.kt`, `Metrics.kt`, `PositionFixSimulator.kt`, `scenarios/WalkingWifiScenario.kt`, `DeviceRecordingReplayTest.kt`,
  `PedestrianRecordingReplayTest.kt` (recordings resolved from a system property, an environment variable or `lib/src/test/resources/recordings`).
- UI tree (Compose; new/changed/reused):
  - `MainActivity` (changed: sixth button `Fused location`)
  - `FusedLocationActivity` (new) › `FusedLocationScreen` (new; in: `FusedLocationUiState`; out: start/stop, reset, record, checkpoint tap, toggles)
    - › `FloorPlanCanvas` (new; in: plan, access points, positions with ellipses, heading, checkpoints; out: none)
    - › `FusionHealthPanel` (new; in: counters, innovations, ages; out: none)
    - › `CheckpointPanel` (new; in: next checkpoint, errors; out: tap)
    - › `VariantMetricsRow` (reused if it fits, else not used)
- Antora docs in `docs/`: `modules/ROOT/pages/sample-app.adoc`, `external-measurements.adoc`, `pedestrian-dead-reckoning.adoc`, `ui/screens/*.adoc`,
  `ui/navigation.adoc`, `nav.adoc`, `whats-new.adoc`; `CHANGELOG.md`. Precedent plans: `.archive/implementation_plan_56.md` (deferred the app writer to #63),
  `.archive/implementation_plan_62.md`.
- Project type: android-library with sample app (Gradle Kotlin DSL, Compose BOM 2026.12.00, Robolectric, MockK); tests that create MockK mocks release them in `@AfterClass` with `releaseMocks()`.
- Not measured on a device; nothing here can be run on a phone from this environment.

## Implementation steps

### Group 1: pure logic (Parallelizable: yes — independent new files and tests)

- [x] Task 1. Floor plan file format and `FusedFloorPlan` _(android)_ - implemented FusedFloorPlan.kt, FusedFloorPlanParser.kt, assets/floor_plan_sample.txt; FusedFloorPlanParserTest (14 tests pass); coverage not wired in app (not measured); no new lint issues.
  - [x] Task 1.1. `main/FusedFloorPlan.kt`: value class (map frame via `MapFrame`, access points `id`, `x`, `y`, `z`, optional sigma, checkpoints `id`, `x`, `y`)
  - [x] Task 1.2. `main/FusedFloorPlanParser.kt`: parse/serialise the text format of the summary, with line-numbered `IllegalArgumentException` on bad input; bundled sample at `app/src/main/assets/floor_plan_sample.txt`
  - [x] Task 1.3. `test/FusedFloorPlanParserTest.kt`: round trip, comments, duplicate ids, wrong column counts, units
- [x] Task 2. `WifiPositionSolver` _(android)_ - implemented WifiPositionSolver.kt; WifiPositionSolverTest (12 tests pass); coverage not wired in app (not measured); no new lint issues.
  - [x] Task 2.1. `main/WifiPositionSolver.kt`: weighted Gauss-Newton 2D/3D fix from ranges (`id`, distance, std) and located APs, with covariance `(JᵀWJ)⁻¹`, minimum 3 ranges, reusable buffers, divergence/geometry rejection
  - [x] Task 2.2. `test/WifiPositionSolverTest.kt`: exact ranges recover the position, noisy seeded ranges consistent with covariance, collinear/under-determined APs rejected
- [x] Task 3. Checkpoint errors _(android)_ - implemented CheckpointErrors.kt; CheckpointErrorsTest (7 tests pass); coverage not wired in app (not measured); no new lint issues.
  - [x] Task 3.1. `main/CheckpointErrors.kt`: per source (`WIFI`, `FUSED`) list of horizontal errors, RMS, 95th percentile, maximum, count; `add(source, estimate, truth)`
  - [x] Task 3.2. `test/CheckpointErrorsTest.kt`: hand-computed cases, empty set, percentile interpolation matching `sim/Metrics`

### Group 2: recording format (Parallelizable: no — Task 5 depends on the writer and fixture extended by Task 4)

- [x] Task 4. Recording of radio data and checkpoints _(android)_ - implemented; RecordingReader/Writer (CHECKPOINT line, RecordedCheckpoint), SensorRecordingWriter radio methods; tests in RecordingReaderTest and SensorRecordingWriterTest; app and lib simulation unit tests pass; coverage not wired (not measured); no new lint issues.
  - [x] Task 4.1. `sim/RecordingReader.kt` / `RecordingWriter.kt` / `WifiMeasurements.kt`: add a `CHECKPOINT,timestampNs,id` line (`RecordedCheckpoint`), keep `format=1`, reject decreasing timestamps; update their tests
  - [x] Task 4.2. `main/SensorRecordingWriter.kt`: `writeAccessPoint`, `writeRange`, `writeFix` (full covariance columns as the fixture defines) and `writeCheckpoint`, same number formatting as `sim/RecordingWriter`; update KDoc
  - [x] Task 4.3. `test/SensorRecordingWriterTest.kt`: output of the app writer equals the fixture writer's for the same events (golden string) and parses back with `RecordingReader` (copy of the reader format constants checked against the fixture in an `lib` test, since `app` cannot see `sim/`)
- [x] Task 5. Recorder screen records radio data _(android)_ - SensorRecordingFiles.resolve suffix + FUSED_SUFFIX, KDoc note on SensorRecorderActivity (behaviour unchanged); tests in SensorRecordingFilesTest; app and lib simulation unit tests pass; coverage not wired (not measured); no new lint issues.
  - [x] Task 5.1. `main/SensorRecorderScreen.kt` / `SensorRecorderActivity.kt`: unchanged behaviour by default; the fused screen (Task 7) owns the radio recording, using the same file naming (`SensorRecordingFiles.kt`)
  - [x] Task 5.2. `main/SensorRecordingFiles.kt`: file name suffix for fused runs, update `test/SensorRecorderScreenTest.kt` if affected

### Group 3: Android Wi-Fi RTT source (Parallelizable: yes — one new file, independent of Group 4)

- [x] Task 6. RTT ranging source _(android)_ — RttRangingSource.kt, RttPermissions.kt, manifest; tests RttRangingSourceTest, RttPermissionsTest (fakes in FakeRttRangingSource.kt); all pass, no new lint issues; coverage not measured with a tool
  - [x] Task 6.1. `main/RttRangingSource.kt`: interface `RttRangingSource` (`start`, `stop`, listener with `RttRange(id, distanceMeters, stdMeters, timestampNs)`) and `AndroidRttRangingSource` over `WifiRttManager` (`startRanging` in chunks of `getMaxPeers`, executor, availability broadcast, `getRangingTimestampMillis` to elapsed-realtime nanoseconds, status filtering, error counters); a fake source for tests
  - [x] Task 6.2. `AndroidManifest.xml`: permissions and `android.hardware.wifi.rtt` as optional feature; runtime-permission helper
  - [x] Task 6.3. `test/RttRangingSourceTest.kt`: chunking, timestamp conversion, failed results dropped, stop is idempotent (Robolectric with a fake manager)

### Group 4: screen (Parallelizable: no — Tasks 7 and 8 share the screen state and the activity)

- [x] Task 7. Fusion session and UI state _(android)_ - implemented FusedLocationSession.kt, FusedLocationUiState.kt, FusionEstimator.kt (interface, options, adapter and factory over LocalPoseEstimator); FusedLocationSessionTest (10 tests pass); group validated: 116 Fused/FloorPlanCanvas/MainActivity tests and 643 app tests pass, :app:lintDebug 0 issues, coverage not wired (not measured), license headers compliant, dokkaGenerate OK.
  - [x] Task 7.1. `main/FusedLocationSession.kt`: wires `LocalPoseEstimator` (map frame and alignment from the plan, `ExternalMeasurementSettings`, `HeadingAidingSettings`, `PedestrianSettings` and floor constraint toggles, magnetometer on/off), the RTT source, `WifiPositionSolver`, the recorder (Task 4) and `CheckpointErrors`; submits ranges (or fixes, per the mode) with their timestamps; updates `FusedLocationUiState` at a coalesced rate (`UiThreadCoalescer`)
  - [x] Task 7.2. `main/FusedLocationUiState.kt`: Wi-Fi-only position and covariance, fused position and covariance (`getMapPosition`, map covariance), heading and its sigma, `headingAidingState`, health counters (accepted/rejected/skipped/stale/dropped), last normalised innovations (from `externalMeasurementListener`), seconds since last measurement, output rate (`SampleRateMeter`), checkpoint errors
  - [x] Task 7.3. `test/FusedLocationSessionTest.kt`: with the fake RTT source and synthetic samples, ranges reach the estimator with the right timestamps and ids, mode switch does not double count, reset clears state, recording lines are written
- [x] Task 8. Screen and activity _(android)_ — implemented, tests added; group validated: 116 Fused/FloorPlanCanvas/MainActivity tests and 643 app tests pass, :app:lintDebug 0 issues, coverage not wired (not measured), license headers compliant, dokkaGenerate OK.
  - [x] Task 8.1. `main/FloorPlanCanvas.kt`: Compose Canvas; map to canvas transform with y flip option, access points, 95 % ellipses from 2×2 covariances (eigen decomposition), heading arrow, trail, checkpoints; states default, no plan, no signal, long trail — `FloorPlanCanvas.kt`; implemented; group validated: 116 Fused/FloorPlanCanvas/MainActivity tests and 643 app tests pass, :app:lintDebug 0 issues, coverage not wired (not measured), license headers compliant, dokkaGenerate OK.
  - [x] Task 8.2. `main/FusionHealthPanel.kt`, `main/CheckpointPanel.kt`: compact text readouts and the tap button; content descriptions — `FusionHealthPanel.kt`, `CheckpointPanel.kt`; implemented; group validated: 116 Fused/FloorPlanCanvas/MainActivity tests and 643 app tests pass, :app:lintDebug 0 issues, coverage not wired (not measured), license headers compliant, dokkaGenerate OK.
  - [x] Task 8.3. `main/FusedLocationScreen.kt`, `main/FusedLocationActivity.kt`: options (plan file, source ranges/fixes, magnetometer, floor constraint, PDR, calibration as in the pose screen), start/stop, record, reset, permission request; register in `AndroidManifest.xml` (locked orientation like the pose screen); `MainActivity.kt` and `activity_main.xml` get the sixth button — `FusedLocationScreen.kt`, `FusedLocationActivity.kt`, manifest, `MainActivity` and layout (fifth button: the launcher had four); group validated: 116 Fused/FloorPlanCanvas/MainActivity tests and 643 app tests pass, :app:lintDebug 0 issues, coverage not wired (not measured), license headers compliant, dokkaGenerate OK.
  - [x] Task 8.4. `test/FusedLocationScreenTest.kt` and `test/FusedLocationScreenshotTest.kt` (Robolectric Compose, light/dark, LTR/RTL, minimal/typical/many access points, screenshots under `.ui-screenshots/`); `test/FloorPlanCanvasTest.kt` for the transform and ellipse maths; update `test/MainActivityTest` if it exists — `FloorPlanCanvasTest`, `FusedLocationScreenTest`, `FusedLocationScreenshotTest` (40 screenshots), `FusedLocationFixtures`, `MainActivityTest` updated; group validated: 116 Fused/FloorPlanCanvas/MainActivity tests and 643 app tests pass, :app:lintDebug 0 issues, coverage not wired (not measured), license headers compliant, dokkaGenerate OK.
  - [x] Task 8.5. Run the app unit tests for the new classes by delegating to the `iru-gate-runner` agent (`iru-android-test` with selector `*Fused*`) — `*Fused*`, `FloorPlanCanvasTest`, `MainActivityTest` run directly by this task (all pass); gate-runner delegation left to the group validation.

### Group 5: replay and instrumented test (Parallelizable: yes — different source sets, no shared files)

- [x] Task 9. Checkpoint scoring on recordings _(android)_ - WifiDeviceRecordingReplayTest.kt (5 tests: 3 run, 2 skipped without recordings); lib coverage not measured (test code); no new lint issues.
  - [x] Task 9.1. `sim/scenarios/WifiDeviceRecordingReplayTest.kt`: replays a fused recording (IMU, ranges, fixes) through `LocalPoseProcessor` as `DeviceRecordingReplayTest` does, scores Wi-Fi alone (solver in the fixture) and fused at each `CHECKPOINT`, logs RMS/95 %/maximum with a `Logger`; `assumeTrue` when no recording
  - [x] Task 9.2. Same test, a synthetic recording from `WalkingWifiScenario.standard` written with `RecordingWriter` including checkpoints, so the harness is exercised on every run (round trip equals the simulation, within tolerance)
- [x] Task 10. One replay entry per experiment _(android)_ - experiment table in WifiDeviceRecordingReplayTest, recordings/README.md.
  - [x] Task 10.1. In the test of Task 9, a parametrised table of experiment names (`corridor`, `loop`, `stops`, `few_aps`, `magnetometer_on/off`, `floor_on/off`, `pdr_on/off`), each resolving `recordings/<name>.csv`, skipped without file; document the naming in `lib/src/test/resources/recordings/README.md`
- [x] Task 11. Instrumented smoke test _(android)_ - androidTest/FusedLocationSmokeTest.kt; compiled only (compileDebugAndroidTestKotlin OK), not run.
  - [x] Task 11.1. `androidTest/ScreensSmokeTest.kt` (or a new `FusedLocationSmokeTest.kt`): launch `FusedLocationActivity` with the bundled plan, assert the floor plan, health panel and checkpoint button exist and the screen survives start/stop without RTT support (compiled only; not run in this plan)

### Group 6: documentation (Parallelizable: no — pages cross-reference each other and the code of Groups 1 to 5)

- [x] Task 12. `wifi-fusion.adoc` and `sample-app.adoc`
  - [x] Task 12.1. `docs/modules/ROOT/pages/wifi-fusion.adoc` (new): how the pieces fit (diagram), floor plan format, recording format and checkpoint line, the ground-truth protocol (surveyed checkpoints, tap procedure, error equations), the experiment list and procedure, the results table (horizontal RMS, 95 %, output rate, latency, per configuration and device) with every cell `not measured`, and limits (RTT throttling, permission and hardware requirements, solver geometry, manual tap latency)
  - [x] Task 12.2. `sample-app.adoc`: the fifth screen, permissions, threading of RTT callbacks and the UI coalescer; link to `wifi-fusion.adoc`; `nav.adoc`, `index.adoc` and `reference.adoc` links
  - [x] Task 12.3. KDoc on every new public class and private member (project rule), `CHANGELOG.md` and `whats-new.adoc`
- [x] Task 13. User interface documentation (untagged): run `/iru-update-docs` to build the Fused location screen page and components under `docs/modules/ROOT/pages/ui/`, update `ui/navigation.adoc` and the launcher page, from the screenshots of Task 8.4
- [x] Task 14. Follow-up record (untagged): add to `wifi-fusion.adoc` and the PR description the manual follow-up: run each experiment on a Wi-Fi 6 and a Wi-Fi 7 phone, commit the recordings under `lib/src/test/resources/recordings`, fill the table, and update `CLAUDE.md` Known state with the measured figures
