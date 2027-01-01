# Implementation plan: adapter from Android locations to global position fixes

## Task summary

Turn an `android.location.Location` into a global position fix with a correct covariance, without allocating per
location, and add a convenience call on `LocalPoseEstimator` that takes the `Location`, a `sourceId` and a profile.
Verify on a device that `Location.getElapsedRealtimeNanos()` is on the clock of `SensorEvent.timestamp`.

Source: GitHub issue #116
Base branch: develop

Decisions taken (challenge them in review):

- **Place**: `collectors/converters/LocationPositionFixConverter.kt`, next to the other Android to library converters;
  nothing under `processors` sees an Android type.
- **The reusable result is `GlobalPositionFixMeasurement`** (no new value class). The converter returns a
  `LocationFixStatus` and leaves the result untouched unless the status is `USABLE`.
- **Estimator call** `submitLocationFix(location, sourceId = 0, profile = 0): LocationFixStatus`, a new name rather than
  an overload of `submitPositionFix`, which returns `Boolean`. A usable location that is not queued (no
  `externalSettings`, no sample yet, too far in the future) returns `NOT_QUEUED`.
- **No new setting.** The adapter is only used when called, so existing results cannot change.
- **Accuracy factor** is computed, `sqrt(-2 ln 0.32)` = 1.5096 (the issue's 1.510).
- **Rules the issue does not state**: a horizontal accuracy of zero or less is not usable (the fix would be invalid); a
  vertical accuracy of zero or less gives a horizontal-only fix; an elapsed realtime of zero or less is not usable.
  Only the values that go into the fix are checked for being finite.
- **Device check approved by the user on 31 December 2026**: run the lib test APK on the Pixel 7a connected over
  wireless debugging, grant it location permission, record only timestamps, phone model and Android version (no
  coordinates).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Unit tests cover: a location with altitude and vertical accuracy (fix with height), with altitude and no vertical accuracy, and with neither (horizontal-only in both); without horizontal accuracy, with non-finite values and marked as mock (not usable, each with its reason); and the factor 1.510 between accuracy and standard deviation per axis." | Task 1 |
| 2 | "A statistical test draws circular normal errors with a known sigma and checks that 68 % of them, to 1 %, fall inside the radius the adapter assumes." | Task 1.4 |
| 3 | "A test with a fake `Location` and the outdoor walk of #112 shows that fixes submitted through the convenience call give the same state as the same fixes submitted in global coordinates directly." | Task 4 |
| 4 | "A test shows no allocation per converted location." | Task 1.5 |
| 5 | "The KDoc quotes the documentation sentence on the accuracy; the Antora page has the result of the clock check, with the phone model and the Android version." | Task 1.2, Task 2, Task 5 |
| 6 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 6 |

## Current code state

Paths relative to `lib/src/main/java/com/irurueta/android/navigation/inertial` unless stated otherwise.

- `processors/external/GlobalPositionFixMeasurement.kt`: mutable, reusable fix. `setGeodetic(timestampNs, sourceId,
  latitudeRadians, longitudeRadians, covariance, heightMeters = NaN, covarianceAxes = NED)` copies the 3x3 matrix, a
  `NaN` height makes it horizontal-only, `setProfile` must follow it. `isValid()` needs a strictly positive diagonal
  (2x2 block when horizontal-only).
- `estimators/pose/LocalPoseEstimator.kt`: `submitGeodeticPositionFix` (line 1494) returns `false` without
  `externalSettings` and uses a `ThreadLocal` scratch fix (`globalFixScratch`, line 1104), then
  `poseProcessor.enqueue(fix)`.
- `LocationExtensions.kt` (`toNEDPosition`, height 0 when missing) and `LocationService.kt`: unchanged.
- `minSdk` 26: `isMock` exists from API 31, `isFromMockProvider` below.
- Tests: Robolectric is wired; `processors/external/AllocationTestSupport.kt` has `minAllocatedBytes` (skipped under
  JaCoCo, follow the existing skip); `estimators/pose/LocalPoseEstimatorGlobalPositionTest.kt` shows how to feed an
  estimator (`feed`, `measurement`); `simulation/scenarios/IndoorOutdoorScenario.outdoor(rateHz, seed)` is the outdoor
  walk of #112; `GlobalPositionFixScenariosTest` shows the map to geodetic conversion of fixes.
- Docs: `docs/modules/ROOT/pages/external-measurements.adoc` (the example near line 525 uses `sigma = accuracy`, to be
  replaced; time base near line 838), `gnss-accuracy.adoc`, "Known state" of `CLAUDE.md`.

Language: Kotlin, Android library. No UI. New code follows `CLAUDE.md`: member ordering, complete KDoc including private
members, license header, `releaseMocks()` in `@AfterClass` if a test creates mocks.

## Implementation steps

### Group 1 — Converter and clock check

Parallelizable: yes

- [x] **Task 1. Convert a `Location` into a global position fix** _(android)_ — implemented in
  `LocationFixStatus.kt`, `LocationPositionFixConverter.kt`, tests in `LocationPositionFixConverterTest.kt` (100%
  unit-test line and branch coverage of both), no new Lint issues, `lib/module.md` extended. The allocation test measures
  the public `convert` (no internal core needed); it is skipped under the JaCoCo agent, and passed once with it off.
  - [x] Task 1.1. Add `collectors/converters/LocationFixStatus.kt`: `USABLE`, `MOCK`, `NO_HORIZONTAL_ACCURACY`,
    `NON_FINITE_VALUE`, `INVALID_ACCURACY`, `INVALID_COORDINATES` (latitude or longitude out of range),
    `NO_TIMESTAMP`, `NOT_QUEUED` (only returned by the estimator). KDoc on every entry.
  - [x] Task 1.2. Add `collectors/converters/LocationPositionFixConverter.kt`, a class with a preallocated 3x3 `Matrix`
    (not thread safe):
    ```kotlin
    fun convert(
        location: Location,
        result: GlobalPositionFixMeasurement,
        sourceId: Int = 0,
        profile: Int = 0
    ): LocationFixStatus
    ```
    Latitude and longitude to radians; `timestampNs = location.elapsedRealtimeNanos`; NED covariance
    `diag(σh², σh², σv²)` with `σh = accuracy / sqrt(-2 ln 0.32)` and `σv = verticalAccuracyMeters`; height and `σv`
    only when `hasAltitude()` and `hasVerticalAccuracy()`, else height `NaN` and third variance 0. `isMock` from API 31,
    `isFromMockProvider` below. `require(profile >= 0)` before the result is modified. Companion constant
    `HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION`. The KDoc quotes `Location.getAccuracy` (API 1): "Returns the estimated
    horizontal accuracy radius in meters of this location at the 68th percentile confidence level. This means that there
    is a 68% chance that the true location of the device is within a distance of this uncertainty of the reported
    location.", derives the factor for a circular normal error, and states that the altitude is above the WGS84
    ellipsoid and which vertical sentence (API 26) applies.
  - [x] Task 1.3. Add `LocationPositionFixConverterTest` (Robolectric, real `Location` objects, `@Config(sdk = ...)`
    below and from 31 for the mock flag): the three height cases, every non-usable status with the result left
    untouched, the factor (1.510 to 1e-3), `sourceId`, profile, negative profile, reuse of one result.
  - [x] Task 1.4. In the same test, draw at least 200 000 circular normal errors with a fixed seed and known sigma and
    check that 68 % ± 1 % fall within `sigma * HORIZONTAL_ACCURACY_TO_STANDARD_DEVIATION`.
  - [x] Task 1.5. Allocation test with `minAllocatedBytes` over repeated `convert` calls after warm-up. If Robolectric's
    instrumentation of `Location` allocates by itself, measure a `private`/`internal` core that takes the values read
    from the location, and say so in the test KDoc and the known limits.
- [x] **Task 2. Check the location clock on a device** _(android)_ — `lib/src/androidTest/.../test/LocationClockTest.kt`,
  run on a device, no new Lint issues (instrumented test, no unit-test coverage).
  Result (1 January 2027, Pixel 7a, Android 17): **both are on the elapsed realtime clock; no correction is needed.**
  `elapsedRealtime - uptime` = 48683263 ms (about 13.5 h of sleep since boot), so the clocks are told apart (on the uptime
  clock the timestamps would be about 48683 s lower).
  Sensor (accelerometer) `timestamp` / `elapsedRealtimeNanos` at delivery / `uptimeMillis` / delay, ns unless stated:
  282928445295325 / 282928618394985 / 234245355 ms / 173099660; 282928462381383 / 282928618494920 / 234245355 ms /
  156113537; 282928599069850 / 282928619688036 / 234245357 ms / 20618186; 282928730880465 / 282928824422858 /
  234245561 ms / 93542393; 282928867211494 / 282929032887295 / 234245770 ms / 165675801.
  Fused `LocationManager` `Location.elapsedRealtimeNanos` / delivery / uptime / delay:
  282928433161668 / 282928442445970 / 234245179 ms / 9284302; 282958541063172 / 282958549889263 / 234275287 ms / 8826091;
  282988645335933 / 282988651484004 / 234305388 ms / 6148071; 283018756733408 / 283018766743459 / 234335504 ms / 10010051;
  283048865839258 / 283048880077499 / 234365617 ms / 14238241.
  So sensor delays 21 to 173 ms, location delays 6 to 14 ms, locations 30.1 s apart (requested 1 s; background
  request). The first run (foreground location permission only, 60 s) gave sensor events (delays 40 to 177 ms) and no
  location. How it was run: `:lib:assembleDebugAndroidTest`, `adb install -t`, `am instrument` limited to the class with
  `clockCheck=true` (not `connectedDebugAndroidTest`, which also collects device logcat); the test package was
  uninstalled afterwards. The test also grants `ACCESS_BACKGROUND_LOCATION`, as it has no visible activity. One phone,
  one run; the phone's position was not read or logged.
  - [x] Task 2.1. Add `lib/src/androidTest/.../test/LocationClockTest.kt`, skipped with `assumeTrue` unless the
    instrumentation argument `clockCheck=true` is given (so CI's emulator does not run it). It registers the
    accelerometer and requests location updates from `LocationManager` (fused provider, with a timeout), and logs for
    several events `SensorEvent.timestamp`, `Location.elapsedRealtimeNanos`, `SystemClock.elapsedRealtimeNanos()` and
    `SystemClock.uptimeMillis()` at delivery. No coordinates are logged. It asserts that both event timestamps are no
    later than the delivery time and within a few seconds of it.
  - [x] Task 2.2. Run it on the Pixel 7a (`~/Library/Android/sdk/platform-tools/adb`), granting location permission with
    `GrantPermissionRule`:
    `./gradlew :lib:connectedDebugAndroidTest -Pandroid.testInstrumentationRunnerArguments.class=...LocationClockTest -Pandroid.testInstrumentationRunnerArguments.clockCheck=true`.
    Record the figures, model and Android version, and the difference between `elapsedRealtime` and uptime: the check
    only tells the clocks apart if the phone has slept since boot. If the clocks differ, document the correction the
    caller must apply. If the phone is unreachable or gives no location, record "not verified on a device" and report it.

### Group 2 — Estimator call

Parallelizable: yes

- [x] **Task 3. `LocalPoseEstimator.submitLocationFix`** _(android)_ — implemented in `LocalPoseEstimator.kt`, tests added in
  `LocalPoseEstimatorGlobalPositionTest.kt` (20 pass; `submitLocationFix` 100% unit-test line coverage and 8 of 10
  branches, the 2 missed being unreachable `ThreadLocal` null fallbacks), `./gradlew test` passes (10284 tests, 80
  skipped), no new Lint issues (Detekt and ktlint are not wired).
  - [x] Task 3.1. Add `fun submitLocationFix(location: Location, sourceId: Int = 0, profile: Int = 0): LocationFixStatus`
    (`@JvmOverloads`) after `submitEcefPositionFix`, with a `ThreadLocal<LocationPositionFixConverter>` and the existing
    `globalFixScratch`. Without `externalSettings` it still reports why a location is not usable, else `NOT_QUEUED`;
    `enqueue` returning `false` gives `NOT_QUEUED`. KDoc: any thread, any provider, clock, result of Task 2.
  - [x] Task 3.2. Tests in `LocalPoseEstimatorGlobalPositionTest`: queued and processed with its `sourceId` and profile,
    horizontal-only, not usable (nothing queued), `NOT_QUEUED` cases, submission from another thread.

### Group 3 — Scenario, documentation and verification

Parallelizable: no — Task 5 records what Tasks 2 and 4 measure, and Task 6 checks the finished change.

- [x] **Task 4. Outdoor walk through the convenience call** _(android)_ — `LocationFixScenariosTest` added and passing
  (state difference exactly 0 at every sample, fixes applied); test-only task, no new Lint issues.
  - [x] Task 4.1. Add `simulation/scenarios/LocationFixScenariosTest` (Robolectric): the outdoor walk of
    `IndoorOutdoorScenario.outdoor` (200 Hz, seeds 1 to 3, to keep CI time low) on two estimators, one given fake
    `Location`s through `submitLocationFix`, the other the same values through `submitGeodeticPositionFix` (radians of
    the location's degrees, variances from its float accuracies). Compare position, velocity and covariance at every
    sample, difference exactly 0, and check that fixes were applied. Include locations without vertical accuracy.
- [x] **Task 5. Documentation** — Antora pages, `whats-new.adoc` and the "Known state" bullet of `CLAUDE.md` updated.
  - [x] Task 5.1. `external-measurements.adoc`: a section on Android locations (rules per case, the factor and its
    derivation, statuses, known limits), replace the hand-written conversion in the example with `submitLocationFix`,
    and add the clock check result with phone model and Android version under "Time base and latency". Link from
    `gnss-accuracy.adoc`.
  - [x] Task 5.2.
    Add a bullet to "Known state" of `CLAUDE.md` with the measured figures and limits (the radius
    interpretation assumes a circular normal error; #113 measured 0.93 and 0.60 of the locations within it on one phone),
    and a line in `whats-new.adoc` if it lists unreleased changes.
- [x] **Task 6. Verification** _(android)_ — `:lib:testDebugUnitTest` 9525 tests, 0 failed, 80 skipped;
  `:lib:lintDebug` 0 issues; `:lib:dokkaGenerate` passed; `gradle/` unchanged.
  - [x] Task 6.1. Run `:lib:testDebugUnitTest` and `:lib:lintDebug` through `iru-gate-runner` (Gradle on JDK 21), and
    check that `gradle/libs.versions.toml` is unchanged.
