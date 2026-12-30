# Implementation plan: simulate outdoor fixes and an indoor and outdoor walk

## Task summary

Extend the simulation fixture so that the other sub-issues of epic #88 can be measured: a source of position fixes
that behaves like a satellite receiver (correlated plus white error, a reported accuracy that can be wrong, no signal
indoors, a degraded zone), one walk that goes from indoors to outdoors and back, a second outdoor-only walk, and tests
that record the baseline of the current library on both. **Test code and documentation only: no production code, no
new dependency.**

Source: GitHub issue #112
Base branch: develop

Choices made (challenge any of them at review):

- **`rangeUpdateMode` is `BOTH` in the runs, not `RANGES`.** With `RANGES` the built-in updater ignores every position
  fix (`LocalPoseProcessor`, `rangeUpdateMode == RANGES`), also outdoors, and the setting is fixed when the processor is
  built. Only ranges are submitted indoors, so `BOTH` behaves as `RANGES` there, as the issue asks, and still applies
  the outdoor fixes.
- **The gap is part of the default walk** (60 s, centred in the outdoor loop); the baseline also runs without it.
  **The offset is 0 by default**; 1, 3 and 5 m are options.
- **No technology names** in code (`outdoor`, `indoor`, `fix`, `range`), following the rules of the epic.
- **Defaults are guesses** (3 m correlated, 30 s correlation time, 1 m white, 10 m zone): there is no measurement, and
  no reference has been verified, so the KDoc says they are guesses.
- **The handover metric of #117 is not added here**; this issue only records RMS errors.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Tests of the simulator check, over 1000 runs, the standard deviation of the error to 5 % and its autocorrelation at one correlation time (1/e to 10 %); with the white part at 0 and factor 1 the output equals that of the current simulator for the same seed." | Task 1 |
| 2 | "A test checks that no fix is produced inside the building, and that fixes of the degraded zone have the configured ratio between real error and reported accuracy." | Task 1, Task 3 |
| 3 | "A test checks the offset between systems (the mean difference between the fixes of the two systems equals the configured offset and rotation) and that no measurement of any source falls inside the gap." | Task 3 |
| 4 | "A test checks that the errors of two sources with the default seeds are uncorrelated (correlation coefficient below 0.1 in magnitude over 1000 runs)." | Task 3 |
| 5 | "Both walks run at 50, 200 and 500 Hz with seeds 1 to 10, with the true and the Kalman attitude, known alignment and `rangeUpdateMode` `RANGES` indoors, and a test asserts the baseline they give with the current library and default settings: the horizontal RMS error of each source alone and of the fused position, indoors, outdoors and in the 10 s after each transition. These figures are the reference for #115 and #117." | Task 4 |
| 6 | "`docs/modules/ROOT/pages/simulation-tests.adoc` describes the new settings and the scenario, with the source of each default." | Task 5 |
| 7 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 6 |

## Current code state

All paths below are under `lib/src/test/java/com/irurueta/android/navigation/inertial/simulation/`.

- `PositionFixSimulator.kt`: `SyntheticFixSettings` (period 3 s, horizontal 4 m, vertical 2 m, correlation 0,
  latency 0.5 s) and `PositionFixSimulator.synthetic(trajectory, floorPlan, settings, seed)`: one `java.util.Random`,
  three gaussians per fix (x, y, height), Gauss-Markov step `RttRangeSimulator.gaussMarkovStep`, constant covariance.
  No white part on top, no reported-accuracy factor, no availability, no offset. `fromRanges` solves fixes from ranges.
- `RttRangeSimulator.kt`: ranges to every access point within 40 m, no walls; `streamSeed(seed, id, stream)` mixes
  seeds; `reportedStdFactor` is "reported = real x factor".
- `WalkingTrajectory.kt`: `Straight`, `Turn`, `Stop`, `Climb`; `truthAt(t)`, `durationSeconds`, `pathLengthMeters`.
- `FloorPlan.kt`: `MapFrame` (map = ENU in `FloorPlans.office()`, 20 m x 15 m, 5 access points).
- `scenarios/WalkingWifiScenario.kt`: the standard indoor walk (about 60 s). Not changed.
- `scenarios/ExternalRunFixture.kt`: `fixOf`, `rangeOf`, `sourceIdOf`, `EPOCH_SECONDS`. Its `execute` takes
  `HeadingAidingFixture.Streams`, which is tied to `WalkingWifiScenario` (stop search, 40 fix seeds), so a small runner
  of its own is needed.
- `AttitudeRunner.kalmanAbsolute(KalmanAbsoluteAttitudeProcessor(useMagnetometer = true))`,
  `ENUtoNEDConverter` and `SimulatedSample.toSyncedAccelerometerGyroscope()` give the processor inputs
  (see `scenarios/HeadingAidingFixture.kt`, `Streams.init` / `attitudes`).
- `MapGeoReference` and `GeodeticMapConverter` (main code, #111) exist.
- Position fixes closer than `minPositionFixIntervalSeconds` (2.5 s) are skipped, so most 1 s fixes will not be
  applied in the baseline. That is intended: #115 measures against it.

## Implementation steps

### Group 1 (Parallelizable: yes)

- [x] **Task 1. Extend the synthetic fixes** _(android)_ — implemented in `FixAvailability.kt` and `PositionFixSimulator.kt`, tests added in `PositionFixSimulatorTest.kt` (32 tests passing; test code only, coverage not applicable; no new Lint issues).
  - [x] Task 1.1. New `FixAvailability.kt`: `fun interface FixAvailability { fun conditionAt(timeSeconds: Double,
    truePositionMap: DoubleArray): FixCondition }` with `FixCondition(available, errorFactor = 1.0,
    reportedAccuracyFactor = 1.0)` and `FixAvailability.ALWAYS`; `class MapOffset(xMeters, yMeters, rotationRad)` with
    `NONE` and `apply(position)`: `p' = Rz(rotation) p + (x, y)`, rotation about the map origin (an error of origin and
    bearing of the geo-reference), height unchanged. Validate that every value is finite and factors are positive.
  - [x] Task 1.2. `SyntheticFixSettings`: add, at the end and with defaults that change nothing,
    `horizontalWhiteStdMeters = 0.0`, `verticalWhiteStdMeters = 0.0`, `reportedStdFactor = 1.0`
    (reported = real x factor, as `RttErrorModel`). Add the preset
    `SyntheticFixSettings.outdoor()`: period 1 s, horizontal 3 m, vertical 4.5 m, correlation 30 s, white 1 m / 1.5 m,
    latency 0.5 s. KDoc marks each figure as a guess.
  - [x] Task 1.3. `synthetic(...)`: add `availability = FixAvailability.ALWAYS` and `offset = MapOffset.NONE`.
    - error = `errorFactor x (gaussMarkov + white)`; position = `offset.apply(truth) + error`;
      `truePositionMap` stays the true position.
    - reported variance per axis = `(σ_gm² + σ_w²) x (reportedStdFactor x reportedAccuracyFactor)²`.
    - The white part draws from a second generator, `Random(RttRangeSimulator.streamSeed(seed, "white", 1))`, so the
      existing sequence is untouched.
    - Draw both processes for every epoch, also the unavailable ones, so availability does not change the other fixes.
    - Update the object KDoc.
  - [x] Task 1.4. Tests in `PositionFixSimulatorTest.kt`: validation of the new values; with white 0, factor 1 and the
    new defaults the output is bit-equal to figures recorded from the current code for a fixed seed (record them before
    changing it); over 1000 seeds, per-axis standard deviation within 5 % of `sqrt(σ_gm² + σ_w²)`; autocorrelation at
    one correlation time `1/e` within 10 % with white 0 (pool several independent epoch pairs per seed), and
    `σ_gm² / (σ_gm² + σ_w²) / e` with white; reported covariance with factor != 1; availability (none emitted when
    unavailable, other fixes unchanged, rms error / reported std of a degraded condition equal to
    `errorFactor / (reportedStdFactor x reportedAccuracyFactor)`); offset and rotation exact with zero error.
- [x] **Task 2. Trajectories, building and geo-reference** _(android)_ — implemented in `scenarios/IndoorOutdoorWalk.kt` and `IndoorOutdoorWalkTest.kt`, 7 tests passing (test code only, coverage not applicable; no new Lint issues).
  - [x] Task 2.1. New `scenarios/IndoorOutdoorWalk.kt` (geometry only, turn radius 2 m, start (10, 2) heading east,
    building = `FloorPlans.office()` rectangle, door at (20, 6) on the east wall):
    - indoors out (about 42.6 m): S6, L, S7, L, S5, L, S3, L, S9 to the door;
    - outdoor loop (about 167 m, 119 s): S12, L, S10, R, S40, R, S24, R, S40, R, S10, L, S12 back to the door;
    - indoors back (about 42.6 m): S9, R, S3, R, S5, R, S7, R, S6 to (10, 2).
  - [x] Task 2.2. Same file: `outdoorTrajectory()`, a second walk outdoors only, starting at (35, -5): two laps of a
    40 m x 20 m rounded rectangle (about 233 m, 167 s), never within 10 m of the door.
  - [x] Task 2.3. Same file: `isIndoors(positionMap)`, `doorDistance(positionMap)`, and a `MapGeoReference` at an
    arbitrary latitude and longitude whose `trueNorthYawRad` is π/2 (map x east), matching the known alignment.
  - [x] Task 2.4. New `scenarios/IndoorOutdoorWalkTest.kt`: end points (10, 2); exit near 31 s and entry near 150 s
    with exactly two indoor/outdoor changes; indoor parts stay inside the walls; loop crosses them only at the door;
    the outdoor walk is never indoors nor near the door; with `GeodeticMapConverter`, 10 m along map x is 10 m east.

### Group 2 (Parallelizable: yes)

- [x] **Task 3. Scenario streams** _(android)_ (needs Tasks 1 and 2) — implemented in `scenarios/IndoorOutdoorScenario.kt` and `IndoorOutdoorScenarioTest.kt`, 9 tests passing, about 26 s (test code only, coverage not applicable; no new Lint issues).
  - [x] Task 3.1. New `scenarios/IndoorOutdoorScenario.kt`: `standard(rateHz, seed = 1, options = Options())` with
    `Options(offset = MapOffset.NONE, gapSeconds = 60.0, degradedRadiusMeters = 10.0, degradedErrorFactor = 3.0,
    degradedReportedAccuracyFactor = 1.5)`; and `outdoor(rateHz, seed = 1)`. KDoc states the source of each default
    (the issue's starting guesses).
    - Samples: `SensorStreamSimulator.simulate(..., TYPICAL_PHONE, seed = seed)`.
    - Ranges: `RttRangeSimulator.simulate` over the whole walk, then keep those measured indoors and outside the gap.
    - Indoor fixes "alone": `PositionFixSimulator.fromRanges` of those ranges (never submitted).
    - Outdoor fixes: `synthetic(..., SyntheticFixSettings.outdoor(), seed, availability, offset)`: unavailable
      indoors and in the gap, degraded outdoors within the radius of the door.
    - Gap: `[tExit + (tEntry - tExit - gap) / 2, + gap]`, applied to every source.
    - Seeds: each source takes its seed from `streamSeed(seed, "<source>", n)`, never `seed + k`; ranges and samples
      keep their own existing mixing.
    - `Data` exposes `exitSeconds`, `entrySeconds`, gap bounds, the trajectory, plan, geo-reference and streams.
  - [x] Task 3.2. New `scenarios/IndoorOutdoorScenarioTest.kt`: no outdoor fix indoors and no range outdoors; nothing
    of any source inside the gap (gap 60 and 0); degraded fixes over many seeds have rms error / reported accuracy
    equal to 3 / 1.5; offsets 0, 1, 3, 5 m with and without a rotation (2°): the mean of outdoor fix minus
    synthetic fix of the indoor frame (same walk, no offset) equals `Rz p + t - p`, exact with zero error and within
    tolerance over seeds; errors of each pair of sources (outdoor correlated, outdoor white, range noise, sample noise)
    over seeds 1 to 1000 have `|r| < 0.1`.

### Group 3 (Parallelizable: yes)

- [x] **Task 4. Run both walks and assert the baseline** _(android)_ (needs Task 3)
  - [x] Task 4.1. New `scenarios/HandoverRunFixture.kt`: feeds a new `LocalPoseProcessor`
    (`PoseFilterSettings(rangeUpdateMode = RangeUpdateMode.BOTH)`, everything else default,
    `ExternalMeasurementSettings()`, `HeadingAidingSettings(alignmentKnown = true)`, known map alignment) with the
    samples, attitude (true or Kalman) and measurements at their delivery times, reusing `ExternalRunFixture.fixOf` and
    `rangeOf`; different `sourceId`s for fixes and ranges. It accumulates the horizontal squared error per phase:
    indoors, outdoors, 10 s after exit, 10 s after entry, gap, 10 s after the gap. The sources alone are the errors of
    their own fixes per phase (range fixes indoors, outdoor fixes outdoors); a phase with no fix is reported as none.
  - [x] Task 4.2. New `scenarios/IndoorOutdoorBaselineScenariosTest.kt`: seeds 1 to 10, pooled per case:
    - indoor/outdoor walk and outdoor walk, 50 / 200 / 500 Hz, true and Kalman attitude, default options;
    - indoor/outdoor walk at 200 Hz, both attitudes: offsets 1, 3, 5 m, and no gap.

    Measure first, print a table, then assert every figure (each source alone and fused, each phase) within 5 % or
    0.05 m, plus no filter fault and no measurement dropped or stale. Where the fused error is worse than the source
    alone, record the figure as it is and say so in the KDoc: fixing it belongs to #115 and #117.
  - [x] Task 4.3. Keep the class fast enough for PR CI (no nightly job): run seeds in parallel if the existing tests
    offer the pattern, and record the added wall-clock time.
  - Verification: run `--tests '*IndoorOutdoor*' --tests '*PositionFixSimulatorTest'` through `iru-gate-runner`.

### Group 4 (Parallelizable: yes)

- [x] **Task 5. Documentation** (needs Task 4)
  - [x] Task 5.1. `docs/modules/ROOT/pages/simulation-tests.adoc`: new settings in "Synthetic fixes", a new scenario
    section (geometry, availability, gap, offset, seeds, geo-reference), a table of defaults with the source of each
    ("guess of #112"), the baseline figures, the known limits (no walls, no multipath model, correlated error is one
    Gauss-Markov process, `BOTH` instead of `RANGES`), and the catalogue entries.
  - [x] Task 5.2. `CLAUDE.md`: extend "Testing" with the new scenarios and add to "Known state" the measured baseline
    and limits.

### Group 5 (Parallelizable: yes)

- [x] **Task 6. Final verification** (needs Tasks 1 to 5)
  - [x] Task 6.1. `./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` (JDK 21) pass, through
    `iru-gate-runner`.
  - [x] Task 6.2. `git diff develop -- gradle/libs.versions.toml lib/src/main` is empty; new files carry the license
    header.

  Result: 9,387 tests, 0 failures, 71 skipped; Android Lint 0 issues; diff of `gradle/libs.versions.toml` and `lib/src/main` against `develop` empty.
