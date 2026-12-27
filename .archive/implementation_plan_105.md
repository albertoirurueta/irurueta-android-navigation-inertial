# Implementation plan: prepare the Wi-Fi fusion device runs (#105)

## Task summary

Issue #105 asks for the device experiments of Wi-Fi and inertial fused location to be run and recorded. The runs need
a person with phones and Wi-Fi RTT access points, so, as chosen with the user, this work only **prepares** them: the
replay harness must accept and correctly score the recordings those runs will produce, and the documentation must say
exactly what to do. No figure is measured, the results table stays `not measured` and **the issue stays open** (the
pull request says `Refs #105`, never `Closes`).

Source: GitHub issue #105
Base branch: develop

Choices made: the app (`app/src/main`) and the library (`lib/src/main`) do not change, because inspection found the gaps
only in the replay test and the documentation.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The documentation records measured device figures for Wi-Fi alone versus fused for each experiment, whatever they show." | Task 3 (preparation only; met after the user's runs) |
| 2 | "At least one recording per experiment is replayable in a unit test." | Task 1 (harness only; met once the recordings are committed) |
| 3 | derived: A recording committed as `<name>.csv` or `<name>.csv.gz`, with an optional device suffix, is found, replayed and scored against its truth file. | Task 1 |
| 4 | derived: The replay of a named experiment uses the options of the screen, and fails when the recorded switches contradict the experiment name. | Task 1 |
| 5 | derived: A person can prepare the site, run every experiment, copy the files and fill the table from the documentation and a plan template that the app parses. | Task 2, Task 3 |

## Current code state

- `lib/src/test/java/com/irurueta/android/navigation/inertial/simulation/scenarios/WifiDeviceRecordingReplayTest.kt`
  - `findRecording(name)` looks up only `recordings/<name>.csv` (or `WIFI_FUSION_<NAME>`), although `read` supports
    `.gz`. A 2 minute recording is about 8 MB uncompressed (2.5 MB compressed).
  - `EXPERIMENTS` has `pedestrian = false` for all but `pdr_on`, while `FusedLocationOptions.pedestrian` is `true` by
    default in the app. Only the extra `<name>/recorded` replay (`recordedSettings`) follows the run.
  - One file per experiment: a second phone's recording has no name.
  - `homeRecordings_…` and the synthetic tests use `EXPERIMENTS.first()` and assert values obtained with pedestrian
    dead reckoning off.
  - `truthOf(file)` already strips `.gz` and `.csv` to find `<base>.truth.csv`.
- `app/.../FusedFloorPlanParser.kt` reads the plan; `FusedLocationActivity.markCheckpoint` marks each plan checkpoint
  once, in plan order. The loop procedure ("first checkpoint repeated at the end") therefore needs a second id at the
  same coordinates.
- `docs/modules/ROOT/pages/wifi-fusion.adoc` (protocol, experiments, results table) and
  `lib/src/test/resources/recordings/README.md` (file names).

## Implementation steps

### Group 1 — replay harness and plan template

Parallelizable: yes (separate modules and files)

- [x] Task 1. Make `WifiDeviceRecordingReplayTest` accept the recordings of the runs _(android)_ — implemented in `WifiDeviceRecordingReplayTest.kt`; 14 tests, 0 failed, 2 skipped (no recordings yet); test-only change (coverage not applicable), no new Lint issues.
  - [x] Task 1.1. Resolve every recording of an experiment: `recordings/<name>.csv`, `<name>.csv.gz` and device variants
    `<name>-<device>.csv[.gz]` (`-` as separator; experiment names only use `_`), sorted by file name; keep the
    `WIFI_FUSION_<NAME>` override. Log each under its file base name (`corridor-wifi7/ranges`). The truth file is
    `<base>.truth.csv`. Cover it with tests on files written to a `TemporaryFolder` (the lookup takes the folder as a
    parameter).
  - [x] Task 1.2. Named experiments default to `pedestrian = true` (the screen's default), `pdr_off` to `false`. Keep the
    home walks and the synthetic tests on an explicit baseline with `pedestrian = false` so their asserted values do not
    change.
  - [x] Task 1.3. For a named recording with `OPTION` lines, fail with a message naming the file when the switch the
    experiment is about contradicts its name (`magnetometer_on/off`, `floor_on/off`, `pdr_on/off`), or when
    `calibration` is `true` (the replay does not apply it). Test with synthetic recordings.
  - [x] Task 1.4. Run `./gradlew :lib:testDebugUnitTest --tests '*.WifiDeviceRecordingReplayTest'` through the
    `iru-gate-runner` agent; update the class KDoc.
- [x] Task 2. Add a plan template _(android)_ — `wifi-plan-template.txt` and a case in `FusedFloorPlanParserTest` (15 tests passed); test-only change (coverage not applicable), no new Lint issues.
  - [x] Task 2.1. Write `docs/modules/ROOT/examples/wifi-plan-template.txt`: comments on origin, axes and units, four
    `AP` lines with position uncertainty, at least four `CHECKPOINT` lines and a `…-end` id at the first one's
    coordinates for the loop.
  - [x] Task 2.2. Add a case to `app/src/test/java/.../FusedFloorPlanParserTest.kt` that parses the template (path
    relative to the module directory) and checks four access points with `sigmaMeters` and the repeated checkpoint.
    Run it through `iru-gate-runner`.

### Group 2 — documentation

Parallelizable: yes (single task)

- [x] Task 3. Turn the procedure into a run sheet — `wifi-fusion.adoc` (template include, "Running the experiments") and recordings `README.md`; docs build and include checked, replay command verified; no results measured (all `not measured`); documentation only (coverage and Lint not applicable).
  - [x] Task 3.1. In `docs/modules/ROOT/pages/wifi-fusion.adoc`: include the plan template; add a "Running the
    experiments" checklist (site and survey, plan file, set the switches before recording, walk until `ALIGNED` before
    the first checkpoint, per-experiment file name and switches, copy with
    `adb pull /sdcard/Android/data/com.irurueta.android.navigation.inertial.app/files/recordings`, gzip, write
    `<base>.truth.csv`, run the replay with the command that shows the `WIFI_FUSION|` lines).
  - [x] Task 3.2. Say that the table takes the `<base>/recorded` line, name device variants, describe the loop's
    repeated checkpoint as a second id, and keep every result `not measured`.
  - [x] Task 3.3. Update `lib/src/test/resources/recordings/README.md` with the file names of Task 1.1 and the checks of
    Task 1.3. Build the docs to check the include.
