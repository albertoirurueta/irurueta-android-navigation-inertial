# Implementation plan: sample app, system bars cover the UI and calibration gives no feedback

## Task summary

Issue #49 reports two problems found while testing the sample app on a device:

1. The title bar covers part of the UI. On the launcher the first button (Attitude) is almost completely hidden. The
   cause is that the app targets SDK 37, so Android 15+ draws it edge to edge (the opt-out is ignored since target SDK
   36), and no screen handles window insets. All five screens lose content behind the status bar, the title bar and
   the navigation bar.
2. The calibration experiment shows one fixed text for the whole calibration. The user needs to be told to keep the
   device completely still while the calibrator initializes, and only after that to move it into several different
   still positions. The user also needs a still/moving indicator and a "positions collected n of N" progress.

Choices made on the user's behalf (open to challenge in review):

- **Insets: pad the content view, keep the AppCompat action bar (plan choice).** One app helper pads
  `android.R.id.content` by the system-bar, display-cutout and keyboard insets. Under edge-to-edge, AppCompat 1.7.0
  adds the action bar height to the top inset it sends to the content (`ActionBarOverlayLayout.onMeasure`), so this one
  padding clears the status bar, the title bar and the navigation bar on every screen. On devices below API 35 the
  decor already fits system windows, the dispatched insets are zero and nothing changes. This is the smallest change
  and keeps the five screens alike. A `NoActionBar` theme with one toolbar per screen would touch every layout and the
  Compose screens for no gain.
- **Calibration events come from the existing library listeners; `lib` does not change (plan choice).**
  `StaticIntervalAccelerometerCalibrator` already reports initialization, still and moving intervals, skipped
  intervals, each generated measurement with its "found / required" count, and the start of the solve.
- **Initialization progress is determinate (plan choice).** Initialization ends after `initialStaticSamples` samples
  (5000 by default, about 10 to 25 s at `SensorDelay.FASTEST`), so the runner polls
  `numberOfProcessedAccelerometerMeasurements` on the main thread twice a second and the screen shows a progress bar.
  The user can see that the wait is finite.
- **All calibrator callbacks reach the view model on the main thread (fixes an existing bug).** Today the generator
  error (for example moving during initialization) is forwarded from the sensor thread and written into Compose
  state there.

Source: GitHub issue #49
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "Inertial Navigation title bar is displayed on top, and covers part of the UI ... covers almost completely the first button on the main screen" | Task 1 |
| 2 | derived: no screen (launcher, attitude, 6DoF, sensor recorder, calibration experiment) draws content behind the status bar, the title bar, the navigation bar or the keyboard on API 35+ | Task 1, Task 6 |
| 3 | "giving some feedback on the screen when the phone becomes static" | Task 2, Task 3, Task 4, Task 5 |
| 4 | "some progress indicator to display how many ... static periods have been recorded out of the total required ones" | Task 2, Task 3, Task 4, Task 5 |
| 5 | derived: while the calibrator initializes, the screen warns to keep the device completely still and asks for no movement; only after initialization does it ask to move the device into multiple still positions | Task 3, Task 5 |
| 6 | derived: calibrator errors are shown as readable text, and all calibrator events reach the UI state on the main thread | Task 3, Task 4 |
| 7 | derived: the KDoc and the Antora pages describe the inset handling and the two calibration phases | Task 6 |

## Current code state

**Build.** `app/build.gradle.kts`: `androidSdkLevel = 37` for `compileSdk` and `targetSdk`, `minSdk = 26`. AppCompat
1.7.0 is transitive through `com.google.android.material:material:1.14.0`. Theme `Theme.Iruruetaandroidnavigationinertial`
(`app/src/main/res/values/themes.xml`, `values-night/themes.xml`) extends `Theme.MaterialComponents.DayNight.DarkActionBar`.

**Screens** (package `com.irurueta.android.navigation.inertial`, `app/src/main/java/...`). None handles insets: no
`fitsSystemWindows`, no `ViewCompat.setOnApplyWindowInsetsListener`, no `windowInsetsPadding`.

- `MainActivity`: `setContentView(R.layout.activity_main)`, a `ScrollView` with four 48 dp buttons at a 24 dp margin.
- `AttitudeActivity` (`activity_attitude.xml`) and `LocalPoseEstimatorActivity` (`activity_local_pose_estimator.xml`):
  a full-size GL view (`CubeTextureView`, `PoseSceneView`) under a `ConstraintLayout` overlay. Diagnostics are pinned
  to the top and controls to the bottom. `PoseCamera.fromView(width, height)` builds K from the actual view size, so a
  smaller view stays undistorted.
- `SensorRecorderActivity` and `CalibrationExperimentActivity`: `setContentView(ComposeView(this).apply { setContent { MaterialTheme { ... } } })`.
  The recorder screen has a file-name text field, so the keyboard inset matters there.

**Calibration experiment.**

- `ExperimentModel.kt`:
  - `CalibrationRunner` (`start(listener): Boolean`, `stop()`), with `CalibrationRunner.Listener` (`onCompleted(result)`,
    `onError(reason: String)`).
  - `CalibratorPhase` (`IDLE`, `RUNNING`, `DONE`, `ERROR`).
  - `CalibrationExperimentUiState` (`calibratorPhase`, `calibratorError`, `hasResult`, ...).
- `AndroidCalibrationRunner.kt`: builds `StaticIntervalAccelerometerCalibrator(context, errorListener = ..., calibrationCompletedListener = ...)`.
  It sends errors as `reason.name`.
- `CalibrationExperimentViewModel.kt`: `calibrationListener` sets `DONE`/`ERROR`. `startCalibration()` sets `RUNNING`.
  `stopCalibration()` sets `DONE` or `IDLE`. `postToUi` is already injected and the activity passes `runOnUiThread`.
- `CalibrationExperimentScreen.kt`:
  - `LazyColumn` items: title, "Calibrate" region, `calibratorText(state)` with `liveRegion = Polite`, calibrate
    controls, experiment region, `VariantMetricsRow` items.
  - Strings in `res/values/strings.xml`: `calibrator_idle` and `calibrator_running` both say "hold the phone still in
    several different poses" from the start, which is wrong for initialization; `calibrator_done`, `calibrator_error`.

**Library behaviour the plan relies on** (read from `lib` and from upstream `irurueta-navigation-inertial` 1.12.1,
`MeasurementsGenerator`/`AccelerometerMeasurementsGenerator`):

- **Events and callback threads:**

  | Calibrator listener | Meaning | Thread |
  |---|---|---|
  | `initializationStartedListener` / `initializationCompletedListener` | Start and end of the noise measurement at rest over `initialStaticSamples` samples | Sensor collector thread |
  | `staticIntervalDetectedListener` | The device became still | Sensor collector thread |
  | `dynamicIntervalDetectedListener` | The device started moving | Sensor collector thread |
  | `staticIntervalSkippedListener` | The still interval just left was shorter than `minStaticSamples` (2 × 101 samples, about 0.4 to 1 s) and was not used | Sensor collector thread |
  | `generatedAccelerometerMeasurementListener(calibrator, measurement, measurementsFoundSoFar, requiredMeasurements)` | A position was counted | Sensor collector thread |
  | `errorListener`, when the generator fails | For example `SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION` or `OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION` | Sensor collector thread |
  | `calibrationSolvingStartedListener`, `calibrationCompletedListener`, `errorListener` for solve errors | The solve | `callbackHandler` (main thread by default) |

  The sensor collector thread is the `SensorCollector` thread (`listenerHandler` null).
- **Order of events.** A measurement is generated when the device **starts moving after a still interval**: skipped
  (if too short), then the measurement, then `dynamicIntervalDetectedListener`. It is not generated while the device is
  still.
- **Initialization is the first position.** The initialization period counts as part of the first still interval, so
  the first move after initialization records the initialization position as position 1.
- **Required count.** With the defaults (general model, unknown bias) `requiredMeasurements` equals
  `minimumRequiredMeasurements` = 13. The calibrator stops itself and solves when that count is reached
  (`solveCalibrationWhenEnoughMeasurements = true`).

**UI decomposition** (Screen › Region › Component):

- `MainActivity`, `AttitudeActivity`, `LocalPoseEstimatorActivity`, `SensorRecorderScreen`: changed (inset padding only).
- `CalibrationExperimentScreen` › Calibrate › `calibratorText` (changed; in: `CalibrationExperimentUiState`).
- `CalibrationExperimentScreen` › Calibrate › `CalibrationProgress` (new; in: `calibrationStep`, `initializationProgress`,
  `measurementsFound`, `measurementsRequired`, `lastPositionSkipped`; out: none).
  - States: initializing, waiting for a position, moving, still, solving.
  - Data cases: no measurement yet, some measurements, last measurement.
- Calibrate controls, Experiment region, `VariantMetricsRow`: reused, unchanged.

Precedent: `.archive/implementation_plan_20.md` (sample app screens, Robolectric and screenshot tests, docs per
screen).

## Implementation steps

### Group 1 (Parallelizable: yes)

- [x] Task 1. Pad every screen's content by the system-bar insets _(android)_ — `SystemBarInsets.kt` + five activities; tests in SystemBarInsetsTest (7), AttitudeActivityTest, LocalPoseEstimatorActivityTest, ScreensSmokeTest (device, not run); all app unit tests pass (371); coverage not measurable (no unit-test coverage wired for `app`); no new Lint issues (Detekt/Spotless/ktlint not wired). UI: JVM stage passed, 48 component + 96 screen captures, accessibility report — 0 violations; device stage unverified (no emulator).
  - [x] Task 1.1. (done: `SystemBarInsets.kt` created) Create `app/src/main/java/com/irurueta/android/navigation/inertial/SystemBarInsets.kt` with an
    `object SystemBarInsets` exposing `fun apply(activity: Activity)`.
    - It sets a `ViewCompat.setOnApplyWindowInsetsListener` on `activity.findViewById<View>(android.R.id.content)`.
    - The listener pads that view by
      `insets.getInsets(WindowInsetsCompat.Type.systemBars() or WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.ime())`
      and returns `WindowInsetsCompat.CONSUMED`.
    - Call `ViewCompat.requestApplyInsets(view)` afterwards.
    - KDoc must explain why: target SDK 37 forces edge to edge, AppCompat's `ActionBarOverlayLayout` adds the action
      bar height to the top inset instead of moving the content below it, below API 35 the insets are zero, and the
      keyboard inset keeps the recorder's file-name field visible.

    ```kotlin
    object SystemBarInsets {
        fun apply(activity: Activity) {
            val content = activity.findViewById<View>(android.R.id.content)
            ViewCompat.setOnApplyWindowInsetsListener(content) { view, insets ->
                val bars = insets.getInsets(TYPES)
                view.setPadding(bars.left, bars.top, bars.right, bars.bottom)
                WindowInsetsCompat.CONSUMED
            }
            ViewCompat.requestApplyInsets(content)
        }
        private val TYPES = WindowInsetsCompat.Type.systemBars() or
            WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.ime()
    }
    ```
  - [x] Task 1.2. (done in the five activities) Call `SystemBarInsets.apply(this)` right after `setContentView(...)` in `MainActivity`,
    `AttitudeActivity`, `LocalPoseEstimatorActivity`, `SensorRecorderActivity` and `CalibrationExperimentActivity`.
    Update the KDoc of each `onCreate`.
  - [x] Task 1.3. Add `app/src/test/.../SystemBarInsetsTest.kt` (Robolectric). (done: `SystemBarInsetsTest` covers MainActivity, SensorRecorderActivity and CalibrationExperimentActivity, which have no `*ActivityTest`; `AttitudeActivityTest`, `LocalPoseEstimatorActivityTest` extended)
    - Launch `MainActivity` and dispatch
      `WindowInsetsCompat.Builder().setInsets(Type.systemBars(), Insets.of(0, 120, 0, 60)).build()` to the content view
      with `ViewCompat.dispatchApplyWindowInsets`.
    - Assert padding top = 120 and bottom = 60, and that the first button's top in window coordinates is ≥ 120.
    - Dispatch zero insets and assert zero padding.
    - Add one assertion per other activity (in its existing `*ActivityTest`) that the content view's padding follows
      dispatched insets.
  - [x] Task 1.4. In `app/src/androidTest/.../ScreensSmokeTest.kt`, extend the launcher test. (done: compiled, not run; needs a device)
    - Assert that `R.id.attitude_button` is completely displayed (`isCompletelyDisplayed()`).
    - Assert that its top on screen is ≥ the bottom of the action bar (`activity.supportActionBar` height plus the
      status bar inset).
    - This only runs with a device or emulator. Note in the test KDoc that it reproduces issue #49 on API 35+.
  - [x] Task 1.5. (done: SystemBarInsetsTest 7, MainActivityTest 9, AttitudeActivityTest 27, LocalPoseEstimatorActivityTest 31, all passing) Run `SystemBarInsetsTest` and the five `*ActivityTest` classes through the `iru-gate-runner` agent:
    `Agent({description: "Run sample app activity tests", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-android-test\", args: \"app/src/test/java/com/irurueta/android/navigation/inertial/SystemBarInsetsTest.kt\"}) and the *ActivityTest classes; report only the summary."})`.

- [x] Task 2. Extend the calibration contract and UI state with progress _(android)_ — `ExperimentModel.kt`; tests in ExperimentModelTest (3), existing CalibrationExperimentViewModelTest unchanged and passing; coverage not measurable (no unit-test coverage wired for `app`); no new Lint issues (Detekt/Spotless/ktlint not wired).
  - [x] Task 2.1. In `ExperimentModel.kt`, add to `CalibrationRunner.Listener` progress callbacks with empty default
    bodies, so existing implementers still compile. Each needs KDoc stating its meaning and that it is called on the
    main thread:
    - `fun onInitializing() {}`
    - `fun onInitializationProgress(processed: Int, total: Int) {}`
    - `fun onInitialized() {}`
    - `fun onStill() {}`
    - `fun onMoving() {}`
    - `fun onPositionSkipped() {}`
    - `fun onPositionRecorded(found: Int, required: Int) {}`
    - `fun onSolving() {}`

    Update the interface KDoc so that `onCompleted` and `onError` are also documented as delivered on the main thread.
  - [x] Task 2.2. In `ExperimentModel.kt`, add `enum class CalibrationStep` with KDoc on every entry:
    - `INITIALIZING`: keep completely still.
    - `WAITING_FOR_POSITION`: initialization done, or a position was just recorded; move to a new position.
    - `MOVING`
    - `STILL`: holding a position; it is counted when the device moves away.
    - `SOLVING`
  - [x] Task 2.3. Add fields to `CalibrationExperimentUiState`, each with a default and a `@property` KDoc line:
    - `calibrationStep: CalibrationStep = CalibrationStep.INITIALIZING`
    - `initializationProgress: Float = 0f` (0 to 1)
    - `measurementsFound: Int = 0`
    - `measurementsRequired: Int = 0`
    - `lastPositionSkipped: Boolean = false`
  - [x] Task 2.4. Compile `:app:compileDebugKotlin` (the existing `FakeRunner` in `CalibrationExperimentViewModelTest`
    must still compile unchanged). — compiled (`:app:compileDebugKotlin :app:compileDebugUnitTestKotlin`); validated.

### Group 2 (Parallelizable: yes)

- [x] Task 3. Drive the new state from the runner events in `CalibrationExperimentViewModel` _(android)_ — implemented in `CalibrationExperimentViewModel.kt`, 6 tests added in `CalibrationExperimentViewModelTest.kt` (green); app unit-test coverage not wired (not measured); no new Lint issues (app Lint 0; Detekt/Spotless/ktlint not wired); KDoc complete, license headers compliant.
  - [x] Task 3.1. Implement the new callbacks in `calibrationListener`:
    - `onInitializing` sets `INITIALIZING` with progress 0.
    - `onInitializationProgress` sets `initializationProgress = processed / total` (clamped to 0..1, ignored when
      `total <= 0`).
    - `onInitialized` sets `WAITING_FOR_POSITION` with progress 1.
    - `onStill` sets `STILL` and clears `lastPositionSkipped`.
    - `onMoving` sets `MOVING`, but only when the current step is `STILL` or `WAITING_FOR_POSITION`, so it never goes
      back from `SOLVING`.
    - `onPositionSkipped` sets `lastPositionSkipped = true`.
    - `onPositionRecorded` sets `measurementsFound` and `measurementsRequired` and `WAITING_FOR_POSITION`.
    - `onSolving` sets `SOLVING`.

    Every callback is ignored unless `calibratorPhase == RUNNING`, so a late event after `stopCalibration()` changes
    nothing.
  - [x] Task 3.2. `startCalibration()` resets the five progress fields to their defaults when it moves to `RUNNING`.
    `stopCalibration()` keeps the counts, so the last progress stays visible. `onCompleted` and `onError` leave the
    counts as they are.
  - [x] Task 3.3. In `CalibrationExperimentViewModelTest`, add tests that drive the `FakeRunner.listener` callbacks:
    - The full sequence initializing → progress → initialized → still → recorded (1/13) → moving → still → skipped →
      moving → ... → solving → completed, checking the state after each step.
    - `WAITING_FOR_POSITION` is reached only on `onInitialized`.
    - Events after `stopCalibration()` are ignored.
    - `startCalibration()` resets the counts.
    - Progress is clamped and a non-positive total is ignored.

- [x] Task 4. Forward the calibrator progress from `AndroidCalibrationRunner` on the main thread _(android)_ — implemented in `AndroidCalibrationRunner.kt` and `res/values/strings.xml`, 17 tests in new `AndroidCalibrationRunnerTest` (green); app unit-test coverage not wired (not measured); no new Lint issues (app Lint 0; Detekt/Spotless/ktlint not wired); KDoc complete, license headers compliant. Deviation: stale events are dropped by a run counter instead of `calibrator === newCalibrator`, so calibrators built by `createCalibrator` are testable.
  - [x] Task 4.1. Add a `private val mainHandler = Handler(Looper.getMainLooper())`. Wrap every listener whose
    callback comes from the collector thread in `mainHandler.post { ... }`:
    - `initializationStartedListener`
    - `initializationCompletedListener`
    - `staticIntervalDetectedListener`
    - `dynamicIntervalDetectedListener`
    - `staticIntervalSkippedListener`
    - `generatedAccelerometerMeasurementListener` (pass `measurementsFoundSoFar` and `requiredMeasurements`)
    - `errorListener`

    `calibrationSolvingStartedListener` (`onSolving`) and `calibrationCompletedListener` already arrive on the
    calibrator's `callbackHandler` (main thread). Each posted block first checks that its calibrator is still the
    current one (`calibrator === newCalibrator`), so events from a stopped run are dropped.
  - [x] Task 4.2. After a successful `start()`, post a polling `Runnable` every 500 ms while the run has not reported
    initialization completed. It calls
    `listener.onInitializationProgress(calibrator.numberOfProcessedAccelerometerMeasurements, calibrator.initialStaticSamples)`.
    Cancel it in `onInitialized`, `stop()` and on error. Document in KDoc that the counter is written on the sensor
    thread and read here only for display.
  - [x] Task 4.3. Map `CalibratorErrorReason` to string resources in a `private fun errorText(reason)`. Add to
    `res/values/strings.xml`:
    - `calibrator_error_moved_during_initialization` (for both `*_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION`):
      "The device moved during initialization. Start again and keep it completely still on a steady surface until
      initialization completes."
    - `calibrator_error_unreliable_sensor`
    - `calibrator_error_solve_failed` (for the solve failure reason)
    - `calibrator_error_no_result` (replaces the hard-coded "no result")

    Read the exact `CalibratorErrorReason` entries from `lib/.../calibration/CalibratorErrorReason.kt` and map every
    one of them.
  - [x] Task 4.4. Make the calibrator construction testable. Move it into an
    `internal fun createCalibrator(listener: CalibrationRunner.Listener): StaticIntervalAccelerometerCalibrator`,
    which builds the calibrator without starting it.
  - [x] Task 4.5. Add `app/src/test/.../AndroidCalibrationRunnerTest.kt` (Robolectric).
    - Create the calibrator through `createCalibrator`.
    - Invoke each of its public listener properties (`staticIntervalDetectedListener`, `errorListener`, ...) from a
      background `Thread`.
    - Assert that the fake listener is not called before `shadowOf(Looper.getMainLooper()).idle()` and is called on
      the main looper after it.
    - Assert the argument passing of `onPositionRecorded`.
    - Assert that each `CalibratorErrorReason` maps to a non-empty readable text, not the enum name.
    - Assert that `stop()` cancels the progress polling.
  - [x] Task 4.6. Run `CalibrationExperimentViewModelTest` and `AndroidCalibrationRunnerTest` through the
    `iru-gate-runner` agent (`iru-android-test`, selectors for both classes).

### Group 3 (Parallelizable: yes)

- [x] Task 5. Show phase-specific guidance and progress in `CalibrationExperimentScreen` _(android)_ — files: `CalibrationExperimentScreen.kt` (new `CalibrationProgress`, `InitializationProgress`, `StateChip`, `PositionsProgress`), `res/values/strings.xml`, new `res/drawable/ic_calibration_{warning,still,moving}.xml` (no icon dependency on the classpath); tests: 8 new in `CalibrationExperimentScreenTest` (16 pass), `ExperimentFixtures.SCREEN_STATES` (+3 calibrating states, kept separate from `STATES` so the row captures do not duplicate), `CalibrationExperimentScreenshotTest` (84 pass). App unit suite 438/438 pass; coverage not wired for app; Android Lint app 0 issues (one new `PluralsCandidate` on the ordinal `calibration_position_recorded` suppressed with `tools:ignore`). UI: 36 new captures (CalibrationExperimentScreen calibrating-initializing/still/solving × ltr/rtl × light/dark × 3 sizes), accessibility report — 0 findings; no device stage (no androidTest change).
  - [x] Task 5.1. Rewrite the strings in `res/values/strings.xml`:
    - `calibrator_idle`: "Not calibrated. Press Start, then first keep the device completely still on a steady surface
      until initialization completes. After that, move it into several different positions and hold it still in
      each one."
    - `calibrator_running`: a generic fallback, "Calibrating."
  - [x] Task 5.2. Add the step strings to `res/values/strings.xml`:
    - `calibration_step_initializing`: "Keep the device completely still. Place it on a flat, steady surface and do
      not touch it until initialization completes."
    - `calibration_step_initialized`: "Initialization complete. Now move the device to a different position and hold
      it still. Use different orientations: face up, face down and on each edge."
    - `calibration_step_moving`: "Moving. Place the device in a new position and hold it still."
    - `calibration_step_still`: "Still. Hold this position for about 2 seconds, then move to the next one. A position
      is counted when you move away from it."
    - `calibration_position_recorded`: "Position %1$d recorded. Move to a different position and hold it still."
    - `calibration_position_skipped`: "The last position was not held long enough and was not counted."
    - `calibration_positions_progress`: "Positions recorded: %1$d of %2$d"
    - `calibration_initialization_progress`: "Initializing: %1$d%%"
    - `calibration_step_solving`: "All positions recorded. Solving the calibration…"
    - `calibration_state_still`: "Still"
    - `calibration_state_moving`: "Moving"
  - [x] Task 5.3. Add a `@Composable private fun CalibrationProgress(state: CalibrationExperimentUiState)` with KDoc,
    shown in a new `LazyColumn` item `key = "calibrate-progress"` right after `calibrate-status`, only while
    `calibratorPhase == RUNNING`:
    - `INITIALIZING`:
      - A warning row: an icon plus `calibration_step_initializing` text in `MaterialTheme.colorScheme.error` or
        `tertiary`, styled `titleSmall`. Do not rely on colour alone.
      - `LinearProgressIndicator(progress = { state.initializationProgress })` with
        `calibration_initialization_progress` as its text and semantics.
      - No mention of positions.
    - `WAITING_FOR_POSITION`:
      - Before any measurement, show `calibration_step_initialized`.
      - After a measurement, show `calibration_position_recorded`.
    - `MOVING` / `STILL`: a state chip with text plus icon (`calibration_state_moving` / `calibration_state_still`) and
      the matching step text.
    - Whenever `measurementsRequired > 0`:
      - `LinearProgressIndicator(progress = { found / required })`
      - `calibration_positions_progress`
      - `calibration_position_skipped` when `lastPositionSkipped`.
    - `SOLVING`: `calibration_step_solving` and an indeterminate `LinearProgressIndicator()`.

    Give the item `semantics { liveRegion = LiveRegionMode.Polite }` so TalkBack announces the step changes and the
    count. Keep the 48 dp touch targets of the controls unchanged.
  - [x] Task 5.4. In `CalibrationExperimentScreenTest`, add one test per step. Each checks that the expected text is
    displayed and that the texts of the other phases are absent:
    - initializing: keep-still warning and initialization progress, no position text;
    - waiting before and after a measurement;
    - moving;
    - still;
    - skipped note;
    - solving.

    Also check the "Positions recorded: 3 of 13" text and that the progress node's `ProgressBarRangeInfo` is 3/13.
    Extend the existing accessibility report test to the initializing and collecting states.
  - [x] Task 5.5. In `ExperimentFixtures.STATES`, add running states (initializing at 40 %, still with 3 of 13
    recorded, solving) so `CalibrationExperimentScreenshotTest` captures them in ltr/rtl × light/dark under
    `.ui-screenshots/`.
  - [x] Task 5.6. Run `CalibrationExperimentScreenTest` and `CalibrationExperimentScreenshotTest` through the
    `iru-gate-runner` agent (`iru-android-test`). Then run `:app:lintDebug` through it (`iru-android-code-quality`,
    scope `app`) and fix any new warning.

### Group 4 (Parallelizable: yes)

- [x] Task 6. Documentation — `sample-app.adoc` (edge-to-edge section), `calibration-experiment.adoc` (calibration steps section, protocol step 2), five `ui/screens/*.adoc` pages (title-bar note; CalibrationExperimentScreen: progress states, new inputs, accessibility), images under `docs/modules/ROOT/images/ui/` (4 added, 17 replaced, none removed); Antora build clean (no warnings, xrefs and images resolve, Mermaid 22/22). No code, so no tests/coverage/quality gates apply.
  - [x] Task 6.1. (done: section `[#edge-to-edge]` added before "From the pose to the view of the scene") `docs/modules/ROOT/pages/sample-app.adoc`: add an "Edge-to-edge and system bars" section.
    - Explain why the app is drawn edge to edge (target SDK 37, no opt-out since 36).
    - Explain how AppCompat 1.7.0 passes the action bar height in the top inset.
    - Explain how `SystemBarInsets` pads the content, that it is a no-op below API 35, and that the GL views
      therefore stop at the bars, with K still built from the view size.
  - [x] Task 6.2. (done: section `[#calibration-steps]` added, Protocol step 2 rewritten) `docs/modules/ROOT/pages/calibration-experiment.adoc`: describe the calibration steps.
    - Initialization: keep completely still on a steady surface for `initialStaticSamples` samples (5000, about 10 to
      25 s at the fastest rate); moving fails the run.
    - Then 13 different still positions by default, each held at least about 0.4 to 1 s (`minStaticSamples` = 202
      samples). A position is counted when the device moves away. The initialization position counts as the first
      one, and a too-short hold is reported as skipped.
    - Then the solve.
    - Describe what the screen shows in each step and that all events are delivered on the main thread.
  - [x] Task 6.3. (done: five screen pages updated, 4 screenshots added, 17 replaced) Run `/iru-update-docs`. It refreshes the User interface pages from the new screenshots: the
    `ui/screens/CalibrationExperimentScreen.adoc` progress states, and a note on the five screen pages that content
    starts below the title bar. It replaces changed screenshots and discards unused ones.
  - [x] Task 6.4. (done: build exit 0, no Antora warnings, both sections render) Build the Antora site (`/iru-build-docs`) and check that the two edited pages render.
