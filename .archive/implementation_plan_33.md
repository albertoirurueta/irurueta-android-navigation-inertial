# Implementation plan: Clean up the 24 pre-existing Android Lint warnings

## Task summary

Issue #33 asks for `./gradlew :lib:lintDebug :app:lintDebug` to report 0 warnings, or for each remaining one to be
suppressed with a stated reason, with the unit tests still passing after the version updates.

A lint run on `develop` reports 21 warnings today (lib 1, app 20), not the 24 in the issue: the four `UnusedResources`
warnings were already removed by #20, and `kotlin-reflect` adds one `GradleDependency`. The acceptance criterion is
checked against the actual lint report, not the number in the issue.

Choices made (user-confirmed):
- `OldTargetApi`: bump `compileSdk`/`targetSdk` to the latest level lint asks for, after the AGP bump.
- `MonochromeLauncherIcon`: add a `<monochrome>` layer that reuses the existing foreground vector.

Choices made by the plan:
- Version bumps go in small steps (build tooling, then Kotlin, then libraries and plugins), each followed by compile
  and the unit suite, so a regression is attributable to one bump.
- `kotlin-reflect` is aligned with the Kotlin version.
- A bump that cannot be made (incompatible, or breaks tests that cannot reasonably be fixed here) is suppressed with a
  stated reason via `lint { ... }` configuration or `lint.xml`, not silently left.

Source: GitHub issue #33
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`./gradlew :lib:lintDebug :app:lintDebug` reports 0 warnings, or each remaining one is suppressed with a stated reason." | Task 1, Task 2, Task 3, Task 4, Task 5, Task 6 |
| 2 | "Unit tests still pass after the version updates." | Task 4, Task 5, Task 6 |
| 3 | derived: the documented lint state matches reality | Task 7 |

## Current code state

- Lint is the only static analysis wired. `lint { sarifReport = true }` in `lib/build.gradle.kts:69` and
  `app/build.gradle.kts:67`; no `lint.xml`, no baseline.
- `lib/src/main/java/com/irurueta/android/navigation/inertial/SensorAvailabilityService.kt:72`:
  `uncalibratedAccelerometerAvailable` wraps `hasSensor(TYPE_ACCELEROMETER_UNCALIBRATED)` in
  `if (SDK_INT >= O) ... else false`; minSdk is 26.
- `app/src/main/res/drawable-v24/ic_launcher_foreground.xml`, `mipmap-anydpi-v26/ic_launcher.xml` and
  `ic_launcher_round.xml` live in folders made redundant by minSdk 26. Both launcher XMLs lack `<monochrome>`.
- `app/src/main/res/values/themes.xml:13` and `values-night/themes.xml:13` carry `tools:targetApi="l"` on
  `android:statusBarColor`.
- `app/build.gradle.kts`: compileSdk 36, targetSdk 36, minSdk 26. `lib/build.gradle.kts`: compileSdk 36,
  `testOptions.targetSdk = 36`, and a reference to `platforms/android-36/android.jar` at line 97.
- `gradle/libs.versions.toml`: agp 9.0.1, kotlin 2.3.10, composeBom 2026.02.01, material 1.13.0, dokka 2.1.0,
  sonarqube 7.2.3.7755, mockk 1.14.9, publish 0.36.0, robolectric 4.16.1, kotlinReflect 2.3.0,
  playServicesLocation 21.3.0. Gradle wrapper is 9.3.1.
- Latest versions reported by lint at planning time: Gradle 9.9.3, AGP 9.5.3, Kotlin 2.4.21, compose-bom 2026.12.00,
  material 1.14.0, play-services-location 21.4.0, dokka 2.3.0, sonarqube 7.6.0.18749, mockk 1.14.12,
  vanniktech publish 0.37.0, robolectric 4.18.1. Re-run lint before each bump, since these move.
- Gradle must run on JDK 21 (`JAVA_HOME=$(/usr/libexec/java_home -v 21)`); the library targets JVM 17.
- The unit suite has about 7,700 tests; use selectors while iterating and the full suite at the end of each group.
- Docs: Antora under `docs/`; `docs/modules/ROOT/pages/reference.adoc:22` mentions the CI lint step.

## Implementation steps

### Group 1 — Source and resource clean-up (Parallelizable: yes)

Touches disjoint files: Task 1 only `lib`, Tasks 2 and 3 only `app/src/main/res`.

- [x] Task 1. Remove the obsolete SDK_INT check in `SensorAvailabilityService` _(android)_ — SensorAvailabilityService.kt only; existing tests already ran at SDK O so none needed changing; lib suite 7907 tests green; no lib lint warnings left.
  - [x] Task 1.1. In `SensorAvailabilityService.kt`, make `uncalibratedAccelerometerAvailable` a plain
    `hasSensor(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED)` lazy; drop the `else false` branch and the now-unused
    `Build` import if nothing else uses it. Keep the KDoc, replacing "only available for SDK 26 or later" with a
    statement that the library requires SDK 26.
  - [x] Task 1.2. In `SensorAvailabilityServiceTest.kt`, remove or rewrite any test that mocks `SDK_INT` below 26 for
    this property, so the suite asserts the single remaining behaviour.
  - [x] Task 1.3. Run `SensorAvailabilityServiceTest` through the `iru-gate-runner` agent
    (`Skill iru-android-test` with selector `*.SensorAvailabilityServiceTest`).
- [x] Task 2. Merge obsolete resource folders _(android)_ — resources moved with git mv, `tools:targetApi` removed from both themes.xml (ObsoleteSdkInt gone).
  - [x] Task 2.1. `git mv app/src/main/res/drawable-v24/ic_launcher_foreground.xml app/src/main/res/drawable/` and remove
    the empty `drawable-v24`.
  - [x] Task 2.2. `git mv` `ic_launcher.xml` and `ic_launcher_round.xml` from `mipmap-anydpi-v26` to `mipmap-anydpi`
    and remove the empty folder.
  - [x] Task 2.3. Remove `tools:targetApi="l"` from `android:statusBarColor` in `values/themes.xml` and
    `values-night/themes.xml`; drop the `xmlns:tools` declaration if it is then unused.
- [x] Task 3. Add the monochrome launcher layer _(android)_ — foreground has a non-opaque gradient, so a dedicated single-colour `drawable/ic_launcher_monochrome.xml` was added; MonochromeLauncherIcon gone, assembleDebug OK.
  - [x] Task 3.1. In both launcher XMLs add
    `<monochrome android:drawable="@drawable/ic_launcher_foreground" />` after `<foreground>`. If the foreground vector
    contains non-opaque fills that render poorly as a themed icon, add a dedicated single-colour
    `ic_launcher_monochrome.xml` drawable instead.
  - [x] Task 3.2. Run `./gradlew :app:lintDebug :app:assembleDebug` to confirm `ObsoleteSdkInt` (resources) and
    `MonochromeLauncherIcon` are gone and the app still builds.

### Group 2 — Build tooling and SDK levels (Parallelizable: no — Task 5 depends on the AGP and Gradle versions Task 4 lands, and both edit `libs.versions.toml`/`build.gradle.kts`)

- [x] Task 4. Bump Gradle and AGP _(android)_ — Gradle 9.3.1 to 9.9.3 (wrapper task), AGP 9.0.1 to 9.5.3; compile OK, :lib suite 7907 tests green (8 skipped). Remaining warnings (deprecated kotlin.android plugin, `android.newDsl=false`) were already opted into in gradle.properties; migration to built-in Kotlin left out of scope.
  - [x] Task 4.1. Set `distributionUrl` in `gradle/wrapper/gradle-wrapper.properties` to the latest Gradle that lint
    reports (re-run `./gradlew wrapper --gradle-version <v>` rather than hand-editing, so the checksum files stay
    consistent).
  - [x] Task 4.2. Set `agp` in `gradle/libs.versions.toml` to the latest reported version. Fix any new AGP/Gradle
    deprecation or build error it introduces.
  - [x] Task 4.3. Run `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`, then the full `:lib:testDebugUnitTest`
    through `iru-gate-runner`.
- [x] Task 5. Raise compileSdk and targetSdk _(android)_ — level 37 (android-37.0 installed) via `androidSdkLevel` val in both build files; OldTargetApi gone, no fallback needed; lib 7907 and app 359 tests green; lint lib 0, app 12 (version warnings for Group 3 plus ObsoleteLintCustomCheck).
  - [x] Task 5.1. Set `compileSdk` and `targetSdk` in `app/build.gradle.kts`, and `compileSdk` and
    `testOptions.targetSdk` in `lib/build.gradle.kts`, to the level lint's `OldTargetApi` and the installed AGP
    support. Update the hard-coded `platforms/android-36/android.jar` path at `lib/build.gradle.kts:97` to the same
    level (derive it from the property rather than repeating the number).
  - [x] Task 5.2. Read the Android behaviour changes for the new level and list in the PR description those that
    touch sensors, foreground/background execution, permissions or location (the library uses sensor sampling and
    the app uses `play-services-location`). Fix any that break compile or unit tests; note any runtime effect that
    cannot be verified without a device.
  - [x] Task 5.3. If the SDK level cannot be installed or breaks the build in a way that cannot be fixed in this
    change, revert to 36 and suppress `OldTargetApi` in `app/build.gradle.kts` with a comment giving the reason
    (this is the only permitted fallback; state it in the PR).
  - [x] Task 5.4. Run compile, `:lib:testDebugUnitTest` and `:app:testDebugUnitTest` through `iru-gate-runner`.

### Group 3 — Dependency and plugin versions (Parallelizable: no — Kotlin and the plugins that depend on it must be bumped and validated before the libraries, all in the same `libs.versions.toml`)

- [x] Task 6. Bump Kotlin, libraries and plugins in `gradle/libs.versions.toml` _(android)_ — all bumps landed, none suppressed; lib and app unit suites green, lint lib 0 and app 0.
  - [x] Task 6.1. Kotlin: set `kotlin` to the latest reported version and `kotlinReflect` to the same value. Fix any
    compiler warning-as-error, deprecation or API removal. Validate with compile and the full unit suite.
  - [x] Task 6.2. Libraries: `composeBom`, `material`, `playServicesLocation`. Validate with compile of both
    modules and `:app:testDebugUnitTest`.
  - [x] Task 6.3. Test libraries: `mockk` and `robolectric`. Validate with the full `:lib:testDebugUnitTest`; if
    Robolectric needs a newer SDK shadow, note which `@Config(sdk = ...)` values changed.
  - [x] Task 6.4. Plugins: `dokka`, `sonarqube`, `publish`. Validate with `./gradlew :lib:dokkaGenerate` (or the
    project's documented Dokka task) and a `tasks` listing that the Sonar and publish tasks still configure.
  - [x] Task 6.5. Any bump that cannot land (documented incompatibility or unfixable regressions) stays at its current
    version and its lint id is suppressed for that dependency with a reason: use `lint { disable += ... }`
    only if no narrower option exists, otherwise a `lint.xml` `<ignore path="gradle/libs.versions.toml">` entry with a
    comment. Record each in the PR description.
  - [x] Task 6.6. Run the full `:lib:testDebugUnitTest` and `:app:testDebugUnitTest` through `iru-gate-runner`; all
    tests must pass.

### Group 4 — Verify and document (Parallelizable: yes)

- [x] Task 7. Final lint verification and documentation
  - [x] Task 7.1. Run `./gradlew :lib:lintDebug :app:lintDebug` and confirm 0 warnings, or that every remaining one has
    a stated suppression reason (Task 5.3, Task 6.5). Attach the final counts to the PR description.
    Done: lintDebug of lib and app report 0 issues (0 warnings, 0 errors, no suppressions needed).
  - [x] Task 7.2. Update `docs/modules/ROOT/pages/reference.adoc` (CI lint line) and any other page that states
    dependency versions, SDK levels or the lint state. Run `/iru-update-docs`.
  - [x] Task 7.3. Update `CLAUDE.md` only if it states versions or SDK levels that changed (it does not mention the
    lint warning count). Add a `CHANGELOG.md` entry under Unreleased.
