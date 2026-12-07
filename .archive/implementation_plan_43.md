# Implementation plan: CI instrumented smoke tests fail because androidx.test:rules is an implementation dependency of lib

## Task summary

Issue #43 (label `bug`, classified as hotfix): the `Develop` workflow failed on `develop` because
`:app:connectedDebugAndroidTest` reported 2 of 5 `ScreensSmokeTest` tests as failed. `lib/build.gradle.kts` declares
`implementation(libs.androidx.rules)`, which puts `androidx.test:rules`, `runner` and `monitor` in the sample app APK
and in the published library's runtime dependencies. Gradle then leaves them out of the instrumentation APK, so the
`ActivityScenario` helper activities crash with `NoClassDefFoundError: androidx/test/internal/platform/app/ActivityInvoker`.

The fix is to move the dependency to `androidTestImplementation`, verify the lib and app builds and tests, and make the
workflow's SARIF upload steps tolerate a missing file.

Decisions (plan choice):

- Hardening `ScreensSmokeTest` (longer permission dialog wait, deterministic permission state) is **not** planned. The
  issue makes it conditional on the tests still failing after the dependency fix, and that can only be seen on an
  emulator run (API 35, CI). If the `Develop` workflow still fails intermittently after this change, it is a follow-up.
- The SARIF upload steps are fixed by skipping them when the file does not exist (the issue's optional item), using
  `hashFiles(...) != ''`.

Source: GitHub issue #43
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`androidx.test` artifacts are not on the runtime class path of `lib` or `app`." | Task 1, Task 3.1 |
| 2 | "No `NoClassDefFoundError` for `ActivityInvoker` in the instrumented test logcat." | Task 1, Task 3.2, Task 3.3 |
| 3 | "The `Develop` workflow passes on `develop`, and passes on several consecutive runs." | Task 1, Task 2, Task 3.3 (CI confirmation after merge; hardening is a follow-up if it still fails) |
| 4 | derived: `lib/src/androidTest` (19 files using `androidx.test.rule`) still compiles and the unit suite still passes | Task 3.2, Task 3.4 |

## Current code state

- Project type: android-library (`lib/`) with Compose sample app (`app/`); Gradle Kotlin DSL, version catalog
  `gradle/libs.versions.toml` (`rules = "1.7.0"` at line 23, alias `androidx-rules` at line 48).
- `lib/build.gradle.kts:126`: `implementation(libs.androidx.rules)` (the defect). `androidTestImplementation` already
  has junit, espresso-core, test-core-ktx, ext-junit-ktx, mockk-android and irurueta test-utils.
- No file under `lib/src/main`, `app/src/main`, `lib/src/test`, `app/src/test` or `app/src/androidTest` uses
  `androidx.test.rule` or `androidx.test.runner`; only `lib/src/androidTest` does (19 files).
- `app/build.gradle.kts:126-130`: app `androidTestImplementation` entries; `rules` reached the app only through
  `project(":lib")`.
- `.github/workflows/develop.yml:111-123`: steps "Upload lint SARIF results" and "Upload app lint SARIF results"
  (`if: (!cancelled())`, `github/codeql-action/upload-sarif@v4`, files `lib/build/reports/lint-results-debug.sarif` and
  `app/build/reports/lint-results-debug.sarif`) fail with "Path does not exist" when Gradle stopped before `lint`.
- Docs: no page mentions the dependency configuration; no docs change expected.

## Implementation steps

### Group 1 (Parallelizable: yes)

- [x] Task 1. Move `androidx.test:rules` to the instrumentation classpath _(android)_
  - [x] Task 1.1. In `lib/build.gradle.kts`, replace `implementation(libs.androidx.rules)` with
    `androidTestImplementation(libs.androidx.rules)`, placed with the other `androidTestImplementation` lines.
- [x] Task 2. Skip the SARIF uploads when the report does not exist
  - [x] Task 2.1. In `.github/workflows/develop.yml`, change the `if:` of both "Upload lint SARIF results" and
    "Upload app lint SARIF results" to `if: (!cancelled()) && hashFiles('lib/build/reports/lint-results-debug.sarif') != ''`
    (and the `app/` path for the second), so the real test failure is not hidden by a "Path does not exist" error.

### Group 2 (Parallelizable: yes)

Depends on Group 1.

- [x] Task 3. Verify _(android)_
  - [x] Task 3.1. Run `./gradlew :app:dependencies --configuration debugRuntimeClasspath` and
    `./gradlew :lib:dependencies --configuration debugRuntimeClasspath` (delegate to `iru-gate-runner`); confirm no
    `androidx.test` artifact is listed.
  - [x] Task 3.2. Run `./gradlew :lib:compileDebugAndroidTestKotlin :app:compileDebugAndroidTestKotlin :lib:compileDebugKotlin :app:compileDebugKotlin`
    (delegate to `iru-gate-runner`); confirm the 19 `lib/src/androidTest` files still compile. Optionally check with
    `dexdump` that `androidx.test.internal.platform.app.ActivityInvoker` is now defined in the app's androidTest APK.
  - [x] Task 3.3. If an emulator or device is connected, run `./gradlew :app:connectedDebugAndroidTest` and
    `:lib:connectedDebugAndroidTest`; confirm there is no `NoClassDefFoundError` in logcat and each smoke test takes a few
    seconds. If none is available, record it as not run locally; CI on the pull request is the check.
  - [x] Task 3.4. Run the lib unit suite with `./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug :app:lintDebug`
    (delegate to `iru-gate-runner`); confirm nothing regressed.
