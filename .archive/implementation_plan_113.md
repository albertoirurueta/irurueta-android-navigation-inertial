# Implementation plan: investigate the best GPS accuracy a device supports (#113)

## Task summary

Investigate what Android reports about a phone's GNSS receiver, whether anything better than the platform
position is reachable, and what RTK would need. Record it in `docs/modules/ROOT/pages/gnss-accuracy.adoc`
with one decision: (a) nothing to add, (b) the library exposes the detected capabilities, or (c) a better
position source is worth a new issue. No production code, setting or dependency.

Choices made with the user:
- Phone: the Pixel 7a (Android 17, API 37, Broadcom BCM4776) connected over wireless adb.
- No point with known coordinates: only the spread is measured, and the page says so.
- A temporary logger app, built outside the repository, collects the data, because the outdoor run has no
  adb connection and `dumpsys location` gives neither fix spread nor satellites in view.
- Raw logs hold the coordinates of the place measured: they are never committed or posted. Only relative
  figures (metres from the mean) and counts go into the repository.

Source: GitHub issue #113
Base branch: develop
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "`gnss-accuracy.adoc` lists every item above with its source (documentation page and API level, or measurement with phone model and Android version), and `./gradlew` builds of the docs site are not broken by it." | Task 3, Task 4, Task 6 |
| 2 | "The measured spread, the error when a known point was available, and the reported accuracy are given as numbers, with the number of fixes and the conditions." | Task 1, Task 2, Task 4 |
| 3 | "The decision is stated in one sentence with its reason; the parent issue has it; and for (b) or (c) the follow-up issue exists and is linked from the page." | Task 5 |
| 4 | "The diff of this issue contains no file under `lib/src/main` or `app/src/main` and no change of `gradle/libs.versions.toml`." | Task 6 |
| 5 | "`./gradlew :lib:testDebugUnitTest` and `./gradlew :lib:lintDebug` pass, and no dependency was added to `gradle/libs.versions.toml`." | Task 6 |

## Current code state

- `processors/external/GlobalPositionFixMeasurement.kt`: a global fix carries a covariance; nothing in the
  library looks at the receiver.
- `LocationService.kt` (lib): fused provider of Play services, or `LocationManager`'s `FUSED_PROVIDER`.
- No `GnssStatus`, `GnssCapabilities` or `GnssMeasurement` use anywhere in `lib` or `app`.
- #116 (adapter from `Location`, sigma = accuracy / 1.510) and #120 (device walks) consume the result.
- Docs: `docs/modules/ROOT/nav.adoc`, "Pose (6DoF)" list; build with `npm run build` in `docs/`.
- Already read from `dumpsys location` on the Pixel 7a: capabilities include `MEASUREMENTS`,
  `NAVIGATION_MESSAGES`, `ACCUMULATED_DELTA_RANGE`, `SATELLITE_PVT`, `MEASUREMENT_CORRECTIONS`; signal types
  cover L1/E1/B1 and L5/E5a/B2a (dual frequency).

## Implementation steps

### Group 1 — Data collection and documentation research (Parallelizable: yes)

- [x] Task 1. Temporary GNSS logger in the scratchpad, installed on the phone _(android)_
  - [x] Task 1.1. Standalone Gradle app outside the repository (no file of the repository changes), no
        dependency beyond the Android framework, foreground service of type `location` so the run goes on
        with the screen off.
  - [x] Task 1.2. Log to CSV in app storage: `GnssCapabilities` (API level checked per method);
        `LocationManager` `GPS_PROVIDER` and `FUSED_PROVIDER` fixes at 1 Hz (elapsed realtime, latitude,
        longitude, altitude, horizontal and vertical accuracy, speed, bearing); `GnssStatus` per satellite
        (constellation, svid, carrier frequency, C/N0, used in fix); `GnssMeasurementsEvent` with full
        tracking off (carrier frequency, ADR state and uncertainty, pseudorange rate).
  - [x] Task 1.3. Script in the scratchpad that computes, per provider: number of fixes, horizontal spread
        about the mean (RMS, 50 %, 68 %, 95 %), vertical spread, reported accuracy (median, range), share of
        fixes within their reported radius of the mean; satellites by constellation and band; SBAS in view
        and used; share of measurements with a valid ADR. Test it on a synthetic log first.
  - [x] Task 1.4. Install with adb, grant location, check indoors that rows are written.
- [x] Task 2. Outdoor run by the user: phone at rest, open sky, 10 minutes of fixes (start it, leave the
      phone, stop it), then reconnect so the log can be pulled with adb. Record conditions (sky view,
      weather, fix start). Analyse with the script of Task 1.3, then uninstall the logger.
- [x] Task 3. Documentation research, each item with page URL and API level
  - [x] Task 3.1. `GnssCapabilities`, `GnssStatus` (including `CONSTELLATION_SBAS`, `getCarrierFrequencyHz`),
        `GnssMeasurement` (ADR, state flags), `GnssMeasurementsEvent`, `GnssNavigationMessage`, `Location`
        (accuracy definition, altitude reference).
  - [x] Task 3.2. Whether the platform position uses dual frequency and SBAS and whether its accuracy
        reflects it; whether any public interface (fused provider priorities, `requestLocationUpdates`,
        measurement corrections) gives a better position without an external correction service.
  - [x] Task 3.3. RTK: correction stream (RTCM, NTRIP), base station or network service, solver, expected
        accuracy with a phone antenna (published studies, cited), and maintained libraries with their
        licence and last activity (for example RTKLIB and its Android derivatives).

### Group 2 — Write up and decide (Parallelizable: no — the page needs Group 1, the decision needs the page)

- [x] Task 4. New page `docs/modules/ROOT/pages/gnss-accuracy.adoc`, added to `nav.adoc` after
      `external-measurements.adoc`
  - [x] Task 4.1. Table of what the platform reports, each row with source: documentation and API level, or
        measurement on Pixel 7a, Android 17. Single or dual frequency stated. Items needing a receiver that
        is not available marked "not measured".
  - [x] Task 4.2. Measured figures with number of fixes and conditions; "only the spread was measured";
        no coordinates.
  - [x] Task 4.3. RTK section with citations; known limits (one phone, one place, one run).
  - [x] Task 4.4. Link from `external-measurements.adoc` and add an entry to `whats-new.adoc`.
- [x] Task 5. Decision and tracking
  - [x] Task 5.1. State decision (a), (b) or (c) in one sentence with its reason.
  - [x] Task 5.2. (Not needed: the decision is (a).) For (b) or (c): create the follow-up issue with `gh issue create` and link it from the page.
  - [x] Task 5.3. Add the decision to parent #88 as a comment.
  - [x] Task 5.4. Add the figures and known limits to "Known state" of `CLAUDE.md`.
- [x] Task 6. Verification
  - [x] Task 6.1. `npm run build` and `npm run validate:mermaid` in `docs/`.
  - [x] Task 6.2. `./gradlew :lib:testDebugUnitTest :lib:lintDebug` (through `iru-gate-runner`).
  - [x] Task 6.3. `git diff --stat develop`: nothing under `lib/src/main`, `app/src/main`, no
        `gradle/libs.versions.toml`; no coordinates in the diff; secret scan.
