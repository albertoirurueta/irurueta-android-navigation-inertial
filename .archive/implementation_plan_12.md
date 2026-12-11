# Implementation plan: harden multi-sensor synchronisation and sensor collection

## Task summary

The synced sensor collectors hide staleness (a held sample is stamped as if interpolated), starve and drop primary
samples when a secondary sensor is slow, run all sensor work and listener callbacks on the main thread with several
allocations per event, and have a number of smaller defects (attitude `copy()` loses the coordinate system, in-place
ENU/NED conversion corrupts x and y, counters never move, `start()`/`stop()` leak state). This plan fixes all eight
confirmed problems of the issue in the collectors layer and adapts the estimators and the sample app to callbacks that
no longer arrive on the main thread.

Choices made (open to challenge in review):
- **Policy: both, configurable, default unchanged.** `SyncPolicy.HOLD_LAST` (default, lowest latency, today's emit
  moment) emits at each primary sample and exposes the age of every held sample; `SyncPolicy.DELAY_AND_INTERPOLATE`
  (opt-in) delays a primary sample until every other sensor has a sample at or after it, bounded by
  `maxEmissionDelayNanoseconds`, then interpolates for real. When the bound is exceeded it emits with a held sample
  and the age reflects it, it never drops. This is the staleness/latency trade-off of Groves §5.5.
- **Delayed emission only stores primary timestamps.** The primary measurement itself is interpolated from its own
  queue at that timestamp, so the pending list is a preallocated ring of `Long`.
- **Age API.** `SyncedSensorMeasurement.sampleAgeNanoseconds(sensorType: SensorType): Long`: `0` for an exact or
  properly interpolated sample, `> 0` for a sample held from the past, `< 0` (`AGE_NOT_AVAILABLE = Long.MIN_VALUE`)
  when the sensor is not part of the measurement. Stored in a preallocated `LongArray`, copied by `copyFrom`.
- **Always retain the last sample per sensor.** Trimming never empties a queue (it keeps the newest sample and the
  newest one at or before the window start). Starvation therefore turns into a large, visible age instead of a drop.
- **Stalled sensors.** A sensor is stalled when its newest sample is older than
  `stalledSensorTimeoutNanoseconds` (default 1 s) at the moment any other sensor delivers. New fun interface
  `OnSensorStalledListener.onSensorStalledChanged(collector, sensorType, stalled)` fires on each transition only.
  Limitation (documented): detection piggybacks on other sensors' events, so it cannot fire if every sensor stops.
- **New options are `var` properties on the base collectors, not new constructor parameters** (`syncPolicy`,
  `maxEmissionDelayNanoseconds`, `stalledSensorTimeoutNanoseconds`, `stalledSensorListener`, `listenerHandler`), so
  the 11 + 6 concrete constructors keep their signatures. Setting a policy option while running throws
  `IllegalStateException`.
- **Threading.** Each collector owns a `HandlerThread` created in `start()` and quit in `stop()`; `registerListener` is
  called with its `Handler`. Listeners run on that thread. `listenerHandler` (opt-in, e.g. a main-thread `Handler`)
  makes the collector post a **copy** of the measurement per event (the opt-in path allocates, the default path does
  not), so a reused instance is never read by another thread while being rewritten.
- **Allocation removal.** The per-event `createSensorMeasurement` allocation, the `putIfAbsent(LinkedList())` and the
  queue nodes are replaced by per-sensor `ArrayDeque`s created in `start()` and a per-sensor free list of measurement
  instances recycled when samples leave the window. The nullable `Float?` bias fields of the public measurement
  classes still box on assignment: removing that needs a public API change and is out of scope; recorded in the PR.
- **`startTimestamp` stays informational** (documented as such, not used to discard events). Discarding events older
  than a caller-supplied start could silently drop valid data for callers that sync several collectors.
- **Out-of-order events** are inserted in timestamp order when inside the window and discarded (and counted in
  `numberOfDiscardedMeasurements`) when older than the window.
- **`SyncedSensorCollector` gets transitional non-abstract hooks** so Group 3 compiles before the 11 subclasses are
  migrated in Group 4; Task 8 removes them.
- **Behaviour change to flag in the changelog:** estimator listeners now run on the collector thread instead of the
  main thread.

Source: GitHub issue #12
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "With a 400 Hz gyroscope and a 5 Hz second sensor, no primary sample is dropped." | Task 7, Task 8 |
| 2 | "Listeners are not invoked on the main thread unless requested." | Task 5, Task 6, Task 7, Task 9 |
| 3 | "The new tests pass." | Task 1 to Task 9, Task 11 |
| 4 | derived: the held-sample staleness policy is documented, configurable and the age is exposed | Task 4, Task 7, Task 10 |
| 5 | derived: the last sample per sensor is always retained and a stalled sensor is reported through a callback | Task 7 |
| 6 | derived: no per-event measurement/queue allocation in the default path | Task 6, Task 7, Task 8 |
| 7 | derived: `AttitudeSensorMeasurement.copy()` preserves NED, `equals`/`hashCode` include the coordinate system | Task 1 |
| 8 | derived: in-place `toNed(m)`/`toEnu(m)` yields the same result as a separate output | Task 2 |
| 9 | derived: counters update, `stop()` clears the buffer, failed `start()` leaves nothing registered | Task 6, Task 7 |
| 10 | derived: stale `headingAccuracy` and mutating `dotProduct` are fixed | Task 1, Task 3 |
| 11 | derived: KDoc, Antora docs and `CHANGELOG.md` describe policy, threading, lifecycle and API changes | Task 10 |

## Current code state

Paths are relative to `lib/src/main/java/com/irurueta/android/navigation/inertial`. Stack: Kotlin, Gradle Kotlin DSL,
`android-library` with sample app `app/`, JUnit 4, no UI work in `lib/`.

- `collectors/SyncedSensorCollector.kt` (300 lines): `buffer: MutableMap<Int, Queue<SensorMeasurement<*>>>`; the
  `sensorEventListener` creates a measurement per event via abstract `createSensorMeasurement(event)`, does
  `buffer.putIfAbsent(sensorType, LinkedList())`, `trimBuffer(timestamp)` (every queue trimmed by the newest event of
  any sensor, can empty a queue), and calls abstract `processSyncedSample(ts)` only when the primary sensor delivers.
  `start()` registers without a `Handler`, ANDs the results and keeps earlier registrations on failure; `stop()`
  resets counters only. `numberOfProcessedMeasurements`, `mostRecentTimestamp` are never incremented; `startTimestamp`
  is only stored. `running` and `buffer` are unsynchronised.
- 11 concrete collectors in `collectors/*SyncedSensorCollector.kt` (e.g.
  `AccelerometerAndGyroscopeSyncedSensorCollector.kt`): own the queues' types, interpolators, a reused `measurement`,
  `createSensorMeasurement` and `processSyncedSample`. `processSyncedSample` returns `false` when a queue is empty, which
  is the starvation path; with `interpolationEnabled = false` it uses `findClosest`.
- `collectors/SensorCollector.kt` (225 lines) + 6 single-sensor collectors: `registerListener(listener, sensor,
  delay)` without `Handler`; counters are updated here; `stop()` returns early on a null sensor path only through
  `sensor` (fine) but does not guard re-entry.
- `collectors/interpolators/SensorMeasurementInterpolator.kt:101-108`: with no later sample copies the previous one
  and sets `timestamp = target` (zero-order hold, age lost). `findPreviousAndNextMeasurements` is a linear scan.
- `collectors/measurements/SensorMeasurement.kt`: `copyFrom` copies `timestamp`, `accuracy` only.
  `AttitudeSensorMeasurement.copyFrom` copies attitude, `headingAccuracy`, `sensorType`, not `sensorCoordinateSystem`;
  `equals`/`hashCode` ignore it. `SyncedSensorMeasurement` has only `timestamp`.
- `collectors/converters/*SensorMeasurementCoordinateSystemConverter.kt` (accelerometer, gyroscope, magnetometer,
  gravity): `internalConvert` writes `output.ax = input.ay; output.ay = input.ax`, wrong when `output === input`.
- `collectors/converters/AttitudeSensorEventMeasurementConverter.kt:58-60`: `headingAccuracy` only set when
  `values.size > 4`.
- `QuaternionHelper.kt:34-35`: `dotProduct` calls `normalize()` on both arguments.
- Consumers of the synced collectors: `estimators/attitude/{DoubleFusedGeomagnetic,KalmanAbsolute,KalmanRelative,
  FusedGeomagnetic,LeveledRelative,Geomagnetic}AttitudeEstimator.kt` and `estimators/pose/{Local,EcefAbsolute,
  Relative}PoseEstimator.kt`, plus the sample app activities.
- Tests: `lib/src/test/.../collectors/*CollectorTest.kt` (one per collector), `converters/`, `interpolators/`,
  `measurements/`, `QuaternionHelperTest.kt`. The #11 plan (`.archive/implementation_plan_11.md`) is the precedent
  for this package.
- Docs: `docs/modules/ROOT/pages/sensor-collectors.adoc` ("Synced collectors", about line 63), `architecture.adoc`.

## Implementation steps

### Group 1: independent defect fixes (Parallelizable: yes)

Disjoint main files and disjoint test files: Task 1 owns the `*SensorMeasurementTest` files and the attitude event
converter test; Task 2 owns the `*CoordinateSystemConverterTest` and synced-measurement test files; Task 3 owns
`QuaternionHelperTest.kt`.

- [x] Task 1. Fix measurement copy/equality and stale heading accuracy _(android)_ — SensorMeasurement/AttitudeSensorMeasurement tests, converter test (100% line coverage; SensorMeasurement 93.75%), no new Lint issues.
  - [x] Task 1.1. `collectors/measurements/SensorMeasurement.kt`: copy `sensorCoordinateSystem` in `copyFrom`.
  - [x] Task 1.2. `AttitudeSensorMeasurement.kt`: copy the coordinate system in `copyFrom` and include it in `equals`
    and `hashCode`. Audit `Accelerometer`, `Gyroscope`, `Magnetometer`, `Gravity` `SensorMeasurement.kt` for the same
    omission and fix any found.
  - [x] Task 1.3. `AttitudeSensorEventMeasurementConverter.kt`: set `result.headingAccuracy = null` when
    `values.size <= 4` in the `convert(event, result)` overload.
  - [x] Task 1.4. Tests: `AttitudeSensorMeasurementTest` (NED attitude `copy()`/`copyFrom`/constructor keeps NED;
    equals/hashCode differ by system), the other four measurement tests (same property), and
    `AttitudeSensorEventMeasurementConverterTest` (a 5-value event followed by a 4-value event into the same result
    resets `headingAccuracy`).
- [x] Task 2. Make ENU/NED conversion safe when input and output are the same object _(android)_ — converter tests (100% line coverage), no new Lint issues.
  - [x] Task 2.1. In the accelerometer, gyroscope, magnetometer and gravity `*CoordinateSystemConverter.kt`, read all — implemented in 4 converters.
    input fields into locals before writing the output (bias, hard-iron fields included), e.g.
    `val ax = input.ax; val ay = input.ay; output.ax = ay; output.ay = ax`.
  - [x] Task 2.2. Check `AttitudeSensorMeasurementCoordinateSystemConverter`, `ENUtoNEDConverter` and the — checked: attitude, ENUtoNEDConverter and synced classes already alias-safe (synced copyFrom replaces nested measurements with copies); no change.
    `toNed(result)`/`toEnu(result)` methods of the 11 synced measurement classes for `result === this` aliasing; fix
    any found.
  - [x] Task 2.3. Tests (converter tests and synced measurement tests only): for each converter, — tests added to 5 converter tests and AccelerometerAndGyroscopeSyncedSensorMeasurementTest.
    `toNed(m, m)` equals `toNed(m, copyOfM)`, and ENU→NED→ENU in place restores the original.
- [x] Task 3. Make `QuaternionHelper.dotProduct` non-mutating _(android)_ — implemented, tests added.
  - [x] Task 3.1. Compute the normalised dot product from the components and norms without calling `normalize()` on
    the arguments; keep the returned value identical for unit quaternions. Check every caller (grep `dotProduct`)
    does not rely on the mutation (the slerp hemisphere handling in the interpolator is a known caller).
  - [x] Task 3.2. `QuaternionHelperTest.kt`: arguments are unchanged after the call; result equals the old value for
    non-unit inputs.

### Group 2: building blocks (Parallelizable: yes)

Task 4 touches interpolators, `SyncedSensorMeasurement` and a new enum; Task 5 adds a new class only.

- [x] Task 4. Sample-age support in interpolation and synced measurements _(android)_ -- SyncPolicy.kt, SensorMeasurementInterpolator.kt, SyncedSensorMeasurement.kt (AGE_NOT_AVAILABLE in companion); 7 interpolator tests in AccelerometerSensorMeasurementInterpolatorTest, 2 in AccelerometerAndGyroscopeSyncedSensorMeasurementTest; changed classes fully line-covered by unit tests, lint clean.
  - [x] Task 4.1. New `collectors/SyncPolicy.kt` enum `HOLD_LAST`, `DELAY_AND_INTERPOLATE` with KDoc explaining the
    latency/staleness trade-off.
  - [x] Task 4.2. `SensorMeasurementInterpolator.kt`: add an allocation-free
    `interpolateWithAge(measurements, targetNanoSeconds, result): Long` that returns the sample age (`0` when
    interpolated or exact, `target - heldTimestamp` when held from the past, `0` when only a later sample exists and it
    is used, `AGE_NOT_AVAILABLE` when there are no samples). Keep `interpolate` and `findClosest` working. Add the
    same age to the `findClosest` path through a sibling `findClosestWithAge`.
  - [x] Task 4.3. `SyncedSensorMeasurement.kt`: `sampleAgeNanoseconds(sensorType: SensorType): Long`, an internal
    setter, a preallocated `LongArray` indexed by `SensorType.ordinal`, copied in `copyFrom`, defaulting to
    `AGE_NOT_AVAILABLE`; include nothing in `equals` beyond what exists today.
  - [x] Task 4.4. Tests: five interpolator tests (age for interpolated, held, only-later, empty) and a
    `SyncedSensorMeasurementTest`-style test through one concrete measurement (`copy()` preserves ages).
- [x] Task 5. Dedicated callback thread helper _(android)_ -- SensorCallbackThread.kt (post returns Boolean, factory only invoked when a handler is set), SensorCallbackThreadTest (8 Robolectric tests); JaCoCo reports 0% for Robolectric-run classes in this project (same for SensorDelay), lint clean.
  - [x] Task 5.1. New `collectors/SensorCallbackThread.kt` (internal): `start()` creates a `HandlerThread`
    (`"<name>-sensors"`), `handler` exposes its `Handler`, `stop()` calls `quitSafely()` and joins with a short
    timeout; idempotent; `isRunning`.
  - [x] Task 5.2. Optional delivery helper `post(listenerHandler, runnableFactory)` used by Tasks 6 and 7 for the
    opt-in copy-and-post path, so the logic lives once.
  - [x] Task 5.3. `SensorCallbackThreadTest.kt` (Robolectric or plain JVM as the other tests do): start/stop, double
    start, stop without start, handler runs work off the calling thread.

### Group 3: collector hardening (Parallelizable: yes)

`SensorCollector.kt` and `SyncedSensorCollector.kt` are different files; tests are the per-sensor collector tests
(Task 6) and a new `SyncedSensorCollectorTest.kt` (Task 7). Task 7 keeps the old abstract hooks working through
transitional defaults so the build stays green until Task 8.

- [x] Task 6. Harden `SensorCollector` (single sensor) _(android)_
  - Done: SensorCollector.kt (+ SensorCallbackThread self-stop guard), 17 collector tests adapted (Robolectric, 4-arg registerListener), new tests in Accelerometer/GyroscopeSensorCollectorTest. 98.4% line / 83.3% branch unit coverage, 0 new lint issues.
  - [x] Task 6.1. Own a `SensorCallbackThread`; `registerListener(listener, sensor, delay, handler)`; start it in
    `start()`, stop it in `stop()`.
  - [x] Task 6.2. Lifecycle: `start()` does nothing and returns `false` when already running; a failed registration
    leaves nothing registered and `running = false`; `stop()` always unregisters, resets counters and `running` even
    when called twice; `running`, `numberOfProcessedMeasurements`, `mostRecentTimestamp` are `@Volatile`.
  - [x] Task 6.3. Add `var listenerHandler: Handler? = null`: when set, listener calls are posted with a copy of the
    measurement; when null they run on the collector thread. Document that `measurement` is reused in the null case.
  - [x] Task 6.4. Tests (in `SensorCollectorTest`-style via `AccelerometerSensorCollectorTest` and one more sensor):
    registration uses a handler, failed start unregisters, double stop, counters, opt-in handler receives copies.
- [x] Task 7. Rework `SyncedSensorCollector` _(android)_
  - Done: SyncedSensorCollector.kt, SensorMeasurement.copyFromUntyped (internal), new SyncedSensorCollectorTest (27 tests), consumer tests adapted. 100% line / 97.2% branch unit coverage, 0 new lint issues. lib/build.gradle.kts: isIncludeNoLocationClasses so Robolectric tests count in coverage.
  - [x] Task 7.1. Storage: per-sensor `ArrayDeque<SensorMeasurement<*>>` created in `start()` (no `putIfAbsent`), plus a
    per-sensor free list; `trimBuffer` recycles instances, never empties a queue and keeps the newest sample at or
    before the window start; samples inserted in timestamp order, older-than-window discarded and counted.
  - [x] Task 7.2. Template hooks replacing per-event allocation: `protected open fun newSensorMeasurement(sensorType:
    Int): SensorMeasurement<*>?` and `protected open fun updateSensorMeasurement(event, measurement): Boolean`, both
    with transitional defaults that delegate to the old `createSensorMeasurement`.
  - [x] Task 7.3. `protected fun <T : SensorMeasurement<T>> syncSample(sensorType, queue, interpolator, target, result)`:
    applies `interpolationEnabled`, calls the age-aware interpolator methods, stores the age in `measurement` and
    returns whether data exists. Subclasses call it per sensor in `processSyncedSample`.
  - [x] Task 7.4. `syncPolicy` (default `HOLD_LAST`), `maxEmissionDelayNanoseconds` (default equal to
    `windowNanoseconds`): in `DELAY_AND_INTERPOLATE`, primary timestamps go into a preallocated `LongArray` ring; after
    each event emit every pending timestamp for which all other sensors have a sample at or after it, or whose wait
    exceeds the bound; emit in order, never drop.
  - [x] Task 7.5. Stall detection: `stalledSensorTimeoutNanoseconds` (default 1 s), `stalledSensorListener`, fun
    interface `OnSensorStalledListener`; transitions only, evaluated per event for every other sensor; cleared on the
    next sample or on `stop()`.
  - [x] Task 7.6. Counters: increment `numberOfProcessedMeasurements` per emitted synced measurement; set
    `mostRecentTimestamp` to the newest timestamp of any accepted event; document `startTimestamp` as informational.
  - [x] Task 7.7. Lifecycle and threads: own a `SensorCallbackThread`; register with its `Handler`; guard state with a
    lock (`running` and counters `@Volatile`, buffer mutations inside `synchronized(lock)`); `start()` clears the
    buffer, and on any failed registration unregisters the sensors already registered, stops the thread and leaves
    `running = false`; `stop()` always unregisters, clears buffer, pending ring, ages and stalled flags, resets
    counters; `listenerHandler` opt-in with copies, as in Task 6.3.
  - [x] Task 7.8. New `SyncedSensorCollectorTest.kt` using a small test subclass driven by synthetic events:
    - 400 Hz gyroscope plus 5 Hz second sensor: every primary event emits (acceptance criterion 1), with growing
      age in `HOLD_LAST`;
    - `DELAY_AND_INTERPOLATE`: values match a linear ground-truth signal, age `0`, emission delayed by at most the
      bound, and a stopped secondary sensor falls back to hold without dropping;
    - held-sample age exposed; stalled callback fires once per transition and clears;
    - counters and `mostRecentTimestamp`; restart with a stale buffer produces no old samples;
    - out-of-order and duplicate timestamps; partial-registration failure leaves no listener registered;
    - listeners run off the main thread by default and on the supplied handler when requested.

### Group 4: migrate the concrete synced collectors (Parallelizable: yes)

- [x] Task 8. Migrate the 11 `*SyncedSensorCollector` classes and remove the transitional hooks _(android)_ — 11 collectors + base migrated; 11 collector tests + SyncedSensorCollectorTest updated (901 tests green); unit line coverage 100% (branch 95-97%) for all 12 classes; 0 new Lint issues (Detekt/Spotless/ktlint not wired); lib and app unit suites green.
  - [x] Task 8.1. In each of `AccelerometerAndGyroscope`, `AccelerometerAndMagnetometer`,
    `AccelerometerGravityAndGyroscope`, `AccelerometerGravityAndMagnetometer`,
    `AccelerometerGravityGyroscopeAndMagnetometer`, `AccelerometerGyroscopeAndMagnetometer`,
    `AttitudeAccelerometerAndGyroscope`, `AttitudeAndAccelerometer`, `GravityAndGyroscope`, `GravityAndMagnetometer`,
    `GravityGyroscopeAndMagnetometer` `SyncedSensorCollector.kt`: implement `newSensorMeasurement` and
    `updateSensorMeasurement` using the existing event converters' `convert(event, result)` overloads, and rewrite
    `processSyncedSample` on top of `syncSample`, filling `measurement` ages. Replace `Queue` casts by the base's
    typed queues.
  - [x] Task 8.2. Remove `createSensorMeasurement` and the transitional defaults from the base class; update the KDoc. (Done: hooks abstract, `bufferedSamples` typed accessor added, `copyFromUntyped` removed.)
  - [x] Task 8.3. Update each collector's `*SyncedSensorCollectorTest.kt` for the new hooks and add one assertion per
    class that `measurement.sampleAgeNanoseconds(...)` is set for every sensor it contains. Run the tests of all 11 in
    one `iru-gate-runner` call (`--tests '*SyncedSensorCollectorTest'`).

### Group 5: consumers (Parallelizable: yes)

- [x] Task 9. Adapt estimators and sample app to off-main-thread callbacks _(android)_ — 9 estimators (@Volatile on listeners, `running`, Kalman state; pose `stop()` now clears `running`), 14 app activities + new EuclideanTransformation3DCopy.kt (copy and `runOnUiThread`); 481 estimator tests + 3 strengthened stop tests and app unit tests green; changes are annotations/one-line so coverage unchanged; no new Lint issues (Detekt/Spotless not wired).
  - [x] Task 9.1. Audit the 9 estimators for assumptions of main-thread callbacks (shared mutable state between
    `start()`/`stop()` and listener, `Handler`/`Looper` use); make shared fields `@Volatile` or synchronise where
    needed; keep their public signatures.
  - [x] Task 9.2. Audit the `app/` activities that update views, the GL surface or Compose state from estimator
    listeners; marshal to the UI thread (`runOnUiThread`/`Handler(Looper.getMainLooper())`) at the app boundary.
  - [x] Task 9.3. Compile `:lib` and `:app`, run the `estimators` unit tests, fix tests that assumed a main-thread
    callback.

### Group 6: documentation and verification (Parallelizable: no — Task 11 validates everything Tasks 1 to 10 produce)

- [x] Task 10. Documentation _(no tag)_ -- KDoc audited (collectors already documented; thread-model note added to 16 estimators), sensor-collectors.adoc and architecture.adoc updated, CHANGELOG updated; dokkaGenerate and Antora build pass.
  - [x] Task 10.1. Complete KDoc for every new or changed public symbol (`SyncPolicy`, age API, stall listener,
    `listenerHandler`, new options, lifecycle guarantees, thread model, `startTimestamp` note).
  - [x] Task 10.2. Run `/iru-update-docs` for `docs/modules/ROOT/pages/sensor-collectors.adoc` (policy equations: linear
    interpolation `x(t) = x0 + (t - t0)/(t1 - t0) (x1 - x0)`, hold age `t - t0`, latency bound, retention rule, stalled
    detection, threading, lifecycle) and `architecture.adoc` (threading note); cite Groves §5.5.
  - [x] Task 10.3. `CHANGELOG.md` under `[Unreleased]`: Added (`SyncPolicy`, sample age, stalled listener,
    `listenerHandler`, discarded counter), Changed (callbacks off the main thread, held samples are retained, behaviour of
    `copy()`), Fixed (items 4 to 8), Removed (`createSensorMeasurement` hook for subclass authors).
- [x] Task 11. Final verification _(android)_
  - [x] Task 11.1. Delegate to `iru-gate-runner`: `:lib:testDebugUnitTest --tests '*collectors*'`, then
    `'*estimators*'`, then the full `:lib:testDebugUnitTest`; report failures only.
  - [x] Task 11.2. `./gradlew :lib:compileDebugKotlin :app:compileDebugKotlin`, `:lib:lintDebug`, coverage of the changed
    classes at or above 80 %, license headers on new files, KDoc audit.
  - [x] Task 11.3. (NOT executed by the agent: manual device step left for the user to run and note in the PR description) Manual, not automated: on a device, run a synced collector in both policies, confirm the age values
    and stalled callback while covering a sensor, and note the result in the PR description.
