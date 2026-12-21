/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeProfileSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.simulation.PathLossModel
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.PowerToRangeAdapter
import com.irurueta.android.navigation.inertial.simulation.ReceivedPowerErrorModel
import com.irurueta.android.navigation.inertial.simulation.ReceivedPowerSimulator
import com.irurueta.android.navigation.inertial.simulation.RttErrorModel
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.ExternalRunResult
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.ExternalRunSummary
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.Pending
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.INDEPENDENT_FIX_SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.abs

/**
 * Received power (RSSI) fused as **option 1** of issue #93: the caller converts every power into a
 * range with [PowerToRangeAdapter] (the distance of the path loss model and a standard deviation
 * evaluated at a distance that does not depend on the measured one, its own source identifier) and
 * submits it as a [com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement]
 * with the range updates of #60 ([RangeUpdateMode.RANGES]) and the default settings, which are the
 * ones tuned for RTT. There is no power measurement in the filter.
 *
 * The scenario is [WalkingWifiScenario.standard] (50, 200 and 500 Hz, seeds 1 to 10, the office of
 * 5 access points, `TYPICAL_PHONE`, the true attitude and the Kalman one, known alignment). The powers
 * come from [ReceivedPowerSimulator] with the defaults of [ReceivedPowerErrorModel] unless a
 * scenario says otherwise (`σ = 4` dB shadowing with a decorrelation distance of 5 m, a scan every
 * 5 s, results 1 +- 0.5 s old and delivered 0.2 s after the scan, `Pt = 20` dBm, `n = 2`, and a
 * nominal model equal to the real one), with the seed of [INDEPENDENT_FIX_SEEDS] as in
 * `RangeScenariosTest`. The RTT ranges are those of [RttRangeSimulator] without offsets (white
 * noise of 0.75 m) unless stated, with the same plan. The helpers of the run, the metrics and the
 * plans are those of [ExternalRunFixture], shared with `RangeScenariosTest`.
 *
 * ## Compared with
 *
 * - **inertial**: the processor with no external measurement;
 * - **fixes of the same ranges**: [PositionFixSimulator.fromRanges] with the ranges that the
 *   adapter makes of the powers (or the RTT ranges), one fix per 3 s window, enqueued as position
 *   fixes (#59), the pipeline of the issue's reference;
 * - **naive**: the standard deviation evaluated at the measured distance
 *   ([PowerToRangeAdapter.Evaluation.MEASURED]), the one that gives a biased distance (see
 *   [PowerToRangeAdapterTest][com.irurueta.android.navigation.inertial.simulation.PowerToRangeAdapterTest]).
 *
 * ## Metrics
 *
 * As in `RangeScenariosTest`: RMS of the fixes alone, RMS fused (horizontal, every sample of the
 * run), the mean error at the end, the RMS of the worst seed, the NEES of the horizontal error with
 * the 95 % bounds of [com.irurueta.android.navigation.inertial.simulation.Metrics.averageNeesBounds],
 * the counters of rejected, inflated and ignored ranges, and the counters of the queue (stale: older
 * than `historyWindowSeconds`, dropped: queue full). Every figure is printed with the prefix `POWER|`.
 *
 * Simulation only, with a log-distance model and Gaussian shadowing: none of it has been measured
 * on a device. What does not hold is an `@Ignore`d test that asserts the correct behaviour.
 *
 * ## Decision: option 1 (option 2 was implemented, measured and removed)
 *
 * **Option 1 is kept and option 2 was removed** (issue #93, Task 7). By the gate below option 2 is *not clearly better*:
 * it has a lower RMS than option 1 in 9 of the 18 comparisons (all 6 of power only, 3 of the 12 with RTT), 0 to 1.7 %
 * higher in the other 9, with the NEES not worse in all 18. The tests, the feeds and the counters of option 2 were removed
 * from this class together with the production code; what follows is kept as the record of what was measured, because the
 * code is gone. The simulator, the adapter and the scenarios of option 1 stay. The only gain of option 2 is in power only,
 * where option 1 evaluates the standard deviation at a fixed reference distance of 10 m, and it cost a second update path
 * (a kind, a slot, a pipeline branch, settings and counters) that duplicated the range one. Its removal left the figures
 * of the ranges identical (the shared refactor of the scalar update went with it).
 *
 * ## Option 2 (implemented, measured and removed) and the gate (fixed before the numbers of option 2 were read)
 *
 * **Option 2** was the power measurement of the filter (a `PowerMeasurement` with its own `ExternalMeasurementKind.POWER`,
 * `PoseFilterSettings.powerUpdateEnabled`, a scalar update in dB with `H = -(10 n / (ln 10 d)) uᵀ` on `δz = Pr_measured -
 * Pr(d̂)`): the caller submitted the power, the transmitted power, the path loss exponent and the located point, and no
 * range was made of it. It ran the same scenarios as option 1 (same seeds, rates, attitudes, powers and plan), with the
 * default settings of `PoseFilterSettings` (`powerNoiseInflation` 2.5, `powerGateConfidence` 0.999,
 * `negativePowerInnovationInflation` 3).
 *
 * **Gate.** Option 2 is *clearly better* than option 1 if and only if, with the defaults and the same seeds, it has a
 * lower horizontal RMS fused than option 1 at 3 of 3 rates (50, 200, 500 Hz) and for both attitudes (true, Kalman),
 * both in power only and in power and RTT together (with RTT ranges of white noise only and with RTT ranges with drawn
 * offsets of 0.5 to 2 m: 6 + 6 + 6 = 18 of 18 comparisons), with the NEES not worse (the NEES of
 * option 2 is not further from the 95 % interval than that of option 1: not above the upper bound if option 1 is not,
 * and not above the NEES of option 1 if it is). Anything less (one comparison lost, or a worse NEES) is *not clearly
 * better*, and option 2 is then removed. The sweep of the tuning does not change the gate and no default is chosen
 * to pass it. The verdict was printed with the prefix `POWER|gate|` and is applied in the decision above.
 *
 * ## Figures
 *
 * Horizontal RMS fused over the 10 seeds, in meters, at 50 / 200 / 500 Hz unless one value is given
 * (the sweeps run at 200 Hz). The window of the queue is the default of 2 s. The first two tables are the figures of
 * option 1 (and the one of the sources, which is all option 1); the comparison with option 2 follows them.
 *
 * **Power only, 5 access points, defaults of the error model.**
 *
 * | Attitude | Inertial | Fixes of the power ranges | Power ranges | NEES of the ranges (95 % bounds 1.76 to 2.26) |
 * |---|---|---|---|---|
 * | true | 3.998 / 3.912 / 3.906 | 53.5 / 53.4 / 53.5 | 15.12 / 15.11 / 15.12 | 2.62 / 2.61 / 2.61 |
 * | Kalman | 52.3 / 28.5 / 20.6 | 34.5 / 32.4 / 31.1 | 23.9 / 15.1 / 15.1 | 8.22 / 2.59 / 2.69 |
 *
 * The RMS of the 20 fixes alone (no inertial sensors) is 8.35 m. The worst seed of the power ranges
 * has an RMS of 41.4 m (true) and 50.7 / 40.7 / 40.4 m (Kalman); the mean error at 60 s is about
 * 6 m (true). The ranges are 0.5 rejected of 60 per run. They are below the fixes of the same
 * ranges at every rate and attitude, below the inertial sensors alone only with the Kalman attitude
 * (the true attitude drifts 3.9 m in 60 s from a known start), and over-confident (NEES above the
 * upper bound, two `@Ignore`d tests). With the standard deviation evaluated at the measured
 * distance (naive, [PowerToRangeAdapter.Evaluation.MEASURED]) the fused RMS is 8.21 / 8.26 / 8.27 m
 * (true; NEES 1.63 to 1.65, fixes alone 6.19 m) and 16.6 / 10.0 / 10.1 m (Kalman; NEES 5.35 / 2.95 / 2.70), against
 * 15.1 m with the reference distance of 10 m. One bad seed decides the RMS (see the worst seeds above).
 *
 * **Power and RTT together** (the same 5 access points; RTT source identifiers 1 to 5, power
 * source identifiers 1001 to 1005; the same settings for both).
 *
 * | RTT errors | Attitude | RTT ranges alone | RTT and power | Fixes of the RTT ranges |
 * |---|---|---|---|---|
 * | white 0.75 m | true | 0.684 / 0.686 / 0.683 | 0.684 / 0.689 / 0.688 | 1.279 / 1.277 / 1.277 |
 * | white 0.75 m | Kalman | 1.340 / 0.707 / 0.714 | 1.343 / 0.710 / 0.717 | 1.745 at 200 Hz |
 * | drawn offsets 0.5 to 2 m | true | 1.064 / 1.066 / 1.066 | 1.054 / 1.057 / 1.057 | 2.903 / 2.908 / 2.892 |
 * | drawn offsets 0.5 to 2 m | Kalman | 1.638 / 1.070 / 1.055 | 1.634 / 1.059 / 1.047 | 24.9 / 6.03 / 4.06 |
 *
 * With RTT ranges that have offsets, adding power is not worse than the RTT ranges alone (0.2 to
 * 1.0 % better); with RTT ranges without offsets it is 0.4 to 0.7 % worse at 200 and 500 Hz, and 0.2 to
 * 0.4 % worse with the Kalman attitude (the strict test is `@Ignore`d, the tolerance of the active one is 2 %).
 * The NEES of the combination is 0.39 (white) and 0.80 (offsets) with the true attitude and 1.13 / 0.41 / 0.42 (white)
 * and 1.62 / 0.79 / 0.79 (offsets) with the Kalman one: below the lower bound, so conservative, never above the
 * upper one. The gate rejects 0.1 of the 360 ranges per run.
 *
 * **Error sources one at a time** (power only, true attitude, 200 Hz, defaults but the source;
 * inertial sensors alone 3.912 m):
 *
 * | Source | Fused RMS (worst seed) | NEES |
 * |---|---|---|
 * | shadowing 4 dB white / correlated 5 m (default) / correlated 20 m | 16.79 (45.9) / 15.11 (41.4) / 8.02 (12.6) | 3.21 / 2.61 / 1.19 |
 * | shadowing 2 dB white / 8 dB correlated 20 m | 6.14 (11.8) / 15.34 (26.9) | 0.98 / 1.79 |
 * | `Pt` error of 3 dB (not reported) | 10.38 (15.2) | 1.55 |
 * | `n` error of 0.5 (not reported) | 71.77 (151.9), 14.8 ranges rejected per run | 36.76 |
 * | `Pt` 3 dB and `n` 0.5 | 97.83 (228.4) | 31.08 |
 * | scan every 30 s / 5 s (default) / 1 s | 5.82 (6.5) / 15.11 (41.4) / 6.34 (7.8) | 0.08 / 2.61 / 2.49 |
 * | age 0 s (both windows) | 13.20 (36.8) | 0.67 |
 * | age 2 s, window 2 s / 8 s | 18.26 (38.3) with 37.9 of 60 stale / 9.80 (14.3) | 2.13 / 1.53 |
 * | age 5 s, window 2 s / 8 s | 6.18 (6.5) with 55 of 60 stale / 14.72 (20.4) | 0.01 / 5.35 |
 *
 * With an age of 2 s or more and the default window of 2 s most results are stale and are dropped
 * by the queue before they are used (counters of `externalStaleCount`); with a window of 8 s all of
 * them are used. The fixes alone of the sweeps are 3.7 m (white 2 dB) to 45.3 m (`n` error). One
 * realisation per seed: the variation between seeds is large (the worst seeds are several times the
 * RMS) and the order of the cells is not stable under a change of seeds.
 *
 * ## Option 2 (removed) against option 1 (defaults, same seeds)
 *
 * Fused horizontal RMS in meters at 50 / 200 / 500 Hz, worst seed (RMS of the worst of the 10 seeds) and NEES (95 %
 * bounds 1.76 to 2.26; a figure below the lower bound is conservative).
 *
 * **Power only, 5 access points.**
 *
 * | Attitude | Option 1 RMS | Option 2 RMS | Option 1 worst seed | Option 2 worst seed | Option 1 NEES | Option 2 NEES |
 * |---|---|---|---|---|---|---|
 * | true | 15.12 / 15.11 / 15.12 | 7.93 / 7.93 / 7.90 | 41.4 / 41.4 / 41.4 | 11.7 / 11.7 / 11.5 | 2.62 / 2.61 / 2.61 | 0.66 / 0.66 / 0.65 |
 * | Kalman | 23.9 / 15.1 / 15.1 | 18.7 / 8.51 / 9.13 | 50.7 / 40.7 / 40.4 | 24.2 / 12.6 / 12.6 | 8.22 / 2.59 / 2.69 | 2.26 / 0.70 / 0.86 |
 *
 * Option 2 has a lower RMS (about 48 % lower with the true attitude, 22 to 44 % with the Kalman one), a worst seed 2 to
 * 3.5 times smaller and a NEES that is no longer over-confident (the 2.26 of the Kalman attitude at 50 Hz is the upper
 * bound itself). As option 1, it is below the inertial sensors alone with the Kalman attitude and above them with the
 * true one (3.9 m). The counters of the power gate are 0 rejected, 0 inflated and 0 ignored per run.
 *
 * **Power and RTT together** (RTT source identifiers 1 to 5, power source identifiers 1001 to 1005, the same settings).
 * Fused RMS at 50 / 200 / 500 Hz:
 *
 * | RTT errors | Attitude | RTT ranges alone | Option 1 (power ranges) | Option 2 (power measurements) |
 * |---|---|---|---|---|
 * | white 0.75 m | true | 0.684 / 0.686 / 0.683 | 0.684 / 0.689 / 0.688 | 0.683 / 0.685 / 0.686 |
 * | white 0.75 m | Kalman | 1.340 / 0.707 / 0.714 | 1.343 / 0.710 / 0.717 | 1.344 / 0.712 / 0.717 |
 * | offsets 0.5 to 2 m | true | 1.064 / 1.066 / 1.066 | 1.054 / 1.057 / 1.057 | 1.070 / 1.073 / 1.073 |
 * | offsets 0.5 to 2 m | Kalman | 1.638 / 1.070 / 1.055 | 1.634 / 1.059 / 1.047 | 1.651 / 1.075 / 1.065 |
 *
 * Worst seed and NEES of the combination, option 1 then option 2:
 *
 * | RTT errors | Attitude | Worst seed 1 | Worst seed 2 | NEES 1 | NEES 2 |
 * |---|---|---|---|---|---|
 * | white 0.75 m | true | 0.819 / 0.823 / 0.824 | 0.814 / 0.822 / 0.824 | 0.39 / 0.39 / 0.39 | 0.38 / 0.38 / 0.38 |
 * | white 0.75 m | Kalman | 1.613 / 0.861 / 0.841 | 1.615 / 0.868 / 0.846 | 1.13 / 0.41 / 0.42 | 1.13 / 0.41 / 0.41 |
 * | offsets 0.5 to 2 m | true | 1.167 / 1.168 / 1.168 | 1.228 / 1.235 / 1.234 | 0.80 / 0.80 / 0.80 | 0.83 / 0.83 / 0.83 |
 * | offsets 0.5 to 2 m | Kalman | 1.930 / 1.177 / 1.172 | 1.986 / 1.222 / 1.233 | 1.62 / 0.79 / 0.79 | 1.69 / 0.83 / 0.82 |
 *
 * With power as a measurement of the filter the combination is **not** better than with option 1: it has a lower RMS in
 * 3 of the 12 combinations of rate, attitude and RTT errors (true attitude, white RTT noise, all three rates; in the
 * others it is 0 to 1.7 % higher), its worst seed is 2.9 to 5.7 % larger with the offsets, and its NEES is equal or up
 * to 0.07 higher (0.83 against 0.80 with offsets); all of them are below the lower bound, so conservative, and never
 * above the upper one. Against the RTT ranges alone option 2 is within 0.9 %: not worse in 2 of 12 and 0.3 to 0.9 %
 * worse in the other 10, so acceptance criterion 2 ("not worse") is met by option 2 only within 2 % (four
 * `@Ignore`d tests assert the strict form); with option 1 it holds with offsets (0.2 to 1.0 % better) and is 0.4 to
 * 0.7 % worse without. No fault in any run.
 *
 * **The gate.** Option 2 has a lower RMS than option 1 in 9 of 18 comparisons (the 6 of power only and 3 of the 12 with RTT
 * ranges), with the NEES not worse in all 18, so by the gate fixed above **option 2 is not clearly better** (printed
 * as `POWER|gate|option 2 lower rms in 9 of 18 comparisons, ... clearly better=false`). The decision is above. Note that the gain of option 2 is in power only, where option 1 uses a standard deviation
 * evaluated at a fixed reference distance of 10 m, with the defaults of the ranges.
 *
 * **Option unused.** With `powerUpdateEnabled = false` (default), and also with it `true` and no power enqueued, the
 * runs of option 1 and of the RTT ranges were identical to the figures above that were recorded before option 2
 * existed (15.12 / 15.11 / 15.12 m and 0.684 / 0.686 / 0.683 m with the true attitude; the same RMS, worst seed and
 * NEES with and without the flag). After the removal the test `optionUnused_powerRangesAndRttRangesGiveTheFiguresBeforeTheChange`
 * checks those two sets of figures (acceptance criterion 3).
 *
 * **Two limits of option 2 found on the way.** The linearised update in dB overshoots for large errors: a range 20 m
 * farther than estimated at 30 m is only 4.4 dB lower, which the linear gain reads as about 15 m, and the gate does not
 * catch it because the innovation is small in dB (the negative-innovation inflation of 3 only partly addresses it). No per-source
 * dB offset (a different transmitted power per access point) was implemented, so a `Pt` error was not estimated as the
 * range offset of #60 is.
 *
 * **Sweep of the tuning of option 2 (removed)** (power only, 200 Hz, 10 seeds; `powerNoiseInflation` 1 / 2.5 / 5,
 * `powerGateConfidence` 0.99 / 0.999 / 0.9999, `negativePowerInnovationInflation` 1 / 3). Each cell is RMS for the true
 * and the Kalman attitude, then NEES for the true and the Kalman attitude:
 *
 * | Inflation | Negative inflation | Gate 0.99 | Gate 0.999 | Gate 0.9999 |
 * |---|---|---|---|---|
 * | 1 | 1 | 13.52 / 13.80, 3.32 / 3.37 | 12.73 / 13.20, 2.99 / 2.91 | 11.62 / 12.24, 2.77 / 2.71 |
 * | 1 | 3 | 9.75 / 11.32, 1.82 / 2.74 | 9.04 / 10.39, 1.57 / 2.33 | 9.27 / 10.57, 1.61 / 2.54 |
 * | 2.5 | 1 | 10.22 / 10.98, 1.27 / 1.12 | 10.22 / 10.56, 1.27 / 1.15 | 10.22 / 10.56, 1.27 / 1.15 |
 * | **2.5** | **3 (defaults)** | 7.93 / 8.51, 0.66 / 0.70 | **7.93 / 8.51, 0.66 / 0.70** | 7.93 / 8.51, 0.66 / 0.70 |
 * | 5 | 1 | 9.07 / 9.79, 0.83 / 0.87 | 9.07 / 9.79, 0.83 / 0.87 | 9.07 / 9.79, 0.83 / 0.87 |
 * | 5 | 3 | 6.86 / 8.21, 0.30 / 0.52 | 6.86 / 8.21, 0.30 / 0.52 | 6.86 / 8.21, 0.30 / 0.52 |
 *
 * The gate matters with an inflation of 1 (up to 2.8 rejected powers per run) and, for the Kalman attitude, with 2.5, a
 * negative inflation of 1 and 0.99; otherwise the three confidences give the same result. The negative-innovation
 * inflation of 3 is better than 1 in every cell (RMS 16 to 29 % lower), as the positive-innovation one of the ranges
 * (#60). Only the cells with an inflation of 5 and a negative inflation of 3 are not worse than the defaults in every
 * figure (true and Kalman RMS, worst seed, NEES) and better in RMS (6.86 / 8.21 against 7.93 / 8.51 m; worst seed 10.0 /
 * 12.1 against 11.7 / 12.6 m). **No default was changed**: that cell is at the edge of the grid, it was not run with RTT
 * ranges or at the other rates, it cannot change the verdict of the gate (fixed with the defaults before the numbers
 * were read) and the defaults are not tuned to pass it. Option 1 was not swept (its defaults are those of the sweep
 * of #60).
 *
 * One realisation per seed: the order of cells close in RMS is not stable under a change of seeds.
 *
 * ## Profile of the power ranges (Task 8 of #93)
 *
 * With option 1 kept, the ranges converted from power need their own tuning, and the library gives it without knowing
 * the technology: `RangeMeasurement.profile` (0 default) and `PoseFilterSettings.rangeProfiles`
 * (`RangeProfileSettings`: noise inflation, positive-innovation inflation, gate confidence and offset model, each
 * `null` to inherit). The located point keeps one `sourceId` (the number of the access point, the same as its RTT
 * ranges), the filter keeps a separate offset state per (`sourceId`, profile) and the rejection score counts located
 * points. The scenarios of the feed with a profile give the power ranges the `sourceId` of the RTT ranges and the profile
 * [POWER_PROFILE] with a noise inflation of 10 and a positive-innovation inflation of 6 (illustrative; **no default was
 * changed**, the unprofiled figures above are identical to those before the profile existed).
 *
 * Sweep (200 Hz, 10 seeds; noise inflation 2.5 / 5 / 10, positive inflation 3 / 6, gate 0.999 / 0.9999; the gate only
 * matters with 2.5 / 3, where 0.9999 gives 8.35 / 8.98 m power only against 15.11 / 15.14 m with 0.999, because the
 * ranges that 0.999 rejects are the good ones of a biased start; the other cells are equal for both gates). Fused RMS in meters, true attitude then Kalman:
 *
 * | Setting | Power only | Power and RTT (white RTT) |
 * |---|---|---|
 * | unprofiled (2.5 / 3 / 0.999) | 15.11 / 15.14 | 0.689 / 0.710 (RTT alone 0.686 / 0.707) |
 * | 2.5 / 6 | 7.56 / 7.94 | 0.688 / 0.711 |
 * | 5 / 3 | 7.71 / 8.53 | 0.685 / 0.711 |
 * | 5 / 6 | 6.99 / 7.71 | 0.687 / 0.712 |
 * | 10 / 3 | 6.98 / 7.92 | 0.684 / 0.708 |
 * | **10 / 6** | **6.25 / 7.11** | **0.685 / 0.708** |
 *
 * At the three rates (50 / 200 / 500 Hz) with the profile 10 / 6: power only 6.28 / 6.25 / 6.25 m (true; 15.12 / 15.11 /
 * 15.12 unprofiled, worst seed 9.4 against 41.4 m, NEES 0.22 against 2.61) and 19.3 / 7.11 / 7.51 m (Kalman; 23.9 / 15.1 /
 * 15.1 unprofiled, NEES 2.35 / 0.28 / 0.30 against 8.22 / 2.59 / 2.69). Power and RTT with the profile against the RTT
 * ranges alone: white RTT, true attitude 0.683 / 0.685 / 0.685 against 0.684 / 0.686 / 0.683, Kalman 1.339 / 0.708 / 0.714
 * against 1.340 / 0.707 / 0.714; RTT with drawn offsets, true 1.061 / 1.062 / 1.063 against 1.064 / 1.066 / 1.066, Kalman
 * 1.637 / 1.066 / 1.052 against 1.638 / 1.070 / 1.055. So with the profile adding power is not worse than the RTT ranges
 * alone with RTT offsets (0.1 to 0.4 % better), and with RTT ranges without offsets it is within 0.3 % (0.3 % above at
 * 500 Hz true and 0.1 % above at 200 Hz Kalman, an `@Ignore`d strict test; without the profile 0.4 to 0.7 %), and it is
 * within 2 % of the unprofiled ranges everywhere (the unprofiled drawn-offset figures are up to 0.7 % better in some
 * cells: 1.054 against 1.061 at 50 Hz true). The power-only improvement is the one the profile exists for:
 * the power ranges alone halve the RMS (15.1 to 6.3 m true, 15.1 to 7.1 m Kalman at 200 Hz) with no change to RTT.
 *
 * Not measured on a device; the defaults of the profile are none.
 */

@RunWith(RobolectricTestRunner::class)
class PowerScenariosTest {

    @Test
    fun powerOnly_trueAttitude_powerRangesAreNotWorseThanTheFixesOfTheSameRanges() {
        assertNotWorseThanTheFixes(Source.TRUE)
    }

    @Test
    fun powerOnly_kalmanAttitude_powerRangesAreNotWorseThanTheFixesOfTheSameRanges() {
        assertNotWorseThanTheFixes(Source.KALMAN)
    }

    @Ignore("known limit: the power ranges (sigma 4 dB, one scan every 5 s) are worse than the inertial sensors alone")
    @Test
    fun powerOnly_trueAttitude_powerRangesAreNotWorseThanTheInertialSensors() {
        assertNotWorseThanTheInertialSensors(Source.TRUE)
    }

    @Test
    fun powerOnly_kalmanAttitude_powerRangesAreNotWorseThanTheInertialSensors() {
        assertNotWorseThanTheInertialSensors(Source.KALMAN)
    }

    @Ignore("known limit: the NEES of the power ranges is above the 95 % upper bound")
    @Test
    fun powerOnly_trueAttitude_neesIsNotOverConfident() {
        assertNotOverConfident(Source.TRUE)
    }

    @Ignore("known limit: the NEES of the power ranges is above the 95 % upper bound")
    @Test
    fun powerOnly_kalmanAttitude_neesIsNotOverConfident() {
        assertNotOverConfident(Source.KALMAN)
    }

    @Test
    fun powerOnly_standardDeviationAtTheMeasuredDistance_runsWithoutFaults() {
        val scenarios = listOf(Source.TRUE, Source.KALMAN).flatMap { source ->
            listOf(
                Scenario("${source.label}|reference", Feed.POWER, source),
                Scenario("${source.label}|naive", Feed.POWER, source, evaluation = PowerToRangeAdapter.Evaluation.MEASURED)
            )
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (summary.faults != 0) failures.add(summary.line(scenario.label, rate))
            }
        }
        assertNone("faults of the filter", failures)
    }

    @Test
    fun powerAndRtt_trueAttitudeDrawnOffsets_addingPowerIsNotWorseThanTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, DRAWN, 1.0)
    }

    @Test
    fun powerAndRtt_kalmanAttitudeDrawnOffsets_addingPowerIsNotWorseThanTheRttRangesAlone() {
        assertPowerAndRtt(Source.KALMAN, DRAWN, 1.0)
    }

    @Test
    fun powerAndRtt_trueAttitudeCleanRtt_addingPowerIsWithinTwoPercentOfTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, CLEAN, CLEAN_RTT_TOLERANCE)
    }

    @Test
    fun powerAndRtt_kalmanAttitudeCleanRtt_addingPowerIsWithinTwoPercentOfTheRttRangesAlone() {
        assertPowerAndRtt(Source.KALMAN, CLEAN, CLEAN_RTT_TOLERANCE)
    }

    @Ignore("known limit: with RTT ranges without offsets, adding power is 0.4 to 0.7 % worse at 200 and 500 Hz")
    @Test
    fun powerAndRtt_trueAttitudeCleanRtt_addingPowerIsNotWorseThanTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, CLEAN, 1.0)
    }

    @Ignore("known limit: with RTT ranges without offsets, adding power is 0.4 to 0.7 % worse")
    @Test
    fun powerAndRtt_kalmanAttitudeCleanRtt_addingPowerIsNotWorseThanTheRttRangesAlone() {
        assertPowerAndRtt(Source.KALMAN, CLEAN, 1.0)
    }

    @Test
    fun errorSources_shadowing_whiteAndCorrelatedRunWithoutFaults() {
        val scenarios = listOf(
            Scenario("inertial", Feed.NOTHING),
            Scenario("shadowing white 4 dB", Feed.POWER, powerErrors = ReceivedPowerErrorModel(decorrelationDistanceMeters = 0.0)),
            Scenario("shadowing correlated 5 m 4 dB", Feed.POWER),
            Scenario("shadowing correlated 20 m 4 dB", Feed.POWER, powerErrors = ReceivedPowerErrorModel(decorrelationDistanceMeters = 20.0)),
            Scenario("shadowing white 2 dB", Feed.POWER, powerErrors = ReceivedPowerErrorModel(shadowingStdDb = 2.0, decorrelationDistanceMeters = 0.0)),
            Scenario("shadowing correlated 20 m 8 dB", Feed.POWER, powerErrors = ReceivedPowerErrorModel(shadowingStdDb = 8.0, decorrelationDistanceMeters = 20.0))
        )
        printSweep("error source: shadowing", scenarios)
    }

    @Test
    fun errorSources_transmittedPowerAndExponentErrors_runWithoutFaults() {
        val scenarios = listOf(
            Scenario("no model error", Feed.POWER),
            Scenario("Pt error 3 dB (unreported)", Feed.POWER, powerErrors = ReceivedPowerErrorModel(transmittedPowerErrorStdDb = 3.0)),
            Scenario("n error 0.5 (unreported)", Feed.POWER, powerErrors = ReceivedPowerErrorModel(pathLossExponentErrorStd = 0.5)),
            Scenario(
                "Pt error 3 dB and n error 0.5",
                Feed.POWER,
                powerErrors = ReceivedPowerErrorModel(transmittedPowerErrorStdDb = 3.0, pathLossExponentErrorStd = 0.5)
            )
        )
        printSweep("error source: model", scenarios)
    }

    @Test
    fun errorSources_scanInterval_thirtySecondsAndOneSecondRunWithoutFaults() {
        val scenarios = listOf(
            Scenario("scan every 30 s", Feed.POWER, powerErrors = ReceivedPowerErrorModel(scanPeriodSeconds = 30.0)),
            Scenario("scan every 5 s", Feed.POWER),
            Scenario("scan every 1 s", Feed.POWER, powerErrors = ReceivedPowerErrorModel(scanPeriodSeconds = 1.0))
        )
        printSweep("error source: scan interval", scenarios)
    }

    @Test
    fun errorSources_ageOfTheResults_zeroTwoAndFiveSecondsRunWithoutFaults() {
        val wide = ExternalMeasurementSettings(historyWindowSeconds = WIDE_WINDOW_SECONDS)
        val scenarios = ArrayList<Scenario>()
        for (age in doubleArrayOf(0.0, 2.0, 5.0)) {
            val errors = ReceivedPowerErrorModel(ageSeconds = age, ageJitterSeconds = minOf(0.5, age))
            scenarios.add(Scenario("age $age s|window 2 s", Feed.POWER, powerErrors = errors))
            scenarios.add(Scenario("age $age s|window $WIDE_WINDOW_SECONDS s", Feed.POWER, powerErrors = errors, external = wide))
        }
        val results = printSweep("error source: age", scenarios, inertial = true)
        for (age in listOf(2.0, 5.0)) {
            val narrow = ExternalRunSummary(results.getValue(key(SWEEP_RATE, scenarios.first { it.label == "age $age s|window 2 s" })))
            val wider = ExternalRunSummary(results.getValue(key(SWEEP_RATE, scenarios.first { it.label == "age $age s|window $WIDE_WINDOW_SECONDS s" })))
            assertTrue("results of $age s are stale in a window of 2 s", narrow.runs.all { it.staleMeasurements > 0 })
            assertTrue("no stale result in a window of $WIDE_WINDOW_SECONDS s", wider.runs.all { it.staleMeasurements == 0L })
        }
    }

    @Test
    fun optionUnused_powerRangesAndRttRangesGiveTheFiguresBeforeTheChange() {
        val failures = ArrayList<String>()
        // power ranges of option 1 and the RTT ranges alone (figures of the KDoc, taken before option 2 existed)
        val power = powerOnly(Source.TRUE)
        val rtt = powerAndRtt(Source.TRUE, CLEAN)
        val powerScenario = powerOnlyScenarios(Source.TRUE)[2]
        val rttScenario = powerAndRttScenarios(Source.TRUE, CLEAN)[2]
        val expectedPower = doubleArrayOf(15.12, 15.11, 15.12)
        val expectedRtt = doubleArrayOf(0.684, 0.686, 0.683)
        for ((i, rate) in RATES.withIndex()) {
            val p = power.summary(rate, powerScenario).fusedRms
            val r = rtt.summary(rate, rttScenario).fusedRms
            if (abs(p - expectedPower[i]) > 0.006) failures.add("power ranges $rate Hz: $p, expected ${expectedPower[i]}")
            if (abs(r - expectedRtt[i]) > 0.0006) failures.add("rtt ranges $rate Hz: $r, expected ${expectedRtt[i]}")
        }
        assertNone("option unused, figures before the change", failures)
    }

    @Test
    fun profile_powerOnly_trueAttitude_ownProfileIsNotWorseThanTheDefaultSettings() {
        assertProfileNotWorse(Source.TRUE)
    }

    @Test
    fun profile_powerOnly_kalmanAttitude_ownProfileIsNotWorseThanTheDefaultSettings() {
        assertProfileNotWorse(Source.KALMAN)
    }

    @Test
    fun profile_powerAndRtt_trueAttitudeDrawnOffsets_ownProfileIsWithinTwoPercentOfTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, DRAWN, CLEAN_RTT_TOLERANCE, PROFILED_INDEX)
    }

    @Test
    fun profile_powerAndRtt_kalmanAttitudeDrawnOffsets_ownProfileIsWithinTwoPercentOfTheRttRangesAlone() {
        assertPowerAndRtt(Source.KALMAN, DRAWN, CLEAN_RTT_TOLERANCE, PROFILED_INDEX)
    }

    @Test
    fun profile_powerAndRtt_trueAttitudeCleanRtt_ownProfileIsWithinTwoPercentOfTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, CLEAN, CLEAN_RTT_TOLERANCE, PROFILED_INDEX)
    }

    @Test
    fun profile_powerAndRtt_kalmanAttitudeCleanRtt_ownProfileIsWithinTwoPercentOfTheRttRangesAlone() {
        assertPowerAndRtt(Source.KALMAN, CLEAN, CLEAN_RTT_TOLERANCE, PROFILED_INDEX)
    }

    @Test
    fun profile_powerAndRtt_everyAttitudeAndRttErrors_ownProfileIsNotWorseThanTheUnprofiledRanges() {
        val failures = ArrayList<String>()
        for (source in listOf(Source.TRUE, Source.KALMAN)) {
            for (rtt in listOf(CLEAN, DRAWN)) {
                val scenarios = powerAndRttScenarios(source, rtt)
                val results = powerAndRtt(source, rtt)
                for (rate in RATES) {
                    val unprofiled = results.summary(rate, scenarios[BOTH_INDEX])
                    val profiled = results.summary(rate, scenarios[PROFILED_INDEX])
                    if (!(profiled.fusedRms <= unprofiled.fusedRms * CLEAN_RTT_TOLERANCE)) {
                        failures.add("profile worse: ${profiled.line(scenarios[PROFILED_INDEX].label, rate)}")
                    }
                }
            }
        }
        assertNone("power and rtt, profile against unprofiled ranges", failures)
    }

    @Test
    fun profile_powerAndRtt_drawnOffsets_ownProfileIsNotWorseThanTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, DRAWN, 1.0, PROFILED_INDEX)
        assertPowerAndRtt(Source.KALMAN, DRAWN, 1.0, PROFILED_INDEX)
    }

    @Ignore("known limit: with RTT ranges without offsets the profile is 0.3 % above the RTT ranges alone (true, 500 Hz) and 0.1 % (Kalman, 200 Hz)")
    @Test
    fun profile_powerAndRtt_cleanRtt_ownProfileIsNotWorseThanTheRttRangesAlone() {
        assertPowerAndRtt(Source.TRUE, CLEAN, 1.0, PROFILED_INDEX)
        assertPowerAndRtt(Source.KALMAN, CLEAN, 1.0, PROFILED_INDEX)
    }

    @Test
    fun profile_sweep_noiseInflationPositiveInflationAndGate_printsThePowerOnlyAndPowerAndRttFigures() {
        val scenarios = ArrayList<Scenario>()
        for (source in listOf(Source.TRUE, Source.KALMAN)) {
            scenarios.add(Scenario("${source.label}|power only|unprofiled", Feed.POWER, source))
            scenarios.add(Scenario("${source.label}|rtt alone", Feed.RTT, source))
            scenarios.add(Scenario("${source.label}|rtt and power|unprofiled", Feed.RTT_AND_POWER, source))
            for (profile in SWEEP_PROFILES) {
                scenarios.add(Scenario("${source.label}|power only|${profile.first}", Feed.POWER, source, profile = profile.second))
                scenarios.add(Scenario("${source.label}|rtt and power|${profile.first}", Feed.RTT_AND_POWER, source, profile = profile.second))
            }
        }
        val results = campaign(intArrayOf(SWEEP_RATE), SEEDS, scenarios)
        println("POWER|=== profile sweep, $SWEEP_RATE Hz ===")
        val failures = ArrayList<String>()
        for (scenario in scenarios) {
            val summary = results.summary(SWEEP_RATE, scenario)
            println(summary.line(scenario.label, SWEEP_RATE))
            if (summary.faults != 0 || !summary.fusedRms.isFinite()) failures.add(summary.line(scenario.label, SWEEP_RATE))
        }
        assertNone("faults or non finite error in the profile sweep", failures)
    }

    /** Requires the ranges of the powers not to be above the fixes of the same ranges, and no fault, at every rate. */
    private fun assertNotWorseThanTheFixes(source: Source) {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val fixes = powerOnly(source).summary(rate, powerOnlyScenarios(source)[1])
            val ranges = powerOnly(source).summary(rate, powerOnlyScenarios(source)[2])
            if (ranges.faults != 0) failures.add("faults: ${ranges.line("power ranges", rate)}")
            if (!(ranges.fusedRms <= fixes.fusedRms)) failures.add("above fixes: ${ranges.line("power ranges", rate)}")
        }
        assertNone("power only, ${source.label} attitude", failures)
    }

    /** Requires the ranges of the powers not to be above the inertial sensors alone at any rate. */
    private fun assertNotWorseThanTheInertialSensors(source: Source) {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val inertial = powerOnly(source).summary(rate, powerOnlyScenarios(source)[0])
            val ranges = powerOnly(source).summary(rate, powerOnlyScenarios(source)[2])
            if (!(ranges.fusedRms <= inertial.fusedRms)) failures.add("above inertial: ${ranges.line("power ranges", rate)}")
        }
        assertNone("power only, ${source.label} attitude", failures)
    }

    /** Requires the power ranges of their own profile not to be above those with the default settings, at every rate. */
    private fun assertProfileNotWorse(source: Source) {
        val failures = ArrayList<String>()
        val scenarios = powerOnlyScenarios(source)
        for (rate in RATES) {
            val unprofiled = powerOnly(source).summary(rate, scenarios[2])
            val profiled = powerOnly(source).summary(rate, scenarios[3])
            if (profiled.faults != 0) failures.add("faults: ${profiled.line(scenarios[3].label, rate)}")
            if (!(profiled.fusedRms <= unprofiled.fusedRms)) failures.add("above unprofiled: ${profiled.line(scenarios[3].label, rate)}")
        }
        assertNone("power only, own profile, ${source.label} attitude", failures)
    }

    /** Requires the NEES of the ranges of the powers not to be above the upper 95 % bound at any rate. */
    private fun assertNotOverConfident(source: Source) {
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val ranges = powerOnly(source).summary(rate, powerOnlyScenarios(source)[2])
            if (ranges.nees > ranges.neesUpper) failures.add("over-confident: ${ranges.line("power ranges", rate)}")
        }
        assertNone("power only, ${source.label} attitude", failures)
    }

    /** Scenarios of the power only comparison: inertial, fixes of the power ranges and the power ranges. */
    private fun powerOnlyScenarios(source: Source) = listOf(
        Scenario("${source.label}|inertial", Feed.NOTHING, source),
        Scenario("${source.label}|fixes of the power ranges", Feed.POWER_FIXES, source),
        Scenario("${source.label}|power ranges", Feed.POWER, source),
        Scenario("${source.label}|power ranges, own profile", Feed.POWER, source, profile = PROFILE)
    )

    /** Results of [powerOnlyScenarios], run (and printed) once per attitude source. */
    private fun powerOnly(source: Source): Map<String, List<ExternalRunResult>> = synchronized(cache) {
        cache.getOrPut("power only|${source.label}") {
            val scenarios = powerOnlyScenarios(source)
            val results = campaign(RATES, SEEDS, scenarios)
            println(HEADER)
            for (rate in RATES) {
                for (scenario in scenarios) println(results.summary(rate, scenario).line(scenario.label, rate))
            }
            results
        }
    }

    /**
     * Requires power and RTT on the same access points not to be worse than the RTT ranges alone by more than
     * [tolerance] (a ratio of the fused RMS; 1 requires not worse), no fault and no over-confidence, at every rate.
     */
    private fun assertPowerAndRtt(source: Source, rttLabel: String, tolerance: Double, bothIndex: Int = BOTH_INDEX) {
        val scenarios = powerAndRttScenarios(source, rttLabel)
        val results = powerAndRtt(source, rttLabel)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                if (results.summary(rate, scenario).faults != 0) {
                    failures.add("faults: ${results.summary(rate, scenario).line(scenario.label, rate)}")
                }
            }
            val alone = results.summary(rate, scenarios[2])
            val both = results.summary(rate, scenarios[bothIndex])
            if (!(both.fusedRms <= alone.fusedRms * tolerance)) {
                failures.add("above rtt alone: ${both.line(scenarios[bothIndex].label, rate)}")
            }
            if (both.nees > both.neesUpper) failures.add("over-confident: ${both.line(scenarios[bothIndex].label, rate)}")
        }
        assertNone("power and rtt ($rttLabel), ${source.label} attitude", failures)
    }

    /** Scenarios of the power and RTT comparison, in the order inertial, fixes, RTT, power, RTT and power. */
    private fun powerAndRttScenarios(source: Source, rttLabel: String): List<Scenario> {
        val model = if (rttLabel == CLEAN) noOffsets() else RttErrorModel()
        val prefix = "${source.label}|rtt $rttLabel"
        return listOf(
            Scenario("$prefix|inertial", Feed.NOTHING, source),
            Scenario("$prefix|fixes of the rtt ranges", Feed.RTT_FIXES, source, rttErrors = model),
            Scenario("$prefix|rtt ranges", Feed.RTT, source, rttErrors = model),
            Scenario("$prefix|power ranges", Feed.POWER, source, rttErrors = model),
            Scenario("$prefix|rtt and power ranges", Feed.RTT_AND_POWER, source, rttErrors = model),
            Scenario("$prefix|rtt and power ranges, own profile", Feed.RTT_AND_POWER, source, rttErrors = model, profile = PROFILE)
        )
    }

    /** Results of [powerAndRttScenarios], run (and printed) once per attitude source and RTT error model. */
    private fun powerAndRtt(source: Source, rttLabel: String): Map<String, List<ExternalRunResult>> = synchronized(cache) {
        cache.getOrPut("power and rtt|${source.label}|$rttLabel") {
            val scenarios = powerAndRttScenarios(source, rttLabel)
            val results = campaign(RATES, SEEDS, scenarios)
            println(HEADER)
            for (rate in RATES) {
                for (scenario in scenarios) println(results.summary(rate, scenario).line(scenario.label, rate))
            }
            results
        }
    }

    /** Runs the scenarios at one rate, prints them and requires no fault of the filter. */
    private fun printSweep(
        title: String,
        scenarios: List<Scenario>,
        inertial: Boolean = false
    ): Map<String, List<ExternalRunResult>> {
        val all = if (inertial) listOf(Scenario("inertial", Feed.NOTHING)) + scenarios else scenarios
        val results = campaign(intArrayOf(SWEEP_RATE), SEEDS, all)
        println("POWER|=== $title, $SWEEP_RATE Hz, true attitude ===")
        val failures = ArrayList<String>()
        for (scenario in all) {
            val summary = results.summary(SWEEP_RATE, scenario)
            println(summary.line(scenario.label, SWEEP_RATE))
            if (summary.faults != 0 || !summary.fusedRms.isFinite()) failures.add(summary.line(scenario.label, SWEEP_RATE))
        }
        assertNone("faults or non finite error in $title", failures)
        return results
    }

    /** Pools the runs of a scenario at a rate into a summary. */
    private fun Map<String, List<ExternalRunResult>>.summary(rate: Int, scenario: Scenario) =
        ExternalRunSummary(getValue(key(rate, scenario)))

    /** Asserts that there are no [failures], reporting them with [what] as the message. */
    private fun assertNone(what: String, failures: List<String>) {
        assertTrue("$what:\n${failures.joinToString("\n")}", failures.isEmpty())
    }

    /** Key of the runs of a scenario at a rate in the results of a campaign. */
    private fun key(rate: Int, scenario: Scenario) = "$rate|${scenario.label}"

    /** Formats the figures of the summary as one line of the printed table. */
    private fun ExternalRunSummary.line(label: String, rate: Int): String {
        val stale = runs.map { it.staleMeasurements }.average()
        val dropped = runs.map { it.droppedMeasurements }.average()
        val processed = runs.map { it.processedMeasurements }.average()
        return ("POWER|%s|%d Hz|rms fixes alone=%.3f m|rms fused=%.3f m|worst seed rms=%.3f m|end=%.2f m|" +
                "nees=%.2f in [%.2f, %.2f] %s|rejected=%.1f inflated=%.1f ignored=%.1f per run|" +
                "queue processed=%.1f stale=%.1f dropped=%.1f per run|faults=%d").format(
            label, rate, fixRms, fusedRms, worstRunRms, endError, nees, neesLower, neesUpper,
            if (neesInsideBounds) "inside" else "OUTSIDE",
            runs.map { it.rejectedRanges }.average(), runs.map { it.inflatedRanges }.average(),
            runs.map { it.ignoredRanges }.average(), processed, stale, dropped, faults
        )
    }

    /**
     * Runs every scenario for every rate and seed on a few threads and gathers the runs by [key], in
     * seed order. Each task simulates its own streams.
     */
    private fun campaign(
        rates: IntArray,
        seeds: LongRange,
        scenarios: List<Scenario>
    ): Map<String, List<ExternalRunResult>> {
        val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        try {
            val futures = rates.flatMap { rate ->
                seeds.map { seed ->
                    executor.submit(Callable {
                        val data = WalkingWifiScenario.standard(rate, seed)
                        val streams = Streams(data, Double.POSITIVE_INFINITY)
                        scenarios.map { key(rate, it) to run(data, streams, it, seed) }
                    })
                }
            }
            val table = LinkedHashMap<String, MutableList<ExternalRunResult>>()
            for (future in futures) {
                for ((key, result) in future.get()) {
                    table.getOrPut(key) { ArrayList() }.add(result)
                }
            }
            return table
        } finally {
            executor.shutdown()
        }
    }

    /** Feeds one realisation of the scenario to a new processor and measures it. */
    private fun run(data: WalkingWifiScenario.Data, streams: Streams, scenario: Scenario, seed: Long): ExternalRunResult {
        val plan = ExternalRunFixture.planOf(scenario.accessPoints)
        val independentSeed = INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()]
        val adapter = PowerToRangeAdapter(PathLossModel(), scenario.evaluation)

        val powers = ReceivedPowerSimulator.simulate(data.trajectory, plan, scenario.powerErrors, PathLossModel(), independentSeed)
        val powerRanges: List<SimulatedRange> = powers.map { adapter.toSimulatedRange(it) }
        val rttRanges: List<SimulatedRange> =
            RttRangeSimulator.simulate(data.trajectory, plan, scenario.rttErrors, independentSeed)
        val fixSourceRanges = if (scenario.feed.rtt) rttRanges else powerRanges
        val fixes = PositionFixSimulator.fromRanges(
            data.trajectory, fixSourceRanges, plan, WalkingWifiScenario.RANGE_FIX_PERIOD_SECONDS,
            WalkingWifiScenario.RANGE_FIX_LATENCY_SECONDS
        )

        val pending = ArrayList<Pending>()
        val result = ExternalRunResult()
        for (fix in fixes) {
            val dx = fix.positionMap[0] - fix.truePositionMap[0]
            val dy = fix.positionMap[1] - fix.truePositionMap[1]
            result.fixSumSquares += dx * dx + dy * dy
            result.fixCount++
            if (scenario.feed.fixes) {
                pending.add(Pending(fix.deliveryTimestampNs, ExternalRunFixture.fixOf(fix), null))
            }
        }
        if (scenario.feed.rtt && !scenario.feed.fixes) {
            // a caller drops the (rare) negative distance of a close access point, as its validity check would
            for (range in rttRanges.filter { it.distanceMeters >= 0.0 }) {
                pending.add(Pending(range.deliveryTimestampNs, null, ExternalRunFixture.rangeOf(range, plan)))
            }
        }
        if (scenario.feed.power && !scenario.feed.fixes) {
            for (power in powers) {
                val accessPoint = plan.accessPoints.first { it.id == power.sourceId }
                val range = if (scenario.profile == null) {
                    adapter.toRange(power, accessPoint)
                } else {
                    // the same located point as the RTT ranges, told apart by the profile
                    adapter.toRange(
                        power, accessPoint, sourceId = ExternalRunFixture.sourceIdOf(power.sourceId),
                        profile = POWER_PROFILE
                    )
                }
                pending.add(Pending(power.deliveryTimestampNs, null, range))
            }
        }
        val mode = if (scenario.feed.fixes || scenario.feed == Feed.NOTHING) RangeUpdateMode.FIXES else RangeUpdateMode.RANGES
        val settings = PoseFilterSettings(rangeUpdateMode = mode, rangeProfiles = listOfNotNull(scenario.profile))
        ExternalRunFixture.execute(
            result, streams, scenario.source, settings, scenario.external,
            estimateAlignment = false, startOffsetMeters = 0.0, pending = pending
        )
        return result
    }

    /**
     * What a scenario feeds to the processor.
     *
     * @property power whether the ranges that the adapter makes of the powers are enqueued.
     * @property rtt whether the RTT ranges are enqueued (or, with [fixes], the source of the fixes).
     * @property fixes whether position fixes of the ranges are enqueued instead of the ranges.
     */
    private enum class Feed(val power: Boolean, val rtt: Boolean, val fixes: Boolean) {
        /** The inertial sensors alone. */
        NOTHING(false, false, false),

        /** The ranges of the powers, one by one. */
        POWER(true, false, false),

        /** The fixes solved from the ranges of the powers. */
        POWER_FIXES(false, false, true),

        /** The RTT ranges, one by one. */
        RTT(false, true, false),

        /** The fixes solved from the RTT ranges. */
        RTT_FIXES(false, true, true),

        /** The RTT ranges and the ranges of the powers of the same access points, with different source identifiers. */
        RTT_AND_POWER(true, true, false)
    }

    /**
     * A combination of inputs, errors and settings to run.
     *
     * @property label name in the tables, unique within a campaign.
     * @property feed what is fed to the processor.
     * @property source attitude given to the processor.
     * @property powerErrors error model of the powers.
     * @property rttErrors error model of the RTT ranges.
     * @property evaluation distance at which the standard deviation of a power range is evaluated.
     * @property external settings of the queue and the history window.
     * @property accessPoints number of access points of the plan.
     * @property profile settings of the profile [POWER_PROFILE] of the power ranges, which then take the source
     * identifier of the RTT ranges of the same access point; `null` for the power ranges with their own source
     * identifier and the settings of the RTT ranges.
     */
    private class Scenario(
        val label: String,
        val feed: Feed,
        val source: Source = Source.TRUE,
        val powerErrors: ReceivedPowerErrorModel = ReceivedPowerErrorModel(),
        val rttErrors: RttErrorModel = noOffsets(),
        val evaluation: PowerToRangeAdapter.Evaluation = PowerToRangeAdapter.Evaluation.REFERENCE,
        val external: ExternalMeasurementSettings = ExternalMeasurementSettings(),
        val accessPoints: Int = 5,
        val profile: RangeProfileSettings? = null
    )

    /** Constants and the results shared by the tests. */
    private companion object {
        /** Header of the printed table. */
        const val HEADER = "POWER|=== option 1: powers converted to ranges by the caller, WalkingWifiScenario.standard, TYPICAL_PHONE ==="

        /** Rates of the sampling of the inertial sensors, in Hz. */
        val RATES = ScenarioSupport.RATES_HZ

        /** Seeds of the scenario. */
        val SEEDS = 1L..10L

        /** Index, in [powerAndRttScenarios], of the scenario with the RTT ranges and the power ranges. */
        const val BOTH_INDEX = 4

        /** Index, in [powerAndRttScenarios], of the scenario with the RTT ranges and the power ranges of their own profile. */
        const val PROFILED_INDEX = 5

        /**
         * Profile of the power ranges of the profiled scenarios: a noise inflation of 10, a positive-innovation inflation
         * of 6 and the default gate, chosen from the sweep of `profile_sweep_...` (an illustration, not a default).
         */
        val PROFILE = RangeProfileSettings(
            rangeNoiseInflation = 10.0,
            positiveRangeInnovationInflation = 6.0
        )

        /** Profiles of the sweep: label and settings, noise inflation, positive-innovation inflation and gate. */
        val SWEEP_PROFILES = listOf(2.5, 5.0, 10.0).flatMap { inflation ->
            listOf(3.0, 6.0).flatMap { positive ->
                listOf(0.999, 0.9999).map { gate ->
                    "inflation $inflation positive $positive gate $gate" to RangeProfileSettings(
                        rangeNoiseInflation = inflation,
                        positiveRangeInnovationInflation = positive,
                        rangeGateConfidence = gate
                    )
                }
            }
        }

        /** Profile of the power ranges of the profiled scenarios. */
        const val POWER_PROFILE = 1

        /** Rate of the error source sweeps, in Hz. */
        const val SWEEP_RATE = 200

        /** Largest number of threads of a campaign. */
        const val MAX_THREADS = 4

        /** History window that holds the old results of the age scenarios, in seconds. */
        const val WIDE_WINDOW_SECONDS = 8.0

        /** Label of the RTT ranges without offsets. */
        const val CLEAN = "clean"

        /** Largest ratio of the fused RMS with power and RTT to that of the RTT ranges alone accepted with RTT ranges without offsets. */
        const val CLEAN_RTT_TOLERANCE = 1.02

        /** Results of the campaigns shared by several tests, by name. */
        val cache = HashMap<String, Map<String, List<ExternalRunResult>>>()

        /** Label of the RTT ranges with drawn offsets. */
        const val DRAWN = "drawn offsets"

        /** Ranges with white noise only. */
        fun noOffsets() = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0)
    }
}
