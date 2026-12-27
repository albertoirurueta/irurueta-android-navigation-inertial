# Recordings

Device recordings replayed by the unit tests. Every test that needs one is skipped (JUnit
assumption) when the file does not exist. Format: see `RecordingReader` in
`lib/src/test/.../simulation`.

## Wi-Fi and inertial fusion (`WifiDeviceRecordingReplayTest`)

Recorded with the `Fused location` screen of the sample app (inertial events, `ACCESS_POINT`,
`RANGE`, `POSITION_FIX`, `CHECKPOINT` and `OPTION` lines). An experiment takes every file named after it:
`<name>.csv`, `<name>.csv.gz` and, for device variants, `<name>-<device>.csv` or `<name>-<device>.csv.gz`
(for example `corridor-wifi7.csv.gz`; `-` separates the device, the experiment names only use `_`), sorted by file
name. Keep only one of `<base>.csv` and `<base>.csv.gz`: with both, the second result replaces the first. Each
recording is logged under its base name (the file name without `.csv` and `.gz`).

| Experiment | File | Meaning |
|---|---|---|
| `corridor` | `corridor.csv` | straight walk along a corridor |
| `loop` | `loop.csv` | closed loop back to the start |
| `stops` | `stops.csv` | walk with stops |
| `few_aps` | `few_aps.csv` | one or two access points visible for a stretch, after starting with three or more |
| `magnetometer_on`, `magnetometer_off` | `magnetometer_on.csv`, `magnetometer_off.csv` | same walk with and without magnetometer |
| `floor_on`, `floor_off` | `floor_on.csv`, `floor_off.csv` | floor (constant height) constraint on or off |
| `pdr_on`, `pdr_off` | `pdr_on.csv`, `pdr_off.csv` | pedestrian dead reckoning on or off |

Optional surveyed truth next to a recording: `<base>.truth.csv` (for example `corridor-wifi7.truth.csv`), one
`id,x,y` line per checkpoint id (map frame, meters; `#` starts a comment). Without it the positions are logged but
not scored. In a loop the return to the start is a second id at the same coordinates.

The named experiments are replayed with the defaults of the screen (pedestrian dead reckoning on, except `pdr_off`).
A recording of a named experiment fails the test when its `OPTION` lines contradict its name (the magnetometer of
`magnetometer_on`/`off`, the floor constraint of `floor_on`/`off`, the pedestrian dead reckoning of
`pdr_on`/`off`), or when it was made with a calibration, which the replay does not apply. Every recorded value is
checked, so a switch changed while recording fails too.

The `yDown` flag of the plan is recorded as an option and every replay uses it; a recording without it is taken
as `yDown=false`, so a run made with a `yDown=true` plan before the app recorded the flag cannot be replayed.

How to record, copy and replay the runs: "Running the experiments" in
`docs/modules/ROOT/pages/wifi-fusion.adoc`.

### Runs of 27 December 2026 (`*-wifi6.csv.gz`)

Six walks on a Pixel 7a at home, with `wifi6-plan.txt` (the home plan with the first checkpoint repeated at the end, as
`bano-end`) and a `.truth.csv` each. Positions in the plan are good to about 1 m.

| File | Walk |
|---|---|
| `loop-wifi6.csv.gz` | the loop with the default switches |
| `magnetometer_on-wifi6.csv.gz`, `floor_off-wifi6.csv.gz`, `pdr_on-wifi6.csv.gz` | copies of `loop-wifi6.csv.gz`: the same route and switches |
| `stops-wifi6.csv.gz` | stops of 5 s or more at the checkpoints |
| `few_aps-wifi6.csv.gz` | after the alignment, about 10 s with one access point and 75 s with none, then the checkpoints |
| `magnetometer_off-wifi6.csv.gz` | *Magnetometer* off |
| `floor_on-wifi6.csv.gz` | *Floor constraint* on |
| `pdr_off-wifi6.csv.gz` | *Pedestrian dead reckoning* off |

Their figures, and what the screen showed, are in "Results" of `docs/modules/ROOT/pages/wifi-fusion.adoc`.

A single file can also be given as the system property or environment variable `WIFI_FUSION_<NAME>`
(name in capitals, for example `WIFI_FUSION_FEW_APS`), or any recording with
`WIFI_FUSION_RECORDING` (replayed with pedestrian dead reckoning on).

## Home walks (`home/`)

Walks recorded on a Pixel 7a with the fused location screen on 17 December 2026, compressed with gzip
(`.csv.gz`), and replayed by `homeRecordings_areReplayedAndTheCheckpointWalkIsScored`:

| File | Walk |
|---|---|
| `walk-no-sigma-20261217.csv.gz` | 4 min, plan without position uncertainty |
| `walk-sigma-1m-20261217.csv.gz` | 3.5 min, plan with 1 m of uncertainty per access point |
| `checkpoints-20261217.csv.gz` | 3 min, five checkpoints marked (`.truth.csv`), map never aligned |
| `checkpoints-attic-first-20261217.csv.gz` | 2.5 min, aligned in the attic, then the five checkpoints (fused 28.0 m RMS replayed without pedestrian dead reckoning, 8.2 m with it) |
| `checkpoints-pdr-options-20261217.csv.gz` | 2 min, with its options (pedestrian dead reckoning on), aligned in the attic: fused 5.5 m RMS (8.1 m maximum) on the phone, 5.7 m replayed with the recorded options and 15.1 m (three checkpoints) without pedestrian dead reckoning |
| `checkpoints-pdr-20261217.csv.gz` | 2.5 min, pedestrian dead reckoning switched on, aligned only at 126 s: one checkpoint scored per source (Wi-Fi 3.2 m, fused 15.9 m on the phone, 17.2 m replayed with pedestrian dead reckoning) |

The walks other than `checkpoints-pdr-options` were recorded before the app wrote the options of the screen (`OPTION` lines), so the replay cannot tell how
they were made. Newer recordings are also replayed with their own options (`<name>/recorded`).

The replay feeds the filter what the screen did: the recorded rotation vector of Android as attitude, the uncertainty
of each access point with its ranges, and horizontal fixes ("Ground-truth protocol" in `wifi-fusion.adoc`). The figures above are
the ones of that replay.

`plan.txt` is the plan they were made with (each recording also carries its `ACCESS_POINT` lines). Three of the six
access points answer Wi-Fi RTT; the map aligned only near the attic access point. They were recorded while the app was
being fixed (the checkpoint walk before the last Wi-Fi position was kept), so they are data, not a measure of the app.

Every recording is replayed with the ranges and with the fixes (`<name>/ranges` and `<name>/fixes`).
Output lines start with `WIFI_FUSION|` and give RMS, 95th percentile
and maximum horizontal error of Wi-Fi alone and fused.
