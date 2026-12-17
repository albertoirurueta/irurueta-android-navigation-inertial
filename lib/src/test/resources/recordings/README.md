# Recordings

Device recordings replayed by the unit tests. Every test that needs one is skipped (JUnit
assumption) when the file does not exist. Format: see `RecordingReader` in
`lib/src/test/.../simulation`.

## Wi-Fi and inertial fusion (`WifiDeviceRecordingReplayTest`)

Recorded with the `Fused location` screen of the sample app (inertial events, `ACCESS_POINT`,
`RANGE`, `POSITION_FIX` and `CHECKPOINT` lines). One file per experiment, named after it:

| Experiment | File | Meaning |
|---|---|---|
| `corridor` | `corridor.csv` | straight walk along a corridor |
| `loop` | `loop.csv` | closed loop back to the start |
| `stops` | `stops.csv` | walk with stops |
| `few_aps` | `few_aps.csv` | one or two access points visible for a stretch, after starting with three or more |
| `magnetometer_on`, `magnetometer_off` | `magnetometer_on.csv`, `magnetometer_off.csv` | same walk with and without magnetometer |
| `floor_on`, `floor_off` | `floor_on.csv`, `floor_off.csv` | floor (constant height) constraint on or off |
| `pdr_on`, `pdr_off` | `pdr_on.csv`, `pdr_off.csv` | pedestrian dead reckoning on or off |

Optional surveyed truth next to a recording: `<name>.truth.csv`, one `id,x,y` line per checkpoint
id (map frame, meters; `#` starts a comment). Without it the positions are logged but not scored.

A file can also be given as the system property or environment variable `WIFI_FUSION_<NAME>`
(name in capitals, for example `WIFI_FUSION_FEW_APS`), or any recording with
`WIFI_FUSION_RECORDING`. Every recording is replayed with the ranges and with the fixes (`<name>/ranges` and `<name>/fixes`).
Output lines start with `WIFI_FUSION|` and give RMS, 95th percentile
and maximum horizontal error of Wi-Fi alone and fused.
