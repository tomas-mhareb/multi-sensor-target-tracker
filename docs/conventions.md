# Conventions

**Status:** normative. Every module in this repository conforms to this document.
If code and this document disagree, the code is wrong.

This file exists because coordinate-frame and unit mismatches are the most common
and most expensive class of bug in sensor software. They do not crash; they produce
confident, plausible, wrong answers. Fixing the convention once, here, is far
cheaper than debugging a mirrored track three weeks from now.

---

## 1. World frame

A single 2D Cartesian frame, right-handed, used by every component.

```
        y (North, +m)
        ^
        |
        |        * target
        |      /
        |    /  r
        |  /
        | / theta
        +-------------------> x (East, +m)
      origin
   (surveillance site)
```

| Property | Value |
|---|---|
| Origin | The surveillance site datum. Sensors have positions in this frame and need not sit at the origin |
| `x` | East, metres, positive East |
| `y` | North, metres, positive North |
| Handedness | Right-handed |
| 3D extension | Add `z` = Up, metres. This is the ENU (East-North-Up) convention |

A sensor's location is part of its configuration, not an assumption baked into the
frame. A single radar is conventionally placed at the origin for convenience, but
once a second sensor exists they cannot both be there, and a measurement model that
assumed a sensor sat at the origin would silently produce wrong geometry for every
other sensor.

Bearing is undefined at zero range, so scenarios should avoid trajectories that pass
through a sensor's position. That is a property of polar coordinates, not a defect to
be handled: at zero range every direction is equally correct.

**Why ENU:** it is the standard local-tangent-plane frame in navigation and robotics,
and it extends to 3D by appending a coordinate rather than by renaming the existing
ones. 3D tracking is a post-V1.0 goal (§36); choosing ENU now means that upgrade does
not invalidate any 2D code or recorded data.

## 2. Angles

**Canonical convention: counter-clockwise from the +x (East) axis.**

| Property | Value |
|---|---|
| Zero | +x axis (East) |
| Positive direction | Counter-clockwise (East → North is +90°) |
| Internal representation | radians, `double` |
| Wrapped range | `[-pi, +pi]` (closed; `-pi` and `+pi` both denote due West) |
| File / config representation | degrees, in `(-180, +180]` |

This is exactly what `atan2(y, x)` returns, in exactly that range. That is the whole
justification: the tracker's measurement models and their Jacobians are built out of
`atan2`, `sin`, and `cos`, and any other convention would require a conversion at every
one of those call sites. Conversions you perform hundreds of times are conversions you
will eventually forget once.

### Relationship to compass bearing

Operational radar systems normally report **compass bearing**: clockwise from North,
in `[0, 360)`. This project does not use that internally. The conversion, should real
sensor data ever be ingested, is:

```
bearing_compass_deg = (90 - theta_math_deg) mod 360
theta_math_deg      = (90 - bearing_compass_deg) mod 360   # same formula, self-inverse
```

The conversion belongs in an input adapter at the boundary and nowhere else.

### Angle wrapping

Angular differences must always be wrapped before use — particularly the Kalman filter
innovation, where an unwrapped difference across the `±pi` discontinuity produces an
error of nearly `2*pi` and will destroy a track in one update.

```
wrap(a) = atan2(sin(a), cos(a))
```

## 3. Units

SI throughout. No exceptions, no implicit scaling.

| Quantity | Unit | Name suffix |
|---|---|---|
| Position | metre | `_m` |
| Velocity | metre/second | `_mps` |
| Acceleration | metre/second² | `_mps2` |
| Time | second | `_s` |
| Angle (internal) | radian | `_rad` |
| Angle (human-authored files) | degree | `_deg` |
| Angle (machine interchange) | radian | `_rad` |
| Angular rate | radian/second | `_radps` |

**Rule: every identifier carrying a dimensioned quantity states its unit in its name.**
`range_m`, `bearing_deg`, `dt_s`, `vx_mps`. Never a bare `x`, `dt`, or `bearing`.

This is deliberately slightly verbose. The cost is a few extra characters; the benefit
is that a unit error becomes visible at the point of use, during code review, without
having to trace a variable back to its definition.

Degrees appear in files a human reads or writes -- scenario configuration, and any
report intended to be read. Machine-generated interchange between components
(`measurements.jsonl`, `tracks.jsonl`) uses radians instead, for one specific reason:
those records carry a covariance alongside each value. Writing a bearing in degrees
beside a variance in rad-squared invites exactly the unit mismatch this section exists
to prevent, and a value and its uncertainty must always share units.

## 4. Time

| Property | Value |
|---|---|
| Simulation time | seconds, `float64`, starts at `t = 0.0` |
| Ordering authority | the `t_s` field — **never** file position or arrival order |
| Wall-clock time | tracked separately, used only for performance measurement |

**Simulation time and wall-clock time are strictly separate concepts.** The tracking
engine advances on measurement timestamps and never sleeps, which keeps tests fast and
deterministic. Throughput and latency are measured independently, by timing the
processing of each cycle. Conflating the two makes a system that cannot be tested
quickly and whose performance claims mean nothing.

## 5. Identifiers

| Identifier | Owner | Rule |
|---|---|---|
| `target_id` | Scenario config | Integer, assigned by the author, stable for the run. Ground truth only |
| `sensor_id` | Scenario config | String, e.g. `radar_0`, `camera_0` |
| `track_id` | Tracker | Integer, monotonically increasing, **never reused** after deletion |

**`track_id` is not `target_id` and must never be assumed equal to it.** The tracker has
no access to ground truth; it invents track IDs as it goes. Evaluating tracking accuracy
therefore requires an explicit truth-to-track assignment step, computed after the run.
Code that indexes ground truth by `track_id` is measuring nothing and is a bug.

## 6. Data schemas

### 6.1 Ground truth — `truth.csv` (V0.1)

CSV with a header row, one row per target per timestep, ordered by `t_s` then `target_id`.

```
t_s,target_id,x_m,y_m,vx_mps,vy_mps
0.000000,1,0.000000,0.000000,8.000000,4.000000
0.100000,1,0.800000,0.400000,8.000000,4.000000
```

All floating-point fields are written with **exactly 6 decimal places**. Fixed-width
formatting is what makes SYS-003 (bit-identical reruns) mechanically checkable — a
byte comparison of two runs either matches or it does not.

Later schemas (`measurements.jsonl`, `tracks.jsonl`) are defined when the components
that produce them are built, in V0.2 and V0.3; see sections 6.2 and 6.4.

### 6.2 Sensor measurements -- `measurements.jsonl` (V0.2)

One JSON object per line, written in ascending `t_s` order. This is the only file the
tracking engine reads; it is the machine interface fixed by ADR-005, and the transport
that carries it -- file, socket, or hardware -- is an implementation detail.

```json
{"meas_id": 42, "t_s": 1.200000, "sensor_id": "radar_0", "sensor_type": "radar",
 "frame": "polar", "values": {"range_m": 223.4521, "bearing_rad": 1.1012340},
 "covariance": [[4.0, 0.0], [0.0, 0.00030462]]}
```

| Field | Meaning |
|---|---|
| `meas_id` | Monotonically increasing, unique within a run. Joins to the evaluation key |
| `t_s` | Simulation time the measurement was taken |
| `sensor_id` | Which sensor produced it |
| `sensor_type` | Selects the measurement model the tracker applies |
| `frame` | Coordinate frame of `values`; `polar` for radar, `image` for camera |
| `values` | The measurement itself. Ordered as the covariance rows are ordered |
| `covariance` | The sensor's R, in the units of `values`, row-major |

#### Camera rows (V0.9)

A camera row carries the image column a detector reported, in pixels, and nothing
else -- not an angle, and not a position (ADR-022):

```json
{"meas_id": 43, "t_s": 1.200000, "sensor_id": "camera_0", "sensor_type": "camera",
 "frame": "image", "values": {"u_px": 412.3378500}, "covariance": [[2.25]]}
```

| Quantity | Convention |
|---|---|
| `u_px` | Column, pixels, in `[0, W]`. **Increases to the right** in the image, as every image library counts them |
| Boresight `psi` | Direction the optical axis points, the angle convention of section 2. Authored as `boresight_deg` in a scenario, stored as `boresight_rad` |
| Off-boresight angle `alpha` | `wrap(theta - psi)`, where `theta` is the world bearing from the camera to the target. **Positive to the camera's left**, because section 2 is counter-clockwise |
| Projection | `u = c_x - f_x tan(alpha)`. The minus sign is the two conventions meeting: left is positive `alpha` and small `u` |
| Visible | `cos(alpha) > 0` (in front) and `u` in `[0, W]`. A row is never written for anything else, so a reported column is always inside the image |

A column on its own cannot be placed in the world: it fixes a line of sight from the
camera, with no range. To model it the tracker needs the camera's pose and
intrinsics, which `run_summary.json` records (section 6.6).

**Ground truth never appears in this file.** Which target produced a measurement, and
whether a measurement is a false alarm, are written separately to
`measurement_truth.csv`:

```
meas_id,target_id
42,1
43,-1
```

where `target_id = -1` marks a false alarm. Keeping the association key out of the
measurement stream makes it structurally impossible for the tracker to read it, rather
than merely forbidden. A tracker that could see which target produced a measurement
would score perfectly on data association while implementing none, and the resulting
metrics would be meaningless. This is the same reasoning as `track_id != target_id` in
section 5.

### 6.4 Tracker output -- `tracks.jsonl` (V0.3)

One JSON object per line, written in ascending `t_s` order: the tracker's estimate
after processing one measurement. This is the file every metric is computed from.

```json
{"kind": "update", "status": "confirmed", "t_s": 1.2, "track_id": 1, "meas_id": 42,
 "sensor_id": "radar_0",
 "state": {"x_m": -392.4, "y_m": 204.8, "vx_mps": 7.93, "vy_mps": 4.09},
 "covariance": [[2.1, 0.3, 0.9, 0.1], [0.3, 1.8, 0.1, 0.8],
                [0.9, 0.1, 1.2, 0.0], [0.1, 0.8, 0.0, 1.1]],
 "nis": 1.874}
```

| Field | Meaning |
|---|---|
| `kind` | `init` for the measurement that started the track, `update` for one that refined it, `delete` for the scan on which its life ended (V0.6) |
| `status` | `tentative`, `confirmed` or `deleted` (V0.6): where the track stood after this scan |
| `t_s` | Simulation time of the measurement this estimate incorporates |
| `track_id` | Assigned by the tracker. **Never assume it equals a `target_id`** -- see section 5 |
| `meas_id` | The measurement incorporated, or `-1` on a `delete` row, so a run can be scored without re-deriving which measurement went where |
| `sensor_id` | Which sensor produced that measurement |
| `state` | The estimate: position in metres, velocity in metres per second |
| `covariance` | The full symmetric 4x4 P, row-major, in state order `[x, y, vx, vy]` |
| `nis` | `nu' S^-1 nu` for an `update` row; **zero and meaningless on an `init` row**. Its degrees of freedom are the measurement's dimension: 2 for a radar row, **1 for a camera row** (V0.9), so NIS is only ever averaged within one sensor |

`kind` exists because an `init` row carries no innovation. Including its NIS in the
SYS-006 statistic would add a value that is not a sample of the chi-squared
distribution at all, biasing the result downward. A `delete` row carries neither an
innovation nor a measurement; it exists so that a track the tracker *decided* to end
can be told apart from one whose records merely stop because the run did -- which is
the difference SYS-012's track-continuity metric is made of. A track given a
measurement and then deleted on the same scan produces an `update` row and then a
`delete` row, in that order.

`status` is **required on every row, with no default**, and that is deliberate. A
V0.5 `tracks.jsonl` has no `status`, and scoring one as though every track were
confirmed would report figures for clutter alongside figures for targets. The reader
refuses it and names the missing field. Every accuracy figure should be filtered to
`confirmed`: a tentative row describes a candidate the tracker had not committed to,
and on a cluttered scenario the great majority of those are clutter.

The covariance is written in full rather than as its upper triangle. That costs six
numbers a line and saves every consumer from reconstructing a symmetric matrix, which
is a step that can be got wrong silently.

Precision follows the same rule as the other files -- values are rounded at the
boundary so two runs of one scenario compare byte for byte (SYS-003) -- with state at
**6 decimals**, matching `truth.csv` so an estimate and the truth it is scored against
are recorded at the same resolution, and covariance at **9 decimals**. Fewer places
for a track covariance than the 12 used for a measurement covariance, deliberately: a
measurement covariance holds a bearing variance around `3e-4 rad^2` and needs them,
while a track covariance spans roughly `1e-2` to `4e2 m^2` over a run, where 9
decimals still keeps seven significant figures at the small end and 12 would record
bits that differ between platforms.

### 6.5 Structured log -- `run.log` (V0.6)

One JSON object per line, carrying the four fields SYS-009 names plus the message.
This is the only file that records *why* the tracker did something; the others record
what it concluded.

```json
{"t_s": 15.3, "severity": "info", "component": "lifecycle", "track_id": 4,
 "message": "confirmed on hit 3 of 5 scans"}
```

| Field | Meaning |
|---|---|
| `t_s` | **Simulation** time, never the wall clock -- see below |
| `severity` | One of `trace`, `debug`, `info`, `warning`, `error` |
| `component` | Which part of the engine spoke: `app`, `tracker`, `lifecycle` |
| `track_id` | The track concerned. **Absent entirely** when a record concerns no track |
| `message` | Free text. The only unstructured field |

`track_id` is omitted rather than written as zero, so a consumer filtering by track
never has to know that one value is a sentinel.

**The timestamp is simulation time.** A wall clock would break SYS-003: the same
scenario replayed from the same seed must produce byte-identical output, and a wall
clock differs on every run. Simulation time is also the timestamp that lines up
against `truth.csv` and `tracks.jsonl`, which is the comparison anyone reading the log
wants to make. There is deliberately no option for a wall clock, because offering one
would make the correct choice the default and the alternative quietly
non-reproducible.

Severities are ordered from most to least verbose, and the order *is* the filter: a
record is emitted when its severity is at least the configured threshold
(`--log-level`, default `info`). `debug` is per-scan and `trace` is per-measurement,
so either as a default would write a log larger than the measurement stream it
describes.

Records rejected by the threshold are counted, not discarded silently. A log that is
empty because nothing happened and one that is empty because the threshold hid
everything are otherwise indistinguishable.

### 6.6 Run directory layout

Every scenario run writes to its own directory under `data/runs/`, which is
git-ignored because it is a build product reproducible from config.

```
data/runs/<scenario_name>/
  truth.csv               # V0.1  ground truth from the simulator
  measurements.jsonl      # V0.2  noisy sensor measurements (tracker input)
  measurement_truth.csv   # V0.2  evaluation key, never read by the tracker
  tracks.jsonl            # V0.3  tracker output
  metrics.json            # V0.3  computed performance metrics, reproducible from the seed
  run.log                 # V0.6  structured log
  tracker_config.json     # V0.6  the settings the run was tracked with
  timing.json             # V1.0  wall-clock and processor time; differs every run
  run_summary.json        # V0.2  what the simulator produced, and the sensors' setup
```

`run_summary.json` is what makes a run directory readable without the scenario file
that produced it. The tracker reads two of its fields:

| Field | Contents |
|---|---|
| `sensor_positions` | `{sensor_id: [x_m, y_m]}` for every sensor (V0.2) |
| `cameras` | `{sensor_id: {position_m, boresight_rad, focal_length_px, principal_point_px, image_width_px}}` for every camera; empty without one (V0.9) |

### 6.7 UDP transport (V0.9)

The same records as section 6.2, carried one per datagram to `127.0.0.1` instead of
one per line of a file ([ADR-005](design-decisions.md), [ADR-024](design-decisions.md)).

| Rule | |
|---|---|
| Payload | One line of `measurements.jsonl`, byte for byte, UTF-8, no trailing newline |
| Order | Sent in file order. A record earlier than one already processed is dropped as late |
| End of stream | `{"end_of_stream": true, "records_sent": N}`: control, not a measurement; `N` counts the records sent before it. Sent three times, 0.2 s apart; the receiver stops at the first it reads |
| Without the marker | The receiver stops after its idle timeout (default 10 s) and reports losses as unknown |
| Address | `127.0.0.1` only. The tracker binds no other interface |

`run_summary.json` is still read from the run directory: it describes the sensors'
setup, which is configuration, not a stream.

### 6.8 Timing -- `timing.json` (V1.0)

Written by the tracker beside `tracks.jsonl`. **The one output file that differs on
every run**, and kept apart for that reason: `tracks.jsonl`, `run.log` and
`metrics.json` reproduce exactly from a seed, and none of them carries a wall-clock
figure (section 4).

| Field | Contents |
|---|---|
| `scans` | Update cycles timed |
| `cycle_us` | `{mean, median, p95, max}` of one update cycle's wall-clock time, microseconds. Percentiles by nearest rank |
| `wall_s` | Wall-clock seconds from the first read to the end of the stream, reading, parsing, writing and any wait for a socket included |
| `simulated_s` | Simulation time covered: last scan's `t_s` minus the first's |
| `process_cpu_s` | Processor seconds the process used over the same span; `null` when the platform cannot report it |
| `real_time_core_share` | `process_cpu_s / simulated_s`: the share of one core needed to keep up in real time; `null` when either is unknown |

## 7. Worked example

A target at `x = 100 m`, `y = 200 m`, observed from a radar at the origin:

| Quantity | Value |
|---|---|
| `range_m` | `sqrt(100^2 + 200^2)` = `223.6068` |
| `bearing_deg` (this project) | `atan2(200, 100)` = `63.4349` |
| `bearing_compass_deg` (not used here) | `(90 - 63.4349) mod 360` = `26.5651` |

Any implementation that reports `26.57` where this table says `63.43` has a convention
bug, not a noise realization.
