# Demo

Two ways to see the project: run it yourself in about two minutes, or watch the narrated
walkthrough.

## Run it

```bash
scripts/demo.sh
```

Builds the tracker if there is none, then simulates, tracks, scores and draws three
scenarios: ten targets at once, radar and camera fused, and one target among four
false alarms per scan. On DEV-1, from a fresh clone: 135 s the first time, of which
the one-off C++ build is about 55 s; 80 s after that; 7 s with `--quick`, which skips
the animation.
Every number it prints is computed from the run it has just made. The dashboard is
written to `data/runs/<scenario>/dashboard.png`, and the animation to
`data/runs/C_multi_target/dashboard.gif`.

## The walkthrough: script and shot list

A 60-90 second screen recording with voice-over, for recruiters and engineers alike.
About 210 words: read at 150 words a minute, it runs about 85 seconds. Every number is a
measured result; its source is in the right-hand column so it can be checked, and
re-checked if a later version changes it.

| Time | On screen | Say | Source of every number |
|---|---|---|---|
| 0:00 | The README's title and the dashboard animation | "This is a multi-sensor target tracker. It follows moving objects using noisy radar and camera measurements, the way air-traffic or robotics software does, all in simulation." | |
| 0:10 | `docs/architecture.md`, the first diagram | "Python simulates the world and the sensors. A C++17 engine does the tracking. Python scores the result against the ground truth -- which the tracker never sees." | |
| 0:20 | The dashboard zoom panel: grey detections, the blue track, the ellipse | "Grey dots are raw radar detections. The blue line is the Kalman filter's estimate, and the ellipse is how sure it is. The filter is about four times more accurate than the measurements it is given." | `test-results.md`, V1.0 benchmark: C_multi_target 4.25 ± 0.05× (2.80-5.44× across scenarios) |
| 0:32 | The full animation, ten targets | "Ten targets at once. Each detection is matched to a track by a global assignment, and tracks are confirmed and deleted automatically. On my laptop that takes about sixteen microseconds per update." | Benchmark timing, C_multi_target: 15.9 µs mean cycle, DEV-1 |
| 0:44 | `docs/figures/v1.0-dashboard-fusion.png` | "Adding a camera, which measures direction but not range, cuts position error by a quarter." | V0.9 fusion study: 0.743 ± 0.012 of radar-only, 40 seeds |
| 0:52 | `docs/figures/v1.0-dashboard-clutter.png` | "With eighty per cent of detections false, it still holds the one real target." | Benchmark, F_false_alarms: the target confirmed in 20 of 20 runs |
| 0:58 | A green GitHub Actions run, then `docs/test-plan.md` | "Over thirteen hundred tests run on Linux on every pull request, the C++ again under memory sanitizers, and every requirement traces to its tests." | README Testing section: 1375 tests |
| 1:08 | `docs/figures/v1.0-benchmark.png` | "Every number is measured, over eight scenarios and twenty seeds each. And the limits are written down too: in sharp turns, the filter is overconfident." | Benchmark; SYS-014, open |
| 1:18 | The README | "The code, the tests and the results are all in the repository." | |

What it covers from the spec's section 31: problem, architecture, simulation, noisy
radar, Kalman tracking, multiple targets, fusion, test automation, performance
graphs and the dashboard -- all ten, in a little over a minute.

**If a number changes**, change the script: the source column says where to look.

### Recording it

1. Run `scripts/demo.sh` first, so the dashboard files are fresh.
2. Open each item in the shot list in its own tab or window, in order.
3. On macOS, `Cmd-Shift-5` records the screen; record the voice at the same time, or
   separately and join them.
4. **Before recording, hide anything personal**: the terminal prompt's user name and
   path, browser bookmarks and other tabs, notifications (turn on Do Not Disturb),
   and any signed-in account.
5. Read the script once aloud before recording. Say it in your own words if that is
   more natural -- the numbers are what must not change.
