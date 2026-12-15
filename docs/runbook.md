# Runbook

Every command needed to build this project, run it, reproduce every measured number,
and release a version. Written to be followed by hand, one block at a time, from a
clean clone.

All commands run from the repository root unless stated.

---

## 1. First-time setup

### Prerequisites

| Tool | Version used on DEV-1 | Install on macOS |
|---|---|---|
| Python | 3.13 | `brew install python@3.13` |
| CMake | 4.4.5 | `brew install cmake` |
| Ninja | 1.13.2 | `brew install ninja` |
| A C++17 compiler | Homebrew clang 21.1.1 | `brew install llvm` |
| `gh` (release steps only) | — | `brew install gh` |

Eigen, GoogleTest and nlohmann/json are **not** installed by hand. CMake fetches them,
pinned to the versions in `cmake/Dependencies.cmake`.

### Python environment

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install --upgrade pip && .venv/bin/pip install -e "./python[dev,video]"
```

Every Python command below uses `.venv/bin/python` explicitly, so none of them depend
on the virtual environment being activated. If you prefer to activate it:

```bash
source .venv/bin/activate
```

### C++ build

```bash
cmake -B build -G Ninja
```

```bash
cmake --build build
```

To build the way CI does, with warnings promoted to errors:

```bash
cmake -B build -G Ninja -DMSTT_WARNINGS_AS_ERRORS=ON && cmake --build build
```

Use that before committing C++ changes. The default local build leaves warnings as
warnings so it stays possible to compile mid-way through writing something.

### Sanitizer build (V0.8.1)

AddressSanitizer and UndefinedBehaviorSanitizer, in a separate build directory so
the release build's figures are never measured on instrumented code:

```bash
cmake -B build-asan -G Ninja -DCMAKE_BUILD_TYPE=Debug -DMSTT_ENABLE_SANITIZERS=ON -DMSTT_WARNINGS_AS_ERRORS=ON && cmake --build build-asan
```

```bash
ctest --test-dir build-asan --output-on-failure
```

Any report aborts the test that triggered it. Run the scenarios through
`build-asan/apps/tracker` the same way as the release tracker (`scripts/end_to_end.sh
build-asan`). Its cycle time is 100 to 500 times the release build's, so never quote
a timing from it. Two limits:

- **No leak detection on macOS.** Apple's AddressSanitizer has none; leaks are only
  checked by CI's sanitizer job on Linux.
- **Only our code is instrumented.** GoogleTest is built without the flags, so a bad
  read inside an `EXPECT_EQ(p[i], ...)` happens in GoogleTest's code, by reference,
  and is not caught. Read into a local first if a test is meant to probe memory.

### Static analysis (V0.8.1)

clang-tidy, pinned to 21.1.1 because a different version runs different checks. The
configuration, and why each excluded check is off, is in `.clang-tidy`. Any finding
fails.

```bash
.venv/bin/pip install clang-tidy==21.1.1
```

```bash
git ls-files 'src/*.cpp' 'apps/*.cpp' 'tests/*.cpp' | xargs -P 8 -n 1 .venv/bin/clang-tidy -p build --quiet --extra-arg=-isysroot$(xcrun --show-sdk-path)
```

Between three and a half and eight and a half minutes on DEV-1, depending on what else
the machine is doing. **The `-isysroot` argument is required on
macOS** and must be dropped on Linux. Without it clang-tidy cannot find `<cmath>`,
every file fails to parse, and it still prints warnings from the broken parse --
confident, specific, and wrong. V0.8.1's first run reported an unused `seed`
parameter that was plainly used. If a finding looks impossible, search the output
for `file not found` before believing it.

### GCC in Docker (V0.8.1)

`docker/Dockerfile` is the CI runner's Ubuntu release with GCC, and its default
command runs everything CI runs. On any machine with Docker:

```bash
docker build -f docker/Dockerfile -t mstt .
```

```bash
docker run --rm mstt
```

It is a test environment, not a deployment image. `.dockerignore` keeps local build
directories, virtual environments, run output, and every secret pattern from
`.gitignore` out of it: the image is built from the working tree, not from git.

---

## 2. Run the tests

Python, about 20 seconds on DEV-1:

```bash
.venv/bin/python -m pytest python/tests -q
```

C++, a few seconds:

```bash
ctest --test-dir build --output-on-failure
```

The current counts are kept in one place, the README's Testing section.

Lint and formatting, both of which CI enforces:

```bash
.venv/bin/ruff check python scripts && .venv/bin/ruff format --check python scripts
```

Everything at once:

```bash
.venv/bin/ruff check python scripts && .venv/bin/ruff format --check python scripts && .venv/bin/python -m pytest python/tests -q && ctest --test-dir build
```

---

## 3. Run the pipeline

Four stages: simulate in Python, track in C++, score in Python, plot in Python.

```bash
.venv/bin/python -m mstt.sim.run --scenario config/scenarios/H_manoeuvring.yaml
```

```bash
./build/apps/tracker --run data/runs/H_manoeuvring --q 0.5
```

The tracker's flags:

| Flag | Default | What it does |
|---|---|---|
| `--q` | 0.5 | Process noise intensity, m^2/s^3 (ADR-010, ADR-014) |
| `--gate` | 0.999 | Gating probability. **Not the textbook 0.99.** Tightened from 0.9999 at V0.8: over forty clutter fields it cuts false tracks from 21 to 12 without costing an identity ([ADR-020](design-decisions.md)). Tighter than 0.999 multiplies identity switches, because nothing yet prices how unlikely a one-scan-old track is to exist |
| `--confirm-hits` | 3 | M: detections needed to confirm a track, counting the one that initiated it |
| `--confirm-window` | 5 | N: scans it has to reach M in |
| `--delete-misses` | 4 | K: consecutive scans with no measurement before deletion |
| `--out` | `<run>/tracks.jsonl` | Output path |
| `--log` | `<run>/run.log` | Structured log path |
| `--log-level` | `info` | One of `trace`, `debug`, `info`, `warning`, `error` |

`--log-level debug` adds one record per scan, `trace` one per measurement. Either on a
601-scan run writes a log larger than the measurement stream, which is why `info` is
the default.

The tracker also writes `tracker_config.json` beside its output. The scoring tooling
reads the gate probability from it, because a gate truncates the NIS distribution
SYS-006 measures and the expected mean depends on it. A `--gate` flag on the evaluator
matched by hand would produce numbers either way, with nothing to say when they were
computed against the wrong expectation.

```bash
.venv/bin/python -m mstt.analysis.evaluate --run data/runs/H_manoeuvring
```

```bash
.venv/bin/python -m mstt.viz.plot_tracks --run data/runs/H_manoeuvring
```

Substitute any scenario name for `H_manoeuvring`. The eight available are in
`config/scenarios/`:

| Scenario | What it is for |
|---|---|
| `A_single_cv` | One target, no noise, **no sensor**. Truth only; nothing to track |
| `B_single_noisy` | One target, 5% missed detections and light clutter |
| `C_multi_target` | **V0.5 SYS-007 scenario.** Ten targets at once |
| `D_crossing` | **V0.5 association scenario.** Two targets crossing at zero separation |
| `E_missed_detections` | **V0.6 coasting scenario.** 40% of detections missing. See ADR-016 for why this tests coasting rather than deletion |
| `F_false_alarms` | **V0.6 track-management scenario.** 80% clutter; 2395 tracks initiated to confirm 2, neither false |
| `G_single_clean` | **V0.3 evaluation scenario.** Constant velocity, no clutter |
| `H_manoeuvring` | **V0.4 tuning scenario.** Two opposing 90 degree turns |

**Seven of the eight are trackable end to end at V0.6.** `A_single_cv` has no sensor,
so there is nothing to track; use `plot_truth` on it.

The three cluttered scenarios became trackable at V0.6. V0.5 initiated a track for
every unassociated measurement and deleted none, so a cluttered run grew the track
list without bound and the app refused past a ceiling rather than producing a
plausible-looking answer. Confirmation and deletion is what changed that.

The ceiling and the refusal both remain, with different wording: the tracker still
stops at `max_tracks`, and the app still exits non-zero -- now when **no track ever
confirmed**, which means every row of the output describes a candidate the tracker
never believed.

To run all eight and score them:

```bash
for s in B_single_noisy C_multi_target D_crossing E_missed_detections F_false_alarms G_single_clean H_manoeuvring I_radar_camera; do .venv/bin/python -m mstt.sim.run --scenario "config/scenarios/$s.yaml" && ./build/apps/tracker --run "data/runs/$s" && .venv/bin/python -m mstt.analysis.evaluate --run "data/runs/$s"; done
```

### Over UDP (V0.9)

The tracker can take its measurements from a loopback UDP socket instead of the file
(ADR-005, ADR-024). Start the tracker first, on port 0 to let the system pick:

```bash
./build/apps/tracker --run data/runs/I_radar_camera --udp 0 --out /tmp/udp_tracks.jsonl
```

It prints `listening on udp 127.0.0.1:<port>`. In a second terminal, replay the run to
that port, here at twenty times real time:

```bash
python -m mstt.io.udp_sender --run data/runs/I_radar_camera --port <port> --speed 20
```

The tracker stops at the end-of-stream datagram and prints a `udp` line counting late,
malformed and lost datagrams. Lost datagrams mean the tracker could not keep up: lower
`--speed`. A sanitizer build needs about 4x on F (ADR-024). Linux caps the receive
buffer at `net.core.rmem_max`; `--udp-receive-buffer` reproduces a small buffer on
macOS, which grants the default 4 MiB. To check that the tracks match file replay exactly:

```bash
scripts/udp_replay.sh build/apps/tracker data/runs/I_radar_camera
```

### Recorded footage (V0.10)

The detector needs OpenCV (`pip install -e "./python[dev,video]"`). Fetch the footage
(28.5 MB, CC0, pinned and hash-checked; not committed):

```bash
scripts/fetch_footage.sh
```

Convert the labels once. This needs the `labels` extra (`mcos-decoder` and scipy),
which nothing else uses:

```bash
.venv/bin/pip install -e "./python[labels]" && .venv/bin/python -m mstt.cv.labels
```

Score the development and held-out clips (about five minutes each; the detections
are cached beside the footage), then draw the curve:

```bash
.venv/bin/python -m mstt.cv.score --set dev --out data/video/svanstrom/score_dev.json
```

```bash
.venv/bin/python -m mstt.cv.score --set test --out data/video/svanstrom/score_test.json
```

```bash
.venv/bin/python -m mstt.viz.plot_detector_curve --dev data/video/svanstrom/score_dev.json --test data/video/svanstrom/score_test.json --out docs/figures/v0.10-detector-curve.png
```

Write one clip's detections as camera rows:

```bash
.venv/bin/python -m mstt.cv.measure --video data/video/svanstrom/Video_V/V_DRONE_070.mp4 --out /tmp/V_DRONE_070/measurements.jsonl
```

The held-out clips have been scored once, at commit `f309bbd`. Changing the detector
and re-scoring them would turn them into development clips (ADR-025).

### Choosing a plot

There are four plotting tools. `plot_truth` and `plot_run` need only the simulator's
output; `plot_tracks` and the dashboard need `tracks.jsonl`, so the tracker must have
run first.

| Command | Shows | Use it when |
|---|---|---|
| `python -m mstt.viz.plot_truth --run <dir>` | Ground truth, one colour per target, sensors marked | The targets themselves are the subject |
| `python -m mstt.viz.plot_run --run <dir>` | Truth with measurements and false alarms overlaid, plus a zoom inset | Checking the **sensor** model: how noisy the detections are, where the radar missed, how much clutter there is |
| `python -m mstt.viz.plot_tracks --run <dir>` | Three panels: trajectory, position error against the filter's own 1σ, and NIS against time | Checking the **filter**, over the whole run at once |
| `python -m mstt.viz.dashboard --run <dir>` | An animation and a still: truth, detections, camera lines of sight, every track with its ID, velocity arrow and 95% covariance ellipse, plus a zoom that follows one target (V1.0) | **Showing** a run, or watching how tracks are born, held and deleted |

```bash
.venv/bin/python -m mstt.viz.plot_tracks --run data/runs/H_manoeuvring
```

#### The dashboard (V1.0)

```bash
.venv/bin/python -m mstt.viz.dashboard --run data/runs/C_multi_target
```

Writes `dashboard.gif` and `dashboard.png` into the run directory; about a minute for
a 60-second run. By default the GIF plays at 5× real time, 10 frames a second, so
each frame covers 0.5 s of the run. `--speed`, `--fps`, `--start`, `--end` and
`--still-at` change that, `--follow N` zooms on target `N`, and `--no-gif` writes the
still alone in a few seconds.

What it draws, and what it deliberately does not:

- **The ellipse is a 95% region, drawn to scale.** Not "2σ", which in two dimensions
  holds only 86.5%. In the scene panel a confirmed track's ellipse is a few pixels
  across, which is the truth about the filter, so the zoom panel shows it instead.
- **Every detection looks the same.** The dashboard does not read the evaluation key,
  so false alarms are not marked: it shows what the tracker was given.
- **The scene includes every detection,** so in `F_false_alarms` it spans the radar's
  whole coverage and the tentative tracks that clutter starts there are in view.
- **A camera detection is a line,** from the camera along the bearing its pixel column
  implies: a column fixes a direction, never a range.
- **The zoom caption** names the confirmed track nearest the followed target, its
  error, and whether the truth lies inside its ellipse. A perfectly consistent filter
  would say "inside" 95% of the time. Measured on the default runs, over confirmed
  estimates after 5 s: **98-99%** in G, C, F and I, where the filter is underconfident
  in straight flight (mean NEES 1.87 in G, against 4.0), and **85%** in H, where it is
  overconfident in turns -- SYS-014's finding, visible frame by frame. Consecutive
  frames are correlated, so these describe the picture; SYS-014's NEES is the test.

The figures in the README are regenerated with:

```bash
.venv/bin/python -m mstt.viz.dashboard --run data/runs/C_multi_target --gif docs/figures/v1.0-dashboard.gif --still data/runs/C_multi_target/dashboard.png
```

```bash
.venv/bin/python -m mstt.viz.dashboard --run data/runs/I_radar_camera --no-gif --still docs/figures/v1.0-dashboard-fusion.png --still-at 30
```

```bash
.venv/bin/python -m mstt.viz.dashboard --run data/runs/F_false_alarms --no-gif --still docs/figures/v1.0-dashboard-clutter.png --still-at 30
```

### What each run directory contains

| File | Written by | Notes |
|---|---|---|
| `truth.csv` | simulator | Ground truth |
| `measurements.jsonl` | simulator | **The tracker's only input** |
| `measurement_truth.csv` | simulator | Evaluation key. The tracker never reads it |
| `run_summary.json` | simulator | Sensors, positions, and when each target manoeuvred |
| `tracks.jsonl` | tracker (C++) | State estimates, covariances, and each track's lifecycle status |
| `tracker_config.json` | tracker (C++) | How the run was tracked. Read by the evaluator |
| `run.log` | tracker (C++) | Structured log: why each track was confirmed or deleted |
| `metrics.json` | evaluator | RMSE, NIS, NEES, SYS-012's continuity and false tracks (V0.8), and SYS-016's time to confirm, missed targets and association (V1.0) |
| `timing.json` | tracker (C++) | Cycle time and processor use. **Differs every run**; quote it for DEV-1 only (V1.0) |
| `tracks.png` | `plot_tracks` | Trajectory, position error, NIS against time |
| `run.png` | `plot_run` | Truth with measurements and clutter overlaid |
| `truth.png` | `plot_truth` | Ground truth alone, one colour per target |
| `dashboard.gif`, `dashboard.png` | `dashboard` | The animated run and one frame of it (V1.0) |

`data/` is git-ignored. Everything in it is reproducible from `config/`.

---

## 4. Reproduce the measured results

Every number in [`test-results.md`](test-results.md) comes from these commands.

### The V1.0 benchmark

All eight trackable scenarios at seeds 1-20, generated, tracked and scored; about
six minutes on DEV-1. It prints three markdown tables (accuracy, tracking, timing)
that the docs paste as they are, and writes every run's record:

```bash
.venv/bin/python -m mstt.analysis.benchmark --seeds 1-20 --out data/runs/benchmark/benchmark.json --plot docs/figures/v1.0-benchmark.png
```

To re-print the tables or redraw the figure from that file without running anything:

```bash
.venv/bin/python -m mstt.analysis.benchmark --from data/runs/benchmark/benchmark.json --plot docs/figures/v1.0-benchmark.png
```

It exits non-zero if any run failed; failed runs are counted in the table, not
dropped. Build the release tracker first: the timing columns are only meaningful
from it, and only on DEV-1.

### The headline accuracy and consistency figures

```bash
for s in G_single_clean H_manoeuvring; do .venv/bin/python -m mstt.sim.run --scenario "config/scenarios/$s.yaml" && ./build/apps/tracker --run "data/runs/$s" --q 0.5 && .venv/bin/python -m mstt.analysis.evaluate --run "data/runs/$s"; done
```

Expect, after a 5 s settling window:

| | `G_single_clean` | `H_manoeuvring` |
|---|---|---|
| Position RMSE | 1.8072 m | 2.1422 m |
| Velocity RMSE | 0.6692 m/s | 1.7119 m/s |
| Mean NIS | 1.8717 | 2.0026 |
| Mean NEES, turning phase | — | 9.188 |

And for the two multi-target scenarios:

```bash
for s in C_multi_target D_crossing; do .venv/bin/python -m mstt.sim.run --scenario "config/scenarios/$s.yaml" && ./build/apps/tracker --run "data/runs/$s" --q 0.5 && .venv/bin/python -m mstt.analysis.evaluate --run "data/runs/$s"; done
```

| | `C_multi_target` | `D_crossing` |
|---|---|---|
| Tracks held | 10 | 2 |
| Position RMSE | 2.1830 m | 1.6927 m |
| Mean NIS | 1.9396 | 1.9681 |

These are exact, not approximate: the pipeline is deterministic for a fixed seed
(SYS-003).

### The process-noise sweep

Reproduces the V0.4 tuning table. Takes about a minute.

```bash
for q in 0.1 0.25 0.5 1.0 2.0 2.4 4.0 10.0 20.0; do ./build/apps/tracker --run data/runs/H_manoeuvring --q "$q" >/dev/null && echo -n "q=$q  " && .venv/bin/python -c "from mstt.analysis.metrics import evaluate_run; m=evaluate_run('data/runs/H_manoeuvring',settling_s=5.0); print(f'posRMSE {m.steady_state.position_rmse_m:.4f}  meanNIS {m.consistency.mean_nis:.4f} ({m.consistency.mean_nis_deviation_se:+.2f} s.e.)')"; done
```

Put the run back to the chosen value afterwards:

```bash
./build/apps/tracker --run data/runs/H_manoeuvring --q 0.5 && .venv/bin/python -m mstt.analysis.evaluate --run data/runs/H_manoeuvring
```

### Determinism (SYS-003)

```bash
.venv/bin/python -m mstt.sim.run --scenario config/scenarios/H_manoeuvring.yaml && cp data/runs/H_manoeuvring/measurements.jsonl /tmp/m1.jsonl && .venv/bin/python -m mstt.sim.run --scenario config/scenarios/H_manoeuvring.yaml && cmp /tmp/m1.jsonl data/runs/H_manoeuvring/measurements.jsonl && echo "identical"
```

### Cross-language agreement (ADR-008)

The Python reference filter and the C++ engine are verified against the same golden
vectors, from both sides:

```bash
.venv/bin/python -m pytest python/tests/test_kalman_golden_vectors.py -v
```

```bash
ctest --test-dir build -R GoldenVector --output-on-failure
```

Regenerate the golden vectors — only when the filter is **deliberately** changed:

```bash
.venv/bin/python scripts/generate_kalman_golden_vectors.py
```

---

## 5. Release procedure

The branching model is `main` / `develop` / feature branches. Features merge to
`develop`; `develop` merges to `main` for a release; tags live on `main`'s release
merge commits.

### Start a feature

```bash
git checkout develop && git pull && git checkout -b feature/<name>
```

### Before committing

```bash
.venv/bin/ruff format python scripts && .venv/bin/ruff check python scripts && .venv/bin/python -m pytest python/tests -q
```

```bash
cmake -B build -G Ninja -DMSTT_WARNINGS_AS_ERRORS=ON && cmake --build build && ctest --test-dir build --output-on-failure
```

### Open the pull request

```bash
git push -u origin feature/<name>
```

```bash
gh pr create --base develop
```

**Base `develop`, not `main`.** A feature branch targeting `main` bypasses the
integration branch.

### Release to main

Bump the version in all three places first — `CMakeLists.txt`,
`python/pyproject.toml`, `python/mstt/__init__.py`. A test enforces that they agree:

```bash
.venv/bin/python -m pytest python/tests/test_version.py -v
```

Then:

```bash
gh pr create --base main --head develop --title "Release v<X.Y.Z>"
```

After it is merged:

```bash
git checkout main && git pull
```

```bash
git tag -a v<X.Y.Z> -m "V<X.Y> - <one line>" && git push origin v<X.Y.Z>
```

**Before tagging, follow the README's Quick Start verbatim in a fresh clone of `main`**,
in a new shell, with a new virtual environment. Every other check runs in a
working copy that already has a build, a `.venv` and data; this is the only one that
sees what a newcomer sees. At V1.0 it found two broken steps that every CI job had
passed: `python` does not exist on stock macOS or Ubuntu, and `demo.sh` builds the
tracker but not the unit tests that `ctest` then looked for. It also found that a
stock Mac's `python3` is Apple's 3.9, whose old pip failed with a message that named
neither Python nor the version needed; the README now states the requirement before
the commands and upgrades pip first, so 3.9 is refused by name. Check `python3
--version` in the new shell before starting.

```bash
git clone --branch main https://github.com/tomas-mhareb/multi-sensor-target-tracker.git /tmp/fresh && cd /tmp/fresh
```

**Tag only a merged commit**, and check the version files at that commit match the tag:

```bash
git show v<X.Y.Z>:CMakeLists.txt | grep VERSION && git show v<X.Y.Z>:python/pyproject.toml | grep '^version'
```

---

## 6. Continuous integration

### Current status

**Running and green since 2026-12-13.** Latest: run 49228755981 on
`feature/v1.0-metrics` at `e26d577`, 2026-12-14. Five jobs pass on ubuntu-26.04:
1119 Python cases, with the 7 that need the compiled tracker skipped there and run in
the Docker job, which passes all 1126; 249 C++ cases plus all eight trackable scenarios end to end and
three of them over UDP, once as a release build and once under the sanitizers;
clang-tidy with no findings; and the Docker image running all of it again. The table at the end of this section lists
what each job runs.

Three faults preceded that, in sequence, and the third is the instructive one:

1. **`startup_failure`** — the workflow never loaded. Cause: the repository was
   private on a free account, where Actions minutes are capped. **Resolved** by making
   the repository public.
2. **Jobs created but never started** — abandoned with no runner assigned, annotated
   *"The job was not started because your account is locked due to a billing issue."*
   Account-level; nothing in the repository could clear it. **Resolved** on 2026-12-13.
3. **The first build that reached a compiler failed.** GCC's `-Wdangling-reference`
   rejected three lines of `test_association_golden_vectors.cpp` that Apple Clang
   accepts, and `-Werror` made it fatal. **Resolved** by returning `CsvTable::text` by
   value. Three months of macOS-only builds had hidden it; the first Ubuntu build found
   it in 54 seconds.

### If the billing lock returns

Not scriptable — it is a web-only flow:

1. Open <https://github.com/settings/billing>
2. Settle any outstanding invoice and confirm the payment method is valid
3. Check <https://github.com/settings/billing/spending_limit> for a limit of zero

Public repositories do not consume Actions minutes, so once the account is unlocked
nothing further should be needed.

### Reproducing a GCC-only failure

There is no GCC and no Docker on DEV-1, and `g++` there is Apple Clang under another
name. Since V0.8.1 any machine with Docker can reproduce the runner's GCC build with
`docker/Dockerfile` (section 1). On DEV-1 the runner is still the only GCC available:
push the branch, trigger the workflow on it (below), and read the job:

```bash
gh run list --limit 3 && gh run view <run-id> --log-failed | grep -E "error:"
```

### Checking whether CI is working

```bash
gh run list --limit 5 --json databaseId,headSha,status,conclusion,workflowName --jq '.[] | "\(.databaseId)  \(.headSha[0:7])  \(.status)/\(.conclusion)  \(.workflowName)"'
```

A healthy run shows `workflowName` as **`CI`**. A run showing an empty name is a
startup failure, which means the workflow could not be loaded at all.

When a run fails with no visible reason, the cause is often only in the check-run
annotation, which neither the run summary nor the logs display:

```bash
for id in $(gh api "repos/tomas-mhareb/multi-sensor-target-tracker/commits/$(git rev-parse HEAD)/check-runs" --jq '.check_runs[].id'); do gh api "repos/tomas-mhareb/multi-sensor-target-tracker/check-runs/$id/annotations" --jq '.[] | "[\(.annotation_level)] \(.message)"'; done
```

### Triggering CI by hand

The workflow accepts `workflow_dispatch`, added because a run that fails at startup
cannot be re-run. GitHub only offers a manual trigger once the `workflow_dispatch` key
is present on the **default branch**, so this works after the branch carrying it has
been merged to `main`:

```bash
gh workflow run ci.yml --ref develop
```

```bash
gh run watch
```

### What CI runs

| Job | Steps |
|---|---|
| **Python lint and unit tests** | `ruff check`, `ruff format --check`, `pytest`, simulator smoke test |
| **C++ build and unit tests (release)** | CMake configure with `-Werror`, build, `ctest`, `tracker --version`, then `scripts/end_to_end.sh`: all eight trackable scenarios simulated, tracked, and scored, and G, F and I replayed over UDP and compared byte for byte with file replay |
| **C++ build and unit tests (sanitizers)** | The same steps on a Debug build with ASan, UBSan, and leak detection (V0.8.1) |
| **C++ static analysis (clang-tidy)** | clang-tidy 21.1.1 over every C++ source; any finding fails (V0.8.1) |
| **Docker image builds and passes** | Builds `docker/Dockerfile` and runs its default command: both test suites, all eight scenarios and the three UDP replays |

The scorer exits non-zero when SYS-006 fails, so a filter that becomes dishonest about
its own uncertainty fails the build.

---

## 7. Known limitations at V0.4

| Limitation | Resolved at |
|---|---|
| One target, one track, no data association | V0.5 |
| SYS-014 fails during manoeuvres; no single `q` satisfies both flight phases | needs an IMM filter |
| SYS-007 cycle time unmeasured; 0.47 us single-target is a floor, not a result | V0.5–V0.6 |
| ~~The C++ engine has never been compiled or run on Linux~~ | **2026-12-13** — see section 6 |

The Linux one is resolved: the account block cleared, the first Ubuntu build failed on
a GCC-only warning, the fix landed, and run 49099974590 is green. **CON-002 is verified**
and the Ubuntu results reproduce the DEV-1 figures to the last recorded digit on all
seven trackable scenarios.
