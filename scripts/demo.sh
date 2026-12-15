#!/usr/bin/env bash
# The project in one command: three scenarios simulated, tracked, scored and drawn.
#
#   scripts/demo.sh [--quick]
#
# Builds the tracker first if there is none. Then, for each of three scenarios:
# simulate the sensors in Python, track in C++, score the run against the ground
# truth, and render the dashboard. On DEV-1: about 80 seconds once the tracker is
# built (the first build adds about a minute); --quick skips the animation and
# writes stills only, in about 7 seconds.
#
# It builds the tracker alone, not the unit tests; `cmake --build build` builds
# those before `ctest`.
#
#   C_multi_target   ten targets at once, one radar
#   I_radar_camera   one target, radar and camera fused
#   F_false_alarms   one target among four false alarms per scan
#
# Every number it prints is computed from the run it has just made. This is also
# the script the recorded walkthrough (docs/demo.md) is filmed from.
set -euo pipefail
cd "$(dirname "$0")/.."

quick=false
[[ "${1:-}" == "--quick" ]] && quick=true

if [[ -n "${PYTHON:-}" ]]; then
    python="$PYTHON"
elif [[ -x .venv/bin/python ]]; then
    python=.venv/bin/python
else
    python=python3
fi
tracker=build/apps/tracker

banner() { printf '\n=== %s ===\n' "$1"; }

if [[ ! -x "$tracker" ]]; then
    banner "Building the C++ tracker"
    cmake -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
    cmake --build build --target tracker -j
fi
"$tracker" --version

for scenario in C_multi_target I_radar_camera F_false_alarms; do
    run="data/runs/$scenario"
    banner "$scenario: simulate (Python)"
    "$python" -m mstt.sim.run --scenario "config/scenarios/$scenario.yaml"

    banner "$scenario: track (C++)"
    "$tracker" --run "$run"

    banner "$scenario: score against the ground truth (Python)"
    "$python" -m mstt.analysis.evaluate --run "$run"

    banner "$scenario: dashboard"
    if [[ "$scenario" == C_multi_target && "$quick" == false ]]; then
        "$python" -m mstt.viz.dashboard --run "$run"
    else
        "$python" -m mstt.viz.dashboard --run "$run" --no-gif
    fi
done

banner "Done"
echo "Open data/runs/<scenario>/dashboard.png (and dashboard.gif for C_multi_target)."
