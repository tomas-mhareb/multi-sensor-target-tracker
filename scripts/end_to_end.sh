#!/usr/bin/env bash
# The whole pipeline: simulate in Python, track in C++, score in Python, for every
# trackable scenario. Run by CI (both build variants) and by the Docker image, so
# the three agree on what "end to end passes" means.
#
#   scripts/end_to_end.sh [build-dir]      (default: build)
#
# Each unit test proves a part works in isolation; only this proves the parts agree
# about the files between them. A schema mismatch between the Python writer and the
# C++ reader shows up here and in no unit test on either side.
#
# The evaluation exits non-zero when SYS-006 fails, so a filter that becomes
# dishonest about its own uncertainty fails the run rather than quietly producing a
# worse number in a report nobody reads.
set -euo pipefail

build_dir="${1:-build}"
tracker="$build_dir/apps/tracker"
test -x "$tracker" || { echo "no tracker at $tracker; build first" >&2; exit 1; }
"$tracker" --version

# All eight trackable scenarios, because each exercises a different path: G is the
# constant-velocity case the filter's model matches, H adds turns it does not, D is
# two targets crossing at zero separation, C is ten targets at once (the SYS-007
# case), B has missed detections and light clutter, E is 40 percent missed
# detections, F is 80 percent clutter -- the case that needs V0.6 track
# management to terminate at all -- and I is G with a camera added (V0.9), the only
# scenario with a sensor that measures no range.
#
# A_single_cv is excluded: it has no sensor, so there is nothing to track.
for scenario in G_single_clean H_manoeuvring D_crossing C_multi_target \
                B_single_noisy E_missed_detections F_false_alarms I_radar_camera; do
    run="data/runs/$scenario"
    python -m mstt.sim.run --scenario "config/scenarios/$scenario.yaml"
    "$tracker" --run "$run"
    test -s "$run/tracks.jsonl"
    # V0.6 outputs, asserted rather than assumed: the lifecycle log and the
    # configuration the evaluator reads the gate from.
    test -s "$run/run.log"
    test -s "$run/tracker_config.json"
    python -m mstt.analysis.evaluate --run "$run"
    # V0.8: SYS-012 requires continuity and false-track count for every scenario
    # run, so their presence is asserted, not assumed.
    python -c "import json, sys; c = json.load(open(sys.argv[1]))['continuity']; [c[k] for k in ('identity_switches', 'false_tracks', 'min_continuity')]" "$run/metrics.json"
    # V1.0: section 17's latency, missed targets and association rates, and the
    # timing the tracker records beside its output.
    python -c "import json, sys; a = json.load(open(sys.argv[1]))['association']; [a[k] for k in ('mean_time_to_confirm_s', 'missed_targets', 'correctly_associated_fraction')]" "$run/metrics.json"
    python -c "import json, sys; t = json.load(open(sys.argv[1])); assert t['scans'] > 0 and t['cycle_us']['p95'] > 0 and t['simulated_s'] > 0" "$run/timing.json"
    python -m mstt.viz.plot_tracks --run "$run"
done
# V0.9: the UDP transport of ADR-005 must give the same tracks as the file. F is
# the heaviest stream (clutter), I the only one with two sensors per instant.
# UDP_REPLAY_SPEED (default 20x real time) must leave the tracker faster than its
# feed, or the kernel drops datagrams and the comparison is refused; CI lowers it
# for the sanitizer build.
for scenario in G_single_clean F_false_alarms I_radar_camera; do
    scripts/udp_replay.sh "$tracker" "data/runs/$scenario" "${UDP_REPLAY_SPEED:-20}"
done

echo "end to end: all eight scenarios passed, and three over UDP"
