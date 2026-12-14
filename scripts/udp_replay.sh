#!/usr/bin/env bash
# ADR-005's promise, checked: the same run tracked over UDP gives byte-identical
# tracks to the same run read from its file.
#
#   scripts/udp_replay.sh <tracker> <run-dir> [speed]      (default speed: 20)
#
# Run after the file replay of <run-dir>, whose tracks.jsonl is the reference. The
# UDP run writes to a scratch directory, so the reference is never overwritten.
# Loopback only: the tracker binds 127.0.0.1 and the sender sends there.
set -euo pipefail

tracker="$1"
run="$2"
speed="${3:-20}"
scratch="$(mktemp -d)"
tracker_pid=""
cleanup() {
    if [[ -n "$tracker_pid" ]] && kill -0 "$tracker_pid" 2>/dev/null; then
        kill "$tracker_pid"
    fi
    rm -rf "$scratch"
}
trap cleanup EXIT

cp "$run/run_summary.json" "$scratch/"
"$tracker" --run "$scratch" --udp 0 --udp-idle-timeout 30 > "$scratch/stdout" 2>&1 &
tracker_pid=$!

# A datagram sent before the port is bound is gone, so wait for the tracker to say
# where it is listening. Up to 10 s, for a sanitizer build on a slow runner.
port=""
for _ in $(seq 100); do
    port="$(sed -n 's/^listening on udp 127\.0\.0\.1:\([0-9]*\).*/\1/p' "$scratch/stdout")"
    [[ -n "$port" ]] && break
    kill -0 "$tracker_pid" 2>/dev/null || { cat "$scratch/stdout" >&2; exit 1; }
    sleep 0.1
done
[[ -n "$port" ]] || { echo "tracker never reported a port" >&2; cat "$scratch/stdout" >&2; exit 1; }

python -m mstt.io.udp_sender --run "$run" --port "$port" --speed "$speed"
wait "$tracker_pid"
tracker_pid=""

grep '^udp ' "$scratch/stdout"
grep -q '^udp .*; 0 late, 0 malformed, 0 lost$' "$scratch/stdout" || {
    echo "datagrams were dropped; the comparison below would not be like for like" >&2
    exit 1
}
cmp "$run/tracks.jsonl" "$scratch/tracks.jsonl"
echo "udp replay of $run: tracks byte-identical to file replay"
