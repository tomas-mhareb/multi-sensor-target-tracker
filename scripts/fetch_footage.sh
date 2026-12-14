#!/usr/bin/env bash
# Fetch the recorded footage V0.10 is measured on, and check every file.
#
#   scripts/fetch_footage.sh [dest]      (default: data/video/svanstrom)
#
# The Svanström Drone Detection Dataset, CC0 1.0 (public domain):
#   https://github.com/DroneDetectionThesis/Drone-detection-dataset
#   doi:10.5281/zenodo.5500576
# Only the 114 visible-light drone clips and their label files, 28.5 MB. Nothing is
# committed: data/ is git-ignored.
#
# Pinned to one commit of the dataset, so an upstream change cannot alter what was
# measured, and each file is checked against the git blob hash that commit records:
# a truncated or substituted download fails here, not later as a strange result.
#
# Needs curl, git and python3 (for reading the JSON listing). No account or token.
# Then convert the labels once (needs the 'labels' extra; see the runbook):
#   python -m mstt.cv.labels
set -euo pipefail

repo="DroneDetectionThesis/Drone-detection-dataset"
commit="442d0c6750708cc221636f7a1fd31cbd8cb0aeb8"   # 2026-04-26
dest="${1:-data/video/svanstrom}/Video_V"
mkdir -p "$dest"

listing="$(curl -sfL "https://api.github.com/repos/$repo/contents/Data/Video_V?ref=$commit")"
manifest="$(python3 -c '
import json, re, sys
for f in json.loads(sys.stdin.read()):
    if re.fullmatch(r"V_DRONE_\d+(_LABELS\.mat|\.mp4)", f["name"]):
        print(f["name"], f["sha"])
' <<< "$listing")"

count=0
while read -r name sha; do
    target="$dest/$name"
    if [[ ! -f "$target" || "$(git hash-object "$target")" != "$sha" ]]; then
        curl -sfL "https://raw.githubusercontent.com/$repo/$commit/Data/Video_V/$name" -o "$target"
    fi
    got="$(git hash-object "$target")"
    if [[ "$got" != "$sha" ]]; then
        echo "hash mismatch for $name: expected $sha, got $got" >&2
        exit 1
    fi
    count=$((count + 1))
done <<< "$manifest"

[[ "$count" -eq 228 ]] || { echo "expected 228 files (114 clips), found $count" >&2; exit 1; }
echo "footage: $count files in $dest, every one matching commit ${commit:0:7}"
