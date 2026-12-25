#!/usr/bin/env bash
# Downloads two recordings of the paper from the public Google Drive folders of their authors, no account needed:
#   cp        NTU4DRadLM car park, 3.7 GB, and its ground truth (folder linked in github.com/zhuge2333/4DRadarSLAM)
#   URBAN_A0  MSC-RAD4R, 9.6 GB, and its RTK positions (folder linked in mscrad4r.github.io)
# Usage: docker/fetch_data.sh <data dir> [cp|URBAN_A0|all]     (default: cp)
set -euo pipefail
dir="${1:?usage: fetch_data.sh <data dir> [cp|URBAN_A0|all]}"
what="${2:-cp}"
case "$what" in cp|URBAN_A0|all) ;; *) echo "unknown recording: $what" >&2; exit 2 ;; esac
mkdir -p "$dir"
fetch() {
  curl -fL -C - --retry 20 --retry-delay 10 -o "$dir/$1" \
    "https://drive.usercontent.google.com/download?export=download&confirm=t&id=$2"
}
if [ "$what" != URBAN_A0 ]; then
  fetch cp_2022-02-26.bag 1LpMG5ii6hEdWXQq4P1zpX4P5FnVEez6y
  fetch gt_odom.txt 1LVtHzs4_v2vGdYDCIJNelxRxkEWQzW-5
fi
if [ "$what" != cp ]; then
  fetch URBAN_A0.bag 1-6IFsubkgghCd0RliozpTjEJOoveWWG6
  fetch RTK_GPS.txt 11CcQnmbyGuLb28dWqSqr94RghHuLdZMj
fi
