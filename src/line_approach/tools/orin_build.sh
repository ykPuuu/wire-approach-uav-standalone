#!/usr/bin/env bash
# Low-load native build and smoke test for Jetson Orin Nano.
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
work=${1:-$repo}
jobs=${JOBS:-2}
source /opt/ros/noetic/setup.bash
cd "$repo"

if [[ $(uname -m) != aarch64 ]]; then
  echo 'This script must run on the Jetson aarch64 target.' >&2
  exit 2
fi
if [[ $(rosversion -d) != noetic ]]; then
  echo 'ROS Noetic is required.' >&2
  exit 2
fi

echo "workspace=$work jobs=$jobs"
catkin_make -DCMAKE_BUILD_TYPE=Release -DLINE_NATIVE_OPT=ON -DDIFF_NATIVE_OPT=ON -j"$jobs"
source "$repo/devel/setup.bash"

ctest_dir="$repo/build/line_approach"
if [[ -d "$ctest_dir" ]]; then
  (cd "$ctest_dir" && ctest -R 'line_checks|line_lidar_stress|line_identity|line_window|approach_checks|timing_checks|switch_checks' --output-on-failure)
fi

out=${ORIN_SMOKE_OUT:-"$repo/orin-smoke-$(date +%Y%m%d-%H%M%S)"}
mkdir -p "$out"
"$repo/devel/lib/line_approach/line_eval" --synthetic --mid360 --lidar-only --csv "$out/mid360.csv" >"$out/line_eval.log" 2>"$out/line_eval.rss"
cat "$out/line_eval.log"
cat "$out/line_eval.rss"
echo "Artifacts $out"
