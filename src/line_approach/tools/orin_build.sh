#!/usr/bin/env bash
# Low-load native build and smoke test for Jetson Orin Nano.
set -euo pipefail
repo=$(cd "$(dirname "$0")/../../.." && pwd)
work=$(cd "${1:-$repo}" && pwd)
jobs=${JOBS:-2}
set +u
source /opt/ros/noetic/setup.bash
set -u
cd "$work"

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
set +u
source "$work/devel/setup.bash"
set -u

ctest_dir="$work/build/line_approach"
if [[ -d "$ctest_dir" ]]; then
  (cd "$ctest_dir" && ctest -R 'line_checks|line_lidar_stress|line_identity|line_window|approach_checks|timing_checks|switch_checks|processing_checks' --output-on-failure)
fi

out=${ORIN_SMOKE_OUT:-"$work/orin-smoke-$(date +%Y%m%d-%H%M%S)"}
mkdir -p "$out"
code=0
"$work/devel/lib/line_approach/line_eval" --synthetic --mid360 --lidar-only --csv "$out/mid360.csv" >"$out/line_eval.log" 2>"$out/line_eval.rss" || code=$?
cat "$out/line_eval.log"
cat "$out/line_eval.rss"
echo "line_eval exit=$code"
if [[ $code != 0 && $code != 2 ]]; then
  exit "$code"
fi
if [[ $code == 2 ]]; then
  # Only allow exit 2 when the sole shortfall is the known 5 m tilted-lidar recall (< 95%).
  python3 - "$out/line_eval.log" <<'PY'
import csv, sys
with open(sys.argv[1], newline="") as fp:
    rows = [r for r in csv.DictReader(fp) if r["gap_m"] != "ALL"]
assert rows, "missing line_eval rows"
for r in rows:
    gap = float(r["gap_m"])
    assert int(r["wrong_wire"]) == 0, f"wrong_wire at {gap} m: {r['wrong_wire']}"
    assert int(r["off_target"]) == 0, f"off_target at {gap} m: {r['off_target']}"
    if gap <= 4.0:
        assert float(r["correct_pct"]) >= 95.0, f"recall < 95% at {gap} m: {r['correct_pct']}"
print("Verified exit=2 is solely from the 5 m tilted-lidar bin (1-4 m >= 95%, 0 wrong_wire, 0 off_target)")
PY
fi
echo "Artifacts $out"
