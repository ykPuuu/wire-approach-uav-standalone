#!/usr/bin/env bash
# Read-only Jetson Orin Nano deployment checks. Run this on the board.
set -euo pipefail

repo=$(cd "$(dirname "$0")/../../.." && pwd)
if [[ -r /opt/ros/noetic/setup.bash ]]; then
  set +u
  source /opt/ros/noetic/setup.bash
  set -u
fi
failures=0
check() {
  local label=$1
  shift
  if "$@"; then
    printf 'PASS %-28s\n' "$label"
  else
    printf 'FAIL %-28s\n' "$label"
    failures=$((failures + 1))
  fi
}

printf 'repo %s\n' "$repo"
printf 'kernel '; uname -a
printf 'arch   '; uname -m
if [[ -r /etc/nv_tegra_release ]]; then
  cat /etc/nv_tegra_release
else
  echo 'Jetson L4T release file not found'
fi

check 'aarch64' test "$(uname -m)" = aarch64
check 'Ubuntu 20.04' grep -q 'VERSION_ID="20.04"' /etc/os-release
check 'ROS Noetic' bash -c 'source /opt/ros/noetic/setup.bash && test "$(rosversion -d)" = noetic'
check 'catkin_make' command -v catkin_make
check 'roscore tools' command -v rospack
check 'usb_cam package' bash -c 'source /opt/ros/noetic/setup.bash && rospack find usb_cam >/dev/null'
check 'CMake' command -v cmake
check 'compiler' command -v g++
check 'nvpmodel' command -v nvpmodel
check 'tegrastats' command -v tegrastats
check 'line package' bash -c 'source /opt/ros/noetic/setup.bash && test -f "$0/package.xml"' "$repo/src/line_approach"
check 'planner package' test -f "$repo/src/diff_planner/plan_manage/package.xml"
check 'px4ctrl submodule' test -f "$repo/src/realflight_modules/px4ctrl/package.xml"

if command -v nvpmodel >/dev/null 2>&1; then
  echo 'power profile'
  nvpmodel -q 2>&1 || true
fi
if command -v jetson_clocks >/dev/null 2>&1; then
  echo 'jetson_clocks is available. This read-only check does not change clocks.'
fi

echo 'No performance mode, clock, or ROS parameter was changed.'
if ((failures)); then
  echo "$failures preflight check(s) failed" >&2
  exit 1
fi
echo 'Orin preflight passed'
