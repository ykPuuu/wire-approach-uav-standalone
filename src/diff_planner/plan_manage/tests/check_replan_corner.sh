#!/usr/bin/env bash
# Run from a sourced Noetic workspace after catkin_make replan_corner_check.
# Uses only a private master and the in-process GridMap, no vehicle nodes.
set -eo pipefail
export ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11620
export ROS_HOME="$(mktemp -d)"
echo "Corner test logs in $ROS_HOME"
roslaunch --dump-params diff_planner run_exp_single_lio.launch > "$ROS_HOME/params.yaml"
rosmaster --core -p 11620 > "$ROS_HOME/master.log" 2>&1 &
master=$!
trap 'kill "$master" 2>/dev/null || true; wait "$master" || true' EXIT
for i in {1..40}; do
  if rosparam list >/dev/null 2>&1; then break; fi
  sleep 0.1
done
kill -0 "$master"
rosparam load "$ROS_HOME/params.yaml"
rc=0
for coverage in dense sparse late; do
  rosrun diff_planner replan_corner_check "$coverage" || rc=1
done
exit "$rc"
