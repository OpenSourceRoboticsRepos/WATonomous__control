#!/usr/bin/env bash
# Real-time run: upstream mpc.launch (spline.py + mpc_main.py) and our simulator as a ROS node.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
export PYTHONPATH="/ws/src/feedback/mpc:$PYTHONPATH"
OUT="${OUT:-$(mktemp -d)}"
export ROS_LOG_DIR="${OUT}/ros_log"
# RATE: Hz of the command interpolation (config.yml: 500)
sed "s/^interpolation_rate:.*/interpolation_rate: ${RATE:-500}/" /ws/src/feedback/mpc/config.yml > "$OUT/config.yml"
roslaunch pp_feedback mpc.launch config_file_path:="$OUT/config.yml" > "$OUT/live_launch.log" 2>&1 &
LAUNCH=$!
trap 'kill -INT $LAUNCH 2>/dev/null || true; wait $LAUNCH 2>/dev/null || true' EXIT
python3 "$(dirname "$0")/live_sim.py" --out "$OUT" "$@"
