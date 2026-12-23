#!/usr/bin/env bash
# Lockstep closed loop with the upstream classes; see closed_loop.py for the criterion.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
export PYTHONPATH="/ws/src/feedback/mpc:$PYTHONPATH"
OUT="${OUT:-$(mktemp -d)}"
exec python3 "$(dirname "$0")/closed_loop.py" --out "$OUT" --courses "${COURSES:-10}" "$@"
