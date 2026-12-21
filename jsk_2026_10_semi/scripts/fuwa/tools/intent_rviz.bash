#!/usr/bin/env bash
# RViz for the intent overlay (display only; sends no command to the robot).
# The MoveIt displays need robot_description_semantic and kinematics, which
# move_group holds as parameters but does not publish. Copy them from the
# running /move_group (tools/copy_moveit_params.py, read only), then start
# RViz with config/spread_intent.rviz.
#   source tools/setup_environment.bash hardware|local ...   (first)
#   tools/intent_rviz.bash
set -euo pipefail
cd "$(dirname "$0")/.."
params="$(mktemp --suffix=.yaml /tmp/fuwa_intent_rviz_XXXX)"
if ! python3 tools/copy_moveit_params.py "$params"; then
    echo "Could not read parameters from /move_group (is MoveIt running in ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}?)" >&2
    exit 1
fi
exec rviz2 -d "${INTENT_RVIZ_CONFIG:-config/spread_intent.rviz}" --ros-args --params-file "$params"
