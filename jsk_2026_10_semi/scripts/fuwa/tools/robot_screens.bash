#!/usr/bin/env bash
# Everything to WATCH a run on the real robot, in one terminal: RViz (hand targets, paths, table and stand), the
# recognition monitor in rqt and, with DEPTH_SCALE, the cloth recognition. Then the read-only preflight check.
# It sends NO command to the robot: it prints the commands, and a person types them in another terminal.
#   DEPTH_SCALE=<metres per unit> tools/robot_screens.bash    whole flow (--fetch)
#   PART=pick tools/robot_screens.bash                        first half only: stop when the cloth is lifted
#   PART=spread tools/robot_screens.bash                      second half only: cloth attached to the hands
#   PART=close tools/robot_screens.bash                       arms only: placed close to the table, no camera
#   PERCEPTION_ARGS='model_python:=...' ...                   further arguments for perception.launch.py
#   tools/robot_screens.bash --local                          rehearsal beside a running mock MoveIt (domain 165)
# Start the robot's bringup and MoveIt first. FUWA_WORKSPACE_SETUP: the workspace's install/setup.bash.
# Ctrl+C or q closes only what this script opened.
set -eo pipefail
cd "$(dirname "$0")/.."
where=hardware mode=hardware
case "${1:-}" in
    '') ;;
    --local) where=local mode=simulation ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
esac
near=camera
if [[ "$mode" == simulation ]]; then near=0.96; fi
case "${PART:-all}" in
    all) phase=fetch; flow="--fetch --near-m $near" ;;
    pick) phase=fetch; flow="--fetch --near-m $near --stop-after PICK_LIFT" ;;
    spread) phase=spread; flow="--handover --grasp-mode attached --near-m $near" ;;
    close) phase=spread
           near="$(python3 -c "import yaml; print(yaml.safe_load(open('config/spread_walk.yaml'))['close']['near_m'])")"
           flow="--close --grasp-mode attached --near-m $near"
           echo "Place the robot so that its pelvis is $near m from the table's near edge; replace $near below by the tape's value." ;;
    *) echo "PART must be all, pick, spread or close" >&2; exit 2 ;;
esac
if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    echo "No screen here (ssh?): run this in a terminal on the PC's own desktop." >&2
    exit 1
fi
setup="${FUWA_WORKSPACE_SETUP:-$HOME/ros/colcon_ws/install/setup.bash}"
if [[ ! -f "$setup" && "$mode" == simulation ]]; then setup="$HOME/semi_ws/install/setup.bash"; fi
source tools/setup_environment.bash "$where" "$setup"
echo "Looking for MoveIt in domain $ROS_DOMAIN_ID ..."
for wait_s in 4 10 20; do      # discovery on the robot's network can be slow
    nodes="$(timeout 40 ros2 node list --no-daemon --spin-time "$wait_s" 2>/dev/null || true)"
    if grep -qx /move_group <<<"$nodes"; then break; fi
done
if ! grep -qx /move_group <<<"$nodes"; then
    echo "MoveIt (/move_group) is not running in domain $ROS_DOMAIN_ID. Start the bringup and MoveIt first." >&2
    exit 1
fi
logs="$(mktemp -d /tmp/fuwa_robot_screens_XXXX)"
pids=() names=()
start() { local name="$1"; shift; setsid "$@" >"$logs/$name.log" 2>&1 </dev/null & pids+=($!); names+=("$name"); }
cleanup() {
    trap - EXIT INT TERM
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    sleep 3
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    echo "Closed. Logs: $logs"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if [[ "$phase" == fetch && -n "${DEPTH_SCALE:-}" ]]; then
    # Captured first: grep -q ends early, and pipefail would then report the cut-off command as failed.
    info="$(timeout 20 ros2 topic info --no-daemon --spin-time 3 /cloth/corners_3d 2>/dev/null || true)"
    if grep -q 'Publisher count: [1-9]' <<<"$info"; then
        echo 'The cloth recognition is already running; not started again.'
    else
        # shellcheck disable=SC2086
        start perception ros2 launch ./launch/perception.launch.py depth_scale:="$DEPTH_SCALE" $PERCEPTION_ARGS
        echo 'Cloth recognition starting (loading the models takes a while; Enter below checks again).'
    fi
elif [[ "$phase" == fetch ]]; then
    echo 'DEPTH_SCALE is not set: the cloth recognition is not started here.'
fi
start rviz tools/intent_rviz.bash
start monitor python3 tools/perception_monitor.py
start rqt ros2 run rqt_image_view rqt_image_view /fuwa/monitor
sleep 5
run="python3 motion/g1_spread_sequence.py --mode $mode $flow"
while true; do
    for i in "${!pids[@]}"; do
        if ! kill -0 "${pids[$i]}" 2>/dev/null; then
            echo "!! ${names[$i]} has stopped; end of $logs/${names[$i]}.log:"
            tail -n 5 "$logs/${names[$i]}.log"
        fi
    done
    ready=1
    python3 tools/preflight_check.py --mode "$mode" --phase "$phase" || ready=0
    echo
    if [[ "$ready" == 1 ]]; then
        echo "事前チェック：合格。安全の保証ではない。非常停止の担当がいることを確かめ、別の端末で："
        echo "  cd $PWD"
        echo "  source tools/setup_environment.bash $where $setup"
        echo "  $run             # 計画だけ（動かない）"
        echo "  $run --execute   # 実際に動く"
    else
        echo "事前チェック：不合格。上の FAIL を直して Enter（まだ動かさない）。"
        echo "  /cmd_vel に購読者がいない場合、人と周りを確かめてから別の端末で："
        echo "  ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool \"{data: true}\""
    fi
    read -r -p 'Enter = もう一度チェック / q = 画面を閉じる: ' answer || exit 0
    if [[ "$answer" == q ]]; then exit 0; fi
done
