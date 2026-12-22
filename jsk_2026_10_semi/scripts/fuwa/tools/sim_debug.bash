#!/usr/bin/env bash
# Everything for watching the sequence without the robot, in one terminal:
# mock MoveIt + simulation/mock_world.py (MuJoCo window: cloth and fingers) + RViz + rqt (recognition monitor), then the sequence itself.
#   tools/sim_debug.bash                          whole flow (--fetch)
#   PART=pick tools/sim_debug.bash                 first half only: fetch the cloth, stop when it is lifted
#   PART=spread tools/sim_debug.bash              second half only: the cloth is attached to the hands, then spread
#   PART=close tools/sim_debug.bash               the robot already stands close to the table: no camera, no long walk
#   PICK=top tools/sim_debug.bash                 pick from above, from a stand as low as the table
#   tools/sim_debug.bash --nominal-walk           further options for g1_spread_sequence.py
#   WORLD_ARGS='--turn-scale 0.93 --walk-scale 1.05' tools/sim_debug.bash     walk and turn badly
#   WORLD_ARGS='--grip fingers' tools/sim_debug.bash      hold the cloth by finger friction only
#   PHYSICS=0 tools/sim_debug.bash                without MuJoCo: a flat cloth that passes through things
#   VIEW=0 tools/sim_debug.bash                   no windows
# Local domain only; never talks to the robot. Stops only what it started.
set -eo pipefail
cd "$(dirname "$0")/.."
source tools/setup_environment.bash local "${FUWA_WORKSPACE_SETUP:-$HOME/semi_ws/install/setup.bash}"
nodes="$(timeout 20 ros2 node list --no-daemon --spin-time 4 2>/dev/null || true)"
if grep -qx /move_group <<<"$nodes"; then
    echo "Another MoveIt is already running in the simulation domain $ROS_DOMAIN_ID; stop it first." >&2
    exit 1
fi
case "${PART:-all}" in
    all) flow=(--fetch) ;;
    pick) flow=(--fetch --stop-after PICK_LIFT) ;;
    spread) flow=(--handover --grasp-mode attached --near-m 0.96) ;;
    close) flow=(--close --grasp-mode attached)
           near="$(python3 -c "import yaml; print(yaml.safe_load(open('config/spread_walk.yaml'))['close']['near_m'])")"
           WORLD_ARGS="--table-near $near $WORLD_ARGS" ;;
    *) echo "PART must be all, pick, spread or close" >&2; exit 1 ;;
esac
PICK="${PICK:-scoop}"
if [[ "${PART:-all}" =~ ^(all|pick)$ ]]; then flow+=(--pick-style "$PICK"); fi
WORLD_ARGS="--pick-style $PICK $WORLD_ARGS"
logs="$(mktemp -d /tmp/fuwa_sim_debug_XXXX)"
pids=()
start() { local name="$1"; shift; setsid "$@" >"$logs/$name.log" 2>&1 </dev/null & pids+=($!); }
cleanup() {
    trap - EXIT INT TERM
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    sleep 3
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    echo "Logs: $logs"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
start moveit ros2 launch ./launch/g1_local_moveit.launch.py rviz:=false
if [[ "${PHYSICS:-1}" != 0 && ! -d simulation/.venv ]]; then
    echo "simulation/.venv (MuJoCo) is missing: running with a flat cloth, without physics." >&2
    PHYSICS=0
fi
if [[ "${PHYSICS:-1}" != 0 ]]; then
    if [[ "${VIEW:-1}" != 0 ]]; then WORLD_ARGS="--view $WORLD_ARGS"; fi
    WORLD_ARGS="--physics $WORLD_ARGS"
fi
# shellcheck disable=SC2086
start world python3 simulation/mock_world.py $WORLD_ARGS
start monitor python3 tools/perception_monitor.py
echo 'Starting the mock MoveIt ...'
ready=0
for _ in $(seq 60); do
    if grep -q 'You can start planning now' "$logs/moveit.log" &&
       grep -q 'activated upper_body_controller' "$logs/moveit.log" &&
       grep -q 'activated joint_state_broadcaster' "$logs/moveit.log"; then ready=1; break; fi
    sleep 1
done
if [[ "$ready" != 1 ]]; then echo "The mock MoveIt did not start; see $logs/moveit.log" >&2; exit 1; fi
sleep 1
if [[ "${VIEW:-1}" != 0 ]]; then
    # Fixed frame map: the robot walks through the room. MoveIt's planned-path robot would stay behind
    # (that display ignores TF changes), so it is off; the hand targets and paths are still drawn.
    python3 - config/spread_intent.rviz "$logs/sim.rviz" <<'PY'
import sys
import yaml
cfg = yaml.safe_load(open(sys.argv[1]))
manager = cfg['Visualization Manager']
manager['Global Options']['Fixed Frame'] = 'map'
for display in manager['Displays']:
    # MoveIt keeps the table and the stand relative to the robot: they would turn with it. mock_world
    # draws them (white outlines) and the real ones instead.
    if display['Class'] in ('moveit_rviz_plugin/Trajectory', 'moveit_rviz_plugin/PlanningScene',
                            'rviz_default_plugins/Marker', 'rviz_default_plugins/DepthCloud'):
        display['Enabled'] = False
    if display['Name'].startswith('Intent'):
        display['Namespaces'] = {'intent/walk': False, 'intent/arm': True, 'intent/status': True}
    if display['Class'] == 'rviz_default_plugins/Grid':
        display['Offset'] = {'X': 0, 'Y': 0, 'Z': 0}
manager['Views']['Current'].update({'Distance': 4.2, 'Focal Point': {'X': .5, 'Y': -.4, 'Z': .6}})
yaml.safe_dump(cfg, open(sys.argv[2], 'w'), sort_keys=False)
PY
    start rviz env INTENT_RVIZ_CONFIG="$logs/sim.rviz" tools/intent_rviz.bash
    start rqt ros2 run rqt_image_view rqt_image_view /fuwa/monitor
fi
status=0
# Ctrl+C must reach the sequence (it stops walking and opens its recovery menu), not end this script.
trap : INT
python3 motion/g1_spread_sequence.py --mode simulation --execute "${flow[@]}" "$@" || status=$?
exit "$status"
