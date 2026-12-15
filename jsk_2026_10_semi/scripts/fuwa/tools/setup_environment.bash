# Source this file: source tools/setup_environment.bash hardware|local [workspace/install/setup.bash]
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo 'Source this script: source tools/setup_environment.bash hardware|local [workspace/install/setup.bash]' >&2
    exit 1
fi
_fuwa_mode="${1:-}"
_fuwa_workspace="${2:-${FUWA_WORKSPACE_SETUP:-}}"
if [[ "$_fuwa_mode" != hardware && "$_fuwa_mode" != local ]]; then
    echo 'Choose hardware or local: source tools/setup_environment.bash hardware|local [workspace/install/setup.bash]' >&2
    return 1
fi
if [[ ! -f /opt/ros/jazzy/setup.bash || ( -n "$_fuwa_workspace" && ! -f "$_fuwa_workspace" ) ]]; then
    echo "ROS Jazzy or workspace setup.bash not found: $_fuwa_workspace" >&2
    return 1
fi
source /opt/ros/jazzy/setup.bash
if [[ -n "$_fuwa_workspace" ]]; then
    source "$_fuwa_workspace" || return 1
fi
if [[ "$_fuwa_mode" == hardware ]]; then
    export ROS_DOMAIN_ID=164 FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
    unset ROS_LOCALHOST_ONLY
    export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
else
    export ROS_DOMAIN_ID="${FUWA_LOCAL_DOMAIN_ID:-165}"
    if [[ "$ROS_DOMAIN_ID" == 164 ]]; then
        echo 'Local domain must differ from hardware domain 164' >&2
        return 1
    fi
    export ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset FASTDDS_BUILTIN_TRANSPORTS
fi
unset _fuwa_mode _fuwa_workspace
