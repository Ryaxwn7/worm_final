#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/config/worm_vehicle.conf"
"$WS/integration/network/prepare_ros_network.sh"
source "$WS/devel/setup.bash"
export ROS_MASTER_URI="$ROS_MASTER_URI_VALUE" ROS_IP="$ROS_IP_VALUE"
exec roslaunch turn_on_wheeltec_robot worm_gather_vehicle.launch "robot_name:=$ROBOT_NAME" "$@"
