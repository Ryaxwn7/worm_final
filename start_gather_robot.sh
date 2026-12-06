#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/config/worm_vehicle.conf"
export ROS_MASTER_URI="$ROS_MASTER_URI_VALUE" ROS_IP="$ROS_IP_VALUE"
unset ROS_HOSTNAME
if [[ -f "$WS/src/turn_on_wheeltec_robot/launch/worm_gather_vehicle.launch" ]]; then
  "$WS/integration/network/prepare_ros_network.sh"
  source "$WS/devel/setup.bash"
  exec roslaunch turn_on_wheeltec_robot worm_gather_vehicle.launch robot_name:="$ROBOT_NAME" "$@"
fi
exec "$WS/start_worm_robot.sh" robot_name:="$ROBOT_NAME" "$@"
