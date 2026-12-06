#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/config/worm_vehicle.conf"
export ROS_MASTER_URI="$ROS_MASTER_URI_VALUE" ROS_IP="$ROS_IP_VALUE"
unset ROS_HOSTNAME
exec "$WS/start_worm_robot.sh" robot_name:="$ROBOT_NAME" "$@"
