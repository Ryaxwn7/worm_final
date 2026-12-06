#!/usr/bin/env bash
# Run from any directory on a worm vehicle; forwards ROS launch arguments.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"$WS/integration/network/prepare_ros_network.sh"
source "$WS/devel/setup.bash"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://192.168.1.100:11311}"
if [[ -z "${ROS_IP:-}" ]]; then
  ROS_IP="$(python - <<'PY'
import os, socket
from urlparse import urlparse
host = urlparse(os.environ['ROS_MASTER_URI']).hostname
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.connect((host, 11311))
print(sock.getsockname()[0])
sock.close()
PY
)"
  export ROS_IP
fi
exec roslaunch turn_on_wheeltec_robot worm_gather_bringup.launch "$@"
