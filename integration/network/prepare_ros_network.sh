#!/usr/bin/env bash
# Run before starting this experiment's ROS processes.
set -euo pipefail
if [[ ! -x /usr/local/sbin/worm-network-prepare ]]; then
  echo 'Network preparation is not installed. Run scripts/install_ros_network.sh once with sudo.' >&2
  exit 1
fi
if [[ $EUID -eq 0 ]]; then
  /usr/local/sbin/worm-network-prepare
else
  sudo -n /usr/local/sbin/worm-network-prepare || {
    echo 'Automatic Wi-Fi preparation failed. Re-run the network installer with sudo.' >&2
    exit 1
  }
fi
