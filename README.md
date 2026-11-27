# worm_final — worm1 vehicle workspace

This repository saves the ROS Melodic catkin source tree and the vehicle-specific
configuration currently installed on worm1 (`/robot_1`). It is the vehicle side
of the navigation and gathering experiment. Navigation and gathering algorithms
run on the ROS Noetic host in `motion_planning_ws`.

## Workspace

- Ubuntu 18.04 / ROS Melodic / aarch64
- Robot namespace: `/robot_1`
- Existing mapping and keyboard launch files remain in `src/turn_on_wheeltec_robot`
  and `src/wheeltec_robot_rc`.
- The LiDAR driver and laser TF are vehicle-specific. Verify them on each vehicle;
  do not copy this workspace over another robot's configuration.

## Navigation adapter

New additive files:

- `src/turn_on_wheeltec_robot/launch/worm_gather_bringup.launch`: starts hardware,
  LiDAR, EKF and optional AMCL without the vendor `move_base`.
- `src/wheeltec_robot_rc/launch/nav_twist_bridge.launch` and
  `src/wheeltec_robot_rc/scripts/nav_twist_to_command.py`: convert host navigation
  `geometry_msgs/Twist` on `/robot_1/nav_cmd_vel` to the chassis
  `wheeltec_robot_rc/Command` on `/robot_1/cmd_vel`. The bridge starts disabled.

A confirmed shared map and per-vehicle AMCL initial poses are still needed for
full navigation and gathering tests. Build with `catkin_make` in this directory.

## Automatic Wi-Fi preparation

Run `sudo scripts/install_ros_network.sh` once per machine. It disables Wi-Fi
power saving now and on NetworkManager reconnection. Then start this experiment
with `./start_worm_robot.sh robot_name:=robot_1 run_amcl:=false`; the wrapper
verifies power saving is off before launching ROS. The root helper accepts no
arguments and has a restricted sudo rule. No network restart is performed.
