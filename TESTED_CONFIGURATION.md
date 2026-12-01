# worm1 experiment snapshot — 2026-12-01

Vehicle: worm1, ROS namespace `/robot_1`, address 192.168.1.141.
Vehicle platform: Ubuntu 18.04 / ROS Melodic / aarch64.
Host address used for this experiment: 192.168.1.100.

This snapshot saves the vehicle code used during mapping, localization and
navigation experiments. It includes the mapping launch fixes, map-merge script
permissions, a TF readiness gate, initial-pose topic routing, and periodic AMCL
measurement updates at 2 Hz. It does not certify all navigation scenarios.

AMCL configuration in worm_gather_bringup.launch:
- update_min_d/update_min_a = 0 (scan gate controls update frequency)
- resample_interval = 1
- recovery_alpha_slow = 0.001, recovery_alpha_fast = 0.2
- transform_tolerance = 1.2 seconds
- original high-rate scan remains available for navigation obstacle avoidance

AMCL is a system dependency installed with:
`sudo apt-get install ros-melodic-amcl`.

The host menu supplies ROS_MASTER_URI=http://192.168.1.100:11311 and
ROS_IP=192.168.1.141, and clears inherited ROS_HOSTNAME. The older standalone
start_worm_robot.sh retains its .104 fallback; explicitly set the master URI
when using that script. Navigation algorithms and grouping run on the Noetic
host, not in this vehicle repository.

Build outputs, logs, recordings and deployment rollback copies are excluded.
