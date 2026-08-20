#!/bin/bash
# Start the hardware bridge on a real Go2 (run this ON the robot).
#
#   scp go2_hardware_bridge.py cyclonedds_go2.xml start_hardware_bridge.sh unitree@<robot>:/tmp/
#   ssh unitree@<robot> 'bash /tmp/start_hardware_bridge.sh'
#
# Three environment details are not optional, each learned the hard way on a
# Go2 EDU (docs/FINDINGS.md F21):
#
#  * cyclonedds_ws must be sourced. Foxy's system Cyclone is older than 0.8 and
#    rejects the <Interfaces> element, so the config silently fails to load and
#    every node dies with "rmw handle is invalid".
#  * The config has to list wlan0 as well as eth0. The stock one lists eth0
#    only - that is the private link to the robot's MCU, so nothing reaches the
#    network.
#  * The ROS side needs its own DDS domain. The Unitree SDK creates domain 0
#    with its own config first, and rclpy cannot then create domain 0 again in
#    the same process ("Precondition Not Met").
set -e
CONFIG=${CONFIG:-/tmp/cyclonedds_go2.xml}
source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/local_setup.bash 2>/dev/null || \
    echo "warning: no cyclonedds_ws; <Interfaces> will not parse on Foxy's Cyclone"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${CONFIG}"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-1}
echo "bridging on domain ${ROS_DOMAIN_ID}; subscribers must export the same"
exec python3 "$(dirname "$0")/go2_hardware_bridge.py" "$@"
