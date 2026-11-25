#!/bin/bash
# Start the hardware bridge on a real Go2 (run this ON the robot).
#
#   ssh unitree@<robot> mkdir -p go2_bridge
#   scp go2_hardware_bridge.py start_hardware_bridge.sh ../config/cyclonedds_go2.xml \
#       unitree@<robot>:go2_bridge/
#   ssh unitree@<robot> 'bash ~/go2_bridge/start_hardware_bridge.sh'
#
# Not /tmp: the robot wipes it on every boot, and the bridge then dies with
# "rmw handle is invalid" because the Cyclone config next to it is gone.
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
CONFIG=${CONFIG:-$(cd "$(dirname "$0")" && pwd)/cyclonedds_go2.xml}
source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/local_setup.bash 2>/dev/null || \
    echo "warning: no cyclonedds_ws; <Interfaces> will not parse on Foxy's Cyclone"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${CONFIG}"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-1}
echo "bridging on domain ${ROS_DOMAIN_ID}; subscribers must export the same"

# Restart on a crash. The robot's CycloneDDS 0.10 aborts the whole process when
# a peer announces a type it cannot parse - which any ROS 2 Lyrical (Fast DDS 3)
# terminal does unless it loads config/fastdds_go2.xml. One forgotten export on
# the laptop should cost two seconds of data, not the bridge. Ctrl+C still stops.
#
# The bridge runs in the background and the loop waits on it, so a signal to
# this script (Ctrl+C, or `kill` on the nohup'd loop) interrupts the wait and
# takes the bridge down with it instead of waiting for it forever.
set +e
child=
trap '[ -n "$child" ] && kill "$child" 2>/dev/null; exit 130' INT TERM
while true; do
    python3 "$(dirname "$0")/go2_hardware_bridge.py" "$@" &
    child=$!
    wait "$child"
    echo "bridge exited with $?, restarting in 2 s" >&2
    sleep 2
done
