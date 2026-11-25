#!/bin/bash
# Run localisation and the tour controller ON the robot (run this on the Go2).
#
# The point is that no part of the control loop crosses Wi-Fi. The L1 sweep is
# 128 kB a message; shipping it to a laptop at 10 Hz saturates the link, and a
# saturated link starves /go2/odom - the gait then stutters because the
# controller's commands stop arriving inside the bridge's 0.5 s timeout. Here
# the sweep never leaves the robot, and only the twin (TF, the trail, the
# route) goes to the operator's RViz.
#
#   ssh unitree@<robot> 'bash ~/go2_auto/run_auto.sh'
#
# Stop it with Ctrl+C, or from the laptop:
#   ssh unitree@<robot> 'kill $(cat ~/go2_auto/auto.pid)'
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
MAP=${MAP:-$HOME/go2_maps/lab}
ROUTE=${ROUTE:-$HOME/go2_maps/lab_route.txt}
SPEED=${SPEED:-0.55}   # needs the bridge on --max-vx 0.6
INIT_X=${INIT_X:-0.0}; INIT_Y=${INIT_Y:-0.0}; INIT_YAW=${INIT_YAW:-0.0}

source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/local_setup.bash 2>/dev/null || \
    echo "warning: no cyclonedds_ws; <Interfaces> will not parse on Foxy's Cyclone"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${HOME}/go2_bridge/cyclonedds_go2.xml"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-1}
export PYTHONPATH="${HERE}:${PYTHONPATH}"

echo "$$" > "${HERE}/auto.pid"
pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null; wait 2>/dev/null; }
trap cleanup INT TERM EXIT

python3 -m go2_localization.map_localizer --ros-args \
    -p map_pcd:="${MAP}.pcd" -p init_x:="${INIT_X}" -p init_y:="${INIT_Y}" \
    -p init_yaw:="${INIT_YAW}" &
pids+=($!)

# Give the localiser its first global match before anything tries to follow a
# route: starting the controller against a map pose that has not converged
# sends it off after a carrot that is metres from where it thinks it is.
sleep 25

python3 -m go2_navigation.tour_driver --ros-args \
    -p route:="${ROUTE}" -p map:="${MAP}" -p max_speed:="${SPEED}" &
pids+=($!)

wait -n
