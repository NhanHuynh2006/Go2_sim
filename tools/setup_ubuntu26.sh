#!/bin/bash
# What this workspace needs on Ubuntu 26.04 + ROS 2 Lyrical, on top of
# ros-lyrical-desktop (which already brings RViz, Gazebo Jetty via ros_gz,
# gz_ros2_control, ros2_control, robot_localization and slam_toolbox).
#
#   sudo bash tools/setup_ubuntu26.sh                 # ROS packages only
#   sudo bash tools/setup_ubuntu26.sh --dds-buffers   # also raise socket buffers
#
# Only ros-lyrical-* packages, all under /opt/ros/lyrical. Python packages go in
# the project venv instead (tools/setup_venv.sh), never in the system Python.
#
# Checked against apt on 2026-09-11. Not released for Lyrical yet, so not
# listed: navigation2 (metapackage), nav2_bringup, nav2_smac_planner,
# effort_controllers. go2_navigation falls back to NavFn when Smac is missing.
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "run with sudo: sudo bash $0" >&2
    exit 1
fi

apt-get update

apt-get install -y \
    ros-lyrical-rmw-cyclonedds-cpp \
    ros-lyrical-pcl-ros \
    ros-lyrical-perception-pcl \
    ros-lyrical-pointcloud-to-laserscan \
    ros-lyrical-tf-transformations \
    ros-lyrical-foxglove-bridge \
    ros-lyrical-nav2-common \
    ros-lyrical-nav2-msgs \
    ros-lyrical-nav2-util \
    ros-lyrical-nav2-ros-common \
    ros-lyrical-nav2-core \
    ros-lyrical-nav2-lifecycle-manager \
    ros-lyrical-nav2-map-server \
    ros-lyrical-nav2-amcl \
    ros-lyrical-nav2-costmap-2d \
    ros-lyrical-nav2-voxel-grid \
    ros-lyrical-nav2-behavior-tree \
    ros-lyrical-nav2-bt-navigator \
    ros-lyrical-nav2-behaviors \
    ros-lyrical-nav2-controller \
    ros-lyrical-nav2-regulated-pure-pursuit-controller \
    ros-lyrical-nav2-rotation-shim-controller \
    ros-lyrical-nav2-planner \
    ros-lyrical-nav2-navfn-planner \
    ros-lyrical-nav2-theta-star-planner \
    ros-lyrical-nav2-smoother \
    ros-lyrical-nav2-velocity-smoother \
    ros-lyrical-nav2-waypoint-follower \
    ros-lyrical-nav2-collision-monitor \
    ros-lyrical-nav2-simple-commander \
    ros-lyrical-nav2-rviz-plugins

# Opt-in, because it is a system setting rather than a package: the Go2 map
# cloud is one large sample, and Linux's default socket buffers can drop it over
# Wi-Fi. Unitree's own SLAM guide sets the same two values.
if [ "${1:-}" = "--dds-buffers" ]; then
    cat > /etc/sysctl.d/60-ros-dds-buffers.conf <<'EOF'
net.core.rmem_max=52428800
net.core.wmem_max=52428800
EOF
    sysctl --system >/dev/null
    echo "DDS socket buffers raised (remove /etc/sysctl.d/60-ros-dds-buffers.conf to undo)"
fi

echo
echo "done. next, as your normal user:"
echo "  cd ~/ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install"
