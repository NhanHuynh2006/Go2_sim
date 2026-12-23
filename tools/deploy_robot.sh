#!/bin/bash
# Push the navigation stack to the Go2's Orin and build it there.
#
#   bash tools/deploy_robot.sh                    # ROBOT_IP=10.173.122.245 by default
#
# Copies go2_localization, go2_navigation, go2_perception and the bridge script,
# rebuilds the three packages (entry points and launch files are installed by
# colcon, so copying sources alone is not enough -- on 2026-09-16 an edited
# launch file sat unused for a day because install/ held a copy), checks that
# KISS-ICP imports, and prints what is installed.
set -euo pipefail
ROBOT_IP=${ROBOT_IP:-10.173.122.245}
KEY=${GO2_KEY:-$HOME/.ssh/go2_key}
HERE=$(cd "$(dirname "$0")/.." && pwd)
SSH="ssh -i $KEY -o ConnectTimeout=8 -o LogLevel=ERROR unitree@$ROBOT_IP"
say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }

say "copying sources to $ROBOT_IP"
for pkg in go2_localization go2_navigation go2_perception; do
    rsync -a --exclude '__pycache__' --exclude '.pytest_cache' \
        -e "ssh -i $KEY -o LogLevel=ERROR" "$HERE/$pkg/" "unitree@$ROBOT_IP:go2_ws/src/$pkg/"
done
rsync -a -e "ssh -i $KEY -o LogLevel=ERROR" "$HERE/go2_bringup/scripts/go2_hardware_bridge.py" \
    "unitree@$ROBOT_IP:go2_bridge/go2_hardware_bridge.py"

say "building on the robot"
$SSH 'source /opt/ros/foxy/setup.bash && cd ~/go2_ws && colcon build --symlink-install \
      --packages-select go2_localization go2_navigation go2_perception 2>&1 | tail -3'

say "checking"
$SSH 'python3 -c "import kiss_icp; print(\"kiss-icp\", kiss_icp.__version__)" 2>/dev/null \
        || { echo "kiss-icp missing: installing"; pip3 install --user kiss-icp; }
      source /opt/ros/foxy/setup.bash; source ~/go2_ws/install/setup.bash
      for exe in lidar_odometry map_localizer3d; do ros2 pkg executables go2_localization | grep -q "$exe" && echo "ok  go2_localization $exe"; done
      for exe in terrain_map cmd_smoother tour_driver; do ros2 pkg executables go2_navigation | grep -q "$exe" && echo "ok  go2_navigation $exe"; done'
