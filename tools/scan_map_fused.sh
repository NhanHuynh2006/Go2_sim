#!/bin/bash
# A mapping walk with BOTH LiDARs (Go2 L1 + Ouster OS1), run from the laptop:
#
#   bash tools/scan_map_fused.sh lab2
#   ROBOT_IP=10.173.122.245 bash tools/scan_map_fused.sh lab2
#
# Needs on the robot: the bridge (--lidar-rate 10), ouster_node, lidar_merge
# with a calibrated Ouster mount (~/go2_maps/ouster_extrinsic.txt, from
# lidar_calibrate), and preferably the EKF. It starts whatever of those is
# missing.
#
# 1. records /go2/lidar/merged + odometry + both IMUs on the robot (domain 1)
# 2. you walk the robot with the remote; press Enter or Ctrl+C when back at the start
# 3. copies the bag here and builds ~/go2_maps/<name>.pcd / .tum / .pgm / .yaml
#
# Recording is on the robot: the merged cloud is ~3.5 MB/s, more than the
# Wi-Fi should carry while the robot is also being driven.
set -uo pipefail
NAME=${1:-map_$(date +%Y%m%d_%H%M%S)}
ROBOT_IP=${ROBOT_IP:-10.173.122.245}
KEY=${GO2_KEY:-$HOME/.ssh/go2_key}
OUT_DIR=${OUT_DIR:-$HOME/go2_maps}
ODOM=${ODOM:-/go2/odom}
TOOLS=$(cd "$(dirname "$0")" && pwd)
STAMP=$(date +%Y%m%d_%H%M%S)
BAG=maps/${NAME}_$STAMP

say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
die() { printf '\n\033[1;31m!! %s\033[0m\n' "$*" >&2; exit 1; }
robot() { ssh -i "$KEY" -o ConnectTimeout=8 -o LogLevel=ERROR "unitree@$ROBOT_IP" "$@"; }

ROBOT_ENV='source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/local_setup.bash
source ~/go2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=1
export CYCLONEDDS_URI=file://$HOME/go2_bridge/cyclonedds_go2.xml'

say "robot $ROBOT_IP, map \"$NAME\" (L1 + Ouster)"
robot true || die "cannot ssh to unitree@$ROBOT_IP"
robot '[ -f ~/go2_maps/ouster_extrinsic.txt ]' \
    || die "the Ouster mount is not calibrated: run 'ros2 run go2_perception lidar_calibrate' on the robot first"

say "making sure the sensors are up"
robot "$ROBOT_ENV
[ \"\$(ps -o args -C python3 | grep -c go2_hardware_bridge)\" = 0 ] && \
  (cd ~/go2_bridge && setsid nohup bash ./start_hardware_bridge.sh --lidar-rate 10 --terrain-rate 5 \
     > bridge.log 2>&1 < /dev/null &) && sleep 10
for n in ouster_node lidar_merge; do
  [ \"\$(pgrep -xc \$n)\" = 0 ] && (setsid nohup ros2 run go2_perception \$n > ~/\$n.log 2>&1 < /dev/null &)
done
sleep 8"

robot '[ -f ~/maps/record_fused.pid ] && kill -INT $(cat ~/maps/record_fused.pid) 2>/dev/null; rm -f ~/maps/record_fused.pid; mkdir -p ~/maps'
robot "$ROBOT_ENV
nohup ros2 bag record -o ~/$BAG /go2/lidar/merged $ODOM /go2/odom/fused /go2/imu/data /go2/ouster/imu \
    > ~/maps/record_fused.log 2>&1 < /dev/null &
echo \$! > ~/maps/record_fused.pid"
sleep 8
n=$(robot 'grep -c "Subscribed to topic" ~/maps/record_fused.log')
[ "${n:-0}" -ge 2 ] || die "recorder did not subscribe to the merged cloud and odometry (see ~/maps/record_fused.log)"

say "RECORDING. Stand still 5 s, walk slowly, come back to the start facing the same way, stand still 5 s."
echo "   Press Enter or Ctrl+C when done."
stop=0
trap 'stop=1' INT
start=$(date +%s)
while [ $stop -eq 0 ]; do
    if read -r -t 10; then break; fi
    [ $stop -eq 1 ] && break
    size=$(robot "du -sh ~/$BAG 2>/dev/null | cut -f1")
    printf '   %4ds recorded, %s on the robot\n' $(( $(date +%s) - start )) "${size:-?}"
done
trap - INT

say "stopping the recorder"
robot 'kill -INT $(cat ~/maps/record_fused.pid); rm -f ~/maps/record_fused.pid'
for _ in $(seq 20); do
    robot "[ -f ~/$BAG/metadata.yaml ]" && break
    sleep 1
done
robot "[ -f ~/$BAG/metadata.yaml ]" || die "the bag on the robot was not closed cleanly: ~/$BAG"

say "copying to the laptop"
mkdir -p "$OUT_DIR"
rsync -a --partial -e "ssh -i $KEY -o LogLevel=ERROR" "unitree@$ROBOT_IP:$BAG" "$OUT_DIR/" \
    || die "copy failed; rerun: rsync -a unitree@$ROBOT_IP:$BAG $OUT_DIR/"

say "building the map from the merged cloud (scan matching + loop closure)"
set +u
source /opt/ros/lyrical/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -u
# slam_map, not odom_map: the Go2's leg odometry drifts in heading over a
# hundred metres (the first two-LiDAR walk came out with doubled walls and a
# skewed rectangle) and under-measures distance by ~19 %. slam_map matches each
# keyframe against the last 25, closes the loop and re-optimises. BUILD=odom
# falls back to placing every sweep with the odometry alone.
BUILDER=${BUILD:-slam}
if [ "$BUILDER" = odom ]; then TOOL=odom_map.py; else TOOL=slam_map.py; fi
python3 "$TOOLS/$TOOL" "$OUT_DIR/$(basename "$BAG")" -o "$OUT_DIR/$NAME" \
    --cloud-topic /go2/lidar/merged --odom-topic "$ODOM" --cloud-in-base --blind 0.0 \
    || die "map building failed (bag kept: $OUT_DIR/$(basename "$BAG"))"

say "done"
ls -la "$OUT_DIR/$NAME".{pcd,tum,pgm,yaml}
echo "   next: python3 tools/plan_route.py --map $OUT_DIR/$NAME --start 0 0"
echo "   (the map's origin is where this walk started, so 0 0 is the robot's spot then)"
