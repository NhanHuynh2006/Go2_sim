#!/bin/bash
# One command for a whole mapping walk with the real Go2 - run it on the laptop:
#
#   bash tools/scan_map.sh lab                    # robot at the default IP
#   ROBOT_IP=10.173.122.245 bash tools/scan_map.sh lab
#
# 1. starts recording /utlidar/cloud + /utlidar/imu + /utlidar/robot_odom on the robot
# 2. you walk the robot with the remote; press Enter or Ctrl+C when back at the start
# 3. stops recording, trims the still parts on the robot, copies the rest here,
#    and builds the map: ~/go2_maps/<name>.pcd / .tum / .pgm / .yaml
#
# Recording happens on the robot, not over Wi-Fi: the link was measured at
# ~1.5-2 MB/s and the LiDAR + IMU alone need ~1.7 MB/s.
set -uo pipefail

NAME=${1:-map_$(date +%Y%m%d_%H%M%S)}
ROBOT_IP=${ROBOT_IP:-10.173.122.245}
KEY=${GO2_KEY:-$HOME/.ssh/go2_key}
OUT_DIR=${OUT_DIR:-$HOME/go2_maps}
TOOLS=$(cd "$(dirname "$0")" && pwd)
REPO=$(dirname "$TOOLS")
STAMP=$(date +%Y%m%d_%H%M%S)
BAG=maps/${NAME}_$STAMP                  # relative to the robot's home

say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
die() { printf '\n\033[1;31m!! %s\033[0m\n' "$*" >&2; exit 1; }
robot() { ssh -i "$KEY" -o ConnectTimeout=8 -o LogLevel=ERROR "unitree@$ROBOT_IP" "$@"; }

# Environment for Unitree's own DDS on the robot: domain 0, eth0 only.
ROBOT_ENV='source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"eth0\"/></Interfaces></General></Domain></CycloneDDS>"'

say "robot $ROBOT_IP, map \"$NAME\""
robot true || die "cannot ssh to unitree@$ROBOT_IP - same Wi-Fi? IP changed? (set ROBOT_IP=...)"

# A recording left over from an earlier run would keep growing for nothing.
robot '[ -f ~/maps/record.pid ] && kill -INT $(cat ~/maps/record.pid) 2>/dev/null; rm -f ~/maps/record.pid; mkdir -p ~/maps'

robot "$ROBOT_ENV
nohup ros2 bag record -o ~/$BAG /utlidar/cloud /utlidar/imu /utlidar/robot_odom \
    > ~/maps/record.log 2>&1 < /dev/null &
echo \$! > ~/maps/record.pid"
sleep 6
n=$(robot 'grep -c "Subscribed to topic" ~/maps/record.log')
[ "${n:-0}" -ge 3 ] || die "recorder did not subscribe to all three topics (see ~/maps/record.log on the robot)"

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
robot 'kill -INT $(cat ~/maps/record.pid); rm -f ~/maps/record.pid'
for _ in $(seq 20); do
    robot "[ -f ~/$BAG/metadata.yaml ]" && break
    sleep 1
done
robot "[ -f ~/$BAG/metadata.yaml ]" || die "the bag on the robot was not closed cleanly: ~/$BAG"

say "trimming the still start and end on the robot"
scp -q -i "$KEY" -o LogLevel=ERROR "$TOOLS/slim_bag.py" "unitree@$ROBOT_IP:maps/"
robot "source /opt/ros/foxy/setup.bash; python3 ~/maps/slim_bag.py ~/$BAG ~/${BAG}_slim ${SLIM_ARGS:-}" \
    || die "trimming failed - if the robot never moved, nothing was mapped (raw bag kept: ~/$BAG)"

say "copying to the laptop (about as long as the walk)"
mkdir -p "$OUT_DIR"
rsync -a --partial -e "ssh -i $KEY -o LogLevel=ERROR" \
    "unitree@$ROBOT_IP:${BAG}_slim" "$OUT_DIR/" || die "copy failed; rerun: rsync ... unitree@$ROBOT_IP:${BAG}_slim $OUT_DIR/"

say "building the map (${METHOD:-odom})"
set +u
source /opt/ros/lyrical/setup.bash
source "$REPO/go2_sim/bin/activate"
source "$HOME/ros2_ws/install/setup.bash"
set -u
"$TOOLS/map_from_bag.sh" "$OUT_DIR/$(basename "$BAG")_slim" "$OUT_DIR/$NAME" "${RATE:-2.0}" \
    || die "map building failed (bag kept: $OUT_DIR/$(basename "$BAG")_slim)"

say "done"
ls -la "$OUT_DIR/$NAME".{pcd,tum,pgm,yaml}
echo "   raw bag stays on the robot: ~/$BAG (delete when happy with the map)"
