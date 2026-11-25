#!/bin/bash
# A map of the real robot's surroundings from one recorded walk:
# bag -> <out>.pcd (3D) + <out>.tum (trajectory) -> <out>.pgm/.yaml (Nav2).
#
#   tools/map_from_bag.sh ~/go2_maps/lab_slim ~/go2_maps/lab
#   METHOD=fastlio tools/map_from_bag.sh ~/go2_maps/lab_slim ~/go2_maps/lab 2.0   # rate
#
# METHOD=odom (default) places every L1 sweep with the robot's own odometry
# (/utlidar/robot_odom) - see tools/odom_map.py for why: on the first real walk
# the head-mounted L1 saw mostly ground, FAST-LIO had nothing to hold on to
# along the corridor and diverged, while the robot's odometry closed a 122 m loop
# to 1.2 m. METHOD=fastlio is kept for places with walls close all around.
#
# The bag comes from the robot (docs: RUN.md 6.2) - /utlidar/cloud, /utlidar/imu
# and /utlidar/robot_odom recorded straight off the Unitree DDS, cut down by
# slim_bag.py. FAST-LIO runs on its own ROS domain (42 unless MAP_DOMAIN is set)
# so the playback clock cannot reach the live robot or the digital twin.
set -euo pipefail

if [ $# -lt 2 ]; then
    sed -n 2,11p "$0"
    exit 1
fi
BAG=$1
OUT=$2
RATE=${3:-1.0}
METHOD=${METHOD:-odom}
TOOLS=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$(dirname "$OUT")"

if [ "$METHOD" = odom ]; then
    echo "placing the sweeps with the robot's odometry ..."
    # writes the Nav2 grid too, from hit/miss counts along every ray - better
    # than slicing the .pcd, which cannot tell a wall from a person walking by
    python3 "$TOOLS/odom_map.py" "$BAG" -o "$OUT"
    exit 0
elif [ "$METHOD" = fastlio ]; then
    export ROS_DOMAIN_ID=${MAP_DOMAIN:-42}
    CFG=$(ros2 pkg prefix go2_localization)/share/go2_localization/config

    # Background jobs of a non-interactive shell ignore SIGINT, and `ros2 launch`
    # never re-enables it: INT left the launch running and fastlio_mapping orphaned.
    # So the launch gets its own process group and the whole group gets SIGTERM.
    setsid ros2 launch fast_lio mapping.launch.py config_path:="$CFG" \
        config_file:=fast_lio_go2_real.yaml rviz:="${RVIZ:-false}" use_sim_time:=true \
        > "$OUT.fastlio.log" 2>&1 &
    launch=$!
    # The accumulator installs its own SIGINT handler, which overrides the ignore.
    python3 "$TOOLS/cloud_to_pcd.py" --out "$OUT.pcd" > "$OUT.accum.log" 2>&1 &
    acc=$!
    trap 'kill -INT $acc 2>/dev/null; kill -TERM -- -$launch 2>/dev/null' EXIT

    sleep 5                              # FAST-LIO and the accumulator discover each other
    echo "playing $BAG at ${RATE}x through FAST-LIO2 ..."
    ros2 bag play "$BAG" --clock -r "$RATE" --disable-keyboard-controls > "$OUT.play.log" 2>&1
    sleep 3                              # let the last sweeps through

    kill -INT "$acc"; wait "$acc" || true
    kill -TERM -- "-$launch"; wait "$launch" || true
    trap - EXIT
    tail -1 "$OUT.accum.log"
    grep -i -E "error|diverg|No Effective" "$OUT.fastlio.log" | sort | uniq -c | head -5 || true
else
    echo "METHOD must be odom or fastlio, not '$METHOD'" >&2
    exit 1
fi

python3 "$TOOLS/pcd_to_grid.py" "$OUT.pcd" -o "$OUT"
