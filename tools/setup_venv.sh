#!/bin/bash
# Build the project's Python environment in go2_sim/ (git-ignored).
#
#   bash tools/setup_venv.sh
#
# The venv uses --system-site-packages on purpose: rclpy, launch and colcon are
# apt packages under /opt/ros and /usr/lib/python3, and ROS nodes need them. The
# venv reads those, and everything pip installs lands in the venv, never in the
# system Python or ~/.local.
#
# A venv is tied to the interpreter it was made with. The old one here was built
# on Ubuntu 22.04 (Python 3.10); on 26.04 (3.14) it still activates but imports
# nothing, and colcon then bakes its python into every node's shebang. This
# script moves such a venv aside instead of reusing it.
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
VENV=$ROOT/go2_sim
PY=/usr/bin/python3
want=$($PY -c 'import sys; print("%d.%d" % sys.version_info[:2])')

if [ -f "$VENV/pyvenv.cfg" ]; then
    have=$(awk -F' = ' '/^version/{split($2, v, "."); print v[1] "." v[2]}' "$VENV/pyvenv.cfg")
    if [ "$have" != "$want" ]; then
        old="$VENV.py$have-old"
        echo "venv was made for Python $have, system is $want: moving it to $old"
        mv "$VENV" "$old"
        # Still inside the source tree: without this colcon crawls its
        # site-packages and trips over every setup.py numpy ships for tests.
        touch "$old/COLCON_IGNORE"
    fi
fi

if [ ! -f "$VENV/pyvenv.cfg" ]; then
    $PY -m venv --system-site-packages "$VENV"
fi
# The venv sits inside the source tree; keep colcon from crawling it.
touch "$VENV/COLCON_IGNORE"

# --system-site-packages quietly re-enables ~/.local as well. Left in, pip counts
# packages there as installed and puts nothing in the venv, and the project ends
# up depending on whatever the user once pip-installed. Drop it from sys.path.
site_dir=$("$VENV/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
echo "import sys, site; u = site.getusersitepackages(); sys.path[:] = [p for p in sys.path if p != u]" \
    > "$site_dir/zz_project_isolation.pth"

export PYTHONNOUSERSITE=1
"$VENV/bin/python" -m pip install --upgrade pip
"$VENV/bin/python" -m pip install -r "$ROOT/tools/requirements.txt"

echo
echo "venv ready: source $VENV/bin/activate"
echo "build ROS nodes with it so their shebangs point here:"
echo "  cd ~/ros2_ws && source /opt/ros/lyrical/setup.bash && source $VENV/bin/activate"
echo "  python3 -m colcon build --symlink-install"
