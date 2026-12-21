#!/bin/bash
set -e
cd "$(dirname "$0")"
root=$PWD
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
mkdir -p work/src
for pkg in ../roscamp-repo-1/frybot/frybot_*; do
 name=${pkg##*/}
 if [[ -d ../ros_ws/src/$name ]]; then pkg=../ros_ws/src/$name; fi
 ln -sfn "$(realpath "$pkg")" work/src/"$name"
done
cd work
MAKEFLAGS=-j4 colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 3
