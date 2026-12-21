#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=frybot_map_73
case "$1" in
rviz)
  tmp=$(mktemp -d)
  python3 -c 'from pathlib import Path; import sys; print(Path("map.urdf").read_text().replace("filename=\"meshes/", "filename=\""+Path("meshes").resolve().as_uri()+"/"))' > "$tmp/map.urdf"
  /opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher "$tmp/map.urdf" &
  pid=$!
  trap 'kill "$pid" 2>/dev/null || true; unlink "$tmp/map.urdf"; rmdir "$tmp"' EXIT
  rviz2 -d "$PWD/map.rviz" ;;
gazebo)
  export GZ_SIM_RESOURCE_PATH="$PWD:${GZ_SIM_RESOURCE_PATH:-}"
  exec gz sim --gui-config "$PWD/map.config" --render-engine ogre -r "$PWD/map.sdf" ;;
esac
