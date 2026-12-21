#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/frybot/local_setup.bash
case "$1" in
  sim)
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=74
    exec ros2 launch frybot_bringup sim.launch.py net:=local rviz:=false ;;
  observer)
    export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    exec python3 /app/hardware.py ;;
  *) exec "$@" ;;
esac
