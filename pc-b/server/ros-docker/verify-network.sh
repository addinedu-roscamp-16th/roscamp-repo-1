#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/udp.xml"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY ROS_DOMAIN_ID
ip -br addr
ip route get 239.255.0.1
ss -ltn | grep -E ':(5173|8000|8080|8090|8100|8180|8181|8200) '
python3 verify.py
../checkenv/bin/python ../check-live.py 5173
