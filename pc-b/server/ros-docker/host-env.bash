# Source this file in a FryBot terminal: source ~/FryBot/ros-docker/host-env.bash 73
case "${1:-73}" in
  73) export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ;;
  74) export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ;;
  *) echo 'Use domain 73 (equipment) or 74 (simulation)' >&2; return 2 ;;
esac
source /opt/ros/jazzy/setup.bash
source "$HOME/FryBot/ros_ws/install/local_setup.bash"
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/FryBot/ros-docker/udp.xml"
if [ "$ROS_DOMAIN_ID" = 74 ]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/FryBot/ros-docker/loopback.xml" ROS_STATIC_PEERS=127.0.0.1; fi
