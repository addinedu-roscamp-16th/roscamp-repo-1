#!/usr/bin/env bash
# 전용 임시 설치, 프로세스 내부 통신과 Fast DDS 루프백 전용 시험.
set -eo pipefail
pkg="$(cd "$(dirname "$0")/.." && pwd)"
work="$(mktemp -d /tmp/frybot-wok.XXXXXXXX)"
echo "시험 폴더 $work"
cd "$work"
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
unset FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_HOME="$work/ros" ROS_LOG_DIR="$work/ros/log"
source /opt/ros/jazzy/setup.bash
colcon build --base-paths "$pkg/../frybot_interfaces" "$pkg" --packages-up-to frybot_arm
source install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1
python3 "$pkg/test/compare_install.py" > installed.sha256
for suite in wok_fault wok wok_full; do
    timeout -k 5s 190s python3 -u "$pkg/test/stage3_fake_actions.py" "$suite" > "$suite.log" 2>&1 || {
        tail -20 "$suite.log"
        exit 1
    }
    grep -E '^(WOK |RESULT |COMPLETED )' "$suite.log"
done
python3 "$pkg/test/test_arm_network.py" --samples 1 --wok --output wok_network.json
cat wok_network.json
