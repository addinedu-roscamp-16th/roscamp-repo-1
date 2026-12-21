#!/usr/bin/env bash
# Run in a clean shell. No SSH, device access or deployment.
set -eo pipefail
pkg="$(cd "$(dirname "$0")/.." && pwd)"
work="$(mktemp -d /tmp/frybot-verify.XXXXXXXX)"
echo "검증 결과 폴더 $work"
cd "$work"
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_HOME="$work/ros"
export ROS_LOG_DIR="$ROS_HOME/log"
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/jazzy/setup.bash
colcon build --base-paths "$pkg/../frybot_interfaces" "$pkg" --packages-up-to frybot_arm
source install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1
python3 "$pkg/test/compare_install.py" > installed.sha256
ros2 run frybot_arm arm_check aa85
ros2 launch frybot_arm cook_arm.launch.py --show-args > launch.out
python3 "$pkg/test/test_motion_audit.py" > J6_AUDIT.json
# 아래 묶음은 프로세스 내부에서만 통신한다. colcon의 launch_testing은
# 별도 자식 프로세스에서 도메인 92와 루프백만 사용한다.
run_suites() {
  export ROS_DOMAIN_ID="$1"
  shift
  for suite in "$@"; do
    timeout -k 5s 210s python3 -u "$pkg/test/stage3_fake_actions.py" "$suite" > "$suite.log" 2>&1 || {
        tail -30 "$suite.log"
        exit 1
    }
    grep '^COMPLETED ' "$suite.log"
  done
}
run_suites 88 cell transition graph_loss &
first=$!
run_suites 89 transfer named legacy smoke diagnostics loss &
second=$!
failed=0
colcon test --base-paths "$pkg" --packages-select frybot_arm --return-code-on-test-failure || failed=1
colcon test-result --verbose || failed=1
wait "$first" || failed=1
wait "$second" || failed=1
if ((failed)); then exit 1; fi
python3 "$pkg/test/collect_results.py" "$work" > STAGE4_RESULTS.json
echo "검증 완료 $work"
