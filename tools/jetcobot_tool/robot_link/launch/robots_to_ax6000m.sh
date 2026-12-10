#!/bin/bash
# 로봇 3대 와이파이를 ax6000m_003_5G로 옮기고, AIE_509 자동 연결을 끈다 (2026-12-08)
# 사용: bash robots_to_ax6000m.sh   (노트북이 지금 로봇과 같은 와이파이(AIE_509_5G)에 있어야 함)
# 로봇 sudo 비밀번호를 한 번 묻는다. 비밀번호는 이 터미널에서만 쓰고 저장하지 않는다.
R="$(cd "$(dirname "$0")" && pwd)/rssh.sh"
ROBOTS=(jetcobot_aa1f jetcobot_aab4 jetcobot_aa85)
read -rsp "로봇 sudo 비밀번호: " PW; echo

REMOTE='
for c in AIE_509_5G AIE_509_2.4G; do
  if nmcli -t -f NAME con show | grep -qx "$c"; then nmcli con modify "$c" connection.autoconnect no && echo "  $c 자동 연결 끔"; fi
done
nmcli con modify ax6000m_003_5G connection.autoconnect yes connection.autoconnect-priority 100
setsid nohup sh -c "sleep 2; nmcli con up ax6000m_003_5G" >/tmp/wifi_switch.log 2>&1 </dev/null &
echo "  2초 뒤 ax6000m_003_5G로 전환"
'
for a in "${ROBOTS[@]}"; do
  echo "=== $a"
  { printf '%s\n' "$PW"; printf '%s\n' "$REMOTE"; } | timeout 40 "$R" "$a" 'sudo -S -p "" sh -s' \
    || echo "  ⚠ $a 실패 (비밀번호나 연결 확인)"
done
unset PW

echo "=== 노트북도 ax6000m_003_5G로"
sleep 5
nmcli con up ax6000m_003_5G >/dev/null && ip -4 -br addr show wlo1
sleep 8
echo "=== ax6000m에서 로봇 찾기"
for a in "${ROBOTS[@]}"; do
  timeout 60 python3 "$(dirname "$R")/find_robot.py" "$a" >/dev/null || true
done
