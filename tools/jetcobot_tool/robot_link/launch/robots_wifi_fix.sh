#!/bin/bash
# 로봇 와이파이를 ax6000m_003_5G로 옮긴다 (2026-12-08)
# 로봇 핫스팟(hostapd, ap0)이 켜져 있으면 wlan0이 검색을 못 해서(SCAN-FAILED) 다른 채널 와이파이에 못 붙는다.
# → 로봇마다: 핫스팟 끄기 → ax6000m_003_5G 연결 → 핫스팟 다시 켜기 (실패해도 핫스팟은 꼭 다시 켬)
# aa1f는 아직 AIE_509_5G에 있어서 그 와이파이로, aab4·aa85는 와이파이가 끊겨 있어서 각 로봇 핫스팟으로 접속한다.
HERE="$(cd "$(dirname "$0")/.." && pwd)"; T="$HERE/team"
read -rsp "로봇 sudo 비밀번호: " PW; echo

KH="$T/known_hosts"
echo "jetcobot-team $(python3 -c "import json;print(json.load(open('$T/robots.json'))[0]['hostkey'])")" > "$KH"
rs() {  # rs <IP> : 로봇에서 sudo로 아래 REMOTE 실행
  { printf '%s\n' "$PW"; printf '%s\n' "$REMOTE"; } | timeout 40 ssh -F /dev/null -i "$T/id_team" -o IdentitiesOnly=yes \
    -o HostKeyAlias=jetcobot-team -o UserKnownHostsFile="$KH" -o StrictHostKeyChecking=yes -o BatchMode=yes \
    -o ConnectTimeout=8 -o LogLevel=ERROR "jetcobot@$1" 'sudo -S -p "" sh -s'
}
REMOTE='
L=/var/tmp/wifi_fix_root.log
setsid nohup sh -c "
  date
  systemctl stop hostapd; sleep 3
  nmcli con up ax6000m_003_5G || { sleep 5; nmcli con up ax6000m_003_5G; }
  sleep 2; systemctl start hostapd
  nmcli -t -f NAME,DEVICE con show --active
" > $L 2>&1 < /dev/null &
echo "  예약됨: 핫스팟 끄기 → ax6000m_003_5G 연결 → 핫스팟 켜기 (약 20초)"
'

echo "=== jetcobot_aa1f (AIE_509_5G 경유)"
nmcli con up AIE_509_5G >/dev/null && sleep 3
IP=$(python3 -c "import json;print(json.load(open('$T/ip_cache.json')).get('jetcobot_aa1f',''))")
rs "$IP" || echo "  ⚠ aa1f 접속 실패"

for a in aab4 aa85; do
  echo "=== jetcobot_$a (로봇 핫스팟 경유)"
  if ! nmcli -t -f NAME con show | grep -qx "jetcobot_$a"; then   # 핫스팟 저장값이 없으면 aab4 것과 같은 비밀번호로 시도
    PSK=$(nmcli -s -g 802-11-wireless-security.psk con show jetcobot_aab4 2>/dev/null)
    nmcli dev wifi connect "jetcobot_$a" password "$PSK" >/dev/null 2>&1 || echo "  ⚠ jetcobot_$a 핫스팟 접속 실패"
  else
    nmcli con up "jetcobot_$a" >/dev/null 2>&1 || echo "  ⚠ jetcobot_$a 핫스팟 접속 실패"
  fi
  sleep 3
  rs 192.168.6.1 || echo "  ⚠ $a 접속 실패"
done
unset PW PSK

echo "=== 노트북 → ax6000m_003_5G, 로봇이 붙을 때까지 40초 기다림"
nmcli con up ax6000m_003_5G >/dev/null; ip -4 -br addr show wlo1
sleep 40
for a in jetcobot_aa1f jetcobot_aab4 jetcobot_aa85; do
  timeout 60 python3 "$HERE/launch/find_robot.py" "$a" >/dev/null || true
done
