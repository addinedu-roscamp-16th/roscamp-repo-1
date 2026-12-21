#!/bin/bash
set -euo pipefail
cd "$HOME/FryBot/releases/ros-72d4697dac"
echo "FryBot 점검 시작 $(date -Is)"
if ! docker ps >/dev/null 2>&1; then
  if [[ ${1:-} != retry ]]; then exec sg docker -c 'bash "$HOME/FryBot/amr.sh" retry'; fi
  docker ps
  exit 1
fi
echo "[1/2] SIM 74 및 Observer 73 확인"
result=0
if [[ ${AMR_ONLY_CHECK:-0} == 1 ]]; then
  echo "배포 생략"
elif cmp -s compose.release.yaml ../../ros-docker/compose.override.yaml; then
  (cd ../../ros-docker && docker compose ps && docker compose exec -T sim bash /app/entry.sh python3 /app/verify.py && docker compose exec -T observer bash /app/entry.sh python3 /app/verify.py) || result=1
else
  bash deploy.sh || { result=1; echo '배포 미완료. 수신 진단을 계속합니다.'; }
fi
echo '[2/2] 임시 Docker에서 AMR 77 상태 10초 구독'
log="probe77-$(date +%Y%m%d-%H%M%S).log"
exec > >(tee "$log") 2>&1
docker ps --filter name=frybot-ros --format '{{.Names}} {{.Image}} {{.Status}}'
curl -fsS --max-time 3 http://127.0.0.1:8181/status | python3 -c 'import json,sys; d=json.load(sys.stdin);print("Observer",d.get("ros",{}).get("domain"),"control",d.get("control"),"AMR",[r for r in d["devices"] if r.get("kind")=="robot"])' || echo 'Observer check failed'
docker exec frybot-api python -c 'import os,urllib.parse as u; a=u.urlsplit(os.getenv("FRYBOT_ROS_WEB_URL",""));print("API ROS port",a.port,"configured",bool(a.hostname))' || echo "API 설정 확인 실패"
for port in 8080 8180; do
  curl -fsS --max-time 3 "http://127.0.0.1:$port/api/state" | python3 -c 'import sys,json; raw=sys.stdin.read(); d=json.loads(raw) if raw else {}; print("port",sys.argv[1],"world",bool(d.get("world")),"run",d.get("rest",{}).get("run_id"),"robots",[(r.get("id"),r.get("online"),r.get("state")) for r in d.get("fms",{}).get("robots",[])])' "$port" || echo "$port 상태 조회 실패"
done
ssid=$(iwgetid -r 2>/dev/null || true)
echo "Wi-Fi: ${ssid:-unknown}"
if [[ "$ssid" == ax6000m_003_5G ]]; then
  iface=$(iwgetid | awk 'NR==1{print $1}')
  addr=$(ip -o -4 addr show dev "$iface" scope global | awk 'NR==1{print $4}')
  if [[ "$addr" == */24 ]]; then
    prefix=${addr%.*}
    peers=("$prefix.25" "$prefix.29" "$prefix.22")
    for host in "${peers[@]}"; do
      if ping -I "$iface" -c 1 -W 1 "$host" >/dev/null; then echo "$host ping OK"; else echo "$host no ping reply"; fi
    done
    if [[ -z ${ROS_STATIC_PEERS:-} ]]; then
      export ROS_STATIC_PEERS=$(IFS=';'; echo "${peers[*]}")
    fi
  fi
else
  echo '가이드 Wi-Fi와 다르거나 확인 불가. 자동 IP 지정 생략'
fi
docker run --rm --pull never --network host --cap-drop ALL --read-only --tmpfs /tmp:mode=1777 \
  -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET -e ROS_LOG_DIR=/tmp/ros \
  -e ROS_STATIC_PEERS -e FASTRTPS_DEFAULT_PROFILES_FILE=/app/udp.xml \
  -v "$HOME/FryBot/ros-docker/udp.xml:/app/udp.xml:ro" -i frybot-ros:jazzy-72d4697dac python3 -u - <probe77.py
exit "$result"
