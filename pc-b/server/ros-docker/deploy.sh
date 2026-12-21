#!/bin/bash
set -euo pipefail
cd /home/ane/FryBot/ros-docker
export FRYBOT_BRIDGE="$(docker network inspect bridge --format '{{(index .IPAM.Config 0).Gateway}}')"
echo "Docker bridge $FRYBOT_BRIDGE"
docker ps --format '{{.Names}} {{.Status}} {{.Ports}}'
docker compose config -q
userctl() { runuser -u ane -- env XDG_RUNTIME_DIR=/run/user/1000 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus "$@"; }
wait_for() {
 for n in $(seq 1 45); do
   if "$@" >/dev/null 2>&1; then return 0; fi
   sleep 1
 done
 return 1
}
docker build --network=none --progress=plain -t frybot-ros:jazzy-local image
testid=$(docker run --init --rm -d --network=none --cap-drop=ALL --shm-size=256m --tmpfs /home/ane:uid=1000,gid=1000,mode=755 frybot-ros:jazzy-local sim)
trap 'docker stop -s SIGINT "$testid" >/dev/null 2>&1 || true' EXIT
echo 'Isolated simulation check'
if ! wait_for docker exec "$testid" python3 /app/health.py sim; then
 docker logs "$testid" 2>&1 | tail -90 || true
 exit 1
fi
docker logs "$testid" 2>&1 |grep 'ERROR' |tail -10 || true
docker exec "$testid" bash /app/entry.sh python3 -c 'import cv2, rclpy, hardware' 2>/dev/null || docker exec "$testid" bash /app/entry.sh python3 -c 'import sys;sys.path.insert(0,"/app"); import cv2, rclpy, hardware'
docker stop -s SIGINT "$testid"
trap - EXIT
echo 'Preflight passed'
# Do not replace a live restaurant session.
curl -fsS http://127.0.0.1:8080/api/state | python3 -c 'import json,sys; s=json.load(sys.stdin); assert not s["rest"]["visits"] and not s["rest"]["orders"] and not s["fms"]["tasks"]'
userctl systemctl --user is-active frybot-sim frybot-hardware
restore() {
 trap - ERR
 set +e
 docker compose logs --tail 50
 docker compose down
 userctl systemd-run --user --collect --unit=frybot-sim --property=KillSignal=SIGINT /home/ane/FryBot/ros_ws/run-sim.sh
 userctl systemd-run --user --collect --unit=frybot-hardware --property=Restart=on-failure /home/ane/FryBot/ros_ws/hardware.sh monitor
 echo 'Rolled back to host'
 exit 1
}
trap restore ERR
userctl systemctl --user stop frybot-sim frybot-hardware
docker compose up -d --wait --wait-timeout 65
docker compose ps
wait_for userctl /home/ane/FryBot/checkenv/bin/python /home/ane/FryBot/check-live.py 5173
curl -fsS http://127.0.0.1:8181/status
echo
docker compose exec -T sim python3 -c 'import json,urllib.request,os; print(json.load(urllib.request.urlopen("http://"+os.environ["FRYBOT_BRIDGE"]+":8080/api/state"))["rest"]["run_id"])'
trap - ERR
echo 'DEPLOYED'
