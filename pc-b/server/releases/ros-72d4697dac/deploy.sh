#!/bin/bash
set -euo pipefail
release=$(cd "$(dirname "$0")" && pwd)
cd "$release/../../ros-docker"
exec 9>"$release/deploy.lock"
flock -n 9 || { echo "배포가 이미 진행 중입니다."; exit 1; }
exec > >(tee -a "$release/deploy.log") 2>&1
date -Is
unset COMPOSE_FILE COMPOSE_PROJECT_NAME
docker version --format '{{.Server.Version}}'
export FRYBOT_BRIDGE="$(docker network inspect bridge --format '{{(index .IPAM.Config 0).Gateway}}')"
image=frybot-ros:jazzy-72d4697dac
dc() { docker compose -f compose.yaml "$@"; }
for f in compose.override.yaml compose.override.yml docker-compose.override.yml; do
 if [[ -e "$f" ]]; then echo "Existing override: $f. Stopping."; exit 1; fi
done
dc -f "$release/compose.release.yaml" config -q
for s in sim observer; do
  id=$(dc ps -q "$s")
  test -n "$id"
  test "$(docker inspect -f '{{.Image}}' "$id")" = "$(docker image inspect -f '{{.Id}}' frybot-ros:jazzy-local)"
done
docker build --network none -t "$image" "$release/image"
docker run --rm --network none --cap-drop ALL "$image" python3 /app/verify.py
testid=$(docker run -d --rm --init --network none --cap-drop ALL --shm-size 256m --tmpfs /home/ane:uid=1000,gid=1000,mode=755 "$image" sim)
trap 'docker stop -s SIGINT "$testid" >/dev/null 2>&1 || true' EXIT
for attempt in {1..60}; do
  if docker exec "$testid" python3 /app/health.py sim >/dev/null 2>&1; then break; fi
  sleep 1
done
docker exec "$testid" python3 /app/health.py sim || { docker logs --tail 50 "$testid"; exit 1; }
docker stop -s SIGINT "$testid"
trap - EXIT
check_api() {
docker exec -i frybot-api python - "$1" < "$release/check_api.py"
}
check_api idle
curl -fsS --max-time 4 http://127.0.0.1:8181/status | python3 -c 'import json,sys; d=json.load(sys.stdin); assert d["control"] is False and d["ros"]["domain"]==73'
rollback() {
  trap - EXIT
  echo "Restoring previous ROS containers"
  if cmp -s compose.override.yaml "$release/compose.release.yaml"; then rm compose.override.yaml; fi
  dc up -d --no-deps --wait --wait-timeout 90 sim observer
  exit 1
}
( set -C; cat "$release/compose.release.yaml" > compose.override.yaml )
trap rollback EXIT
docker compose up -d --no-deps --wait --wait-timeout 90 sim observer
for s in sim observer; do
  docker compose exec -T "$s" bash /app/entry.sh python3 /app/verify.py
done
check_api live
curl -fsS --max-time 4 http://127.0.0.1:8181/status | python3 -c 'import json,sys; d=json.load(sys.stdin); assert d["ros"]["domain"]==73; print(d["ros"]["received"])'
curl -fsS --max-time 4 http://127.0.0.1:8000/api/health | python3 -c 'import json,sys; assert json.load(sys.stdin)["ok"]'
trap - EXIT
docker compose ps
echo "ROS 72d4697dac deployment verified"
