#!/bin/bash
# Apply only a pretested PC B simulation image and API. Never start hardware control.
set -euo pipefail
umask 077
base=$HOME/FryBot
ros=$base/ros-docker
api=$base/roscamp-repo-1/backend
image=${1:?tested SIM image}
[[ "$image" =~ ^frybot-ros:sim-[a-f0-9]{10}$ ]]
exec 9>"$base/releases/sim.lock"; flock -n 9
test ! -e "$ros/compose.override.yaml"
test "$(docker inspect -f '{{.Config.Image}}' frybot-ros-sim-1)" = 'frybot-ros:jazzy-local'
test "$(docker inspect -f '{{.Config.Image}}' frybot-api)" = 'backend-api'
docker image inspect "$image" frybot-api:pc-b-1221 >/dev/null
check(){ docker exec -i frybot-api python - "$1" < "$base/releases/ros-72d4697dac/check_api.py"; }
s(){ (cd "$ros"; docker compose "$@"); }
a(){ (cd "$api"; docker compose "$@"); }
b=$(mktemp -d "$base/backups/before-sim.XXXXXXXX")
echo "Backup $b"
cp -p "$api/docker-compose.override.yml" "$b/api.yml"
printf 'services:\n  sim:\n    image: %s\n' "$image" > "$b/sim.yaml"
sed '/^  api:$/a\    image: frybot-api:pc-b-1221\n    pull_policy: never\n    build: ../../releases/api-1221' "$b/api.yml" > "$b/new.yml"
s -f compose.yaml -f "$b/sim.yaml" config -q
a -f docker-compose.yml -f "$b/new.yml" config -q
a -f docker-compose.yml -f "$b/new.yml" run --rm --no-deps -T api python -c 'import main;assert main.FINAL and main.DATA_SOURCE=="SIM" and main.health()["schema_version"]==4;print("v4 preflight OK")' </dev/null
check idle
curl -fsS --max-time 4 http://127.0.0.1:8181/status | python3 -c 'import json,sys;d=json.load(sys.stdin);assert d["control"] is False and d["ros"]["domain"]==73'
docker exec frybot-mysql sh -c 'MYSQL_PWD="$MYSQL_ROOT_PASSWORD" mysql -uroot -N frybot -e "SELECT (SELECT COUNT(*) FROM task WHERE finished_at IS NULL)+(SELECT COUNT(*) FROM visit WHERE ended_at IS NULL)"' | grep -qx 0
rollback(){
  trap - EXIT
  echo "Restoring previous services"
  if cmp -s "$b/sim.yaml" "$ros/compose.override.yaml";then mv "$ros/compose.override.yaml" "$b/failed.yaml";fi
  cp -p "$b/api.yml" "$api/docker-compose.override.yml"
  s up -d --no-deps --wait --wait-timeout 75 sim
  a up -d --no-build --no-deps --wait --wait-timeout 60 api
  exit 1
}
trap rollback EXIT
( set -C; cat "$b/sim.yaml" > "$ros/compose.override.yaml" )
s up -d --no-deps --wait --wait-timeout 90 sim
check live
cp "$b/new.yml" "$api/docker-compose.override.yml"
a up -d --no-build --no-deps --wait --wait-timeout 60 api
check live
curl -fsS http://127.0.0.1:5173/api/health | python3 -c 'import json,sys;assert json.load(sys.stdin)["schema_version"]==4'
trap - EXIT
echo 'SIM + API OK'
