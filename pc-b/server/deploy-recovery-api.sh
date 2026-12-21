#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/roscamp-repo-1/backend"
(cd api && ../../../checkenv/bin/python -m unittest -q test_ros_recovery)
docker compose config --quiet
docker info --format 'Docker {{.ServerVersion}}'
expected=$(cd api && sha256sum main.py dashboard.py provenance.py)
api_hashes() {
  docker compose exec -T api sha256sum main.py dashboard.py provenance.py
}
if ! current=$(api_hashes) || [[ "$current" != "$expected" ]]; then
  docker compose up -d --build --no-deps api
fi
docker compose ps api
if [[ "$(api_hashes)" != "$expected" ]]; then
  echo 'API source mismatch' >&2
  exit 1
fi
echo 'API source verified'
python3 - <<'PY'
import json, time, urllib.request
for attempt in range(6):
    try:
        with urllib.request.urlopen('http://127.0.0.1:8000/api/admin/overview',timeout=12) as r:
            data=json.load(r)
        print('HTTP',r.status,'source',data.get('data_source'),'ROS',data.get('ros_connected'),
              'robots',len(data['robots']),'unconfirmed',sum(a['code']=='ORDER_UNCONFIRMED' for a in data['alarms']))
        if data.get('ros_connected'):
            break
    except (OSError, ValueError) as e:
        print(e)
    time.sleep(2)
else:
    raise SystemExit('ROS connection not confirmed')
PY
