#!/bin/bash
set -euo pipefail
image=${1:?image}
id=$(docker run -d --rm --network none --init --cap-drop ALL --shm-size 256m --tmpfs /home/ane:uid=1000,gid=1000,mode=755 "$image" sim)
trap 'docker stop -s SIGINT -t 15 "$id" >/dev/null || true' EXIT
for i in {1..45}; do
 if docker exec "$id" python3 /app/health.py sim >/dev/null 2>&1; then
  docker exec "$id" python3 -c 'import json,urllib.request,socket; d=json.load(urllib.request.urlopen("http://127.0.0.1:8080/api/state",timeout=3));assert len(d["fms"]["robots"])==3 and all(r["online"] and not r["error"] for r in d["fms"]["robots"]);assert socket.socket().connect_ex(("127.0.0.1",8095))!=0;print("SIM 3 robots OK, 8095 off")' && exit 0
 fi
 sleep 1
done
docker logs --tail 25 "$id"
exit 1
