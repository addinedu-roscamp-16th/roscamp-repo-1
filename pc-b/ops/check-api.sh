#!/bin/bash
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
api=${1:?api image}
pw=$(openssl rand -hex 18)
id=$(docker run --rm -d --network none --tmpfs /var/lib/mysql:rw,size=768m --memory=1300m -e MYSQL_ROOT_PASSWORD="$pw" -e MYSQL_DATABASE=frybot mysql:8.4)
trap 'docker stop "$id" >/dev/null' EXIT
sql(){ docker exec -i -e MYSQL_PWD="$pw" "$id" mysql --default-character-set=utf8mb4 -h127.0.0.1 -uroot frybot; }
for i in {1..45}; do if sql <<< 'SELECT 1' 2>/dev/null; then break; fi; sleep 1; done
for f in backend/db/init/{01_schema,02_seed,03_web_requests}.sql;do sql < "$f"; done
sql <<< 'CREATE DATABASE final_test CHARACTER SET utf8mb4'
{ echo 'USE final_test;';cat pc-b/db/schema-v4.sql; echo "INSERT INTO schema_version (version,description,applied_at) VALUES (4,'test',NOW());"; }|sql
docker run --rm --network container:"$id" -e DB_HOST=127.0.0.1 -e DB_USER=root -e DB_PASSWORD="$pw" -e DB_NAME=frybot -e FRYBOT_SCHEMA=v3 -i "$api" python - <<'PY'
import main,os,importlib
assert main.health()['schema_version']==3
os.environ['DB_NAME']='final_test'
try: main.health()
except main.HTTPException as e: assert e.status_code==503
else: raise AssertionError('wrong mode accepted')
os.environ.update(FRYBOT_SCHEMA='final',FRYBOT_DATA_SOURCE='SIM',FRYBOT_ROS_WEB_URL='http://127.0.0.1:8080')
importlib.reload(main)
assert main.health()['schema_version']==4
print('v3, wrong-mode rejection and v4 OK')
PY
