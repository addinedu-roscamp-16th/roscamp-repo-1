#!/bin/bash
set -euo pipefail
root=/home/ane/FryBot
cd "$root/roscamp-repo-1/backend"
docker compose config -q
docker compose --progress plain build api
cd "$root"
runuser -u ane -- "$root/checkenv/bin/python" apply_sources.py
umask 077
backup="$root/migration/source/frybot-$(date +%Y%m%d-%H%M%S).sql"
docker exec frybot-mysql sh -c 'MYSQL_PWD="$MYSQL_ROOT_PASSWORD" exec mysqldump -uroot --single-transaction --no-tablespaces --set-gtid-purged=OFF --hex-blob frybot' > "$backup"
grep -q 'Dump completed' "$backup"
chown ane:ane "$backup"
echo "Backed up $backup"
cd "$root/roscamp-repo-1/backend"
docker compose stop api
trap 'docker compose start api' ERR
cd "$root"
runuser -u ane -- "$root/checkenv/bin/python" apply_sources.py --apply || { cd "$root/roscamp-repo-1/backend"; docker compose start api; exit 1; }
cd "$root/roscamp-repo-1/backend"
docker compose up --no-build -d --no-deps api
trap - ERR
for i in $(seq 1 25); do
 if curl -fsS 127.0.0.1:8000/health 2>/dev/null | grep -q '"schema_version":4'; then
  docker compose exec -T api printenv FRYBOT_DATA_SOURCE
  docker compose ps
  exit 0
 fi
 sleep 1
done
docker compose logs --tail 20 api
exit 1
