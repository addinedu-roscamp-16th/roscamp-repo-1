#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
test -f udp.xml
docker compose config --quiet
docker compose up -d --no-deps --force-recreate --wait --wait-timeout 60 observer || {
    docker compose logs --tail 25 observer
    exit 1
}
docker compose ps observer
bash ../check-hardware73.sh || {
    rc=$?
    docker compose logs --tail 20 observer
    exit "$rc"
}
