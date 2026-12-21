#!/bin/bash
set -eu
cd /home/ane/FryBot/ros-docker
docker compose up -d --no-deps cameras
for n in $(seq 1 24); do
 if docker compose exec -T cameras /lab/.venv/bin/python /camera/check.py >/dev/null 2>&1; then
   docker compose up -d --no-deps --wait --wait-timeout 40 observer
   docker compose ps
   curl -fsS 127.0.0.1:8181/status
   exit 0
 fi
 sleep 1
done
docker compose logs --tail 30 cameras
exit 1
