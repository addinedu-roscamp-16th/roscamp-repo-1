#!/bin/bash
set -eu
cd /home/ane/FryBot/ros-docker
if ! docker compose up --no-deps --wait --wait-timeout 50 --force-recreate -d cameras; then
  docker compose logs --tail 35 cameras
  exit 1
fi
docker compose ps
docker compose logs --tail 14 cameras
curl -fsS 127.0.0.1:5174/streams
