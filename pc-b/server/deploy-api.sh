#!/bin/bash
set -eu
cd /home/ane/FryBot/roscamp-repo-1/backend
docker compose --progress plain up -d --build --no-deps api
docker compose ps
docker compose exec -T api printenv DB_NAME DB_USER FRYBOT_SCHEMA
