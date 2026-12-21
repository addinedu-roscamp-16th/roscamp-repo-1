#!/bin/bash
set -eu
cd /home/ane/FryBot
for i in {1..30}; do
  if curl -fsS --max-time 3 http://127.0.0.1:8000/health | grep -q '"schema_version":2'; then
    checkenv/bin/python check-live.py 8000
    ./start-frontend.sh 8000
    sleep 2
    if checkenv/bin/python check-live.py 5173; then
      systemctl --user stop frybot-local-api.service || true
      echo "5173 -> 8000 verified"
      exit 0
    fi
    ./start-frontend.sh 18026
    exit 1
  fi
  sleep 2
done
exit 1
