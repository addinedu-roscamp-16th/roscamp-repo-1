#!/bin/bash
set -eu
cd /home/ane/FryBot/roscamp-repo-1/frontend
port=${1:-8000}
curl -fsS "http://127.0.0.1:$port/health" | python3 -c 'import sys,json; assert json.load(sys.stdin)["schema_version"]==4'
systemctl --user stop frybot-frontend.service || true
systemd-run --user --collect --unit=frybot-frontend --working-directory="$PWD" --setenv=BACKEND_URL="http://127.0.0.1:$port" /home/ane/FryBot/runtime/node_modules/.bin/node "$PWD/node_modules/vite/bin/vite.js" --host 127.0.0.1 --port 5173 --strictPort
