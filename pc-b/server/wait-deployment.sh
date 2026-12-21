#!/bin/bash
set -eu
cd /home/ane/FryBot
while [[ -d /proc/$1 ]] && ! grep -qx frybotfinal migration/deploy.log; do sleep 3; done
if grep -qx frybotfinal migration/deploy.log; then
  exec ./finish-switch.sh
fi
echo "Deployment not confirmed. Keeping local API on 18026."
