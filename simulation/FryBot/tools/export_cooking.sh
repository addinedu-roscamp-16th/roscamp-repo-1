#!/bin/bash
set -e
cd "$(dirname "$0")/.."
dest=$(mktemp -d "$PWD/Cooking_new.XXXXXX")
cp Cooking/{run.sh,play.py,cook.rviz,verify.py,README.md} "$dest/"
app="$PWD/FryBotDemo/Build/FryBotDemo.x86_64"
test -x "$app" || chmod +x "$app"
"$app" -batchmode -nographics -exportCooking "$dest" -logFile "$dest/export.log"
grep 'RViz cooking frames' "$dest/export.log"
python3 "$dest/verify.py"
echo "bash '$dest/run.sh'"
