#!/bin/bash
set -e
cd "$(dirname "$0")/.."
dest="$(mktemp -d "$PWD/Map_new.XXXXXX")"
cp Map/{generate.py,map.rviz,map.config,view.sh} "$dest/"
app="$PWD/FryBotDemo/Build/FryBotDemo.x86_64"
test -x "$app" || chmod +x "$app"
"$app" -batchmode -nographics -exportMap "$dest/meshes" -logFile "$dest/export.log"
python3 "$dest/generate.py"
echo "새 맵 $dest"
echo "bash '$dest/view.sh' rviz"
echo "bash '$dest/view.sh' gazebo"
