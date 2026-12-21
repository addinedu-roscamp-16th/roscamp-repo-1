#!/bin/bash
set -e
cd "$(dirname "$0")"
app="$PWD/FryBotDemo/Build/FryBotDemo.x86_64"
case "$1" in
  rviz) shift; exec bash Cooking/run.sh "$@" ;;
  rviz-map) exec bash Map/view.sh rviz ;;
  gazebo) exec bash Map/view.sh "$1" ;;
  unity|demo)
    test -x "$app" || chmod +x "$app"
    args=()
    if [[ "$1" == unity ]]; then args+=(-map); fi
    exec "$app" -screen-width 1280 -screen-height 720 -screen-fullscreen 0 "${args[@]}" ;;
  rviz-video) exec xdg-open "$PWD/Recordings/FryBot_RViz_Cooking.mp4" ;;
  video) exec xdg-open "$PWD/Recordings/FryBot_Unity_Demo.mp4" ;;
  *) echo "bash start.sh [rviz | rviz-map | gazebo | unity | demo | video | rviz-video]" ;;
esac
