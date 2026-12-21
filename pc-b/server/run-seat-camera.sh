#!/bin/bash
set -eu
cd "$HOME/FryBot/roscamp-repo-1/tools/occupancy_lab"
if [ "$#" -eq 0 ]; then
    echo '좌석 카메라의 /dev/v4l/by-id/ 또는 by-path/ 경로를 지정하세요.'
    exit 2
fi
for device in "$@"; do
    if [[ ! "$device" =~ ^/dev/v4l/by-(id|path)/[^/]+-video-index0$ || ! -c "$device" ]]; then
        echo "카메라 경로 확인 필요 $device"
        exit 2
    fi
done
export FRYBOT_CAMERA_PATHS="$(IFS=:; echo "$*")"
exec bash run_lab.sh 2
