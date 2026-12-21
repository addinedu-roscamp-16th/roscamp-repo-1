#!/bin/bash
set -euo pipefail
D="$(cd "$(dirname "$0")/.." && pwd)"
B="$D/FryBotDemo/Build/FryBotDemo.x86_64"
test -x "$B" || { echo "Unity에서 Linux 빌드 후 실행 권한을 확인하세요."; exit 1; }
command -v ffmpeg >/dev/null
mkdir -p "$D/Recordings"
F=$(mktemp -d "$D/Recordings/take.XXXXXX")
echo "저장 폴더 $F"
"$B" -screen-width 1920 -screen-height 1080 -screen-fullscreen 0 -frybotRecord "$F" -logFile "$F/record.log"
grep -q 'Delivery complete A4' "$F/record.log" || { echo "4번 테이블 도착을 확인하지 못했습니다. record.log를 확인하세요."; exit 1; }
ffmpeg -loglevel error -n -framerate 30 -i "$F/f%05d.jpg" -c:v libx264 -pix_fmt yuv420p -crf 18 "$F/FryBot.mp4"
echo "영상 $F/FryBot.mp4"
