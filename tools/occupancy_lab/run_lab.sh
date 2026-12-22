#!/usr/bin/env bash
set -euo pipefail
umask 077
cd -- "$(dirname -- "$0")"
root="$PWD"
wifi=false
usage() { echo '사용법: ./run_lab.sh [2] [--wifi]'; }
for arg in "$@"; do
    case "$arg" in
        2) ;;
        --wifi) wifi=true ;;
        --help|-h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
unset PYTHONPATH PYTHONHOME
export LAB_DASHBOARD_HOST=127.0.0.1
if "$wifi"; then
    LAB_DASHBOARD_HOST=$(/usr/bin/python3 scripts/lab_network.py)
    echo "같은 Wi-Fi 접속 주소  http://${LAB_DASHBOARD_HOST}:5174/live"
fi
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PIP_CACHE_DIR="$root/.cache/pip"
mkdir -p "$root/evidence" "$root/lab-data"
exec 9>"$root/lab-data/session.lock"
flock -n 9 || { echo '다른 로컬 검증 세션이 실행 중입니다.'; exit 1; }
session=$(mktemp -d "$root/evidence/$(date +%Y%m%d-%H%M%S)-XXXX")
echo "로컬 증거 디렉터리 $session"
exec > >(tee "$session/session.log") 2>&1
echo '프로젝트 환경'
if ! compgen -G '/dev/video[0-9]*' >/dev/null; then
    /usr/bin/python3 scripts/camera_probe.py --output "$session/hardware.json" || true
    echo '이 실행 환경에서 /dev/video 장치를 열 수 없습니다.'
    exit 2
fi
# C920 좌석 설정과 같은 해상도를 요청한다. 빈 값은 자동 선택이다.
export LAB_CAMERA_MODE="${LAB_CAMERA_MODE-MJPG:1920x1080@30}"
py="$root/.venv/bin/python"
if /usr/bin/python3 -c 'import cv2' 2>/dev/null; then
    /usr/bin/python3 scripts/camera_probe.py --output "$session/hardware.json" || { echo 'USB 카메라 프레임 읽기 실패. hardware.json을 확인하세요.'; exit 2; }
fi
[[ -x "$py" ]] || /usr/bin/python3 -m venv "$root/.venv"
if ! "$py" -c 'import cv2, numpy, fastapi, loguru, uvicorn, psutil' 2>/dev/null; then
    "$py" -m pip install --disable-pip-version-check -r scripts/project-requirements.txt
fi
if [[ ! -f "$session/hardware.json" ]]; then
    "$py" scripts/camera_probe.py --output "$session/hardware.json" || { echo 'USB 카메라 프레임 읽기 실패. hardware.json을 확인하세요.'; exit 2; }
fi
exec "$py" scripts/project_mode.py "$session"
