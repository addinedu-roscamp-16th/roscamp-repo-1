#!/usr/bin/env bash
set -euo pipefail
umask 077
cd -- "$(dirname -- "$0")"
root="$PWD"
mode=""
wifi=false
usage() { echo '사용법: ./run_lab.sh [1|2] [--wifi]'; }
for arg in "$@"; do
    case "$arg" in
        1|2) [[ -z "$mode" ]] || { usage >&2; exit 2; }; mode="$arg" ;;
        --wifi) wifi=true ;;
        --help|-h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if [[ -z "$mode" ]]; then
    printf '%s\n' '1. 실제 사람 환경 (YOLO 사람 추적 및 테이블 점유 판정)' \
                 '2. 프로젝트 환경 (빈 의자와 인쇄물 부착 사진 비교)'
    while true; do
        printf '환경을 선택하세요 [1/2] › '
        read -r mode || { echo '실행을 취소했습니다.'; exit 1; }
        case "$mode" in 1|2) break ;; *) echo '1 또는 2를 입력하세요.' ;; esac
    done
fi
unset PYTHONPATH PYTHONHOME
export LAB_DASHBOARD_HOST=127.0.0.1
if "$wifi"; then
    LAB_DASHBOARD_HOST=$(/usr/bin/python3 scripts/lab_network.py)
    echo "같은 Wi-Fi 접속 주소  http://${LAB_DASHBOARD_HOST}:5174/live"
fi
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR="$root/.cache/matplotlib" YOLO_CONFIG_DIR="$root/.cache/ultralytics"
export PIP_CACHE_DIR="$root/.cache/pip" npm_config_cache="$root/.cache/npm"
export YOLO_OFFLINE=true YOLO_AUTOINSTALL=false DO_NOT_TRACK=1
mkdir -p "$root/evidence" "$root/lab-data/configs"
exec 9>"$root/lab-data/session.lock"
flock -n 9 || { echo '다른 로컬 검증 세션이 실행 중입니다.'; exit 1; }
session=$(mktemp -d "$root/evidence/$(date +%Y%m%d-%H%M%S)-XXXX")
echo "로컬 증거 디렉터리 $session"
exec > >(tee "$session/session.log") 2>&1
if [[ "$mode" == 2 ]]; then echo '프로젝트 환경'; else echo '실제 사람 환경'; fi
if ! compgen -G '/dev/video[0-9]*' >/dev/null; then
    /usr/bin/python3 scripts/camera_probe.py --output "$session/hardware.json" || true
    echo '이 실행 환경에서 /dev/video 장치를 열 수 없습니다.'
    exit 2
fi
# [수정 2026-12-10] 모드 2 는 C920 을 16:9(640x360)로 엶. 비우면 예전처럼 자동 선택
if [[ "$mode" == 2 ]]; then
    export LAB_CAMERA_MODE="${LAB_CAMERA_MODE-YUYV:640x360@30}"
fi
py="$root/.venv/bin/python"
if /usr/bin/python3 -c 'import cv2' 2>/dev/null; then
    /usr/bin/python3 scripts/camera_probe.py --output "$session/hardware.json" || { echo 'USB 카메라 프레임 읽기 실패. hardware.json을 확인하세요.'; exit 2; }
fi
[[ -x "$py" ]] || /usr/bin/python3 -m venv "$root/.venv"
if [[ "$mode" == 1 ]]; then
    "$py" -m pip install --disable-pip-version-check -r upstream/backend/requirements.txt
elif ! "$py" -c 'import cv2, numpy, fastapi, loguru, uvicorn, skimage, psutil' 2>/dev/null; then
    "$py" -m pip install --disable-pip-version-check -r scripts/project-requirements.txt
fi
if [[ ! -f "$session/hardware.json" ]]; then
    "$py" scripts/camera_probe.py --output "$session/hardware.json" || { echo 'USB 카메라 프레임 읽기 실패. hardware.json을 확인하세요.'; exit 2; }
fi
if [[ "$mode" == 2 ]]; then
    exec "$py" scripts/project_mode.py "$session"
fi
export VITE_USB_LAB=1 VITE_LAB_WIFI="$wifi"
(
    cd upstream/frontend
    npm ci --no-fund --no-audit
    npm test
    npm run build
)
export MODELS_DIR="$root/lab-data/models" CONFIGS_DIR="$root/lab-data/configs"
export DATA_DIR="$root/lab-data/data" VIDEOS_DIR="$root/lab-data/videos" LOG_DIR="$session/logs"
export API_HOST=127.0.0.1 API_PORT=8000 MANAGE_MEDIAMTX=false YOLO_MODEL=yolo26s.pt
export DETECTION_TRACE="$session/detections.jsonl" YOLO_IMG_SIZE=640
mkdir -p "$MODELS_DIR" "$VIDEOS_DIR"
model_file="$MODELS_DIR/$YOLO_MODEL"
model_hash=646f8bc3fe0a656803d95c294f7852321748cb29d13466a1af8862e2db384a1b
if [[ ! -f "$model_file" ]]; then
    curl -fL --retry 2 --output "$model_file.part" "https://github.com/ultralytics/assets/releases/download/v8.4.0/$YOLO_MODEL"
    echo "$model_hash  $model_file.part" | sha256sum -c -
    mv "$model_file.part" "$model_file"
fi
echo "$model_hash  $model_file" | sha256sum -c -
"$py" scripts/live_trial.py "$session"
