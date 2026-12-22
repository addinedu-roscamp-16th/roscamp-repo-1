# occupancy_lab — USB 카메라 테이블 점유 감지 (프로젝트 환경)

실시간 판정은 Lab 색차를 사용합니다. C920 기본 설정은 빈자리 최대 20%, 점유 최소 25%, 해상도 128, 확인점 사용입니다. Lab 기준 사진이 없거나 좌석 영역과 맞지 않으면 해당 좌석에 기존 RGB 판정을 사용합니다. 전체를 RGB로 실행하려면 `LAB_LIVE_METHOD=rgb ./run_lab.sh 2`를 사용하세요.

Lab 보정은 `/api/compare/lab`과 `/api/compare/lab/settings`를 사용합니다. 기존 설정 파일에서는 `lab` 항목을 읽으며 보정을 저장하면 Lab 설정만 기록합니다. 저장 영상 재생 도구 `scripts/compare_trials.py`는 Lab과 RGB를 비교합니다.

## 실행
```bash
cd tools/occupancy_lab
./run_lab.sh 2          # 2 = 프로젝트 환경(빈 의자와 현재 화면 비교). 처음 실행하면 .venv 를 만들고 scripts/project-requirements.txt 를 설치합니다.
```
브라우저: `http://127.0.0.1:5174/live` (Live Monitor), `/setup` (카메라 선택, 좌석 영역), `/setup/lab` (Lab 빈 기준 촬영).

## 좌석 설정과 관제 연동
- Table Setup에서 좌석을 2개 또는 4개 선택해 ‘묶기 저장’을 누릅니다. 선택 순서대로 `좌석 N-1`, `좌석 N-2` 등으로 이름을 붙입니다. 관제는 이 이름의 테이블 번호(1~6)를 읽습니다. 기존 프리셋의 테이블 외곽선은 보존하며, 새로 묶을 때는 그리지 않습니다.
- 좌석 추가나 이동 후 의자를 비우고 Table Setup의 ‘빈 의자 촬영’을 먼저 실행합니다. 그다음 Lab 보정에서 해당 좌석의 빈 기준을 촬영합니다. 확인점과 RGB 대체 판정에 필요한 사진과 Lab 기준 사진은 별도로 저장됩니다.
- 기존 서버에서 새 화면만 불러왔다면 외곽선 없이 묶기 전에 프로그램을 한 번 재시작하세요.

## C920 첫 실행
- 모드 2 기본값은 `MJPG:1920x1080@30`입니다. 이 고정 모드 선택에는 `v4l2-ctl`이 필요하지 않습니다. 카메라가 해당 모드를 지원해야 합니다. 실행 기록의 `hardware.json`에서 선택된 카메라의 `mode.actual`을 확인할 수 있습니다.
- C920으로 인식된 카메라의 실제 해상도가 1920×1080이고 설정 폴더가 없거나 비어 있으면 `presets/c920_1920x1080/`의 좌석 16개, 테이블 6개, 확인점, Lab 설정과 빈 기준을 `lab-data/project/<카메라 ID>/1920x1080/`에 복사합니다. 원본은 팀 미니어처 식당의 기존 카메라 위치를 기준으로 합니다.
- **관제 송신기를 켜기 전에** Live Monitor에서 좌석과 의자의 위치가 맞는지 확인하세요. 위치가 다르면 Table Setup에서 영역과 확인점을 조정하세요. 영역이나 조명이 바뀌었으면 모든 의자에서 물체를 치우고 변경한 좌석의 빈 의자를 촬영한 뒤 Lab 보정에서 ‘전체 빈 기준 촬영’을 누르세요. 빈자리 확정 후 6개 테이블을 확인하고 물체를 놓은 좌석에서 점유로 바뀌는지 확인하세요.
- 팀 프리셋이 바뀌면 `git pull` 후 모드 2를 다시 시작할 때 기존 설정 전체를 같은 카메라 폴더의 `1920x1080.backup-<시각>`으로 옮기고 새 설정을 적용합니다. 버전 기록이 없는 기존 설치는 PR #26 프리셋을 기준으로 비교합니다. 프리셋이 그대로면 로컬 수정도 유지합니다.
- 복구하려면 프로그램을 종료하고 현재 `1920x1080`을 따로 보관하세요. 백업을 `1920x1080`으로 복사한 뒤 따로 보관한 폴더의 `.c920-preset` 파일을 복구한 폴더에 덮어쓰면 현재 팀 버전에서 복구한 설정을 유지합니다.
- 다른 해상도나 카메라는 Table Setup에서 별도로 등록합니다. 이전 모드는 `LAB_CAMERA_MODE=YUYV:640x360@30 ./run_lab.sh 2`, 자동 선택은 `LAB_CAMERA_MODE= ./run_lab.sh 2`입니다. 자동 선택에서 지원 모드 목록을 읽으려면 `v4l2-ctl`이 필요합니다.

## 사용 전 알아둘 것
- 같은 USB 카메라를 팀의 `occupancy_cam` 과 동시에 열 수 없습니다. 포트 5174 를 씁니다.
- 인자 없이 `./run_lab.sh`를 실행해도 같은 프로젝트 환경이 시작됩니다. 팀 실행 스크립트의 `./run_lab.sh 2`와 `--wifi`도 지원합니다.
- `upstream/backend/app/` 는 [Restaurant-Table-Occupancy-Detection](https://github.com/sanaulislamzihad/Restaurant-Table-Occupancy-Detection)(MIT, 커밋 51053aa)에서 카메라 읽기(`sources.py`, 이 프로젝트용으로 수정)와 도형 계산(`geometry.py`)만 가져온 것입니다. 라이선스는 `upstream/LICENSE`.
- 관제 송신기는 팀 패키지 `frybot_ai`의 `occupancy_lab_sender`입니다. 이 폴더의 실행 스크립트는 점유 감지 화면과 API를 시작합니다.

## 외부 인터페이스 (송신 쪽이 읽는 값)
`GET http://127.0.0.1:5174/api/monitor` 는 JSON 으로 `observed_at`, `generated_at`(응답을 만들기 시작한 시각, 에포크 초), `cameras[]`(`id`, `slot`, `live`, `seats[]`)를 줍니다. 의자마다 `name`(`좌석 N-M`), `status`(`AVAILABLE`/`OCCUPIED`/`PENDING_*`/`UNKNOWN`/`UNCALIBRATED`), `judged_age_s`(현재 판정의 근거 나이, 현재 근거가 없으면 null), `evidence`, `hold_reason` 이 있습니다. `?nonce=<값>` 을 붙이면 `request_nonce` 로 그대로 돌려줍니다. 팀의 `TABLE_OCCUPANCY`(`POST :8100/ai/result`)로 변환할 때는 현재 판정이 없는 의자가 있는 테이블을 0명으로 보내지 않아야 합니다.

## 시험
```bash
cd scripts && python -m pytest -q
```
