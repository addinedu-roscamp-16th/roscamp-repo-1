# occupancy_lab — USB 카메라 테이블 점유 감지 (프로젝트 환경)

실시간 판정은 Lab 색차를 사용합니다. C920 기본 설정은 빈자리 최대 20%, 점유 최소 25%, 해상도 128, 확인점 사용입니다. Lab 기준 사진이 없거나 좌석 영역과 맞지 않으면 해당 좌석에 기존 RGB 판정을 사용합니다. 전체를 RGB로 실행하려면 `LAB_LIVE_METHOD=rgb ./run_lab.sh 2`를 사용하세요.

Lab 보정은 `/api/compare/lab`과 `/api/compare/lab/settings`를 사용합니다. 기존 설정 파일에서는 `lab` 항목을 읽으며 보정을 저장하면 Lab 설정만 기록합니다. 저장 영상 재생 도구 `scripts/compare_trials.py`는 Lab과 RGB를 비교합니다.

## 실행
```bash
cd tools/occupancy_lab
./run_lab.sh 2          # 2 = 프로젝트 환경(빈 의자와 현재 화면 비교). 처음 실행하면 .venv 를 만들고 scripts/project-requirements.txt 를 설치합니다.
```
브라우저: `http://127.0.0.1:5174/live` (Live Monitor), `/setup` (카메라 선택, 좌석 영역), `/setup/lab` (Lab 빈 기준 촬영).

## C920 첫 실행
- 모드 2 기본값은 `MJPG:1920x1080@30`입니다. 이 고정 모드 선택에는 `v4l2-ctl`이 필요하지 않습니다. 카메라가 해당 모드를 지원해야 합니다. 실행 기록의 `hardware.json`에서 선택된 카메라의 `mode.actual`을 확인할 수 있습니다.
- C920으로 인식된 카메라의 실제 해상도가 1920×1080이고 설정 폴더가 없거나 비어 있으면 `presets/c920_1920x1080/`의 좌석 16개, 테이블 6개, 확인점, Lab 설정과 빈 기준을 `lab-data/project/<카메라 ID>/1920x1080/`에 복사합니다. 원본은 팀 미니어처 식당의 기존 카메라 위치를 기준으로 합니다.
- **관제 송신기를 켜기 전에** Live Monitor에서 좌석과 의자의 위치가 맞는지 확인하세요. 위치가 다르면 Table Setup에서 영역과 확인점을 조정하세요. 영역이나 조명이 바뀌었으면 모든 의자에서 물체를 치운 뒤 Lab 보정에서 ‘전체 빈 기준 촬영’을 누르세요. 빈자리 확정 후 6개 테이블을 확인하고 물체를 놓은 좌석에서 점유로 바뀌는지 확인하세요.
- 재실행 시 파일이 하나라도 있으면 기존 설정을 보존합니다. 일부만 저장된 경우에도 자동으로 섞지 않습니다. `Tables (0)`이면 카메라 이름, 실제 해상도와 해당 폴더를 확인하세요. 기본 설정을 다시 적용하려면 프로그램 종료 후 해당 해상도 폴더를 다른 곳으로 백업해 옮기고 재실행하세요.
- 다른 해상도나 카메라는 Table Setup에서 별도로 등록합니다. 이전 모드는 `LAB_CAMERA_MODE=YUYV:640x360@30 ./run_lab.sh 2`, 자동 선택은 `LAB_CAMERA_MODE= ./run_lab.sh 2`입니다. 자동 선택에서 지원 모드 목록을 읽으려면 `v4l2-ctl`이 필요합니다.

## 사용 전 알아둘 것
- 같은 USB 카메라를 팀의 `occupancy_cam` 과 동시에 열 수 없습니다. 포트 5174 를 씁니다.
- 모드 1(`./run_lab.sh 1`, YOLO 사람 추적)은 이 폴더에 포함하지 않았습니다. 모드 2 만 동작합니다.
- `upstream/backend/app/` 는 [Restaurant-Table-Occupancy-Detection](https://github.com/sanaulislamzihad/Restaurant-Table-Occupancy-Detection)(MIT, 커밋 51053aa)에서 카메라 읽기(`sources.py`, 이 프로젝트용으로 수정)와 도형 계산(`geometry.py`)만 가져온 것입니다. 라이선스는 `upstream/LICENSE`.
- 관제 송신기는 팀 패키지 `frybot_ai`의 `occupancy_lab_sender`입니다. 이 폴더의 실행 스크립트는 점유 감지 화면과 API를 시작합니다.

## 외부 인터페이스 (송신 쪽이 읽는 값)
`GET http://127.0.0.1:5174/api/monitor` 는 JSON 으로 `observed_at`, `generated_at`(응답을 만들기 시작한 시각, 에포크 초), `cameras[]`(`id`, `slot`, `live`, `seats[]`)를 줍니다. 의자마다 `name`(`좌석 N-M`), `status`(`AVAILABLE`/`OCCUPIED`/`PENDING_*`/`UNKNOWN`/`UNCALIBRATED`), `judged_age_s`(현재 판정의 근거 나이, 현재 근거가 없으면 null), `evidence`, `hold_reason` 이 있습니다. `?nonce=<값>` 을 붙이면 `request_nonce` 로 그대로 돌려줍니다. 팀의 `TABLE_OCCUPANCY`(`POST :8100/ai/result`)로 변환할 때는 현재 판정이 없는 의자가 있는 테이블을 0명으로 보내지 않아야 합니다.

## 시험
```bash
cd scripts && python -m pytest -q
```
`test_select_two_usb_workers_and_edit_same_name` 은 타이밍에 따라 가끔 실패하는 기존 시험입니다.

## C920 Lab 좌석 재판정 v2

기본 C920 설정(128, 밝기 0.2, 변화 기준 0.05, 공석 20%, 점유 25%, 앵커 검사 활성화)에서 LiveLab이 변화율 6% 이상인 좌석을 재검토합니다. 앵커 거부와 기존 확정 대기 시간을 유지합니다. 비교 탭은 기존 Lab 기준을 표시합니다. 가중치 파일이 없으면 기존 판정을 사용합니다.

- 중앙의 색 변화와 물체 크기를 학습한 로지스틱 회귀를 사용합니다. 밝기 감소 후에도 질감이 유지되면 그림자로 판정합니다.
- 변화가 외곽 한 곳에 몰리고 중앙이 기준 사진과 일치하면 공석 후보로 처리합니다. 기존 점유가 확정된 경우 이 규칙으로 공석을 확정하지 않습니다. 가장자리에만 놓인 물체는 놓칠 수 있습니다.
- Lab 가상환경에서 이 디렉터리 기준으로 `OPENBLAS_NUM_THREADS=1 python scripts/train_seats.py`를 실행하면 가중치를 다시 쓰고 v1과 v2의 결과를 출력합니다. 빈 의자 사진 1~12번에 합성한 2,880장으로 학습합니다. seat_weights_v1.json은 비교용입니다.

각 행은 점유 물체, 그림자, 위치 이동, 빈 의자의 가장자리 가림을 240장씩 합성한 단일 프레임 960건입니다. 합성 정답은 가림 뒤에 놓인 물체가 없으면 공석입니다. 이전 확정 상태, 앵커 거부, 연속 판정 시간은 모의하지 않았습니다.

|배경과 난수 시드|일치 v1→v2|오판 v1→v2|보류 v1→v2|
|---|---:|---:|---:|
|13~16번, 개발용 18120|633→872|223→27|104→61|
|동일 배경, 새 시드 28131|650→885|191→11|119→64|
|OneView C920 별도 40×40 기준 사진 4개, 29931|604→790|267→120|89→50|

마지막 시험의 오판 120건 중 105건은 가장자리 가림입니다. 같은 생성기를 사용했으며 실물 정확도나 95% 달성을 의미하지 않습니다. 양쪽 완전 가림, 실제 인쇄물, 시간 안정화와 실물 주행은 별도 검증 대상입니다.

이 브랜치의 Lab을 모드 2로 실행하고 frybot_ai를 다시 빌드한 뒤 `ros2 run frybot_ai occupancy_lab_sender --source lab --once --dry-run`으로 전송 전 결과를 확인합니다. OneView 입력에는 이 모델이 적용되지 않습니다. 동일 좌석의 최근 점유 판정은 다른 카메라의 보류를 보완합니다. 공석은 모든 시점이 확인해야 하며 다른 좌석의 미판정은 여전히 테이블 전송을 막습니다.
