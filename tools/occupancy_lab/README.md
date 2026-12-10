# occupancy_lab — USB 카메라 테이블 점유 감지 (프로젝트 환경)

미니어처 테이블의 의자 점유를 고정 USB 카메라 1대로 판정하는 독립 프로그램입니다. 판정은 Lab 색차 방식(빈자리 최대 20%, 점유 최소 25%, 해상도 128, 확인점 사용)이 기본이고, 환경변수 `LAB_LIVE_METHOD=rgb`로 RGB 방식으로 돌릴 수 있습니다. 팀 코드(`frybot/`)는 수정하지 않습니다.

## 실행
```bash
cd tools/occupancy_lab
./run_lab.sh 2          # 2 = 프로젝트 환경(빈 의자와 현재 화면 비교). 처음 실행하면 .venv 를 만들고 scripts/project-requirements.txt 를 설치합니다.
```
브라우저: `http://127.0.0.1:5174/live` (Live Monitor), `/setup` (카메라 선택, 좌석 영역), `/setup/lab` (Lab 빈 기준 촬영).

## 사용 전 알아둘 것
- 모드 2 는 카메라를 640x360(16:9, `YUYV:640x360@30`)으로 엽니다. 바꾸려면 `LAB_CAMERA_MODE=MJPG:1280x720@30 ./run_lab.sh 2`, 예전처럼 자동으로 고르려면 `LAB_CAMERA_MODE= ./run_lab.sh 2`(이 PC 에는 v4l2-ctl 이 없어 자동이면 640x480). 좌석 영역은 해상도별로 따로 저장됩니다(`lab-data/project/<카메라>/<WxH>/`). (2026-12-10 추가)
- 카메라나 테이블 위치가 바뀌면 좌석 영역과 **빈 기준 사진을 다시 촬영**해야 합니다. 저장 위치는 `lab-data/`(git 에 올리지 않음)입니다.
- 같은 USB 카메라를 팀의 `occupancy_cam` 과 동시에 열 수 없습니다. 포트 5174 를 씁니다.
- 모드 1(`./run_lab.sh 1`, YOLO 사람 추적)은 이 폴더에 포함하지 않았습니다. 모드 2 만 동작합니다.
- `upstream/backend/app/` 는 [Restaurant-Table-Occupancy-Detection](https://github.com/sanaulislamzihad/Restaurant-Table-Occupancy-Detection)(MIT, 커밋 51053aa)에서 카메라 읽기(`sources.py`, 이 프로젝트용으로 수정)와 도형 계산(`geometry.py`)만 가져온 것입니다. 라이선스는 `upstream/LICENSE`.
- 중앙 서버(Central Control)로 보내는 송신기와 점검기는 이 폴더에 포함하지 않았습니다(별도로 제출 예정).

## 외부 인터페이스 (송신 쪽이 읽는 값)
`GET http://127.0.0.1:5174/api/monitor` 는 JSON 으로 `observed_at`, `generated_at`(응답을 만들기 시작한 시각, 에포크 초), `cameras[]`(`id`, `slot`, `live`, `seats[]`)를 줍니다. 의자마다 `name`(`좌석 N-M`), `status`(`AVAILABLE`/`OCCUPIED`/`PENDING_*`/`UNKNOWN`/`UNCALIBRATED`), `judged_age_s`(현재 판정의 근거 나이, 현재 근거가 없으면 null), `evidence`, `hold_reason` 이 있습니다. `?nonce=<값>` 을 붙이면 `request_nonce` 로 그대로 돌려줍니다. 팀의 `TABLE_OCCUPANCY`(`POST :8100/ai/result`)로 변환할 때는 현재 판정이 없는 의자가 있는 테이블을 0명으로 보내지 않아야 합니다.

## 시험
```bash
cd scripts && python -m pytest -q
```
`test_select_two_usb_workers_and_edit_same_name` 은 타이밍에 따라 가끔 실패하는 기존 시험입니다.
