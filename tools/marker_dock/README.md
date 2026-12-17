# 조리대 마커 도킹 (pinky3, 2026-12-10)

경로가 `... → A1|B1 → D1_IN → D1_STOP` 으로 끝나고 A1|B1 에 도착하면, 나머지 구간(D1_IN, D1_STOP) 대신
마커 도킹 프로그램을 실행한다: 마커(AprilTag 36h11, 25 mm, 번호 29)를 찾아 앞면 14 cm 까지 들어가 180도 돌아 서고,
`DONE` 이면 D1_STOP 도착으로 보고한다. 조리대에서는 후진하지 않는다. 출차는 팀의 기존 동작(앞으로 약 11 cm).

## 구성
- `frybot/frybot_mobile/frybot_mobile/mobile_controller.py`: 연결 코드(약 85줄). **기본 켜짐**(12-14 변경). `MARKER_DOCK=0` 으로 끈다.
  도킹 프로그램(아래)이 꺼져 있으면(`/<로봇>/dock/cmd` 를 듣는 쪽이 없으면) 경고 한 줄을 남기고 **도킹을 건너뛰어 팀 원래 이동으로 D1_STOP 까지 간다**(임무는 실패하지 않음, 서는 자리는 마커 도킹과 다름).
  도킹이 `FAIL`·시간 초과로 끝났을 때도 로봇이 **거의 움직이지 않았으면**(시작 자세에서 위치 15 cm 이하·방향 15° 이하, `MARKER_DOCK_MOVED_CM`·`MARKER_DOCK_MOVED_DEG` 로 조정) 경고 후 같은 방식으로 팀 원래 이동을 이어간다. 그보다 많이 움직인 뒤(들어가는 중·회전 중)의 실패는 자세가 어긋나 있어 넘기지 않고 이동을 포기한다(경로 결과 사유는 `MARKER_DOCK_FAILED` 또는 `MARKER_DOCK_TIMEOUT`, `drive_error` 는 내부 표시). 15 cm·15° 는 추정값.
  `/<로봇>/dock/cmd` 에 `dock 29` 를 보내고 `/<로봇>/dock/state` 의 `DONE`/`FAIL` 을 기다린다(시간 초과 120 s).
  실패 사유 `MARKER_DOCK_FAILED`, `MARKER_DOCK_TIMEOUT`(관제는 알 수 없는 사유라 임무를 보류).
- `tools/marker_dock/aruco_dock.py`: 원래 주차 프로그램.
- `tools/marker_dock/aruco_dock_counter.py`: 조리대용 래퍼(`aruco_dock.py` 를 고치지 않고 조리대 동작을 덧씀). 같은 폴더에 두고 실행.
- `tools/marker_dock/camera_hub.py`: 전면 카메라 허브. 2026-12-16부터 혼자 실행할 수 있다.
- `tools/marker_dock/shared_frames.py`: 허브의 원본 화면을 도킹 프로그램에 넘기는 공유 메모리. 위 두 파일과 같은 폴더에 둔다.

## 토픽 이름이 로봇별로 바뀜 (2026-12-16, 작업 지시 64)
전에는 `/dock/cmd`·`/dock/state` 가 전역이라, 도킹 프로그램을 두 로봇에서 켜면 명령 하나에 **두 대가 함께 움직였다**(T-127).

| 전 | 후 |
|---|---|
| `/dock/cmd` | `/<로봇>/dock/cmd` |
| `/dock/state` | `/<로봇>/dock/state` |

- 도킹 프로그램은 `ROBOT_ID=pinky3` 하나로 scan·odom·cmd_vel·dock/cmd·dock/state·us_sensor/range 를 모두 그 로봇 것으로 잇는다. 직접 준 `--ros-args -r` 이 있으면 그쪽이 우선이다.
- 이름을 주지 않으면 전역 토픽을 쓰고 `!!! 전역 토픽을 씀` 경고를 낸다.
- **`mobile_controller.py` 와 도킹 프로그램을 모든 로봇에서 함께 바꿔야 한다.** `mobile_controller` 는 자기가 명령을 내는 토픽에 듣는 쪽이 하나도 없을 때만 "도킹 프로그램 없음"으로 보고 팀 원래 이동으로 간다. 옛 도킹 프로그램은 여전히 전역 `/dock/cmd` 를 들으므로, 옛 `mobile_controller` 가 하나라도 남아 있으면 그 명령에 움직일 수 있다.
- 초음파: `pinky_sensor_adc` 를 이름공간 없이 띄우면 `/us_sensor/range` 로 나와 `ROBOT_ID` 를 준 도킹 프로그램이 받지 못한다. 우리 런치는 이 노드를 띄우지 않으며, 초음파는 LiDAR 가 벽을 못 볼 때만 정지 거리에 쓴다.

## 켜는 방법 (로봇)
```
export ROS_DOMAIN_ID=73; unset ROS_LOCALHOST_ONLY
# 로봇 프로그램: 연결은 기본 켜짐 (끄려면 MARKER_DOCK=0)
ros2 launch frybot_mobile robot.launch.py robot_id:=pinky3 ...
# 도킹 프로그램(마커 도킹을 쓰는 동안 켜 둠)
cd tools/marker_dock && ROBOT_ID=pinky3 python3 aruco_dock_counter.py
```
도킹 프로그램은 도킹·출차 중이 아닐 때 마커 인식을 쉬게 한다(`IDLE_SAVE=0` 이면 항상 인식).
### 카메라 허브를 따로 띄우기 (2026-12-16, 손님 추적과 함께 쓸 때 권장, 실기기 확인 필요)
```bash
# 터미널 1: 카메라는 허브만 연다. 영상은 TCP 8554 로 손님 추적에 나간다
cd ~/pinky_reverse && python3 camera_hub.py
# 터미널 2: 도킹 프로그램은 허브의 화면을 공유 메모리로 받는다
cd ~/pinky_reverse && CAMERA_HUB=1 ROBOT_ID=pinky3 python3 aruco_dock_counter.py
```
- 켜는 순서는 상관없고, 한쪽이 죽거나 다시 떠도 다른 쪽을 다시 켤 필요가 없다. 도킹 프로그램이 죽어도 영상은 계속 나간다.
- 도킹 프로그램은 새 `dock` 을 받았을 때 허브가 없거나 화면이 1초 넘게 오래됐으면 **자기가 속도 명령을 내기 전에** `FAIL` 한다. 진행 중에는 `SEARCH`·`MEASURE`·`TURN`·`SHIFT`·`APPROACH` 에서만 화면이 1초 넘게 오래되면 0 속도를 내고 `FAIL 카메라 허브 화면이 끊김`(PC 에서 허브를 죽인 뒤 1.08초). 그 밖의 상태(벽 앞 `FINAL` 등)는 원래 동작대로 마친다.
- 이는 도킹 프로그램만의 동작이다. `mobile_controller` 는 충전대에서 `dock` 을 보내기 **전에** 벽 쪽으로 제자리 회전하고, `FAIL` 을 받아도 도킹 시작 자세에서 거의 움직이지 않았으면 팀 원래 이동을 이어간다. **`FAIL` 이 로봇이 멈춰 있다는 뜻은 아니다.**
- 도킹 중이 아니면 화면을 읽지 않고 마커도 찾지 않는다(`IDLE_SAVE=0` 이면 항상).
- 같은 `CAMERA_SHM` 으로 허브를 두 번 켜면 두 번째는 "이미 실행 중"이라고 말하고 끝난다(경로가 다르면 막지 못함). 끄기는 Ctrl-C 또는 SIGTERM.
- 허브와 도킹 프로그램은 같은 로봇에서, 같은 `CAMERA_SHM` 으로, 같은 계정으로 켠다(공유 파일 권한이 600).
- 팀 `camera_streamer`, `CAMERA_STREAM=1`(아래 예전 방식)과 함께 켜지 않는다(카메라 충돌).
- 환경변수는 아래 예전 방식과 같다. `CAMERA_CAPTURE_MAX_FPS` 기본만 15, `CAMERA_SHM`(기본 `/dev/shm/frybot_front_camera`, 바꾸면 두 프로그램에 같은 값). `CAMERA_STREAM_FPS_DOCKING` 도 그대로 동작한다.

이 PC 의 CPU(코어 하나 기준, 가짜 카메라 30 fps, 12초씩 3번의 최소~최대. 로봇 값이 아님):

| 상태 | 예전 `CAMERA_STREAM=1` | 허브 + 도킹(합) |
|---|---|---|
| 손님 추적 없음 | 29~38 % | 25~27 % |
| 손님 추적 접속 | 45~46 % | 28~34 % |
| 접속 + 도킹 중 | 73~91 % | 55~69 % |
| 메모리 | 105~113 MB | 158~171 MB |

예전 방식은 카메라를 최대 30 fps 로, 새 방식은 15 fps 로 읽는 차이가 들어 있다.

#### 바퀴를 움직이지 않는 로봇 확인 순서 (pinky2 예, 아직 하지 않음)
허브와 화면만 확인한다. **도킹 프로그램을 켜지 않고 ROS 명령도 보내지 않는다.** 도킹 프로그램은 마커를 찾는 `SEARCH` 에서도 로봇을 돌리는 속도 명령을 내기 때문이다.

로봇 프로그램(`robot.launch.py`), 도킹 프로그램, 팀 `camera_streamer` 가 **꺼져 있는지** 먼저 본다. 세 파일(`camera_hub.py`, `shared_frames.py`, `aruco_dock_counter.py`)과 `aruco_dock.py`, `tests/` 를 로봇의 새 폴더(예: `~/marker_dock_test`)에 둔 뒤 그 폴더에서 차례로 한다. 한 단계라도 다르게 나오면 멈추고 다음으로 가지 않는다.
```bash
# 1) 로봇 CPU 에서 화면이 섞이지 않는지(가짜 카메라. 실제 카메라와 ROS 를 쓰지 않음). OK 로 끝나야 함
SHARED_HUB_SECONDS=30 python3 -m unittest discover -s tests -p 'test_shared_hub.py' -v
# 2) 실제 카메라 허브(터미널 1). "카메라 열림" 이 나와야 함
python3 camera_hub.py
# 3) 받는 속도와 화면 나이(터미널 2). 약 15 fps, 나이 0.1초 안팎이어야 함
python3 -c "
import time, shared_frames
r = shared_frames.FrameReader(); n = 0; end = time.monotonic() + 5
while time.monotonic() < end:
    n += r.read(0.5) is not None; time.sleep(0.005)
print(n / 5, 'fps, age', round(r.age(), 3))"
# 4) 허브의 CPU·온도: 손님 추적이 없을 때와 접속했을 때 각 30초
top -b -d 30 -n 2 | grep python3; vcgencmd measure_temp; vcgencmd get_throttled
# 5) 터미널 1 에서 Ctrl-C. "끝" 이 나오고 아래에 아무것도 남지 않아야 함
pgrep -af camera_hub.py
```
1~3 은 이 PC 에서 가짜 카메라로 돌려 보았다.

도킹 상태 전이(`SEARCH` → `MEASURE`)와 허브가 끊길 때의 `FAIL` 은 PC 의 가짜 카메라·가짜 odom 시험(`archive/sim_runs_2026-12-16/wo64_camera_hub/two_robots.py`)에서 본다. 로봇에서도 봐야 하면 위 순서와 나눠, 모터 구동을 물리적으로 끊고 속도 토픽의 실제 연결을 확인한 뒤에만 하며, 절차는 그때 따로 정한다. 도킹 중 로봇 CPU 는 실제 도킹 시험 때 잰다.

### 카메라 허브, 예전 방식 (도킹 프로그램 안, 기본 꺼짐)
로봇에서 도킹 프로그램을 아래처럼 `CAMERA_STREAM=1` 을 붙여 켠다(로봇 이름 `pinky3` 와 폴더는 자기 환경에 맞게 바꾼다).
```bash
cd ~/pinky_reverse && CAMERA_STREAM=1 ROBOT_ID=pinky3 python3 aruco_dock_counter.py
```
이렇게 켜면 도킹 프로그램이 전면 카메라를 항상 쥐고, 같은 영상을 TCP 8554 로 손님 추적(guest_tracker)에 송출한다(`camera_hub.py`). 도킹은 JPEG 를 거치지 않은 원본 프레임을 쓴다. **이때 팀 `camera_streamer` 는 띄우지 않는다**(카메라·포트 충돌). 기본 0 이면 예전과 완전히 같다(되돌리기: 변수를 빼고 다시 실행).
환경변수: `CAMERA_STREAM_PORT`(8554) `CAMERA_STREAM_BIND`(0.0.0.0) `CAMERA_STREAM_FPS`(15) `CAMERA_STREAM_FPS_DOCKING`(기본 같은 값, 0=도킹 중 송출 중지) `CAMERA_STREAM_QUALITY`(70) `CAMERA_STREAM_MAX_CLIENTS`(1, 새 접속이 옛 접속을 끊음) `CAMERA_STREAM_ROTATE`(기본 180; none/180/cw/ccw, 그 외 값은 경고 후 180. 관제 PC 로 보내는 영상만 돌리고 도킹용 프레임은 돌리지 않음) `CAMERA_RETRY_SEC`(2) `CAMERA_CAPTURE_MAX_FPS`(30).
손님 추적이 접속하지 않으면 JPEG 인코딩을 하지 않는다. 허브 켠 동안 카메라가 죽으면 dock 은 움직이기 전에 FAIL 한다.
PC 의 손님 추적(guest_tracker)은 이 영상을 받도록 `--camera` 로 로봇의 8554 에 연결한다. 2026-12-16 시험에서 쓴 형식(`<로봇주소>` 는 자기 로봇 주소):
```
--camera pinky3=<로봇주소>:8554@180
```
검증:
- 가짜 카메라 스텁 시험(`python3 -m unittest discover -s tests`, 2026-12-16 25건 통과, 실물 아님. 이 중 9건이 따로 띄운 허브). 아래 실물 결과는 예전 방식(`CAMERA_STREAM=1`)이다.
- **실물(2026-12-16, pinky3 한 대, 관제 포함 전체 임무):** 허브 영상이 PC 손님 추적으로 들어가 사람(3D 프린터 모형·사람 손)에 번호가 붙었고, 같은 실행에서 조리대 29 마커 도킹과 충전대 H3 주차가 동작했다. 임무 중 `camera disconnected` 는 뜨지 않았다(사용자 보고). 손님 추적이 안내 중 번호를 놓치는 경우는 있었고(팀 고정 방식과 안내 시작 때 로봇 회전 영향으로 보이나 확정 아님) 허브 때문이라는 근거는 없다.
- **미확인:** 로봇 CPU 부담, 도킹 중 송출 fps, 기존 `rpicam-vid` 영상과의 정량 비교.
- 영상 방향: 허브 기본 회전(180)과 `@180` 을 함께 쓴 상태로 시험했고, 사용자가 손님 추적·도킹·기본 이동 중 실시간 영상을 봤을 때 **뒤집혀 보이지 않았다**(2026-12-16 사용자 확인). 다른 설정으로 쓰면 PC 화면이 거꾸로 보일 수 있으니 그때는 둘 중 하나를 조정한다.

로봇 프로그램(①)을 다시 켜면 도킹 프로그램도 같이 다시 켜는 것을 권한다(위치 기준이 바뀜).
도킹 뒤 "도킹함" 기억은 도킹 자리에서 50 cm 넘게 벗어나면 바로 지워진다(연달아 임무 가능).

## 시험 결과 (실물 pinky3, 트레이 장착, 사용자 보고·터미널 로그, 각 1~3회)
- A1·B1 자세에서 도킹 성공(앞면–벽 약 13.6~13.8 cm, 트레이 끝–벽 약 5 cm), 출차 10~11 cm.
- 관리자 이동 명령(D1_STOP) 2회, 실제 서빙 임무 1회(조리는 건너뜀, 서빙 팔 대역)에서 도킹 후 관제에 D1_STOP 도착 표시.
- 12-14 추가(실물): 관제 이동 명령 `D1_STOP`→H2→`D1_STOP` 연달아 3회 모두 도킹(앞면–벽 13.5~13.7 cm, 테이프 표시 자리에 동일하게 섬). 이전에는 두 번째에서 `이미 조리대에 도킹함` 으로 거절되어 A1에서 멈췄고 이를 고침.
- 12-14 추가(실물): 도킹 프로그램을 끈 채 `D1_STOP` 임무 → 경고 후 팀 원래 이동으로 도착, 실패 없음. 켠 채로는 도킹 `DONE`.
- 12-14 추가(실물 1회, 사용자 육안·터미널 줄): 마커 29번을 가린 채 `D1_STOP` 임무 → 도킹 프로그램이 약 8 cm 들어갔다가 `FAIL 마커를 찾지 못함` → 팀 원래 이동·후진 도킹으로 `D1_STOP` 도착(`docked at D1_STOP ... backwards`), 관제 오류 없음. 15 cm 를 넘긴 뒤 실패하는 경우는 실물로 보지 않음.
- 12-14·12-15 추가(실물): 관제 서빙 임무 연달아 2회(A1), 수거 임무 1회(B1), 전체 임무(입장→안내→주문→서빙→복귀) 1회에서 도킹 `gap 13.6~14.0`, 테이프 표시 자리에 섬.
- 미확인: 조리·서빙 실물 팔 연동(대역으로만), 반복 정밀도, 다른 로봇.

## 주의
- pinky3 에 `robot_remote --deploy` 를 하면 로봇의 `mobile_controller.py` 가 덮어써진다.
- 마커는 36h11, 한 변 25 mm 여야 거리가 맞는다.
- 12-14 수정(기본 켜짐, 건너뜀, 연달아 도킹)은 실물 시험만 했고 독립 QA 는 하지 않았다.
- 받은 뒤에는 로봇 프로그램을 다시 빌드·재시작해야 반영된다.

## 충전대(H1·H2·H3) 마커 전진 주차 (12-15 추가)
경로가 `A5→H3`, `C3→H2`, `B5→H1` 로 끝나고 앞 노드에 도착하면, 팀의 후진 주차 대신 마커를 보고 **정면으로 전진 주차**한다. 같은 도킹 프로그램(`aruco_dock_counter.py`)이 조리대(29번)와 충전대(그 밖의 번호)를 모두 처리한다.

| 자리 | 앞 노드 | 마커 | 비고 |
|---|---|---|---|
| H3 | A5 | 5 | |
| H2 | C3 | 6 | C3 에서는 벽 쪽으로 90° 돌린 뒤 도킹 |
| H1 | B5 | 10 | |

- 벽 쪽(지도 방향 0°)으로 제자리 회전 → `dock <번호>` → 앞면–벽 약 3 cm 에서 정지. 성공하면 팀 후진 주차는 건너뛴다. 경로 끝이 H 이면 임무 종류와 상관없이(복귀·대기·충전·관리자 이동) 같다.
- **출차:** H 에서 출발하면 제자리 회전 없이 앞 노드(A5·C3·B5)까지 곧게 후진한 뒤 팀 이동으로 이어진다(벽을 보고 있을 때만, 방향 ±60° 안).
- **실패:** 도킹 프로그램이 꺼져 있거나 마커를 못 찾고 거의 안 움직였으면(15 cm·15° 이하) 팀 후진 주차로 이어간다. 많이 움직인 뒤 실패하면 멈추고 경로를 `MARKER_DOCK_FAILED` 또는 `MARKER_DOCK_TIMEOUT` 으로 끝낸다.
- **이미 주차한 로봇에게 그 H 노드 한 개짜리 경로**(홈 복귀 등)가 오면 노드에서 벽 쪽 -4~+12 cm, 옆 5 cm 안·벽을 보는 경우 이동 없이 도착 처리한다(예전에는 `DOCK_NO_ENTRY` 로 임무가 보류되고 로봇이 배정 불가가 됨).
- 환경변수: `MARKER_DOCK_CHARGERS`(기본 `H3:A5:5,H2:C3:6,H1:B5:10`, 비우면 충전대만 끔), `MARKER_DOCK_CHARGER_YAW_DEG`(벽 방향, 기본 0), `MARKER_DOCK_TURN_TIMEOUT`(기본 20 s). `MARKER_DOCK=0` 이면 조리대·충전대 모두 끈다.
- 마커 번호는 현장에서 확인한 값이다(H3 는 처음 7 로 알았다가 5 로 정정).

### 시험 결과 (실물 pinky3, 12-15, 사용자 보고·터미널 줄, 각 1~3회)
- 전진 주차: H3 `gap 2.0~2.3 angle -1.1~0.4`, H1 `gap 2.6 angle -0.7`, H2 `gap 2.4 angle -1.5`. 모두 정면, 앞면–벽 약 2~3 cm.
- 후진 출차: H1·H2·H3 모두 접촉 없이 앞 노드까지 후진 후 이동 이어짐.
- 관제 임무 전체 1회: 안내 뒤 자동 복귀로 H3 주차, 서빙 후 복귀로 H3 주차 정상.
- 이미 주차한 H3 에 `MOVE_TO_VERTEX H3`: 이동 없이 `DONE`.
- 독립 QA(코드 읽기·스텁 시험) 2회: 조건부 통과. 지적된 결함은 수정했고 마지막 수정분은 재검토하지 않았다.

### 알려진 한계·주의
- **카메라 충돌(2026-12-15 실물 확인):** 팀의 손님 추적용 카메라 스트리머(`camera_streamer.launch.py`, rpicam-vid)와 도킹 프로그램은 같은 카메라를 쓴다. 한쪽이 열고 있으면 다른 쪽이 열리지 않는다(순서 3가지 중 2가지에서 충돌). 그래서 `CAMERA_STREAM=1` 로 허브를 켠 동안에는 팀 `camera_streamer` 를 **켜지 않는다.** 허브를 쓰지 않을 때(`CAMERA_STREAM` 기본 0)는 두 프로그램을 동시에 켜지 않는다.
- 도킹 프로그램은 로봇 실행 명령에 들어 있지 않아 **수동으로 켠다.** 꺼져 있으면 조리대·충전대 모두 팀 원래 방식이다.
- pinky3 한 대, 각 1~3회 결과다. 다른 로봇(몸체·트레이 차이)은 확인하지 않았다.
- 후진 출차 중 위치를 잃거나 관제 신호가 1초 넘게 끊기면 후진을 멈추고 경로를 포기한다(`BACK_OUT_FAILED`).
- 전진 주차한 로봇의 지도상 방향이 벽 정면에서 15~20° 넘게 어긋나면 후진 출차가 시작 직후 `BACK_OUT_FAILED` 로 멈춘다.
- 로봇 프로그램을 다시 켤 때 전진 주차 상태의 `initial_pose` 방향은 벽 쪽(0)이다.
