# 조리대 마커 도킹 (pinky3, 2026-12-10)

경로가 `... → A1|B1 → D1_IN → D1_STOP` 으로 끝나고 A1|B1 에 도착하면, 나머지 구간(D1_IN, D1_STOP) 대신
마커 도킹 프로그램을 실행한다: 마커(AprilTag 36h11, 25 mm, 번호 29)를 찾아 앞면 14 cm 까지 들어가 180도 돌아 서고,
`DONE` 이면 D1_STOP 도착으로 보고한다. 조리대에서는 후진하지 않는다. 출차는 팀의 기존 동작(앞으로 약 11 cm).

## 구성
- `frybot/frybot_mobile/frybot_mobile/mobile_controller.py`: 연결 코드(약 85줄). **기본 켜짐**(12-14 변경). `MARKER_DOCK=0` 으로 끈다.
  도킹 프로그램(아래)이 꺼져 있으면(`/dock/cmd` 를 듣는 쪽이 없으면) 경고 한 줄을 남기고 **도킹을 건너뛰어 팀 원래 이동으로 D1_STOP 까지 간다**(임무는 실패하지 않음, 서는 자리는 마커 도킹과 다름).
  도킹이 `FAIL`·시간 초과로 끝났을 때도 로봇이 **거의 움직이지 않았으면**(시작 자세에서 위치 15 cm 이하·방향 15° 이하, `MARKER_DOCK_MOVED_CM`·`MARKER_DOCK_MOVED_DEG` 로 조정) 경고 후 같은 방식으로 팀 원래 이동을 이어간다. 그보다 많이 움직인 뒤(들어가는 중·회전 중)의 실패는 자세가 어긋나 있어 넘기지 않고 이동을 포기한다(`DRIVE_ERROR`). 15 cm·15° 는 추정값.
  `/dock/cmd` 에 `dock 29` 를 보내고 `/dock/state` 의 `DONE`/`FAIL` 을 기다린다(시간 초과 120 s).
  실패 사유 `MARKER_DOCK_FAILED`, `MARKER_DOCK_TIMEOUT`(관제는 알 수 없는 사유라 임무를 보류).
- `tools/marker_dock/aruco_dock.py`: 원래 주차 프로그램.
- `tools/marker_dock/aruco_dock_counter.py`: 조리대용 래퍼(`aruco_dock.py` 를 고치지 않고 조리대 동작을 덧씀). 같은 폴더에 두고 실행.

## 켜는 방법 (로봇)
```
export ROS_DOMAIN_ID=73; unset ROS_LOCALHOST_ONLY
# 로봇 프로그램: 연결은 기본 켜짐 (끄려면 MARKER_DOCK=0)
ros2 launch frybot_mobile robot.launch.py robot_id:=pinky3 ...
# 도킹 프로그램(마커 도킹을 쓰는 동안 켜 둠)
cd tools/marker_dock && python3 aruco_dock_counter.py --ros-args -r /scan:=/pinky3/scan -r /odom:=/pinky3/odom -r /cmd_vel:=/pinky3/cmd_vel
```
도킹 프로그램은 도킹·출차 중이 아닐 때 마커 인식을 쉬게 한다(`IDLE_SAVE=0` 이면 항상 인식).
로봇 프로그램(①)을 다시 켜면 도킹 프로그램도 같이 다시 켜는 것을 권한다(위치 기준이 바뀜).
도킹 뒤 "도킹함" 기억은 도킹 자리에서 50 cm 넘게 벗어나면 바로 지워진다(연달아 임무 가능).

## 시험 결과 (실물 pinky3, 트레이 장착, 사용자 보고·터미널 로그, 각 1~3회)
- A1·B1 자세에서 도킹 성공(앞면–벽 약 13.6~13.8 cm, 트레이 끝–벽 약 5 cm), 출차 10~11 cm.
- 관리자 이동 명령(D1_STOP) 2회, 실제 서빙 임무 1회(조리는 건너뜀, 서빙 팔 대역)에서 도킹 후 관제에 D1_STOP 도착 표시.
- 12-14 추가(실물): 관제 이동 명령 `D1_STOP`→H2→`D1_STOP` 연달아 3회 모두 도킹(앞면–벽 13.5~13.7 cm, 테이프 표시 자리에 동일하게 섬). 이전에는 두 번째에서 `이미 조리대에 도킹함` 으로 거절되어 A1에서 멈췄고 이를 고침.
- 12-14 추가(실물): 도킹 프로그램을 끈 채 `D1_STOP` 임무 → 경고 후 팀 원래 이동으로 도착, 실패 없음. 켠 채로는 도킹 `DONE`.
- 12-14 추가(실물 1회, 사용자 육안·터미널 줄): 마커 29번을 가린 채 `D1_STOP` 임무 → 도킹 프로그램이 약 8 cm 들어갔다가 `FAIL 마커를 찾지 못함` → 팀 원래 이동·후진 도킹으로 `D1_STOP` 도착(`docked at D1_STOP ... backwards`), 관제 오류 없음. 15 cm 를 넘긴 뒤 실패하는 경우는 실물로 보지 않음.
- 미확인: 조리·서빙 실물 팔 연동, 수거 임무 도킹, B1 경유 임무, 반복 정밀도, 충전대(H1·H2·H3) 마커 주차 연결.

## 주의
- pinky3 에 `robot_remote --deploy` 를 하면 로봇의 `mobile_controller.py` 가 덮어써진다.
- 마커는 36h11, 한 변 25 mm 여야 거리가 맞는다.
- 12-14 수정(기본 켜짐, 건너뜀, 연달아 도킹)은 실물 시험만 했고 독립 QA 는 하지 않았다.
- 받은 뒤에는 로봇 프로그램을 다시 빌드·재시작해야 반영된다.
