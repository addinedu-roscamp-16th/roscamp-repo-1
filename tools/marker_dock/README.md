# 조리대 마커 도킹 (pinky3, 2026-12-10)

경로가 `... → A1|B1 → D1_IN → D1_STOP` 으로 끝나고 A1|B1 에 도착하면, 나머지 구간(D1_IN, D1_STOP) 대신
마커 도킹 프로그램을 실행한다: 마커(AprilTag 36h11, 25 mm, 번호 29)를 찾아 앞면 14 cm 까지 들어가 180도 돌아 서고,
`DONE` 이면 D1_STOP 도착으로 보고한다. 조리대에서는 후진하지 않는다. 출차는 팀의 기존 동작(앞으로 약 11 cm).

## 구성
- `frybot/frybot_mobile/frybot_mobile/mobile_controller.py`: 연결 코드(약 70줄). **기본 꺼짐.** `MARKER_DOCK=1` 일 때만 동작.
  `/dock/cmd` 에 `dock 29` 를 보내고 `/dock/state` 의 `DONE`/`FAIL` 을 기다린다(시간 초과 120 s).
  실패 사유 `MARKER_DOCK_FAILED`, `MARKER_DOCK_TIMEOUT`(관제는 알 수 없는 사유라 임무를 보류).
- `tools/marker_dock/aruco_dock.py`: 원래 주차 프로그램.
- `tools/marker_dock/aruco_dock_counter.py`: 조리대용 래퍼(`aruco_dock.py` 를 고치지 않고 조리대 동작을 덧씀). 같은 폴더에 두고 실행.

## 켜는 방법 (로봇)
```
export ROS_DOMAIN_ID=73; unset ROS_LOCALHOST_ONLY
# 로봇 프로그램: 환경변수로 연결 켜기
MARKER_DOCK=1 ros2 launch frybot_mobile robot.launch.py robot_id:=pinky3 ...
# 도킹 프로그램(촬영 끝까지 켜 둠)
cd tools/marker_dock && python3 aruco_dock_counter.py --ros-args -r /scan:=/pinky3/scan -r /odom:=/pinky3/odom -r /cmd_vel:=/pinky3/cmd_vel
```
도킹 프로그램은 도킹·출차 중이 아닐 때 마커 인식을 쉬게 한다(`IDLE_SAVE=0` 이면 항상 인식).

## 시험 결과 (실물 pinky3, 트레이 장착, 사용자 보고·터미널 로그, 각 1~3회)
- A1·B1 자세에서 도킹 성공(앞면–벽 약 13.6~13.8 cm, 트레이 끝–벽 약 5 cm), 출차 10~11 cm.
- 관리자 이동 명령(D1_STOP) 2회, 실제 서빙 임무 1회(조리는 건너뜀, 서빙 팔 대역)에서 도킹 후 관제에 D1_STOP 도착 표시.
- 미확인: 조리·서빙 실물 팔 연동, 수거 임무 도킹, B1 경유 임무, 반복 정밀도, 충전대(H1·H2·H3) 마커 주차 연결.

## 주의
- pinky3 에 `robot_remote --deploy` 를 하면 로봇의 `mobile_controller.py` 가 덮어써진다.
- 마커는 36h11, 한 변 25 mm 여야 거리가 맞는다.
- 연결 코드는 독립 QA(코드 읽기)와 가짜 시험, 실물 시험을 거쳤으나 수정 뒤 재QA 는 하지 않았다.
