# FryBot — 다중 로봇 협업 스마트 레스토랑

AMR(Pinky) 여러 대가 손님 안내·서빙·식기 회수를 나눠 맡고, 조리 팔 2대가 음식을 만드는 매장을 관제하는 ROS 2 Jazzy 작업 공간입니다. 같은 관제 코드로 경량 시뮬레이션, Gazebo Harmonic + Nav2, 실제 Pinky를 모두 돌립니다.

## 폴더

경로는 작업 공간(`~/frybot_ws`) 기준입니다.

```
src/frybot/frybot_interfaces/    msg·srv·action (인터페이스 원본)
src/frybot/frybot_control/       관제 PC: central_control, task_manager(fleet_core), 스케줄러·플래너, 지도(maps/)
src/frybot/frybot_web/           관제 PC: web_service (HTTP ↔ ROS 2), 관리자·접수·테이블 화면
src/frybot/frybot_mobile/        Pinky Pi: mobile_controller, pinky_driver, pinky_battery, pinky_imu, Nav2 설정, 아루코 도킹
src/frybot/frybot_arm/           조리 팔: master_controller, arm_controller(대역), camera_streamer
src/frybot/frybot_sim/           시험: AI 서버 대역, 매장·손님, 시나리오, Gazebo 월드
src/frybot/frybot_ai/            AI 서버(실제 추론): guest_tracker — Pinky 카메라에서 YOLO로 손님 추적, GUEST_TRACK 전송(2026-11-24)
src/frybot/frybot_voice/         음성 안내: voice_player — 안내 문장 MP3 재생, robot_expression — Pinky LCD·LED(2026-12-09, 팀 저장소 PR #20·#21)
src/frybot/frybot_bringup/       장치별 launch, RViz 설정, 로봇 목록 예시(config/robots.example.yaml), robot_remote
src/frybot/frybot_description/   로봇 모델 (Pinky Pro, JetCobot 280의 URDF·메시)
```

아키텍처 컴포넌트와 패키지의 대응:

| 컴포넌트 | 패키지 | 노드 |
| --- | --- | --- |
| Central Control, DB | `frybot_control` | `central_control` (식당 상태 State Diagram v4, 실행 로그) |
| Task Manager | `frybot_control` | `task_manager` (임무 배정, 경로 계획, 통행 허가, 조리 셀 조율) |
| Web Service | `frybot_web` | `web_service` (상태를 갖지 않음) |
| FrybotMobile Controller, FrybotNavigator, FrybotMobile Arm Controller, Camera Streamer | `frybot_mobile` | `mobile_controller`, Nav2, `pinky_driver`, `pinky_battery`, `pinky_imu`(2026-12-15), `aruco_dock_detector` |
| FrybotArm Master Controller, FrybotArm Controller, Camera Streamer | `frybot_arm` | `master_controller`, `arm_controller` ×2 |
| AI Server (대역) | `frybot_sim` | `ai_server` |
| AI Server (손님 추적, 2026-11-24) | `frybot_ai` | `guest_tracker` (ROS 없음, 가상 환경 `~/venv/yolo`의 Python으로 실행) |
| 음성 안내 (2026-12-09) | `frybot_voice` | `voice_player`, 선택: `arrival_monitor`, `server_bridge`. 로봇: `robot_expression`(2026-12-15) |

- `frybot_mobile`은 시뮬과 실제 Pinky에서 같은 코드를 씁니다.
- 조리 팔은 구동 방식이 정해지지 않아 `arm_controller`가 대역입니다(관절 애니메이션, 가상 튀김기). 단독 실행: `ros2 launch frybot_arm cooking.launch.py`
- `frybot_description`의 출처와 라이선스는 [패키지 README](frybot_description/README.md)에 있습니다.

## 연결

```mermaid
flowchart TB
  web["화면 (브라우저)"]
  ai["AI 서버 (대역)"]
  subgraph pcbox["관제 PC"]
    ws["web_service"]
    central["central_control"]
    tm["task_manager"]
  end
  subgraph pinky["Pinky Pi xN (pinky1..N)"]
    mc["mobile_controller"]
    nav["Nav2 + AMCL"]
    drv["pinky_driver + 라이다"]
  end
  subgraph armbox["조리 팔 (대역)"]
    master["master_controller"]
    ac["arm_controller x2"]
  end
  web -. "HTTP :8080" .- ws
  ws -. "srv /frybot/check_in, place_order, end_use, admin" .-> central
  central -- "/frybot/state" --> ws
  tm -- "/fms/state" --> ws
  central -. "srv /fms/submit_task, /fms/command" .-> tm
  tm -- "/fms/task_events, /frybot/event_log" --> central
  central -- "/ai/results" --> tm
  tm == "/pinkyN/navigate_route, /pinkyN/arm_job" ==> mc
  tm -- "/fms/traffic_grant, /fms/heartbeat" --> mc
  mc -- "/fleet/robot_status" --> tm
  mc == "navigate_to_pose, dock_robot" ==> nav
  nav -- "cmd_vel" --> drv
  drv -- "scan, odom" --> nav
  tm == "/frybot_arm/arm_job" ==> master
  master == "/cook_arm_a/arm_job, /cook_arm_b/arm_job" ==> ac
  mc -. "UDP :9100" .-> ai
  ac -. "UDP :9100" .-> ai
  ai -. "HTTP :8100/ai/result" .-> central
```

실선은 토픽, 점선은 서비스와 ROS 밖 통신(HTTP, UDP), 굵은 선은 액션.

- 관제(`task_manager`)가 경로와 공유 구간의 통과 순서를 정하고, AMR은 허가(`TrafficGrant`)받은 구간까지만 갑니다.
- 관제의 생존 신호(`/fms/heartbeat`)가 끊기거나 비상 정지가 오면 AMR은 멈춥니다. 2026-12-05(T-80·T-82)부터 서빙 팔 구동부(`serving_arm_driver`, 정지 목록의 자기 `robot_id`)·조리 팔 구동부(`cook_arm_driver`)·Master(팔 이름, `cook_cell`)도 생존 신호를 보고, 한 번 받은 뒤 `fms_timeout`(팔 기본 3초, 0 이하면 끊김은 안 봄) 넘게 끊기면 `FMS_LOST`, 정지 목록에 들면 `E_STOP`으로 작업을 멈춥니다. 한 번도 받지 못했으면 기본(`fms_required` `false`, 팔 단독 시험)은 막지 않고 경고만 남기고, 매장 기동(`robot_remote --arm-command`가 만든 명령, `real.launch.py`의 Master)은 `true`라 작업 목표를 실행하기 시작할 때 첫 신호를 3초까지 기다리고, 그래도 없으면 시작하지 않고 `FMS_LOST`로 돌려줍니다(받은 뒤 끊긴 신호를 보는 `fms_timeout`과 별개)(2026-12-17, T-134). 실기기 확인 필요(팔 Pi 재배포 필요).
- `mobile_controller`는 방향 전환과 양보 후진 때 Nav2를 거치지 않고 `cmd_vel`을 직접 냅니다. 손님 안내 구간은 Nav2로 후진합니다.
- 손님 안내 중 동행 확인은 `/frybot/guest_track`으로 받습니다. 실기기 런치는 값이 오지 않으면 안내 구간을 출발하지 않습니다(`guest_track_required:=true`가 기본). 시뮬은 값이 한 번도 오지 않으면 확인 없이 안내합니다.
- 같은 목적지로 가는 계획이 20초 넘게 이어서 실패하면 관제는 그 임무를 보류(`SUSPENDED`, 사유 `PLAN_FAIL`)하고 관리자 알람을 냅니다. `RETRY_TASK`로 재개합니다. 다른 로봇이 같은 목적지나 바로 옆 노드로 가는 중이면 이동 명령은 거절됩니다(2026-11-18, T-32·T-33).
- 막힌 길(2026-12-14, 작업 지시 53, T-121, 관제 `FleetCore` 생성자 값이며 런치 인자·로봇 재배포 없음): 로봇이 구간을 주행하지 못하고 `NAV2_FAILED` 를 돌려주면, 그 노드에서 처음 막혔을 때는 돌아온 자리에서 10초(`block_wait`) 기다린 뒤 같은 길로 다시 갑니다(기록 `BLOCK_WAIT`). 같은 노드에서 또 막히면 그 노드를 60초 피해 다른 길로 돌아갑니다(우회, `ROUTE_RETRY` `detour=1/2`). 우회 길에서 새로 막히면 다시 10초 기다림부터입니다. 우회를 2번(`block_detour_max`) 쓴 뒤 또 막히면 다시 계획하지 않고 그 자리에 서서 관리자 오류 알람 `PATH_BLOCKED`("로봇이 움직이지 못함: 길 막힘 (N초째, 노드 부근)", 이력 `ALERT` `ADMIN_NOTIFIED` 한 번)을 내고, 20초(`block_retry_sec`)마다 횟수를 비우고 처음부터 다시 시도합니다(`BLOCK_RETRY`). 길을 치우면 스스로 출발하고 목적지에 닿으면 알람이 풀립니다(`BLOCK_CLEAR`). 횟수는 임무·목적지 단위로 세며 노드를 지나가도 지우지 않습니다(전에는 노드에 닿을 때마다 0 이 되어 A·B 두 통로가 다 막히면 A 실패 → B 우회 → B 실패 → A 우회를 끝없이 되풀이했음, 2026-12-14 실기기 M0027). 임무는 보류하지 않고 진행 중(`IN_PROGRESS`)으로 두며, 관리자 화면 목록은 "길 막힘", 상세에 "재시도"(`RETRY_TASK`, 기다리지 않고 바로 다시) 버튼이 나옵니다. `CANCEL_TASK` 는 예전과 같고 `REASSIGN` 은 보류 임무만 받습니다. 임무 없는 이동(홈 복귀·`MOVE_TO_VERTEX`)도 같습니다. 다른 실패 이유(`REJECTED`·`FMS_RESTART`·`DOCK_*`·`E_STOP`)와 `PLAN_FAIL` 20초 보류는 그대로입니다. 기다리는 로봇은 공동 계획(ccbs)에서 빼 서 있는 로봇으로 둡니다. 모의·단위 확인, 실기기 확인 필요.
- 관제가 임무 요청(`/fms/submit_task`)을 거절하면(서빙 로봇 제한, 지도 지점 없음 등) 관리자 알람 `TASK_REJECTED` 를 내고 이력에 `TASK_REJECT` 를 남깁니다. 안내는 안내 실패로 테이블을 놓고, 조리는 그 음식을 취소하며, 서빙·회수는 상태를 그대로 두고 30초마다 다시 요청합니다(접수되거나 취소·관리자 해제로 필요 없어지면 알람 해결). 안내 테이블 바꾸기(`SET_GUIDE_TABLE`)는 2026-12-11 작업 지시 48 D(T-114)로 지웠습니다. 응답이 오지 않는 경우는 거절로 보지 않습니다(2026-12-05, T-86).
- 로봇의 상태 보고가 1초(2026-11-24, 이전 2초) 넘게 끊기면 관제는 새 통행 허가를 내지 않고, 로봇은 관제 생존 신호가 1초(`fms_timeout`, 이전 2초) 넘게 끊기면 서며(`WAIT_FMS`, 실기기 확인 필요), 오류를 보고 중인 로봇에는 새 임무를 배정하지 않습니다. 로봇은 위치 추정(TF)이 1초 넘게 갱신되지 않으면 서서 `SENSOR_ERROR`를 보고하고, `pinky_driver`는 `cmd_vel`이 0.3초(`cmd_vel_timeout`, 2026-11-25, 이전 0.5초) 넘게 끊기면 모터를 세웁니다. 주행 중 기본 20초(`no_progress_sec` 초과, 0 이하면 감시 끔) 동안 위치 변화가 3 cm(`no_progress_dist`), 방향 변화가 0.2 rad(`no_progress_yaw`)를 넘지 않으면 로봇은 `NO_PROGRESS`로 경로를 돌려주고, 관제는 진행 중인 임무를 보류(`SUSPENDED`)하고 알람을 냅니다. 임무 없는 이동은 `ROUTE_FAIL`로 기록합니다(허가·관제·위치 추정·손님 대기는 감시하지 않으며 감시 공백이 1초를 넘으면 초기화). Nav2 구동은 오도메트리, 경량 시뮬은 자세를 기준으로 합니다(2026-11-20, T-44: s5에서 막다른 곳 출발 확인, Nav2 실패·무진행 처리는 PC 확인이며 실기기 미확인).
<!-- [수정 2026-11-27] T-65·T-66·T-67: 배터리 기준 표(5 % 보류·홈은 같은 날 철회, 알람만) -->
- 배터리 기준(2026-11-27, T-65·T-66·T-67, 관제 `FleetCore` 생성자 값이며 런치 인자는 없음). 기준은 로봇이 보고한 배터리(%)의 판단값입니다. 2026-12-11(작업 지시 47, T-108)부터 판단값은 최근 60초(`battery_window`) 보고값의 상위 10 %(`battery_quantile` 0.9)라 주행 부하로 잠깐 아래로 튄 값(11-28 실기기 5초에 24 %p)으로는 낮음이 켜지지 않고, 이어서 내려가면 약 54초 뒤 켜집니다. 낮음 해제(와 5 % 기록 다시 남기기)는 판단값이 30 % 이상으로 10초(`battery_resume_hold`) 이어질 때입니다. 원값·판단값·충전·낮음은 실행 폴더 `battery.csv` 에 1초마다 남고 `analyze_run` 이 로봇별로 요약합니다. 관리자 화면 상세 칸은 판단값과 원값을 함께 보여 줍니다. 실기기 확인 필요.
- 원값 튐 거르기와 관제 충전 판단(2026-12-14, 작업 지시 52, T-120, 관제 `FleetCore` 생성자 값이며 런치 인자·로봇 재배포 없음): 받아들인 수준에서 15 %p(`battery_jump_pct`) 넘게 바뀐 원값은 바로 쓰지 않고, 그 근처(±5 %p)가 90초(`battery_jump_hold`) 이어질 때 받아들입니다. 받아들인 뒤 150초 안에 원래 수준으로 돌아오면 튐으로 보고 되돌립니다(실기기에서 케이블을 만질 때 0 % 가 85~135초, 5초 튐 79 → 33 → 79 %). 그래서 원값이 계속 0 % 면 낮음은 약 150초 뒤 켜집니다. 충전은 관제가 판단합니다: 로봇이 자기 홈 노드에 서 있고 원값이 15 %p 넘게 뛰었거나 99 % 이상(5 %p 이상 오름)인 상태가 30초(`charge_confirm_sec`) 이어지면 충전 중(`CHARGE_START`), 충전 중 최고값보다 15 %p 넘게 내려간 상태가 30초 이어지거나 홈을 떠나면 해제(`CHARGE_END`). 꽂아도 값이 오르지 않으면 충전으로 보지 않습니다. 충전 중과 끝난 뒤 120초(`charge_settle_sec`, 처음 60초에서 2026-12-14 사용자 결정으로 바꿈: 12-14 pinky2 실기기에서 뽑은 뒤 60초 시점 42.7 % 가 105초 에 41.7 % 로 계속 내려감)는 판단값을 충전 직전 값으로 고정합니다(관리자 상세 칸 "충전 중 (판단값 N% 고정, 원값 M%)"). 관제가 판단한 충전 중에는 새 임무·홈이 아닌 `MOVE_TO_VERTEX` 를 주지 않습니다(가용 사유 "충전 중"). 로봇이 보고하는 충전(가상 매장 충전대)은 예전처럼 임무를 받습니다. `battery.csv` 에 `accepted`·`charge_judged`·`frozen` 열이 더해졌습니다. 12-14 실기기 기록 재생·관리자 화면으로 확인. 충전 판단은 완료(사용자 결정 2026-12-17, 실기기 확인은 2026-12-14 고정 60초 판의 pinky2 한 대), 원값 튐 거르기의 실기기 동작은 확인 필요.

  | 배터리 | 동작 |
  | --- | --- |
  | 25 % 미만(`min_battery`), 30 % 이상에서 해제(`battery_resume`) | "배터리 낮음" 상태가 켜지고, 30 % 이상으로 보고될 때까지 유지(그 사이 25~30 % 로 올라와도 같게 다룸). 낮음인 동안 새 임무를 배정하지 않음. 진행 중 임무는 끝까지 하고 홈으로 돌아감. 임무 없이 홈 밖에 서 있으면 스스로 홈으로(`RETURN_HOME` `low_battery=..`, 실측 지도·가상 매장. 비상 정지·오프라인·팔 작업 중·보류 임무가 있는 로봇은 제외). `GO_HOME`은 받고, 홈이 아닌 노드로 가는 `MOVE_TO_VERTEX`는 거절(예: "배터리 24% < 25% (30% 이상에서 해제)(홈 H1 복귀 GO_HOME 은 가능)"). `battery_resume`이 25보다 작으면 예전처럼 25 % 에서 바로 풀림. |
  | 20 % 미만 | 관리자 화면 경고 `LOW_BATTERY` 알람(충전 중이 아닐 때, 예전과 같음. 2026-12-14 T-119: 아래 5 % 오류 알람이 뜨는 동안은 숨김) |
  | 5 % 미만(`critical_battery`, 0 이하면 끔) | 관리자 화면 오류 `CRITICAL_BATTERY` 알람(20 % 알람과 같은 조건·같은 표시 방식). 이력에는 `ALERT` `ADMIN_NOTIFIED`(사유 `CRITICAL_BATTERY battery=..`)를 내려갈 때 한 번만 남기고, 5 % 근처에서 오르내려도 다시 남기지 않음. 30 % 이상으로 충전된 뒤 다시 내려가면 또 남김. 임무·주행은 바꾸지 않음(같은 날 넣었던 임무 보류·홈 복귀는 철회, T-66) |

  보고 배터리는 전압 기반이라 주행 부하에서 낮게 읽히고 22~25 % 사이를 오르내릴 수 있어 25 % 에 해제 기준을 둡니다. 실기기 확인 필요. 경량 시뮬 v06 은 홈에서 충전하지 않습니다.
- 착석 확인(2026-12-05, T-102, 편집장 요청): 안내 로봇이 테이블에 도착(GUIDE `ARRIVED`)하면 방문은 `SEATED`(안내 도착)지만 테이블은 `ASSIGNED`(착석 확인 대기)로 남고 주문을 받지 않습니다. 도착 뒤에 받은 자리 점유(`TABLE_OCCUPANCY`) '사람 있음'이 `occupancy_hold_sec`(3초) 넘게 끊김 없이 이어지거나 관리자가 `SEAT_CONFIRM <테이블>`(관리자 화면 "착석 확인")을 보내면 `IN_USE`가 되어 테이블 화면에 메뉴가 열리고, 그 뒤 "주문하기"에서만 COOK 을 요청합니다(확인 전 주문은 `ORDER_REJECT`). 자리 점유 카메라가 없으면 관리자 확인만 됩니다. 앉지 않고 떠난 손님은 관리자 `END_USE`. 실기기 확인 필요.
- 관리자 명령(`/frybot/admin`): `PAUSE`(일시 중단)·`RESUME`, `ESTOP`, `ESTOP ALL`·`RESUME ALL`(2026-12-05 T-84: 로봇 전원 정지 + 진행 중 조리 팔 작업 취소·조리 보류. 관리자 화면 머리줄 버튼. T-97: `RESUME ALL`은 조리를 자동으로 재개하지 않음. 보류된 조리는 팔·웍·받는 곳 칸을 잡은 채 `SUSPENDED`(`E_STOP`)로 남고, 사람이 팔 자세·주걱·접시를 확인한 뒤 `RETRY_TASK`(멈춘 공정부터, 정지 중 성공한 공정은 건너뜀) 또는 `CANCEL_TASK`. 정지 결과가 오기 전(최대 10초)의 `RETRY_TASK`는 거절. 절차는 docs/COMMANDS.md. T-96: `RESUME ALL`은 그 `ESTOP ALL`이 새로 세운 로봇과 그때 보류한 임무만 되돌리고, 그 전부터 개별 정지·일시 중단이던 로봇, 정지 중 개별 `ESTOP`한 로봇, 다른 사유 보류 임무는 그대로 두고 응답·관리자 화면에 남은 것을 보여 줌. 전체 정지 중 개별 `RESUME`·`RETRY_TASK`는 거절, `CANCEL_TASK`·`ESTOP`은 받음. 2026-12-11 작업 지시 48: 정지로 취소한 서빙 팔 작업은 그 결과가 온 뒤(최대 10초) 재개(T-112, 응답 "팔 정지 결과 대기"), 정지가 풀린 뒤에도 로봇이 같은 목적지로 `E_STOP` 결과를 20초 넘게 돌려주면 다시 계획하지 않고 임무 보류·알람 `ESTOP_STUCK`(T-111). 실기기 확인 필요), `RETRY_TASK`·`REASSIGN`·`CANCEL_TASK`, `ARM_RECOVER`(`cook_arm_a`·`cook_arm_b`·`ALL`, 2026-12-05 작업 지시 35: 조리 팔을 지금 자세에서 기본 자세로 속도 20 곧게 되돌림, 오른팔은 그리퍼를 먼저 엶. 팔이 작업 중·그 팔의 조리가 진행 중·전체 정지 중이면 거절, `ALL`은 오른팔 다음 웍 팔, 보류된 조리는 그대로 보류. 관리자 화면 조리 팔 상세의 "대기 자세로" 버튼. 두 팔·웍 간섭 검사 없음, 실기기 확인 필요. 2026-12-11 작업 지시 47: 다른 팔이 작업 중이면 거절 "다른 팔 작업이 끝난 뒤 다시"(C-6), 볶음밥 도구 동작(`COOK_FRIED_RICE`)의 `RETRY_TASK`는 두 팔 관절값(`/cook_arm_a·b/joint_states`, 3초 안)이 `cook_arm_poses.yaml`의 대기 자세(base)에서 3도 미만일 때만 받고 아니면 "먼저 '대기 자세로'(ARM_RECOVER)를 누르세요."로 거절(C-1, 재시도는 처음 자세부터), Master는 작업 중인 팔에 새 바깥 작업이 오면 거절(C-5), 오른팔만 쓰는 공정(튀김)을 두 팔 공정(볶음밥)보다 먼저 잡되 두 팔 공정이 120초 넘게 기다리면 그쪽 먼저(C-9)), `GO_HOME`, `MOVE_TO_VERTEX`, `SET_SCHEDULER`·`SET_PLANNER`, `SET_STANDBY`(`on`·`off`), `SET_TABLE`(`AVAILABLE`·`CLOSED`), `END_USE`, `SEAT_CONFIRM`(착석 확인, T-102).
- 사고 처리(2026-12-17, T-139, **I/F 승인 전**, 실기기 확인 필요): 관리자 화면의 "사고"(`INCIDENT`, 대상 로봇)는 로봇을 세우고 임무를 `SUSPENDED`(`INCIDENT`)로 두며, 사고 노드와 거기에 닿는 통로를 다른 로봇의 길에서 뺍니다. "사고 종료"(`INCIDENT_END`, 값은 `{"by": 처리자, "memo": 메모}` JSON, 둘 다 필수) 전에는 `RESUME`·`RESUME ALL`·`RETRY_TASK`·`REASSIGN`·`GO_HOME`·`MOVE_TO_VERTEX`로 움직이지 않고, 관제를 다시 켜도 잠금이 남습니다(`incident_file`, 실기기 기본 `runs/incidents.json`). 음식을 싣고 있던 서빙은 종료할 때 취소되고 재조리는 자동으로 하지 않습니다. 길이 없는 로봇은 안전한 노드에서 기다리고 `INCIDENT_ZONE_WAIT` 알람이 뜹니다. 코드는 `frybot_control/incident.py`이고 버튼이 아닌 곳에서는 `IncidentManager.start(로봇, source=, detail=)`로 시작합니다. 화면 상태는 `/fms/state`의 `incident`.
- 자동 충돌 감지(2026-12-17, T-140, **I/F 승인 전**, 실기기 확인 필요): `collision:=stop`이면 강한 IMU 충격(11 m/s² 이상, 5~11은 기록만)이나 넘어짐(45도, 0.5초)에 로봇이 관제를 기다리지 않고 서고(T-149, 작업 지시 85), 라이다에 5 cm 안 물체가 있으면 `RobotStatus.state` `COLLISION:...`으로 자동 사고, 없으면 `COLLISION_CHECK:...`으로 "충돌 확인 필요" 알람을 띄웁니다. 관리자는 "사고"(`INCIDENT`)나 "이상 없음"(`INCIDENT_CLEAR`, 임무를 이어 감)을 고릅니다. 기본 `log`는 로봇 로그에 `충돌 판정`만 남기고 서지 않습니다. 코드는 `frybot_mobile/collision.py`, `frybot_control/incident.py`.
- 재출발 음성(2026-12-17, T-139): `RESUME`·`RESUME ALL`·사고 종료로 로봇이 다시 움직일 때 "다시 움직입니다."(`restart_move`)를 먼저 냅니다. `voice_player`가 재생을 시작하면 `/voice_started`(`std_msgs/String`, I/F 승인 전)를 내고 관제가 출발시킵니다. 2초 안에 확인되지 않으면 그대로 출발하고 기록합니다(`restart_voice_sec`, 런치가 `voice:=true`일 때 2.0). 짧은 통신 끊김 뒤 스스로 이어 갈 때는 내지 않습니다.
- 음성 안내(2026-12-09, 팀 저장소 `Pjt_1_20261209` PR #20·#21, hwangdongwuk): `frybot_voice`의 `voice_player`가 `/voice_event`(`std_msgs/String`)로 받은 안내 이름(`welcome`, `guide_follow`, `guide_arrive`, `order_received`, `serve_arrive`, `serve_take`, `error_stop` 등 `audio/phrases.tsv`의 18개)의 MP3 를 `pw-play`/`paplay`로 재생하고, `pinky_interfaces`가 있으면 `set_emotion`(상대 이름)을 부릅니다(로봇 이름이 없고 표정이 정해진 안내이며, 같은 네임스페이스에 `emotion_server`가 있을 때만. 2026-12-16부터 런치는 이 서버를 띄우지 않음). 목록에 없는 문장은 TTS(edge-tts, 없으면 gTTS, 인터넷·`~/addinedu/tools/tts_venv` 필요)로 읽습니다. 소리는 `voice_player`를 띄운 기기에서 납니다. 관제의 단계별 안내는 런치에서 기본으로 켜집니다(아래 2026-12-15 항목). 선택 노드: `arrival_monitor`(`monitor_demo_waypoints:=true`, `config/waypoints.yaml`의 지도 좌표 25 cm 안에 들어가면 안내), `server_bridge`(`/voice_command` JSON → FastAPI `POST /voice/command` → 결과 문장을 `/voice_event`로). 경량 시뮬 demo 로 기존 흐름에 영향 없음을 확인, 스피커 재생·LCD 표정은 실기기 확인(2026-12-16, 사용자).
- 단계별 안내·LCD 표정·LED(2026-12-15 작업 지시 59, 실기기 확인 2026-12-16): `real.launch.py`·`sim.launch.py`의 `voice`가 `true`(기본, 끄기 `voice:=false`)면 `central_control`이 접수(`welcome`), 안내 시작·도착, 주문 접수, 조리 시작·완료, 서빙 출발·전달, 식기 회수, 임무 끝(`go_home`), 보류(`error_stop`), 배터리 낮음 복귀(`battery_low`, 실측 지도)를 `/voice_event`로 내고, 이 PC의 `voice_player`가 소리를 냅니다. 대응표는 `frybot_control/voice_events.py`. 같은 로봇의 같은 안내가 5초 안에 이어지면 한 번만 냅니다. 실기기는 원격 기동한 로봇에 `expression:=true`도 넘겨, 로봇의 `robot_expression`(`frybot_voice`)이 자기 이름의 안내만 받아 LCD 를 직접 그리고 `/<로봇>/set_led`를 부릅니다. LCD·색 표는 `frybot_voice/expressions.py` 하나입니다. LED 색은 최소 3초 유지하고(오류는 바로), 서버나 패키지가 없으면 경고만 남깁니다. `voice.launch.py`를 함께 띄우면 소리가 두 번 납니다
- LCD 는 필요할 때만(2026-12-16 작업 지시 63, T-126, 실기기 확인 2026-12-16): 평소 꺼 두고(화면 지움, 백라이트 0) 안내 시작(`guide_follow`)에 happy 1회(약 3.4초) 뒤 "저를 따라와주세요!" 고정, 손님을 만난 뒤 자리 도착 전에 보류된 안내 임무의 재개(`guide_resume`, 소리 없음)에 문구만, 자리 도착(`guide_arrive`)에 "좋은 시간 보내세요!" 2초 뒤 꺼짐(작업 지시 66), 서빙 완료(`serve_arrive`)에 happy 1회 뒤 꺼짐, 표의 나머지 안내에는 꺼집니다(자기 `robot_id`가 든 안내만). 손님을 기다리며 멈췄다 다시 가는 동안(PAUSED_GUEST)에는 새 안내 없이 문구가 남습니다. 재생 중에 온 안내는 재생 뒤 마지막 것만 적용하고 `error_stop`만 바로 끕니다. LCD 를 못 쓰면 경고 한 번만 남기고 LED 는 계속 동작합니다. 그림은 `frybot_voice/lcd/`(`make_images.py`로 만듦)
- 안내 화면 동안 서 있기(2026-12-16 작업 지시 66, 실기기 확인 2026-12-16): 입구에서는 도착 → 필요하면 손님 쪽으로 회전(아래 줄) → `AT_START`, 자리에서는 도착 → `ARRIVED` 순서로 관제가 이벤트(화면·음성·방문 상태)를 낸 뒤 `guide_start_hold`(4.5초. 2026-12-21 작업 지시 93에서 3.5 → 4.5)·`guide_arrive_hold`(2.0초)를 세고 다음 단계로 넘어갑니다(입구는 자리까지 경로 계획, 자리는 임무 `DONE`과 복귀·다음 임무). 0 이면 그 단계를 건너뜁니다. `FleetCore` 기본값은 0(오프라인 도구는 예전과 같음)이고 `task_manager`와 두 런치 기본이 4.5·2.0 입니다
- 입구에서 손님 쪽으로 돌기(2026-12-21 작업 지시 93, T-152, 실기기 확인 필요): 지도의 `stations.greet_yaw_deg`(v08: -90)가 있으면, 안내 로봇이 입구(`ENTRANCE`)에 도착해 그 방향에서 `greet_turn_tol_deg`(25도) 넘게 벗어났을 때 제자리에서 돈 뒤 `AT_START`를 냅니다. 관제가 입구 한 노드짜리 `GUIDE` 경로를 보내고 로봇이 돕니다(8초 안에 못 돌면 경고 뒤 인사). 예전 판 로봇은 돌지 않고 바로 인사합니다
  - 입구 허가를 줄 때 바로 이어진 자리(v08: C3·B4, H1 은 뺌)를 함께 잡고 입구를 떠날 때까지 다른 로봇에 허가를 내지 않습니다. 옆 자리가 `greet_wait_sec`(10초) 넘게 차 있거나 막은 로봇도 입구로 들어오려고 서로 기다리는 때는 잡지 않고 들어가 돌지 않고 인사합니다. 기록은 events.csv 의 `GREET_HOLD`·`GREET_TURN`
  - 관제의 대기와 로봇의 화면은 서로 확인하지 않습니다. 로봇은 안내를 받은 때부터 자기 타이머로 보이므로 화면이 끝나는 때와 출발이 조금 어긋날 수 있습니다
  - 보류(`PAUSE`·`ESTOP` 등) 동안은 남은 시간이 줄지 않고, 정지를 풀고 재개하면 이어서 셉니다. 끊김은 상태 보고가 1초 넘게 없어 오프라인으로 판정된 때부터 멈추고, 보류 전에 다시 연결되면 저절로 이어집니다. 오프라인이 10초 넘으면 `OFFLINE` 보류가 되어 `RETRY_TASK`나 `RESUME`이 필요합니다
  - 자리 도착 전: `REASSIGN`하면 대기열로 돌아가 입구부터 다시 하고 대기도 처음부터 셉니다. 취소하면 방문을 취소하고 테이블을 비웁니다
  - 자리 도착 뒤: 보류·취소돼도 방문은 `SEATED`, 테이블은 그대로(착석 확인 전이면 `ASSIGNED`)입니다. `REASSIGN`은 거절하고 `RETRY_TASK`·`CANCEL_TASK`는 예전 조건대로 받습니다
  - 다른 로봇의 계획은 서 있는 로봇의 점유 시간에 남은 대기를 넣고, RMF 배정기는 진행 중인 임무와 대기 임무의 정차 시간에 더합니다(계산만 시험, 실제 RMF 실행은 하지 않음)
- 옆 홈에 로봇이 있을 때(2026-12-21 작업 지시 94, T-153, 실기기 확인 필요): 홈 앞 자리에서 홈을 등지고 돌면 주차한 로봇에 트레이가 닿습니다. 그래서 옆 홈이 차 있고, 갈 곳이 홈의 반대쪽이고, 그쪽으로 돌아야 할 때만 관제가 다음 자리까지 `YIELD` 경로로 후진시키고 거기서 돌게 합니다(v08 의 예: B5 → B4, A5 → A4). 다 돌 때까지 떠나온 자리와 C3 은 다른 로봇에 주지 않습니다. 비켜 서기 횟수에는 넣지 않고, 기록은 events.csv 의 `BACK_HOLD`(`WAIT`·`ASK`·`BACK`·`RELEASE`)
  - 이 후진 구간에서 뒤가 막히면 로봇은 돌지 않고 `YIELD_BLOCKED`로 서 있다가 30초(`person_stop_limit` 기본값)를 넘으면 `NAV2_FAILED`로 경로를 돌려줍니다
  - 홈 쪽으로 맞추는 회전이 필요한데 C3 이 차 있으면 기다립니다. C3 의 로봇이 가만히 서 있고 등이 이쪽이 아니면 그 로봇을 움직이지 않게 하고 나갑니다. C3 의 로봇이 스스로 비킬 수 없으면(비상 정지·끊김·보류) 계속 기다리므로 사람이 풀어야 합니다
  - 로봇 세 대가 같은 판이어야 합니다. 예전 판은 뒤가 6초 막히면 그 자리에서 돕니다
- 주문 중복 방지(2026-12-09, 같은 PR): `PlaceOrder`에 `visit_id`·`request_key`·`session`, 응답에 `replayed`를 더함. 같은 방문의 같은 `request_key`는 처음 결과를 다시 돌려주고(`replayed=true`, COOK 을 다시 요청하지 않음), 내용이 다르면 거절, `visit_id`가 그 테이블의 현재 방문과 다르면 거절. `session`은 `central_control`이 기동마다 만드는 값(`/frybot/order_state`의 `order_id=0`으로 조회)이고, `session`이나 `request_key`를 보냈는데 `session`이 지금 값과 다르면 거절(관제 재시작 뒤 재전송 방지). 두 값을 모두 비우면 예전과 같음(테이블 화면). 2026-12-09 경량 시뮬(`archive/sim_runs_2026-12-09/20261209_91_api_check_sim`)에서 HTTP `POST /api/orders`로 확인: 같은 키 재전송은 같은 주문 번호(ORDER 기록 1건), 내용이 다른 같은 키·다른 `session`·다른 `visit_id`·`session` 없는 키는 거절. FastAPI(backend)를 거친 경로와 실기기는 확인 필요.

## 인터페이스

아래는 빠른 개요입니다. 노드·실행 위치와 타입별 전체 연결을 정리한 [상세 인터페이스 문서](../../docs/2026-11-23_INTERFACES_OLD.md)와 [PDF](../../docs/2026-11-23_INTERFACES_OLD.pdf)는 2026-11-23 코드 기준의 구버전입니다(2026-11-27에 파일 이름을 바꿈). 최종 기준은 Confluence I/F v0.3 최종 판입니다.

원본은 `frybot_interfaces/`의 `msg/`, `srv/`, `action/`입니다. `{pinky}`는 `pinky1..N`, `{arm}`은 `cook_arm_a`, `cook_arm_b`.

관제 PC 안의 서비스·토픽 이름은 Confluence I/F v0.3 최종 판(I/F 목록과 개별 정의서)을 따릅니다(2026-11-26. 2026-11-25에 통합 I/F 정의서 v0.2 이름(`/frybot/central/…`, `/frybot/tasks/…`)으로 바꿨다가 최종 판 이름으로 되돌림, 필드·HTTP 경로는 그대로). 2026-11-25~26 사이의 실행 기록에는 v0.2 이름이 남아 있습니다. PDF는 다시 만들지 않았습니다(이름은 v0.3 과 같음).

### 토픽

| 이름 | 타입 | QoS | 방향 |
| --- | --- | --- | --- |
| `/fms/traffic_grant` | `TrafficGrant` | EVENT | task_manager → AMR (0.5초마다 재발행) |
| `/fms/heartbeat` | `FleetHeartbeat` | DEFAULT 10 | task_manager → AMR (5 Hz, 비상 정지 목록 포함) |
| `/fms/task_events` | `TaskEvent` | EVENT | task_manager → central_control |
| `/frybot/event_log` | `std_msgs/String` | EVENT | task_manager → central_control (실행 로그용) |
| `/fms/state` | `std_msgs/String` (JSON) | DEFAULT 10 | task_manager → web_service |
| `/frybot/state` | `std_msgs/String` (JSON) | DEFAULT 10 | central_control → web_service |
| `/ai/results` | `std_msgs/String` (JSON) | DEFAULT 50 | central_control → task_manager |
| `/fleet/robot_status` | `RobotStatus` | DEFAULT 50 | AMR → task_manager (10 Hz) |
| `/fleet/arm_status` | `ArmStatus` | DEFAULT 20 | 조리 팔 A·B, AMR 서빙 팔 → task_manager (2 Hz, 상태·오류 보고) |
| `/{pinky}/serving_arm/status` | `ArmStatus` | DEFAULT 10 | 서빙 팔 구동부(`serving_arm_driver`·대역 `serving_arm_sim`) → `mobile_controller` (2 Hz, 2026-12-11 작업 지시 47 D). `mobile_controller`가 이 값을 `/fleet/arm_status`로 넘기고, 받은 적 없으면 OFFLINE(연결 안 됨), 3초 넘게 끊기면 OFFLINE(연결 두절, `COMMUNICATION_ERROR`). OFFLINE이면 팔 작업(접기 포함)을 바로 `ARM_OFFLINE`으로 돌려주고, 관제는 기본으로 이를 대기(온라인)로 보고 SERVE·COLLECT도 줌(2026-12-21, T-154). `serving_arm_always_online:=false`면 그 로봇에 SERVE·COLLECT를 주지 않음(안내·이동은 됨). 재배포 전 로봇은 예전처럼 추정 보고. 실기기 확인 필요 |
| `/frybot/guest_track` | `GuestTrack` | DEFAULT 10 | central_control → AMR (안내 중인 손님의 동행 상태, AI 서버 결과. `person_stop:=true`면 안내 중이 아닐 때도 `visit_id` 0으로 냄) |
| `/voice_event` | `std_msgs/String` | DEFAULT 10 | central_control(`voice:=true`) → `voice_player`(PC), `robot_expression`(로봇). JSON `{"event": 안내 이름, "robot_id": 로봇(빈 값 = 매장 공통), "speak": 소리 여부}`. `arrival_monitor`·`server_bridge`·손으로 내는 안내 이름 또는 문장만 든 형식도 받음(표정은 로봇 이름이 있는 JSON 만, 2026-12-15) |
| `/<로봇>/set_led` | `pinky_interfaces/srv/SetLed` | 서비스 | `robot_expression` → `led_server`(로봇, `expression:=true`). `robot_expression`은 2026-12-16부터 `set_emotion`을 부르지 않고 LCD 를 직접 그림(작업 지시 63). `voice_player`의 호출은 남아 있음(위 음성 안내 항목) |
| `/{pinky}/cmd_vel` | `geometry_msgs/Twist` | DEFAULT 10 | Nav2·mobile_controller → pinky_driver |
| `/{pinky}/drive_ok` | `std_msgs/Bool` | 깊이 1 | mobile_controller → pinky_driver (10 Hz). 마지막 관제 신호가 1초(`fms_timeout`) 안이고 비상 정지가 아니며, 주행 중이면 주행 반복문이 2초 안에 돌았을 때 true(쉬는 중에도 true). 우리 `pinky_driver`는 false 를 받으면 바로, 마지막 true 뒤 0.8초(`drive_ok_timeout`) 동안 못 받으면, 처음 true 를 받기 전에도 바퀴를 막고 속도 명령을 버림. `drivers:=pinky_pro`·`false`에는 없음(2026-12-17, T-134, 실기기 확인 필요) |
| `/{pinky}/odom` | `nav_msgs/Odometry` | DEFAULT 10 | pinky_driver → Nav2 |
| `/{pinky}/scan` | `sensor_msgs/LaserScan` | SENSOR | 라이다 → Nav2, mobile_controller |
| `/{pinky}/battery/percent` | `std_msgs/Float32` | DEFAULT 10 | pinky_battery → mobile_controller |
| `/{pinky}/imu_raw` | `sensor_msgs/Imu` | DEFAULT 10 | pinky_imu → mobile_controller(충돌 감지, 2026-12-17 T-140)·기록용. 발행 30 Hz(충돌 감지를 켜면 읽기는 100 Hz), `frame_id` `imu_link`, 가속도 m/s²(중력 포함)·각속도 rad/s·자세. 주행·위치 추정에는 쓰지 않음(2026-12-15 작업 지시 60, 실기기 확인 필요). 자력계는 쓰지 않음(사용자 결정 2026-12-15, 실내·모터 근처에서 값이 자리마다 달라짐) |
| `/{pinky}/speed_limit` | `nav2_msgs/SpeedLimit` | DEFAULT 10 | mobile_controller → Nav2 (손님 안내 속도 제한) |
| `/{pinky}/controller_selector` | `std_msgs/String` | LATCHED | mobile_controller → Nav2 (구간에 쓸 제어기: `FollowPath` / `FollowPathReverse`) |
| `/{pinky}/dock_target`, `/{pinky}/detected_dock_pose` | `std_msgs/Int32`, `geometry_msgs/PoseStamped` | DEFAULT 5 | mobile_controller ↔ aruco_dock_detector |
| `/{pinky}/dock/cmd`, `/{pinky}/dock/state` | `std_msgs/String` | DEFAULT 10 | mobile_controller ↔ 마커 도킹 프로그램(`tools/marker_dock/aruco_dock_counter.py`, `ROBOT_ID=<로봇>`). `dock <마커>`·`stop` / `SEARCH`…`DONE`·`FAIL`. 2026-12-16 전에는 전역 `/dock/cmd`·`/dock/state`(T-127). 도킹 중 관제 신호나 위치가 1초 넘게 끊기면 `stop`을 0.5초마다 보내고, 돌아오면 `dock`을 다시 보냄. 벽에 붙는 중이었으면 `MARKER_DOCK_FAILED`(2026-12-17, T-131, 실기기 확인 필요). 충전소(H1~H3)는 이 프로그램으로만 들어가므로 꺼져 있으면 홈 앞에서 멈춤(T-133). 경량 시뮬은 `sim_backend`가 대역을 맡음 |

시뮬에서만 쓰는 토픽: `/sim/world_state`(매장·손님 → web_service, AMR), `/sim/customer_cmd`(손님 시뮬레이터 → 매장), `/map`과 `/frybot/markers_static`(LATCHED), `/frybot/markers`(매장 → RViz), `/gz/model_poses`(Gazebo → AMR).

### 액션

| 이름 | 타입 | 방향 |
| --- | --- | --- |
| `/{pinky}/navigate_route` | `NavigateRoute` (mode = NORMAL / GUIDE / YIELD) | task_manager → AMR |
| `/{pinky}/arm_job` | `ArmJob` | task_manager → AMR (서빙 팔) |
| `/{pinky}/serving_arm/arm_job` | `ArmJob` | 서빙 팔 실물 구동부(`serving_arm_driver`, 팔의 Pi)가 받음. `mobile_controller`가 `serving_arm:=real`일 때 `/{pinky}/arm_job`을 넘김(피드백·결과·취소 그대로, 비상 정지 시 취소, 2026-11-20). 2026-12-01부터 `mobile_controller`는 늘 넘기고, `serving_arm`을 비우면 대역 노드 `serving_arm_sim`이 받음(받는 쪽을 런치가 고름, Pinky Pro 구조) |
| `/frybot_arm/arm_job` | `ArmJob` | task_manager → master_controller |
| `/{arm}/arm_job` | `ArmJob` | master_controller → arm_controller (`arm_id`로 나눔) |
| `/{pinky}/navigate_to_pose` | `nav2_msgs/NavigateToPose` | Pinky 안 (mobile_controller → Nav2) |
| `/{pinky}/dock_robot` | `nav2_msgs/DockRobot` | Pinky 안 (mobile_controller → Nav2 docking_server) |

### 서비스

| 이름 | 타입 | 방향 |
| --- | --- | --- |
| `/frybot/check_in` | `CheckIn` | web_service → central_control |
| `/frybot/place_order` | `PlaceOrder` | web_service → central_control |
| `/frybot/order_state` | `GetOrderState` | web_service → central_control (주문 번호 → 방문·상태, `order_id=0`이면 세션만. 2026-12-09) |
| `/frybot/end_use` | `EndUse` | web_service → central_control |
| `/frybot/admin` | `AdminCommand` | web_service → central_control |
| `/fms/submit_task` | `SubmitTask` | central_control → task_manager |
| `/fms/command` | `FleetCommand` | central_control → task_manager |
| `/frybot/spot_check` | `SpotCheck` | AMR(auto_localize) → ceiling_locator(관제 PC). 기동 때 위치 추정이 모호하면 후보 자리를 천장 카메라로 확인(2026-11-23, T-55) |

### QoS

| 이름 | 신뢰성 | 지속성 | 깊이 |
| --- | --- | --- | --- |
| EVENT (코드의 `QOS`) | reliable | volatile | 100 |
| DEFAULT n | reliable | volatile | n |
| SENSOR (`qos_profile_sensor_data`) | best_effort | volatile | 5 |
| LATCHED | reliable | transient_local | 1 |

### ROS 밖

| 구간 | 방식 | 내용 |
| --- | --- | --- |
| 브라우저 ↔ web_service | HTTP :8080 | `GET /api/state, /api/layout, /api/maps, /api/map, /api/events`(`prefix`, `skip`, `since`, `until`, `result`, `limit`), `GET /api/order-state`(`order_id`, 2026-12-09), `POST /api/visits, /api/orders`(선택 `visit_id`·`request_key`·`session`, 2026-12-09), `/api/end_use, /api/admin/operations` |
| Camera Streamer → AI 서버 | UDP :9100 | 영상 대신 작은 JSON 프레임 (대역) |
| central_control → AI 서버(`guest_tracker`) | HTTP :8095 | `POST /guides` 안내 중인 (로봇 → 방문) 목록, 손님 고정용(2026-11-24) |
| Pinky 카메라 → AI 서버(`guest_tracker`) | TCP :8554 | `rpicam-vid` MJPEG 640×480 15 fps·품질 70 (`frybot_mobile/launch/camera_streamer.launch.py`). AI 서버가 로봇에 직접 붙음, 한 번에 하나만(2026-11-24) |
| AI 서버 → central_control | HTTP :8100 | `POST /ai/result` (`kind`: `DONENESS`, `GUEST_TRACK`, `TABLE_OCCUPANCY`(2026-12-02, `table_id`·`seats`·`occupied_seats`. 시뮬 대역 `ai_server`가 1초마다 보냄(2026-12-05). 실물 보내는 쪽은 2026-12-10(작업 지시 43)부터 `frybot_ai` `occupancy_lab_sender`(팀 `tools/occupancy_lab` 판정 `GET :5174/api/monitor`를 테이블별로 1초마다 옮김, 판정 없는 의자가 있는 테이블은 보내지 않음. 이전 `occupancy_cam`은 삭제. 2026-12-15(작업 지시 55)부터 `occupancy_source:=oneview`면 OneView 융합 판정(C920 + 천장 카메라) `GET :5185/poses`를 대신 읽음. 실기기 확인 필요). `SEAT_QR`(의자 QR)은 2026-12-05에 지움: 이용 종료 판정도 `TABLE_OCCUPANCY`로 함) |
| 손님 시뮬레이터 | HTTP :8090 | 가상 매장 시험용 UI |

영상은 ROS로 보내지 않습니다.

- 손님 추적(2026-11-24): `guest_tracker`는 사람(COCO person) 중 상자가 가장 큰 사람을 손님으로 보고, 상자 높이로 거리를 추정해 `GUEST_TRACK`(`robot_id`, `visible`, `distance`)을 로봇마다 5 Hz로 보냅니다. `visit_id`는 보내지 않고 `central_control`이 그 로봇이 맡은 안내 방문(ASSIGNED·GUIDING)으로 채우며, 그런 방문이 없으면 `/frybot/guest_track`을 내지 않습니다(`person_stop:=true`일 때만 `visit_id` 0으로 냄, 아래 항목). 안내 시작(`AT_START`)부터 자리 안내 완료(`ARRIVED`)까지는 `central_control`이 안내 중인 (로봇 → 방문) 목록을 AI 서버(`POST :8095/guides`, 1초마다)로 보내고, AI 서버는 안내 시작 때 가장 앞 사람의 추적 번호로 손님을 고정해 다른 사람이 끼어들어도 그 사람만 봅니다. 2026-12-23부터(작업 지시 97, T-156) 고정 직후 10장으로 손님의 기준 색을 만들고 그 뒤로는 색으로 손님을 골라, 로봇이 돌아 추적 번호가 바뀌어도 다시 잡습니다(`guest_sim` 기본 0.5, 0이면 끔. 손님과 같은 색의 사람·인형은 구분 못 함). 로봇은 안내 중 45도 이상 도는 구간에서 다음 노드까지 손님 확인을 미루고, `guest_track_stale` 기본은 3.0초입니다(이전 1.5). pinky1·2·3 공통(카메라 목록은 로봇 등록부, 회전은 `camera_rotate`). 거리는 상자 높이로 추정하며 보정 전 값입니다(인형 키 0.17 m, 화각 53.5°)([시험 기획](../../docs/2026-11-24_GUEST_TRACK_YOLO_PLAN.md), 실기기 안내 주행 확인 필요).
- 사람 감속·정지(2026-12-17, T-137, **기본 꺼짐** `person_stop:=false`, 실기기 확인 필요): 켜면 안내가 아닌 임무(서빙·회수·홈 복귀·이동)로 전진할 때, 카메라에 사람이 보이고 앞 라이다에 무엇이 앞끝 30 cm 안이면 0.04 m/s로 줄이고 10 cm 안이면 섭니다(상태 `FRONT_BLOCKED`). 사람이 1초 넘게 안 보이거나 13 cm 넘게 트이면 감속 속도로 다시 가고, 35 cm 넘게 트이거나 사람이 없으면 원래 속도로 돌아갑니다. 거리는 카메라가 아니라 라이다로 잽니다. 10초 넘게 서면 관리자 알람, 30초 넘으면 `NAV2_FAILED`로 경로를 돌려줍니다(관제가 10초 기다림 → 같은 길 → 우회). 앞 10 cm 안의 라이다 점이 **모두** 다른 로봇의 몸체나 지도 벽 자리와 3 cm 안에서 맞으면 서지 않고 감속만 합니다(작업 지시 81). 하나라도 안 맞으면 섭니다. 다른 로봇의 위치는 `/fms/state`의 `pose_ok`·`pose_age`로 확인하고, 1초 넘게 오래됐거나 위치를 모르거나 사고로 잠긴 로봇, 내 위치를 모를 때, 지도를 못 읽을 때는 사람으로 봅니다. 안내(손님을 데리러 가는 길 포함), 마커 도킹, 홈에서 나오기, 비켜 서기, 제자리 회전 중에는 새로 서지 않습니다. 추적 값이 끊기면 이 기능만 쉬고 Nav2 장애물 정지는 그대로입니다. 파라미터(`mobile_controller`): `person_slow_dist`·`person_stop_dist`·`person_go_dist`·`person_clear_dist`(0.30·0.10·0.13·0.35 m), `person_speed` 0.04, `person_lost_sec` 1, `person_stop_limit` 30, `known_tol` 0.03 m, `known_max_age` 1초.

## 빠른 시작

```bash
cd ~/frybot_ws && colcon build --symlink-install --packages-up-to frybot_bringup && source install/setup.bash
ros2 launch frybot_bringup sim.launch.py            # 경량 시뮬 + RViz (가상 매장 도면)
ros2 run frybot_sim scenario --scenario demo        # 다른 터미널: 자동 시나리오 (demo | normal | rush | single)
./scripts/stop_all.sh                               # 이 셸과 같은 도메인의 FryBot 런치 종료 (2026-12-01 F6, run_id 를 주면 그 실행만)
```

`colcon build`만 실행하면 외부 저장소(`mycobot_ros2`)에서 실패하므로 `--packages-up-to frybot_bringup`을 붙입니다.

| 화면 | 주소 |
| --- | --- |
| 관리자 (통합 관제 · 테이블/주문 · 알람/이력 · 설정) | http://localhost:8080/admin |
| 입구 접수 키오스크 / 테이블 주문 | http://localhost:8080/reception , http://localhost:8080/table?id=1 |
| 손님 시뮬레이터 (아키텍처 밖 시험용 UI, 가상 매장에서만) | http://localhost:8090 |

상황별 명령은 [docs/COMMANDS.md](../../docs/COMMANDS.md)에 모아 두었습니다.

## 실행 방식

| 방식 | 명령 | 로봇 주행 | 쓰는 곳 |
| --- | --- | --- | --- |
| 경량 시뮬, 가상 매장 | `ros2 launch frybot_bringup sim.launch.py` | 자세를 직접 움직임 | 접수부터 서빙·회수까지 전체 흐름 |
| 경량 시뮬, 실측 지도 | `ros2 launch frybot_bringup sim.launch.py map_id:=test_map_v001` | 자세를 직접 움직임 | 실측 지도의 노드 간 이동, 양보 확인 |
| 경량 시뮬, 실측 지도 + 매장 (2026-12-01) | `ros2 launch frybot_bringup sim.launch.py map_id:=test_map_v06b` | 자세를 직접 움직임 | 실기기와 같은 지도에서 접수부터 서빙·회수까지 전체 흐름(지도에 `store` 키가 있을 때) |
| Gazebo + Nav2 | `ros2 launch frybot_bringup gazebo.launch.py` | 로봇마다 Nav2, costmap 주행 | 주행 검증 (가상 매장 전용) |
| 실기기 | `ros2 launch frybot_bringup real.launch.py map_id:=test_map_v001` | 실제 Pinky의 Nav2 + AMCL | 실측 지도의 노드 간 이동 |
| 오프라인 비교 | `ros2 run frybot_control fleet_bench --scenario rush` | ROS 없이 계산만 | 알고리즘 조합 비교 |

- 경량 시뮬은 Nav2·라이다·AMCL을 거치지 않아 소요 시간이 실기기와 다릅니다(T-23).
- 실측 지도로 띄우면 가상 매장용 노드(매장·손님, 손님 시뮬레이터, 조리 팔, AI 서버)는 뜨지 않습니다. 단, 지도의 `roadmap.json`에 `store` 키가 있으면(지금은 `test_map_v06b`) 경량 시뮬이 이 노드들을 함께 띄우고 접수·주문·조리를 켭니다(2026-12-01, `store:=false`로 끔). 실기기 런치(`real.launch.py`)는 기본으로 이 값을 넘기지 않아 실측 지도에서 접수·주문·조리를 그대로 거절합니다. `real.launch.py store:=true`(2026-12-01, 작업 지시 21)를 주면 실기기에서도 접수·주문·조리를 켭니다(대역 노드와 손님 시뮬레이터는 띄우지 않고, 조리는 `cooking` 경로, 실기기 확인 필요).
- 시뮬은 기본으로 전용 도메인 74에서 돌아(`net:=sim`) 켜져 있는 Pinky(도메인 73)와 서로 보이지 않습니다. 시뮬에 `ros2` 명령을 쓰는 터미널에서는 `export ROS_DOMAIN_ID=74`를 먼저 실행합니다. 같은 PC에서 시뮬과 실기기를 함께 띄우지 않습니다.

### 런치 인자

| 인자 | 기본값 | 내용 |
| --- | --- | --- |
| `map_id` | `proto` (시뮬) | 지도 이름. `maps/`의 폴더 이름. 시뮬은 비워 두면 환경 변수 `FRYBOT_MAP_ID`, 그것도 없으면 `proto`. 실기기는 필수 |
| `robots` | `3` (시뮬) | AMR 대수. 이름은 `pinky1..N`. 실기기의 `robots:=2`는 등록부에서 켜진 로봇의 앞 2대(2026-12-24부터 pinky2·pinky3, pinky1은 `enabled: false`), 이름으로 고르면 `robots:=pinky2,pinky3` |
| `scheduler` | `min_cost_eta_rh` | `min_cost`, `min_cost_eta`, `min_cost_eta_rh`, `priority_greedy`, `fifo_nearest` |
| `planner` | `ccbs` | `sipp`, `ccbs`, `cbs`, `od_id`, `mstar` (기본은 2026-12-09 T-103부터 `ccbs`, 이전 `sipp`. `od_id`·`mstar`는 2026-12-15 작업 지시 56에서 더한 비교용, 기준선 A*는 같은 지시로 지움. `cooperative_astar`는 2026-12-11 작업 지시 48로 지움, T-117) |
| `rviz` | `true` | RViz 표시 |
| `map_id` (`fleet_rviz.launch.py`) | 없음 | RViz만 따로 띄울 때 그 지도의 로드맵(노드·통로·이름)도 그림. `real.launch.py`는 자기 `map_id`로 항상 그림 |
| `rviz_displays` | `true` (실기기) | `false`면 RViz 왼쪽의 Displays 창 없이 띄움(화면 녹화용). `fleet_rviz.launch.py`에도 같은 인자가 있음 |
| `rviz_wait`, `rviz_wait_sec` | `false`, `120` (실기기) | `true`면 로봇이 모두 상태를 보고한 뒤(또는 120초 뒤)에 RViz를 띄움. 실기기에서 RViz가 뜬 직후 상태 보고가 4~8초 끊긴 적이 있어 기본은 꺼 둠(T-40) |
| `net` | `sim` (시뮬) | `sim`: 시뮬 전용 도메인(`sim_domain`, 기본 74). `local`: 탐색을 이 PC로 제한(Gazebo에서는 Nav2가 주행하지 못함, T-29). `lan`: 실기기와 같은 도메인(예전 기본값) |
| `admin_token` | 없음 (실기기) | 관제 PC가 아닌 기기에서 관리자 명령을 보낼 때 쓰는 토큰. 비워 두면 관리자 명령은 관제 PC에서만 받음 |
| `store` | `false` (실기기) | `true`면 실기기에서 매장 기능을 켬: `central_control`·`web_service` `store_ops`(지도 `store` 테이블로 접수·주문, 화면이 매장을 그림)와 아래 `cooking` 경로. 손님·AI·조리 팔 대역과 손님 시뮬레이터는 띄우지 않음(2026-12-01, 작업 지시 21, 실기기 확인 필요) |
| `guest_track_required` | 없음 (실기기) | `false`면 원격 기동한 로봇에 `guest_track_required:=false`를 넘겨 손님 추적 입력 없이 안내 구간을 출발. 비우면 로봇 런치 기본값(`true`) (2026-12-01) |
| `cooking` | `false` (실기기) | `true`면 관제의 조리(COOK) 접수를 켜고 관제 PC에 Master Controller를 띄움. 볶음밥은 양팔 조리 셀 공정으로 감(2026-12-11 작업 지시 47 C-10: 예전 `cook_cell` 스위치(task_manager·Master 파라미터)를 지움. 셀 공정만 남고, 셀 작업의 팔 이름 `cook_cell`은 그대로). 2026-12-10부터 관제가 셀 작업 `COOK_FRIED_RICE` 하나(젯코봇 도구 동작 「볶음밥 22」, `frybot_arm/config/cell_motions.yaml`)를 Master에 보내고, Master가 자세 50개를 하나씩 그 자세의 팔에 보냄. 두 팔·웍을 처음부터 끝까지 잡음. 예전 5단계(웍 팔 웍질 1 → 셀 젓기 → 웍 팔 웍질 2 → 셀 담기 → 셀 내놓기, 2026-12-04 정정 3)와 IK 배치·1단계 시뮬 도구(`cell_check`·`cell_demo`·`cell_scene`)는 2026-12-11 작업 지시 48 E(T-115)로 지움(되돌리기 스위치 `COOK_FRIED_RICE_STEPS` 도 없음). 조리 팔 구동부(`cook_arm_driver`)는 관제가 SSH로 켜고(2026-12-22, 아래 `arm_drivers`), 등록부의 켜진 조리 팔(`role: cooking`) 주소를 관제 PC의 탐색 상대에 더함. 접수·주문 화면은 켜지 않음(COOK은 `/fms/submit_task`로 직접). 튀김·양념치킨은 실물 자세가 없어 `NO_POSE`로 실패(미지원). 2026-12-01, 작업 지시 20, 실기기 확인 필요 |
| `arm_drivers` | `true` (실기기) | `cooking`·`store`를 켰을 때 등록부의 켜진 조리 팔(`role: cooking`, `cook_arm`) Pi에서 구동부와 손목 카메라 송신기 서비스를 켬. 팔은 조리 작업이 와야 움직임. 이미 켜져 있으면 다시 켜지 않고, 런치를 끝내면 런치가 켠 것만 끔. 구동부가 도중에 꺼지면 스스로 다시 켜지 않고 알림. `false`나 `remote:=false`면 전처럼 팔 Pi에서 직접 켬. 관제 PC의 `ROS_DOMAIN_ID`는 팔 서비스와 같은 73이어야 함. 2026-12-22, 실기기 확인 필요 |
| `discovery` | `peers` (실기기) | 로봇은 자기 안과 관제 PC만 탐색하고 로봇끼리는 탐색하지 않음. `subnet`은 예전처럼 같은 대역 전체를 탐색(로봇이 늘면 기동이 크게 느려짐, T-38). 실기기 확인 필요 |
| `standby` | `true` (시뮬), `false` (실기기) | 임무가 없는 로봇의 대기 위치 사용 |
| `cook_time_scale` | `20` | 조리 시간 축소 (튀김 10분 → 30초) |
| `sim_cook_time` | `real` (경량 시뮬) | 2026-12-11 작업 지시 47. 볶음밥 셀 작업(도구 동작)을 대역 조리 팔이 재생하는 시간. `real`은 계획 시간 그대로(약 90초), `fast`는 약 6배 빠르게(약 15초). 대역 `arm_controller`의 `play_time_scale` 파라미터로 넘김. 실기기 런치에는 없음. `fleet_bench --cook-time real\|fast`(100초·15초)도 같은 뜻 |
| `undercooked_prob` | `0.25` | 덜 익음 판정 확률 (시뮬) |
| `vacant_sec` | `8` | 자리 점유 카메라(`TABLE_OCCUPANCY`)가 이용 중 테이블에 사람 없음을 본 뒤 이용 종료로 판단하기까지의 시간(초). 착석 5초 뒤부터 보고, 다시 사람이 보이면 취소, 관측이 `occupancy_valid_sec` 넘게 끊기면 취소. `occupancy_guide`·`occupancy_gate`와 무관하게 관측이 오면 동작(2026-12-05, 이전 이름 `qr_vacant_sec`·의자 QR 판정. 실기기는 송신이 없으면 자동 종료 없음). 자리 점유 카메라는 로봇 위치 판정 카메라(`ceiling_locator`, LKZC)와 다른 별도 USB 카메라 Logitech C920(`/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0`)이며, 매장 위에서 테이블들을 내려다보는 자리에 둠. 판정은 2026-12-10(작업 지시 43)부터 `tools/occupancy_lab`(카메라 선택·좌석 영역은 그 프로그램의 `/setup`). 실기기에서 이 자동 종료가 처음 켜지므로 인형·손님이 앉아 있는 동안 빈자리로 읽히는지 확인 필요 |
| `occupancy_camera`, `occupancy_lab_url` | `false`, `http://127.0.0.1:5174` | 2026-12-05 작업 지시 33, 2026-12-10 작업 지시 43으로 바꿈. `real.launch.py`(`store:=true` 일 때만, 아니면 안내 로그만)·`sim.launch.py`. 켜면 관제 PC에서 송신기 `frybot_ai` `occupancy_lab_sender`를 띄워 `tools/occupancy_lab`(따로 `./run_lab.sh 2`로 띄움, 포트 5174)의 판정을 `:8100/ai/result`로 1초마다 보냄. 5174 가 응답하지 않거나 응답이 2초 넘게 오래됐으면 보내지 않고, 판정이 없는 의자(`PENDING_*`·`UNKNOWN`·`UNCALIBRATED`)가 있는 테이블은 보내지 않음(관제는 '모름'). 배정에 쓰려면 `occupancy_guide:=true`를 함께 줌. 예전 `occupancy_device`·`occupancy_show`·`occupancy_show_geometry`는 `occupancy_cam`과 함께 지움(판정 화면은 occupancy_lab `/live`). 준비는 docs/COMMANDS.md "자리 점유 카메라 준비" |
| `occupancy_source`, `occupancy_oneview_url` | `lab`, `http://127.0.0.1:5185` | 2026-12-15 작업 지시 55. `occupancy_camera:=true`일 때 송신기가 읽을 판정. `lab`은 위 `occupancy_lab`(자리 점유 카메라 C920 한 대), `oneview`는 팀 OneView(`tools/occupancy_lab/oneview`, 따로 띄움)의 융합 판정(C920 + 천장 카메라 LKZC). 둘을 함께 보내지 않음. 의자 하나라도 판정이 없는 테이블은 보내지 않고, 응답이 없거나 2초 넘게 오래됐으면 아무것도 보내지 않음. OneView 에 영상을 주는 5174 `/preview`가 저장소에 없어 실기기 확인 필요. 순서는 docs/COMMANDS.md "융합 판정" |
| `sim_occupancy` | `true` (경량 시뮬) | `false`면 대역 `ai_server`가 `TABLE_OCCUPANCY`를 보내지 않음(실물 카메라 `occupancy_camera:=true`와 함께 쓸 때, 두 쪽이 같은 테이블 값을 번갈아 덮지 않게) |
| `occupancy_gate`, `occupancy_valid_sec` | `false`, `5` | 2026-12-05부터 런치 인자(`real.launch.py`·`sim.launch.py`, 전에는 central_control 노드 파라미터만, 2026-12-02). 켜면 식기 회수 요청 전과 테이블을 비우기 전에 `TABLE_OCCUPANCY`의 사람 없음(유효 시간 안)을 확인하고, 확인될 때까지 `WAIT_EMPTY_COLLECT`/`WAIT_EMPTY_RELEASE`로 기다림(타임아웃 없음, 관리자 `SET_TABLE AVAILABLE`로 해제) |
| `occupancy_guide` | `false` | 2026-12-05. 켜면 접수 배정이 `TABLE_OCCUPANCY`를 봄: 사람 있는 테이블 제외, 사람 없음 확인된 테이블 먼저, 관측 없거나 오래된 테이블은 그다음(기록 `occupancy=unknown`, 노드 파라미터 `occupancy_unknown_ok` false 면 제외). 배정 뒤(ASSIGNED·안내 중) 배정 테이블에 3초(`occupancy_hold_sec`) 넘게 사람이 있으면 관리자 알람 `GUIDE_TABLE_OCCUPIED`("배정한 N번 테이블에 사람 있음")만 내고 안내 목적지는 바꾸지 않음(2026-12-11 작업 지시 48 D, T-114: 자동 테이블 바꾸기 `SET_GUIDE_TABLE`·`GUIDE_RETABLE`·`RETABLED` 삭제, 모든 손님은 키오스크 접수 + 로봇 안내로만 앉는다는 사용자 전제, 관리자가 처리). 배정 안 된 테이블의 사람은 `TABLE_OCCUPIED_UNASSIGNED` 기록과 관리자 표시, 관측이 3 × 유효 시간 넘게 없으면 `OCCUPANCY_LOST` 알람. 경량 시뮬 확인, 보내는 쪽(OpenCV)과 실기기 안내는 실기기 확인 필요 |
| `occupancy_extra` | 없음 (경량 시뮬) | 대역 AI 서버가 매 프레임 읽어 테이블 착석 인원에 더하는 JSON 파일(`{"1": 2}`, 주입 시험용) |
| `drive` | `nav2` (Gazebo), `kinematic` (경량 시뮬) | `kinematic`은 자세를 직접 움직임. 2026-12-11 작업 지시 48(T-118)로 `cmd_vel`(costmap 없는 예전 직선 주행)을 지워 그 밖의 값은 기동 오류 |
| `speed`, `guide_speed` | `0.08`, `0.05` | 일반 주행 속도와 손님 안내 속도(m/s). 실험으로 고른 값이 아니라 첫 시뮬 코드(2026-11-12)의 초기 값이며, 0.05·0.08·0.135 m/s 정지 거리 측정으로 0.08이 기준(최악 1.0 cm 이하)을 만족하는 가장 빠른 값임을 확인함(0.135는 무부하에서 최악 1.4 cm, 0.10은 미측정). 안내 0.05의 근거와 후진 0.08의 측정은 없음([HW 검증 결과](../../docs/2026-11-26_HW_VERIFICATION_REPORT.md) 2.4절, 2026-11-28) |
| `serving_arm` | 없음 | `real`이면 서빙 팔 작업을 실물 구동부(`/{pinky}/serving_arm/arm_job`)로 넘김. 비우면 런치가 그 로봇의 대역 노드 `serving_arm_sim`(시간만 지나면 성공)을 띄워 같은 액션을 받게 함(2026-12-01, `robot.launch.py`·`sim.launch.py`·`gazebo.launch.py`). 로봇 런치·경량 시뮬. 실기기 원격 기동은 등록부 `arms`로 자동 지정(2026-11-20). 경량 시뮬은 `serving_robots`를 주면 그 로봇에만 넘김(2026-11-26: 팔 없는 로봇이 주행 전 접기에서 `ARM_OFFLINE`으로 서지 않게) |
| `store` | `true` (경량 시뮬) | 실측 지도에 `store` 키가 있으면 매장 기능(접수·주문·조리, 손님·AI 서버·조리 팔 대역, 손님 시뮬레이터 :8090)을 켬. 관제 노드에 `central_control` `store_ops`, `task_manager` `cooking`, `web_service` `store_ops`를 참으로 넘김(세 파라미터 모두 기본 거짓 = 실기기). `false`면 예전처럼 노드 간 이동만(2026-12-01) |
| `serving_robots` | `pinky2` (실기기), 없음 (시뮬) | 실기기 기본은 2026-12-23부터 `pinky2`(쟁반이 pinky2에 있음, 전에는 없음 = 모든 로봇). SERVE·COLLECT를 맡길 로봇(쉼표). 비우거나 `all`이면 모든 로봇(실기기는 2026-12-21부터, T-154. 전에는 등록부 `mount`의 로봇만). 제한 목록이 지정됐는데 해당 로봇이 하나도 관제에 없으면 SERVE·COLLECT 접수를 거절하고, 있으면 그 로봇이 빌 때까지 기다림(2026-11-20, T-47) |
| `serving_arm_always_online` | `true` | 로봇이 서빙 팔 OFFLINE을 보고해도 관제가 대기(온라인)로 봄: 화면·배정·알람 모두. 켜져 있는 동안 팔의 미연결·끊김·복귀는 이력 `SERVING_ARM_LINK`에 바뀔 때 한 번. `false`면 예전처럼 "연결 안 됨"·"연결 두절", `ARM_OFFLINE` 알람, SERVE·COLLECT 배정 제외. `serving_robots`의 기본값은 바뀌지 않으므로 비어 있으면 여전히 모든 로봇이 후보. 팔이 보고한 오류와 팔 작업 실패는 그대로 (실기기·경량 시뮬, 2026-12-21, T-154) |
| `sim_domain` | `74` (시뮬) | `net:=sim`일 때 쓰는 `ROS_DOMAIN_ID` |
| `run_id` | 없음 | 실행 로그 폴더 이름(`runs/<run_id>`). 비워 두면 `run_YYYYMMDD_HHMMSS` |
| `scenario_name` | `interactive` (경량 시뮬) | 실행 기록(`manifest.json`)에 남기는 시나리오 이름 |
| `sim_time` | `false` (경량 시뮬) | 노드의 `use_sim_time`. Gazebo 런치가 Nav2 주행일 때 `true`로 넘김 |
| `prefer_yield` | `true` (실기기) | 동선이 겹치면 기다리거나 비켜 섬. `false`는 예전처럼 서로 돌아서 감 |
| `gui` | `true` (Gazebo) | Gazebo 창 표시 |
| `guest_follow_check` | `true` (실기기) | `false`면 GUIDE 중 손님 동행 여부에 따른 대기와 `GUEST_LOST` 처리를 건너뜀(시험용, 2026-12-16 작업 지시 67). 비상 정지·허가·라이다 정지는 그대로. 기본 `true`는 로봇에 넘기지 않아 등록부 `launch_args`의 `false`가 남을 수 있음. `remote:=false`면 로봇을 띄울 때 직접 줌 |
| `remote`, `poses`, `auto_home` | `true`, 없음, `false` (실기기) | SSH 원격 기동, 출발 위치, 출발 노드로 자동 이동. `poses`를 비우면 등록부 값, 없으면 홈에서 벽을 보는 자세. `auto`면 등록부 값, 없으면 스캔(2026-12-16 작업 지시 67). `auto_home` 기본은 2026-11-20부터 `false`(이전 `true`, T-48): 연결된 로봇은 지금 자리에서 대기. [실기기](#실기기-pinky) 참고 |
| `auto_localize` | `true` (로봇 런치) | 실측 지도·`drive:=nav2`·`pose_source:=tf`에서 초기 자세(`initial_pose`)를 받지 않으면 라이다 스캔으로 자기 자세를 찾음(2026-11-20, T-49). 2026-12-16부터 `real.launch.py`는 `poses`를 비우면 홈 자세를 넘기므로, 스캔은 `poses:=auto`이거나 `poses` 목록에서 빠진 로봇이고 등록부에도 자세가 없을 때 씀 |
| `robots_file` | 없음 (실기기) | 로봇 등록부 경로. 비워 두면 `frybot_bringup/config/registry/robots.yaml`(없으면 예전 `~/.config/frybot/robots.yaml`) |
| `wheel_radius`, `wheel_separation` | 없음 (로봇 런치) | 이 로봇의 바퀴 반지름·간격(m). `pinky_driver`의 속도 명령 → RPM과 오도메트리가 함께 씀. 비우면 명목값 0.027·0.0961(예전과 같음). 명목값에서 10% 넘게 벗어나거나 숫자가 아니면 로봇 런치가 멈춤. 원격 기동은 등록부의 같은 이름 키를 넘김(2026-11-24, T-58, 실기기 주행 확인 필요) |
| `drive_ok_timeout` | 없음 (로봇 런치) | `/{pinky}/drive_ok`가 이 시간(s) 넘게 끊기면 `pinky_driver`가 바퀴를 막음. 비우면 0.8, 0 이면 끔, 그 밖은 0.3~1.0. `bringup.launch.py`(수동 조종)는 끔, `drivers:=pinky_pro`에는 이 기능이 없음(2026-12-17, T-134) |
| `cmd_vel_timeout` | 없음 (로봇 런치) | `pinky_driver`가 `cmd_vel`이 이 시간(s) 넘게 끊기면 0 RPM을 보냄. 비우면 노드 기본값 0.3(2026-11-25 MT-7, 이전 0.5. MT-6 실기기 세 대 20회 왕복에서 0.3 s 발동 0회, 로봇 안 명령 간격 최대 67 ms, 끊긴 뒤 더 가는 거리 약 5 → 3.3~3.7 cm). 0 이하는 감시를 끔(경고 로그), 2 s를 넘거나 숫자가 아니면 로봇 런치가 멈춤. 원격 기동은 `robot_remote --arg cmd_vel_timeout:=0.5`(예전 값) 또는 등록부 `launch_args`. `real.launch.py`에는 이 인자가 없음(2026-11-24) |
| `web_port`, `ai_http_port` | `8080`, `8100` (실기기) | `web_service`와 AI 결과 수신 포트 |
| `voice` | `true` | 관제의 단계별 안내(`/voice_event`)와 이 PC의 `voice_player`를 함께 켬. 실기기는 원격 기동한 로봇에 `expression:=true`도 넘김. 끄기: `voice:=false`(2026-12-15 사용자 결정으로 기본값 `false` → `true`, 예전 `voice_robot_id`는 삭제: 주어도 무시됨) |
| `expression` | `false` (`robot.launch.py`) | LED 서버와 `robot_expression`(LCD·LED)을 띄움. `emotion_server`는 띄우지 않음(2026-12-16 작업 지시 63). 로봇에 없는 패키지는 건너뜀(LCD 는 실기기 확인 2026-12-16, T-126) |
| `imu` | `true` (실기기, 로봇 런치) | 로봇 드라이버와 함께 `pinky_imu`(BNO055)를 띄움(사용자 결정 2026-12-15로 기본 켬). 끄기: `imu:=false`. `drivers:=false`와 시뮬에서는 뜨지 않음. `smbus2`·센서·권한이 없으면 이 노드만 안내 뒤 끝나거나 10초마다 재시도하고 주행 기동은 그대로. 주기는 노드 파라미터 `rate`(기본 30 Hz: 바퀴 odom과 같고, PC에서 잰 CPU가 100 Hz의 약 1/4). 실기기에서 CPU 부담 측정 필요 |
| `ceiling_camera`, `ceiling_device` | `true`, `/dev/v4l/by-id/usb-LKZC_USB_Camera_200901010001-video-index0` (실기기, 2026-12-01 작업 지시 24 F5: 이 PC 의 `/dev/video0`은 내장 웹캠이라 by-id 경로로 바꿈. 내장 웹캠 이름이면 열지 않음) | 관제 PC의 천장 카메라 노드(`ceiling_locator`)를 띄움. 로봇 자동 위치 추정이 모호할 때 후보 자리를 확인함. 빈 바닥 기준 화면이 없거나 카메라가 없으면 답하지 않고 로봇은 예전 규칙으로 감(2026-11-23, T-55, 실기기 확인 필요). `false`면 로봇에도 `localize_camera:=false`를 넘겨 카메라를 기다리지 않음(T-57) |
| `greet_wait_sec`, `greet_turn_tol_deg` | `10.0`, `25.0` | 입구에서 손님 쪽으로 돌기(2026-12-21, T-152). 앞은 입구 옆 자리(v08: C3·B4)가 비기를 기다리는 상한(초), 넘으면 돌지 않고 바로 인사(막은 로봇도 입구로 들어오려는 중이면 10초를 채우지 않음). 뒤는 손님 쪽에서 이만큼(도) 넘게 벗어났을 때만 도는 기준. 방향은 지도의 `stations.greet_yaw_deg`이고 지금은 v08 에만 있음(없으면 돌지 않음) |
| `guide_start_hold`, `guide_arrive_hold` | `4.5`, `2.0` | 안내 시작의 happy(3.4초)와 문구 1초(2026-12-21에 3.5 → 4.5), 자리 도착 문구를 위해 관제가 로봇을 세워 두는 시간(초). 0 이면 그 대기를 건너뜀. 화면과 별개라 `voice:=false`여도 서 있음 |
| `serve_lead_sec` | `0.0` | 음식이 완성되기 몇 초 전에 서빙 로봇을 조리대 옆(N1·N2)으로 보낼지(2026-12-17, T-135). 0 이면 완성된 뒤 보냄. 조리대 대기 줄이 있는 지도(v08)에서만 동작. 켜면 DB 의 서빙 임무 생성·배정 시각이 완성 시각보다 앞서므로 사용자 결정 전에는 켜지 않음 |
| `tray_capacity` | `2` | 기본 2(2026-12-23 사용자 결정, 전 1. 1 = 묶지 않음). 서빙 묶기(2026-12-23 작업 지시 99, 실기기 확인 필요). `tray_capacity:=2`면 같은 주문(`order_id`)·같은 받는 곳의 접시를 한 로봇이 최대 2개 싣고 테이블에 한 번 감. 첫 접시를 실은 로봇은 같은 주문의 남은 접시가 **모두 실릴 때까지** 조리대에서 기다림(시간 제한 없음. 보충 2에서 `bundle_wait_sec`(보충 1 기본 300초) 삭제, 사용자 결정 2026-12-23 "무조건 음식을 다 실어야 출발"). 남은 접시의 조리나 서빙이 취소되면 실은 것만 들고 출발. 조리가 보류되면 출발하지 않고 관리자 알람 `BUNDLE_STUCK`(남은 접시 조리 보류)을 한 번 내며, 조리를 재시도하거나 취소하면 이어 감. 기다리는 동안 그 주문의 남은 접시 몫으로 받는 곳 칸을 남겨 두어(다른 주문 조리는 마지막 칸을 잡지 못함), 다른 주문 접시가 칸을 다 채워 서로 기다리는 일을 막음. 그래도 칸이 없으면 같은 알람(받는 곳 칸이 없음). 도착 때 둘 다 나와 있으면 기다리지 않고 둘 다 실음. 3접시 이상이면 2접시 싣고 출발, 나머지는 따로. 서빙 임무는 접시마다 하나 그대로이고 LOADED·SERVING·DELIVERED도 접시마다 나감. 서빙 팔 LOAD·UNLOAD의 `params_json`에 `tray_slot`(1부터)을 넣음. 실물 서빙 팔(aa1f)은 `cook_arm_poses.yaml`의 `LOAD/slot2` 동작이 없으면 움직이지 않고 `NO_POSE`로 거절(지금은 비어 있음: 두 번째 자리 교시 전에는 켜지 않음). v08에서는 기다리는 동안 조리대 차례를 쥐고 있어 다른 서빙 로봇은 N1·N2에서 기다림. 기록은 `events.csv`의 `BUNDLE_WAIT`·`BUNDLE_JOIN`·`BUNDLE_GO`(출발 사유)·`BUNDLE_TAKE`·`BUNDLE_DROP`·`BUNDLE_NEXT`·`ALERT BUNDLE_STUCK`, `analyze_run`의 "서빙 묶기" 줄. 묶음 상태는 관제를 다시 켜면 남지 않음. 기본 1이면 예전과 같음 |
| `person_stop` | `false` | `true`면 안내가 아닌 임무로 전진할 때 사람이 보이고 앞이 가까우면 감속·정지(2026-12-17, T-137). 실기기는 로봇 카메라 영상 송신과 AI 서버가 있어야 동작. 실기기 확인 필요 |
| `incident_file` | 실기기 `~/frybot_ws/runs/incidents.json`, 시뮬 빈 값 | 사고 잠금을 저장하는 파일(2026-12-17, T-139). 관제를 다시 켜도 "사고 종료" 전에는 풀리지 않게 함. 빈 값이면 저장하지 않음. 손으로 지우지 말고 화면에서 사고를 종료 |
| `collision` | `log` (실기기, 로봇 런치) | 충돌 감지(2026-12-17, T-140). `off` 끔, `log` 기록만, `stop` 서고 사고로 등록. `stop`은 관제 PC 를 먼저 새 판으로 올리고 기준값을 정한 뒤에만 켬. 실기기 확인 필요 |
| `plan_overhead` | `0.0` | 계획의 구간 지연(초). 구간 시간 = 지연 + 거리 ÷ (`speed` × 0.9). 실기기 권장값은 `plan_overhead:=2.27 speed:=0.135`(실기기 확인 필요). 경량 시뮬은 0.0 |

**같은 주문 연달아 조리 (2026-12-23 작업 지시 99 보충 2 덧붙임, 사용자 결정, `tray_capacity` 2 이상일 때만)**: 한 주문의 접시 조리가 시작되면 그 주문의 남은 접시가 모두 조리를 시작할 때까지 다른 주문의 접시는 조리를 시작하지 않습니다(끼어들기 없음). 주문 사이의 순서와 주문 안의 접시 순서는 예전 규칙 그대로입니다. 취소된 접시는 건너뛰고, 조리가 보류된 접시도 건너뛰어 다른 주문을 시작하며, 보류가 풀리면 그 접시를 먼저 시작합니다. 조리 자원이 다른 메뉴(튀김과 볶음밥)가 한 주문에 섞여 동시에 조리되는 것은 그대로입니다. 두 주문이 서로 막지 않도록, 조리를 시작한 주문이 둘 이상이면 먼저 들어온 주문만 이어 갑니다. 적용 조건은 `FleetCore._cook_in_a_row()` 한 곳입니다(묶기 꺼짐이면 예전 순서).

가상 매장에서 AMR은 최대 7대입니다. 조리 팔 2대는 고정입니다. 4번째 로봇부터는 충전대가 없어 비켜 서는 곳을 홈으로 쓰고, 배터리가 낮으면 빈 충전대를 빌립니다. 자리를 늘리려면 `frybot_control/layout.py`의 `HOME_SPOTS`에 추가합니다. 실측 지도에서는 `roadmap.json`의 `homes` 수가 상한입니다.

## 지도

지도는 `frybot_control/frybot_control/maps/<map_id>/`에 폴더 하나씩 있습니다.

| `map_id` | 내용 |
| --- | --- |
| `proto` | 가상 매장 도면(200×100 cm). `layout.py`에서 만든 파일이며, 치수나 로드맵을 바꾸면 `ros2 run frybot_control export_map --proto`로 다시 만듦 |
| `test_map_v001` | 실측 지도 1번 |
| `test_map_v002` | 실측 지도 2번. v001과 같은 지도 이미지에 로드맵을 줄인 것(노드 34 → 20, 2026-11-19 편집 완료) |
| `test_map_v03` | 실측 지도 3번(2026-11-19). 지도 이미지를 새로 만든 것. 노드 40, 통로 41 |
| `test_map_v04` | 실측 지도 4번(2026-11-19). v03과 같은 통로에 노드를 줄인 것(노드 20, 통로 21). A·B 통로의 노드 번호가 v03과 다름 |
| `test_map_v06` | 실측 지도 6번(2026-11-26). 바뀐 매장을 pinky1으로 SLAM 매핑해 다듬은 이미지(41×22칸, 0.05 m, 원점 (-0.201, -0.361)). 노드 17(위 통로 A1~A5, 아래 통로 B1~B5, 세로 D1_IN·C2·C3, 조리대 도크 D1_STOP, 충전소 H1~H3), 통로 18. 홈·대기 위치 H1~H3. `dock_backwards: true`(기존 도킹의 진입 방향과 조리대 마커 도킹의 시작 방향에 쓰는 값. 실기기는 조리대 마커 도킹이 먼저이고 충전소는 마커 전진 주차만, 2026-12-17 T-133). 2026-11-27: H 앞 노드 A5·C3·B5를 5 cm 왼쪽(x 1.524 → 1.474)으로 옮김(H와 중심 거리 15.7 → 20.7 cm, B5·C3에서 회전하는 로봇 모서리와 H에 선 로봇 사이 여유). 로드맵 초안, 실기기 확인 전 |
| `test_map_v06b` | 실측 지도 6번의 1 cm 판(2026-11-28, T-61). `test_map_v06` 을 모양·좌표 그대로 1 cm 칸으로 쪼갠 것(205×110칸, 원점 같음). 노드·도크·stations 는 v06 과 같고 label 만 다름. Nav2 AMCL 이 지도 칸 번호를 반올림해 지도를 반 칸 밀어 보는 치우침(5 cm 칸 2.5 cm → 1 cm 칸 0.5 cm)을 줄이려는 것. 실기기 두 대 30분 왕복에서 0.2 m 밀림·보류 0(남은 치우침 약 +2 cm, 실기기 확인 필요). 1 cm 라 AMCL 기동 때 지도 수신이 2~3 s 늘어남. 2026-12-01: 매장 시뮬용 `store` 키(테이블 6개·입구·퇴식구·조리 팔 대역 위치)와 퇴식구 `DISH_RETURN` = `D1_STOP`(음식 받는 곳과 공용)을 더함. 좌석 구역은 이 지도 pgm 의 장애물 사각형, 테이블·의자 분할과 번호는 `proto` 를 180도 돌린 배치(가정) |
| `test_map_v07` | 실측 지도 7번(2026-12-03, 2026-12-04 작업 지시 25로 문서에 추가). `test_map_v06b` 에서 조리대 쪽(−x) 벽만 10 cm 바깥으로 옮긴 1 cm 지도(215×110칸, 원점 x −0.201 → −0.301). v06b 통로 길이 1.900 m 가 줄자 2.010 m·pinky3 라이다 2.004 m 보다 짧아 2.000 m 로 늘림. 노드·통로·도크·`stations`·`store` 테이블은 v06b 와 같음(그림용 `store` 의 `bounds`·`cook_zone`·`cook_arms` 만 벽에 맞춰 x −0.10). 그래서 벽–`D1_STOP` 지도 거리는 v06b 의 11.5 cm 보다 10 cm 긴 21.5 cm. 12-04 에 `D1_STOP`·`D1_IN` 을 벽 쪽으로 옮겼다가 12-05 사용자 결정으로 v06b 자리로 되돌림(작업 지시 27). 2026-12-05 당시 첫 기동은 저장 자세가 없어 `poses`를 채워 줌(2026-12-16부터는 홈에서 벽을 보고 서 있으면 비워도 됨). 2026-12-05 실기기 실험 지도. 경량 시뮬 매장 demo 확인, 실기기 확인 필요 |
| `test_map_v05` | 실측 지도 5번(2026-11-20). v04를 복사해 A5·C3·D2_IN·D2_STOP을 지우고 A1과 D1_IN을 합쳐 D1_IN(A1 자리 (0.091, 0.045)), D1_STOP을 벽에서 4 cm 물림((0.091, 0.155)). 노드 15, 통로 15(고리 하나). D1_IN–D1_STOP이 11 cm라 동시 점유 불가: D1_STOP에 로봇이 서 있으면 교차점 D1_IN이 잠김 |

폴더에는 파일 세 개를 둡니다.

| 파일 | 내용 |
| --- | --- |
| `<map_id>.yaml` | Nav2 지도 설정(`image`, `resolution`, `origin`, 임계값) |
| `<map_id>.pgm` (또는 `.png`) | 점유 격자 이미지 |
| `roadmap.json` | `label`, `map_yaml`, `nodes`(지도 좌표계의 미터 단위 `[x, y]`), `edges`(양방향 통로), `homes`(로봇 번호 순서의 출발 노드), `waiting`(대기 위치), `docking_candidates`, 선택: `stations`·`docks`·`dock_backwards`(아래), `ceiling_markers`(천장 카메라용 바닥 ArUco id → 중심 `[x, y]`, 2026-11-23) |

새 실측 지도를 추가하는 순서:

1. `maps/<새 이름>/`에 위 세 파일을 넣습니다. `roadmap.json`이 있는 폴더는 자동으로 지도 목록에 올라갑니다.
2. 관리자 화면에 노드 역할을 표시하려면 `frybot_web/static/stations-<새 이름>.json`을 만듭니다.
3. `colcon build --symlink-install --packages-select frybot_control frybot_web`으로 다시 빌드합니다.
4. 실기기에 쓰려면 `ros2 run frybot_bringup robot_remote --all --deploy`로 로봇에도 배포합니다. PC와 Pinky가 같은 `map_id`를 써야 합니다.

로드맵을 그릴 때 지킬 것:

- **통행 규칙:** 로봇(11.4×17.0 cm, 앞 6.2·뒤 10.8 cm. 2026-12-22 사용자 결정, 이전 뒤 11.3 cm(12-17)·6.2 cm, T-155)이 노드 간격보다 커서, 중심 거리가 기준 미만인 두 노드는 동시에 점유할 수 없습니다. 기준은 `layout.py`의 지도별 값입니다: `test_map_v06`·`v06b`·`v07`·`v08`은 20 cm(`SAFE_DIST_BY_MAP`), 가상 매장과 나머지 지도는 15.5 cm(`SAFE_DIST`). 20 cm는 몸체가 17.5 cm일 때 앞뒤 한 줄로 설 때 닿는 거리에 2.5 cm를 더해 정한 값이고, 17.0 cm 몸체로는 여유가 3 cm입니다. 제자리 회전이나 뒤끼리 마주 보는 자세(21.6 cm에서 닿음)까지 안전하다는 뜻은 아닙니다(T-132). 예약과 실행 락에 모두 적용됩니다.
- 홈과 대기 위치는 통로 노드와 위의 지도별 기준(`test_map_v06`·`v06b`·`v07`·`v08` 20 cm, 나머지 15.5 cm) 이상 떼어야, 서 있는 로봇이 통로를 막지 않습니다.
- 노드는 벽에서 로봇 몸체 길이 + 7 cm(costmap의 inflation 설정값) 이상 띄우는 편이 안전합니다. 몸체 길이는 노드(로봇 중심)에서 재고, 벽을 향한 쪽이 앞이면 6.2 cm, 뒤면 10.8 cm입니다(트레이 끝은 13.2 cm, T-142). 제자리에서 도는 노드는 벽에서 12.2 cm(footprint가 도는 반경)보다 멀어야 합니다. `test_map_v07`의 H1~H3은 이보다 가까워, 홈 안에서 돌면 계산상 벽과 0.1 cm 겹칩니다(T-132, T-155).

<!-- [수정 2026-11-20] stations·docks 키와 실측 지도 서빙 임무 -->
실측 지도는 기본으로 노드 간 이동만 지원합니다. `roadmap.json`에 다음 키를 넣으면 그 지도에서도 서빙 임무(`SubmitTask` `SERVE`)를 받습니다(2026-11-20, 지금은 `test_map_v04`, `test_map_v05`, `test_map_v06`, `test_map_v06b`, `test_map_v07`(2026-12-04 추가)).

- `stations`: `{"places": {"FRY_PICKUP": "D1_STOP", "WOK_PICKUP": "D1_STOP"}, "tables": {"1": ["B4"]}}`. 작업 지점 이름 → 노드, 테이블 번호 → 정지 노드 목록. 관제는 임무에 필요한 지점만 확인하고, 없으면 그 임무를 거절합니다.
- `docks`: `{"D1_STOP": {"yaw_deg": 90}}`. 이 노드로 끝나는 경로의 마지막 구간을 정밀 도킹(Nav2 `docking_server`)으로 들어갑니다. `yaw_deg`는 도크에서 로봇이 향하는 방향(도)입니다. `marker_id`와 `marker`(`[x, y, 마커가 바라보는 방향(도)]`)를 함께 주면 ArUco 마커 도크, 없으면 지도 좌표 기준 도크(`pose_dock`)입니다. `test_map_v04`의 D1_STOP은 마커가 없습니다.
- `dock_backwards`(2026-11-26): `true`이면 그 지도의 도크에 기존 도킹(Nav2)으로 들어갈 때 뒤로 들어갑니다. 조리대 마커 도킹의 벽 쪽 시작 방향(도크 `yaw_deg`의 반대)을 구할 때도 씁니다. 조리대는 마커 도킹이 되면 전진해 들어가 180도 돌고, 후진 도킹은 조건이 맞을 때만 쓰는 대체 경로입니다. 충전소는 마커 전진 주차만 하며 방향은 `MARKER_DOCK_CHARGER_YAW_DEG`(기본 0°)로 따로 정합니다(2026-12-17, T-133). 로봇이 도크 방향의 반대로 다가가며, 도킹 서버(`docking_server`의 `dock_backwards`)와 마지막 구간·대체 주행·creep이 후진이고, 도킹 중 정지는 뒤 라이다(`rear_stop_dist` 0.10 m)로 봅니다. 도크에서 나올 때는 전진입니다. 키가 없으면 실측 지도는 `true`(2026-11-26 사용자 결정은 조리대·충전소 모두 후진이었고, 충전소는 2026-12-17에 바뀜), `test_map_v04`·`test_map_v05`는 `false`(전진, 예전 동작), 가상 매장(`proto`) 마커 도크는 앞 카메라로 마커를 보므로 늘 전진입니다. `yaw_deg`는 기존 도킹으로 들어간 로봇이 향하는 방향입니다(`test_map_v06`: D1_STOP 0°, H1~H3 180°). H1~H3의 180°는 지도의 도크 값일 뿐이고, 마커로 전진 주차한 로봇은 벽을 보아 기본 0°입니다. 경량 시뮬로 진입 후진·출발 전진을 확인했고, 도킹 서버의 후진 동작·정지 오차·충전 접점은 실기기 확인 필요입니다. 계산상 D1_STOP(벽에서 11.5 cm)에서는 라이다-벽이 약 9.8 cm라 도크 자세 약 2 mm 앞에서 뒤 라이다로 섭니다. 도킹 서버(opennav_docking 1.3.13)는 후진 모드에서 도크 자세의 방향을 진행 방향(도킹한 로봇 방향의 반대)으로 보므로, `mobile_controller`는 후진 도킹이면 서버에 넘기는 도크 자세 방향만 `yaw_deg` + 180°로 넘깁니다(2026-11-27, T-64: 전에는 `yaw_deg`를 그대로 넘겨 D1_STOP은 도크 반대로 후진, H2는 제자리 회전 뒤 시간 초과. PC에서 실제 도킹 서버로 확인, 실기기 확인 필요).
- 조리대 대기 줄(2026-12-17, T-135, `test_map_v08` 만, 실기기 확인 필요): `layout.py`의 `COUNTER_QUEUE_BY_MAP`에 적은 지도에서는 조리대에 차례를 받은 한 대만 들어가고, 나머지는 N1·N2에서 D1_IN 쪽을 보고 기다립니다. 먼저 온 로봇부터 들어가며, 앞 로봇이 D1_IN을 떠나 A1·B1로 갈 때 차례가 넘어갑니다. 조리대 마커 도킹은 D1_IN에서만 시작하고, 도킹 프로그램이 꺼져 있거나 도킹이 실패하면 원래 이동으로 넘기지 않고 멈춰 임무를 보류하고 알람을 냅니다. A1-A2, B1-B2는 거리와 별도로 한 대만 씁니다(`LOCK_PAIRS_BY_MAP`). 다른 지도는 전과 같습니다.
- 충전소 진입(2026-12-17 사용자 결정, T-133, 실기기 확인 필요): 실측 지도의 충전소(홈이면서 도크인 노드, H1~H3)에는 마커 전진 주차로만 들어갑니다. 일반 주행, 비켜 서기(`YIELD`), 다른 로봇을 보내려 잠시 들르는 경로가 모두 같습니다. 도킹 프로그램이 꺼져 있거나 `MARKER_DOCK=0`·`MARKER_DOCK_CHARGERS=''`이면 홈 앞 노드(A5·C3·B5)에 서서 `MARKER_DOCK_OFF`를 돌려줍니다. 지정 앞 노드가 아니거나 15 cm 이상 벗어났을 때, 벽 쪽 회전 시간 초과, 도킹 `FAIL`은 `MARKER_DOCK_FAILED`, 마커 도킹 시간 초과는 `MARKER_DOCK_TIMEOUT`이며, 도킹 중이었으면 들어가던 자리에 섭니다. 관제는 다시 시도하지 않고 임무를 보류하거나 홈 복귀를 포기하며, 관리자 화면에 "도킹 프로그램 꺼짐"·"마커 도킹 실패" 알람을 띄웁니다. **선 로봇이 통로를 막을 수 있으므로** 프로그램만 꺼져 있었으면 켜기만 하면 되고, 환경변수로 껐으면 값을 되돌린 뒤 `mobile_controller`도 다시 켜야 합니다(기동 때 읽음). 그다음 홈 복귀(`GO_HOME`)나 재시도를 누릅니다. 조리대는 대기 줄이 없는 지도(v07 등)에서만 도킹 프로그램이 꺼져 있으면 원래 도킹으로 들어가고, 도킹 중 실패하면 거의 움직이지 않았고 벽 가까이에서 끊긴 것도 아닐 때만 원래 도킹으로 이어 갑니다.

접수·주문·조리는 실측 지도에서 기본으로 받지 않습니다(실기기). 지도에 `store` 키(`tables`: 번호 → `seats`·`zone`·`table`·`chairs` 사각형 `[x0, y0, x1, y1]` m, `door`, `dish_return`, `cook_arms`: 팔 → `pos`·`yaw_deg`·`label`, `bounds`, `note`)가 있으면 경량 시뮬(`store:=true`, 기본)에서 켜고, 실기기는 `real.launch.py store:=true`일 때만 켭니다(2026-12-01, `test_map_v06b`, 2026-12-04부터 `test_map_v07`도. 작업 지시 24에서 "경량 시뮬에서만"을 정정). 이때 `Restaurant` 는 `store` 의 테이블 표로 접수하고, 관제는 실측 지도에서도 COOK 을 받으며, `/api/layout` 은 `store` 를 돌려주고 관리자 화면·손님 시뮬레이터가 실측 지도 그림 위에 테이블·조리 팔·손님을 덧그립니다. 관리자 화면의 지도 목록에서는 다른 실측 지도를 미리 볼 수 있고, 실제 주행 지도는 런치의 `map_id`로 정합니다.

## 실기기 (Pinky)

```bash
# 관제 + config/registry/robots.yaml 에 등록된 Pinky 전부(SSH)
ros2 launch frybot_bringup real.launch.py map_id:=test_map_v001
# 로봇과 출발 위치 지정 (노드 이름, 선택으로 :방향(도))
ros2 launch frybot_bringup real.launch.py map_id:=test_map_v001 robots:=pinky2,pinky3 poses:=pinky2:A2,pinky3:W3
# 로봇 코드 배포 / 점검 / 정지
ros2 run frybot_bringup robot_remote --all --deploy
ros2 run frybot_bringup robot_remote --all --check
ros2 run frybot_bringup robot_remote --all --stop
```

- 로봇 주소와 계정은 `frybot_bringup/config/registry/`의 등록부(`robots.yaml`, 공유기별 `robots_509.yaml`·`robots_ax6000.yaml`)에 등록합니다. 2026-12-18(작업 지시 92) 사용자 결정으로 비밀번호를 포함해 저장소에 둡니다. 새 등록부는 `frybot_bringup/config/robots.example.yaml`을 복사해 채운 뒤 빌드합니다. 등록부가 없으면 `robot_remote`는 안내 후 끝나고 `real.launch.py`는 관제만 띄웁니다. 로봇 항목에 `wheel_radius`, `wheel_separation`(m)을 적으면 `robot_remote`(와 `real.launch.py` 원격 기동)가 그 로봇의 `robot.launch.py`에 넘깁니다. 바닥 줄자 1 m 직진 3회 평균(2026-11-26, T-60)으로 정한 값은 pinky1 0.02743·0.0966, pinky2 0.02735·0.0977, pinky3 0.02737·0.0983입니다(이전 2026-11-24 MT-3 스캔 맞춤 기준 값 0.02706·0.0953, 0.02685·0.0960, 0.02763·0.0992는 라이다 치우침이 들어가 확정값 대비 pinky1 −1.4 %, pinky2 −1.8 %, pinky3 +0.9 % 어긋났음, T-60). 키가 없으면 명목값입니다. 적용 여부는 로봇 기동 로그의 `[pinkyN] wheel_radius ... (robot value)` 줄과 `robot_remote`의 `바퀴 치수(등록부)` 줄로 확인합니다(T-58).
- `map_id`는 필수이고 실측 지도여야 합니다. 빠뜨리거나 `proto`를 주면 런치가 오류로 멈춥니다. 로봇 쪽 `robot.launch.py`도 `map_id:=`가 필수입니다(2026-11-18).
- 시뮬 전용 입력·출력(Gazebo 참값 자세, 가짜 배터리·바퀴 관절값, `/sim/world_state`)은 `frybot_mobile/sim_backend.py`가 맡고 시뮬에서만 붙습니다(2026-11-18, T-36).
- 노드 기본값은 실기기 값입니다(2026-11-18, T-34). 지도를 쓰는 노드는 `FRYBOT_MAP_ID` 없이 띄우면 멈추고, `web_service`는 런치 없이 띄워도 관리자 명령을 관제 PC에서만 받습니다. 시뮬 런치는 시뮬 값을 명시합니다.
- `remote:=false`는 SSH 기동 없이 관제만 띄웁니다. 이때는 각 Pinky에서 `ros2 launch frybot_mobile robot.launch.py robot_id:=pinky1 map_id:=test_map_v001`을 실행합니다.
- 원격 기동은 로봇의 DDS 탐색을 로봇 안과 관제 PC로 제한하고(`discovery:=peers`가 기본), 실측 지도에서 `docks`가 없으면 도킹 노드(`docking_server`, `aruco_dock_detector`)를 띄우지 않습니다(T-38의 기동 부하 절감). 지도에 `docks`가 있으면 `docking_server`를 띄우고, 마커 도크가 있을 때만 `aruco_dock_detector`도 띄웁니다(2026-11-20).
- 연결된 로봇은 지금 자리에서 대기합니다(2026-11-20, `auto_home` 기본 `false`, 이전 `true`). `auto_home:=true`를 주면 예전처럼 위치가 잡힌 로봇이 자기 출발 노드(`homes`)로 한 번 스스로 이동합니다.
- 서 있는 로봇(허가받은 구간을 주행 중이 아닌 로봇)은 보고 위치로도 점유를 판단합니다. 보고 위치에서 12 cm(`pos_block_dist`, 모든 지도에서 같은 고정 기본값. 예전 기준 15.5 cm에서 위치 추정 흔들림 3.5 cm를 빼서 정함) 안의 노드는 다른 로봇에게 허가하지 않고 계획(예약표)에서도 피합니다. 이 12 cm는 보고 위치로 더하는 점유 판정에만 쓰고, 노드 예약·락은 따로 지도별 기준(20 cm 또는 15.5 cm)을 씁니다. 예를 들어 예전 지도 `test_map_v05`의 W1–B1(15.7 cm)에서는 B1 쪽으로 3 cm 흔들려도 이 추가 점유 기준에 걸리지 않습니다. 이 점유로 경로를 계획할 수 없는 상태가 20초 넘게 지속되면 `PLAN_FAIL`로 임무를 보류하고 알람을 내며, 벗어난 로봇을 `MOVE_TO_VERTEX`로 노드에 다시 세우면 풀립니다. 같은 노드로 다시 세우는 명령은 1.5 cm 넘게 벗어났을 때 받습니다(2026-11-20, T-48·T-52: PC·시뮬 확인, 실기기 확인 필요).
- 이동 가능 상태 검사에서 거절되면 메시지와 이벤트 `MOVE_REJECT`에 어떤 조건인지(연결 끊김, 비상 정지, 임무 중, 로봇 오류 이름, 보고 상태 등) 남깁니다. 이미 도착한 노드·출발 노드 점유 등 이후 검사에서 거절되는 경우는 별도 반환 메시지로 확인합니다(2026-11-20, T-52).
- 서빙 등 임무를 마치면 자기 출발 노드(`homes`)로 돌아갑니다. 돌아가는 중에도 새 임무를 받으면 그 임무로 바뀝니다. 관리자 이동 명령(`MOVE_TO_VERTEX`)으로 보낸 로봇은 그 자리에 남습니다(2026-11-20, T-45: 실기기 확인). 재배정·`REASSIGN`·`CANCEL_TASK`로 임무를 놓은 로봇도 홈으로 돌아가고(구간 중간에 섰으면 그 구간의 앞 노드를 거쳐. 첫 허가 뒤 출발 노드를 떠나지 못하고 경로가 실패한 로봇은 그 자리에서 움직이지 않음, 2026-12-05 T-100. 허가만 받고 떠나지 못한 채 비상 정지·일시 중단·재시도된 로봇도 다음 경로를 서 있는 노드에서 시작, T-101), 이런 로봇이 임무 없이 다른 로봇에게 길을 비켜 주면 상대가 지나간 뒤 비운 노드가 아니라 홈으로 갑니다. 관리자 이동 명령으로 세운 로봇은 예전처럼 비운 노드로 돌아가거나 비킨 자리에 남고(T-26), `RESUME` 뒤에는 스스로 움직이지 않습니다(2026-12-01, T-69: 모의·경량 시뮬 확인, 실기기 확인 필요).
- 도킹 접근(도킹 서버가 미는 구간과 도크 노드로 기어가는 구간)과 막다른 노드에서 `cmd_vel`로 전진해 나가는 첫 구간은 앞쪽 라이다를 봅니다. 로봇 앞 폭 ±6.5 cm(`front_half_width`) 안에서 라이다 기준 앞 거리가 10 cm(`front_stop_dist`, 앞끝에서 2.1 cm) 미만이면 바로 섭니다. 도킹 서버 접근 단계에서는 도킹을 취소하고 그 자리를 도착으로 치며 마무리 회전을 하지 않습니다. 이 단계에서 새 스캔이 1초 넘게 없어도 같습니다. 단, 2026-12-05(T-83)부터 그때 도크 자세까지 남은 거리가 `dock_arrive_tol`(기본 0.04 m)을 넘으면 도착이 아니라 `DOCK_BLOCKED`로 경로를 돌려주고, 관제는 `NAV2_FAILED`처럼 재시도한 뒤 보류합니다(실기기 확인 필요). 재시도 경로는 도크 앞 노드(진입 노드, 예: `D1_IN`)에서 시작해 도킹 구간으로 다시 들어가고, 로봇은 도크 한 노드짜리 경로를 받으면 도크에서 `dock_arrive_tol` 넘게 떨어져 있을 때 움직이지 않고 `DOCK_NO_ENTRY`로 돌려줍니다(2026-12-05, T-95). 예외로, 마커 도킹이 켜져 있고 경량 시뮬이 아닌 일반 주행(안내·양보 제외)에서는 충전대나 조리대에 이미 주차한 자세면 움직이지 않고 도착으로 처리합니다. 도킹 이력이 아니라 지도의 도크 자세(조리대)와 지금 추정 자세로 판정합니다(조리대는 2026-12-16, T-129: 벽을 등진 방향에서 ±30도, 벽 쪽 -4~+12 cm, 옆 ±9 cm). 조리대 마커 도킹은 지도에 도크 자세가 있으면 A1·B1에서 벽 쪽 3도 안으로 방향을 맞춘 뒤 시작하고, 시간 안에 돌지 못하면 원래 도킹으로 이어가며, 정지·취소면 회전을 멈춥니다(2026-12-16, T-128). creep 단계에서는 앞이 막히거나 유효한 새 스캔이 없으면 전진을 중단하지만, 마무리 회전까지 생략하는 조건은 아닙니다. 막다른 곳 전진 출발은 트일 때까지 서서 기다리고(상태 `FRONT_BLOCKED`), 20초 넘으면 무진행(`NO_PROGRESS`)으로 경로를 돌려줍니다(2026-11-20, T-46: 단위 확인, 실기기 확인 필요). 후진 도킹 지도(`dock_backwards: true`, 2026-11-26)에서는 도킹 접근과 creep 정지를 같은 규칙으로 뒤 라이다(`rear_stop_dist`)가 맡습니다. `rear_stop_dist`는 0.12 m(라이다 기준, 뒤끝에서 2.4 cm)이고 제어기가 뒤 라이다를 보며 직접 후진하는 곳(충전소에서 나오기, 비켜 서기, 막힌 뒤 물러나기, 원래 후진 도킹)에 같은 값을 씁니다(2026-12-17, T-138, 이전 0.10 m). 충전소에서 뒤로 나올 때는 뒤가 0.16 m(`rear_slow_dist`, 0 이하면 끔) 안이면 속도를 절반(0.04 m/s)으로 줄입니다.
- 초기 자세(`real.launch.py`의 `poses`, 2026-12-16 작업 지시 67): 비우면 등록부에 초기 자세가 없는 로봇만 홈에서 벽을 보는 자세로 시작하고, 등록부에 있으면 그 값(`launch_args.initial_pose`가 `initial_pose`보다 우선)을 씁니다. `로봇:노드:방향`으로 적은 로봇은 그 값이 등록부보다 우선하고, 방향을 빼면 0°입니다. 목록에서 빠진 로봇과 `poses:=auto`의 로봇은 등록부 값을 쓰고, 그것도 없으면 실측 지도·Nav2·TF에서 `auto_localize`가 켜져 있을 때 라이다 스캔으로 찾습니다. 스캔은 기동 때 한 장으로 자세를 찾아 AMCL에 넣습니다(2026-11-20, T-49). 빈 `poses:=`는 생략한 것과 같고, `remote:=false`면 로봇에 넘기지 않습니다. 로봇 런치에는 `initial_pose:="x y yaw"`(미터, 라디안)를 넘길 수 있고, 주면 그 값이 우선입니다.
  - 찾는 동안 상태는 `LOCALIZING`(관리자 화면 '기동·초기 점검 중')이고, 관제는 그 로봇을 위치·배정·허가에 쓰지 않습니다.
  - 후보: 마지막 저장 자세(위치가 잡힌 동안 5초마다와 종료 때 로봇의 `~/.frybot/last_pose/<map_id>/<robot>.json`)를 스캔으로 검증하고, 로봇이 꺼진 동안 옮겨졌을 수 있어 전체 지도도 항상 탐색합니다.
  - 모호할 때: 가장 좋은 자세와, 20 cm 또는 30도 넘게 다른 다음 후보의 점수 차가 6 mm(`localize_margin`) 미만이면 모호로 봅니다. 2026-11-23부터는 먼저 관제 PC의 천장 카메라에 후보 자리들을 묻습니다(아래 '천장 카메라 판정'). 카메라가 고르지 못하면 저장 자세에서 30 cm·30도 안의 후보(`OK_SAVED`)를 고르고, 없으면 아래 홈 근처 우선(`OK_HOME`)을 적용합니다.
  - 천장 카메라 판정(2026-11-23, T-55): 로봇이 `/frybot/spot_check`로 후보 위치를 보내면 `ceiling_locator`가 후보 둘레 20 cm 정사각형에서 빈 바닥 기준 화면과 달라진 화소 비율을 돌려줍니다. 한 후보만 0.15 이상이고 나머지가 0.05 이하이며 서로 30 cm 넘게 떨어져 있으면 그 후보를 넣습니다(`OK_CAMERA`). 위치가 잡힌 다른 로봇이 20 cm 안에 있는 후보는 판정에서 뺍니다. 서비스 발견과 응답은 로봇 노드가 뜬 뒤 35초(`localize_camera_wait_sec`)까지 기다리고, 응답이 3초(`localize_camera_timeout_sec`) 안에 없으면 그 안에서 다시 요청합니다. 그래도 답이 없으면 예전 규칙 그대로입니다(2026-11-23, T-57: 세 대를 함께 띄우면 기동 중인 로봇이 관제 PC 서비스를 찾는 데 20~28초 걸려 예전 3초 대기로는 한 번도 묻지 못했음). `real.launch.py ceiling_camera:=false`이면 로봇에 `localize_camera:=false`를 넘겨 기다리지 않습니다. `robot_remote`로 직접 띄우면 기본은 켬이라, 카메라 노드가 없을 때 모호하면 그만큼 늦어집니다(`--arg localize_camera:=false`로 끔). 저장 자세·홈 우선은 사람이 로봇을 대칭 쪽으로 옮기면 틀린 자세를 넣었습니다(17-B 2번 `OK_SAVED`, 18-T 2회차 `OK_HOME`). 카메라가 답하지 못하면 이 한계는 그대로이고, 가운데 자리처럼 방향만 다른 모호성은 카메라로 풀지 못합니다. 영상과 지도의 대응은 바닥 모서리 ArUco 4개(`ceiling_markers`)가 보이면 그것으로, 없으면 벽 바닥선 수동 대응으로 합니다. 준비 절차는 [docs/COMMANDS.md](../../docs/COMMANDS.md)의 '천장 카메라 위치 판정 준비'. PC·녹화 프레임·가짜 통합 확인, 실기기 확인 필요 두 단계로도 선택하지 못하면 자세를 넣지 않고 `NOT_LOCALIZED` + `SELF_CHECK_ERROR`를 보고합니다. 이 경우 RViz의 **2D Pose Estimate**로 정하면 바로 정상 보고로 바뀝니다. test_map_v05의 W3은 스캔만으로 대칭 모호성이 남지만, 가짜 스캔 시험에서는 홈 W3을 주면 `OK_HOME`, 잘못된 홈 W1을 주면 `AMBIGUOUS`였습니다(T-50·T-51).
  - 맞는 자세가 없을 때(점수가 `localize_max_score` 4 cm 초과)와 30초(`localize_budget_sec`) 안에 못 끝낼 때도 같습니다. PC 기준 한 번에 0.3~0.4초이고, Pi는 약 10배로 추정합니다(실기기 확인 필요).
  - 모호한데 저장 자세 근처 후보가 없으면(저장 자세가 없거나, 사람이 로봇을 옮겨 저장 자세가 어느 후보와도 맞지 않으면, 2026-11-20 T-51) 자기 홈 노드(`homes`) 30 cm 안의 후보를 고릅니다(`localize_home_prior`, 기본 켬, 로그 `OK_HOME`, 2026-11-20 T-50). 최선 점수와 6 mm 미만 차이인 홈 30 cm 안 후보 중 하나의 자세군으로 좁혀질 때만 선택하며, 후보가 없거나 홈 근처에도 서로 다른 자세군이 남으면 모호로 유지합니다. 홈 정보는 실제 출발 위치를 측정한 값이 아니라 등록된 홈을 우선하는 가정입니다. 실기기 08 첫 기동에서 두 대 모두 홈에서 맞는 자세를 찾고도 대칭 후보와 4.4·5.5 mm 차이로 모호였던 경우입니다.
- 위치 추정 감시·보정(2026-11-20, T-50): 서 있을 때(오도메트리 2초 정지) 8초마다 지금 AMCL 자세의 스캔 점수를 보고, 1.2 cm(`pose_check_score`)보다 나쁘면 ±20 cm·±45도만 다시 맞춥니다. 새 스캔 점수가 허용 상한(`localize_max_score`) 이하이고, 기존보다 5 mm 이상 개선되며 기존 점수의 0.6배 이하일 때만 `initialpose`로 다시 넣고 `pose corrected` 경고를 남깁니다(30도 넘게 고치면 오류 로그). 보정 뒤 20초는 다시 하지 않습니다. Nav2 구간 실패 때는 재시도 전에 먼저 이 확인을 합니다(2026-11-23, T-56: 이 확인에서 오류가 나도 재시도·`NAV2_FAILED` 반환으로 진행. 전에는 예외로 경로 결과가 사라져 관제가 임무를 IN_PROGRESS로 잡았음). 주행 중에는 하지 않습니다. `pose_monitor`는 `mobile_controller`의 노드 파라미터로 기본 켬(`True`)이고, `robot.launch.py`·`real.launch.py`는 이 값을 넘기지 않아 실기기에서도 켜진 채 동작합니다. 끄려면 노드 파라미터로 `pose_monitor:=false`를 줘야 하며 런치 인자는 없습니다(2026-11-26 정정: T3 30분 왕복에서 실기기 보정이 실제로 pinky3 21번·pinky2 24번 일어남, T-61). 가짜 스캔·PC 확인, 실기기 확인 필요. 감시 결과는 60초마다와 종료 때 `pose monitor: checks N, last score S, corrections K, skipped ...` 한 줄로, Nav2 실패 때는 `pose check (...)` 한 줄(점수와 가장 가까운 스캔 점)로 남습니다(T-52).
- AMCL 측정 모델(2026-11-28, T-61): `nav2_store.yaml` 의 amcl `sigma_hit: 0.05`(이전: 항목 없음 = Nav2 기본 0.2). 0.2 는 32 cm 통로에서 몇 cm 차이를 가리지 못해, 주행 중 AMCL 이 지도 −x 쪽으로 4~9 cm 처지고 서 있을 때 위치 감시가 되돌리는 일이 반복됐음(T3 보정 45건). 1 cm 지도 `test_map_v06b` 와 함께 쓰며, 2026-11-28 실기기에서 주행 중 치우침 중앙값 +1.75~+2.25 cm, 보정 30분 1건으로 줄었음. 되돌리기는 `map_id:=test_map_v06` + 이 줄 삭제 + 재배포. 지도에 없는 물체에 더 민감해지는지는 실기기 확인 필요.
- `real.launch.py`는 모든 로봇의 전역·지역 코스트맵이 켜진 RViz를 띄웁니다. 2026-11-18에는 세 대를 함께 띄우면 관제 연결이 2~3분 걸렸으나, 공유기 교체 후 해결됐습니다(T-40, 2026-12-15 사용자 확인). `rviz:=false`로 띄웠다면 `ros2 launch frybot_bringup fleet_rviz.launch.py robots:=pinky1,pinky2,pinky3`로 따로 볼 수 있습니다(`robots`를 비우면 등록된 로봇 전부).
- 관리자 화면의 운영 지도에서 로봇과 목적 노드를 고르고 **이동 명령**을 누르면, 관제가 경로와 통행 허가를 보내고 Pinky가 Nav2로 구간을 주행합니다.

### 서빙 팔 (JetCobot 280, 2026-11-20)

아래는 구현 기준 설명이며 실기기 통합 동작·도킹·비상 정지는 확인 전입니다. `LOAD`·`UNLOAD`는 실제 음식 전달이 아닌 시험용 동작입니다.

<!-- [수정 2026-11-20] rest 를 0도 시험 자세에서 주행용 접은 자세로 바꿈 -->
<!-- [수정 2026-11-20] rest J5 74 → 0(유지 발열), 속도 기본 10 → 70 -->
<!-- [수정 2026-11-20] 속도 기본 70 → 60(70 에서 육안 흔들림, 사용자 결정) -->
`rest`는 시나리오의 AMR 주행 중 팔 접힘을 나타내는 자세 `[0, 122, -148, 143, 0, 60]`(도)이고, 그때 그리퍼는 닫습니다(`rest_gripper: 0`). 2026-11-20 jetcobot1 실물에서 정했습니다. 측정 근거와 수치는 [docs/2026-11-20_SERVING_ARM_REST_POSE.md](../../docs/2026-11-20_SERVING_ARM_REST_POSE.md)에 있습니다.
실물 팔은 평평한 테이블 위에서 동작하며, 판단 기준은 유지 발열·재현성·왕복 시간·자기 간섭입니다(2026-11-21 전제 정정). AMR 탑재 주행 안정성·라이다 간섭은 검증 대상에서 제외합니다.
- 사용자가 손으로 접은 값에서 J3·J4가 pymycobot 명령 한계(±150, ±145)를 넘어 2도 여유로 줄였습니다.
- J5는 처음 74도였으나, 그 자세로 두면 J5 서보가 계속 달아올라 0도로 바꿨습니다(모양은 사용자가 현장에서 확인).
- 실기기에서 확인한 것(`send_angles` 직접 호출): 0도 ↔ `rest` 왕복, 몸체 간섭 없음, J5 0도의 유지 발열, 이전 J5 74도 자세에서 속도 20~70의 관측 가능한 구간의 목표 초과·정착·발열. 새 J5 0도 자세에서는 속도 20 접기 한 번과 속도 70·60 왕복을 확인했고, 70에서 사용자가 육안으로 흔들림을 봐 60으로 정했습니다(측정 문서 7.1절).
- 아직 확인하지 못한 것: 구동부 액션(`REST`·`HOME`, 작업 앞의 0도·작업 끝의 `rest`)을 거친 실물 동작, 속도 80 이상, 음식을 든 상태.

시나리오상 AMR에 탑재되는 서빙 팔은 실물 시험에서는 테이블 위에 놓고, 자기 Raspberry Pi에서 `serving_arm_driver`를 띄웁니다. 팔의 Pi에는 `frybot_interfaces`, `frybot_mobile`만 복사해 빌드합니다(`~/frybot_robot_ws`).

```bash
# 팔의 Pi에서: 직접 실행 예시. peers 통신 설정까지 포함한 명령은 아래 --arm-command 사용
source /opt/ros/jazzy/setup.bash && source ~/frybot_robot_ws/install/setup.bash
ros2 launch frybot_mobile serving_arm.launch.py robot_id:=pinky1
```

- `pymycobot`이 가상 환경(`~/venv/jetcobot`)에만 있어, 런치가 그 Python으로 노드를 실행합니다(`python:=`로 바꿈).
- 작업별 자세는 `frybot_mobile/config/serving_arm.yaml`에 도(deg) 단위로 적습니다. `LOAD`·`UNLOAD`는 시험용 좌우 흔들기이고, 자세가 빈 작업은 움직이지 않고 `NO_POSE`로 실패합니다. 작업 이름(2026-11-26 통일, 사용자 결정): `REST`는 `rest`(주행용 접은 자세)로, `HOME`은 0도 `home` 자세 `[0, 0, 0, 0, 0, 0]`(충전소 대기 자세)로 갑니다. 2026-11-20의 `HOME`(= rest로 감)은 `REST`로 이름이 바뀌었습니다.
- 자세가 있는 작업은 `home`(0도) → 작업 자세들 → `rest` 순서입니다(2026-11-26). 맨 앞이 `home`이 아니면 구동부가 덧붙이고, 마지막 경유 자세가 `rest`가 아니면 `rest`를 덧붙입니다. 이미 닿아 있는 자세(모든 관절 3도 미만)는 명령 없이 지나갑니다(실물은 `send_angles` 한 번에 약 1.6초). `rest`로 갈 때 `rest_gripper`가 있으면 그리퍼를 먼저 그 값으로 맞춘 뒤 관절을 접습니다(키가 없으면 그리퍼는 그대로). 기동할 때는 자동으로 접지 않습니다(2026-11-20).
- 이동 속도 기본은 60(`speed`, 2026-11-20에 20 → 10 → 70 → 60), 자세 하나의 제한 시간은 30초(`move_timeout`, 예전 20초)입니다. 속도를 정한 측정은 위 문서 4절·7.1절에 있습니다.
- 취소가 오면 팔을 그 자리에 세웁니다. 취소·시간 초과·오류 때는 `rest`로 가지 않습니다. jetcobot1에서 `send_angles` 한 번이 약 1.6초 동안 돌아오지 않아, 취소 반응이 그만큼 늦을 수 있습니다.
<!-- [수정 2026-12-14] 작업 지시 54(T-122): 구동부 종료 신호 처리 -->
- 구동부 종료(2026-12-14, T-122, 서빙 팔·조리 팔 구동부와 Master 공통): SIGINT·SIGTERM 을 받으면 그 자리에서 팔을 세우고 다음 자세를 보내지 않으며, 새 목표는 거절하고, 하던 작업은 `SHUTDOWN`(abort)으로 끝낸 뒤 1초 안팎에 꺼집니다(4초 넘게 걸리면 스스로 강제 종료, Master 는 하위 작업을 취소하고 4.5초). `ssh -tt` 로 띄운 launch(터미널 있음)는 Ctrl+C·`pkill -INT` 를 자식에게 넘기지 않으므로 `serving_arm.launch.py`·`cook_arm.launch.py` 가 직접 SIGINT 를 넘깁니다. 관제는 조리 임무를 `SUSPENDED`(사유 `SHUTDOWN`)로 보류하고 알림을 띄우며, 구동부를 다시 띄운 뒤 `ARM_RECOVER` → `RETRY_TASK` 로 이어 갑니다. PC 가짜 팔로 확인, 실기기 확인 필요(팔 Pi 재배포 필요).
<!-- [수정 2026-11-20] mobile_controller 연결과 robot_remote 의 arms 구역 -->
- 관제의 팔 작업은 `/{pinky}/arm_job`으로 `mobile_controller`에 옵니다. 로봇 런치에 `serving_arm:=real`을 주면 이것을 팔의 `/{pinky}/serving_arm/arm_job`으로 넘기고 피드백·결과(`NO_POSE`, `ARM_TIMEOUT` 등)를 그대로 돌려줍니다. 관제의 취소나 비상 정지(생존 신호의 정지 목록)가 오면 팔 쪽 목표를 취소합니다. 팔 구동부가 없으면 2초 뒤 `ARM_OFFLINE`, 목표를 거절하면 `REJECTED`이고, 관제는 임무를 보류(`SUSPENDED`)합니다. 기본(`serving_arm` 없음)은 예전처럼 시간만 지나면 성공하는 대역입니다. 경량 시뮬에도 같은 인자가 있습니다(가짜 서버로 시험). 2026-12-01부터 대역은 `mobile_controller` 밖의 노드 `serving_arm_sim`입니다(Pinky Pro 처럼 위층은 늘 `/{pinky}/serving_arm/arm_job`으로 넘기고, 받는 쪽을 런치가 고름). `serving_arm`을 비우면 `robot.launch.py`(팔 없는 실기기 로봇)와 `sim.launch.py`·`gazebo.launch.py`(시뮬)가 그 로봇의 `serving_arm_sim`을 함께 띄우고, `real`이면 띄우지 않습니다. 대역 동작(작업 시간 `duration`, 최소 0.2초, 진행률 피드백, 취소)은 예전과 같고, 실기기는 로봇에 `frybot_mobile`을 다시 배포해야 적용됩니다(실기기 확인 필요).
- 팔의 주소와 계정은 등록부(`frybot_bringup/config/registry/robots*.yaml`)의 `arm_defaults`·`arms` 구역에 적습니다(2026-11-20, `jetcobot1..3`). `mount`는 실물 팔이 지금 올라가 있는 로봇으로, 문자열 하나(`mount: pinky1`) 또는 목록으로 적습니다. 실제 장착 위치를 감지하지 않으므로 팔을 옮기면 이 값도 고칩니다. 목록에 `robots`에 없는 이름이 있으면 `robot_remote`가 오류로 멈춥니다. `robot_remote`(와 `real.launch.py`의 원격 기동)는 `enabled`인 서빙 팔의 `mount`에 그 로봇이 있으면 로봇의 탐색 상대(`ROS_STATIC_PEERS`)에 팔 주소를 더하고 `serving_arm:=real`을 넘깁니다(`--arg serving_arm:=`로 덮어씀). `mount`에 세 대를 다 넣으면 모두 `real`이 되어 팔 없는 로봇이 주행 전 접기에서 `ARM_OFFLINE`으로 출발하지 못합니다. 나머지 로봇은 대역 `serving_arm_sim`이 팔 작업을 받습니다. SERVE·COLLECT 배정은 `mount`와 상관없이 모든 로봇이 대상이고(2026-12-21, T-154), 팔을 실제로 올린 로봇만 받게 하려면 `serving_robots:=pinky1`을 줍니다.
- 팔 Pi 배포(2026-12-01): `robot_remote <팔 이름...> --deploy`가 등록부 `role`별 패키지만 복사·빌드합니다(서빙 팔 `frybot_interfaces`·`frybot_mobile`, 조리 팔 `frybot_interfaces`·`frybot_arm`). `--all`은 예전처럼 로봇만입니다. 조리 팔은 `--arm-command --cook-arm cook_arm_b`(웍 팔)·`cook_arm_a`(오른팔)로 `cook_arm.launch.py` 명령을 출력합니다(등록부 키 `cook_arm`이 있으면 생략 가능).
- 팔 Pi의 구동부는 원격으로 띄우지 않습니다(실물 모터를 켜는 일이라 현장에서 직접). `ros2 run frybot_bringup robot_remote jetcobot1 --arm-command --mount pinky2`가 팔 Pi에서 칠 명령 한 줄(팔 안·지금 올린 로봇·관제 PC만 탐색, `robot_id:=`는 그 로봇)을 출력합니다. `mount`가 여럿이면 `--mount`가 필수이고(빠뜨리면 후보를 보여 주고 종료 코드 2), 하나면 생략할 수 있습니다. `--mount`는 출력할 팔 구동부 명령의 `robot_id`와 탐색 상대를 선택하며 등록부나 관제의 임무 배정을 바꾸지 않습니다. 팔을 옮기면 기존 구동부를 종료한 뒤 새 `--mount`로 생성한 명령으로 다시 실행합니다. 팔 Pi에 배포하는 기능은 아직 없습니다.
<!-- [수정 2026-11-26] 서빙 팔 자세 연동(docs/2026-11-26_SERVING_ARM_POSE_LINK_PLAN.md) -->
- 자세 연동(2026-11-26, `serving_arm:=real`일 때만): `mobile_controller`가 실물 팔 자세를 작업 결과로 추적합니다(`HOME` / `REST` / `UNKNOWN`, 기동 때 `HOME`). 경로를 움직이기 전에 `REST`가 아니면 `REST` 작업을 보내 접고(상태 `ARM_FOLD`), 접기에 실패하면(`ARM_OFFLINE`·`ARM_TIMEOUT` 등) 출발하지 않고 그 사유로 경로를 돌려줘 관제가 임무를 보류합니다. 팔 작업 중에 온 경로는 `ARM_BUSY`로 거절합니다. 자기 홈(충전소, `roadmap.json`의 `homes`)에서 경로가 끝나면 1초(`arm_home_delay`) 뒤 `HOME`을 보내 0도로 폅니다(그 사이 새 경로·비상 정지·관제 팔 작업이 오면 펴지 않거나 펴던 것을 끊고, 다음 주행 전에 다시 접음). 실패·취소·비상 정지 뒤에는 자세를 `UNKNOWN`으로 보아 다음 주행 전에 접습니다. 팔 없이 시험할 때는 `serving_arm`을 비워 띄웁니다(구동부가 없으면 접기에 실패해 출발하지 못함). 경량 시뮬과 가짜 팔(실제 `serving_arm_driver`)로 확인: 이동 중 rest 아닌 시간 0초, 충전소 대기 중 0도 아닌 시간 0초(펴고 접는 전환 시간 제외), LOAD·UNLOAD 12/12가 0도를 거침(`archive/sim_runs_2026-11-26/20261126_integ2_rest_sim_step1` 등). 실기기 확인 필요(접고 펴는 실제 시간, 0도 대기의 높이·발열).
- 팔 관절값은 `/{pinky}/serving_arm/joint_states`로 나오고, `mobile_controller`의 `/{pinky}/arm/joint_states`(RViz 모델)는 넘긴 작업의 피드백 진행률로 `arm_common`의 대역 자세를 그립니다(2026-12-01, 전에는 실물로 넘기는 동안 `REST` 고정). 이 값은 실물 구동부의 `serving_arm.yaml`에 지정한 주행용 `rest`와 별개여서, RViz 모델만으로 실제 접힘 완료를 판단하지 않습니다.

준비 절차와 단계별 검증은 [실기기 명령과 시험 초안](../../docs/COMMANDS.md#2-실기기-pinky), 양보·노드 복귀·비상 정지 채널은 [docs/2026-11-16_CHANGES.md](../../docs/2026-11-16_CHANGES.md)에 있습니다.

## 결과 확인

```bash
ros2 run frybot_control analyze_run runs/<run_id>       # 지표 요약 (runs/<run_id>/events.csv)
ros2 run frybot_control replay_run runs/<run_id> -v     # 실기기 로그의 이동 명령을 모의 로봇으로 다시 실행해 비교
ros2 run frybot_control replay_run --find-yield --map-id test_map_v001   # 양보가 일어나는 명령 조합 찾기
```

## 알고리즘

기본값은 `min_cost_eta_rh` + `ccbs`입니다(2026-12-09, T-103). 출발 노드 제약을 하위 SIPP가 grace 때문에 무시해 공동 계획 호출이 실패하던 문제를 수정하고, 20초를 넘는 대기 해는 거절합니다. 순수 CBS는 비교용입니다. 최종 비교와 검증 범위는 [v07 플래너 비교 보고서](../../docs/2026-12-09_V07_PLANNER_COMPARE.md)를 참조하세요.

| 종류 | 이름 | 내용 |
| --- | --- | --- |
| 경로 | `sipp` | 우선순위 SIPP (Phillips & Likhachev 2011). 먼저 계획한 로봇의 예약을 피해 한 대씩 계획 |
| 경로 | `ccbs` | CBS + SIPP 하위 탐색(수정판). 공동 계획에서 충돌을 해결하고, 20초 대기 상한을 넘는 해는 거절 |
| 경로 | `cbs` | 순수 CBS 비교용 플래너 |
| 경로 | `od_id` | OD+ID 비교용 플래너(Standley 2010). 충돌하는 로봇만 묶어 함께 탐색 (2026-12-15) |
| 경로 | `mstar` | M* 비교용 플래너(Wagner·Choset 2015). 충돌한 로봇만 모든 행동을 시도 (2026-12-15) |
| 배정 | `min_cost` | 최소 비용 배정. 비용 = 그래프 최단 거리 기준 이동 시간 |
| 배정 | `min_cost_eta` | 같은 배정, 비용 = 통로 예약 대기를 포함한 플래너의 도착 예상 시각 |
| 배정 | `min_cost_eta_rh` | ETA 배정 + 롤링 호라이즌: 첫 지점에 닿지 않은 임무를 2초마다 재평가해 5초 넘게 줄면 재배정. 손님 안내 중이거나 음식을 실은 임무는 유지 |
| 배정 | `priority_greedy`, `fifo_nearest` | 기준선 |

`min_cost*`는 2026-11-13 전까지 `hungarian*`이라고 불렀습니다. 배정 문제를 풀 뿐 헝가리안 방법을 구현한 것은 아니어서 이름을 바꿨습니다(옛 이름은 2026-12-11 작업 지시 48로 받지 않음, T-117). 로봇 3대 규모에서는 가능한 배정이 수백 가지뿐이라 전수 탐색으로 최적해를 구하고, 후보가 2만 가지를 넘으면 SciPy `linear_sum_assignment`로 전환합니다. 옛 이름도 런치 인자와 `fleet_bench`에서 그대로 받습니다.

### 교체와 추가

- 스케줄러: `frybot_control/schedulers/__init__.py`의 `Scheduler.assign(tasks, robots, cost, now)`
- 경로 계획: `frybot_control/planners/base.py`의 `PathPlanner.plan(graph, request, reservation_table)`
- 새 알고리즘은 클래스를 만들고 `SCHEDULERS` / `PLANNERS`에 등록하면 런치 인자, 관리자 화면, 벤치마크에 바로 나타납니다.
- 실행 중 교체: 관리자 화면의 선택 상자, 또는 `/frybot/admin` 서비스(`SET_SCHEDULER`, `SET_PLANNER`).

### 비교

```bash
ros2 run frybot_control fleet_bench --scenario bottleneck --seeds 3 --schedulers min_cost min_cost_eta_rh --planners sipp ccbs --csv out.csv
```

- 시나리오는 `normal | rush | bottleneck`, `--seeds N`은 손님 도착 시각을 ±4초 흔든 N회 평균, `--robots N`은 로봇 대수입니다.
- 열: 접수→착석(`seat_avg`), 주문→전달(`deliver_avg`), 조리 완료→전달(`ready_to_deliver`), 점유 대기(`blocked_wait`), 재계획, 계획 시간, 최소 로봇 간격(`min_sep`), 재배정 수.
<!-- [수정 2026-11-18] W3: 시간 모델·흔들림·기준선·통과 판정·실측 지도 이동 명령 -->
- 모의 로봇은 `frybot_control/mock_fleet.py`에 있으며 `replay_run`도 같은 것을 씁니다. 관제 코어는 실기기와 같은 코드입니다.
- `--time-model measured`(구간마다 2.27초 + 거리 ÷ 0.135 m/s, 11-16 실기기 로그에서 맞춘 값), `--overhead`, `--exec-speed`, `--jitter 0.2`(구간 시간 0.8~1.2배), `--plan-speed`(관제의 일반 속도, 런치의 `speed:=`와 같음. 계획은 이 값 × 0.9), `--plan-guide-speed`(관제의 안내 속도, 기본 0.05), `--plan-speed-factor`(계획 속도 배율, 기본 0.9), `--plan-overhead`(관제의 계획 구간 지연)로 실행 조건을 바꿉니다(2026-11-18 W10: `--plan-speed`가 안내 속도까지 바꾸던 것을 고침). 결과의 `eta_ratio`는 계획 ETA 대비 실제 소요 비율의 중앙값입니다.
- `--baseline "fifo_nearest sipp"`는 같은 씨앗끼리 짝지어 기준선과의 차이를 냅니다. `--check`는 전부 완료, 계획에 없는 정지가 30초 넘게 이어진 경우 0건, 의도된 대기(계획상 출발 전·비켜 선 뒤 대기·팔 작업)가 20초 넘게 이어진 경우 0건(2026-11-18 추가, 종류별 `intended20_plan`·`intended20_yield`·`intended20_arm`, 참고로 `unplanned20`·`intended30`·`intended_wait_max`), 같은 목적지의 계획 실패가 20초 넘게 이어진 경우 0건, 최소 간격 0.155 m 이상을 판정하고, 못 넘으면 종료 코드 1을 돌려줍니다.
- 실측 지도: `--scenario moves --map-id test_map_v001 --robots 2`는 씨앗으로 정한 이동 명령을 로봇이 한가해질 때마다 넣습니다. 배정 차이는 나오지 않고 경로 계획만 비교됩니다.
- `--csv`는 씨앗당 한 줄, `--csv-mean`은 조합별 평균(예전 `--csv` 형식)입니다. `--jobs N`으로 병렬 실행합니다. `--only-seed N`은 씨앗 하나만 다시 돌리고, `--no-standby`는 임무가 없는 로봇을 항상 충전대로 돌려보내며, `--max-t`는 모의 시간 상한(초, 기본 1500, `measured`는 3000), `--verbose`는 상세 출력입니다. 2026-11-18 비교 결과는 `archive/mock_compare_2026-11/`와 `docs/2026-11-18_IMPROVEMENT_PLAN.md` 9장에 있습니다.

Open-RMF 비교용 플래너 `rmf`, `rmf_nego`와 스케줄러 `rmf_task`는 도우미를 빌드한 경우에만 목록에 나타납니다.

```bash
source /opt/ros/jazzy/setup.bash && cmake -S src/frybot/frybot_control/rmf_bridge -B build/rmf_bridge && cmake --build build/rmf_bridge
```

조합 선정 보고서와 비교 자료(`ALGORITHM_SELECTION_REPORT.md`, `ALGORITHM_BENCHMARK.md`, `bench_*.csv`, `gz_validation/`)는 작업 공간의 `archive/algorithm_comparison_2026-11.tar.gz`에 보관했습니다. 2026-11-14 맵 변경 이전의 수치입니다.

## Gazebo + Nav2 구조

- AMR 노드는 허가받은 구간마다 Nav2 `NavigateToPose`를 보냅니다.
- 로봇마다 다음을 네임스페이스로 띄웁니다. 설정은 `frybot_mobile/config/nav2_store.yaml`, 행동 트리는 `frybot_mobile/config/segment_bt.xml`.
  - `planner_server`: NavFn, 전역 costmap = 매장 맵 + inflation
  - `controller_server`: Regulated Pure Pursuit, 지역 costmap = 라이다 + inflation, 충돌 예측 시 정지
  - `bt_navigator`: 구간용 BT (제어기 선택 → 경로 계산 → 추종, 회복 동작 없음)
  - 제어기는 `FollowPath`와 후진 전용 `FollowPathReverse` 두 개이며, AMR 노드가 구간마다 `/{pinky}/controller_selector`로 고릅니다. 실측 지도에서는 `FollowPath`가 전진 전용이라 손님 안내 구간만 `FollowPathReverse`로 후진합니다.
- 시뮬레이션의 위치 추정은 AMCL 대신 Gazebo의 실제 모델 자세로 map→odom을 보정합니다(`pose_source:=gz`). 바퀴 오도메트리만 쓰면 미끄러짐으로 1 m 넘게 어긋났습니다. 실제 로봇은 `pose_source:=tf`로 AMCL 위치를 씁니다.
- Gazebo 라이다가 주행 중 간헐적으로 무효값만 내보내, 지역 costmap을 1초마다 비우고 최신 스캔으로 다시 채웁니다.
- 손님 안내는 후진 주행입니다. 로봇이 손님을 바라보며 0.05 m/s로 후진하고, Nav2에서는 `speed_limit` 토픽으로 제한합니다.
- 통로가 로봇 한 대 폭이라 제자리 U턴 대신 후진합니다. 양보(`RETREAT`)할 때는 비켜 설 자리를 골라 `mode=YIELD`로 후진해 들어가고, 재계획된 경로가 왔던 길로 되돌아가면 처음 1~2구간을 후진합니다(가상 매장. 실측 지도의 Nav2는 전진 전용이라 이 경우도 회전 뒤 전진). 막다른 노드(이웃 1개: 도크, 대기 위치)에서 출발하는 일반 이동은, 경로에 노드가 2개 이상 있고 로봇이 그 노드에서 기본 5 cm(`dead_end_settle_dist`) 미만이거나, 출구 노드까지의 선분 옆 5 cm(`dead_end_lane_dist`) 이내에 있으면 그 노드를 다시 맞추지 않고 바로 다음 노드로 갑니다. 선분 판정은 막다른 노드 뒤쪽으로 `dead_end_settle_dist`만큼까지 포함하고 출구 노드 너머는 제외합니다(T-44). 첫 구간은 다음 노드와의 방향 오차가 90°보다 크면 후진, 아니면 전진입니다. 실측 지도·`drive:=nav2`·`yield_reverse:=true`에서는 이 첫 구간을 Nav2 대신 `cmd_vel`로 직접 주행합니다(후진이면 뒤 라이다 검사). 단, 다음 노드가 경로의 마지막 도킹 목표이면 도킹 분기가 우선합니다. 직접 주행도 목표 방향과의 오차가 0.2 rad(약 11.5°)를 넘으면 먼저 제자리 회전합니다. 가상 매장의 Nav2에서는 Nav2 경로를 따릅니다(2026-11-20, T-42 2차: 실기기 s5에서 D1_STOP 탈출 1초 확인. 다른 자세·장애물 조건의 일반화는 별도 검증 필요). 뒤가 6초 넘게 막히면 후진을 해제하고 회전을 시도하므로, 벽 앞에서 회전하지 않는다고 보장하는 수정은 아닙니다. 자리를 고르는 순서는 두 가지입니다.
  - 길이 막혀 물러날 때: 다른 로봇의 경로에 걸리지 않는 자리, 로봇 뒤쪽에 있는 자리, 가까운 자리 순입니다. 비켜 서는 곳·대기 위치는 두 노드만큼 가깝게 칩니다.
  - 관제가 미리 양보를 정했을 때: 상대의 경로를 실제로 비우고 자기 목적지에도 갈 수 있는 자리만 후보로 삼고, 가까운 자리, 로봇 뒤쪽에 있는 자리 순입니다. 비켜 서는 곳·대기 위치는 한 노드만큼 가깝게 칩니다.
- 방향 전환은 AMR 노드가 Nav2에 목표를 보내기 전에 직접 합니다(제자리 회전 중 costmap 충돌 판정으로 멈추는 문제 방지). 가상 매장에서는 Nav2가 같은 구간을 3번 실패하거나 15초 동안 2 cm도 나아가지 못하면 그 구간만 직접 주행하고, 실측 지도에서는 재시도 뒤 `NAV2_FAILED`를 돌려줍니다. 돌려주기 직전에 진행 방향 라이다 띠(`front_half_width` 폭, 후진 구간이면 뒤쪽)의 최소 거리가 몸 중심에서 `blocked_backoff_trigger`(0.20 m) 미만이면, 반대쪽으로 `blocked_backoff_dist`(0.05 m, 오도메트리, 0 이하면 끔)만큼 `cmd_vel`로 물러난 뒤 돌려줍니다(상태 `BACKOFF`, 시간 제한 `blocked_backoff_timeout` 4 s, 물러나는 쪽이 `rear_stop_dist`·`front_stop_dist` 안이면 거기서 멈춤, 비상 정지·취소·관제 끊김·위치 추정 끊김에서 즉시 정지). 관제의 다음 경로가 장애물 바로 앞에서 제자리 회전하지 않게 하려는 것입니다(2026-11-27, T-63: 단위 확인, 실기기 확인 필요). 도크 구간과 직접 주행 구간은 해당하지 않습니다.

## 가정한 것 (팀 확인 필요)

가상 매장 도면(`proto`)에 해당하는 내용입니다.

- **테이블 번호와 정지 지점:** 2026-11-13 맵 치수표 기준이며 번호는 조리 구역 쪽부터 셉니다(1 오른쪽 위, 2 오른쪽 아래, 3 가운데 오른쪽, 4 가운데 왼쪽, 5 왼쪽 위, 6 왼쪽 아래). 테이블의 x 위치와 정지 지점은 치수표에 없어 도면에서 읽었습니다. AMR은 안내·서빙·회수 모두 테이블 앞의 같은 지점에 서고(`layout.py`의 `TABLES`, `guide`와 `serve`가 같은 값), 지점은 좌석 구역에서 11 cm(`STOP_GAP`) 떨어져 있습니다.
  - 가운데 4인석(3·4번)은 위·아래 통로 쪽에 한 곳씩 있고, Task Manager가 로봇에게 더 빠른 쪽을 고릅니다. 3번: (131,33)·(131,67), 4번: (74,33)·(74,67)
  - 벽 쪽 2인석: 1번 (131,23), 2번 (131,77), 5번 (54,23), 6번 (54,77)
  - 위·아래 통로(y = 28, 72)는 x = 38, 101, 153의 세로 통로로 이어집니다.
- **비켜 서는 곳과 대기 위치:** 비켜 서는 곳(5·6번과 1·2번 사이)과 대기 위치(1·2번 오른쪽)는 경로 그림 기준으로 넣었고 치수는 추정입니다. 임무가 없는 AMR 한 대는 충전대(입구 쪽)에, 나머지는 대기 위치(조리 구역 쪽)에 섭니다. 배터리 40% 미만이면 충전대로 갑니다.
- **퇴식구:** 맵 치수표에 없어 조리 구역 가운데(183, 50)로 두었습니다.
- **음식 받는 곳:** 후라이드 → 튀김 받는 곳, 양념치킨·볶음밥 → 볶음밥 받는 곳(웍 팔 B가 올림).
- **서빙 팔:** AMR에 붙는 서빙 팔은 실제 크기로는 실을 수 없어 RViz에서 0.3배로 표시합니다.
- **DB:** MySQL 대신 실행 폴더의 SQLite 파일입니다(테이블 이름은 논리 모델과 같음).
- **AI 서버:** 추론은 임계값 모의입니다(익힘: 황금색 비율 0.9 이상, 테이블 착석 인원: 시뮬 손님이 앉은 수. 2026-12-05 전에는 의자 QR 보이는 개수).
- **조리:** 조리 시간은 `cook_time_scale`로 줄였고, 조리 팔 동작은 관절 애니메이션입니다(집기·물리 없음).
