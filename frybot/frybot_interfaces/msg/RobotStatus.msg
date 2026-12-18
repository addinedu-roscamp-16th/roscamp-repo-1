# AMR 한 대의 상태 보고. mobile_controller -> Task Manager,
# /fleet/robot_status, 0.1초 타이머(10 Hz)
# stamp: 보고 시각(로봇 ROS 시계)
builtin_interfaces/Time stamp
# robot_id: 보고하는 로봇 이름(pinky1..N)
string robot_id
# state: IDLE MOVING TURN DOCKING WAIT_GRANT WAIT_NAV2 NAV2_RETRY PAUSED_GUEST CHARGING
#        YIELD YIELD_BLOCKED (양보 후진 / 뒤가 막힘)
# [수정 2026-11-20] T-46: FRONT_BLOCKED (막다른 곳에서 전진으로 나갈 때 앞 라이다에 막힘)
#        [수정 2026-12-17] 작업 지시 76(T-137): 안내가 아닌 임무의 전진 중 사람이
#        보이고 앞이 가까워 선 것도 이 이름(person_stop, 기본 꺼짐)
# [수정 2026-11-27] T-63: BACKOFF (Nav2 가 장애물 앞에서 구간을 포기한 뒤
#        NAV2_FAILED 를 돌려주기 전에 조금 물러나는 중)
# [수정 2026-12-17] 작업 지시 82(T-140): 외부 충돌로 스스로 선 로봇(collision_mode stop, I/F 승인 전). 풀릴 때까지 계속 보냄
#        COLLISION:<번호>:<충격 m/s^2>:<부딪힌 쪽 도(앞 0, 왼쪽 90) 또는 v(위아래)>:<라이다 물체 거리 cm>[:<이유>]
#        COLLISION_CHECK:<번호>:<충격>:<쪽>:<거리 cm 또는 ->:<이유>   (관리자가 사고·이상 없음을 고름)
#        [수정 2026-12-17] 작업 지시 85 후속: 이유는 + 로 이음. tip 넘어짐(이때 쪽은 넘어진 쪽),
#        turn 스스로 돌던 중, still 회전이 거의 없음, wall 가까운 것이 지도 벽뿐, none 라이다에 물체 없음.
#        확실한 충돌이면 이유 칸이 없음. 강한 충격(11 m/s^2 이상)과 넘어짐만 보냄
#        WAIT_FMS (no heartbeat from the Task Manager)  E_STOP (held by the emergency-stop channel)
#        or, while the serving arm works, the arm job name (LOAD UNLOAD COLLECT_DISHES RETURN_DISHES)
#        ARM_FOLD (주행 전 서빙 팔을 접는 중), WAIT_LOC (위치 추정이 끊겨
#        기다림)도 보냄
string state
# x, y (m), yaw (rad): 지도(map) 좌표계의 로봇 자세.
#   LOCALIZING / NOT_LOCALIZED 보고에서는 채우지 않음(0)
float64 x
float64 y
float64 yaw
float32 battery       # 0..100 (percent)
# charging: 충전 중. 배터리 토픽이 있으면(실기기) 잔량 변화로,
#   시뮬은 sim_backend 가 판단
bool charging
# task_id: 마지막으로 받은 경로(NavigateRoute)의 task_id ('' = 없음)
string task_id
# plan_version: 마지막으로 받은 경로의 번호 (0 = 아직 없음)
int32 plan_version
int32 reached_index   # index of last reached waypoint of the active route (-1 none)
string node_id        # roadmap node the robot reached last ('' until it reached one)
string arm_state      # IDLE or current arm job
# error: '' when nothing is wrong, else a name from frybot_control/device_state.py ERROR:
#        COMMUNICATION_ERROR (no heartbeat)  EMERGENCY_STOP  DRIVE_ERROR (Nav2 could not drive the last segment)
#        SENSOR_ERROR (localisation TF older than tf_stale_sec: the robot stands still)
# [수정 2026-11-20] T-49: a robot that is not localised yet (measured map, no AMCL pose) sends only
#   state LOCALIZING (auto localisation from the lidar scan running, x/y meaningless) or
#   state NOT_LOCALIZED with error SELF_CHECK_ERROR (ambiguous / no match: set the pose in RViz);
#   without auto localisation (initial_pose given, auto_localize false) it sends nothing until AMCL has a pose.
string error
