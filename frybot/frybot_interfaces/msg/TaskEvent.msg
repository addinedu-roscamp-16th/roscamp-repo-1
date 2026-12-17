# 임무 상태 변화 하나. Task Manager -> Central Control, /fms/task_events
# stamp: 발행 시각(Task Manager 의 ROS 시계)
builtin_interfaces/Time stamp
# task_id: 관제가 붙인 임무 번호(종류 첫 글자 + 4자리 순번, 예: G0001)
string task_id
string task_type      # GUIDE SERVE COLLECT COOK MOVE
# state, by task type (all of them are published by frybot_control/fleet_core.py):
#   any AMR task : ASSIGNED ... DONE | SUSPENDED (reason = cause) RESUMED REASSIGNED CANCELED
#                  [수정 2026-11-18] SUSPENDED 의 reason: OFFLINE, E_STOP, PAUSED, NAV2_FAILED 등과
#                  PLAN_FAIL(같은 목적지 계획 실패가 20초 넘게 이어짐, RETRY_TASK 로 재개)
#                  [수정 2026-12-11] 작업 지시 48 A(T-111): ESTOP_STUCK(정지가 풀린 뒤에도
#                  같은 목적지 경로가 E_STOP 으로 20초 넘게 이어짐, RETRY_TASK 로 재개)
#                  [수정 2026-12-14] 작업 지시 53(T-121): NAV2_FAILED 로는 보류하지 않음
#                  (임무는 IN_PROGRESS, 막힌 길은 관제 기록 BLOCK_WAIT·PATH_BLOCKED 와
#                  관리자 알람 PATH_BLOCKED 로 알림)
#   GUIDE        : AT_START ARRIVED
#                  [수정 2026-12-11] 작업 지시 48 D(T-114): RETABLED(2026-12-05 작업 지시 28 10.3,
#                  SET_GUIDE_TABLE 로 목적 테이블을 바꿈) 삭제
#   SERVE        : LOADED SERVING DELIVERED
#                  [수정 2026-11-18] SERVING = 적재 뒤 테이블행 구간을 처음 나아갔을 때 한 번 (State Diagram v4)
#   COLLECT      : COLLECTED RETURNED
#   COOK         : COOKING READY (reason = pick-up place) | SUSPENDED RESUMED CANCELED
#                  [수정 2026-12-17] 작업 지시 72: READY_SOON = 완성 serve_lead_sec 초 전 한 번
#                  (관제 파라미터 serve_lead_sec > 0 이고 조리대 대기 줄이 있는 지도에서만)
string state
# robot_id: 맡은 로봇 ('' = 미배정. COOK 은 로봇을 배정하지 않아 늘 '')
string robot_id
# visit_id, order_id, item_id, table_id: 임무를 접수할 때 받은 값
#   (SubmitTask 그대로, 없으면 0)
int64 visit_id
int64 order_id
int64 item_id
int32 table_id
# plan_version: 맡은 로봇의 현재 경로 번호 (로봇이 없으면 0)
int32 plan_version
# reason: 위 state 별 사유. 주지 않으면 임무에 남은 마지막 사유
string reason
