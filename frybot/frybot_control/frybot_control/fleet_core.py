"""Task Manager core (ROS-independent so it can also run in the offline benchmark).

Responsibilities
  * task queue + scheduler plug-in   -> which AMR takes which GUIDE / SERVE / COLLECT task
  * path planner plug-in             -> timed route on the single-lane roadmap
  * traffic layer                    -> node locks: request / grant / enter / exit, stall detection, replanning
  * cooking cell coordinator         -> cook arms A/B, fryer, wok, hand-off slots (acquire-all-at-once, no deadlock)

All side effects go through a FleetIO object; all inputs arrive via on_* methods and tick(now).
관제(Task Manager) 핵심. ROS 와 무관해 task_manager_node(ROS)와
mock_fleet·offline_bench(모의)가 같은 코드를 씀.
"""
import math
import random
# [수정 2026-12-05] 작업 지시 29 Q-3: robot_number
import re
import time
from dataclasses import dataclass, field

# 프로젝트 내부: 기기 상태 코드, 지도, 경로 계획기·배정기 플러그인
from . import device_state
# [수정 2026-12-17] 작업 지시 72: 조리대 차례와 대기 자리
from .counter_queue import CounterQueue
# [수정 2026-12-17] 작업 지시 78(T-139): 사고 잠금과 사고 구역
from .clearance import Clearance  # [수정 2026-12-21] 작업 지시 94
from .entrance import Entrance  # [수정 2026-12-21] 작업 지시 93
from .incident import COMMANDS as INCIDENT_COMMANDS
from .incident import IncidentManager
from .layout import Graph, MENU
# [수정 2026-12-05] 작업 지시 30 R05-01: 도크 노드(도킹으로만 들어가는 곳)
from .layout import docks as layout_docks
from .planners import make_planner, PLANNERS, PlanRequest, ReservationTable, Step, INF, DEFAULT_PLANNER
from .schedulers import make_scheduler, SCHEDULERS, DEFAULT_SCHEDULER

AMR_TASKS = ('GUIDE', 'SERVE', 'COLLECT')  # AMR 이 맡는 임무(배정 대상)
# [수정 2026-11-20] T-52: 같은 노드로 다시 세우는 이동 명령을 받는 최소 거리(m)
# (Nav2 xy_goal_tolerance 1.5 cm 보다 크게 벗어났을 때)
RESETTLE_MIN = 0.015
# [수정 2026-11-20] T-49: 위치를 아직 모르는 로봇의 상태(위치를 쓰지 않음)
UNLOCALIZED = ('LOCALIZING', 'NOT_LOCALIZED')
# [수정 2026-11-20] T-47: 서빙 팔이 있어야 하는 임무(serving_robots 로 제한)
ARM_TASKS = ('SERVE', 'COLLECT')
# [수정 2026-11-20] T-47: 팔 없는 로봇에 매기는 배정 비용(초). 배정은 하지
# 않으며, 최소 비용 배정이 다른 쌍을 고르도록 크게 둠
NO_ARM_COST = 1.0e6
# 임무 종류별 기본 우선순위(클수록 급함). submit_task 의 priority 가 0
# 이면 이 값. 배정기와 정체 판단(_rank)이 씀
PRIORITY = {'GUIDE': 3, 'SERVE': 3, 'COLLECT': 1}
# [수정 2026-11-17] T-24: 우선순위를 뒤집힌 로봇이 되뒤집지 못하는 시간(초).
# 뒤집은 로봇이 두 구간쯤 갈 시간(실기기 구간당 약 3.5초)
FLIP_HOLD = 8.0
# [수정 2026-11-17] T-26: 비켜 준 유휴 로봇이 원래 노드로 돌아가려고 상대가
# 지나가기를 기다리는 최대 시간(초). 넘으면 비킨 자리에 남음
YIELD_BACK_WAIT = 60.0
# [수정 2026-12-17] T-133: 로봇이 돌려주는 마커 도킹 실패 이유. 다시 시도하지
# 않고 임무를 보류하거나 홈 복귀를 포기하고 알람을 냄
DOCK_FAULTS = ('MARKER_DOCK_OFF', 'MARKER_DOCK_FAILED', 'MARKER_DOCK_TIMEOUT')
# [수정 2026-12-01] T-69 보완: 임무 없는 홈 복귀의 재시도 간격(초)과 상한.
# 3 s 는 T-45 의 기존 간격. 40 번(약 120 s)은 v06b 매장 demo 에서 본 통행
# 대기(실제 허가 대기 최장 16 s, 계획 대기 최장 약 18 s)보다 넉넉히 길고,
# 넘으면 알람을 남기고 그만둠
HOME_RETRY_SEC = 3.0
HOME_RETRY_MAX = 40
# [수정 2026-12-01] 작업 지시 20: 조리 공정의 팔 기호 -> ArmJob arm_id.
# CELL = 양팔 조리 셀 작업(Master 가 두 팔에 나눠 보냄)
COOK_ARM_IDS = {'A': 'cook_arm_a', 'B': 'cook_arm_b', 'CELL': 'cook_cell'}
# [수정 2026-12-01] 작업 지시 24 F7: 조리 팔 작업 하나의 관제 쪽 시간 제한
# = max(COOK_ARM_TIMEOUT_MIN, COOK_ARM_TIMEOUT_FACTOR × 계획 시간). 실기기
# 셀 작업 하나가 6~15 s, 구동부 자세 하나 제한 15 s × 셀 작업 자세 최대 6개 =
# 90 s 라 구동부의 ARM_TIMEOUT 이 먼저 나오게 120 s. 셀 작업은 계획 시간이
# 0 이라 하한만 적용
# [수정 2026-12-24] 셀 작업(CELL: 볶음밥·튀김)에는 적용하지 않음
COOK_ARM_TIMEOUT_MIN = 120.0
COOK_ARM_TIMEOUT_FACTOR = 3.0
# [수정 2026-12-21] 셀 튀김(COOK_FRIED_CHICKEN) 계획 시간(초)과 배율 적용 전 튀김 대기(fry_time).
# [수정 2026-12-24] 팔 제한은 없앰(전: 튀김 대기 + max(120, 3 × 140)). 계획 시간으로만 보냄
# 2026-12-21 실물(C0001~C0005)에서 관제 메시지 1개로 마스터가 튀김을 맡는 것을 확인
FRY_CELL_SEC = 140.0
FRY_UNSCALED_SEC = 600.0
# [수정 2026-12-11] 작업 지시 48 E(T-115): 스위치 COOK_FRIED_RICE_STEPS 와
# 예전 5단계 볶음밥 공정(STIR_FRY → STIR_ASSIST → STIR_FRY → PLATE →
# PLACE_HANDOFF) 삭제. 볶음밥은 늘 도구 동작 COOK_FRIED_RICE 하나
# [수정 2026-12-11] 작업 지시 47 C-9(T-109): 오른팔만 잡는 공정(튀김)을 두 팔
# 공정(볶음밥)보다 먼저 잡게 하되, 두 팔 공정이 이 시간(초) 넘게 기다리면
# 두 팔 공정을 먼저(가정 값, 시뮬로 정함)
COOK_TWO_ARM_MAX_WAIT = 120.0
# [수정 2026-12-11] 작업 지시 47 C-1(T-109): 도구 동작 셀 작업(Master 의
# config/cell_motions.yaml). 재시도는 두 팔이 대기 자세(base)일 때만 받음
# [수정 2026-12-23] 사용자: 볶음밥도 튀김도 한 건을 한 번만 보냄. 순서와 튀김 끼우기는 마스터의 주문 큐가 정함
# (frybot_arm core/cook_order.py). COOK_NOT_STARTED = 큐에서 기다리다 끝남(팔은 움직인 적 없음):
# NOT_STARTED 취소됨, PREV_FAILED 앞 조리가 멈춰 시작하지 않음(보류, 사람이 재시도·취소)
RICE_JOB, FRY_JOB = 'COOK_FRIED_RICE', 'COOK_FRIED_CHICKEN'
COOK_NOT_STARTED = ('NOT_STARTED', 'PREV_FAILED')
TOOL_CELL_JOBS = (RICE_JOB, FRY_JOB)
# 조리 팔 대기 자세(도, frybot_arm/config/cook_arm_poses.yaml 의 base)와
# 닿음 기준(같은 파일 tolerance_deg, 모든 관절 오차 미만). task_manager 가
# 설치된 자세 파일 값으로 덮어씀. 관절값 보고가 이보다 오래되면 판정 못 함
COOK_ARM_BASE_DEG = {'cook_arm_a': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                     'cook_arm_b': (-4.88, -33.21, -107.44, 50.68, 0.01,
                                    5.1)}
COOK_ARM_BASE_TOL = 3.0
COOK_ARM_JOINTS_STALE = 3.0
# [수정 2026-12-01] 작업 지시 24 F1: COOK 취소 때 조리 팔 취소 결과를
# 기다리는 시간(초). 이보다 늦으면 결과 없이 팔을 놓음(Master·구동부 없음)
COOK_CANCEL_WAIT = 10.0
# [수정 2026-12-11] 작업 지시 48 B(R05-07, T-112): 정지로 취소한 서빙 팔
# 작업의 결과를 기다리는 상한(초, 조리 팔과 같은 값). 넘으면 결과 없이 재개
ARM_STOP_WAIT = COOK_CANCEL_WAIT
# [수정 2026-12-05] 작업 지시 35 C: 조리 팔 대기 자세 복귀(ARM_RECOVER).
# ALL 이면 이 순서(오른팔 먼저, 끝난 뒤 웍 팔). 팔 → 조리 자원 이름.
# 결과가 RECOVER_WAIT 초 넘게 없으면 취소하고 실패로 침(구동부 이동 제한
# 30 s + 여유)
RECOVER_ORDER = ('cook_arm_a', 'cook_arm_b')
RECOVER_RES = {'cook_arm_a': 'ARM_A', 'cook_arm_b': 'ARM_B'}
RECOVER_SEC = 30.0
RECOVER_WAIT = 45.0
RECOVER_TASK = 'RECOVER-'   # 복귀 작업의 task_id 앞부분(+팔 이름)
# [수정 2026-11-18] W8-3: 같은 목적지 계획 실패가 이 시간(초)을 넘으면 임무를
# 보류하고 알림(임무가 없으면 알림만). mock_fleet 의 지표도 이 값을 씀
PLAN_FAIL_SUSPEND_SEC = 20.0
# [수정 2026-12-05] 작업 지시 28 7번(A-12): 정지가 풀린 뒤 온 E_STOP 경로
# 결과를 다시 계획하기까지(s). 생존 신호 주기 0.2 s 보다 넉넉히
ESTOP_STALE_RETRY_SEC = 0.5
# [수정 2026-12-11] 작업 지시 48 A(R05-08, T-111): 같은 목적지로 E_STOP 결과가
# 이 시간(초, 잠정) 넘게 이어지면 다시 계획하지 않고 임무 보류·관리자 알람
# (전에는 상한이 없어 60초에 116번 다시 계획)
ESTOP_STUCK_SEC = 20.0
# [수정 2026-12-05] 작업 지시 29 Q-2: 상태 보고가 이 시간(초) 넘게 없으면
# 끊김(온라인 해제). 끊김 판정과 이동 거절 문구가 함께 씀
STATUS_TIMEOUT_SEC = 1.0
# [수정 2026-12-23] 작업 지시 99: 서빙 묶기에서 조리가 끝난 뒤 매장이
# 그 접시의 서빙을 요청하기까지 기다리는 여유(초)
BUNDLE_SERVE_GRACE = 10.0


# [수정 2026-12-05] 작업 지시 29 Q-3: 로봇 id 끝의 숫자 전체
def robot_number(robot_id: str) -> int:
    """로봇 id 끝에 붙은 숫자 전체를 돌려준다.

    Args:
        robot_id: 로봇 이름(예: 'pinky11').

    Returns:
        끝 숫자(예: 11). 끝이 숫자가 아니면 0.
    """
    digits = re.search(r'(\d+)$', robot_id)
    return int(digits.group(1)) if digits else 0



class FleetIO:
    """Outputs of the core. The ROS node and the offline simulator both implement this.

    관제 코어의 출력. task_manager_node 와 mock_fleet 이 구현함.
    """

    # 로봇에 경로(NavigateRoute)를 보냄. mode: NORMAL/GUIDE/YIELD,
    # steps: list[Step]. task_id 는 임무가 없으면 'RETURN'
    def send_route(self, robot_id, task_id, plan_version, mode, visit_id, steps): ...
    # 통행 허가(TrafficGrant): 경로의 index 번째 노드까지 가도 됨
    def grant(self, robot_id, task_id, plan_version, index): ...
    # 로봇의 경로 실행을 취소
    def cancel_route(self, robot_id): ...
    # 팔 작업 취소(일시 중단·비상 정지 때 서빙 팔, COOK 취소·시간 초과 때
    # 조리 팔)
    def cancel_arm(self, arm_id, task_id=''): ...
    # 팔 작업 요청. arm_id: 로봇 id(서빙 팔) 또는 cook_arm_a/b·cook_cell,
    # duration: 예상 시간(초), params: params_json 으로 갈 dict
    def arm_job(self, arm_id, task_id, job, duration, params): ...
    # 임무 상태 변화(TaskEvent)를 central_control 로
    def task_event(self, ev: dict): ...
    # 실행 로그 한 줄(/frybot/event_log)
    def log(self, event, **fields): ...


@dataclass
class Task:
    """AMR 또는 조리 셀이 수행하는 임무 하나(관제 내부 기록)."""

    id: str  # 종류 첫 글자 + 일련번호(G0001, M0002 등)
    type: str  # GUIDE, SERVE, COLLECT, COOK, MOVE
    visit_id: int = 0  # 방문(손님 일행) id
    order_id: int = 0  # 주문 id
    item_id: int = 0  # 주문 항목 id
    table_id: int = 0  # 테이블 번호
    menu: str = ''  # MENU 의 키(SERVE·COOK)
    priority: int = 1  # 클수록 급함
    created: float = 0.0  # 접수 시각(관제 시계, 초)
    state: str = 'PENDING'          # PENDING IN_PROGRESS DONE SUSPENDED CANCELED
    robot_id: str = ''  # 맡은 로봇('' = 미배정)
    # 단계 목록: ('move', 지점, 모드), ('arm', 작업, 초), ('event', 이름),
    # ('hold', 이름, 초), ('turn', 이름, 예상 초)([수정 2026-12-21] 작업
    # 지시 93: 입구에서 돎). counter_queue 가 끼워 넣은 대기 단계는 네 번째
    # 값이 있음(('queue', 이름, 0.0, 'Q') 는 조리대 차례를 기다림)
    phases: list = field(default_factory=list)
    pi: int = 0  # 지금 수행할 phases 번호
    # [수정 2026-12-16] 작업 지시 66: hold 단계에서 더 서 있을 시간(초,
    # -1 = 서 있는 중이 아님). 보류·끊김 동안은 줄지 않음
    hold_left: float = -1.0
    carrying: bool = False  # 음식·식기를 싣고 있음
    assigned_at: float = 0.0  # 마지막 배정 시각
    finished_at: float = 0.0  # 완료 시각
    reason: str = ''  # 보류·취소 이유
    start_node: str = ''  # 첫 이동 지점 노드(배정 비용 기준)
    rebalanced: int = 0             # times the rolling-horizon scheduler moved it to another robot
    # [수정 2026-11-18] W2: State Diagram v4 의 LOADED -> SERVING. 적재 뒤
    # 테이블행 구간을 처음 나아갔을 때 SERVING 을 한 번만 내기 위한 표시
    serving_sent: bool = False
    # [수정 2026-12-17] 작업 지시 72: 조리가 끝나기 전에 만든 SERVE 가 기다리는
    # COOK 임무 id('' = 음식이 이미 준비됨)
    cook_id: str = ''
    # [수정 2026-12-23] 작업 지시 99: 쟁반 칸(1부터, 0 = 정하지 않음.
    # tray_capacity
    # 2 이상일 때만 LOAD·UNLOAD 의 params_json 에 실음)과 묶기 대기를 끝낸
    # 이유('' = 아직 판단 전. full timeout none left canceled 등)
    tray_slot: int = 0
    bundle_end: str = ''


@dataclass
class Robot:
    """관제가 보는 AMR 한 대의 상태(보고 값 + 경로·락·양보 상태)."""

    id: str  # pinky1..N
    home: str  # 출발 노드(충전대, roadmap.json homes)
    node: str  # 마지막으로 도착한(서 있는) 노드
    # 가고 있는(락 잡은) 노드. '' 면 node 위에 서 있음, == node 면 그
    # 노드로 복귀(REJOIN) 중
    heading: str = ''
    route: list = None              # list[Step]
    idx: int = 0  # 마지막 도착 route 칸(-1: route[0] 으로 가는 중)
    granted: int = 0  # 허가한 route 칸 번호
    plan_version: int = 0  # 경로 번호(옛 피드백·허가 구분)
    mode: str = 'NORMAL'  # 지금 경로의 모드(NORMAL/GUIDE/YIELD)
    goal: str = ''  # 지금 경로의 목적 노드
    pending_goal: tuple = None      # (goal, mode, next_try)
    task: Task = None  # 수행 중인 임무
    returning: bool = False  # 임무 없이 park 로 가는 중
    # [수정 2026-12-01] T-69: 실측 지도에서 임무 없을 때 쉬는 자리가 홈인지.
    # 임무를 마쳤거나 놓은 로봇(_return_home)은 True, 관리자 이동 명령(MOVE)
    # 을 받은 로봇과 기동 직후는 False(그 자리 유지, T-26·T-45)
    rest_home: bool = False
    # [수정 2026-12-01] T-69: 홈 복귀를 미룬 이유('offline', 'arm', '' = 없음).
    # 끊겼거나 팔 작업 중이면 경로를 내지 않고, 풀리면 tick 이 한 번 보냄
    return_wait: str = ''
    # [수정 2026-12-01] T-69 보완: 홈 복귀 재시도 횟수(계획이 막혀 출발하지
    # 못한 횟수, 경로를 채택하면 0)와 복귀를 포기했는지(알람을 이미 남김)
    return_tries: int = 0
    home_failed: bool = False
    # [수정 2026-12-17] T-133: 마커 도킹 실패 이유(DOCK_FAULTS, '' = 없음).
    # 관리자 알람용. 다음에 한 구간이라도 나아가면 지움
    dock_fault: str = ''
    arm_busy: str = ''  # 진행 중인 서빙 팔 작업('' = 없음)
    # [수정 2026-12-11] 작업 지시 48 B(R05-07, T-112): 정지(ESTOP·PAUSE)로
    # 취소한 서빙 팔 작업의 결과를 기다리기 시작한 시각(-1 = 없음)과, 그
    # 결과가 오면(또는 ARM_STOP_WAIT 뒤) 재개할 임무 id('' = 없음)
    arm_stop_at: float = -1.0
    arm_resume: str = ''
    arm_until: float = 0.0  # 팔 작업이 끝날 예상 시각
    estop: bool = False  # 비상 정지 또는 일시 중단 중
    # [수정 2026-12-11] 작업 지시 47 B(R10-01, T-108): battery 는 판단값(최근
    # battery_window 초 보고값의 상위 백분위), battery_raw 는 마지막 보고값
    battery: float = 100.0  # 판단에 쓰는 배터리(0~100)
    battery_raw: float = 100.0  # 로봇이 마지막으로 보고한 배터리(0~100)
    # 판단값 창: (시각, 보고값). 충전 표시가 꺼지는 순간 비움
    batt_hist: list = field(default_factory=list)
    charging: bool = False  # 충전 중(로봇 보고 또는 관제 판단)
    # [수정 2026-12-14] 작업 지시 52(T-120): 충전 판단을 관제로. 로봇이
    # 보고한 충전(시뮬·proto)과 관제가 원값으로 판단한 충전을 따로 둠
    charge_reported: bool = False  # 로봇이 보고한 충전
    charge_judged: bool = False  # 관제 판단 충전(홈에서 원값 위로 뜀)
    # 원값 이상값 거르기: 받아들인 수준, 보류 중인 값과 그 시작 시각
    batt_acc: float = None
    batt_pend: float = None
    batt_pend_since: float = 0.0
    batt_accepted: bool = True  # 마지막 원값을 받아들였는지(battery.csv)
    # 뜀을 받아들인 뒤 원래 수준으로 돌아오면 튐으로 보고 되돌리기 위한 값:
    # 뜀 전 수준, 받아들인 시각, 뜀이 시작된 시각, 이번 원값이 되돌림인지
    batt_prev: float = None
    batt_jump_at: float = 0.0
    batt_jump_from: float = 0.0
    batt_reverted: bool = False
    # 충전 판단: 후보 시작 시각(-1 = 아님), 그때의 받아들인 수준·판단값,
    # 충전 중 원값 기준, 내려간 시작 시각, 충전이 끝난 시각
    chg_since: float = -1.0
    chg_base: float = 0.0
    chg_batt: float = 0.0
    chg_ref: float = 0.0
    chg_off_since: float = -1.0
    charge_end: float = -1.0
    # 충전 중·충전 직후 고정한 판단값(None = 고정 아님)
    batt_frozen: float = None
    x: float = 0.0  # 보고 위치(지도 좌표, m)
    y: float = 0.0
    yaw: float = 0.0  # 보고 방향(rad)
    # [수정 2026-11-18] P2: 실기기 RobotStatus.state 를 담으므로 이름을 고침
    # (예전 sim_state)
    reported_state: str = ''
    wait_since: float = None  # 허가를 기다리기 시작한 시각
    blocked_by: str = ''  # 다음 노드를 막은 로봇
    last_replan: float = 0.0  # 마지막 정체 처리 시각
    held: set = field(default_factory=set)  # 락을 잡은 노드들
    dist: float = 0.0  # 누적 주행 거리(m, 지표)
    # [수정 2026-12-05] 작업 지시 29 Q-2: 주석 2초 → STATUS_TIMEOUT_SEC
    online: bool = False  # 상태 보고가 STATUS_TIMEOUT_SEC 안에 옴
    last_status: float = 0.0  # 마지막 상태 보고 시각
    needs_replan: bool = False  # 다음 tick 에서 다시 계획
    park: str = ''                  # where this robot waits when idle (charger or standby spot)
    yield_to: str = ''              # robot we stepped aside for; we resume only once it has passed
    yield_from: str = ''            # node we vacated for it
    yield_until: float = 0.0        # give up waiting for it after this time
    yield_note: str = ''            # robot we wait for on our own (short) path instead of driving a long way round
    last_yield: float = -1e9        # last time we stepped aside by choice (not twice within 10 s)
    error: str = ''                 # error the robot reports itself (device_state.ERROR name, '' = none)
    fail_count: int = 0             # failed routes in a row (reset by the next reached node)
    # [수정 2026-12-14] 작업 지시 53(T-121): 막힌 길(NAV2_FAILED) 처리 상태.
    # fail_count 와 달리 노드를 지나가도 지우지 않음(임무·목적지 단위 누적).
    # blk_key: (임무 id, 목적지), blk_seg: 마지막으로 기다린 막힌 노드,
    # blk_detours: 쓴 우회 횟수, blk_hold_until: 이 시각까지 기다림(공동
    # 계획에서 뺌), blk_retry_at: 알람 뒤 다시 시도할 시각(0 = 아님),
    # blk_alarm_since: PATH_BLOCKED 알람 시작 시각(None = 아님)
    blk_key: tuple = None
    blk_seg: str = ''
    blk_detours: int = 0
    blk_hold_until: float = 0.0
    blk_retry_at: float = 0.0
    blk_alarm_since: float = None
    avoid_node: str = ''            # node the robot could not reach: plan round it until avoid_until
    avoid_until: float = 0.0
    # [수정 2026-11-17] T-23: 같은 판단을 다시 기록하지 않기 위한 표시
    wait_note: tuple = None  # 마지막 PLAN_WAIT 기록 키
    skip_note: tuple = None  # 마지막 YIELD_SKIP 기록 키
    # [수정 2026-11-17] T-24: 이 시각까지는 우선순위를 뒤집지 못함
    # (방금 뒤집은 상대를 되뒤집어 서로 계획을 무효화하는 것 방지)
    no_flip_until: float = 0.0
    # [수정 2026-11-17] 기동 후 출발 노드 자동 이동(auto_home)용 상태.
    # homed: 이번 관제 실행에서 자동 이동을 이미 처리함(성공·생략 모두)
    homed: bool = False
    still_pos: tuple = None         # 서 있다고 본 기준 위치
    still_since: float = 0.0        # 그 위치에 머문 시작 시각
    home_retry: float = 0.0         # 이 시각 전에는 다시 시도하지 않음
    # [수정 2026-11-20] T-45: 임무 뒤 홈 복귀를 이 시각 전에는 다시 시도 안 함
    return_retry: float = 0.0
    # [수정 2026-11-27] T-67: 배터리 낮음(하한 미만에서 켜지고 해제 기준
    # battery_resume 이상에서 꺼짐). 켜져 있는 동안은 하한 미만과 같게 다룸
    batt_low: bool = False
    # [수정 2026-11-27] T-66: 배터리 위험(critical_battery) 알람 이력을 남겼음.
    # 해제 기준(battery_resume) 이상으로 충전되면 끔(다시 내려가면 또 남김)
    crit_alarmed: bool = False
    # [수정 2026-12-17] 작업 지시 76(T-137): FRONT_BLOCKED 보고가
    # 시작된 시각(None = 아님)과 알람 이력을 남겼는지
    front_since: float = None
    front_alarmed: bool = False
    # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역에 막혀 기다리는 이동
    # (목적지, 방식, None = 아님), 마지막으로 내보내 본 시각, 재출발 음성을
    # 기다리는 중이면 (시작 시각, 출발 동작)
    zone_wait: tuple = None
    zone_try: float = -1e9
    restart: tuple = None
    # [수정 2026-12-11] 작업 지시 47 B(T-108): 판단값이 해제 기준 이상이 된
    # 시각(-1 = 아님). battery_resume_hold 초 이어져야 낮음을 끔
    batt_hi_since: float = -1.0
    # [수정 2026-11-20] T-49: 위치를 모를 때 로봇이 보고한 상태('' = 아님)
    localizing: str = ''
    home_note: str = ''             # 마지막으로 기록한 보류 이유
    # [수정 2026-11-17] UR-18: 관리자의 일시 중단(PAUSE). estop 과 함께 켜져
    # 로봇을 세우되, 화면에는 비상 정지가 아닌 "일시 중단"으로 표시
    paused: bool = False
    # [수정 2026-11-17] UR-19: 이상 종류 -> 시작 시각 (알람의 발생 시각)
    fault_since: dict = field(default_factory=dict)
    # [수정 2026-11-17] A3: 상태 보고가 끊긴 시각 (None = 연결됨)
    offline_since: float = None
    # [수정 2026-11-18] W8-3: 같은 목적지 계획 실패 묶음 [목적지, 첫 실패 시각,
    # 알림을 냈는지]. 계획이 성공하거나 목적지가 바뀌면 지움
    plan_fail: list = None
    # [수정 2026-12-11] 작업 지시 48 A(T-111): 정지가 풀린 뒤 이어진 E_STOP
    # 결과 묶음 [목적지, 첫 결과 시각]. 한 구간이라도 나아가거나 다른 결과가
    # 오면 지움. estop_stuck 은 상한을 넘겨 알람을 낸 동안(화면 알람)
    estop_stale: list = None
    estop_stuck: bool = False
    # [수정 2026-12-23] 작업 지시 99: 서빙 묶기. riders 는 task 와 함께
    # 쟁반에 실린 같은 주문의 다른 SERVE(실린 순서), bundle_since 는 조리대에서
    # 남은 접시를 기다리기 시작한 시각(None = 기다리지 않음), bundle_kick 은
    # 앞 임무를 놓은 뒤 팔 작업 결과가 오면 다음 임무를 이어 갈지
    riders: list = field(default_factory=list)
    bundle_since: float = None
    bundle_kick: bool = False
    # [수정 2026-12-23] 작업 지시 99 보충 2:
    # 기다림이 스스로 풀리지 않는 이유(COOK_SUSPENDED,
    # NO_SLOT, '' = 없음)와 그 알람 이력을 남겼는지
    bundle_stuck: str = ''
    bundle_alarmed: bool = False


class CookJob:
    """조리 작업 하나의 진행 상태(레시피 공정을 차례로 수행).

    Args:
        task: COOK 임무.
        ops: _recipe 가 만든 공정 목록.
    """

    def __init__(self, task, ops):
        self.task, self.ops, self.pc = task, ops, 0  # pc: 지금 할 ops 번호
        self.busy = False            # an arm job / timer is running
        # [수정 2026-12-17] 작업 지시 72: 지금 팔 작업을 시작한 때, 끝날 때가
        # 가깝다고 알렸는지(READY_SOON)
        self.op_at, self.soon = 0.0, False
        # [수정 2026-12-01] 작업 지시 24 F1·F7: 진행 중인 팔 작업의 arm_id,
        # 관제 쪽 제한 시각, 취소를 보낸 시각(None = 안 보냄)
        self.arm, self.deadline, self.cancel_at = '', 0.0, None
        self.until = 0.0  # 타이머 끝 시각(0 = 없음)
        self.retries = 0  # 덜 익어 다시 튀긴 횟수
        self.wait_doneness_since = None  # 익힘 판정 대기 시작
        self.label = 'QUEUED'  # 화면용 공정 단계 이름
        # [수정 2026-12-05] 작업 지시 28 1번(R16-05): 이 작업이 잡은 받는 곳
        # 칸(SLOT: 자원)과 내놓기(PLACE_HANDOFF)를 보냈는지. 취소 때 칸 반환용
        self.slots, self.placed = [], False
        # [수정 2026-12-11] 작업 지시 47 C-9(T-109): 자원 잡기를 기다리기
        # 시작한 시각(None = 기다리지 않음)
        self.acq_wait = None


# [수정 2026-11-18] W2: 공정 단계 이름을 State Diagram v4 의 조리 작업 상태로
def _cook_state(job: CookJob) -> str:
    """조리 작업의 v4 상태를 돌려준다.

    Args:
        job: 조리 작업.

    Returns:
        WAIT_ARM(팔을 아직 잡지 못함), PROCESS(공정 수행 중),
        HANDOFF(인계대 배치 중), DONE, CANCELED 중 하나.
    """
    if job.task.state == 'CANCELED':
        return 'CANCELED'
    if job.task.state == 'DONE' or job.label == 'READY':
        return 'DONE'
    if job.label == 'QUEUED':
        return 'WAIT_ARM'
    if job.label == 'PLACE_HANDOFF':
        return 'HANDOFF'
    return 'PROCESS'


class FleetCore:
    """관제 코어: 임무 배정, 경로 계획, 통행 허가(교통 계층), 조리 셀 조율.

    입력은 on_* 메서드와 tick(now), 출력은 io(FleetIO)로만 나감.

    Args:
        io: 출력 구현(FleetIO).
        robot_ids: 관제할 AMR id 목록.
        scheduler: 배정기 이름(SCHEDULERS).
        planner: 경로 계획기 이름(PLANNERS).
        speed: 일반 주행 속도(m/s).
        guide_speed: 손님 안내 속도(m/s).
        cook_time_scale: 조리 시간 축소 배율(시간 / 이 값).
        stall_timeout: 허가를 이 시간(초) 넘게 못 받으면 정체 처리.
        min_battery: 이보다 낮으면(%) 새 임무를 주지 않음.
        handoff_slots: 음식 받는 곳 한 곳에 둘 수 있는 접시 수.
        use_doneness: 튀긴 뒤 AI 익힘 판정을 기다림.
        plan_speed_factor: 계획 속도 = 주행 속도 x 이 값.
        use_standby: 임무 없는 로봇을 대기 위치에도 세움(가상 매장).
        standby_min_battery: 이보다 낮으면(%) 대기 대신 충전대로.
        prefer_yield: 먼 우회 대신 기다리거나 비켜 섬.
        yield_detour_ratio: 먼 우회 기준(최단 거리의 배수).
        yield_detour_min: 먼 우회 기준(최단 거리 + 이 값, m).
        yield_max_wait: 기다리는 계획이 우회보다 늦어도 되는 시간(초).
        route_retries: 주행 실패 뒤 자동 재계획 횟수.
        off_node_dist: 노드에서 이 거리(m) 넘게 벗어나면 노드 밖.
        rejoin_max_dist: 노드 복귀로 고를 노드의 최대 거리(m).
        pv_base: 경로 번호 시작값(None 이면 시각 기반).
        auto_home: 기동 후 출발 노드로 한 번 이동(실측 지도).
        auto_home_settle: 자동 이동 전에 서 있어야 하는 시간(초).
        offline_hold: 끊긴 로봇의 임무를 보류하기까지의 시간(초).
        plan_overhead: 계획의 구간 지연(초).
        rng_seed: 관제 난수 씨앗(None 이면 매번 다름).
        serving_robots: SERVE·COLLECT 를 맡길 로봇(비면 모든 로봇).
        serving_arm_always_online: True 면 로봇 서빙 팔의 OFFLINE 보고를
            대기(IDLE)로 봄. False 면 OFFLINE 판정·알람·배정 제외를 함.
        pos_block_dist: 서 있는 로봇 보고 위치의 점유 거리(m).
        critical_battery: 이보다 낮으면(%) 관리자 알람 CRITICAL_BATTERY
            (0 이하면 끔, T-66. 임무·주행은 바꾸지 않음).
        battery_resume: 배터리 낮음을 푸는 기준(%). min_battery 보다 작으면
            min_battery 와 같게 봄(T-67).
        cooking: 실측 지도에서도 조리(COOK) 임무를 받음(매장 시뮬). 기본
            False 는 예전처럼 실측 지도의 COOK 거절. 가상 매장은 늘 받음.
        battery_window: 배터리 판단값 창(초, 0 이하면 보고값 그대로, T-108).
        battery_quantile: 판단값 백분위(0~1, T-108).
        battery_resume_hold: 판단값이 해제 기준 이상으로 이 초만큼 이어져야
            배터리 낮음을 끔(창이 있을 때만, 0 이하면 바로, T-108).
        battery_jump_pct: 받아들인 수준에서 원값이 이보다 크게(%p) 바뀌면
            바로 쓰지 않고 보류(0 이하면 거르지 않음, T-120).
        battery_jump_hold: 보류 값 근처가 이 초만큼 이어지면 받아들임(90 은
            2026-12-14 pinky1 의 0 % 135 s 를 거르는 값. 받아들인 뒤 창
            길이 안에 뜀 전 수준으로 돌아오면 튐으로 보고 되돌림).
        battery_jump_band: 보류 값 "근처"의 폭(%p).
        charge_confirm_sec: 홈에서 원값이 위로 뛴 상태가 이 초만큼
            이어지면 충전, 충전 중 아래로 뛴 상태가 이어지면 해제.
        charge_full_pct: 원값이 이 % 이상이고 charge_full_rise 이상
            오른 채 이어져도 충전(100 % 로 잘려 뜀이 작게 보일 때).
        charge_full_rise: 위 조건의 최소 상승(%p).
        charge_settle_sec: 충전이 끝난 뒤 판단값을 이 초 동안 고정.
        charge_block_reported: 로봇이 보고한 충전도 임무에서 뺌.
        block_wait: 막힌 구간의 첫 실패 뒤 같은 길로 다시 가기 전 기다림(초,
            T-121).
        block_detour_max: 막힌 길 우회 한도(임무·목적지 단위). 넘으면 서서
            PATH_BLOCKED 알람.
        block_retry_sec: 알람 뒤 처음부터 다시 시도하는 간격(초).
        cell_cook_sec: 볶음밥 셀 작업(COOK_FRIED_RICE)의 계획 시간(초,
            모의 팔 시간, T-109).
        cook_arm_base: 조리 팔 대기 자세(도) {팔: 관절 6개}. None 이면
            COOK_ARM_BASE_DEG(T-109).
        cook_arm_tol: 대기 자세 닿음 기준(도, T-109).
        guide_start_hold: 안내 시작(AT_START) 뒤 출발 전에 서 있는 시간(초).
            0 이면 바로 출발. 기본 0 은 오프라인 도구용이고 task_manager
            기본은 3.5(작업 지시 66).
        guide_arrive_hold: 자리 도착(ARRIVED) 뒤 임무를 끝내기 전에 서 있는
            시간(초). 기본 0, task_manager 기본은 2.0(작업 지시 66).
        serve_lead_sec: 조리가 끝날 예정 시각보다 이만큼(초) 먼저 서빙 로봇을
            보내 대기 자리에서 기다리게 함. 0 이면 조리가 끝난 뒤에 보냄.
            조리대 대기 줄이 있는 지도에서만 씀(작업 지시 72).
        greet_wait_sec: 안내 로봇이 입구에 들어가기 전에 옆 자리가 비기를
            기다리는 최대 시간(초). 넘으면 돌지 않고 인사(작업 지시 93).
        greet_turn_tol_deg: 손님 쪽(roadmap.json 의 greet_yaw_deg)에서 벗어난
            각이 이 안이면 돌지 않음(도, 작업 지시 93).
        front_alarm_sec: 로봇이 FRONT_BLOCKED(앞이 막혀 섬)를 이 시간(초)
            넘게 보고하면 관리자 알람. 0 이면 내지 않음(작업 지시 76).
        tray_capacity: 한 로봇이 한 번에 싣는 접시 수. 2 이상이면 같은
            주문(order_id)·같은 받는 곳의 남은 접시를 조리대에서 기다렸다가
            함께 싣고 출발(서빙 묶기). 1 이면 예전과 같음(작업 지시 99).
            보충 2(2026-12-23): bundle_wait_sec 삭제. 사용자 결정
            "무조건 음식을 다 실어야 출발". 같은 주문의 남은 접시가 모두
            실리거나 취소될 때까지 기다림. 같은 주문은 연달아 조리.

    [수정 2026-12-11] 작업 지시 47 C-10(T-109): 인자 cook_cell 삭제. 볶음밥은
    늘 양팔 조리 셀 공정.
    [수정 2026-12-11] 작업 지시 48 E(T-115): 셀 공정은 도구 동작 하나뿐.
    """

    def __init__(self, io: FleetIO, robot_ids=('pinky1', 'pinky2', 'pinky3'), scheduler=DEFAULT_SCHEDULER,
                 planner=DEFAULT_PLANNER, speed=0.08, guide_speed=0.05, cook_time_scale=20.0,
                 stall_timeout=3.0, min_battery=25.0, handoff_slots=3, use_doneness=True,
                 plan_speed_factor=0.9, use_standby=True, standby_min_battery=40.0, prefer_yield=True,
                 yield_detour_ratio=1.4, yield_detour_min=0.4, yield_max_wait=25.0, route_retries=2,
                 off_node_dist=0.06, rejoin_max_dist=1.0, pv_base=None,
                 auto_home=False, auto_home_settle=3.0, offline_hold=10.0,
                 plan_overhead=0.0, rng_seed=None, serving_robots=(),
                 pos_block_dist=0.12, critical_battery=5.0,
                 battery_resume=30.0, cooking=False,
                 battery_window=60.0, battery_quantile=0.9,
                 battery_resume_hold=10.0,
                 battery_jump_pct=15.0, battery_jump_hold=90.0,
                 battery_jump_band=5.0, charge_confirm_sec=30.0,
                 charge_full_pct=99.0, charge_full_rise=5.0,
                 # [수정 2026-12-14] 작업 지시 52 후속(사용자 결정): 60 → 120
                 charge_settle_sec=120.0, charge_block_reported=False,
                 block_wait=10.0, block_detour_max=2,
                 block_retry_sec=20.0,
                 cell_cook_sec=100.0, cook_arm_base=None,
                 cook_arm_tol=COOK_ARM_BASE_TOL,
                 guide_start_hold=0.0, guide_arrive_hold=0.0,
                 serve_lead_sec=0.0, front_alarm_sec=0.0,
                 restart_voice_sec=0.0, incident_file='',
                 greet_wait_sec=10.0, greet_turn_tol_deg=25.0,
                 serving_arm_always_online=True,
                 tray_capacity=1):
        # [수정 2026-12-23] 작업 지시 99 보충 2:
        # 인자 bundle_wait_sec(보충 1 기본 300초)
        # 삭제. 사용자 결정으로 시간 제한 없이 다 실어야 출발
        # [수정 2026-12-23] 작업 지시 99: 한 로봇이 한 번에 싣는 접시 수
        # (1 = 묶지 않음, 예전과 같음)와 같은 주문의 남은 접시를 기다리는
        # 최대 시간(초)
        self.tray_capacity = max(1, int(tray_capacity))
        # [수정 2026-12-17] 작업 지시 78(T-139): 정지를 풀 때 재출발 음성이
        # 시작되기를 기다리는 최대 시간(초, 0 = 음성 없이 바로)
        self.restart_voice_sec = restart_voice_sec
        # [수정 2026-12-17] 작업 지시 76(T-137): 로봇이 이 시간(초) 넘게
        # FRONT_BLOCKED 를 보고하면 관리자 알람(0 = 내지 않음)
        self.front_alarm_sec = front_alarm_sec
        # [수정 2026-12-17] 작업 지시 72: 조리가 끝나기 전에 보낼 시간(초)
        self.serve_lead_sec = serve_lead_sec
        self.io = io  # 출력: 경로·허가·팔 작업·로그
        # [수정 2026-12-16] 작업 지시 66: 로봇 화면(happy, 도착 문구)을 보여
        # 주는 동안 서 있는 시간(초)
        self.guide_start_hold = guide_start_hold
        self.guide_arrive_hold = guide_arrive_hold
        # [수정 2026-12-01] 실측 지도 매장 시뮬: COOK 을 받을지(기본 거절)
        self.cooking = cooking
        # [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 스위치 삭제
        # (볶음밥은 늘 양팔 조리 셀 공정). 셀 작업 계획 시간, 조리 팔 대기
        # 자세·닿음 기준과 받은 관절값(팔 -> (시각, 도 6개))
        self.cell_cook_sec = cell_cook_sec
        self.cook_arm_base = dict(cook_arm_base or COOK_ARM_BASE_DEG)
        self.cook_arm_tol = cook_arm_tol
        self.arm_joints = {}
        # [수정 2026-11-20] T-52: 서 있는 다른 로봇의 보고 위치에서 이 거리(m)
        # [수정 2026-12-17] 작업 지시 70: 지도별 거리(v07 0.20)로 나눈 뒤에도
        # 이 값(0.155 기준)은 그대로 둠
        # 안의 노드는 허가·계획하지 않음. SAFE_DIST 0.155 에서 서 있을 때의
        # 위치 추정 흔들림 여유 0.035(실기기 AMCL 흔들림 +-2~3 cm)를 뺀 값.
        # W1-B1 15.7 cm 처럼 가까운 노드도 노드 위 +-3 cm 흔들림(12.7 cm)은
        # 막지 않고, 09 의 5.9 cm 벗어남(B1 까지 9.9 cm)은 막음
        self.pos_block_dist = pos_block_dist
        # [수정 2026-11-27] T-66: 배터리 위험 알람 기준(%). 알람만 냄
        self.critical_battery = critical_battery
        # [수정 2026-11-27] T-67: 배터리 낮음 해제 기준(경계 출렁임 처리)
        self.battery_resume = battery_resume
        # [수정 2026-12-11] 작업 지시 47 B(R10-01, T-108): 배터리 판단값 =
        # 최근 battery_window 초 보고값의 battery_quantile 백분위(주행 부하로
        # 아래로 튀는 전압 기반 값을 거름). 1초마다 BATTERY_SAMPLE 기록
        self.battery_window = battery_window
        self.battery_quantile = battery_quantile
        # [수정 2026-12-11] 작업 지시 47 B(T-108): 창 안에 높은 값과 낮은 값이
        # 섞이면 판단값이 두 값 사이를 오가며(예: 4 ↔ 31 %) 낮음·위험 알람이
        # 1초에 여러 번 켜졌다 꺼졌음(v07 시뮬). 해제는 이어진 시간을 봄
        self.battery_resume_hold = battery_resume_hold
        # [수정 2026-12-14] 작업 지시 52(T-120): 원값 이상값 거르기와 관제
        # 충전 판단 기준(잠정값, 2026-12-14 실기기 기록 기준). 뜻은 클래스
        # docstring. charge_block_reported: 로봇이 보고한 충전(proto 충전대)도
        # 임무 배정에서 뺄지(기본 False = 관제 판단 충전만 뺌)
        self.battery_jump_pct = battery_jump_pct
        self.battery_jump_hold = battery_jump_hold
        self.battery_jump_band = battery_jump_band
        self.charge_confirm_sec = charge_confirm_sec
        self.charge_full_pct = charge_full_pct
        self.charge_full_rise = charge_full_rise
        self.charge_settle_sec = charge_settle_sec
        self.charge_block_reported = charge_block_reported
        # [수정 2026-12-14] 작업 지시 53(T-121): 막힌 길 처리 기준(사용자 결정)
        self.block_wait = block_wait
        self.block_detour_max = block_detour_max
        self.block_retry_sec = block_retry_sec
        self._batt_log_at = float('-inf')
        # [수정 2026-11-20] T-47: 서빙 팔을 올린 로봇. 비면 모든 로봇이
        # SERVE·COLLECT 를 받음(예전 동작, 시뮬·벤치)
        self.serving_robots = set(serving_robots)
        # [수정 2026-12-21] 작업 지시 95(T-154, 사용자 결정): 서빙 팔을 늘
        # 온라인으로 봄(on_arm_status 한 곳에서 바꿈). 실제로는 끊긴 로봇
        self.serving_arm_always_online = serving_arm_always_online
        self.arm_link_lost = set()
        # [수정 2026-11-17] A3: 로봇이 이 시간(초) 넘게 끊겨 있으면 진행 중인
        # 임무를 OFFLINE 으로 보류(관리자가 RETRY_TASK 로 재개)
        self.offline_hold = offline_hold
        self.graph = Graph()  # 지도(map_id 는 FRYBOT_MAP_ID)
        # [수정 2026-12-05] 작업 지시 30 R05-01: 도크 노드. 로봇은 도크로
        # 끝나는 경로의 마지막 구간(앞 노드 -> 도크)만 도킹으로 들어감
        self.dock_nodes = set(layout_docks()) & set(self.graph.nodes)
        # 아래 값들은 생성자 인자 그대로(뜻은 클래스 docstring)
        self.speed, self.guide_speed = speed, guide_speed
        self.cook_scale = cook_time_scale
        self.stall_timeout = stall_timeout
        self.min_battery = min_battery
        self.use_doneness = use_doneness
        self.plan_speed_factor = plan_speed_factor
        # [수정 2026-11-18] W6(E1, R5-4): 계획의 구간 지연(초). 구간 시간 =
        # 지연 + 거리 / (속도 x plan_speed_factor). 손님 안내 구간의 실측
        # 지연은 없어 같은 값을 씀(가정). 기본 0.0 = 예전과 같음
        self.plan_overhead = plan_overhead
        # [수정 2026-11-18] W8-1: 물러난 뒤 다시 시도하는 시각을 흩는 난수.
        # 전역 random 대신 관제 코어의 생성기(rng_seed=None 이면 매번 다름)
        self.rng = random.Random(rng_seed)
        # 대기 위치 사용과 그 배터리 하한(가상 매장 _park_goal)
        self.use_standby, self.standby_min_battery = use_standby, standby_min_battery
        # Yielding: when the planner's answer to another robot on our path is a long way round (longer than
        # ratio x shortest and shortest + min metres), wait for it on the short path (at most yield_max_wait seconds
        # later than the detour), or back into a side spot until it has passed.
        self.prefer_yield, self.yield_detour_ratio = prefer_yield, yield_detour_ratio
        self.yield_detour_min, self.yield_max_wait = yield_detour_min, yield_max_wait
        self.route_retries = route_retries           # automatic re-plans after a route the robot could not drive
        self.off_node_dist, self.rejoin_max_dist = off_node_dist, rejoin_max_dist
        # [수정 2026-11-17] 실기기는 정확한 출발 위치에 놓고 시작할 수 없음.
        # auto_home 이면 위치가 잡힌 로봇을 출발 노드(homes)로 한 번 보냄.
        # auto_home_settle: 위치 보고가 이 시간(초) 동안 3 cm 안에 머문 뒤
        # 출발(AMCL 초기 자세가 들어온 직후의 위치 변동을 피함)
        self.auto_home, self.auto_home_settle = auto_home, auto_home_settle
        # Plan versions never repeat across restarts of the Task Manager (a robot may still hold permissions of the
        # previous session): start from the clock, 1024 versions per second of wall time, below 2^30.
        self.pv_base = ((int(time.time()) & 0xFFFFF) << 10) if pv_base is None else pv_base
        self.scheduler = make_scheduler(scheduler)  # 배정기(SCHEDULERS)
        self.scheduler.core = self  # rmf_task 배정기가 코어를 봄
        self.planner = make_planner(planner)  # 경로 계획기(PLANNERS)
        self.robots = {}  # 로봇 id -> Robot
        self.locks = {}                      # node -> robot id
        for rid in robot_ids:                 # any number of AMRs: the home spots come from the layout
            home = self.graph.home_of(rid)
            r = Robot(rid, home, home, plan_version=self.pv_base)
            r.x, r.y = self.graph.nodes[home]
            r.park = home
            # 가상 매장: 홈 노드에서 시작한다고 보고 락을 잡음. 실측 지도는
            # 첫 IDLE 상태 보고 때 가까운 노드를 잡음(on_robot_status)
            if not self.graph.map_id:
                r.held = {home}
                self.locks[home] = rid
            self.robots[rid] = r
        self.tasks = {}  # 임무 id -> Task
        self.seq = 0  # 임무 id 일련번호
        # cooking cell
        self.cook_jobs = []  # 진행 중인 CookJob
        # 조리 자원 -> 잡은 COOK 임무 id(None = 비어 있음)
        self.res_owner = {'ARM_A': None, 'ARM_B': None, 'FRYER': None, 'WOK': None}
        # 음식 받는 곳 -> 놓인 접시 수(SERVE 의 LOADED 때 줄어듦)
        self.slots = {'FRY_PICKUP': 0, 'WOK_PICKUP': 0}
        # [수정 2026-12-05] 작업 지시 35 C: 조리 팔 복귀 상태(팔 → dict(state
        # RUNNING|OK|FAIL|SKIPPED, reason, t)), 남은 복귀 순서
        self.arm_recover = {}
        self.recover_queue = []
        # [수정 2026-12-05] 작업 지시 28 6번: 전체 비상 정지(ESTOP ALL) 중
        self.all_stopped = False
        # [수정 2026-12-05] 작업 지시 31 R05-03: RESUME ALL 이 되돌릴 것만
        # 기억. 이번 ESTOP ALL 이 새로 세운 로봇, 그때 E_STOP 으로 보류한
        # 임무(임무 id -> 로봇 id), 풀지 않고 남길 로봇(로봇 id -> 이유)
        self.all_stop_robots = set()
        self.all_stop_tasks = {}
        self.all_stop_held = {}
        self.slot_cap = handoff_slots  # 받는 곳 한 곳의 최대 접시 수
        self.doneness = {}                   # cook task id -> (decision, stamp)
        # [수정 2026-11-17] UR-17, 19: 팔이 스스로 보고한 상태
        # (/fleet/arm_status). arm id -> dict(state, job, task_id, error, t)
        self.arm_reports = {}
        self.arm_fault_since = {}            # 조리 팔 id -> 이상 시작 시각
        # 지표(벤치·화면 metrics): 허가 수, 락 대기·계획 대기 시간(초),
        # 재계획·물러남·계획 실패·양보·재배정 횟수, 계획 시간(ms) 등
        self.m = dict(grants=0, blocked_wait=0.0, planned_wait=0.0, replans=0, retreats=0, plan_fail=0,
                      plan_calls=0, plan_ms=0.0, tasks_done=0, stalls=0, flips=0, joint_plans=0, joint_fail=0,
                      reassign=0, yields=0, rejoins=0, route_retries=0)
        self.now = 0.0  # 관제 시계(마지막 tick 의 now)
        # [수정 2026-12-17] 작업 지시 72: 조리대 차례
        self.cq = CounterQueue(self)
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 잠금(저장된 것도 읽음)
        self.inc = IncidentManager(self, incident_file)
        # [수정 2026-12-21] 작업 지시 93: 입구 옆 자리 잡기와 회전
        self.greet = Entrance(self, greet_wait_sec, greet_turn_tol_deg)
        # [수정 2026-12-21] 작업 지시 94(T-153): 주차한 로봇 앞에서 돌지 않게
        self.clear = Clearance(self)
        # [수정 2026-11-17] T-23: 양보하지 않은 이유(기록용, 판단에는 쓰지 않음)
        self._yield_why = ''
        self._last_tick = None  # 지난 tick 시각(dt 계산)
        self._last_rebalance = 0.0  # 마지막 재배정 비교 시각

    # ------------------------------------------------------------------ algorithms (hot swap)
    def set_scheduler(self, name):
        """배정기를 실행 중에 바꾼다(관리자 SET_SCHEDULER).

        Args:
            name: SCHEDULERS 의 이름([수정 2026-12-11] 작업 지시 48 F: 옛 이름
                hungarian* 는 받지 않음).

        Raises:
            KeyError: 등록되지 않은 이름(make_scheduler).
        """
        self.scheduler = make_scheduler(name)
        self.scheduler.core = self
        self.io.log('SET_SCHEDULER', result=name)

    def set_planner(self, name):
        """경로 계획기를 바꾸고 진행 중인 경로를 새 계획기로 다시 계획한다.

        Args:
            name: PLANNERS 의 이름.

        Raises:
            KeyError: 등록되지 않은 이름(make_planner).
        """
        self.planner = make_planner(name)
        self.io.log('SET_PLANNER', result=name)
        for r in self.robots.values():        # re-plan running routes with the new algorithm
            if r.route and not r.estop:
                self._start_move(r, r.goal, r.mode, replan=True)

    # ------------------------------------------------------------------ task intake
    def submit_task(self, type, visit_id=0, order_id=0, item_id=0, table_id=0, menu='', priority=0):
        """새 임무를 접수한다(central_control 의 /fms/submit_task).

        COOK 은 바로 조리 셀에 넣고, 나머지는 PENDING 으로 두어 tick 의
        _schedule 이 배정한다.

        Args:
            type: GUIDE, SERVE, COLLECT, COOK.
            visit_id: 방문 id.
            order_id: 주문 id.
            item_id: 주문 항목 id.
            table_id: 테이블 번호.
            menu: 메뉴 이름(SERVE·COOK).
            priority: 우선순위. 0 이면 PRIORITY 의 기본값.

        Returns:
            새 임무 id.

        Raises:
            ValueError: 서빙 팔 로봇이 없거나, 지도에 필요한 지점이 없거나,
                모르는 임무 종류·COOK 메뉴일 때.
            KeyError: 가상 매장에서 모르는 메뉴의 SERVE.
        """
        # [수정 2026-11-20] 실측 지도에서 무조건 거절하던 것을, 그 임무에
        # 필요한 지점이 지도(roadmap.json 의 stations)에 있으면 받도록 바꿈
        # [수정 2026-11-20] T-47: 서빙 팔이 있는 로봇이 이 관제에 하나도
        # 없으면 SERVE·COLLECT 를 받지 않음(있으면 그 로봇이 빌 때까지 대기)
        if (type in ARM_TASKS and self.serving_robots
                and not self.serving_robots & set(self.robots)):
            raise ValueError(
                f'no robot with a serving arm for {type}: serving_robots='
                f'{sorted(self.serving_robots)}, robots={sorted(self.robots)}')
        if self.graph.map_id:
            missing = self._missing_stations(type, table_id, menu)
            if missing:
                raise ValueError('Restaurant stations are not defined on '
                                 f'this map: {", ".join(missing)}')
        self.seq += 1
        t = Task(f'{type[0]}{self.seq:04d}', type, visit_id, order_id, item_id, table_id, menu,
                 priority or PRIORITY.get(type, 1), self.now)
        self.tasks[t.id] = t
        if type == 'COOK':
            t.state = 'IN_PROGRESS'
            self.cook_jobs.append(CookJob(t, self._recipe(menu)))
        else:
            t.phases = self._program(t)
            t.start_node = self.graph.resolve(t.phases[0][1])
            # [수정 2026-12-17] 작업 지시 72: 조리 중에 만든 서빙
            if type == 'SERVE' and item_id and self.serve_lead_sec > 0:
                t.cook_id = next(
                    (k.id for k in reversed(list(self.tasks.values()))
                     if k.type == 'COOK' and k.item_id == item_id
                     and k.state != 'DONE'), '')
        self.io.log('TASK_SUBMIT', task_id=t.id, visit_id=visit_id, order_id=order_id, result=type, reason=menu)
        return t.id

    # [수정 2026-11-20] 신규: 실측 지도에서 임무를 받을 수 있는지 확인
    def _missing_stations(self, type: str, table_id: int,
                          menu: str) -> list[str]:
        """이 지도에서 임무를 수행하는 데 빠진 것을 돌려준다.

        Args:
            type: 임무 종류(GUIDE, SERVE, COLLECT, COOK).
            table_id: 테이블 번호.
            menu: 메뉴 이름(SERVE 의 음식 받는 곳을 정함).

        Returns:
            지도에 없는 지점 이름의 목록. 모두 있으면 빈 목록. 조리 팔이
            없는 실측 지도의 COOK, 모르는 메뉴의 SERVE 도 빠진 것으로 침.
        """
        # [수정 2026-12-01] cooking 이면 조리 팔 대역이 있다고 보고 받음
        if type == 'COOK':
            return [] if self.cooking else ['COOK']
        if type == 'SERVE' and menu not in MENU:
            return [f'menu {menu!r}']
        probe = Task('', type, table_id=table_id, menu=menu)
        return [ph[1] for ph in self._program(probe) if ph[0] == 'move'
                and self.graph.resolve(ph[1]) not in self.graph.nodes]

    def _program(self, t):
        """임무 종류별 단계 목록(phases)을 만든다(지점 이름 사용)."""
        tbl = f'T{t.table_id}:serve'                 # serving / collecting point(s) of the table
        if t.type == 'GUIDE':
            # [수정 2026-12-16] 작업 지시 66: 이벤트(화면·음성)는 도착 즉시
            # 내고, 그 뒤 정한 시간만큼 선 다음 움직임(0 이면 예전과 같음)
            # [수정 2026-12-21] 작업 지시 93: 손님 쪽으로 돈 뒤에 이벤트를 냄
            phases = [('move', 'ENTRANCE', 'NORMAL'), *self.greet.phases(),
                      ('event', 'AT_START'),
                      ('hold', 'GUIDE_START', self.guide_start_hold),
                      ('move', f'T{t.table_id}:guide', 'GUIDE'),
                      ('event', 'ARRIVED'),
                      ('hold', 'GUIDE_ARRIVE', self.guide_arrive_hold)]
            return [ph for ph in phases if ph[0] != 'hold' or ph[2] > 0]
        if t.type == 'SERVE':
            pickup = MENU[t.menu]['pickup']
            return [('move', pickup, 'NORMAL'), ('arm', 'LOAD', 3.0), ('event', 'LOADED'),
                    ('move', tbl, 'NORMAL'), ('arm', 'UNLOAD', 3.0), ('event', 'DELIVERED')]
        if t.type == 'COLLECT':
            return [('move', tbl, 'NORMAL'), ('arm', 'COLLECT_DISHES', 4.0), ('event', 'COLLECTED'),
                    ('move', 'DISH_RETURN', 'NORMAL'), ('arm', 'RETURN_DISHES', 3.0), ('event', 'RETURNED')]
        raise ValueError(t.type)

    # ------------------------------------------------------------------ main loop
    def tick(self, now):
        """관제 한 주기(task_manager_node 는 0.1초마다 부름).

        끊김 판정, 배정, 재계획, 통행 허가, 홈 복귀, 조리 셀을 처리한다.

        Args:
            now: 지금 시각(초). ROS 노드는 time.time(), 모의는 모의 시각.
        """
        dt = 0.0 if self._last_tick is None else now - self._last_tick
        self._last_tick = self.now = now
        # [수정 2026-11-17] A3: 끊김 판정을 지도와 무관하게 함(전에는 실측
        # 지도에서만 해서 가상 매장 시뮬로는 이 경로를 볼 수 없었음). 끊긴
        # 로봇에는 새 허가·재계획·배정을 하지 않고, 오래 끊기면 임무를 보류.
        # 락은 시간으로 풀지 않음(로봇이 어디 있는지 모름)
        for robot in self.robots.values():
            # [수정 2026-11-24] 끊김 판정 2.0 → 1.0 s: 로봇의 fms_timeout
            # (1.0 s)과 같은 기준으로 맞춤. 실기기 확인 필요
            # [수정 2026-12-05] 작업 지시 29 Q-2: 값은 STATUS_TIMEOUT_SEC
            if robot.online and \
                    now - robot.last_status > STATUS_TIMEOUT_SEC:
                robot.online, robot.offline_since = False, now
                self.io.log('ROBOT_OFFLINE', robot_id=robot.id,
                            zone_id=robot.node, result='FAIL',
                            task_id=robot.task.id if robot.task else '')
            task = robot.task
            if not robot.online and robot.offline_since is not None \
                    and now - robot.offline_since > self.offline_hold \
                    and task and task.state == 'IN_PROGRESS':
                self._suspend(task, 'OFFLINE')
        # [수정 2026-12-11] 작업 지시 48 B(T-112): 정지로 취소한 서빙 팔
        # 작업의 결과가 ARM_STOP_WAIT 넘게 없으면 결과 없이 팔을 놓음
        for robot in self.robots.values():
            if robot.arm_stop_at >= 0 \
                    and now - robot.arm_stop_at > ARM_STOP_WAIT:
                self._arm_stop_done(robot, 'timeout')
        # [수정 2026-12-11] 작업 지시 47 B(R10-06, T-108): 배터리 기록
        self._log_battery()
        self._early_serve_tick()  # [수정 2026-12-17] 작업 지시 72
        self._bundle_tick()  # [수정 2026-12-23] 작업 지시 99
        self._restart_tick()  # [수정 2026-12-17] 작업 지시 78(T-139)
        self.inc.tick()
        self._schedule()  # 대기 임무 배정·재배정
        self.greet.tick(dt)  # [수정 2026-12-21] 작업 지시 93
        self.clear.tick()  # [수정 2026-12-21] 작업 지시 94
        for r in self.robots.values():
            self._hold_tick(r, dt)  # [수정 2026-12-16] 작업 지시 66
            # 재계획 요청: 보류 임무·양보 대기 중이 아니면 다시 계획하고,
            # 실패하면 서 있는 로봇은 물러섬
            held_task = bool(r.task and r.task.state == 'SUSPENDED')
            if r.needs_replan and r.online and not held_task \
                    and not (r.pending_goal and not r.route and not self._yield_done(r)):
                r.needs_replan = False
                if (r.route or r.pending_goal) and not r.estop:
                    g, mode = (r.pending_goal[0], r.pending_goal[1]) if r.pending_goal else (r.goal, r.mode)
                    standing = not r.heading
                    # [수정 2026-11-17] T-26: 돌아가기를 포기한 로봇은 물러서지 않음
                    if not self._start_move(r, g, mode, replan=True, allow_flip=False) and standing \
                            and (r.task or not self.graph.map_id):
                        self._retreat(r, None, goal=g, mode=mode)
            self._drive(r, dt)  # 통행 허가(교통 계층)
            # 가상 매장: 임무 없이 서 있는 로봇은 충전대·대기 위치로
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역 대기는 뺌
            if not self.graph.map_id and r.online and r.task is None \
                    and not r.route and not r.pending_goal and not r.estop \
                    and not r.heading and not r.zone_wait:
                # [수정 2026-11-27] T-65: 하한(min_battery)이 대기 기준
                # (standby_min_battery)보다 높게 설정돼도 하한 미만이면 홈으로
                # [수정 2026-11-27] T-67: 하한은 배터리 낮음 상태로 봄
                if r.node != r.home and (
                        r.battery < self.standby_min_battery
                        or self._battery_low(r)):
                    self._go_home(r, force_home=True)          # standby robot running low: go and charge
                elif r.node != r.park and not r.arm_busy:
                    self._go_home(r)                           # left somewhere (e.g. after stepping aside): go and park
            # [수정 2026-11-27] T-65: 실측 지도: 임무·경로·대기 이동 없이
            # 홈 밖에 선 로봇이 배터리 하한(min_battery) 미만이면 스스로
            # 홈(충전소)으로. 막히면 아래 T-45 재시도가 3초마다 다시 보냄
            # [수정 2026-12-01] T-69 A-2: 경로 없이 구간 중간에 선 로봇(heading
            # 남음)도 보냄. _start_move 가 그 노드부터 계획함
            if (self.graph.map_id and r.online and r.task is None
                    and not r.route and not r.pending_goal and not r.estop
                    and not r.arm_busy
                    and not r.returning and r.reported_state == 'IDLE'
                    and not r.home_failed  # [수정 2026-12-01] T-69 보완
                    and r.node != r.home
                    and self._battery_low(r)):  # [수정 2026-11-27] T-67
                self._return_home(
                    r, reason=f'low_battery={r.battery:.1f}%'
                    # [수정 2026-12-11] 작업 지시 47 B(T-108): 원값도
                    f' raw={r.battery_raw:.1f}%')
            # [수정 2026-12-01] T-69: 끊김·팔 작업으로 미룬 홈 복귀를 조건이
            # 풀리면 한 번 보냄. 구간 중간(heading 남음)이어도 보냄
            if (self.graph.map_id and r.return_wait and r.online
                    and not r.arm_busy and not r.estop and r.task is None
                    and not r.route and not r.pending_goal):
                r.return_wait = ''
                if r.returning and not (r.node == r.home and not r.heading):
                    # [수정 2026-12-01] 작업 지시 24 control B-02: 3.0 -> 상수
                    r.return_retry = now + HOME_RETRY_SEC
                    self._start_move(r, r.home, 'NORMAL')
            # [수정 2026-11-20] T-45: 실측 지도 홈 복귀가 막혔으면 다시 시도
            # [수정 2026-12-01] T-69: 팔 작업 중·복귀를 미룬 동안은 보내지 않음
            # [수정 2026-12-01] T-69 보완: 구간 중간(heading 남음)에 선 로봇도
            # 다시 시도(전에는 not r.heading 이라 계획이 한 번 막히면 그대로
            # 섬). 대신 HOME_RETRY_MAX 번 넘게 막히면 포기하고 알람
            # (_home_give_up)
            if (self.graph.map_id and r.returning and r.online
                    and r.task is None and not r.route
                    and not r.pending_goal and not r.estop
                    and not r.arm_busy and not r.return_wait
                    and (r.node != r.park or r.heading)
                    # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역에 막힌
                    # 동안은 구역이 풀릴 때까지 기다리고 횟수를 세지 않음
                    and not r.zone_wait
                    and now >= r.return_retry):
                r.return_retry = now + HOME_RETRY_SEC
                r.return_tries += not self.inc.zone
                if r.return_tries > HOME_RETRY_MAX:
                    self._home_give_up(
                        r, f'blocked tries={HOME_RETRY_MAX}')
                elif self._start_move(r, r.park, 'NORMAL') and r.route:
                    r.return_tries = 0
            # [수정 2026-11-17] 실측 지도: 기동 후 출발 노드로 자동 이동
            self._auto_home(r)
            # [수정 2026-11-17] UR-19: 이상이 시작된 시각 기록
            self._note_faults(r)
        self._cook_tick()  # 조리 셀 진행
        self.cq.tick()  # [수정 2026-12-17] 작업 지시 72: 조리대 차례

    # ------------------------------------------------------------------ scheduling
    # [수정 2026-11-17] G2: 로봇이나 서빙 팔이 오류를 보고 중이면 새 임무를
    # 주지 않음(전에는 DRIVE_ERROR 가 있어도 안내·서빙을 배정했음)
    def _available(self, r):
        """새 임무를 자동 배정할 수 있는 로봇인지."""
        # [수정 2026-11-27] T-67: 하한 대신 배터리 낮음 상태(해제 기준까지 유지)
        # [수정 2026-12-14] 작업 지시 52(T-120): 충전 중이면 주지 않음
        return (r.online and not r.estop and r.task is None and not r.arm_busy
                and not self._battery_low(r)
                and not self._charge_blocks(r)
                and not self._fault(r))

    # [수정 2026-12-14] 작업 지시 52(T-120): 신규
    def _charge_blocks(self, r: Robot) -> bool:
        """충전 중이라 새 임무·이동을 주지 않는지.

        관제 판단 충전(실측 지도)은 늘 뺀다. 로봇이 보고한 충전(가상 매장
        충전대)은 charge_block_reported 일 때만 뺀다(예전처럼 충전대에서도
        임무를 받게).

        Args:
            r: 로봇.

        Returns:
            빼야 하면 True.
        """
        return r.charge_judged or (self.charge_block_reported
                                   and r.charge_reported)

    # [수정 2026-12-14] 작업 지시 52(T-120): 신규
    def _standing_home(self, r: Robot, tol: float = 0.0) -> bool:
        """자기 홈 노드에 서 있는지(주행·임무 이동·팔 작업 아님).

        Args:
            r: 로봇.
            tol: 홈에서의 허용 거리(m). 0 이면 off_node_dist.

        Returns:
            서 있으면 True.
        """
        home = self.graph.nodes.get(r.home)
        return (home is not None and not r.route and not r.heading
                and not r.arm_busy and r.node == r.home
                and math.dist((r.x, r.y), home)
                <= (tol or self.off_node_dist))

    # [수정 2026-12-14] 작업 지시 52(T-120): 신규. 원값 이상값 거르기
    def _batt_filter(self, r: Robot, raw: float) -> bool:
        """원값을 받아들일지 정한다(뜀은 보류했다가 이어질 때만).

        받아들인 수준에서 battery_jump_pct 넘게 바뀐 값은 보류하고, 보류 값
        근처(battery_jump_band)가 battery_jump_hold 초 이어지면 받아들인다.
        그 전에 원래 수준 근처로 돌아오면 보류를 버린다. 5 초짜리 튐(79 →
        33 → 79 %)과 케이블을 만질 때의 0 % 를 판단값에 넣지 않으려는 것.

        Args:
            r: 로봇.
            raw: 원값(%).

        Returns:
            받아들였으면 True.
        """
        r.batt_reverted = False
        if (self.battery_jump_pct <= 0 or r.batt_acc is None
                or abs(raw - r.batt_acc) <= self.battery_jump_pct):
            r.batt_acc, r.batt_pend = raw, None
            return True
        # 뜀을 받아들인 뒤 창 길이 안에 뜀 전 수준으로 돌아옴: 튐(예: 케이블을
        # 만질 때 0 % 가 85~105 s)이었으므로 되돌리고 튐 동안의 창 값을 지움
        if (r.batt_prev is not None
                and self.now - r.batt_jump_at
                <= self.battery_jump_hold + self.battery_window
                and abs(raw - r.batt_prev) <= self.battery_jump_pct):
            r.batt_hist[:] = [p for p in r.batt_hist
                              if p[0] < r.batt_jump_from]
            r.batt_acc, r.batt_pend, r.batt_prev = raw, None, None
            r.batt_reverted = True
            return True
        if r.batt_pend is None \
                or abs(raw - r.batt_pend) > self.battery_jump_band:
            r.batt_pend, r.batt_pend_since = raw, self.now
            return False
        if self.now - r.batt_pend_since >= self.battery_jump_hold:
            r.batt_prev, r.batt_jump_at = r.batt_acc, self.now
            r.batt_jump_from = r.batt_pend_since
            r.batt_acc, r.batt_pend = raw, None
            return True
        return False

    # [수정 2026-12-14] 작업 지시 52(T-120): 신규. 관제 충전 판단
    def _charge_judge(self, r: Robot, raw: float, ref0: float) -> None:
        """원값과 홈 위치로 충전 중(r.charge_judged)을 정한다.

        켜짐: 홈에 서 있고, 원값이 받아들인 수준보다 battery_jump_pct 넘게
        뛰었거나(꽂음) charge_full_pct 이상이면서 charge_full_rise 이상
        오른 상태가 charge_confirm_sec 이어질 때. 꺼짐: 원값이 충전 중
        수준보다 battery_jump_pct 넘게 내려간 상태가 charge_confirm_sec
        이어지거나(뽑음) 로봇이 홈을 떠날 때. 꽂아도 값이 오르지 않으면
        충전으로 보지 않는다(2026-12-14 결정 3).

        Args:
            r: 로봇.
            raw: 원값(%).
            ref0: 이번 원값을 거르기 전의 받아들인 수준(None = 없음).
        """
        # 충전 중에는 위치 추정 흔들림으로 풀리지 않게 pos_block_dist 까지 봄
        home = self._standing_home(
            r, self.pos_block_dist if r.charge_judged else 0.0)
        if r.charge_judged:
            why = ''
            if not home:
                why = 'left_home'
            elif raw >= r.chg_ref - self.battery_jump_pct:
                r.chg_ref, r.chg_off_since = max(r.chg_ref, raw), -1.0
            elif r.chg_off_since < 0:
                r.chg_off_since = self.now
            elif self.now - r.chg_off_since >= self.charge_confirm_sec:
                why = f'unplugged raw={raw:.1f}%'
            if why:
                r.charge_judged, r.charge_end = False, self.now
                r.chg_since, r.chg_off_since = -1.0, -1.0
                self.io.log('CHARGE_END', robot_id=r.id, zone_id=r.node,
                            reason=why)
            return
        ref = r.chg_base if r.chg_since >= 0 else ref0
        # 튐에서 돌아온 값은 위로 뛰어도 충전이 아님
        if (not home or ref is None or self.battery_jump_pct <= 0
                or r.batt_reverted):
            r.chg_since = -1.0
            return
        up = raw - ref
        if not (up > self.battery_jump_pct
                or (raw >= self.charge_full_pct
                    and up >= self.charge_full_rise)):
            r.chg_since = -1.0
            return
        if r.chg_since < 0:
            r.chg_since, r.chg_base, r.chg_batt = self.now, ref, r.battery
            return
        if self.now - r.chg_since >= self.charge_confirm_sec:
            r.charge_judged, r.chg_ref = True, raw
            r.chg_off_since, r.charge_end = -1.0, -1.0
            r.batt_frozen = r.chg_batt
            self.io.log('CHARGE_START', robot_id=r.id, zone_id=r.node,
                        reason=f'raw={raw:.1f}% from={ref:.1f}% '
                               f'judged={r.chg_batt:.1f}% fixed')

    # [수정 2026-12-11] 작업 지시 47 B(R10-01, T-108): 신규. 판단값 계산
    def _battery_in(self, r: Robot, raw: float, was_charging: bool) -> None:
        """보고 배터리를 창에 넣고 판단값(r.battery)을 다시 계산한다.

        판단값은 최근 battery_window 초 보고값(0.5초마다 또는 값이 바뀔
        때 한 점)의 battery_quantile 백분위. 주행 부하로 전압이 잠깐
        아래로 튄 값에 배터리 낮음이 켜지지 않게 한다. 충전 표시가 꺼지는
        순간 창을 비워 충전 중 값(100 %)이 남지 않게 한다.

        Args:
            r: 로봇.
            raw: 로봇이 보고한 배터리(0~100).
            was_charging: 이번 보고 전의 충전 표시.
        """
        r.battery_raw = raw
        # [수정 2026-12-14] 작업 지시 52(T-120): 이상값 거르기 → 충전 판단
        # (거르기 전 수준과 비교) → 충전 표시 = 로봇 보고 또는 관제 판단
        ref0 = r.batt_acc
        r.batt_accepted = self._batt_filter(r, raw)
        self._charge_judge(r, raw, ref0)
        r.charging = r.charge_reported or r.charge_judged
        if self.battery_window <= 0:  # 창 없음: 보고값 그대로(시험용)
            r.battery = raw
            return
        h = r.batt_hist
        if was_charging and not r.charging:
            h.clear()
        # [수정 2026-12-14] 작업 지시 52(T-120): 관제 판단 충전 중과 끝난 뒤
        # charge_settle_sec 동안은 판단값을 충전 시작 직전 값으로 고정(꽂으면
        # 100 % 로 잘린 값에 낮음이 풀리지 않게, 뽑은 직후 높게 읽히는 값을
        # 쓰지 않게). 고정이 끝나면 창을 비우고 새로 받아들인 값부터 씀
        if r.batt_frozen is not None:
            if r.charge_judged or (r.charge_end >= 0 and self.now
                                   - r.charge_end < self.charge_settle_sec):
                r.battery = r.batt_frozen
                return
            if r.charge_end >= 0:
                h.clear()
                r.charge_end = -1.0
            if not r.batt_accepted:
                r.battery = r.batt_frozen
                return
            r.batt_frozen = None
        # [수정 2026-12-14] 작업 지시 52(T-120): 보류한 원값 대신 받아들인
        # 수준을 창에 넣음(보류가 풀려 받아들인 값도 창 백분위를 다시 거침)
        val = raw if r.batt_accepted else r.batt_acc
        if not h or val != h[-1][1] or self.now - h[-1][0] >= 0.5:
            h.append((self.now, val))
        while len(h) > 1 and h[0][0] < self.now - self.battery_window:
            h.pop(0)
        vals = sorted(v for _, v in h)
        k = max(0, math.ceil(self.battery_quantile * len(vals)) - 1)
        r.battery = vals[k]

    # [수정 2026-12-11] 작업 지시 47 B(R10-06, T-108): 신규
    def _log_battery(self) -> None:
        """로봇별 배터리 원값·판단값·충전·낮음을 1초마다 기록한다.

        central_control 이 BATTERY_SAMPLE 을 events.csv 가 아닌
        battery.csv 에 쓴다.
        """
        if self.now - self._batt_log_at < 1.0:
            return
        self._batt_log_at = self.now
        for r in self.robots.values():
            if r.online:
                self.io.log('BATTERY_SAMPLE', robot_id=r.id,
                            raw=round(r.battery_raw, 2),
                            judged=round(r.battery, 2),
                            charging=int(r.charging), low=int(r.batt_low),
                            # [수정 2026-12-14] 작업 지시 52(T-120)
                            accepted=int(r.batt_accepted),
                            charge_judged=int(r.charge_judged),
                            frozen=int(r.batt_frozen is not None))

    # [수정 2026-11-27] T-67: 신규. 배터리 낮음 상태(히스테리시스)
    def _battery_low(self, r: Robot) -> bool:
        """배터리 낮음 상태를 지금 보고값으로 갱신해 돌려준다.

        min_battery 미만이면 켜고, battery_resume(min_battery 보다 작으면
        min_battery) 이상이면 끈다. 그 사이 값에서는 이전 상태를 유지한다.

        Args:
            r: 로봇.

        Returns:
            배터리 낮음이면 True.
        """
        # [수정 2026-12-11] 작업 지시 47 B(T-108): 해제는 battery_resume_hold
        # 초 이어질 때(창이 있을 때만)
        if r.battery < self.min_battery:
            r.batt_low = True
            r.batt_hi_since = -1.0
        elif r.battery >= self._resume_level():
            if r.batt_hi_since < 0:
                r.batt_hi_since = self.now
            if (self.battery_window <= 0 or self.battery_resume_hold <= 0
                    or self.now - r.batt_hi_since
                    >= self.battery_resume_hold):
                r.batt_low = False
        else:
            r.batt_hi_since = -1.0
        return r.batt_low

    # [수정 2026-12-01] 작업 지시 24 control B-03: 세 곳에 있던
    # max(battery_resume, min_battery) 를 한 곳에(생성 뒤 값을 바꾸는 시험이
    # 있을 수 있어 생성자에서 미리 계산하지 않고 읽을 때 계산)
    def _resume_level(self) -> float:
        """배터리 낮음이 풀리는 기준(%).

        Returns:
            battery_resume, 그것이 min_battery 보다 작으면 min_battery.
        """
        return max(self.battery_resume, self.min_battery)

    # [수정 2026-11-27] T-67: 신규. 배터리 낮음 거절 문구
    def _battery_text(self, r: Robot) -> str:
        """'배터리 24% < 25% (30% 이상에서 해제)' 형식의 문구."""
        resume = self._resume_level()
        text = f'배터리 {r.battery:.0f}% < {self.min_battery:.0f}%'
        if r.battery >= self.min_battery:
            text = (f'배터리 {r.battery:.0f}%(낮음 상태, '
                    f'{self.min_battery:.0f}% 미만이었음)')
        if resume > self.min_battery:
            text += f' ({resume:.0f}% 이상에서 해제)'
        return text

    # [수정 2026-11-17] 신규 (G2)
    def _fault(self, r: Robot) -> str:
        """로봇이 보고 중인 오류 이름을 돌려준다 ('' = 없음).

        로봇의 RobotStatus.error 를 먼저 보고, 없으면 서빙 팔의 마지막
        보고를 본다. 팔의 오류는 보고가 끊겨도 남고, 정상 보고가 와야
        풀린다.
        """
        if r.error:
            return r.error
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 서빙 팔 연결 두절(OFFLINE)은
        # 로봇 오류로 치지 않음(SERVE·COLLECT 만 안 줌, _can_take)
        return 'ARM_ERROR' if self._arm_error(r) else ''

    # [수정 2026-12-11] 작업 지시 47 D(T-110): 신규
    def _arm_error(self, r: Robot) -> str:
        """서빙 팔이 보고한 오류('' = 없음). OFFLINE 보고의 통신 이상은 뺌."""
        arm = self.arm_reports.get(r.id)
        if not arm or arm['state'] == 'OFFLINE':
            return ''
        return arm['error']

    # [수정 2026-12-11] 작업 지시 47 D(T-110): 신규
    def _serving_arm_offline(self, r: Robot) -> bool:
        """로봇이 서빙 팔 OFFLINE(연결 안 됨·연결 두절)을 보고 중인지.

        로봇(mobile_controller)이 팔 구동부의 /<robot>/serving_arm/status 를
        한 번도 받지 못했거나 3초 넘게 받지 못하면 /fleet/arm_status 에
        OFFLINE 을 싣는다. 로봇 보고 자체가 3초 넘게 끊겼으면 판단하지 않음
        (로봇 끊김으로 따로 처리). 재배포 전 로봇은 OFFLINE 을 내지 않음.
        serving_arm_always_online 이면 on_arm_status 가 OFFLINE 을 저장하지
        않으므로 늘 False.
        """
        rep = self._arm_report(r.id)
        return bool(rep) and rep['state'] == 'OFFLINE'

    # [수정 2026-11-17] 신규 (G2): 관리자의 이동 명령은 자동 배정과 조건을
    # 나눔. 주행 실패(DRIVE_ERROR)는 다음 구간을 성공해야 풀리므로, 관리자가
    # 노드로 되돌리는 이동은 받음. 통신·위치·팔 오류는 받지 않음
    # [수정 2026-11-27] T-65: 목적지(dest)가 자기 홈이면 배터리 하한 아래여도
    # 받음(홈 = 충전소). 다른 노드로 가는 이동은 그대로 거절
    def _movable(self, r: Robot) -> bool:
        """관리자의 홈 복귀 명령(가상 매장)을 받을 수 있는 로봇인지.

        Args:
            r: 로봇.

        Returns:
            받을 수 있으면 True.
        """
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 팔 OFFLINE 은 이동에 무관
        return (r.online and not r.estop and r.task is None
                and not r.arm_busy
                and r.error in ('', 'DRIVE_ERROR')
                and not self._arm_error(r))

    # [수정 2026-11-20] T-52: 신규. 이동 명령을 받을 수 없는 이유
    # [수정 2026-11-27] T-65: dest 인자. 홈으로 가는 이동은 배터리 하한으로
    # 거절하지 않고, 거절 문구에 홈 복귀는 된다고 적음
    def _unmovable_reason(self, r: Robot, dest: str = '') -> str:
        """관리자 이동 명령을 받을 수 없는 첫 번째 이유('' = 받을 수 있음).

        Args:
            r: 로봇.
            dest: 목적 노드('' 이면 홈이 아닌 이동으로 봄).

        Returns:
            사람이 읽을 이유 문자열.
        """
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 팔 OFFLINE 은 이동에 무관
        arm_err = self._arm_error(r)
        checks = (
            # [수정 2026-12-05] 작업 지시 29 Q-2: 문구의 "2초"(실제 1초)를
            # 판정 기준 값에서 만듦
            (not r.online, '관제와 연결 끊김(상태 보고 '
             f'{STATUS_TIMEOUT_SEC:g}초 넘게 없음)'),
            # [수정 2026-12-17] 작업 지시 78(T-139)
            (r.id in self.inc.items, '사고 처리 중(사고 종료 필요)'),
            (r.estop, '비상 정지 중(RESUME 필요)'),
            (r.task is not None,
             f'임무 {r.task.id if r.task else ""} 수행 중'),
            (bool(r.arm_busy), f'팔 작업 {r.arm_busy} 중'),
            # [수정 2026-11-27] T-67: 배터리 낮음 상태와 해제 기준을 적음
            (self._battery_low(r) and dest != r.home,
             f'{self._battery_text(r)}'
             f'(홈 {r.home} 복귀 GO_HOME 은 가능)'),
            # [수정 2026-12-14] 작업 지시 52(T-120): 충전 중(홈이므로 GO_HOME
            # 은 해당 없음)
            (self._charge_blocks(r) and dest != r.home,
             f'충전 중(판단값 {r.battery:.0f}% 고정, 원값 '
             f'{r.battery_raw:.0f}%): 충전기를 뺀 뒤 이동'),
            (r.error not in ('', 'DRIVE_ERROR'), f'로봇 오류 {r.error}'),
            (bool(arm_err), f'서빙 팔 오류 {arm_err}'),
            (bool(r.route), '경로 실행 중'),
            (bool(r.pending_goal), '비켜 준 뒤 복귀 대기 중'),
            (r.reported_state != 'IDLE',
             f'로봇 보고 상태 {r.reported_state or "(없음)"}'))
        return next((text for bad, text in checks if bad), '')

    def _cost_fn(self):
        """Seconds until a robot can be at the task's first stop. ETA schedulers ask the path planner, so waiting for
        aisle reservations of other robots (and a busy pick-up point) is included."""
        cache = {}

        def static(r, t):
            """그래프 최단 거리 기준 이동 시간(초, 구간 지연 포함)."""
            src = r.heading or r.node
            cost = self.graph.shortest_dist(src, t.start_node) / self.speed
            # [수정 2026-11-18] W6: 최단 경로의 구간 수 x 구간 지연
            if self.plan_overhead:
                hops = len(self._shortest_path(src, t.start_node)) - 1
                cost += max(0, hops) * self.plan_overhead
            return cost

        def eta(r, t):
            """계획기의 도착 예상 시간(초). (로봇, 지점)별로 한 번만 계산.

            계획에 실패하면 static 의 3배.
            """
            k = (r.id, t.start_node)
            if k not in cache:
                # [수정 2026-11-18] W6: 구간 지연(overhead) 추가
                req = PlanRequest(r.id, r.heading or r.node, t.start_node, self.now, self.speed * self.plan_speed_factor,
                                  goal_hold=4.0, overhead=self.plan_overhead)
                # [수정 2026-12-15] 작업 지시 58: 다른 로봇을 보지 않는
                # 플래너(static 그대로) 분기 삭제. 쓰는 플래너가 없음(T-123)
                steps = self.planner.plan(self.graph, req, self._table(r))
                cache[k] = (steps[-1].arrive - self.now if steps
                            else static(r, t) * 3.0)
            return cache[k]
        fn = eta if self.scheduler.uses_eta else static  # ETA 배정기면 eta
        # [수정 2026-11-20] T-47: 팔 없는 로봇의 SERVE·COLLECT 는 큰 비용
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 서빙 팔 OFFLINE 로봇도
        # (serving_robots 가 비어도 적용)
        if not self.serving_robots and not any(
                self._serving_arm_offline(r) for r in self.robots.values()):
            return fn
        return lambda r, t: fn(r, t) + (0.0 if self._can_take(r, t)
                                        else NO_ARM_COST)

    # [수정 2026-11-20] T-47: 신규
    def _can_take(self, r: Robot, t: Task) -> bool:
        """로봇 r 이 임무 t 를 맡을 수 있는지(서빙 팔 조건)를 돌려준다.

        Args:
            r: 로봇.
            t: 임무.

        Returns:
            팔이 필요 없는 임무이거나, (serving_robots 가 비었거나 r 이
            serving_robots 에 있고) r 의 서빙 팔이 OFFLINE 이 아니면 True.
        """
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역에 막혀 못 가면 안 줌
        if not self.inc.can_do(r, t):
            return False
        if t.type not in ARM_TASKS:
            return True
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 서빙 팔 OFFLINE 이면 안 줌
        if self._serving_arm_offline(r):
            return False
        return not self.serving_robots or r.id in self.serving_robots

    def _assign(self, t, r):
        """임무 t 를 로봇 r 에 배정하고 첫 단계를 시작한다."""
        t.robot_id, t.state, t.assigned_at, t.pi = r.id, 'IN_PROGRESS', self.now, 0
        t.hold_left = -1.0  # [수정 2026-12-16] 작업 지시 66
        # [수정 2026-12-23] 작업 지시 99: 새로 맡으면 쟁반 칸·묶기 판단을 새로
        t.tray_slot, t.bundle_end = 0, ''
        r.bundle_since = None
        # [수정 2026-12-17] 작업 지시 72: 전 로봇의 대기 단계를 지움
        self.cq.strip(t)
        r.task, r.returning = t, False
        # [수정 2026-12-01] T-69: 새 임무가 미룬 복귀를 대신함
        r.return_wait = ''
        # [수정 2026-12-01] T-69 보완: 새 임무(GO_HOME·이동 명령 포함)는 복귀
        # 포기 표시를 지움
        r.return_tries, r.home_failed = 0, False
        # [수정 2026-12-11] 작업 지시 48 A(T-111): 새 임무는 정지 알람을 지움
        r.estop_stale, r.estop_stuck = None, False
        # [수정 2026-12-01] T-69: 관리자 이동 명령으로 세운 자리는 쉬는 자리
        if t.type == 'MOVE':
            r.rest_home = False
        self.io.log('TASK_ASSIGN', task_id=t.id, robot_id=r.id, visit_id=t.visit_id, order_id=t.order_id,
                    result=self.scheduler.name, reason=f'wait={self.now - t.created:.1f}')
        self._event(t, 'ASSIGNED')
        self._run_phase(r)

    def _schedule(self):
        """대기 임무를 빈 로봇에 배정한다.

        롤링 호라이즌 배정기(rebalance)면 아직 첫 지점에 닿지 않은 임무를
        주기마다 다시 비교해, 비용 합이 rebalance_gain 넘게 줄면 다른
        로봇으로 넘긴다.
        """
        free = [r for r in self.robots.values() if self._available(r)]
        # [수정 2026-12-17] 작업 지시 72: 조리 중인 서빙은 남는 로봇에만
        pend = self._pending(len(free))
        cost = self._cost_fn()
        if self.scheduler.rebalance and self.now - self._last_rebalance >= self.scheduler.rebalance_period:
            self._last_rebalance = self.now
            # not started = still driving to the first stop (no guest picked up, nothing loaded)
            # A task may change hands at most twice, and not within 6 s of its last assignment: otherwise two robots
            # can keep handing the same task to each other (each turns round, which flips the ETA comparison again).
            open_ = [t for t in self.tasks.values() if t.state == 'IN_PROGRESS' and t.type in AMR_TASKS and t.pi == 0
                     and not t.carrying and not self.robots[t.robot_id].estop
                     # [수정 2026-11-17] A3, G2: 끊겼거나 오류를 보고 중인
                     # 로봇의 임무는 재배정 비교에 넣지 않음
                     and self.robots[t.robot_id].online
                     and not self._fault(self.robots[t.robot_id])
                     # [수정 2026-12-17] 작업 지시 72: 조리대 차례를 가졌거나
                     # 줄에 선 로봇은 바꾸지 않음
                     and not self.cq.busy(t.robot_id)
                     # [수정 2026-12-23] 작업 지시 99: 묶인 로봇은 바꾸지 않음
                     and not self.robots[t.robot_id].riders
                     and t.rebalanced < 2 and self.now - t.assigned_at >= 6.0]
            if open_:
                robots = free + [self.robots[t.robot_id] for t in open_]
                # a robot that is released again plans from where it is now
                pairs = self.scheduler.assign(pend + open_, robots, cost, self.now)
                new = {t.id: r for t, r in pairs}
                # 비교한 임무가 모두 다시 짝지어졌을 때만 비용 감소(gain)를 봄
                if all(t.id in new for t in open_):
                    gain = sum(cost(self.robots[t.robot_id], t) - cost(new[t.id], t) for t in open_)
                    moved = [t for t in open_ if new[t.id].id != t.robot_id]
                    # [수정 2026-11-20] T-47: 팔 없는 로봇으로는 넘기지 않음
                    if (moved and gain > self.scheduler.rebalance_gain
                            and all(self._can_take(new[t.id], t)
                                    for t in moved)):
                        released = []
                        for t in moved:
                            old = self.robots[t.robot_id]
                            released.append((old, t.id))
                            old.task = None
                            t.robot_id, t.state = '', 'PENDING'
                            t.rebalanced += 1
                            self.m['reassign'] += 1
                            self.io.log('TASK_REBALANCE', task_id=t.id, robot_id=old.id, result=new[t.id].id,
                                        reason=f'gain={gain:.1f}')
                        for t in moved:
                            self._assign(t, new[t.id])
                        # [수정 2026-12-01] T-69: 실측 지도에서 임무를
                        # 놓은 로봇은 홈으로(전에는 _go_home 이 실측
                        # 지도에서 아무것도 하지 않아 옛 임무의 첫 지점까지
                        # 가서 섰음)
                        # [수정 2026-12-01] 작업 지시 24 control B-01: 실측
                        # 지도·가상 매장 루프 둘을 if/else 하나로(동작 같음)
                        if self.graph.map_id:
                            for o, tid in released:
                                if o.task is None:
                                    self._release(o, tid, 'rebalanced')
                        else:
                            # 새 임무 없이 놓인 로봇은 대기 자리로
                            for o in robots:
                                if (o.task is None and not o.estop
                                        and all(o is not new[t.id]
                                                for t in moved)
                                        and o.route and not o.returning):
                                    self._go_home(o)
                        free = [r for r in self.robots.values() if self._available(r)]
                        # [수정 2026-12-17] 작업 지시 72
                        pend = self._pending(len(free))
                        cost = self._cost_fn()
        # 남은 대기 임무를 빈 로봇에 배정
        if not pend or not free:
            return
        for t, r in self.scheduler.assign(pend, free, cost, self.now):
            # [수정 2026-11-20] T-47: 팔 없는 로봇과 짝지어진 임무는 대기
            if self._can_take(r, t):
                self._assign(t, r)

    # [수정 2026-12-17] 작업 지시 72: 아래 넷은 신규
    def food_ready(self, t: Task) -> bool:
        """임무가 기다리는 음식이 준비됐는지(기다릴 음식이 없으면 True)."""
        cook = self.tasks.get(t.cook_id)
        return cook is None or cook.state == 'DONE'

    def _pending(self, free: int) -> list:
        """지금 배정할 대기 임무.

        음식이 아직 조리 중인 서빙은 다른 대기 임무에 쓰고 남는 로봇이 있을
        때만 넣는다. 조리가 보류된 서빙은 넣지 않는다.

        Args:
            free: 배정할 수 있는 로봇 수.

        Returns:
            임무 목록.
        """
        # [수정 2026-12-23] 작업 지시 99: 같은 주문을 싣는 로봇에게
        # 남길 접시는 뺌
        pend = [t for t in self.tasks.values()
                if t.state == 'PENDING' and t.type in AMR_TASKS
                and not self._bundle_reserved(t)]
        now_ = [t for t in pend if self.food_ready(t)]
        early = [t for t in pend if not self.food_ready(t)
                 and self.tasks[t.cook_id].state == 'IN_PROGRESS']
        return now_ + early[:max(0, free - len(now_))]

    def _early_serve_tick(self) -> None:
        """조리 중에 만든 서빙을 조리 상태에 맞춘다.

        조리가 취소되면 서빙도 취소하고, 보류되면 로봇을 풀어 대기열로
        돌린다(조리가 재개되면 다시 배정됨). 조리가 늦어지는 것은 로봇이
        대기 자리에서 기다린다.
        """
        for t in list(self.tasks.values()):
            if not t.cook_id or t.carrying \
                    or t.state not in ('PENDING', 'IN_PROGRESS', 'SUSPENDED'):
                continue
            cook = self.tasks[t.cook_id].state
            if cook == 'CANCELED':
                self.command('CANCEL_TASK', t.id, 'cook canceled')
            elif cook == 'SUSPENDED' and t.state == 'IN_PROGRESS':
                r = self.robots[t.robot_id]
                self.io.log('SERVE_RECALL', task_id=t.id, robot_id=r.id,
                            order_id=t.order_id, reason='cook suspended')
                r.task = None
                if r.route:
                    self._stop_route(r)
                self._block_clear(r, 'cook_suspended')
                self.cq.strip(t)
                t.robot_id, t.state, t.pi = '', 'PENDING', 0
                self._release(r, t.id, 'cook_suspended')

    # ------------------------------------------------------------ serve bundle
    # [수정 2026-12-23] 작업 지시 99: 아래는 신규(서빙 묶기). 같은 주문의 두
    # 접시를 한 로봇이 함께 싣고 간다. 임무는 접시마다 하나 그대로이고, 로봇의
    # 지금 임무(r.task) 말고 함께 실은 임무를 r.riders 에 둔다
    def _pickup_of(self, t: Task) -> str:
        """서빙·조리 임무의 음식 받는 곳 노드('' = 모르는 메뉴)."""
        m = MENU.get(t.menu)
        return self.graph.resolve(m['pickup']) if m else ''

    def _tray(self, r: Robot) -> list:
        """로봇 쟁반의 서빙 임무(지금 임무 + 함께 실은 임무)."""
        return ([r.task] if r.task else []) + r.riders

    def _free_slot(self, r: Robot) -> int:
        """함께 실은 임무가 쓰지 않는 가장 작은 쟁반 칸(1부터)."""
        used, k = {x.tray_slot for x in r.riders}, 1
        while k in used:
            k += 1
        return k

    @staticmethod
    def _table_leg(t: Task) -> bool:
        """적재(LOADED)를 마치고 테이블로 가는 이동 단계인지."""
        return (t.type == 'SERVE' and t.carrying
                and 0 < t.pi < len(t.phases)
                and t.phases[t.pi][0] == 'move'
                and t.phases[t.pi - 1] == ('event', 'LOADED'))

    def _rider_host(self, t: Task) -> Robot | None:
        """함께 실은 임무로 t 를 가진 로봇(None = 아님)."""
        r = self.robots.get(t.robot_id)
        return r if r is not None and t in r.riders else None

    def _bundle_reserved(self, k: Task) -> bool:
        """대기 서빙 k 를 같은 주문을 싣는(싣으러 가는) 로봇에게 남길지.

        배정기에서 빼서 다른 로봇이 같은 주문의 접시를 따로 가져가지 않게
        한다. 그 로봇이 정지·끊김·보류 중이거나 이미 출발했거나 쟁반이
        찼으면 남기지 않는다.

        Args:
            k: 대기(PENDING) 임무.

        Returns:
            배정기에서 뺄 임무면 True.
        """
        if self.tray_capacity <= 1 or k.type != 'SERVE' or not k.order_id:
            return False
        pick = self._pickup_of(k)
        for r in self.robots.values():
            t = r.task
            if (t is None or t.type != 'SERVE' or t.order_id != k.order_id
                    or t.state != 'IN_PROGRESS' or not r.online or r.estop
                    or t.bundle_end or self._pickup_of(t) != pick
                    or len(self._tray(r)) >= self.tray_capacity):
                continue
            if t.carrying and not self._table_leg(t):
                continue
            return True
        return False

    def _bundle_takeable(self, k: Task) -> bool:
        """다른 로봇이 맡았지만 아직 싣지 않아 가져올 수 있는 서빙인지."""
        o = self.robots.get(k.robot_id)
        return (o is not None and o.task is k and not o.riders
                and not k.carrying and not o.arm_busy)

    def _bundle_left(self, r: Robot, t: Task, pick: str) -> tuple:
        """같은 주문에서 아직 싣지 않은 접시를 찾는다.

        Args:
            r: 기다리는 로봇.
            t: 그 로봇의 지금 임무.
            pick: 음식 받는 곳 노드.

        Returns:
            (바로 실을 수 있는 SERVE 목록, 기다릴 SERVE·COOK 목록, 이유
            목록). 이유는 serve_canceled, cook_canceled(기다릴 것이 없으면
            출발 사유), cook_suspended(보충 2부터 기다리며 알람).
        """
        ready, waiting, notes = [], [], []
        tray = self._tray(r)
        mine = {x.id for x in tray}
        items = {x.item_id for x in tray}
        for k in list(self.tasks.values()):
            if (k.type != 'SERVE' or k.order_id != t.order_id
                    or k.id in mine or self._pickup_of(k) != pick):
                continue
            items.add(k.item_id)
            if k.state == 'CANCELED':
                notes.append('serve_canceled')
                continue
            if k.state != 'PENDING' and not (
                    k.state == 'IN_PROGRESS' and self._bundle_takeable(k)):
                continue
            cook = self.tasks.get(k.cook_id)
            if self.food_ready(k):
                ready.append(k)
            # [수정 2026-12-23] 작업 지시 99 보충 2:
            # 조리 보류도 출발하지 않고 기다림(알람)
            elif cook.state in ('IN_PROGRESS', 'SUSPENDED'):
                waiting.append(k)
                if cook.state == 'SUSPENDED':
                    notes.append('cook_suspended')
            else:
                notes.append(f'cook_{cook.state.lower()}')
        for c in self.tasks.values():
            if (c.type != 'COOK' or c.order_id != t.order_id
                    or not c.item_id or c.item_id in items
                    or self._pickup_of(c) != pick):
                continue
            # 조리가 막 끝났으면 매장이 서빙을 요청하는 동안 기다림
            if c.state == 'IN_PROGRESS' or (
                    c.state == 'DONE'
                    and self.now - c.finished_at < BUNDLE_SERVE_GRACE):
                waiting.append(c)
            # [수정 2026-12-23] 작업 지시 99 보충 2:
            # 보류는 기다림(알람), 취소만 출발 사유
            elif c.state == 'SUSPENDED':
                waiting.append(c)
                notes.append('cook_suspended')
            elif c.state == 'CANCELED':
                notes.append('cook_canceled')
        return ready, waiting, notes

    def _bundle_hold(self, r: Robot) -> bool:
        """적재 뒤 출발 전에 같은 주문의 남은 접시를 기다리거나 붙인다.

        Args:
            r: 로봇(r.task 진행 중).

        Returns:
            로봇을 세워 두었거나(기다림) 다음 접시를 싣기 시작했으면 True,
            출발해도 되면 False.
        """
        t = r.task
        if (self.tray_capacity <= 1 or t.bundle_end or not t.order_id
                or not self._table_leg(t)):
            return False
        if r.node != self._pickup_of(t) or r.heading:
            return self._bundle_close(r, 'left')
        first = r.bundle_since is None
        if first:
            r.bundle_since = self.now
        alone = len(self._tray(r)) == 1
        if not alone and len(self._tray(r)) >= self.tray_capacity:
            return self._bundle_close(r, 'full')
        # [수정 2026-12-23] 작업 지시 99 보충 2:
        # 시간 초과 출발(timeout) 삭제. 사용자 결정
        # "무조건 음식을 다 실어야 출발"
        ready, waiting, notes = self._bundle_left(r, t, self._pickup_of(t))
        if ready:
            r.bundle_stuck = ''
            self._bundle_join(r, ready[0])
            return True
        if waiting:
            # [수정 2026-12-23] 작업 지시 99 보충 2:
            # 스스로 풀리지 않는 기다림은 알람
            r.bundle_stuck = ('COOK_SUSPENDED' if 'cook_suspended' in notes
                              else 'NO_SLOT' if self._bundle_no_slot(waiting)
                              else '')
            if first:
                self.io.log('BUNDLE_WAIT', robot_id=r.id, task_id=t.id,
                            order_id=t.order_id, zone_id=r.node,
                            result=f'cap={self.tray_capacity}',
                            reason='left=' + ','.join(x.id for x in waiting))
            return True
        why = '+'.join(sorted(set(notes))) or 'none'
        return self._bundle_close(r, why, quiet=first and alone)

    def _bundle_close(self, r: Robot, why: str, quiet: bool = False) -> bool:
        """묶기 대기를 끝낸다(쟁반의 임무 모두 다시 기다리지 않음).

        Args:
            r: 로봇.
            why: 끝낸 이유(full, none, left, cook_canceled 등. 보충 2부터
                timeout·cook_suspended 없음).
            quiet: 기다리지도 붙이지도 않았으면 기록하지 않음.

        Returns:
            늘 False(출발해도 됨).
        """
        tray = self._tray(r)
        for x in tray:
            x.bundle_end = x.bundle_end or why
        if not quiet:
            since = self.now if r.bundle_since is None else r.bundle_since
            self.io.log('BUNDLE_GO', robot_id=r.id, task_id=r.task.id,
                        order_id=r.task.order_id, zone_id=r.node, result=why,
                        reason=f'tasks={",".join(x.id for x in tray)} '
                        f'waited={self.now - since:.1f}')
        r.bundle_since = None
        # [수정 2026-12-23] 작업 지시 99 보충 2: 알람 상태도 지움
        r.bundle_stuck, r.bundle_alarmed = '', False
        return False

    def _bundle_take(self, k: Task) -> None:
        """아직 싣지 않은 서빙 k 를 맡은 다른 로봇에게서 거둔다."""
        o = self.robots[k.robot_id]
        self.io.log('BUNDLE_TAKE', task_id=k.id, robot_id=o.id,
                    order_id=k.order_id, zone_id=o.node, reason='bundled')
        o.task = None
        if o.route:
            self._stop_route(o)
        self._block_clear(o, 'bundled')
        self.cq.strip(k)
        k.robot_id, k.state, k.pi = '', 'PENDING', 0
        self._release(o, k.id, 'bundled')

    def _bundle_join(self, r: Robot, k: Task) -> None:
        """조리대에 선 로봇 r 에 같은 주문의 서빙 k 를 붙여 싣기 시작한다.

        실은 임무는 riders 로 옮기고 k 를 지금 임무로 한다. k 의 첫 이동은
        이미 그 자리라 건너뛰고 LOAD(다음 쟁반 칸)부터 한다.

        Args:
            r: 조리대에 선 로봇.
            k: 대기 중이거나 다른 로봇이 아직 싣지 않은 SERVE.
        """
        if k.state == 'IN_PROGRESS':
            self._bundle_take(k)
        r.riders.append(r.task)
        k.robot_id, k.state, k.assigned_at, k.pi = (
            r.id, 'IN_PROGRESS', self.now, 0)
        k.hold_left, k.bundle_end = -1.0, ''
        self.cq.strip(k)
        k.tray_slot = self._free_slot(r)
        r.task = k
        self.io.log('TASK_ASSIGN', task_id=k.id, robot_id=r.id,
                    visit_id=k.visit_id, order_id=k.order_id, result='bundle',
                    reason=f'wait={self.now - k.created:.1f}')
        self.io.log('BUNDLE_JOIN', task_id=k.id, robot_id=r.id,
                    order_id=k.order_id, zone_id=r.node,
                    result=f'slot={k.tray_slot}',
                    reason=f'with={",".join(x.id for x in r.riders)} '
                    f'waited={self.now - r.bundle_since:.1f}')
        self._event(k, 'ASSIGNED')
        self._run_phase(r)

    def _bundle_pass(self, r: Robot, old: Task, nxt: Task) -> None:
        """다음 임무 nxt 를 지금 임무로 하고 old 의 테이블 쪽 노드를 맞춘다."""
        j = next((i for i in range(1, len(old.phases))
                  if old.phases[i - 1] == ('event', 'LOADED')), None)
        if j is not None and self._table_leg(nxt):
            nxt.phases[nxt.pi] = old.phases[j]
        nxt.serving_sent = nxt.serving_sent or old.serving_sent
        r.task = nxt

    def _bundle_next(self, r: Robot, done: Task) -> None:
        """테이블에서 한 접시를 전달한 뒤 함께 실은 다음 접시로 넘어간다."""
        nxt = r.riders.pop(0)
        self._bundle_pass(r, done, nxt)
        self.io.log('BUNDLE_NEXT', task_id=nxt.id, robot_id=r.id,
                    order_id=nxt.order_id, zone_id=r.node,
                    result=f'slot={nxt.tray_slot}',
                    reason=f'after={done.id} left={len(r.riders)}')

    def _bundle_drop(self, r: Robot, t: Task, why: str) -> bool:
        """쟁반의 임무 하나를 뺀다(취소·REASSIGN). 남은 접시는 이어 간다.

        실은 채 취소된 접시는 예전처럼 쟁반에 남는다(사람이 내림). 지금
        임무를 빼면 함께 실은 다음 임무가 지금 임무가 되고, 테이블로 가던
        중이면 경로를 그대로 잇는다.

        Args:
            r: 로봇.
            t: 뺄 임무.
            why: 기록용(canceled, reassigned).

        Returns:
            묶인 임무라 여기서 처리했으면 True(로봇을 놓지 않음).
        """
        if t in r.riders:
            r.riders.remove(t)
            keep, swap, moving = r.task, False, False
        elif r.task is t and r.riders:
            keep, swap = r.riders.pop(0), True
            moving = bool(r.route) and self._table_leg(t)
            self._bundle_pass(r, t, keep)
        else:
            return False
        for x in self._tray(r):
            x.bundle_end = x.bundle_end or why
        r.bundle_since = None
        self.io.log('BUNDLE_DROP', task_id=t.id, robot_id=r.id,
                    order_id=t.order_id, zone_id=r.node, result=why,
                    reason=f'carrying={t.carrying} keep={keep.id}')
        # 함께 실은 임무만 뺐거나, 정지·보류 중이거나, 테이블로 가던 경로를
        # 그대로 이을 때는 더 할 일이 없음
        if not swap or r.estop or keep.state != 'IN_PROGRESS' or moving:
            return True
        if r.arm_busy:
            r.bundle_kick = True  # 놓은 임무의 팔 작업 결과 뒤에 이어 감
            return True
        if r.route:
            self._stop_route(r)
        self._run_phase(r)
        return True

    # [수정 2026-12-23] 작업 지시 99 보충 2: 신규. 받는 곳 칸 맞물림 막기
    def _bundle_slot_hold(self) -> dict:
        """묶기로 기다리는 로봇 몫으로 남겨 둘 받는 곳 칸.

        첫 접시를 싣고 조리대에 선 로봇이 있으면, 같은 주문의 남은 접시 중
        아직 칸을 잡지 못한 조리(진행·보류)에 쟁반 빈자리만큼 칸을 남긴다.
        다른 주문 접시가 칸을 다 채우면 남은 접시를 내놓지 못하고, 다른
        로봇은 조리대가 막혀 그 접시를 가져가지 못해 서로 기다리기 때문.

        Returns:
            받는 곳 이름(slots 키) -> 그 칸을 쓸 COOK 임무 id 집합.
        """
        out = {}
        if self.tray_capacity <= 1:
            return out
        jobs = {j.task.id: j for j in self.cook_jobs}
        for r in self.robots.values():
            t = r.task
            if (not t or t.state not in ('IN_PROGRESS', 'SUSPENDED')
                    or not t.order_id or t.bundle_end
                    or not self._table_leg(t)
                    or r.node != self._pickup_of(t)):
                continue
            need = self.tray_capacity - len(self._tray(r))
            spot = MENU[t.menu]['pickup']
            for c in sorted(self.tasks.values(), key=lambda x: x.created):
                j = jobs.get(c.id)
                if need <= 0:
                    break
                if (c.type == 'COOK' and c.order_id == t.order_id and j
                        and not j.slots and not j.placed
                        and c.state in ('IN_PROGRESS', 'SUSPENDED')
                        and MENU.get(c.menu, {}).get('pickup') == spot):
                    out.setdefault(spot, set()).add(c.id)
                    need -= 1
        return out

    def _slot_held(self, t: Task, slots: list, hold: dict) -> bool:
        """조리 t 가 남겨 둔 칸을 쓰게 되는지(그러면 잡지 않음).

        Args:
            t: 칸을 잡으려는 COOK.
            slots: 잡으려는 받는 곳 이름.
            hold: _bundle_slot_hold 결과.

        Returns:
            남은 빈칸이 다른 조리 몫으로 남겨 둔 것뿐이면 True.
        """
        for s in slots:
            mine = hold.get(s, set())
            if t.id not in mine and self.slot_cap - self.slots[s] <= len(
                    mine):
                return True
        return False

    def _bundle_no_slot(self, waiting: list) -> bool:
        """기다리는 접시의 조리가 받는 곳 칸이 없어 시작하지 못하는지.

        Args:
            waiting: _bundle_left 의 기다릴 SERVE·COOK 목록.

        Returns:
            칸을 아직 못 잡은 조리가 있고 그 받는 곳 칸이 다 찼으면 True.
        """
        jobs = {j.task.id: j for j in self.cook_jobs}
        for k in waiting:
            c = k if k.type == 'COOK' else self.tasks.get(k.cook_id)
            j = jobs.get(c.id) if c else None
            spot = MENU.get(c.menu, {}).get('pickup') if c else None
            if (j and not j.slots and not j.placed and spot
                    and self.slots[spot] >= self.slot_cap):
                return True
        return False

    # [수정 2026-12-23] 작업 지시 99 보충 2 덧붙임: 신규. 같은 주문 연달아 조리
    def _cook_in_a_row(self) -> bool:
        """같은 주문을 연달아 조리하는 규칙을 쓸지(이 한 곳만 바꾸면 됨).

        Returns:
            묶기를 켰으면(tray_capacity > 1) True. 사장 해석 2026-12-23.
        """
        return self.tray_capacity > 1

    def _cook_lead(self):
        """지금 연달아 조리 중인 주문(먼저 들어온 순).

        조리를 시작한(공정이 넘어갔거나 끝난) 접시가 있고, 아직 시작하지
        않은 진행 중 접시가 남은 주문. 보류·취소된 접시는 세지 않는다
        (보류가 풀리면 다시 열린 주문이 됨).

        Returns:
            열린 주문 중 가장 먼저 들어온 order_id, 없으면 None.
        """
        if not self._cook_in_a_row():
            return None
        jobs = {j.task.id: j for j in self.cook_jobs}
        first, started, left = {}, set(), set()
        for c in self.tasks.values():
            if c.type != 'COOK' or not c.order_id:
                continue
            j = jobs.get(c.id)
            first[c.order_id] = min(first.get(c.order_id, c.created),
                                    c.created)
            if c.state == 'DONE' or (j and j.pc > 0):
                started.add(c.order_id)
            elif c.state == 'IN_PROGRESS' and j and j.pc == 0:
                left.add(c.order_id)
        open_ = started & left
        if not open_:
            return None
        return min(open_, key=lambda o: (first[o], str(o)))

    def _cook_blocked(self, t: Task, lead) -> bool:
        """조리 t 의 시작을 다른 주문 때문에 미룰지.

        Args:
            t: 시작하려는 COOK.
            lead: _cook_lead 결과.

        Returns:
            연달아 조리 중인 다른 주문이 있으면 True.
        """
        return lead is not None and t.order_id != lead

    def _bundle_tick(self) -> None:
        """조리대에서 남은 접시를 기다리는 로봇을 다시 판단한다."""
        if self.tray_capacity <= 1:
            return
        for r in self.robots.values():
            t = r.task
            if (r.bundle_since is None or t is None
                    or t.state != 'IN_PROGRESS' or not r.online or r.estop
                    or r.arm_busy or r.route or t.bundle_end
                    or not self._table_leg(t)):
                continue
            if not self._bundle_hold(r):
                self._run_phase(r)

    def _run_phase_again(self, r: Robot) -> None:
        """기다리던 단계를 빼고 조리대로 가는 단계를 다시 판단한다."""
        self.cq.strip(r.task)
        self._run_phase(r)

    # ------------------------------------------------------------------ task programs
    def _run_phase(self, r):
        """로봇 r 의 임무를 진행할 수 있는 데까지 진행한다.

        event 단계는 바로 처리하고, move 는 경로를 계획한 뒤, arm 은 팔
        작업을 보낸 뒤, hold 는 남은 시간을 정한 뒤 돌아온다(끝나면
        _arrived·on_arm_result·_hold_tick 이 다시 부름). 단계를 모두 마치면
        임무를 DONE 으로 하고 복귀시킨다.
        """
        t = r.task
        while t and t.state == 'IN_PROGRESS':
            if t.pi >= len(t.phases):
                t.state, t.finished_at = 'DONE', self.now
                self.m['tasks_done'] += 1
                self._event(t, 'DONE')
                self.io.log('TASK_DONE', task_id=t.id, robot_id=r.id, visit_id=t.visit_id, order_id=t.order_id,
                            result='OK', reason=f'dur={t.finished_at - t.created:.1f}')
                # [수정 2026-12-23] 작업 지시 99: 함께 실은 다음 접시가 있으면
                # 그 자리에서 이어서 전달
                if r.riders:
                    self._bundle_next(r, t)
                    t = r.task
                    continue
                r.task = None
                # [수정 2026-12-11] 작업 지시 47 A(R09-24, T-107): 임무가
                # 끝난 순간 재배정 비교를 한 번 더(다음 tick 의 _schedule 이
                # 홈 복귀 허가(_drive)보다 먼저 비교). 넘기는 기준은 그대로
                self._last_rebalance = float('-inf')
                # [수정 2026-11-20] T-45: 실측 지도에서도 임무를 마치면 자기 홈
                # (roadmap.json homes)으로 돌아감. 관리자 이동 명령(MOVE)은 그
                # 자리에 남음. 가상 매장은 그대로 _go_home
                if self.graph.map_id and t.type != 'MOVE':
                    self._return_home(r, t.id)
                else:
                    self._go_home(r)
                return
            # [수정 2026-12-23] 작업 지시 99: 적재 뒤 테이블로 떠나기 전에 같은
            # 주문의 남은 접시를 기다리거나 붙임
            if t.phases[t.pi][0] == 'move' and self._bundle_hold(r):
                return
            # [수정 2026-12-17] 작업 지시 72: 조리대로 가기 전에 차례를 봄
            if t.phases[t.pi][0] == 'move':
                self.cq.gate(r)
            ph = t.phases[t.pi]
            if ph[0] == 'queue':
                self.cq.wait(r)
                return
            if ph[0] == 'event':  # 상태 이벤트: 화물 표시 갱신
                if ph[1] == 'LOADED':
                    t.carrying = True
                    self.take_dish(t)  # [수정 2026-12-17] T-139: 떼어 냄
                if ph[1] in ('DELIVERED', 'RETURNED'):
                    t.carrying = False
                if ph[1] == 'COLLECTED':
                    t.carrying = True
                self._event(t, ph[1])
                t.pi += 1
                continue
            if ph[0] == 'move':  # 이동: 목적 노드까지 계획
                if len(self.graph.table_nodes.get(ph[1], ())) > 1:      # table reachable from several sides
                    ph = t.phases[t.pi] = ('move', self._table_side(r, ph[1]), ph[2])
                goal = self.graph.resolve(ph[1])
                self._rejoin(r)                   # not standing on a node: drive back onto the roadmap first
                if r.node == goal and not r.heading:
                    # Already standing on the goal. A route may still be active (e.g. the robot was on its way home
                    # and got this task while passing the node): drop it instead of planning a one-node route, whose
                    # arrival is never reported (progress only counts indices above the current one).
                    if r.route:
                        self._stop_route(r)
                    r.returning, r.pending_goal = False, None
                    t.pi += 1
                    continue
                self._start_move(r, goal, ph[2])
                return
            # [수정 2026-12-21] 작업 지시 93: greet.tick 이 진행함
            if ph[0] == 'turn':
                return
            if ph[0] == 'arm':                    # only after the stop at the node is confirmed (no route active)
                r.arm_busy, r.arm_until = ph[1], self.now + ph[2]
                params = {'table_id': t.table_id, 'menu': t.menu}
                # [수정 2026-12-23] 작업 지시 99: 묶기를 켜면 쟁반
                # 칸(1부터)을 실음
                if self.tray_capacity > 1 and ph[1] in ('LOAD', 'UNLOAD'):
                    if not t.tray_slot:
                        t.tray_slot = self._free_slot(r)
                    params['tray_slot'] = t.tray_slot
                self.io.arm_job(r.id, t.id, ph[1], ph[2], params)
                self.io.log('ARM_START', task_id=t.id, robot_id=r.id, zone_id=r.node, result=ph[1])
                return
            # [수정 2026-12-16] 작업 지시 66: 화면을 보여 주는 동안 섬. 보류
            # 뒤 재개하면 남은 시간부터 이어 감
            if ph[0] == 'hold':
                if t.hold_left < 0:
                    t.hold_left = ph[2]
                    self.io.log('HOLD_START', task_id=t.id, robot_id=r.id,
                                zone_id=r.node, result=ph[1],
                                reason=f'sec={ph[2]:g}')
                return

    # [수정 2026-12-17] 작업 지시 78(T-139): _run_phase 에서 떼어 냄
    def take_dish(self, t: Task) -> None:
        """서빙 t 가 접시를 집은 받는 곳의 접시 수를 하나 줄인다."""
        spot = MENU[t.menu]['pickup']
        self.slots[spot] = max(0, self.slots[spot] - 1)

    # [수정 2026-12-16] 작업 지시 66: 신규
    def _hold_tick(self, r: Robot, dt: float) -> None:
        """서 있는(hold) 단계의 남은 시간을 줄이고, 다 되면 다음 단계로 넘긴다.

        임무가 보류됐거나 로봇이 끊겼거나 정지 중이면 줄이지 않는다.

        Args:
            r: 로봇.
            dt: 지난 tick 부터의 시간(초).
        """
        t = r.task
        if (t is None or t.hold_left < 0 or t.state != 'IN_PROGRESS'
                or not r.online or r.estop):
            return
        # 먼저 확인하고 줄임: tick 사이에 시작해도 정한 시간보다 짧지 않게
        if t.hold_left > 1e-6:
            t.hold_left = max(0.0, t.hold_left - dt)
            return
        t.hold_left = -1.0
        t.pi += 1
        self._run_phase(r)

    def _table_side(self, r, table):
        """Service node of a table that can be approached from several sides: the nearest one for this robot, with a
        penalty when another robot stands on it / is heading for it. The choice is kept for the rest of the move."""
        src = r.heading or r.node

        # 노드 n 의 비용: 최단 거리(m) + 다른 로봇이 서 있거나 향하면 0.6
        def cost(n):
            busy = any(o.id != r.id and (o.goal == n and (o.route or o.pending_goal) or o.node == n)
                       for o in self.robots.values())
            return self.graph.shortest_dist(src, n) + (0.6 if busy else 0.0)
        return min(self.graph.table_nodes[table], key=cost)

    def _park_goal(self, r, force_home=False):
        """Where an idle robot waits. Chargers sit next to the entrance (guiding); the standby spots sit next to the
        cook zone (serving). Keep one robot on the entrance side, send the others to a free standby spot."""
        others = [o for o in self.robots.values() if o.id != r.id and not o.estop]
        if r.battery < self.standby_min_battery and r.home not in self.graph.home_nodes:
            # an AMR without its own charger borrows a free one (nobody parked on it or heading for it)
            used = {o.park for o in others} | {o.node for o in others}
            # [수정 2026-11-18] W8-1: 거리가 같을 때 집합 순서로 고르지
            # 않게 정렬
            free = [n for n in sorted(self.graph.home_nodes)
                    if n not in used and self._blocker(n, r.id) is None]
            if free:
                return min(free, key=lambda n: self.graph.shortest_dist(r.heading or r.node, n))
        if force_home or not self.use_standby or r.battery < self.standby_min_battery:
            return r.home
        entrance_side = sum(1 for o in others if o.task is None and (o.park or o.node) in self.graph.home_nodes)
        if entrance_side < 1:
            return r.home
        taken = {o.park for o in others if o.task is None} | {o.node for o in others if o.task is None}
        free = [n for n in self.graph.standby_nodes if n not in taken and self._blocker(n, r.id) is None]
        if not free:
            return r.home
        return min(free, key=lambda n: self.graph.shortest_dist(r.heading or r.node, n))

    # [수정 2026-11-17] 신규: 기동 후 출발 노드(대기 위치) 자동 이동
    def _auto_home(self, r: Robot) -> None:
        """위치가 잡힌 로봇을 자기 출발 노드로 한 번 보냄(실측 지도).

        로봇을 정확한 노드 위에 놓고 시작할 수 없으므로, 처음 온라인이 된
        로봇이 서 있는 곳에서 출발 노드(roadmap.json 의 homes)까지 이동
        명령(MOVE_TO_VERTEX)과 같은 경로로 보냄. 노드 밖에 있으면 가장
        가까운 빈 노드로 먼저 들어감(_rejoin). 로봇마다 관제 실행당 한 번만
        하고, 그 전에 운영자가 임무를 주거나 비상 정지를 걸면 하지 않음.

        Args:
            r: 대상 로봇.
        """
        if r.homed or not self.auto_home or not self.graph.map_id \
                or not r.online:
            return
        if r.task or r.estop:
            r.homed = True                 # 운영자가 먼저 개입: 맡김
            self.io.log('AUTO_HOME', robot_id=r.id, zone_id=r.home,
                        result='SKIP',
                        reason='estop' if r.estop else 'operator task')
            return
        if r.route or r.pending_goal or self.now < r.home_retry \
                or self.now - r.still_since < self.auto_home_settle:
            return
        off = math.dist((r.x, r.y), self.graph.nodes[r.home])
        if off <= self.off_node_dist:
            r.homed = True
            self.io.log('AUTO_HOME', robot_id=r.id, zone_id=r.home,
                        result='AT_HOME', reason=f'off={off:.2f}m')
            return
        ok, message = self._move_to_vertex(r.id, r.home)
        if ok:
            r.homed = True
            self.io.log('AUTO_HOME', robot_id=r.id, zone_id=r.home,
                        result='OK', reason=message)
            return
        r.home_retry = self.now + 3.0      # 막혀 있으면 3초 뒤 다시 시도
        if message != r.home_note:
            r.home_note = message
            self.io.log('AUTO_HOME', robot_id=r.id, zone_id=r.home,
                        result='WAIT', reason=message)

    # [수정 2026-11-20] T-45: 신규
    # [수정 2026-11-27] T-66(5 % 위험 하한) 철회: 임무 보류(LOW_BATTERY)·홈
    # 복귀(crit_home)·팔 작업 뒤 처리·RETRY_TASK 거절·유지 시간을 지움(사용자
    # 결정, 25 % 하한에 여유가 있음). 5 % 는 알람만 냄(_note_faults)
    # [수정 2026-11-27] T-65: reason 인자(배터리 하한 자동 복귀 기록)
    def _return_home(self, r: Robot, task_id: str = '',
                     reason: str = '') -> None:
        """실측 지도: 임무를 마친 로봇을 자기 홈 노드로 보낸다.

        가상 매장의 _go_home 처럼 임무 없이 복귀(returning)하므로, 복귀 중에도
        새 임무를 받으면 그 임무로 바뀐다(_assign). 길이 막혀 계획이 안 되면
        tick 이 3초마다 다시 시도한다.

        Args:
            r: 임무를 마친 로봇.
            task_id: 방금 마친 임무(기록용).
            reason: 기록용 사유(예: low_battery=22%). 임무 뒤 복귀는 ''.
        """
        # [수정 2026-12-01] T-69: 홈이 쉬는 자리임을 표시(비켜 준 뒤 홈으로)
        r.rest_home = True
        if r.estop or (r.node == r.home and not r.heading):
            return
        r.park, r.returning = r.home, True
        # [수정 2026-12-01] 작업 지시 24 control B-02: 3.0 -> 상수
        r.return_retry = self.now + HOME_RETRY_SEC
        # [수정 2026-12-01] T-69 보완: 새 복귀는 재시도 횟수를 새로 셈
        r.return_tries, r.home_failed = 0, False
        # [수정 2026-12-01] T-69: 끊긴 로봇·팔 작업 중인 로봇에는 경로를 내지
        # 않고 표시만 함(다시 연결되거나 팔 작업이 끝나면 tick 이 보냄)
        wait = ('offline' if not r.online
                else 'arm' if r.arm_busy else '')
        r.return_wait = wait
        if wait:
            reason = f'{reason} wait={wait}'.strip()
        self.io.log('RETURN_HOME', robot_id=r.id, task_id=task_id,
                    zone_id=r.home, reason=reason)
        if wait:
            # 놓은 임무의 경로는 끊음(락은 그대로: 끊긴 로봇은 위치를 모름).
            # 다시 연결되면 옛 경로로 허가가 나가지 않게
            if r.route:
                self._stop_route(r)
            return
        # [수정 2026-12-01] T-69: 다른 로봇에게 비켜 서는 중이면 그 대기를
        # 지킨 뒤(_yield_done) 홈으로. 바로 계획하면 상대 앞으로 되돌아감
        if r.pending_goal and r.yield_to:
            r.pending_goal = (r.home, 'NORMAL', r.pending_goal[2])
            return
        self._start_move(r, r.home, 'NORMAL')

    # [수정 2026-12-01] T-69: 신규. 재배정·REASSIGN·CANCEL_TASK 로 임무를 놓은
    # 로봇의 처리를 모음
    def _release(self, r: Robot, task_id: str, why: str) -> None:
        """임무를 놓은 로봇을 쉬는 자리로 보낸다.

        실측 지도는 자기 홈으로(_return_home, 구간 중간이면 그 구간의 앞 노드
        부터 계획). 가상 매장은 예전처럼 _go_home. 비상 정지·일시 중단 중인
        로봇은 움직이지 않음(RESUME 도 움직이지 않음).

        Args:
            r: 임무를 놓은 로봇.
            task_id: 놓은 임무(기록용).
            why: 기록용 사유(rebalanced, reassigned, canceled).
        """
        if r.estop or r.task is not None:
            return
        if not self.graph.map_id:
            self._go_home(r)
            return
        # 놓은 임무의 목적지로 다시 출발하지 않게(비켜 서는 중이 아니면)
        if r.pending_goal and not r.yield_to:
            r.pending_goal = None
        self._return_home(r, task_id, reason=f'released={why}')

    # [수정 2026-12-01] T-69 보완: 신규
    def _home_give_up(self, r: Robot, why: str) -> None:
        """홈 복귀를 그만두고 관리자 알람을 한 번 남긴다(실측 지도).

        복귀 경로가 실패로 끝났거나(ROUTE_FAIL) 계획이 재시도 상한 넘게
        막혔을 때. returning 을 풀어 화면이 '복귀 중'으로 남지 않게 하고,
        같은 실패로 저배터리 자동 복귀(T-65)가 다시 보내지 않게 표시한다.
        GO_HOME·MOVE_TO_VERTEX 는 그대로 받는다(새 임무가 표시를 지움).

        Args:
            r: 로봇.
            why: 기록용 사유(예: route=NO_PROGRESS, blocked tries=40).
        """
        r.returning, r.return_wait, r.pending_goal = False, '', None
        r.return_tries = 0
        if r.home_failed:
            return
        r.home_failed = True
        self.io.log('ALERT', robot_id=r.id, zone_id=r.node,
                    result='ADMIN_NOTIFIED',
                    reason=f'HOME_RETURN_FAIL {why} at={r.heading or r.node} '
                           f'home={r.home}')

    def _go_home(self, r, force_home=False):
        """가상 매장: 임무 없는 로봇을 대기 자리(_park_goal)로 보낸다.

        실측 지도에서는 아무것도 하지 않음(임무 뒤 복귀는 _return_home).

        Args:
            r: 로봇.
            force_home: 대기 위치 대신 자기 홈(충전대)으로.
        """
        if self.graph.map_id:
            return
        goal = self._park_goal(r, force_home)
        r.park = goal
        if r.node == goal and not r.heading:
            return
        r.returning = True
        self._start_move(r, goal, 'NORMAL')

    def _event(self, t, state, reason=''):
        """임무 상태 이벤트(TaskEvent)를 낸다. reason 이 비면 t.reason."""
        self.io.task_event(dict(task_id=t.id, task_type=t.type, state=state, robot_id=t.robot_id, visit_id=t.visit_id,
                                order_id=t.order_id, item_id=t.item_id, table_id=t.table_id,
                                plan_version=self.robots[t.robot_id].plan_version if t.robot_id in self.robots else 0,
                                reason=reason or t.reason))

    # ------------------------------------------------------------------ planning
    def _table(self, me, optimistic=False, exclude=()):
        """Reservations of all other robots. optimistic=True ignores their future plans (only what they occupy now):
        used when `me` cannot find a plan, so that `me` goes first and the others re-plan around it."""
        tb = ReservationTable(conflict=self.graph.conflict)
        for o in self.robots.values():
            if o.id == me.id or o.id in exclude:
                continue
            # 낙관: 움직이는 로봇은 지금 잡은 노드만 5초 점유로 봄
            # [수정 2026-12-05] 작업 지시 28 10.5 A-11 (나)(R5-13) 되돌림:
            # pending_goal 로봇을 비킬 때까지 점유로 바꿨더니 실측 모델 30씨앗
            # bottleneck 소요 +9.2 s, 의도 대기 20초 60→65 로 나빠지고 이득이
            # 없어 원래 조건으로 둠(T-87, REPORT 10.5)
            if optimistic and (o.route or o.pending_goal) and not o.estop:
                for n in o.held:
                    tb.add(n, self.now, self.now + 5.0, o.id)
                    tb.itineraries.append([(n, self.now), (n, self.now + 5.0)])
            # 시각이 있는 계획: 남은 계획 + 지금 점유(1.5초) + 이동 궤적
            # (itineraries, 궤적 기반 계획기용)
            # [수정 2026-12-15] 작업 지시 58: 플래너 조율 여부 조건 삭제
            elif o.route and o.route[0].arrive > 0:
                rem = o.route[max(o.idx, 0):]
                hold = self._hold_estimate(o, at_goal=True)
                tb.add_plan(o.id, rem, last_hold=hold)
                for n in o.held:                       # what it physically occupies right now
                    tb.add(n, self.now, self.now + 1.5, o.id)
                pts = [(rem[0].node, min(self.now, rem[0].depart))]
                for i, st in enumerate(rem):
                    if i:
                        pts.append((st.node, st.arrive))
                    pts.append((st.node, st.depart if i + 1 < len(rem) else st.arrive + hold))
                tb.itineraries.append(pts)
            # 그 밖: 잡은 노드를 머무는 예상 시간만큼 점유
            else:
                hold = self._hold_estimate(o)
                for n in o.held:
                    tb.add(n, self.now, self.now + hold, o.id)
                    tb.itineraries.append([(n, self.now), (n, self.now + hold)])
            # [수정 2026-12-21] 작업 지시 93: 안내 로봇이 함께 잡은 입구 옆 자리
            for n in self.greet.side_nodes(o.id):
                tb.add(n, self.now, self.now + 5.0 if optimistic
                       else self.greet.until(o), o.id)
            # [수정 2026-12-21] 작업 지시 94: 후진·회전 때문에 잡은 자리
            for n in self.clear.nodes(o.id):
                tb.add(n, self.now, self.now + 5.0 if optimistic
                       else self.clear.until(o), o.id)
            # [수정 2026-11-20] T-48·T-52: 노드에서 벗어나 서 있는 로봇은 보고
            # 위치에서 pos_block_dist(기본 0.12 m) 안의 노드도 점유(서 있는
            # 동안). 계획이 그 노드를 지나게 세우면 허가 단계에서 막혀 정체가
            # 되므로 미리 피함
            if self._stray(o):
                hold = self._hold_estimate(o) if not o.route else 1.5
                for n, xy in self.graph.nodes.items():
                    # [수정 2026-11-20] T-52: 허가와 같은 거리 기준
                    if math.dist(xy, (o.x, o.y)) < self.pos_block_dist:
                        tb.add(n, self.now, self.now + hold, o.id)
        return tb

    def _hold_estimate(self, o, at_goal=False):
        """로봇 o 가 지금 자리(at_goal 이면 목적지 도착 뒤)에 머물 시간(초).

        INF 는 계속 머묾(비상 정지, 주차, 복귀, MOVE 의 마지막 이동).
        다음 단계가 팔 작업이면 그 시간 + 2초.
        """
        if o.estop:
            return INF
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역이 풀리기를 기다림
        if o.zone_wait and not o.pending_goal:
            return INF
        if at_goal:
            if o.returning:
                return INF
            t = o.task
            # [수정 2026-12-17] 작업 지시 72: 조리대 차례를 기다릴 자리
            if t and t.pi + 1 < len(t.phases) \
                    and t.phases[t.pi + 1][0] == 'queue':
                return INF
            if t and t.pi + 1 < len(t.phases) and t.phases[t.pi + 1][0] == 'arm':
                return t.phases[t.pi + 1][2] + 2.0
            # [수정 2026-11-18] W8-2: 이동 명령(MOVE)처럼 지금 이동이 임무의
            # 마지막 단계면 도착 뒤 그 자리에 계속 섬. 4초 뒤 빈다고 예약하면
            # 뒤 로봇이 막다른 자리까지 들어와 둘 다 멈췄음(W5)
            if t and t.type == 'MOVE' and t.pi + 1 >= len(t.phases):
                return INF
            # [수정 2026-12-16] 작업 지시 66: 이벤트 뒤에 서 있을 시간
            # [수정 2026-12-21] 작업 지시 93: 입구에서 도는 시간도 더함
            turn = 0.0
            for ph in t.phases[t.pi + 1:] if t else ():
                if ph[0] == 'move':
                    break
                if ph[0] == 'turn':
                    turn = ph[2]
                if ph[0] == 'hold':
                    return max(4.0, turn + ph[2] + 2.0)
            return turn + 4.0
        if o.arm_busy:
            return max(1.0, o.arm_until - self.now) + 2.0
        if o.task is None and not o.route and not o.pending_goal:
            return INF                               # parked
        # [수정 2026-12-05] 작업 지시 28 10.5 A-11 (다)(D3): 끊긴 로봇과 경로
        # 없는 보류 임무 로봇은 스스로 비키지 않음. 전에는 4초 뒤 빈다고 봐
        # 그 노드를 지나는 계획을 세웠음
        if not o.online or (not o.route and o.task is not None
                            and o.task.state == 'SUSPENDED'):
            return INF
        # [수정 2026-12-17] 작업 지시 72: 조리대 차례를 기다리는 중
        if (o.task is not None and o.task.pi < len(o.task.phases)
                and o.task.phases[o.task.pi][0] == 'queue'):
            return INF
        # [수정 2026-12-21] 작업 지시 93: 돌고 나서 인사까지 할 시간
        if (o.task is not None and o.task.pi < len(o.task.phases)
                and o.task.phases[o.task.pi][0] == 'turn'):
            return (o.task.phases[o.task.pi][2]
                    + self._hold_estimate(o, at_goal=True))
        # [수정 2026-12-16] 작업 지시 66: 화면을 보여 주며 서 있는 중
        if o.task is not None and o.task.hold_left >= 0:
            return max(4.0, o.task.hold_left + 2.0)
        return 4.0

    # [수정 2026-12-17] 작업 지시 72(T-135): 신규. 비켜 선 유휴 로봇을 함께
    # 계획에 넣으면 비키기와 돌아오기를 끝없이 되풀이했음(v07 이동 대본
    # 씨앗 55)
    def _stands_aside(self, o: Robot) -> bool:
        """임무 없이 비켜 서서(가는 중 포함) 상대를 기다리는 로봇인지."""
        return bool(self.graph.map_id and o.task is None and o.yield_to
                    and o.pending_goal and self.now <= o.yield_until
                    and not self._yield_passed(o))

    # [수정 2026-12-15] 작업 지시 58: 인자 blocked 삭제. 조율하지 않는
    # 플래너의 재계획에서만 값을 넘겼고 그 플래너를 지웠음(T-123)
    def _start_move(self, r, goal, mode, replan=False, allow_flip=True):
        """로봇 r 의 goal 까지 경로를 계획해 채택한다.

        순서: 함께 계획(CCBS) -> 방금 못 간 노드 피하기 -> 기본 계획 ->
        길을 막은 유휴 로봇 비키기 -> 우회 대신 양보 -> 우선순위 뒤집기.
        실패하면 pending_goal 로 1초 뒤 다시 시도한다.

        Args:
            r: 로봇.
            goal: 목적 지점(노드 또는 지점 이름).
            mode: NORMAL, GUIDE, YIELD.
            replan: 진행 중 경로의 재계획(기록 REPLAN, _adopt 참고).
            allow_flip: 함께 계획·우선순위 뒤집기 허용.

        Returns:
            경로를 채택했거나, 비켜 서기를 시작했거나, 사고 구역이 풀리기를
            기다리기로 했으면 True.
        """
        goal = self.graph.resolve(goal)
        # [수정 2026-12-21] 작업 지시 94: 후진 중에 새 경로를 보내면 그 자리에서
        # 돌게 됨. 다음 자리에 닿은 뒤 계획함
        if self.clear.active(r):
            r.pending_goal = (goal, mode, self.now)
            return True
        # [수정 2026-12-05] 작업 지시 30 R05-01: 도크로 들어가다 선 로봇은
        # 도크 앞 노드에서 다시 출발(전에는 도크 한 노드 경로가 되어 로봇이
        # 일반 구간으로 도크에 들어감)
        self._leave_dock_approach(r)
        # [수정 2026-12-05] T-101: 경로 없이 노드 위에 서 있는 로봇은 남은
        # heading(허가만 받고 떠나지 않은 노드)이 아니라 서 있는 노드에서
        # 출발. 전에는 정지·재시도 뒤 경로가 그 노드에서 시작해 로봇이 락
        # 없이도 허가 없이 감(작업 지시 36 4절). 구간 중간이면 그대로
        # [수정 2026-12-17] 작업 지시 72(T-135): 노드에서 몇 cm 나가다 선 로봇은
        # 앞 노드의 락을 계속 쥐는데, 새 계획이 상대를 먼저 보내면 서로
        # 끝없이 기다렸음(계획은 성공하므로 보류도 안 걸림). 서 있던 노드로
        # 먼저 돌아가 락을 놓게 함
        if self._settle_on_node(r) and r.held - {r.node}:
            r.heading = r.node
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역으로 들어가다 선
        # 로봇은 뒤 노드로 돌아가고, 갈 길이 없으면 안전한 노드에서 기다림
        if not r.route and r.heading in self.inc.zone:
            self._rejoin(r, avoid=self.inc.zone)
        self._rejoin(r)
        goal = self.inc.goal_for(r, goal)
        held = self.inc.hold(r, goal, mode)
        if held == 'NODE':
            goal, mode = r.heading, 'NORMAL'
        elif held:
            return True
        r.yield_note = ''
        self._yield_why = ''
        start = r.heading or r.node
        # plan a little slower than the robots drive, so small execution delays do not flip the planned order
        speed = (self.guide_speed if mode == 'GUIDE' else self.speed) * self.plan_speed_factor
        # [수정 2026-11-18] W6: 구간 중간이면 남은 시간을 (지연 + 거리 / 속도)의
        # 절반으로, 노드로 돌아가는 길도 한 구간(지연 포함)으로 봄
        ov = self.plan_overhead
        t0 = self.now
        if r.heading:
            seg = ov + self.graph.dist(r.node, r.heading) / speed
            t0 += seg * 0.5
        if r.heading and r.heading == r.node:        # driving back onto the roadmap from somewhere off it
            back = math.dist((r.x, r.y), self.graph.nodes[r.node])
            t0 += ov + back / speed
        # 목적지 도착 뒤 점유: park 로 복귀면 계속, 아니면 5초
        hold = INF if (r.returning and goal == r.park) else 5.0
        # [수정 2026-12-17] 작업 지시 72: 조리대 대기 자리와 안쪽은 차례대로만
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역도 뺌
        closed = self.cq.closed(r, goal) | self.inc.zone
        req = PlanRequest(r.id, start, goal, t0, speed, goal_hold=hold,
                          blocked=closed, overhead=ov)
        c0 = time.perf_counter()  # 계획 시간(plan_ms) 측정
        steps = None
        # 함께 계획하는 계획기(CCBS): 움직이는 다른 로봇과 함께 계획
        # [수정 2026-12-15] 작업 지시 58: 아래 조건들에서 blocked 와 플래너
        # 조율 여부 삭제(늘 같은 값)
        if self.planner.joint and allow_flip:
            steps = self._plan_joint(r, req)
        if steps is None and r.avoid_node and self.now < r.avoid_until \
                and r.avoid_node not in (goal, start):
            # the robot just failed to reach this node (obstacle, Nav2 gave up): look for a way round it first
            steps = self.planner.plan(
                self.graph,
                PlanRequest(r.id, start, goal, t0, speed, goal_hold=hold,
                            blocked=closed | {r.avoid_node}),
                self._table(r))
        # 기본: 다른 로봇의 예약을 피해 계획
        if steps is None:
            steps = self.planner.plan(self.graph, req, self._table(r))
        # [수정 2026-11-17] T-26: 비켜 준 뒤 원래 노드로 돌아가는 로봇(실측
        # 지도에서 임무 없이 움직이는 로봇)은 다른 로봇을 비키게 하거나
        # 우선순위를 뒤집지 않음. 그러면 서로 끝없이 자리를 바꿈
        # [수정 2026-12-17] 작업 지시 72(T-135): 자기 홈에 남이 서 있으면 예외
        quiet = bool(self.graph.map_id) and r.task is None \
            and mode != 'YIELD' and not self._home_taken(r, goal)
        # 먼 우회이거나 계획이 없으면 길을 막은 유휴 로봇을 비키고 다시 계획
        if self.prefer_yield and mode != 'YIELD' and not quiet \
                and (steps is None or self._long_way(steps, start, goal)) and self._make_way(r, start, goal):
            # an idle robot stood in the way and is stepping aside now: plan again, the short way is opening up
            steps = self.planner.plan(self.graph, req, self._table(r)) or steps
        # 우회 대신 기다리거나 물러서기(_yield_instead)
        if steps is not None and self.prefer_yield \
                and not self.planner.joint \
                and not r.heading and mode != 'YIELD' and not quiet:
            alt = self._yield_instead(r, req, steps, goal, mode)
            if alt == 'RETREAT':                      # stepped aside; the move continues from the side spot
                self.m['plan_calls'] += 1
                self.m['plan_ms'] += (time.perf_counter() - c0) * 1000.0
                return True
            steps = alt or steps
        # [수정 2026-11-17] T-24: 마주 본 두 로봇이 1초마다 서로 뒤집어
        # 아무도 출발하지 못했음. 뒤집힌 쪽은 FLIP_HOLD 동안 되뒤집지 못함
        if steps is None and allow_flip \
                and not quiet and self.now >= r.no_flip_until:
            steps = self.planner.plan(
                self.graph, req, self._table(r, optimistic=True))
            # priority flip: the others must now plan around us
            if steps is not None:
                self.m['flips'] += 1
                for o in self.robots.values():
                    if o.id != r.id and (o.route or o.pending_goal) and not o.estop:
                        o.needs_replan = True
                        o.no_flip_until = self.now + FLIP_HOLD
        self.m['plan_calls'] += 1
        self.m['plan_ms'] += (time.perf_counter() - c0) * 1000.0
        r.goal, r.mode = goal, mode
        if steps is None and quiet:  # 임무 없는 복귀가 막힘
            if r.heading and r.route:
                # 구간을 달리는 중: 허가받은 노드까지만 가서 다시 판단함.
                # 구간 중간에 서면 다른 로봇이 비켜 달라고 할 수 없음
                r.route = r.route[:max(r.granted, r.idx) + 1]
                r.pending_goal = (goal, mode, self.now + 1.0)
                return False
            # [수정 2026-12-05] 작업 지시 28 10.7(T-88): 막다른 곳 진입 구역에서
            # 나갈 길을 그곳으로 가려는 임무 로봇이 막았으면 구역 밖으로 물림
            if self._clear_dead_end(r, goal):
                r.pending_goal = (goal, mode, self.now + 1.0)
                return False
            # [수정 2026-12-17] 작업 지시 72(T-135): 남의 홈에 선 로봇 때문에
            # 홈 앞에서 막혔으면 물러서서 그 로봇이 나올 길을 냄
            if self._back_off_dead_end(r, goal, mode):
                return True
            # 돌아갈 길이 막혀 있음: 다시 시도하지 않고 지금 노드에 남음
            if r.heading == r.node and not self._rejoin_needed(r):
                r.heading = ''
            r.pending_goal = None
            r.yield_to = r.yield_from = ''
            self.io.log('YIELD_STAY', robot_id=r.id, zone_id=goal,
                        reason=f'no_way_back at={r.node}')
            self._stop_route(r)
            return False
        # [수정 2026-12-17] 작업 지시 72(T-135): 막다른 곳 맞물림
        if steps is None and self._back_off_dead_end(r, goal, mode):
            return True
        if steps is None:  # 계획 실패: 1초 뒤 다시 시도
            self.m['plan_fail'] += 1
            r.pending_goal = (goal, mode, self.now + 1.0)
            self.io.log('PLAN_FAIL', robot_id=r.id, task_id=r.task.id if r.task else '', zone_id=goal,
                        result=self.planner.name)
            if r.route:                               # keep standing where we are
                self._stop_route(r)
            self._plan_fail_watch(r, goal)
            return False
        # [수정 2026-12-17] T-135: 실패 묶음 지우기는 _adopt 로 옮김(다른
        # 로봇의 함께 계획으로 경로를 받은 때도 지움)
        # [수정 2026-11-17] T-23: 계획에 든 대기와 양보하지 않은 이유를 기록
        self._log_plan_notes(r, steps, start, goal, mode)
        self._adopt(r, steps, goal, mode, replan)
        return True

    # [수정 2026-11-17] T-23: 실기기에서 양보처럼 보인 동작(계획 대기,
    # 우회)이 로그에 남지 않았음. 기록만 추가하고 판단은 바꾸지 않음
    def _user_of(self, r: Robot, nodes) -> str:
        """다른 로봇 중 `nodes`(와 너무 가까운 노드)를 쓰는 첫 로봇의 id.

        Args:
            r: 기준 로봇.
            nodes: 확인할 노드들.

        Returns:
            로봇 id. 없으면 ''.
        """
        region = set(nodes)
        for n in list(region):
            region |= self.graph.conflict[n]
        for o in self.robots.values():
            if o.id == r.id:
                continue
            used = set(o.held)
            if o.route:
                used |= {st.node for st in o.route[max(o.idx, 0):]}
            if used & region:
                return o.id
        return ''

    def _log_plan_notes(self, r: Robot, steps: list, start: str, goal: str,
                        mode: str) -> None:
        """채택한 계획의 대기(PLAN_WAIT)와 우회 이유(YIELD_SKIP)를 기록함.

        Args:
            r: 계획을 받은 로봇.
            steps: 채택한 계획.
            start: 출발 노드.
            goal: 목적 노드.
            mode: 주행 모드.
        """
        if len(steps) < 2 or mode == 'YIELD':
            return
        task_id = r.task.id if r.task else ''
        # [수정 2026-12-15] 작업 지시 58: 플래너 조율 여부 조건 삭제
        if steps[0].arrive > 0:
            waits = [(i, s.depart - s.arrive) for i, s in enumerate(steps[:-1])
                     if s.depart - s.arrive > 1.0]
            if waits:
                i, wait = waits[0]
                who = self._user_of(r, [steps[i + 1].node])
                key = (goal, steps[i].node, who)
                if key != r.wait_note:
                    r.wait_note = key
                    self.io.log(
                        'PLAN_WAIT', robot_id=r.id, task_id=task_id,
                        zone_id=steps[i].node,
                        reason=f'wait={wait:.1f}s for={who or "?"} '
                               f'next={steps[i + 1].node} '
                               f'total={sum(w for _, w in waits):.1f}s')
        short = self.graph.shortest_dist(start, goal)
        # [수정 2026-11-20] D-05: 경로 길이 합을 _plan_length 하나로 모음
        length = self._plan_length(steps)
        if length <= short + 0.05:
            return
        limit = max(short * self.yield_detour_ratio,
                    short + self.yield_detour_min)
        # [수정 2026-12-15] 작업 지시 58: 조율하지 않는 재계획 사유 삭제(그런
        # 재계획이 없음)
        if not self.prefer_yield:
            why = 'prefer_yield_off'
        elif self.planner.joint:
            why = 'planner_without_yield'
        elif length <= limit:
            why = 'below_threshold'
        elif r.heading:
            why = 'robot_between_nodes'
        else:
            why = self._yield_why or 'no_side_spot'
        who = self._user_of(r, self._shortest_path(start, goal))
        key = (goal, why, who)
        if key != r.skip_note:
            r.skip_note = key
            self.io.log(
                'YIELD_SKIP', robot_id=r.id, task_id=task_id, zone_id=goal,
                reason=f'{why} by={who or "?"} detour={length:.2f}m '
                       f'short={short:.2f}m limit={limit:.2f}m')

    # ------------------------------------------------------------------ exception handling: robot off the roadmap
    def _rejoin(self, r, avoid=()):
        """A standing robot that is not on a roadmap node (Nav2 gave up between two nodes, somebody moved it, the
        localisation jumped) gets the nearest free node as the start of its next route: `heading` is set to that
        node, so the route starts there, the robot drives to it first and only then asks for permissions.
        `avoid`: nodes not to pick (the node it just failed to reach). Returns True when a node was chosen."""
        if not r.online or r.route:
            return False
        pos = (r.x, r.y)
        pool = None
        if r.heading:
            if r.heading == r.node and r.node not in avoid:
                return False                              # already on its way back onto the roadmap
            if not avoid:
                return False                              # between two nodes: carry on to the one ahead (as before)
            pool = [n for n in (r.node, r.heading) if n not in avoid]
        elif math.dist(pos, self.graph.nodes[r.node]) <= self.off_node_dist:
            return False

        # 피할 노드가 아니고 다른 로봇이 막지 않은 노드만 남김
        def free(nodes):
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역으로는 안 감
            return [n for n in nodes if n not in avoid
                    and n not in self.inc.zone
                    and self._blocker(n, r.id) is None]
        cands = free(pool) if pool else []
        if not cands:
            cands = free(self.graph.nodes)
        if not cands:
            return False
        n = min(cands, key=lambda k: math.dist(pos, self.graph.nodes[k]))
        d = math.dist(pos, self.graph.nodes[n])
        if d > self.rejoin_max_dist:
            return False
        # keep the locks of nodes the body still overlaps; they are released when the robot reports the new node
        # [수정 2026-12-17] 작업 지시 70: SAFE_DIST -> 지도별 safe_dist
        keep = {k for k in r.held if math.dist(
            pos, self.graph.nodes[k]) < self.graph.safe_dist}
        for k in r.held - keep - {n}:
            if self.locks.get(k) == r.id:
                del self.locks[k]
        r.held = keep | {n}
        self.locks[n] = r.id
        r.node = r.heading = n
        self.m['rejoins'] += 1
        self.io.log('REJOIN', robot_id=r.id, zone_id=n, task_id=r.task.id if r.task else '', reason=f'off_node={d:.2f}m')
        return True

    # [수정 2026-12-05] 작업 지시 30 R05-01: 신규
    def _leave_dock_approach(self, r) -> bool:
        """도크로 들어가다 선 로봇의 출발 노드를 도크 앞 노드로 되돌린다.

        도킹 구간에서 실패(DOCK_BLOCKED·REJECTED·FMS_RESTART·E_STOP)하거나
        취소된 로봇은 heading 이 도크로 남아, 다음 경로가 도크에서 시작했다
        (같은 도크로 가면 ['D1_STOP'] 한 노드). 로봇은 그 경로를 도킹이
        아닌 일반 구간으로 들어갔다. 서 있는 로봇의 heading 이 도크이고
        아직 도크에 닿지 않았으면(node != heading) 도크를 뺀 가까운 노드
        (보통 지나온 진입 노드)로 _rejoin 해, 다음 경로가 그 노드에서
        시작해 도킹 구간으로 끝나게 한다. 도크를 60초 피하는 avoid_node
        는 쓰지 않는다(목적지가 그 도크일 수 있음).

        Args:
            r: 로봇.

        Returns:
            출발 노드를 바꿨으면 True.
        """
        dock = r.heading
        if r.route or not dock or dock == r.node \
                or dock not in self.dock_nodes:
            return False
        if not self._rejoin(r, avoid={dock}):
            return False
        self.io.log('DOCK_REENTRY', robot_id=r.id, zone_id=r.node,
                    task_id=r.task.id if r.task else '',
                    reason=f'dock={dock}')
        return True

    # [수정 2026-12-05] T-101: 신규(T-100 의 판정을 경로 시작에서도 씀)
    def _settle_on_node(self, r: Robot, why: str = '') -> bool:
        """경로 없이 노드 위에 선 로봇의 heading 잔여를 지운다.

        허가만 받고 출발하지 못한 로봇(경로 실패·비상 정지·일시 중단)은
        heading 이 허가한 노드로 남아, 다음 경로가 그 노드에서 시작했다.
        경로가 없고, 위치 보고가 믿을 만하고(연결, 위치 추정 중 아님,
        STATUS_TIMEOUT_SEC 안의 보고), 보고 위치가 서 있는 노드에서
        off_node_dist 안이면 heading 을 지우고 서 있는 노드를 잡는다. 몸이
        아직 SAFE_DIST 안으로 걸친 노드의 락은 남긴다(_rejoin 과 같은 기준,
        다음 도착 보고 때 풀림). 구간 중간(heading == node 인 노드 복귀
        포함)이거나 위치를 믿을 수 없으면 바꾸지 않는다.

        Args:
            r: 로봇.
            why: 기록용 사유(경로 실패 이유 등).

        Returns:
            heading 을 지웠으면 True.
        """
        if r.route or not r.heading or r.heading == r.node:
            return False
        if not r.online or r.localizing \
                or self.now - r.last_status > STATUS_TIMEOUT_SEC:
            return False
        pos = (r.x, r.y)
        if math.dist(pos, self.graph.nodes[r.node]) > self.off_node_dist:
            return False
        head = r.heading
        r.heading = ''
        # [수정 2026-12-17] 작업 지시 70: SAFE_DIST -> 지도별 safe_dist
        keep = {k for k in r.held if k != r.node and math.dist(
            pos, self.graph.nodes[k]) < self.graph.safe_dist}
        for k in r.held - keep - {r.node}:
            if self.locks.get(k) == r.id:
                del self.locks[k]
        r.held = keep | {r.node}
        self.locks[r.node] = r.id
        note = ' lock_kept' if head in keep else ''
        self.io.log('ZONE_EXIT', robot_id=r.id, zone_id=head,
                    plan_version=r.plan_version,
                    reason=f'not_departed {why}'.strip() + note)
        return True

    # ------------------------------------------------------------------ yielding instead of a long way round
    def _shortest_path(self, a, b):
        """빈 로드맵에서 a 부터 b 까지의 최단 경로 노드 목록(점유 무시)."""
        h = self.graph.sp_from(b)
        path = [a]
        while path[-1] != b and path[-1] in h and len(path) <= len(self.graph.nodes):
            path.append(min(self.graph.adj[path[-1]], key=lambda e: e[1] + h.get(e[0], 1e18))[0])
        return path

    # [수정 2026-11-20] D-05: 같은 계산이 세 곳에 있어 한 메서드로 모음
    def _plan_length(self, steps):
        """경로의 통로 길이 합(m). 같은 노드에 머무는 대기 스텝은 0."""
        return sum(self.graph.dist(a.node, b.node)
                   for a, b in zip(steps, steps[1:], strict=False)
                   if a.node != b.node)

    def _long_way(self, steps, start, goal):
        """True when the plan is a long way round compared with the shortest path on the empty roadmap."""
        short = self.graph.shortest_dist(start, goal)
        # [수정 2026-11-20] D-05: 경로 길이 합을 _plan_length 하나로 모음
        length = self._plan_length(steps)
        return length > max(short * self.yield_detour_ratio, short + self.yield_detour_min)

    def _make_way(self, r, start, goal):
        """Idle robots parked on the shortest path of `r` (or too close to its goal) step aside into a side spot
        instead of making `r` drive a long way round, or wait for ever. Returns True when one started to move."""
        path = self._shortest_path(start, goal)
        region = set(path)
        for n in path:
            region |= self.graph.conflict[n]
        moved = False
        for o in self.robots.values():
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역이 풀리기를
            # 기다리는 로봇도 비켜 줌
            if o.id == r.id or not o.online or o.estop \
                    or (o.task and not o.zone_wait) \
                    or o.route or o.pending_goal or o.arm_busy \
                    or o.heading or o.node not in region or self.now - o.last_yield < 10.0:
                continue
            # [수정 2026-11-17] T-26: 실측 지도에서는 비켜 준 로봇이 상대가
            # 지나간 뒤 서 있던 노드로 돌아감(운영자가 세워 둔 자리 유지).
            # 상대의 목적지가 그 노드이거나 너무 가까우면 돌아가지 않음
            target = self.graph.resolve(goal)
            back = bool(self.graph.map_id) and o.node not in (
                {target} | self.graph.conflict[target])
            if self._retreat(o, r, strict=True, clear=region, stay=True,
                             back=back):
                o.last_yield = self.now
                self.m['yields'] += 1
                moved = True
            # [수정 2026-11-17] T-24: 비킬 자리가 다른 유휴 로봇에 막혀 있으면
            # 그 로봇부터 비키게 함 (전에는 포기해 PLAN_FAIL 이 반복됨)
            elif self._clear_exit(o, r, region):
                moved = True
        return moved

    def _clear_exit(self, o: Robot, r: Robot, region: set) -> bool:
        """`o`가 `region` 밖으로 나갈 길을 막고 선 유휴 로봇을 비키게 함.

        Args:
            o: 비켜야 하지만 비킬 자리가 없는 유휴 로봇.
            r: 지나가려는 로봇.
            region: `r`이 지나갈 노드와 그에 너무 가까운 노드.

        Returns:
            비키기 시작한 로봇이 있으면 True.
        """
        # 비킬 수 있는 유휴 로봇: 연결됨, 정지·임무·경로·팔 작업·주행 없음,
        # 마지막으로 비킨 뒤 10초 지남
        def idle(q: Robot) -> bool:
            return bool(q.online and not (
                q.estop or (q.task and not q.zone_wait)
                or q.route or q.pending_goal or q.arm_busy
                or q.heading) and self.now - q.last_yield >= 10.0)

        # 유휴 로봇이 선 노드는 지나갈 수 있다고 보고 가장 가까운 출구를 찾음
        prev, order, exit_node = {o.node: None}, [o.node], None
        for u in order:
            for n, _ in self.graph.adj[u]:
                # [수정 2026-12-17] 작업 지시 72: 대기 자리로는 나가지 않음
                if n in prev or n in self.cq.closed(o, '') \
                        or n in self.inc.zone:  # [수정 2026-12-17] T-139
                    continue
                owner = self._blocker(n, o.id)
                if owner is not None and (
                        owner == r.id or not idle(self.robots[owner])):
                    continue
                prev[n] = u
                order.append(n)
                if n not in region:
                    exit_node = n
                    break
            if exit_node:
                break
        if exit_node is None:
            return False
        # 출구까지의 길과 그에 너무 가까운 노드(비워야 할 곳)
        need, n = set(), exit_node
        while n is not None:
            need |= {n} | self.graph.conflict[n]
            n = prev[n]
        # 그 길 위 노드의 락을 잡은 유휴 로봇을 비키게 함
        moved = False
        for q in self.robots.values():
            if q.id in (o.id, r.id) or not idle(q) or not q.held & need:
                continue
            if self._retreat(q, o, strict=True, clear=region | need,
                             stay=True):
                q.last_yield = self.now
                self.m['yields'] += 1
                moved = True
        return moved

    # [수정 2026-12-17] 작업 지시 72(T-135): 아래 셋은 신규
    def _idle_at(self, node: str, rid: str) -> Robot | None:
        """노드에 임무 없이 쉬는 다른 로봇(없으면 None)."""
        return next((o for o in self.robots.values()
                     if o.id != rid and o.node == node and not (
                         o.task or o.route or o.heading or o.pending_goal
                         or o.arm_busy or o.estop) and o.online), None)

    def _home_taken(self, r: Robot, goal: str) -> bool:
        """홈으로 돌아가는 r 의 홈에 다른 로봇이 쉬고 있는지."""
        return goal == r.home and self._idle_at(goal, r.id) is not None

    def _rejoin_needed(self, r: Robot) -> bool:
        """노드로 돌아가야 하는지(벗어났거나 다른 노드의 락을 쥠)."""
        return bool(r.held - {r.node}) or math.dist(
            (r.x, r.y), self.graph.nodes[r.node]) > self.off_node_dist

    def _back_off_dead_end(self, r: Robot, goal: str, mode: str) -> bool:
        """막다른 목적지에서 쉬는 로봇의 하나뿐인 출구에서 물러선다.

        r 이 막다른 곳(홈)의 앞 노드에 서 있으면 그곳에서 쉬는 로봇이 나올
        수 없고 r 도 들어갈 수 없다. r 이 먼저 물러서면, 다시 출발할 때
        _make_way 가 쉬던 로봇을 비키게 한다.

        Args:
            r: 막힌 로봇.
            goal: r 이 가려는 노드.
            mode: 이동 방식.

        Returns:
            물러서기 시작했으면 True.
        """
        adj = self.graph.adj[goal]
        if len(adj) != 1 or r.node != adj[0][0] or r.heading \
                or self.now - r.last_yield < 10.0:
            return False
        o = self._idle_at(goal, r.id)
        if o is None:
            return False
        ends = {n for n, e in self.graph.adj.items() if len(e) == 1}
        if not self._retreat(r, o, goal=goal, mode=mode,
                             clear=ends | {r.node}):
            return False
        r.last_yield = self.now
        self.m['yields'] += 1
        self.io.log('DEAD_END_BACK_OFF', robot_id=r.id, zone_id=goal,
                    task_id=r.task.id if r.task else '',
                    reason=f'blocked_by={o.id}')
        return True

    # [수정 2026-12-05] 작업 지시 28 10.7(T-88): 막다른 곳 세 대 맞물림 풀기
    def _clear_dead_end(self, r: Robot, goal: str) -> bool:
        """막다른 곳 진입 구역의 출구를 막은 임무 로봇을 물러나게 함.

        r 이 막다른 노드 D(이웃 하나)나 그 진입 구역(D, 진입 노드 E, E 의
        이웃)에 서서 나갈 길이 없을 때, 같은 구역에 서서 D 로 가려고
        기다리는 임무 로봇을 구역 밖으로 물러나게 한다. 물러날 자리는 r 이
        홈(r.home)으로 가는 최단 길을 비우는 곳을 먼저 고른다(한 칸만
        물러나 그 길 위에 서면 둘이 번갈아 비키기를 되풀이함, 경량 시뮬 실행
        25). goal 인자는 반복문 안에서 덮어써져 쓰이지 않고, 길은 항상
        r.home 기준.

        Args:
            r: 나가지 못한 로봇.
            goal: r 이 가려는 노드(쓰이지 않음, 위 참고).

        Returns:
            물러나기 시작한 로봇이 있으면 True.
        """
        for d, adj in self.graph.adj.items():
            if len(adj) != 1:
                continue
            entry = adj[0][0]
            zone = {d, entry} | {n for n, _ in self.graph.adj[entry]}
            if r.node not in zone:
                continue
            for q in sorted(self.robots.values(), key=lambda b: b.id):
                if q.id == r.id or not q.task or q.estop or not q.online \
                        or q.node not in zone or q.heading or q.arm_busy:
                    continue
                goal = q.route[-1].node if q.route else (
                    self.graph.resolve(q.pending_goal[0]) if q.pending_goal
                    else '')
                if goal != d:
                    continue
                # 임무 없는 로봇이라 결국 홈으로 감(goal 은 양보 뒤 돌아갈
                # 노드일 수 있어 진입 구역 안에서 끝남)
                way = set(self._shortest_path(r.node, r.home or goal))
                for n in list(way):
                    way |= self.graph.conflict[n]
                if self._retreat(q, r, goal=d, strict=True,
                                 clear=zone | way) \
                        or self._retreat(q, r, clear=zone):
                    q.last_yield = self.now
                    self.m['yields'] += 1
                    self.io.log('YIELD_DEAD_END', robot_id=q.id, zone_id=d,
                                reason=f'exit_for={r.id}')
                    return True
        return False

    def _in_the_way(self, r, path):
        """The moving robot whose route (or body) meets `path` first, or None. Parked and stopped robots do not
        count: they will not move away, so driving round them is right."""
        best, at = None, len(path)
        index = {n: i for i, n in reversed(list(enumerate(path)))}
        for o in self.robots.values():
            if o.id == r.id or o.estop or not o.route:
                continue
            nodes = set(o.held) | {st.node for st in o.route[max(o.idx, 0):]}
            for n in list(nodes):
                nodes |= self.graph.conflict[n]
            hit = min((index[n] for n in nodes if n in index), default=None)
            if hit is not None and hit < at:
                best, at = o, hit
        return best

    def _yield_instead(self, r, req, steps, goal, mode):
        """`steps` avoids another robot. If that costs a long way round, give way instead: a plan that waits on the
        short path, or 'RETREAT' after backing into a side spot (the move then continues from there), else None."""
        if not self._long_way(steps, req.start, goal):
            return None
        short = self.graph.shortest_dist(req.start, goal)
        # [수정 2026-11-20] D-05: 경로 길이 합을 _plan_length 하나로 모음
        length = self._plan_length(steps)
        path = self._shortest_path(req.start, goal)
        o = self._in_the_way(r, path)
        # [수정 2026-11-17] T-23: 양보하지 않는 이유를 남김(기록용)
        if o is None:
            self._yield_why = 'no_moving_robot_on_path'
            return None
        # [수정 2026-12-05] 작업 지시 29 Q-6: E731 lambda 대입 → def
        def loaded(x, md):
            return md == 'GUIDE' or bool(x.task and x.task.carrying)
        if loaded(r, mode) and not loaded(o, o.mode):
            self._yield_why = 'carrying'
            return None                               # guests in tow / food on board: keep moving, do not wait
        on = set(path)
        if self._stay_region(o) & on:
            self._yield_why = 'other_stops_on_path'
            return None                               # it will stop ON our short path: waiting cannot help, go round
        wait = self.planner.plan(self.graph, PlanRequest(
            # [수정 2026-11-18] W6: 구간 지연을 그대로 넘김
            r.id, req.start, goal, req.t0, req.speed,
            goal_hold=req.goal_hold, overhead=req.overhead,
            # [수정 2026-12-17] 작업 지시 72: 막은 노드도 그대로 넘김
            blocked=req.blocked | {
                n for n in self.graph.nodes if n not in on}), self._table(r))
        if wait is not None and all(s.node in on for s in wait) \
                and wait[-1].arrive - steps[-1].arrive <= self.yield_max_wait:
            self.m['yields'] += 1
            r.yield_note = o.id
            self.io.log('YIELD_WAIT', robot_id=r.id, zone_id=goal, task_id=r.task.id if r.task else '',
                        reason=f'yield_to={o.id} wait={wait[-1].arrive - steps[-1].arrive:+.1f}s '
                               f'instead_of_detour={length - short:+.2f}m')
            return wait
        if self.now - r.last_yield > 10.0 and self._retreat(r, o, goal=goal, mode=mode, strict=True):
            r.last_yield = self.now
            self.m['yields'] += 1
            return 'RETREAT'
        self._yield_why = 'wait_too_long_no_side_spot'
        return None

    def _stay_region(self, o):
        """Nodes robot `o` will occupy once its current move is over (its goal and the nodes too close to it)."""
        g = o.pending_goal[0] if o.pending_goal else (o.route[-1].node if o.route else o.node)
        return {g} | self.graph.conflict[g]

    def _reachable(self, src, dst, closed):
        """closed 노드를 지나지 않고 src 에서 dst 로 갈 수 있는지."""
        seen, todo = {src}, [src]
        while todo:
            u = todo.pop()
            if u == dst:
                return True
            for n, _ in self.graph.adj[u]:
                if n not in seen and n not in closed:
                    seen.add(n)
                    todo.append(n)
        return False

    def _adopt(self, r, steps, goal, mode, replan=False):
        """계획 steps 를 로봇 r 의 경로로 채택하고 로봇에 보낸다.

        출발 = 목적지면 바로 도착 처리하고, 구간 중간 재계획에서 지나는
        노드가 같으면 경로를 다시 보내지 않고 시각만 고친다.
        """
        same_kind = r.goal == goal and r.mode == mode
        r.goal, r.mode, r.pending_goal = goal, mode, None
        # [수정 2026-12-17] T-135: 계획 성공이면 실패 묶음을 지움(W8-3).
        # _start_move 에서만 지워서, 함께 계획으로 경로를 받아 잘 달리던
        # 로봇이 다음 실패 한 번에 "47초째 실패"로 보류됐음(v08 씨앗 79)
        r.plan_fail = None
        # [수정 2026-12-05] 작업 지시 28 10.5 A-11 (가)(R5-12): 새 경로를 받은
        # 로봇은 더 이상 비켜 서는 중이 아님. 전에는 yield_to 가 남아 상대가
        # T-24 규칙으로 이 로봇을 기다리고, 이 로봇은 상대를 기다려 서로
        # 기다렸음(물러나는 경로는 _retreat 이 직접 정해 여기를 거치지 않음)
        if mode != 'YIELD':
            r.yield_to = r.yield_from = ''
        if len(steps) == 1 and not r.heading and steps[0].node == r.node:
            # start == goal: nothing to drive, so no progress report would ever come. Treat it as arrived now.
            if r.route:
                self._stop_route(r)
            r.plan_version += 1
            self._arrived(r)
            return
        if replan and r.route and r.heading and same_kind and not r.yield_to and steps[0].arrive > 0:
            # The robot is between two nodes and the new plan visits the same nodes: only the timing changed. Keep the
            # route and its version and take over the new times. Re-sending it restarts the robot's current segment,
            # and a robot that is re-planned every few seconds (others keep changing plans) then never arrives.
            k = r.idx + 1
            if [s.node for s in r.route[k:]] == [s.node for s in steps]:
                for old, new in zip(r.route[k:], steps):
                    old.arrive, old.depart = new.arrive, new.depart
                return
        r.plan_version += 1
        r.route, r.idx, r.granted = steps, -1 if r.heading else 0, 0
        r.wait_since, r.blocked_by = None, ''
        self.io.send_route(r.id, r.task.id if r.task else 'RETURN', r.plan_version, mode,
                           r.task.visit_id if r.task else 0, steps)
        self.io.log('REPLAN' if replan else 'PLAN', robot_id=r.id, task_id=r.task.id if r.task else 'RETURN',
                    plan_version=r.plan_version, zone_id=goal, result=self.planner.name,
                    reason=f'len={len(steps)} eta={steps[-1].arrive - self.now:.1f}' if steps[-1].arrive else f'len={len(steps)}')

    def _request(self, o, goal, mode):
        """다른 로봇 o 의 계획 요청(함께 계획용, _start_move 와 같은 식)."""
        speed = (self.guide_speed if mode == 'GUIDE' else self.speed) * self.plan_speed_factor
        # [수정 2026-11-18] W6: 구간 지연 포함(_start_move 와 같은 식)
        ov = self.plan_overhead
        t0 = self.now
        if o.heading:
            t0 += (ov + self.graph.dist(o.node, o.heading) / speed) * 0.5
        hold = INF if (o.returning and goal == o.park) else self._hold_estimate(o, at_goal=True)
        # [수정 2026-12-17] 작업 지시 72: blocked 추가
        return PlanRequest(o.id, o.heading or o.node, goal, t0, speed,
                           goal_hold=hold, overhead=ov,
                           blocked=self.cq.closed(o, self.graph.resolve(goal))
                           | self.inc.zone)  # [수정 2026-12-17] T-139

    def _plan_joint(self, r, req):
        """Joint planners (CCBS): plan `r` together with every other robot that is on its way somewhere."""
        # [수정 2026-12-14] 작업 지시 53(T-121): 막힌 길에서 기다리는 로봇은
        # 빼서(서 있는 로봇으로 예약표에 남음) 기다림을 끊지 않음
        others = [o for o in self.robots.values()
                  if o.id != r.id and not o.estop
                  and (o.route or o.pending_goal)
                  and (o.route or self.now >= o.blk_hold_until)
                  # [수정 2026-12-21] 작업 지시 94: 후진 중에는 바꾸지 않음
                  and not self.clear.active(o)
                  # [수정 2026-12-17] 작업 지시 72(T-135): 비켜 서서 기다리는
                  # 유휴 로봇을 도로 불러들이지 않음
                  and (o.route or not self._stands_aside(o))]
        if not others:
            return None
        # [수정 2026-12-24] T-160: 입구 옆 자리를 잡은 안내가 있으면 공동
        # 계획을 건너뜀. 공동 계획은 이 자리를 몰라 두 대가 서로 기다렸음
        if self.greet.held:
            return None
        reqs = [req] + [self._request(o, o.pending_goal[0] if o.pending_goal else o.goal,
                                      o.pending_goal[1] if o.pending_goal else o.mode) for o in others]
        plans = self.planner.plan_joint(self.graph, reqs, self._table(r, exclude={o.id for o in others}))
        if plans is None:
            self.m['joint_fail'] += 1
            return None
        self.m['joint_plans'] += 1
        for o in others:
            g, md = (o.pending_goal[0], o.pending_goal[1]) if o.pending_goal else (o.goal, o.mode)
            old = [s.node for s in o.route[max(o.idx, 0):]] if o.route else None
            new = plans[o.id]
            if old == [s.node for s in new] and o.route and abs(new[-1].arrive - o.route[-1].arrive) < 1.0:
                continue                                   # unchanged: do not disturb the robot
            self._adopt(o, new, g, md, replan=True)
        return plans[r.id]

    def _stop_route(self, r):
        """로봇의 경로를 취소하고 관제 쪽 경로를 지운다(락은 그대로)."""
        self.io.cancel_route(r.id)
        r.route = None

    # ------------------------------------------------------------------ traffic layer
    def _drive(self, r, dt):
        """교통 계층: 로봇 r 의 다음 노드 허가를 판단한다(tick 마다).

        계획의 출발 시각 전이면 기다리고, 늦었으면 남은 계획을 미룬다. 다음
        노드(와 너무 가까운 노드)가 비면 락을 잡고 허가를 내고, 막혀서
        stall_timeout 넘게 기다리면 _resolve_stall 로 넘긴다.

        Args:
            r: 로봇.
            dt: 지난 tick 부터의 시간(초, 대기 지표용).
        """
        # [수정 2026-11-17] A3: 끊긴 로봇과 보류된 임무의 로봇에는 새 허가를
        # 내지 않고 보류한 이동도 시작하지 않음. 이미 낸 허가와 락은 그대로
        if r.estop or not r.online or (r.task and r.task.state == 'SUSPENDED'):
            return
        # 다시 시도할 시각이 됐고 양보 상대가 지나갔으면 원래 목적지로
        if r.pending_goal and self.now >= r.pending_goal[2] and self._yield_done(r):
            g, mode, _ = r.pending_goal
            # [수정 2026-12-14] 작업 지시 53(T-121): 알람 뒤 재시도는 우회
            # 횟수를 비우고 처음부터(10 초 기다림 → 우회 → 알람)
            if r.blk_retry_at and self.now >= r.blk_retry_at:
                self._block_restart(r, 'auto')
            self._start_move(r, g, mode, replan=True)
        # 경로 없음, route[0] 으로 가는 중, 허가한 구간을 주행 중이면 할 일 없음
        if not r.route or r.idx < 0 or r.idx != r.granted:
            return
        if r.idx >= len(r.route) - 1:  # 마지막 노드: 허가할 구간 없음
            return
        # 시각이 있는 계획: 출발 시각 전에는 허가하지 않음
        # [수정 2026-12-15] 작업 지시 58: 플래너 조율 여부 조건 삭제
        timed = r.route[0].arrive > 0
        cur = r.route[r.idx]
        if timed:
            if self.now < cur.depart - 0.05:
                self.m['planned_wait'] += dt
                return
            late = self.now - cur.depart
            if late > 0.2:                                   # we are late: shift the rest of our plan
                for s in r.route[r.idx:]:
                    s.arrive += late if s is not cur else 0.0
                    s.depart += late
        # 다음 노드가 비었으면 락을 잡고 허가
        nxt = r.route[r.idx + 1].node
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역은 허가하지 않고
        # 다음 주기에 다시 계획함
        if nxt in self.inc.zone:
            r.needs_replan = True
            return
        owner = self._blocker(nxt, r.id)
        # [수정 2026-12-21] 작업 지시 93: 안내로 입구에 들어갈 때는 옆 자리도
        # 함께 잡음. 비기를 기다리는 동안(상한 있음) 정체로 다루지 않음
        # [수정 2026-12-21] 작업 지시 94: 옆 홈이 차 있으면 후진으로 바꿔 보냄
        if owner is None and not (self.greet.allow(r, nxt)
                                  and self.clear.allow(r, nxt)):
            self.m['blocked_wait'] += dt
            return
        if owner is None:
            self.locks[nxt] = r.id
            r.held.add(nxt)
            r.heading = nxt
            r.granted = r.idx + 1
            r.wait_since, r.blocked_by = None, ''
            self.m['grants'] += 1
            self.io.grant(r.id, r.task.id if r.task else 'RETURN', r.plan_version, r.granted)
            self.io.log('ZONE_GRANT', robot_id=r.id, zone_id=nxt, plan_version=r.plan_version,
                        task_id=r.task.id if r.task else 'RETURN')
            return
        # blocked by another robot's lock
        if r.wait_since is None:
            r.wait_since, r.blocked_by = self.now, owner
            # [수정 2026-11-20] T-48: 보고 위치로 막혔으면 표시(off_node)
            why = f'held_by={owner}' + (
                ' off_node' if self.locks.get(nxt) != owner and not any(
                    self.locks.get(n) == owner
                    for n in self.graph.conflict[nxt]) else '')
            self.io.log('ZONE_REQUEST', robot_id=r.id, zone_id=nxt,
                        plan_version=r.plan_version, reason=why)
        self.m['blocked_wait'] += dt
        if self.now - r.wait_since > self.stall_timeout and self.now - r.last_replan > 2.0:
            self._resolve_stall(r, owner)

    def _blocker(self, node, rid):
        """Robot that prevents `rid` from entering `node` (holds it or a node too close to it), else None."""
        # [수정 2026-11-18] W8-1: 집합 순서(PYTHONHASHSEED)에 따라 막는 로봇이
        # 달라져 판단이 갈렸음. 정렬된 순서로 봄
        for n in (node, *sorted(self.graph.conflict[node])):
            o = self.locks.get(n)
            if o not in (None, rid):
                return o
        # [수정 2026-11-20] T-48: 노드에서 벗어나 서 있는 로봇은 보고 위치로도
        # 막음(락은 가장 가까운 노드에만 잡혀 있어 옆 노드가 비어 보였음)
        return self._pos_blocker(node, rid)

    # [수정 2026-11-20] T-48: 신규
    def _stray(self, o: Robot) -> bool:
        """노드에서 벗어나 서 있는(허가받은 구간을 주행 중이 아닌) 로봇인지.

        주행 중인 로봇(다음 구간 허가를 받고 아직 도착 보고 전)은 지나는
        두 노드의 락으로 덮이므로 제외함. 그래야 노드를 떠나는 정상 통과를
        막지 않음. 노드 위 흔들림은 여기서 거르지 않고 _pos_blocker·_table 이
        pos_block_dist(12 cm)로 거름(W1-B1 처럼 15.7 cm 떨어진 노드가 위치 추정
        흔들림만으로 잠기지 않게).

        Args:
            o: 로봇.

        Returns:
            보고 위치를 점유 판단에 써야 하면 True.
        """
        if o.still_pos is None:
            return False                                # 아직 위치 보고 없음
        if o.route and o.granted > o.idx >= 0:
            return False                                # 허가받은 구간 주행 중
        # [수정 2026-11-20] T-52: 6 cm(off_node_dist) 문턱을 없앰. 서 있는
        # 로봇은 모두 보고 위치로 봄. 노드 위 흔들림은 pos_block_dist 가
        # 거름(실기기 09: W1 에서 5.9 cm 벗어난 로봇 옆 B1 이 열려 있었음)
        return True

    # [수정 2026-11-20] T-48: 신규
    def _pos_blocker(self, node: str, rid: str) -> str | None:
        """보고 위치로 노드를 막는 로봇(노드에서 벗어나 서 있는 로봇).

        노드에서 벗어나 서 있는 다른 로봇의 보고 위치가 node 에서
        pos_block_dist(기본 0.12 m) 안이면 그 로봇.

        끊긴 로봇도 마지막 보고 위치로 봄(락과 같이, 어디 있는지 모르면
        움직이지 않았다고 봄).

        Args:
            node: 들어가려는 노드.
            rid: 들어가려는 로봇.

        Returns:
            막는 로봇 이름, 없으면 None.
        """
        xy = self.graph.nodes[node]
        for o in sorted(self.robots.values(), key=lambda b: b.id):
            # [수정 2026-11-20] T-52: SAFE_DIST 대신 pos_block_dist(12 cm)
            if o.id != rid and self._stray(o) \
                    and math.dist(xy, (o.x, o.y)) < self.pos_block_dist:
                return o.id
        return None

    def _resolve_stall(self, r, owner):
        """정체 처리: owner 가 다음 노드를 막아 오래 기다린 로봇 r.

        상대가 나에게 양보 중이면 기다리고, 서로 막혔으면 우선순위가 높은
        쪽이 조금 더 기다린다. 나머지는 다시 계획하고, 그래도 막히면
        (서로 막힘이거나 상대가 못 움직이면) 물러선다.
        """
        self.m['stalls'] += 1
        r.last_replan = self.now
        o = self.robots[owner]
        # [수정 2026-11-17] T-24: 상대가 이미 나에게 양보해 물러나는 중이면
        # 기다림. 전에는 나도 물러나 둘이 서로 30초씩 기다렸음
        # [수정 2026-11-17] A3: 단, 그 상대가 끊겼으면 기다리지 않음
        # [수정 2026-12-05] 작업 지시 28 10.5 A-11 (가): 다시 시작할 목적지
        # (pending_goal)가 있는, 실제로 물러나는 중인 상대만 기다림
        if o.yield_to == r.id and o.route and o.pending_goal is not None \
                and not o.estop and o.online:
            return
        # 서로 막힘: 상대가 나를 기다리거나, 다시 시도를 기다리거나,
        # 상대의 다음 노드를 내가 막음
        mutual = o.blocked_by == r.id or o.pending_goal is not None or \
            (o.route and 0 <= o.idx and o.idx + 1 < len(o.route) and self._blocker(o.route[o.idx + 1].node, o.id) == r.id)
        # in a mutual block the lower-priority robot yields first; the other one waits one more round
        # [수정 2026-11-17] A3: 끊긴 상대는 비상 정지된 로봇처럼 비켜 주지
        # 못하는 것으로 봄
        stuck = o.estop or not o.online
        if mutual and not stuck and self._rank(r) > self._rank(o) and \
                self.now - r.wait_since < 2.5 * self.stall_timeout:
            return
        # [수정 2026-12-15] 작업 지시 58: 다른 로봇이 잡은 노드를 빼고 다시
        # 계획하던 분기 삭제(조율하지 않는 플래너 전용이었음, T-123)
        self.m['replans'] += 1
        ok = self._start_move(r, r.goal, r.mode, replan=True)
        # 새 계획의 첫 구간이 비어 있으면 끝
        if ok and r.route and len(r.route) > 1 and self._blocker(r.route[1].node, r.id) is None:
            return
        if mutual or stuck:
            self._retreat(r, o)

    def _yield_done(self, r):
        """After stepping aside for robot `o`, stay out of the way until `o` has passed the node we vacated (or finished,
        or the wait ran out: 30 s, or YIELD_BACK_WAIT (60 s) when we went back
        the way we came). Resuming earlier puts us straight back in its way and
        the two keep swapping places.
        """
        if not r.yield_to:
            return True
        # [수정 2026-12-17] 작업 지시 72(T-135): 상대가 지나갔는지 보는 부분을
        # _yield_passed 로 나눔(_stands_aside 도 씀). 판단은 같음
        passed = self._yield_passed(r)
        if self.graph.map_id and r.task is None \
                and not passed and self.now > r.yield_until:
            self.io.log('YIELD_STAY', robot_id=r.id,
                        zone_id=r.yield_from,
                        reason=f'timeout wait_for={r.yield_to}')
            r.pending_goal = None
            r.yield_to = r.yield_from = ''
            return False
        if passed or self.now > r.yield_until:
            r.yield_to = r.yield_from = ''
            return True
        return False

    def _yield_passed(self, r: Robot) -> bool:
        """로봇 r 이 비켜 준 상대가 비운 노드를 지나갔는지(상태는 안 바꿈)."""
        o = self.robots.get(r.yield_to)
        region = {r.yield_from} | self.graph.conflict.get(r.yield_from, set())
        ahead = {st.node for st in o.route[max(o.idx, 0):]} if o and o.route else set()
        passed = o is None or o.estop or (not o.route and not o.pending_goal) or \
            (o.route is not None and o.node not in region and o.heading not in region and not (ahead & region))
        # [수정 2026-11-17] T-26: 원래 노드로 돌아가려는 로봇(실측 지도, 임무
        # 없음)은 상대의 남은 길이 그 노드를 지나면 아직 지나간 것이 아님
        # (상대가 잠시 물러선 경우 포함). 기다리다 시간이 지나면 돌아가지
        # 않고 비킨 자리에 남음. 임무 중인 로봇 앞으로 되돌아가지 않기 위함
        if self.graph.map_id and r.task is None:
            if passed and o is not None and o.task and not o.estop:
                dest = o.pending_goal[0] if o.pending_goal else (
                    o.route[-1].node if o.route else '')
                if dest and set(self._shortest_path(
                        o.heading or o.node,
                        self.graph.resolve(dest))) & region:
                    passed = False
        return passed

    def _rank(self, r):
        """정체 판단의 우선순위(임무 우선순위 + 화물, 같으면 로봇 번호 작은 쪽).

        로봇 번호는 id 끝의 숫자 전체(pinky11 → 11). 숫자가 없으면 0.
        """
        p = r.task.priority if r.task else 0
        # [수정 2026-12-05] 작업 지시 29 Q-3: 끝 한 자리만 보던 것(pinky1 =
        # pinky11)을 끝 숫자 전체로
        return (p + (1 if r.task and r.task.carrying else 0),
                -robot_number(r.id))

    def _retreat(self, r, o, goal=None, mode=None, strict=False, clear=(), stay=False, back=False):
        """Step aside so the other robot(s) can pass, then continue to the goal. Searches the free nodes around us and
        prefers a lay-by (비켜 서는 곳), then any node that is not on another robot's route.
        stay: an idle robot makes way (it has no goal of its own). back: with stay, it drives back to the node
        it vacated once the other robot has passed, instead of staying on the side spot.
        o: 비켜 줄 상대(None 이면 계획 실패로 물러남). strict: 상대의 길을
        실제로 비우는 자리만 고름. clear: 더 피할 노드. 자리를 찾아 YIELD
        경로를 보냈으면 True.
        """
        # keep clear of the others' remaining routes AND of every node too close to them: a side spot next to the
        # aisle node the other robot needs (closer than SAFE_DIST) still blocks it, and the two would swap forever
        avoid = set()
        for x in self.robots.values():
            if x.id != r.id and x.route:
                for st in x.route[max(x.idx, 0):]:
                    avoid.add(st.node)
                    avoid |= self.graph.conflict[st.node]
        # nodes the other robot is about to plan through
        avoid |= set(clear)
        # [수정 2026-12-17] 작업 지시 72: 조리대 대기 자리·안쪽으로는 안 비킴
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역으로도 안 비킴
        closed_q = self.cq.closed(r, '') | self.inc.zone
        prev, order = {r.node: None}, [r.node]
        for u in order:                                   # BFS over nodes we could enter right now
            for n, _ in self.graph.adj[u]:
                if n not in prev and n not in closed_q \
                        and self._blocker(n, r.id) is None:
                    prev[n] = u
                    order.append(n)
        cands = order[1:]
        if strict:
            # By choice: only a spot that really clears the other's way, and from which our own goal can still be
            # reached once the other robot stands on ITS goal (a dead-end spur behind that goal would trap us).
            closed = self._stay_region(o) if o is not None and not stay else set()
            cands = [n for n in cands if n not in avoid and n not in closed
                     and (stay or self._reachable(n, self.graph.resolve(goal or r.goal), closed))]
            if not cands:
                return False
        if not cands:
            r.wait_since = self.now
            return False

        # 지금 노드에서 n 까지 몇 단계인지(탐색 트리 prev 를 거슬러 셈)
        def depth(n):
            d = 0
            while prev[n] is not None:
                n, d = prev[n], d + 1
            return d
        # The aisles are one robot wide, so the robot backs out of the way instead of turning round: prefer spots whose
        # first step lies behind it (away from the robot it yields to), then the nearest, counting a lay-by / standby spot as two nodes closer.
        pull_in = self.graph.bay_nodes | set(self.graph.standby_nodes)
        hx, hy = math.cos(r.yaw), math.sin(r.yaw)
        if o is not None:                                 # facing unknown / sideways: "behind" = away from the other robot
            ox, oy = o.x - r.x, o.y - r.y
            if ox * hx + oy * hy <= 0.0 and math.hypot(ox, oy) > 1e-6:
                d = math.hypot(ox, oy)
                hx, hy = ox / d, oy / d
        x0, y0 = self.graph.nodes[r.node]

        # n 으로 가는 첫 단계 노드가 로봇 뒤쪽(hx, hy 반대편)에 있는지
        def behind(n):
            first = n
            while prev[first] is not None and prev[first] != r.node:
                first = prev[first]
            fx, fy = self.graph.nodes[first]
            return (fx - x0) * hx + (fy - y0) * hy < 0.0
        # a lay-by / standby spot is worth two extra nodes of backing up, no more: long reverse runs block the aisle
        if strict:      # by choice: the nearest spot that clears the way (a side spot counts one node closer)
            cands.sort(key=lambda n: (depth(n) + (0 if n in pull_in else 1), not behind(n), depth(n)))
        else:
            cands.sort(key=lambda n: (n in avoid, not behind(n), depth(n) + (0 if n in pull_in else 2), depth(n)))
        side = cands[0]  # 고른 비켜 설 자리
        path = [side]
        while prev[path[-1]] is not None:
            path.append(prev[path[-1]])
        path.reverse()
        # 지금 경로를 취소하고 비켜 설 자리까지의 YIELD 경로를 보냄
        goal, mode = goal or r.goal, mode or r.mode
        if r.route:
            self.io.cancel_route(r.id)
        self.m['retreats'] += 1
        r.plan_version += 1
        # [수정 2026-12-15] 작업 지시 58: 시각 없는(0.0) 물러나기 경로 삭제.
        # 모든 플래너가 시각을 계획함
        t, steps = self.now, []
        for a, b in zip(path, path[1:] + [None]):
            # [수정 2026-11-18] W6: 물러나는 구간에도 구간 지연 포함
            dt = (self.plan_overhead + self.graph.dist(a, b) / self.speed
                  if b else 4.0)
            steps.append(Step(a, t, t))
            t += dt
        steps[-1].depart = t
        r.route, r.idx, r.granted = steps, 0, 0
        r.wait_since, r.blocked_by = None, ''
        # [수정 2026-11-17] T-26: 비켜 준 유휴 로봇이 원래 노드로 돌아감.
        # 임무 중 양보와 같은 방식(pending_goal, 상대가 지나갈 때까지 대기)
        # [수정 2026-12-01] T-69: 실측 지도에서 홈이 쉬는 자리인 유휴 로봇은
        # 상대가 지나간 뒤 비운 노드가 아니라 홈으로 감(관리자가 세운 로봇은
        # 예전처럼 back 이면 비운 노드로, 아니면 비킨 자리에 남음)
        home_after = bool(stay and o is not None and self.graph.map_id
                          and r.rest_home and r.task is None)
        back_to = r.home if home_after else path[0]
        if stay and (back or home_after) and o is not None:
            r.pending_goal = (back_to, 'NORMAL',
                              t + self.rng.uniform(0.0, 3.0))
            r.returning, r.mode = home_after, 'YIELD'
            if home_after:
                r.park = r.home
            r.yield_to, r.yield_from = o.id, path[0]
            r.yield_until = t + YIELD_BACK_WAIT
            r.yield_note = o.id
        elif stay:                                        # idle robot making way: the side spot is where it stays
            r.pending_goal, r.returning, r.mode = None, False, 'YIELD'
            r.yield_to = r.yield_from = ''
            r.yield_note = o.id if o else ''
        else:
            r.pending_goal = (goal, mode, t + self.rng.uniform(0.0, 3.0))
            r.yield_to, r.yield_from, r.yield_until = (o.id if o else ''), r.node, t + 30.0
        r.goal = side
        self.io.send_route(r.id, r.task.id if r.task else 'RETURN', r.plan_version, 'YIELD', 0, r.route)
        self.io.log('RETREAT', robot_id=r.id, zone_id=side, plan_version=r.plan_version,
                    reason=f'yield_to={o.id if o else "plan"}'
                    + (' idle_makes_way' if stay
                       else ' by_choice' if strict else '')
                    + (f' back_to={back_to}'
                       if stay and (back or home_after) and o is not None
                       else ''))
        return True

    # ------------------------------------------------------------------ inputs from robots
    def on_robot_status(self, rid, x, y, yaw, battery, charging, state, error=''):
        """로봇의 상태 보고(/fleet/robot_status, 10 Hz)를 반영한다.

        Args:
            rid: 로봇 id.
            x: 보고 위치 x(m, 지도 좌표).
            y: 보고 위치 y(m).
            yaw: 방향(rad).
            battery: 배터리(0~100 으로 다룸).
            charging: 충전 중.
            state: RobotStatus.state(IDLE, MOVING, LOCALIZING 등).
            error: device_state.ERROR 이름('' 또는 NO_ERROR = 없음).
        """
        r = self.robots.get(rid)
        if not r:
            return
        # [수정 2026-11-20] T-49: 로봇이 아직 위치를 모름(자동 위치 추정 중
        # 또는 실패). 상태·오류만 기록하고 위치는 쓰지 않음. last_status 를
        # 갱신하지 않아 이미 온라인이던 로봇은 상태 보고 시간 초과(tick 의
        # 1초) 뒤 오프라인이 되고 새 배정·허가가 없음. 전에 잡은 락(held)은
        # 남고, 전에 위치 보고가 있었으면(still_pos) _stray·_pos_blocker 가
        # 마지막 위치로 계속 막음(실제 운용에서의 영향은 확인 필요).
        # 위치가 잡히면 보통 보고가 옴
        if state in UNLOCALIZED:
            r.localizing = state
            r.error = '' if error == 'NO_ERROR' else error
            return
        r.localizing = ''
        # [수정 2026-11-17] G2: 'NO_ERROR' 도 오류 없음으로 봄
        r.last_status = self.now
        r.error = '' if error == 'NO_ERROR' else error
        # [수정 2026-11-17] A3: 다시 연결됨
        if not r.online and r.offline_since is not None:
            self.io.log('ROBOT_ONLINE', robot_id=rid, result='OK',
                        reason=f'offline={self.now - r.offline_since:.1f}s')
        r.offline_since = None
        # [수정 2026-11-17] auto_home: 3 cm 넘게 움직였거나 방금 연결됐으면
        # "서 있는 시간"을 다시 셈
        if not r.online or r.still_pos is None \
                or math.dist((x, y), r.still_pos) > 0.03:
            r.still_pos, r.still_since = (x, y), self.now
        if r.online:
            r.dist += math.hypot(x - r.x, y - r.y)
        # [수정 2026-12-11] 작업 지시 47 B(T-108): 배터리는 판단값으로
        was_charging = r.charging
        r.x, r.y, r.yaw = x, y, yaw
        # [수정 2026-12-14] 작업 지시 52(T-120): 로봇 보고 충전은
        # charge_reported 에, r.charging 은 _battery_in 이 보고·판단을 합침.
        # 로봇이 충전 끝을 알리면 다음 원값은 뜀이어도 바로 받아들임
        if r.charge_reported and not charging:
            r.batt_acc, r.batt_pend = None, None
        # [수정 2026-12-17] 작업 지시 82(T-140): 충돌로 스스로 선 상태는 뒤에
        # 값이 붙음(COLLISION:번호:...). 이름만 기억하고 사고로 등록함
        r.charge_reported, r.online = charging, True
        r.reported_state = state.partition(':')[0]
        if r.reported_state in ('COLLISION', 'COLLISION_CHECK'):
            self.inc.on_collision(r, state)
        # [수정 2026-12-17] 작업 지시 76(T-137): 앞이 막혀 선 시간
        if state != 'FRONT_BLOCKED':
            r.front_since, r.front_alarmed = None, False
        elif r.front_since is None:
            r.front_since = self.now
        self._battery_in(r, battery, was_charging)
        # [수정 2026-11-27] T-67: 보고마다 배터리 낮음 상태 갱신
        self._battery_low(r)
        # 실측 지도의 한가한 로봇: 보고 위치에서 가장 가까운 노드가 비었으면
        # 그 노드에 서 있다고 보고 락을 잡음
        if self.graph.map_id and state == 'IDLE' and not (r.route or r.pending_goal or r.task):
            vertex = self.graph.nearest_node(x, y)
            if self.locks.get(vertex) in (None, rid):
                self._claim_vertex(r, vertex)

    def _claim_vertex(self, robot, node):
        """로봇의 락을 모두 풀고 node 하나만 잡는다(그 노드에 서 있다고 봄)."""
        for previous in robot.held:
            if self.locks.get(previous) == robot.id:
                del self.locks[previous]
        robot.node, robot.held = node, {node}
        self.locks[node] = robot.id

    def on_route_progress(self, rid, plan_version, reached):
        """로봇이 경로의 reached 번째 노드에 도착했다는 피드백을 반영한다."""
        r = self.robots.get(rid)
        if not r or not r.route or plan_version != r.plan_version or reached <= r.idx:
            return
        reached = min(reached, len(r.route) - 1)
        if reached > 0:
            r.fail_count = 0                                  # a segment was driven: earlier failures are history
            # [수정 2026-12-11] 작업 지시 48 A(T-111): 나아갔으면 정지 결과
            # 묶음과 알람 표시를 지움
            r.estop_stale, r.estop_stuck = None, False
            r.dock_fault = ''  # [수정 2026-12-17] T-133
        r.idx = reached
        r.node = r.route[reached].node
        r.heading = ''
        # 지나온 노드의 락을 풂
        for n in list(r.held):
            if n != r.node:
                r.held.discard(n)
                # [수정 2026-12-21] 작업 지시 93: 입구에서 도는 동안 함께 잡은
                # 자리(지나온 C3)는 놓지 않음
                if self.locks.get(n) == r.id \
                        and n not in self.greet.side_nodes(r.id) \
                        and n not in self.clear.nodes(r.id):
                    del self.locks[n]
                self.io.log('ZONE_EXIT', robot_id=r.id, zone_id=n, plan_version=r.plan_version)
        r.held.add(r.node)
        self.locks[r.node] = r.id
        self.io.log('ZONE_ENTER', robot_id=r.id, zone_id=r.node, plan_version=r.plan_version)
        # [수정 2026-11-18] W2: 음식을 실은 서빙 임무가 테이블행 경로에서 한
        # 구간을 실제로 나아가면 SERVING(v4: 테이블 이동 시작). 비켜서기 중은 제외
        t = r.task
        if (t and t.type == 'SERVE' and t.carrying and not t.serving_sent
                and t.state == 'IN_PROGRESS' and not r.pending_goal):
            t.serving_sent = True
            self._event(t, 'SERVING')
            # [수정 2026-12-23] 작업 지시 99: 함께 실은 접시도 테이블 이동 시작
            for x in r.riders:
                if x.carrying and not x.serving_sent \
                        and x.state == 'IN_PROGRESS':
                    x.serving_sent = True
                    self._event(x, 'SERVING')
        last = reached == len(r.route) - 1
        self.clear.reached(r)  # [수정 2026-12-21] 작업 지시 94
        if last:
            self._arrived(r)

    def on_route_result(self, rid, plan_version, success, reason, reached):
        """로봇의 경로 결과(NavigateRoute 결과)를 반영한다.

        정해진 실패(NAV2_FAILED 등)는 route_retries 번까지 노드로 돌아가 다시
        계획하고, 그 밖의 실패는 임무를 보류(SUSPENDED)한다.

        Args:
            rid: 로봇 id.
            plan_version: 결과가 속한 경로 번호(옛 번호는 무시).
            success: 성공 여부.
            reason: 실패 이유(NAV2_FAILED, NO_PROGRESS, PREEMPTED 등).
            reached: 마지막으로 도착한 경로 칸(쓰지 않음. R16-02 미해결:
                진행 피드백이 유실되면 실제보다 뒤인 채로 재계획).
        """
        r = self.robots.get(rid)
        if not r or plan_version != r.plan_version:
            return                                            # late result of an old plan: ignore
        # [수정 2026-12-21] 작업 지시 93: 입구 회전의 결과는 따로 다룸
        if self.greet.result(r, plan_version, success, reason):
            return
        if success:
            # [수정 2026-12-11] 작업 지시 48 A(T-111)
            r.estop_stale = None
            if r.route:
                self.on_route_progress(rid, plan_version, len(r.route) - 1)
            return
        if reason in ('PREEMPTED', 'CANCELED'):  # 관제가 취소·선점
            return
        r.route = None
        if r.estop:
            return                                            # stopped by the operator: the task is already suspended
        # [수정 2026-12-11] 작업 지시 48 A(R05-08, T-111): E_STOP 결과가 같은
        # 목적지로 ESTOP_STUCK_SEC 넘게 이어지면 정지가 풀리지 않은 것으로
        # 보고 ESTOP_STUCK 실패로 처리(아래 일반 실패 길: 다시 계획하지 않고
        # 임무 보류, 임무 없는 복귀는 포기). 알람은 한 번
        if reason == 'E_STOP':
            goal = r.pending_goal[0] if r.pending_goal else r.goal
            if r.estop_stale is None or r.estop_stale[0] != goal:
                r.estop_stale = [goal, self.now]
            waited = self.now - r.estop_stale[1]
            if waited > ESTOP_STUCK_SEC:
                r.estop_stale, r.estop_stuck = None, True
                reason = 'ESTOP_STUCK'
                self.io.log('ALERT', robot_id=r.id,
                            task_id=r.task.id if r.task else '',
                            zone_id=goal, result='ADMIN_NOTIFIED',
                            reason=f'ESTOP_STUCK goal={goal} '
                                   f'for={waited:.0f}s')
        else:
            r.estop_stale = None
        # [수정 2026-12-05] 작업 지시 28 7번(A-12): 정지가 풀린 로봇의 E_STOP
        # 결과는 해제 직후 로봇이 아직 옛 생존 신호(정지 목록, 0.2 s 주기)로
        # 판단해 새 경로를 돌려준 것. 재시도 횟수(fail_count)를 쓰지 않고
        # 잠시 뒤 같은 목적지로 다시 계획(전에는 NAV2_FAILED 와 같은 횟수를 씀)
        if reason == 'E_STOP':
            goal, mode = (r.pending_goal[0], r.pending_goal[1]) \
                if r.pending_goal else (r.goal, r.mode)
            r.pending_goal = (goal, mode, self.now + ESTOP_STALE_RETRY_SEC)
            self.io.log('ROUTE_RETRY', robot_id=r.id,
                        task_id=r.task.id if r.task else '', zone_id=goal,
                        plan_version=plan_version,
                        reason='E_STOP stale (released), not counted')
            return
        # [수정 2026-12-05] 작업 지시 28 10.2 5번: DOCK_BLOCKED(도크 앞에서
        # 라이다로 섬)도 재시도 뒤 보류. E_STOP 은 위에서 따로 처리(7번)
        # [수정 2026-12-05] 작업 지시 30 R05-01: DOCK_NO_ENTRY(로봇이 도크
        # 한 노드 경로를 거절)도 같음. 도크로 들어가던 로봇의 다음 경로는
        # _start_move 가 도크 앞 노드에서 시작하게 함(_leave_dock_approach)
        # [수정 2026-12-14] 작업 지시 53(T-121): NAV2_FAILED 는 막힌 길 처리
        # (10 초 기다림 → 우회 → 알람 → 20 초마다 재시도)로. fail_count 를
        # 쓰지 않음. 전에는 노드 도착 때 fail_count 가 0 이 되어 두 길이 막히면
        # A·B 우회를 끝없이 반복했음(2026-12-14 실기기 M0027)
        if reason == 'NAV2_FAILED':
            self._block_nav2(r, plan_version)
            return
        if reason in ('REJECTED', 'FMS_RESTART',
                      'DOCK_BLOCKED', 'DOCK_NO_ENTRY') \
                and r.fail_count < self.route_retries:
            # Exception handling: the robot stands somewhere between two nodes. Take it back onto the roadmap (the
            # node behind it first) and plan again, round the node it could not reach while there is another way.
            r.fail_count += 1
            self.m['route_retries'] += 1
            goal, mode = (r.pending_goal[0], r.pending_goal[1]) if r.pending_goal else (r.goal, r.mode)
            failed = r.heading if r.heading != r.node else ''
            if reason == 'NAV2_FAILED' and failed:
                r.avoid_node, r.avoid_until = failed, self.now + 60.0
                self._rejoin(r, avoid={failed})
            r.pending_goal = (goal, mode, self.now + 1.5)
            self.io.log('ROUTE_RETRY', robot_id=r.id, task_id=r.task.id if r.task else '', zone_id=goal,
                        plan_version=plan_version, reason=f'{reason} try={r.fail_count}/{self.route_retries}')
            return
        r.pending_goal = None
        # [수정 2026-12-05] T-100: 허가만 받고 출발 노드를 떠나지 않은
        # 실패(보고 위치가 출발 노드에서 off_node_dist 안)면 heading 을 지우고
        # 허가한 노드의 락을 풂. 전에는 heading 이 남아 취소·재시도 뒤 다음
        # 경로가 그 노드에서 시작했고, 로봇은 첫 노드까지 허가 없이 가서
        # 홈을 나갔다 돌아왔음(B-13). 구간 중간이면 heading 그대로
        # [수정 2026-12-05] T-101: 판정을 _settle_on_node 로 모음(위치 보고가
        # 오래됐으면 판정하지 않고, 몸이 걸친 노드의 락은 남김)
        self._settle_on_node(r, reason)
        # [수정 2026-11-20] T-44: 다시 시도하지 않는 경로 실패를 기록(임무가
        # 없는 이동도 로그에 남게). NO_PROGRESS(로봇의 무진행 감시) 등은
        # 아래에서 임무를 보류(SUSPENDED)하고, 보류는 관리자 알람이 됨
        self.io.log('ROUTE_FAIL', robot_id=r.id,
                    task_id=r.task.id if r.task else '', zone_id=r.goal,
                    plan_version=plan_version, result='FAIL', reason=reason)
        # [수정 2026-12-17] T-133: 앞 노드에 선 로봇이 통로를 막으므로
        # 관리자에게 이유를 알림(이력 1회, 알람 목록은 _note_faults)
        if reason in DOCK_FAULTS:
            if r.dock_fault != reason:
                self.io.log('ALERT', robot_id=r.id,
                            task_id=r.task.id if r.task else '',
                            zone_id=r.node, result='ADMIN_NOTIFIED',
                            reason=f'{reason} at={r.node} goal={r.goal}')
            r.dock_fault = reason
        if r.task and r.task.state == 'IN_PROGRESS':
            self._suspend(r.task, reason)
        # [수정 2026-12-01] T-69 보완: 임무 없는 홈 복귀가 실패로 끝나면 복귀
        # 중을 풀고 알람(전에는 returning 이 남아 '복귀 중'으로 그 자리에 섬)
        elif (self.graph.map_id and r.task is None and r.returning
              and r.park == r.home):
            self._home_give_up(r, f'route={reason}')

    # [수정 2026-12-14] 작업 지시 53(T-121): 신규
    def _block_nav2(self, r: Robot, plan_version: int) -> None:
        """NAV2_FAILED 막힌 길 처리: 기다림 → 같은 길 → 우회 → 알람.

        막힌 노드(heading)의 첫 실패면 돌아온 자리에서 block_wait 초 기다린
        뒤 같은 길로 다시 간다(BLOCK_WAIT). 같은 노드에서 또 실패하면 그
        노드를 60 초 피해 우회한다(우회 1회, ROUTE_RETRY detour=n/max).
        우회를 block_detour_max 번 쓴 뒤 또 막히면 다시 계획하지 않고 서서
        PATH_BLOCKED 알람(이력 1회)을 내고 block_retry_sec 뒤 처음부터 다시
        시도한다. 횟수는 (임무, 목적지) 단위로 누적되고 노드를 지나가도
        지우지 않는다. 임무는 보류하지 않는다(IN_PROGRESS).

        Args:
            r: 로봇.
            plan_version: 실패한 경로 번호(기록용).
        """
        goal, mode = (r.pending_goal[0], r.pending_goal[1]) \
            if r.pending_goal else (r.goal, r.mode)
        key = (r.task.id if r.task else '', goal)
        if r.blk_key != key:
            r.blk_key, r.blk_seg, r.blk_detours = key, '', 0
            r.blk_retry_at = 0.0
        self.m['route_retries'] += 1
        failed = r.heading if r.heading != r.node else ''
        seg = failed or r.node
        tid = r.task.id if r.task else ''
        count = f'detour={r.blk_detours}/{self.block_detour_max}'
        if r.blk_seg != seg:  # 이 노드에서 처음 막힘: 기다렸다 같은 길로
            r.blk_seg = seg
            r.blk_hold_until = self.now + self.block_wait
            r.pending_goal = (goal, mode, r.blk_hold_until)
            self.io.log('BLOCK_WAIT', robot_id=r.id, task_id=tid,
                        zone_id=goal, plan_version=plan_version,
                        reason=f'NAV2_FAILED at={seg} '
                               f'wait={self.block_wait:g}s {count}')
            return
        if r.blk_detours < self.block_detour_max:  # 또 막힘: 우회
            r.blk_detours += 1
            if failed:
                r.avoid_node, r.avoid_until = failed, self.now + 60.0
                self._rejoin(r, avoid={failed})
            r.pending_goal = (goal, mode, self.now + 1.5)
            self.io.log('ROUTE_RETRY', robot_id=r.id, task_id=tid,
                        zone_id=goal, plan_version=plan_version,
                        reason=f'NAV2_FAILED at={seg} detour='
                               f'{r.blk_detours}/{self.block_detour_max}')
            return
        # 우회 한도를 넘음: 서서 알람, block_retry_sec 뒤 처음부터
        if r.blk_alarm_since is None:
            r.blk_alarm_since = self.now
            self.io.log('ALERT', robot_id=r.id, task_id=tid, zone_id=goal,
                        result='ADMIN_NOTIFIED',
                        reason=f'PATH_BLOCKED at={seg} {count}')
        r.blk_retry_at = self.now + self.block_retry_sec
        r.blk_hold_until = r.blk_retry_at
        r.pending_goal = (goal, mode, r.blk_retry_at)
        self.io.log('PATH_BLOCKED', robot_id=r.id, task_id=tid, zone_id=goal,
                    plan_version=plan_version,
                    reason=f'at={seg} {count} retry_in='
                           f'{self.block_retry_sec:g}s for='
                           f'{self.now - r.blk_alarm_since:.0f}s')

    # [수정 2026-12-14] 작업 지시 53(T-121): 신규
    def _block_restart(self, r: Robot, why: str) -> None:
        """알람 뒤 재시도: 우회 횟수를 비우고 처음부터(알람은 유지).

        Args:
            r: 로봇.
            why: 기록용(auto = block_retry_sec 경과, admin = RETRY_TASK).
        """
        self.io.log('BLOCK_RETRY', robot_id=r.id,
                    task_id=r.task.id if r.task else '',
                    zone_id=r.blk_key[1] if r.blk_key else '', reason=why)
        r.blk_seg, r.blk_detours, r.blk_retry_at = '', 0, 0.0

    # [수정 2026-12-14] 작업 지시 53(T-121): 신규
    def _block_clear(self, r: Robot, why: str) -> None:
        """막힌 길 횟수와 알람을 지운다(도착·취소·재할당).

        Args:
            r: 로봇.
            why: 기록용.
        """
        if r.blk_key is None and r.blk_alarm_since is None:
            return
        if r.blk_alarm_since is not None:
            self.io.log('BLOCK_CLEAR', robot_id=r.id,
                        zone_id=r.blk_key[1] if r.blk_key else '',
                        reason=f'{why} after='
                               f'{self.now - r.blk_alarm_since:.0f}s')
        r.blk_key, r.blk_seg, r.blk_detours = None, '', 0
        r.blk_hold_until, r.blk_retry_at = 0.0, 0.0
        r.blk_alarm_since = None

    def _arrived(self, r):
        """경로 끝 도착: 비켜 서기면 대기, 복귀면 끝, 임무면 다음 단계."""
        r.route, r.yield_note = None, ''
        if r.pending_goal:                                    # we only stepped aside; continue later
            return
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역이 풀리기를 기다림
        if r.zone_wait:
            return
        # [수정 2026-12-14] 작업 지시 53(T-121): 목적지 도착이면 막힌 길
        # 횟수·알람을 지움
        self._block_clear(r, 'arrived')
        if r.returning:
            r.returning = False
            self.io.log('HOME', robot_id=r.id, zone_id=r.node)
            return
        if r.task and r.task.state == 'IN_PROGRESS':
            ph = r.task.phases[r.task.pi]
            if ph[0] == 'move' and self.graph.resolve(ph[1]) == r.node:
                r.task.pi += 1
            self._run_phase(r)

    def on_arm_result(self, arm_id, task_id, success, reason=''):
        """팔 작업 결과(ArmJob 결과)를 반영한다.

        Args:
            arm_id: 서빙 팔이면 로봇 id, 조리 팔이면 cook_arm_a/b, 양팔 셀
                작업이면 cook_cell.
            task_id: 작업의 임무 id.
            success: 성공 여부.
            reason: 실패 이유(ARM_OFFLINE, REJECTED 등).
        """
        # [수정 2026-12-05] 작업 지시 35 C: 조리 팔 복귀 결과
        if str(task_id).startswith(RECOVER_TASK):
            self._recover_result(arm_id, task_id, success, reason)
            return
        if arm_id in self.robots:
            r = self.robots[arm_id]
            self.io.log('ARM_DONE', task_id=task_id, robot_id=arm_id, zone_id=r.node, result='OK' if success else 'FAIL',
                        reason=reason)
            # [수정 2026-12-11] 작업 지시 48 B(R05-07, T-112): 정지로 취소한
            # 작업의 결과는 팔을 놓는 신호로만 씀(재개한 임무를 덮지 않음).
            # 정지 중 성공했으면 그 팔 단계는 끝난 것으로 넘김
            if r.arm_stop_at >= 0:
                t = r.task
                if (success and t and t.id == task_id
                        and t.state == 'SUSPENDED'
                        and t.phases[t.pi][0] == 'arm'):
                    t.pi += 1
                self._arm_stop_done(
                    r, f'{"OK" if success else reason or "FAIL"}')
                return
            r.arm_busy = ''
            t = r.task
            if not t or t.id != task_id or t.state != 'IN_PROGRESS':
                # [수정 2026-12-23] 작업 지시 99: 놓은(취소한) 임무의 팔 작업이
                # 끝나면 함께 실은 다음 접시를 이어 감
                if r.bundle_kick:
                    r.bundle_kick = False
                    if t and t.state == 'IN_PROGRESS' and not r.estop:
                        self._run_phase(r)
                return
            if not success:
                self._suspend(t, reason or 'ARM_FAIL')
                return
            t.pi += 1
            self._run_phase(r)
            return
        for j in self.cook_jobs:                              # cooking arms
            if j.task.id == task_id and j.busy:
                j.busy = False
                # [수정 2026-12-23] 마스터 큐에서 기다리다 끝남: 접시를 놓은 적이 없어 받는 곳 칸을 돌려줌
                if reason in COOK_NOT_STARTED:
                    j.placed = False
                # [수정 2026-12-01] 작업 지시 24 F1: 취소한 COOK 의 결과는
                # 팔을 놓는 신호로만 씀(SUSPENDED 로 덮지 않음)
                if j.task.state == 'CANCELED':
                    continue
                # [수정 2026-12-05] 작업 지시 28 6번: 전체 비상 정지로 보류하며
                # 취소한 작업의 결과는 팔을 놓는 신호로만(같은 공정을 재개 때
                # 다시 보냄, 보류 사유 E_STOP 유지)
                if j.task.state == 'SUSPENDED' and j.task.reason == 'E_STOP':
                    # [수정 2026-12-05] 작업 지시 32 R05-06: 정지 중 도착한
                    # 성공은 공정 번호에 반영(보류는 유지, RETRY_TASK 는 다음
                    # 공정부터). 전에는 버려 끝난 공정을 다시 보냈음
                    self.io.log('COOK_STOP_RESULT', task_id=j.task.id,
                                order_id=j.task.order_id, robot_id=arm_id,
                                result='OK' if success else 'FAIL',
                                reason=f'{j.label} {reason}'.strip())
                    if success:
                        j.pc += 1
                    continue
                if not success:
                    j.task.state, j.task.reason = 'SUSPENDED', reason or 'ARM_FAIL'
                    self._event(j.task, 'SUSPENDED', j.task.reason)
                else:
                    j.pc += 1

    # [수정 2026-11-17] 신규 (UR-17, 19): 팔의 상태·오류 보고 수신
    def on_arm_status(self, arm_id: str, state: str, job: str = '',
                      task_id: str = '', error: str = '') -> None:
        """팔 한 대가 보고한 상태를 저장한다 (/fleet/arm_status).

        Args:
            arm_id: 조리 팔 id(cook_arm_a, cook_arm_b) 또는 서빙 팔이 붙은
                로봇 id.
            state: device_state.STATE 이름.
            job: 수행 중인 팔 작업 이름 ('' = 없음).
            task_id: 그 작업의 임무 id.
            error: device_state.ERROR 이름 ('' = 이상 없음).
        """
        if error and error not in device_state.ERROR:
            error = 'UNCLASSIFIED_ERROR'
        if error == 'NO_ERROR':
            error = ''
        # [수정 2026-12-21] 작업 지시 95(T-154): 서빙 팔 OFFLINE → 대기
        if self.serving_arm_always_online and arm_id in self.robots:
            self._note_arm_link(arm_id, state == 'OFFLINE', error)
            if state == 'OFFLINE':
                state, job, task_id, error = 'IDLE', '', '', ''
        self.arm_reports[arm_id] = dict(
            state=state if state in device_state.STATE else 'UNKNOWN',
            job=job, task_id=task_id, error=error, t=self.now)

    # [수정 2026-12-21] 작업 지시 95(T-154): 신규
    def _note_arm_link(self, rid: str, lost: bool, error: str) -> None:
        """온라인으로 보는 서빙 팔의 실제 끊김·복귀를 바뀔 때만 기록한다.

        Args:
            rid: 로봇 id.
            lost: 로봇이 서빙 팔 OFFLINE 을 보고했는지.
            error: 함께 보고한 오류('' = 연결된 적 없음).
        """
        if lost == (rid in self.arm_link_lost):
            return
        if lost:
            self.arm_link_lost.add(rid)
        else:
            self.arm_link_lost.discard(rid)
        self.io.log('SERVING_ARM_LINK', robot_id=rid,
                    result='OFFLINE' if lost else 'ONLINE',
                    reason=f'{error or "NOT_CONNECTED"} shown_as=IDLE'
                    if lost else '')

    # [수정 2026-12-11] 작업 지시 47 C-1(T-109): 신규
    def on_arm_joints(self, arm_id: str, deg: list) -> None:
        """조리 팔 구동부가 낸 관절값(/<arm>/joint_states, 도)을 저장한다.

        Args:
            arm_id: cook_arm_a 또는 cook_arm_b.
            deg: 관절 6개(도).
        """
        if arm_id in RECOVER_RES and len(deg) >= 6:
            self.arm_joints[arm_id] = (self.now, [float(v) for v in deg[:6]])

    def _off_base(self, arm_id: str) -> str:
        """팔이 대기 자세에 닿아 있지 않은 이유('' 면 닿음)."""
        got = self.arm_joints.get(arm_id)
        if got is None or self.now - got[0] > COOK_ARM_JOINTS_STALE:
            return f'{arm_id} 관절값 보고 없음'
        base = self.cook_arm_base.get(arm_id)
        if base is None:
            return f'{arm_id} 대기 자세 모름'
        err = max(abs(a - b) for a, b in zip(got[1], base, strict=False))
        if err >= self.cook_arm_tol:
            return (f'{arm_id} 대기 자세에서 {err:.0f}도 벗어남'
                    f'(기준 {self.cook_arm_tol:g}도 미만)')
        return ''

    def _tool_retry_block(self, j) -> str:
        """도구 동작 셀 작업 재시도를 막는 이유('' 면 가능).

        보류된 COOK 의 다음 팔 공정이 도구 동작 셀 작업(TOOL_CELL_JOBS)
        이면 두 팔 관절값이 대기 자세(base) 닿음 기준 안이어야 한다.

        Args:
            j: 그 COOK 의 CookJob(None 이면 막지 않음).
        """
        if j is None:
            return ''
        nxt = next((op for op in j.ops[j.pc:] if op[0] == 'arm'), None)
        if not nxt or nxt[1] != 'CELL' or nxt[2] not in TOOL_CELL_JOBS:
            return ''
        why = [w for w in (self._off_base(a) for a in RECOVER_ORDER) if w]
        return ', '.join(why)

    def _arm_report(self, arm_id: str) -> dict | None:
        """최근 3초 안에 받은 팔 보고. 없거나 끊겼으면 None."""
        rep = self.arm_reports.get(arm_id)
        return rep if rep and self.now - rep['t'] <= 3.0 else None

    # [수정 2026-12-11] 작업 지시 45 B-16(T-104): 보고를 한 번도 받지 못한
    # 조리 팔은 관제가 시킨 작업으로 추정한 "대기" 대신 "연결 안 됨"
    def _cook_arm_device(self, arm_id: str, letter: str) -> dict:
        """조리 팔의 기기 상태(화면용).

        팔이 보고한 오류가 있으면 그것을, 보고가 끊겼으면 OFFLINE(연결
        두절)을, 보고를 한 번도 받지 못했으면 OFFLINE(연결 안 됨,
        never_reported=True)을 돌려준다. 보고를 받지 못한 팔은 조리를 받는
        매장(가상 매장 또는 cooking)일 때만 통신 이상 오류로 친다.

        Args:
            arm_id: 조리 팔 id(cook_arm_a, cook_arm_b).
            letter: 팔 자원 글자('A', 'B').

        Returns:
            device_state.report() 형식의 dict. 오류면 since(시작 시각).
        """
        if arm_id in self.arm_reports:
            rep = self._arm_report(arm_id)
            if rep is None:
                out = device_state.report('OFFLINE', 'COMMUNICATION_ERROR')
            elif rep['error']:
                out = device_state.report('FAULT_HANDLING', rep['error'])
            else:
                out = device_state.arm_state(self._arm_job_of(letter))
        else:
            cook_on = not self.graph.map_id or self.cooking
            out = device_state.report(
                'OFFLINE', 'COMMUNICATION_ERROR' if cook_on else None)
            out.update(ko='연결 안 됨', never_reported=True)
        if out['error'] not in ('', 'NO_ERROR'):
            out['since'] = self.arm_fault_since.setdefault(arm_id, self.now)
        else:
            self.arm_fault_since.pop(arm_id, None)
        return out

    def _serving_arm(self, r: Robot) -> dict:
        """AMR 에 붙은 서빙 팔의 상태(화면용).

        [수정 2026-12-11] 작업 지시 47 D(T-110): 로봇이 OFFLINE 을 보고하면
        offline=True 와 ko(통신 이상 오류가 없으면 '연결 안 됨' = 팔 보고를
        받은 적 없음, 있으면 '연결 두절')를 더함.
        """
        rep = self._arm_report(r.id)
        if rep and rep['state'] == 'OFFLINE':
            return dict(state='OFFLINE', job='', error=rep['error'],
                        reported=True, offline=True,
                        ko='연결 두절' if rep['error'] else '연결 안 됨')
        if rep:
            return dict(state=rep['state'], job=rep['job'],
                        error=rep['error'], reported=True)
        return dict(state='ARM_OPERATING' if r.arm_busy else 'IDLE',
                    job=r.arm_busy, error='', reported=False)

    def _note_faults(self, r: Robot) -> None:
        """이상 종류별로 시작 시각을 적어 둔다 (알람의 발생 시각)."""
        arm = self._arm_report(r.id)
        active = {
            'OFFLINE': not r.online,
            'E_STOP': r.estop and not r.paused,
            'PAUSED': r.paused,
            'ERROR': bool(r.error) and not r.estop,
            'LOW_BATTERY': r.online and r.battery < 20 and not r.charging,
            # [수정 2026-11-27] T-66: 배터리 위험 알람(20 % 알람과 같은 조건)
            'CRITICAL_BATTERY': (self.critical_battery > 0 and r.online
                                 and not r.charging
                                 and r.battery < self.critical_battery),
            'OFF_NODE': self._off_node(r),
            # [수정 2026-12-11] 작업 지시 47 D(T-110): OFFLINE 보고는 오류 아님
            'ARM_ERROR': bool(arm and arm['error']
                              and arm['state'] != 'OFFLINE'),
            # [수정 2026-12-11] 작업 지시 47 D(T-110): 서빙 팔 연결 안 됨·두절
            'ARM_OFFLINE': r.online and self._serving_arm_offline(r),
            # [수정 2026-12-01] T-69 보완: 홈 복귀를 포기한 동안(새 임무·GO_HOME
            # 이 오거나 홈에 서면 풀림). 관리자 화면 알람 목록이 이 키를 봄
            'HOME_RETURN_FAIL': r.home_failed and not (
                r.node == r.home and not r.heading),
            # [수정 2026-12-11] 작업 지시 48 A(T-111): 정지 상태에서 풀리지
            # 않음(새 임무·재시도·한 구간 주행이면 풀림)
            'ESTOP_STUCK': r.estop_stuck,
            # [수정 2026-12-14] 작업 지시 53(T-121): 길 막힘(우회 한도 뒤)
            'PATH_BLOCKED': r.blk_alarm_since is not None,
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역에 막혀 기다림
            'INCIDENT_ZONE_WAIT': self.inc.waiting(r),
            # [수정 2026-12-17] 작업 지시 76(T-137): 앞이 막혀 오래 섬
            'FRONT_BLOCKED': (self.front_alarm_sec > 0 and r.online
                              and r.front_since is not None
                              and self.now - r.front_since
                              > self.front_alarm_sec),
            # [수정 2026-12-17] T-133: 도킹 프로그램 꺼짐 / 마커 도킹 실패
            'MARKER_DOCK_OFF': r.dock_fault == 'MARKER_DOCK_OFF',
            'MARKER_DOCK_FAILED': r.dock_fault in DOCK_FAULTS[1:],
            # [수정 2026-12-23] 작업 지시 99 보충 2:
            # 묶기 기다림이 스스로 풀리지 않음
            'BUNDLE_STUCK': bool(r.bundle_stuck
                                 and r.bundle_since is not None),
        }
        for kind, on in active.items():
            if on:
                r.fault_since.setdefault(kind, self.now)
            else:
                r.fault_since.pop(kind, None)
        # [수정 2026-12-17] 작업 지시 76(T-137): 알람 이력은 한 번만
        if active['FRONT_BLOCKED'] and not r.front_alarmed:
            r.front_alarmed = True
            self.io.log('ALERT', robot_id=r.id,
                        task_id=r.task.id if r.task else '',
                        zone_id=r.heading or r.node, result='ADMIN_NOTIFIED',
                        reason=f'FRONT_BLOCKED at={r.node} '
                               f'for={self.front_alarm_sec:g}s')
        # [수정 2026-12-23] 작업 지시 99 보충 2:
        # 묶기 막힘 알람 이력은 한 번만(출발하면 다시)
        if active['BUNDLE_STUCK'] and not r.bundle_alarmed:
            r.bundle_alarmed = True
            self.io.log('ALERT', robot_id=r.id,
                        task_id=r.task.id if r.task else '',
                        order_id=r.task.order_id if r.task else '',
                        zone_id=r.node, result='ADMIN_NOTIFIED',
                        reason=f'BUNDLE_STUCK {r.bundle_stuck}')
        # [수정 2026-11-27] T-66: 위험 알람 이력은 내려갈 때 한 번만. 기준
        # 근처에서 오르내려도 다시 남기지 않고, 해제 기준(battery_resume,
        # 30 %) 이상으로 충전된 뒤 다시 내려가면 또 남김
        if active['CRITICAL_BATTERY'] and not r.crit_alarmed:
            r.crit_alarmed = True
            self.io.log('ALERT', robot_id=r.id,
                        task_id=r.task.id if r.task else '',
                        result='ADMIN_NOTIFIED',
                        reason=f'CRITICAL_BATTERY battery={r.battery:.1f}% '
                               f'< {self.critical_battery:.0f}%')
        # [수정 2026-12-11] 작업 지시 47 B(T-108): 낮음이 풀린 뒤에만 다시 남김
        # (판단값이 4 ↔ 31 % 를 오갈 때 1초에 여러 번 남던 것)
        elif r.battery >= self._resume_level() and not self._battery_low(r):
            r.crit_alarmed = False

    def _unavailable_reason(self, r: Robot) -> str:
        """새 임무를 줄 수 없는 이유 ('' = 줄 수 있음). _available 과 같은
        조건을 본다(순서는 다름: 오류를 임무보다 먼저 봄)."""
        if not r.online:
            return 'OFFLINE'
        if r.id in self.inc.items:  # [수정 2026-12-17] T-139
            return 'INCIDENT'
        if r.paused:
            return 'PAUSED'
        if r.estop:
            return 'E_STOP'
        # [수정 2026-11-17] G2
        if self._fault(r):
            return 'ERROR'
        if r.task is not None:
            return 'ON_TASK'
        if r.arm_busy:
            return 'ARM_BUSY'
        if self._battery_low(r):  # [수정 2026-11-27] T-67
            return 'LOW_BATTERY'
        if self._charge_blocks(r):  # [수정 2026-12-14] 작업 지시 52(T-120)
            return 'CHARGING'
        return ''

    def on_doneness(self, task_id, decision, stamp):
        """AI 익힘 판정을 저장한다(_cook_tick 이 읽음).

        Args:
            task_id: COOK 임무 id.
            decision: 판정(UNDERCOOKED 면 다시 튀김, 그 밖은 완료로 봄).
            stamp: 받은 시각(대기 시작 뒤에 온 판정만 씀).
        """
        self.doneness[task_id] = (decision, stamp)

    # [수정 2026-11-18] W8-3: 계획 실패가 끝없이 반복돼도 보류·알림이 없었음
    # (W5에서 1,380초 반복)
    def _plan_fail_watch(self, r: Robot, goal: str) -> None:
        """같은 목적지 계획 실패가 20초를 넘으면 임무를 보류하고 알림.

        보류는 로봇 끊김(A3)과 같이 다시 시도 예정과 락을 그대로 두고,
        RETRY_TASK 로 재개함. 임무가 없으면 묶음마다 알림만 한 번 남기고
        다시 시도를 계속함.

        Args:
            r: 계획에 실패한 로봇.
            goal: 실패한 목적지.
        """
        pf = r.plan_fail
        if pf is None or pf[0] != goal:
            r.plan_fail = [goal, self.now, False]
            return
        if pf[2] or self.now - pf[1] <= PLAN_FAIL_SUSPEND_SEC:
            return
        pf[2] = True
        waited = f'goal={goal} for={self.now - pf[1]:.0f}s'
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 구역이 있는 동안은
        # 보류하지 않고 알리기만 함(구역이 풀리면 실패 시간을 새로 셈)
        if self.inc.zone:
            self.io.log('ALERT', robot_id=r.id, zone_id=goal,
                        task_id=r.task.id if r.task else '',
                        result='ADMIN_NOTIFIED',
                        reason=f'INCIDENT_PLAN_FAIL {waited}')
            return
        if r.task and r.task.state == 'IN_PROGRESS':
            self._suspend(r.task, 'PLAN_FAIL')
            self.io.log('PLAN_FAIL_SUSPEND', robot_id=r.id, task_id=r.task.id,
                        zone_id=goal, result='FAIL', reason=waited)
        else:
            self.io.log('PLAN_FAIL_ALERT', robot_id=r.id, zone_id=goal,
                        result='FAIL', reason=waited)

    # [수정 2026-12-11] 작업 지시 48 B(T-112): RETRY_TASK 의 로봇 임무 재개를
    # 팔 정지 결과 뒤 재개에서도 쓰게 떼어 냄(내용은 그대로)
    def _resume_robot_task(self, r: Robot, t: Task) -> None:
        """보류된 로봇 임무를 멈춘 단계부터 다시 수행한다.

        Args:
            r: 임무를 맡은 로봇.
            t: 보류된 임무.
        """
        r.arm_resume = ''
        t.state, t.reason = 'IN_PROGRESS', ''
        r.fail_count = 0
        # [수정 2026-11-18] W8-3: 재개하면 계획 실패 시간을 새로 셈
        r.plan_fail = None
        # [수정 2026-12-11] 작업 지시 48 A(T-111): 정지 결과도 새로 셈
        r.estop_stale, r.estop_stuck = None, False
        self._event(t, 'RESUMED')
        # [수정 2026-12-23] 작업 지시 99: 함께 실은 접시도 재개
        for x in r.riders:
            if x.state == 'SUSPENDED':
                x.state, x.reason = 'IN_PROGRESS', ''
                self._event(x, 'RESUMED')
        self._run_phase(r)

    # [수정 2026-12-11] 작업 지시 48 B(R05-07, T-112): 신규
    def _arm_stop_done(self, r: Robot, why: str) -> None:
        """정지로 취소한 서빙 팔 작업이 끝났다(결과 도착 또는 시간 초과).

        팔을 놓고, 그 사이 재개를 요청받은 임무가 아직 그 로봇의 보류
        임무이고 로봇이 정지 중이 아니면 재개한다.

        Args:
            r: 로봇.
            why: 기록용(결과 또는 timeout).
        """
        r.arm_stop_at, r.arm_busy = -1.0, ''
        tid, r.arm_resume = r.arm_resume, ''
        t = self.tasks.get(tid) if tid else None
        self.io.log('ARM_STOP_RESULT', task_id=tid, robot_id=r.id,
                    result='RESUME' if t else 'HOLD', reason=why)
        if (t is not None and r.task is t and t.state == 'SUSPENDED'
                and not r.estop):
            self._resume_robot_task(r, t)

    # [수정 2026-12-17] 작업 지시 78(T-139): command 의 ESTOP 에서 떼어 냄
    # (사고는 보류 사유만 다름)
    def _estop_robot(self, r: Robot, note: str,
                     reason: str = 'E_STOP') -> None:
        """로봇 한 대를 세우고 진행 중인 임무를 보류한다.

        Args:
            r: 로봇.
            note: 기록용 사유.
            reason: 임무 보류 사유(E_STOP, INCIDENT). INCIDENT 는 이미
                보류된 임무의 사유도 바꾼다.
        """
        # [수정 2026-12-05] 작업 지시 31 R05-03: 전체 정지 중 누른
        # 개별 ESTOP 은 개별 정지로 기억(RESUME ALL 뒤에도 정지)
        if self.all_stopped and r.id in self.all_stop_robots:
            self.all_stop_robots.discard(r.id)
            self.all_stop_held[r.id] = '개별 정지'
            self.all_stop_tasks = {
                k: v for k, v in self.all_stop_tasks.items() if v != r.id}
        r.estop, r.paused = True, False
        r.restart = r.zone_wait = None
        # [수정 2026-12-01] T-69: 미룬 홈 복귀는 취소(RESUME 뒤
        # 스스로 출발하지 않게)
        r.return_wait = ''
        if r.route:
            self._stop_route(r)
        if r.arm_busy:
            self.io.cancel_arm(r.id)
            # [수정 2026-12-11] 작업 지시 48 B(T-112): 결과 대기 시작
            r.arm_stop_at = self.now
        r.pending_goal = None
        self.io.log('ESTOP', robot_id=r.id, zone_id=r.node, reason=note)
        if r.task and (r.task.state == 'IN_PROGRESS' or (
                reason == 'INCIDENT' and r.task.state == 'SUSPENDED'
                and r.task.reason != reason)):
            self._suspend(r.task, reason)

    # [수정 2026-12-17] 작업 지시 78(T-139): 아래 다섯은 신규(재출발 음성).
    # 정지를 푸는 길(RESUME, RESUME ALL, 사고 종료)이 모두 여기를 거침
    def _resume_stopped(self, r: Robot, why: str = '') -> tuple:
        """정지를 풀고 보류된 임무를 잇는다.

        Args:
            r: 정지 중인 로봇.
            why: 기록용.

        Returns:
            (성공 여부, 메시지).
        """
        r.estop, r.paused, r.fail_count = False, False, 0
        self.io.log('RESUME', robot_id=r.id, zone_id=r.node, reason=why)
        if r.task and r.task.state == 'SUSPENDED':
            return self.command('RETRY_TASK', r.task.id)
        if r.task is None:
            self._go_home(r)
        return True, f'{r.id} resumed'

    def _restart(self, acts: list) -> bool:
        """다시 움직일 로봇들을 재출발 음성 뒤에 출발시킨다.

        음성을 쓰지 않거나 풀어도 움직일 로봇이 없으면 바로 한다.

        Args:
            acts: [(로봇, 출발 동작)].

        Returns:
            음성을 기다리기로 했으면 True.
        """
        moving = [r for r, _ in acts if r.returning or r.zone_wait
                  or not self.graph.map_id
                  or (r.task and r.task.state == 'SUSPENDED')]
        if self.restart_voice_sec <= 0 or not moving:
            for _, act in acts:
                act()
            return False
        for r, act in acts:
            r.restart = (self.now, act)
        self.io.log('RESTART_VOICE', robot_id=moving[0].id if len(moving) == 1
                    else 'ALL', result='WAIT',
                    reason=' '.join(r.id for r in moving))
        return True

    def _restart_now(self, r: Robot) -> None:
        """음성을 기다리던 로봇을 출발시킨다."""
        act, r.restart = r.restart[1], None
        act()

    def _restart_tick(self) -> None:
        """음성이 제한 시간 안에 시작되지 않은 로봇을 출발시킨다."""
        for r in self.robots.values():
            if r.restart and self.now - r.restart[0] >= self.restart_voice_sec:
                self.io.log('RESTART_VOICE', robot_id=r.id, result='TIMEOUT',
                            reason='재생 시작을 확인하지 못해 그대로 출발')
                self._restart_now(r)

    def on_restart_voice(self) -> None:
        """재출발 음성의 재생이 시작됨: 기다리던 로봇을 모두 출발시킨다."""
        for r in self.robots.values():
            if r.restart:
                self._restart_now(r)

    def _suspend(self, t, reason):
        """임무를 보류(SUSPENDED)하고 기록·이벤트를 낸다(RETRY_TASK 로 재개)."""
        t.state, t.reason = 'SUSPENDED', reason
        self.io.log('TASK_SUSPEND', task_id=t.id, robot_id=t.robot_id, visit_id=t.visit_id, order_id=t.order_id,
                    result='FAIL', reason=reason)
        self._event(t, 'SUSPENDED', reason)
        # [수정 2026-12-23] 작업 지시 99: 지금 임무를 보류하면 함께 실은
        # 접시도 같은 사유로 보류(RETRY_TASK·RESUME 이 함께 재개)
        r = self.robots.get(t.robot_id)
        if r is not None and r.task is t:
            for x in r.riders:
                if x.state == 'IN_PROGRESS' or (
                        x.state == 'SUSPENDED' and x.reason != reason):
                    self._suspend(x, reason)

    def _move_to_vertex(self, robot_id, destination):
        """관리자 이동 명령(MOVE_TO_VERTEX, 실측 지도 전용).

        Args:
            robot_id: 로봇 id.
            destination: 목적 노드.

        Returns:
            (받았는지, 화면에 보여 줄 메시지).
        """
        if not self.graph.map_id or destination not in self.graph.nodes or robot_id not in self.robots:
            return False, '지도, 로봇 또는 주행 노드를 확인하세요.'
        # [수정 2026-12-17] 작업 지시 72: 대기 자리는 조리대 차례용
        if destination in self.cq.spots:
            return False, (f'{destination} 는 조리대 차례를 기다리는 자리라 '
                           '이동 명령으로 갈 수 없습니다.')
        robot = self.robots[robot_id]
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 중인 로봇과, 사고 구역이나
        # 그 너머로 가는 이동은 거절
        why = self.inc.refuse('MOVE_TO_VERTEX', robot_id) \
            or self.inc.no_way(robot, destination)
        if why:
            self.io.log('MOVE_REJECT', robot_id=robot_id, zone_id=destination,
                        reason=why)
            return False, why
        # [수정 2026-11-18] W8-2: 다른 로봇이 같은 목적지나 너무 가까운 노드로
        # 가는 중이면 거절(서 있는 임무 없는 로봇은 비켜 주기가 처리)
        other = self._heading_near(destination, robot_id)
        if other:
            return False, (f'{other}이(가) {destination} 또는 바로 옆 노드로 '
                           '가는 중입니다. 도착한 뒤 다시 명령하세요.')
        old = robot.task
        if old and old.type == 'MOVE' and old.state == 'SUSPENDED' and not robot.estop:
            old.state = 'CANCELED'                       # a new move order replaces the one that got stuck
            self._event(old, 'CANCELED', 'replaced')
            robot.task = None
        # [수정 2026-11-17] T-26: 비켜 준 뒤 원래 노드로 돌아가려고 기다리는
        # 로봇(임무 없이 pending_goal 만 있음)도 새 이동 명령을 받음. 새
        # 명령이 복귀를 대신함
        if robot.pending_goal and not robot.task and not robot.route \
                and robot.online and not robot.estop:
            robot.pending_goal = None
            robot.yield_to = robot.yield_from = ''
        if robot.mode == 'YIELD' and robot.route and not robot.task \
                and robot.online and not robot.estop:
            # the robot is stepping aside for another one right now: take the order and start it from the side spot
            # [수정 2026-11-20] D-05: MOVE 임무 만들기를 _new_move_task 로 모음
            task = self._new_move_task(destination)
            task.robot_id, task.state, task.assigned_at = robot.id, 'IN_PROGRESS', self.now
            robot.task = task
            # [수정 2026-12-01] T-69: 관리자가 세우는 자리는 쉬는 자리
            robot.rest_home = False
            self._event(task, 'ASSIGNED')
            robot.pending_goal = (destination, 'NORMAL', robot.route[-1].arrive or self.now + 2.0)
            robot.yield_to, robot.yield_from, robot.yield_until = robot.yield_note, robot.route[0].node, self.now + 30.0
            return True, f'{task.id}: {robot.yield_note or "다른 로봇"}에게 길을 비켜 준 뒤 {destination}(으)로 이동'
        # [수정 2026-11-17] G2: 자동 배정 조건(_available) 대신 _movable
        # [수정 2026-11-20] T-52: 어떤 조건에 걸렸는지 알려 줌(실기기 09 에서
        # 같은 문장으로 두 번 거절됐는데 원인을 알 수 없었음)
        # [수정 2026-11-27] T-65: 목적지를 넘김(홈이면 배터리 하한 예외)
        why = self._unmovable_reason(robot, destination)
        if why:
            self.io.log('MOVE_REJECT', robot_id=robot_id, zone_id=destination,
                        reason=why)
            return False, f'이동할 수 없는 상태입니다: {why}'
        robot.heading = ''  # a failed route may still retain its last granted target
        robot.fail_count, robot.avoid_node = 0, ''
        start = self.graph.nearest_node(robot.x, robot.y)
        off = math.dist((robot.x, robot.y), self.graph.nodes[start])
        if off <= self.off_node_dist:
            # [수정 2026-11-20] T-52: 노드에서 몇 cm 벗어난 로봇은 같은 노드로
            # 다시 세우는 명령을 받음. Nav2 도착 허용 오차(1.5 cm) 안이면 거절
            if start == destination and off <= RESETTLE_MIN:
                return False, (f'이미 해당 노드에 있습니다'
                               f'(노드에서 {off * 100:.1f} cm).')
            if self._blocker(start, robot_id):
                return False, '출발 노드를 다른 로봇이 점유 중입니다.'
            self._claim_vertex(robot, start)
            # [수정 2026-11-20] T-52: 같은 노드로 다시 세우기는 노드
            # 복귀(REJOIN)와 같이 heading 을 그 노드로 둬, 경로 첫 노드까지
            # 들어가게 함
            # (노드 하나짜리 경로를 건너뛰는 _run_phase 규칙을 피함)
            if start == destination:
                robot.heading = destination
        else:
            # not on a node: the route starts with the drive back to the nearest free node
            if self.locks.get(start) in (None, robot_id):
                self._claim_vertex(robot, start)
            if not self._rejoin(robot):
                return False, f'로봇이 주행 노드에서 {off * 100:.0f}cm 벗어나 있고, {self.rejoin_max_dist:.0f}m 안에 비어 있는 노드가 없습니다.'
            start = robot.node
        # [수정 2026-11-20] D-05: MOVE 임무 만들기를 _new_move_task 로 모음
        task = self._new_move_task(destination)
        self._assign(task, robot)
        return True, f'{task.id}: {start} → {destination}' + (f' (노드에서 {off * 100:.0f}cm 벗어나 있어 {start}로 복귀 후 이동)'
                                                              if off > self.off_node_dist else '')

    # [수정 2026-11-20] D-05: _move_to_vertex 두 곳의 같은 코드를 모음
    def _new_move_task(self, destination):
        """새 MOVE 임무를 만들어 임무 목록에 넣고 돌려준다(배정은 호출 쪽)."""
        self.seq += 1
        task = Task(f'M{self.seq:04d}', 'MOVE', created=self.now,
                    start_node=destination,
                    phases=[('move', destination, 'NORMAL')])
        self.tasks[task.id] = task
        return task

    # [수정 2026-11-18] W8-2: 이동 명령의 목적지 겹침 검사
    def _heading_near(self, destination: str, robot_id: str) -> str:
        """목적지나 그와 동시에 점유할 수 없는 노드로 가는 다른 로봇.

        Args:
            destination: 이동 명령의 목적지 노드.
            robot_id: 명령을 받을 로봇(제외).

        Returns:
            그런 로봇의 id. 없으면 ''. 비켜 서는 중인 자리(YIELD 경로의 끝)는
            잠시 머무는 곳이라 보지 않음.
        """
        region = {destination} | self.graph.conflict[destination]
        for o in self.robots.values():
            if o.id == robot_id or o.estop:
                continue
            goals = set()
            t = o.task
            if t and t.type == 'MOVE' and t.state == 'IN_PROGRESS':
                goals.add(self.graph.resolve(t.start_node))
            if o.pending_goal:
                goals.add(self.graph.resolve(o.pending_goal[0]))
            if o.route and o.mode != 'YIELD':
                goals.add(o.route[-1].node)
            if goals & region:
                return o.id
        return ''

    # [수정 2026-11-17] 신규: 관리자 화면의 홈 복귀 버튼(GO_HOME)
    def _send_home(self, target: str) -> tuple:
        """로봇 한 대 또는 연결된 모든 로봇을 홈으로 보냄.

        실측 지도에서는 출발 노드(homes)로 가는 이동 명령과 같고, 가상
        매장에서는 충전대로 복귀함. 임무 중이거나 비상 정지된 로봇은
        보내지 않음.

        Args:
            target: 로봇 이름. 'ALL' 이나 빈 값이면 연결된 모든 로봇.

        Returns:
            (성공 여부, 화면에 보여 줄 메시지). 전체 명령은 한 대라도
            출발했거나 모두 이미 홈이면 성공.

        Raises:
            KeyError: 없는 로봇 이름.
        """
        everyone = target in ('', 'ALL')
        robots = [r for r in self.robots.values() if r.online] \
            if everyone else [self.robots[target]]
        if not robots:
            return False, '연결된 로봇이 없습니다.'
        sent, notes = 0, []
        for r in robots:
            at_home = math.dist(
                (r.x, r.y), self.graph.nodes[r.home]) <= self.off_node_dist
            # [수정 2026-12-17] 작업 지시 78(T-139)
            why = self.inc.refuse('GO_HOME', r.id)
            if why:
                notes.append(why)
                continue
            if at_home and not r.route and not r.task:
                sent += 1
                notes.append(f'{r.id}: 이미 홈({r.home})')
                continue
            # [수정 2026-11-27] T-65: 이미 홈으로 가는 중(배터리 하한 자동
            # 복귀·임무 뒤 복귀)이면 "경로 실행 중"으로 거절하지 않고 받음
            if r.returning and r.task is None and r.park == r.home \
                    and (r.route or r.pending_goal):
                sent += 1
                notes.append(f'{r.id}: 이미 홈({r.home})으로 복귀 중')
                continue
            if self.graph.map_id:
                ok, message = self._move_to_vertex(r.id, r.home)
            else:
                # [수정 2026-11-27] T-65: 홈 복귀는 배터리 하한 예외
                ok = self._movable(r) and not r.route
                message = f'{r.home}(으)로 복귀' if ok else \
                    '로봇이 이동 가능한 대기 상태인지 확인하세요.'
                if ok:
                    self._go_home(r, force_home=True)
            sent += bool(ok)
            notes.append(f'{r.id}: {message}')
            self.io.log('GO_HOME', robot_id=r.id, zone_id=r.home,
                        result='OK' if ok else 'FAIL', reason=message)
        return sent > 0, ' / '.join(notes)

    # [수정 2026-12-05] 작업 지시 28 6번(A-4, R5-2): 신규
    def _all_stop(self, stop: bool, note: str = '') -> tuple:
        """모든 로봇과 조리 팔을 세우거나(ESTOP ALL) 다시 푼다(RESUME ALL).

        정지: 연결 여부와 관계없이 모든 로봇을 ESTOP 한 대씩과 같이 세우고
        (생존 신호의 정지 목록, 경로·서빙 팔 작업 취소, 임무 보류), 진행 중인
        조리(COOK)는 팔 작업을 취소(cancel_arm)하고 보류(SUSPENDED E_STOP)한다.
        해제 전까지 새 조리 공정도 시작하지 않는다. 해제: 이번 ESTOP ALL 이
        새로 세운 로봇만 풀고 그때 E_STOP 으로 보류한 임무만 재개한다. 그
        전에 개별 정지·일시 중단이던 로봇, 정지 중 개별 ESTOP 한 로봇, 다른
        사유로 보류된 임무는 그대로 두고 문구에 보여 준다(작업 지시 31).
        전체 정지로 보류한 조리는 자동으로 재개하지 않고 SUSPENDED(E_STOP)
        와 잡은 자원을 그대로 둔다. 사람이 확인한 뒤 RETRY_TASK(멈춘 공정
        부터) 또는 CANCEL_TASK 한다([수정 2026-12-05] 작업 지시 32).

        Args:
            stop: True 면 정지, False 면 해제.
            note: 기록용 사유.

        Returns:
            (성공 여부, 메시지).
        """
        if stop:
            self.all_stopped = True
            for r in self.robots.values():
                # [수정 2026-12-17] 작업 지시 78(T-139): 재출발 음성을
                # 기다리던(곧 풀릴) 로봇은 출발을 취소하고 이번에 세운 로봇으로
                if r.restart and r.estop:
                    r.restart = None
                    self.all_stop_robots.add(r.id)
                    if r.task and r.task.state == 'SUSPENDED':
                        r.task.reason = 'E_STOP'
                        self.all_stop_tasks[r.task.id] = r.id
                    continue
                # [수정 2026-12-05] 작업 지시 31 R05-03: 이미 서 있던 로봇은
                # 남길 이유를 적고(일시 중단은 정지로 올림), 이번에 새로 세운
                # 로봇과 E_STOP 으로 보류한 임무만 기억. ESTOP ALL 을 두 번
                # 눌러도 첫 번째 기억은 그대로
                if r.estop and r.id not in self.all_stop_robots:
                    self.all_stop_held.setdefault(
                        r.id, '사고' if r.id in self.inc.items  # T-139
                        else '일시 중단' if r.paused else '개별 정지')
                running = r.task if r.task and \
                    r.task.state == 'IN_PROGRESS' else None
                if not r.estop or r.paused:
                    self.command('ESTOP', r.id, note or 'ALL')
                if r.id in self.all_stop_held:
                    continue
                self.all_stop_robots.add(r.id)
                if running and running.state == 'SUSPENDED' \
                        and running.reason == 'E_STOP':
                    self.all_stop_tasks[running.id] = r.id
            arms = []
            for j in self.cook_jobs:
                t = j.task
                if t.state != 'IN_PROGRESS':
                    continue
                if j.busy:
                    self.io.cancel_arm(j.arm, t.id)
                    arms.append(j.arm)
                    # [수정 2026-12-05] 작업 지시 32 R05-07: 정지(취소) 결과를
                    # 기다리는 시작 시각(COOK_CANCEL_WAIT 넘으면 팔을 놓음)
                    j.cancel_at = self.now
                t.state, t.reason = 'SUSPENDED', 'E_STOP'
                # [수정 2026-12-05] 작업 지시 32 R05-05: 멈춘 공정을 기록
                self.io.log('COOK_HOLD', task_id=t.id, order_id=t.order_id,
                            robot_id=j.arm, result=j.label,
                            reason='E_STOP ALL')
                self._event(t, 'SUSPENDED', t.reason)
            # [수정 2026-12-05] 작업 지시 35 C: 진행 중인 팔 복귀도 취소
            for arm in self._recovering():
                self.io.cancel_arm(arm)
                arms.append(arm)
            self._recover_skip('E_STOP ALL')
            self.io.log('ESTOP', robot_id='ALL', reason=note,
                        result=f'robots={len(self.robots)} arms={len(arms)}')
            return True, (f'전체 비상 정지: 로봇 {len(self.robots)}대, '
                          f'조리 팔 작업 취소 {len(arms)}건')
        # [수정 2026-12-05] 작업 지시 31 R05-03: 이번 ESTOP ALL 이 세운
        # 로봇만 풀고, 그때 E_STOP 으로 보류한 임무만 재개(그 사이 취소·
        # 재할당된 임무는 건너뜀). 개별 정지·일시 중단 로봇과 다른 사유의
        # 보류 임무는 그대로 두고 문구·기록에 남김. 전에는 멈춘 로봇 전부에
        # 개별 RESUME 을 불러 보류 임무를 사유와 관계없이 재개했음
        self.all_stopped = False
        robots, kept_tasks, acts = [], [], []
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고 중인 로봇은 남기고,
        # 움직일 로봇은 재출발 음성 뒤에 함께 출발시킴(_restart)
        for rid in sorted(self.all_stop_robots):
            r = self.robots[rid]
            if not r.estop or rid in self.inc.items:
                continue
            robots.append(r)
            t = r.task
            if t and t.state == 'SUSPENDED' and not (
                    self.all_stop_tasks.get(t.id) == r.id
                    and t.reason == 'E_STOP'):
                kept_tasks.append(f'{t.id} {t.reason}')
                r.estop, r.paused, r.fail_count = False, False, 0
                self.io.log('RESUME', robot_id=r.id, zone_id=r.node,
                            reason='ALL')
                continue
            acts.append((r, lambda r=r: self._resume_stopped(r, 'ALL')))
        voice = self._restart(acts)
        kept = [f'{r.id}: {self.all_stop_held.get(r.id, "개별 정지")}'
                for r in self.robots.values()
                if r.estop and r not in robots]
        self.all_stop_robots, self.all_stop_tasks = set(), {}
        self.all_stop_held = {}
        # [수정 2026-12-05] 작업 지시 32 R05-05: 조리는 자동으로 재개하지
        # 않음. 전체 정지로 보류한 COOK 은 SUSPENDED(E_STOP)·자원을 그대로
        # 두고, 사람이 팔 자세·주걱·접시를 확인한 뒤 RETRY_TASK(그 공정부터)
        # 또는 CANCEL_TASK. 전에는 여기서 바로 IN_PROGRESS 로 돌려 멈춘
        # 공정(젓기면 grab 부터)을 다시 보냈음
        held = []
        for j in self.cook_jobs:
            t = j.task
            if t.state == 'SUSPENDED' and t.reason == 'E_STOP':
                step = self._cook_hold_step(j)
                held.append(f'{t.id} {step}')
                self.io.log('COOK_HOLD', task_id=t.id, order_id=t.order_id,
                            robot_id=j.arm, result=step,
                            reason='팔 자세·주걱·접시 확인 뒤 RETRY_TASK')
        msg = f'전체 재개: 로봇 {len(robots)}대' + (
            '(재출발 안내 뒤 움직임)' if voice else '')
        if held:
            msg += (f'. 조리 보류 유지 {len(held)}건(확인 뒤 RETRY_TASK: '
                    f'{", ".join(held)})')
        if kept:
            msg += f'. 유지 {len(kept)}대({", ".join(kept)})'
        if kept_tasks:
            msg += (f'. 보류 유지 {len(kept_tasks)}건'
                    f'({", ".join(kept_tasks)})')
        self.io.log('RESUME', robot_id='ALL',
                    result=f'robots={len(robots)} cooks_held={len(held)}',
                    reason='; '.join(kept + kept_tasks + held))
        return True, msg

    # [수정 2026-12-05] 작업 지시 32 R05-05: 신규
    def _cook_hold_step(self, j: CookJob) -> str:
        """보류된 조리 작업이 멈춘 공정과 다음 팔 공정(문구·기록용).

        Args:
            j: 조리 작업.

        Returns:
            예: 'STIR_ASSIST', 'STIR_FRY 끝남, 다음 STIR_ASSIST',
            'PLACE_HANDOFF 끝남, 다음 팔 작업 없음(완료 처리)'.
        """
        nxt = next((op[2] for op in j.ops[j.pc:] if op[0] == 'arm'), '')
        cur = j.ops[j.pc] if j.pc < len(j.ops) else None
        if cur and cur[0] == 'arm' and cur[2] == j.label:
            return j.label
        if not nxt:
            return f'{j.label} 끝남, 다음 팔 작업 없음(완료 처리)'
        return f'{j.label} 끝남, 다음 {nxt}'

    # [수정 2026-12-05] 작업 지시 31 R05-03: 신규
    def _all_stop_kept(self) -> list[str]:
        """전체 정지 중 RESUME ALL 뒤에도 남을 로봇과 보류 임무(화면 표시용).

        Returns:
            '로봇: 이유', '임무 id 사유' 문자열 목록. 전체 정지가 아니면 [].
        """
        if not self.all_stopped:
            return []
        held = sorted(self.all_stop_held.items())
        out = [f'{rid}: {why}' for rid, why in held
               if rid in self.robots and self.robots[rid].estop]
        for rid in sorted(self.all_stop_robots):
            t = self.robots[rid].task
            if t and t.state == 'SUSPENDED' \
                    and self.all_stop_tasks.get(t.id) != rid:
                out.append(f'{t.id} {t.reason}')
        return out

    # ------------------------------------------------------------------ operator commands
    def command(self, cmd, target, arg=''):
        """관리자·관제 명령을 처리한다(/fms/command).

        Args:
            cmd: GO_HOME, MOVE_TO_VERTEX, SET_SCHEDULER, SET_PLANNER, PAUSE,
                ESTOP, SET_STANDBY, RESUME, RETRY_TASK, REASSIGN, CANCEL_TASK,
                INCIDENT, INCIDENT_END([수정 2026-12-17] 작업 지시 78, I/F
                승인 전, incident.py),
                ARM_RECOVER([수정 2026-12-11] 작업 지시 48 D: SET_GUIDE_TABLE
                삭제). ESTOP·RESUME 은 target ALL
                이면 전체 비상 정지·재개(_all_stop). 전체 정지 중 개별
                RESUME·RETRY_TASK 는 거절.
            target: 로봇 id, 임무 id 또는 알고리즘 이름(명령에 따라).
            arg: 목적 노드, on/off, 사유 등.

        Returns:
            (성공 여부, 메시지). 없는 대상은 False 로 돌려줌.
        """
        try:
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 중인 로봇을 움직일
            # 수 있는 명령은 모두 거절. 사고·사고 종료(I/F 승인 전)
            why = self.inc.refuse(cmd, target)
            if why:
                self.io.log('CMD_REJECT', robot_id=target, result=cmd,
                            reason=why)
                return False, why
            if cmd in INCIDENT_COMMANDS:
                return self.inc.command(cmd, target, arg)
            # [수정 2026-11-17] 홈 복귀 명령
            if cmd == 'GO_HOME':
                return self._send_home(target)
            if cmd == 'MOVE_TO_VERTEX':  # target 로봇을 arg 노드로
                return self._move_to_vertex(target, arg)
            if cmd == 'SET_SCHEDULER':  # 이름은 target 또는 arg
                self.set_scheduler(target or arg)
                return True, f'scheduler={self.scheduler.name}'
            if cmd == 'SET_PLANNER':
                self.set_planner(target or arg)
                return True, f'planner={self.planner.name}'
            # [수정 2026-11-17] UR-18: 일시 중단. 비상 정지와 같은 통로
            # (생존 신호의 정지 목록)로 세우고 임무는 SUSPENDED(PAUSED) 로 둠.
            # RESUME 이 임무를 중단된 단계부터 이어서 수행
            if cmd == 'PAUSE':
                r = self.robots[target]
                # [수정 2026-12-17] 작업 지시 78(T-139): 재출발 음성을
                # 기다리던 로봇이면 출발을 취소하고 일시 중단
                if r.estop and r.restart is None:
                    return False, f'{target} is already stopped'
                r.restart = r.zone_wait = None
                r.estop = r.paused = True
                # [수정 2026-12-01] T-69: 미룬 홈 복귀는 취소(RESUME 뒤
                # 스스로 출발하지 않게)
                r.return_wait = ''
                if r.route:
                    self._stop_route(r)
                if r.arm_busy:
                    self.io.cancel_arm(r.id)
                    # [수정 2026-12-11] 작업 지시 48 B(T-112): 결과 대기 시작
                    r.arm_stop_at = self.now
                r.pending_goal = None
                self.io.log('PAUSE', robot_id=r.id, zone_id=r.node, reason=arg)
                if r.task and r.task.state == 'IN_PROGRESS':
                    self._suspend(r.task, 'PAUSED')
                return True, f'{target} paused'
            # [수정 2026-12-05] 작업 지시 28 6번(A-4): 전체 비상 정지·해제
            if cmd in ('ESTOP', 'RESUME') and target == 'ALL':
                return self._all_stop(cmd == 'ESTOP', arg)
            if cmd == 'ESTOP':  # 로봇 한 대 비상 정지
                # [수정 2026-12-17] 작업 지시 78(T-139): _estop_robot 으로 옮김
                self._estop_robot(self.robots[target], arg)
                return True, f'{target} stopped'
            # [수정 2026-12-05] 작업 지시 35 C: 조리 팔 대기 자세 복귀
            if cmd == 'ARM_RECOVER':
                return self._arm_recover(target, arg)
            if cmd == 'SET_STANDBY':  # 1/true/on 이면 켬
                self.use_standby = (target or arg).lower() in ('1', 'true', 'on')
                return True, f'standby={self.use_standby}'
            # [수정 2026-12-05] 작업 지시 31 R05-04: 전체 정지 중에는 개별
            # RESUME·RETRY_TASK 를 거절(전에는 그 로봇만 주행하고 전체 정지
            # 표시는 남았음, COOK 은 RESUMED 만 내고 공정은 멈춰 있었음)
            if self.all_stopped and cmd in ('RESUME', 'RETRY_TASK'):
                msg = '전체 정지 중: 전체 재개(RESUME ALL)를 먼저 하세요.'
                self.io.log('CMD_REJECT', robot_id=target if cmd == 'RESUME'
                            else '', task_id=target if cmd == 'RETRY_TASK'
                            else '', result=cmd, reason=msg)
                return False, msg
            if cmd == 'RESUME':  # 정지 해제, 보류 임무 재개
                r = self.robots[target]
                # [수정 2026-12-17] 작업 지시 78(T-139): 재출발 음성 뒤에 출발
                out = [(True, f'{target}: 재출발 안내 뒤 움직입니다')]
                if r.restart is None:
                    self._restart(
                        [(r, lambda: out.append(self._resume_stopped(r)))])
                return out[-1]
            if cmd == 'RETRY_TASK':  # target: 보류된 임무 id
                t = self.tasks[target]
                # [수정 2026-12-23] 작업 지시 99: 함께 실은 접시는 그 로봇의
                # 지금 임무로 재개(함께 재개됨)
                host = self._rider_host(t)
                if host is not None:
                    t = host.task
                # [수정 2026-12-14] 작업 지시 53(T-121): 길 막힘 알람 중인
                # 임무(IN_PROGRESS)는 기다리지 않고 바로 처음부터 다시 시도
                br = self.robots.get(t.robot_id)
                if (t.state == 'IN_PROGRESS' and br and br.task is t
                        and br.blk_alarm_since is not None and br.pending_goal):
                    self._block_restart(br, 'admin')
                    br.pending_goal = (br.pending_goal[0], br.pending_goal[1],
                                       self.now)
                    br.blk_hold_until = 0.0
                    return True, 'path blocked: retrying now'
                if t.state != 'SUSPENDED':
                    return False, 'task is not suspended'
                if t.type == 'COOK':
                    # [수정 2026-12-05] 작업 지시 32 R05-07: 멈춘 팔 작업의
                    # 결과가 아직 없으면 거절(늦게 온 취소 결과가 재개한
                    # 조리를 덮는 경쟁을 없앰)
                    j = next((x for x in self.cook_jobs if x.task is t), None)
                    if j and j.busy:
                        msg = ('팔 정지 결과 대기 중: 조리 팔 작업의 정지'
                               ' 결과가 오면(최대 '
                               f'{COOK_CANCEL_WAIT:g}초) 다시 시도하세요.')
                        self.io.log('CMD_REJECT', task_id=t.id, result=cmd,
                                    reason=msg)
                        return False, msg
                    # [수정 2026-12-05] 작업 지시 35 C: 팔 복귀 중이면 거절
                    moving = self._recovering()
                    if moving:
                        msg = (f'조리 팔 복귀 중({", ".join(moving)}): 끝난 뒤'
                               ' 다시 시도하세요.')
                        self.io.log('CMD_REJECT', task_id=t.id, result=cmd,
                                    reason=msg)
                        return False, msg
                    # [수정 2026-12-11] 작업 지시 47 C-1(T-109): 도구 동작 셀
                    # 작업은 처음 자세부터 다시 하므로 두 팔이 대기 자세일 때만
                    off = self._tool_retry_block(j)
                    if off:
                        msg = ("먼저 '대기 자세로'(ARM_RECOVER)를 누르세요. "
                               f'({off})')
                        self.io.log('CMD_REJECT', task_id=t.id, result=cmd,
                                    reason=msg)
                        return False, msg
                    t.state = 'IN_PROGRESS'
                    # [수정 2026-12-05] 작업 지시 32: 보류 사유를 지움(전에는
                    # 남아 화면·기록에 옛 사유가 보였음)
                    t.reason = ''
                    self._event(t, 'RESUMED')
                    return True, 'cook job resumed'
                r = self.robots[t.robot_id]
                if r.estop:
                    return False, 'robot is still in E-STOP; RESUME it first'
                # [수정 2026-12-11] 작업 지시 48 B(R05-07, T-112): 정지로 취소한
                # 서빙 팔 작업의 결과가 아직 없으면 보류인 채로 두고, 결과가
                # 오면(또는 ARM_STOP_WAIT 뒤) 재개. 전에는 바로 팔 작업을 다시
                # 보내 늦게 온 옛 취소 결과가 재개한 임무를 다시 보류했음
                if r.arm_stop_at >= 0:
                    r.arm_resume = t.id
                    self.io.log('ARM_STOP_WAIT', task_id=t.id, robot_id=r.id,
                                result='RESUME_LATER', reason=r.arm_busy)
                    return True, (f'팔 정지 결과 대기: {r.id} 서빙 팔 결과가 '
                                  f'오면(최대 {ARM_STOP_WAIT:g}초) 재개')
                self._resume_robot_task(r, t)
                return True, 'task resumed from the failed step'
            if cmd == 'REASSIGN':  # 보류 임무를 대기열로
                t = self.tasks[target]
                if t.state != 'SUSPENDED' or t.type not in AMR_TASKS:
                    return False, 'only a suspended AMR task can be reassigned'
                if t.carrying:
                    return False, 'food/dishes already loaded on the AMR: cannot hand over, remake required'
                # [수정 2026-12-16] 작업 지시 66: 도착 문구를 보이던 중 보류된
                # 안내는 손님이 이미 자리에 있으므로 처음부터 다시 하지 않음
                if ('event', 'ARRIVED') in t.phases[:t.pi]:
                    return False, ('손님이 이미 자리에 도착함: 재시도'
                                   '(RETRY_TASK)나 취소(CANCEL_TASK)를 하세요.')
                old = self.robots.get(t.robot_id)
                # [수정 2026-12-23] 작업 지시 99: 묶인 로봇은 남은
                # 접시를 이어 감
                if old and self._bundle_drop(old, t, 'reassigned'):
                    old = None
                if old:
                    old.task = None
                    # [수정 2026-12-14] 작업 지시 53(T-121)
                    self._block_clear(old, 'reassigned')
                    # [수정 2026-12-01] T-69: 실측 지도에서도 홈으로
                    self._release(old, t.id, 'reassigned')
                t.robot_id, t.state, t.pi, t.reason = '', 'PENDING', 0, ''
                self._event(t, 'REASSIGNED')
                return True, 'task returned to the queue'
            # [수정 2026-12-11] 작업 지시 48 D(R05-13·14, T-114): 안내 임무의
            # 테이블 바꾸기(SET_GUIDE_TABLE, _set_guide_table, RETABLED 이벤트)
            # 삭제. 배정 테이블에 사람이 있으면 Central Control 이 관리자
            # 알람만 냄. 이 명령은 이제 unknown command
            if cmd == 'CANCEL_TASK':  # 임무 취소, 로봇은 복귀
                t = self.tasks[target]
                if t.state in ('DONE', 'CANCELED'):
                    return False, 'task already finished'
                r = self.robots.get(t.robot_id)
                t.state = 'CANCELED'
                self._event(t, 'CANCELED', arg)
                # [수정 2026-12-23] 작업 지시 99: 묶인 임무 하나만 취소하면 남은
                # 접시는 이어 감(실은 채 취소한 접시는 예전처럼 쟁반에 남음)
                if r and self._bundle_drop(r, t, 'canceled'):
                    return True, 'task canceled'
                if r and r.task is t:
                    r.task = None
                    self._block_clear(r, 'canceled')  # [수정 2026-12-14] T-121
                    if not r.estop:
                        if r.route:
                            self._stop_route(r)
                        # [수정 2026-12-01] T-69 A-1: 실측 지도에서도 홈으로.
                        # 이동 명령(MOVE) 취소는 예전처럼 그 자리에 남음
                        if not (self.graph.map_id and t.type == 'MOVE'):
                            self._release(r, t.id, 'canceled')
                        else:
                            # [수정 2026-12-01] 작업 지시 24 F3: 남은 대기
                            # 목적지(계획 실패 재시도·비켜 선 뒤 이동)를
                            # 지움. 전에는 길이 열리면 취소된 목적지로
                            # 다시 출발했음(R16-01 의 MOVE 잔여분)
                            r.pending_goal = None
                            r.yield_to = r.yield_from = ''
                return True, 'task canceled'
        except KeyError as e:
            return False, f'unknown target {e}'
        return False, f'unknown command {cmd}'

    # ------------------------------------------------------------------ cooking cell
    def _recipe(self, menu):
        """메뉴의 조리 공정 목록을 만든다(시간은 cook_time_scale 로 나눔).

        공정: ('acq', 자원) 한꺼번에 잡기, ('line', 자원) 마스터의 주문 큐에 서기(받는 곳 칸만 기다림), ('rel', 자원) 놓기,
        ('arm', 'A'|'B'|'CELL', 작업, 초), ('timer', 초, 이름), ('doneness',)
        익힘 판정, ('ready', 받는 곳). 'SLOT:' 자원은 받는 곳 한 칸.
        """
        s = self.cook_scale
        fry = [('acq', {'ARM_A', 'FRYER'}), ('arm', 'A', 'LOAD_BASKET', 3.0), ('arm', 'A', 'DROP_IN_FRYER', 2.0),
               ('rel', {'ARM_A'}), ('timer', 600.0 / s, 'FRYING'), ('doneness',)]
        # [수정 2026-12-21] 사용자 지시: FRIED 를 마스터 셀 작업 하나(COOK_FRIED_CHICKEN)로
        # 보냄. 마스터가 fry_time 대기 → aa85 튀김 전체(바구니·익힘 확인·담기·인계 자리) →
        # aa1f 이송까지 맡음. 관제 FRYING 타이머·익힘(I/F 38) 대기·재튀김은 이 공정에서 뺌.
        # I/F 29·30·37·38, 05a·05p, DB 설계 갱신 필요. 예전 공정은 아래 주석
        #   fry + [('acq', {'ARM_A', 'SLOT:FRY_PICKUP'}), ('arm', 'A', 'LIFT_DRAIN', 3.0),
        #   ('arm', 'A', 'PLATE', 3.0), ('arm', 'A', 'PLACE_HANDOFF', 2.0),
        #   ('rel', {'ARM_A', 'FRYER'}), ('ready', 'FRY_PICKUP')]
        if menu == 'FRIED':
            # [수정 2026-12-22] 사용자: 볶음밥과의 순서는 마스터가 정함 → 관제는 ARM_A 를 기다리지 않고 보냄
            return [('line', {'ARM_A', 'FRYER', 'SLOT:FRY_PICKUP'}),
                    ('arm', 'CELL', FRY_JOB, FRY_CELL_SEC),
                    ('rel', {'ARM_A', 'FRYER'}), ('ready', 'FRY_PICKUP')]
        if menu == 'SEASONED':
            return fry + [('acq', {'ARM_A', 'ARM_B', 'WOK', 'SLOT:WOK_PICKUP'}), ('arm', 'A', 'LIFT_DRAIN', 3.0),
                          ('arm', 'A', 'TO_WOK', 3.0), ('rel', {'ARM_A', 'FRYER'}), ('arm', 'B', 'ADD_SAUCE', 2.0),
                          ('arm', 'B', 'STIR_FRY', 60.0 / s), ('arm', 'B', 'PLATE', 3.0), ('arm', 'B', 'PLACE_HANDOFF', 2.0),
                          ('rel', {'ARM_B', 'WOK'}), ('ready', 'WOK_PICKUP')]
        # [수정 2026-12-01] 작업 지시 20: 양팔 조리 셀 공정(양팔 조리 기획
        # 4.3절 권장안). 웍 팔 B 와 웍을 잡고 볶다가, 오른팔 A 는 젓기·담기·
        # 내놓기 때만 잡음(그동안 튀김 주문이 A 를 쓸 수 있음). 셀 작업
        # ('arm', 'CELL', ..)은 arm_id cook_cell 로 Master 에 가며 Master 가
        # 두 팔 하위 작업으로 풂(시간은 Master 의 동작 계획이 정해 0 을 보냄).
        # 맨 앞 A ADD_INGREDIENTS 는 뺌: 셀 작업 목록(4.2절)에 없고 실물
        # 구동부에 자세가 없어 NO_POSE 로 실패함
        # [수정 2026-12-04] 정정 3(사용자·기획 확정): 공정 단계마다 작업
        # 하나(I/F v0.3 29번). 웍질 1 → 젓기(셀, 두 팔 타이밍은 Master 시간표)
        # → 웍질 2 → 담기 → 내놓기. 오른팔 A 는 젓기·담기·내놓기 때만 잡아
        # 웍질 동안 다른 주문(튀김)이 씀(정정 1 의 셀 STIR_FRY 묶음은 폐기)
        # [수정 2026-12-10] 볶음밥(셀 공정) = 젯코봇 도구 동작 「볶음밥 22」
        #   통째 하나(셀 작업 COOK_FRIED_RICE, 두 팔·자세 50개, 도구 미리보기
        #   약 100초). Master 가 config/cell_motions.yaml 로 풀어 자세마다 그
        #   팔에 보냄. 두 팔·웍을 처음부터 끝까지 잡음. 계획 시간 100초는
        #   팔 작업 시간 제한(3배 = 300초)에만 썼음. [수정 2026-12-24] 제한을 없앰
        # [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 조건 삭제(늘
        # 셀 공정). 계획 시간은 cell_cook_sec(기본 100초, 모의 fast 15초)
        # [수정 2026-12-23] 사용자: 볶음밥은 한 건을 한 번만 보냄(12-22 에 둘로 나눴던 것을 되돌림)
        if menu == 'FRIED_RICE':
            return [('line', {'ARM_A', 'ARM_B', 'WOK', 'SLOT:WOK_PICKUP'}),
                    ('arm', 'CELL', RICE_JOB, self.cell_cook_sec),
                    ('rel', {'ARM_A', 'ARM_B', 'WOK'}),
                    ('ready', 'WOK_PICKUP')]
        # [수정 2026-12-11] 작업 지시 48 E(T-115): 예전 5단계 볶음밥 공정
        # (COOK_FRIED_RICE_STEPS = True 일 때) 삭제
        # [수정 2026-12-11] 작업 지시 47 C-10(T-109): 예전 한 팔 볶음밥 공정
        # (오른팔 ADD_INGREDIENTS → 웍 팔 STIR_FRY·PLATE·PLACE_HANDOFF) 삭제.
        # cook_cell 스위치가 꺼져 있을 때(가상 매장·벤치)만 쓰던 공정
        raise ValueError(f'unknown menu {menu}')

    # ---- [수정 2026-12-05] 작업 지시 35 C: 조리 팔 대기 자세 복귀 ----

    def _recovering(self) -> list:
        """지금 복귀 중인 조리 팔 이름(RECOVER_ORDER 순)."""
        return [a for a in RECOVER_ORDER
                if self.arm_recover.get(a, {}).get('state') == 'RUNNING']

    def _recover_block(self, arm: str) -> str:
        """그 팔을 지금 복귀시킬 수 없는 이유('' 면 가능).

        Args:
            arm: cook_arm_a 또는 cook_arm_b.

        Returns:
            거절 이유 문구.
        """
        if arm in self._recovering() or arm in self.recover_queue:
            return f'{arm} 복귀 중'
        # [수정 2026-12-11] 작업 지시 47 C-6(T-109): 다른 팔이 작업 중이면
        # 거절(두 팔 간섭 검사가 없음). ALL 의 순서 복귀는 앞 팔이 끝난 뒤
        for other in RECOVER_ORDER:
            if other == arm:
                continue
            rep = self._arm_report(other)
            busy = any(j.busy and j.arm == other for j in self.cook_jobs)
            if busy or (rep and rep['job'] and rep['job'] != 'IDLE'):
                return f'{other} 작업 중: 다른 팔 작업이 끝난 뒤 다시'
        # [수정 2026-12-23] 마스터의 주문 큐에 보낸 조리('line')는 여기서 막지 않음: 큐에서 기다리기만
        # 해도 busy·IN_PROGRESS 라 멈춘 두 팔의 복귀가 거절됐음. 조리 중이면 마스터가 거절함
        lined = {j.task.id for j in self.cook_jobs
                 if j.ops and j.ops[0][0] == 'line'}
        for j in self.cook_jobs:
            if (j.busy and j.task.id not in lined
                    and j.arm in (arm, COOK_ARM_IDS['CELL'])):
                return f'{arm} 작업 중({j.task.id} {j.label})'
        owner = self.res_owner.get(RECOVER_RES[arm])
        t = self.tasks.get(owner) if owner else None
        if t is not None and t.state == 'IN_PROGRESS' and t.id not in lined:
            return f'{arm} 를 잡은 조리 {t.id} 진행 중(보류·취소 뒤 가능)'
        rep = self._arm_report(arm)
        if rep and rep['job'] and rep['job'] != 'IDLE':
            return f'{arm} 작업 {rep["job"]} 보고 중'
        return ''

    def _arm_recover(self, target: str, note: str = '') -> tuple:
        """ARM_RECOVER: 조리 팔을 대기 자세(base)로 되돌린다.

        팔이 작업 중이 아니고, 그 팔을 잡은 COOK 이 진행 중(IN_PROGRESS)이
        아닐 때만(보류·없음). 전체 정지 중에는 거절. ALL 이면 오른팔
        (cook_arm_a) 먼저, 성공한 뒤 웍 팔(cook_arm_b). 보류된 COOK 은 복귀
        뒤에도 보류 그대로(자동 재개 없음).

        Args:
            target: cook_arm_a, cook_arm_b 또는 ALL.
            note: 기록에 남길 메모.

        Returns:
            (성공 여부, 메시지).
        """
        # 가상 매장(proto)은 cooking 값과 무관하게 조리 팔 대역이 있음
        # (COOK 접수와 같은 기준)
        if self.graph.map_id and not self.cooking:
            return False, '조리(cooking)가 꺼져 있음'
        if self.all_stopped:
            msg = '전체 정지 중: 전체 재개(RESUME ALL)를 먼저 하세요.'
            self.io.log('CMD_REJECT', robot_id=target, result='ARM_RECOVER',
                        reason=msg)
            return False, msg
        arms = (list(RECOVER_ORDER) if target.upper() == 'ALL'
                else [target])
        if any(a not in RECOVER_RES for a in arms):
            return False, f'unknown arm: {target}'
        why = [w for w in (self._recover_block(a) for a in arms) if w]
        if why:
            msg = '팔 복귀 거절: ' + '; '.join(why)
            self.io.log('CMD_REJECT', robot_id=target, result='ARM_RECOVER',
                        reason=msg)
            return False, msg
        self.recover_queue = arms[1:]
        self._recover_start(arms[0], note)
        rest = f', 다음 {", ".join(arms[1:])}' if arms[1:] else ''
        return True, f'팔 복귀 시작: {arms[0]}{rest}'

    def _recover_start(self, arm: str, note: str = '') -> None:
        """팔 하나에 RECOVER 작업을 보낸다."""
        self.arm_recover[arm] = dict(state='RUNNING', reason='', t=self.now)
        self.io.arm_job(arm, RECOVER_TASK + arm, 'RECOVER', RECOVER_SEC,
                        {'note': note})
        self.io.log('ARM_RECOVER', robot_id=arm, result='START', reason=note)

    def _recover_result(self, arm: str, task_id: str, success: bool,
                        reason: str) -> None:
        """복귀 결과를 반영하고, 성공이면 다음 팔을 보낸다."""
        cur = self.arm_recover.get(arm)
        if not cur or cur['state'] != 'RUNNING' \
                or task_id != RECOVER_TASK + arm:
            return
        cur.update(state='OK' if success else 'FAIL',
                   reason='' if success else (reason or 'ARM_FAIL'),
                   t=self.now)
        self.io.log('ARM_RECOVER', robot_id=arm,
                    result='OK' if success else 'FAIL', reason=cur['reason'])
        if not success:
            self._recover_skip(f'{arm} {cur["reason"]}')
            return
        if self.recover_queue:
            self._recover_start(self.recover_queue.pop(0))

    def _recover_skip(self, why: str) -> None:
        """남은 복귀 순서를 버린다(앞 팔 실패·전체 정지)."""
        for arm in self.recover_queue:
            self.arm_recover[arm] = dict(state='SKIPPED', reason=why,
                                         t=self.now)
            self.io.log('ARM_RECOVER', robot_id=arm, result='SKIPPED',
                        reason=why)
        self.recover_queue = []

    def _recover_tick(self) -> None:
        """결과가 RECOVER_WAIT 넘게 없는 복귀는 취소하고 실패로 친다."""
        for arm in self._recovering():
            if self.now - self.arm_recover[arm]['t'] > RECOVER_WAIT:
                self.io.cancel_arm(arm)
                self._recover_result(arm, RECOVER_TASK + arm, False,
                                     'NO_RESULT')

    # [수정 2026-12-11] 작업 지시 47 C-9(T-109): 신규
    def _cook_order(self) -> list:
        """이번 tick 에 공정을 진행할 조리 작업 순서.

        다음 공정이 자원 잡기인 작업 중 오른팔(ARM_A)만 잡는 것(튀김)을
        두 팔(ARM_A·ARM_B)을 잡는 것(볶음밥)보다 먼저 본다. 두 팔 공정이
        COOK_TWO_ARM_MAX_WAIT 넘게 기다렸으면 그 공정을 맨 앞에. 같은
        순위는 들어온 순서(안정 정렬).

        Returns:
            CookJob 목록(cook_jobs 의 복사본).
        """
        # [수정 2026-12-23] 작업 지시 99 보충 2:
        # 묶기 대기 로봇 몫 칸을 쓸 조리를 맨 앞
        held = set().union(*self._bundle_slot_hold().values())

        def rank(j: CookJob) -> int:
            # [수정 2026-12-23] 줄 서기(line) 공정도 칸 몫 순위를 봄
            if j.busy or j.pc >= len(j.ops) or j.ops[j.pc][0] not in (
                    'acq', 'line'):
                return 2
            if j.task.id in held:
                return -1
            if j.ops[j.pc][0] == 'line':
                return 2
            arms = j.ops[j.pc][1] & {'ARM_A', 'ARM_B'}
            if arms == {'ARM_A', 'ARM_B'}:
                waited = (self.now - j.acq_wait
                          if j.acq_wait is not None else 0.0)
                return 0 if waited > COOK_TWO_ARM_MAX_WAIT else 3
            return 1 if arms == {'ARM_A'} else 2
        return sorted(self.cook_jobs, key=rank)

    # [수정 2026-12-22] 신규
    def _held_by_other(self, names) -> bool:
        """names 의 자원을 마스터의 주문 큐에 서지 않는 조리(양념)가 쥐고 있는지."""
        ids = {j.task.id for j in self.cook_jobs if j.ops[0][0] != 'line'}
        return any(self.res_owner.get(x) in ids for x in names)

    # [수정 2026-12-17] 작업 지시 72: 신규
    def _cook_left(self, j: CookJob) -> float:
        """조리가 끝날 때까지 남은 예상 시간(초). 시작 전이면 INF.

        남은 공정 시간의 합이라 자원을 기다리는 시간과 재튀김은 들어 있지
        않다(실제로는 늦어질 수 있음).
        """
        if j.pc == 0:
            return INF
        left = 0.0
        for i, op in enumerate(j.ops[j.pc:]):
            if op[0] == 'arm':
                done = self.now - j.op_at if i == 0 and j.busy else 0.0
                left += max(0.0, op[3] - done)
            elif op[0] == 'timer':
                left += (max(0.0, j.until - self.now)
                         if i == 0 and j.until else op[1])
        return left

    def _cook_soon(self, j: CookJob) -> None:
        """끝날 때가 가까운 조리를 한 번 알린다(READY_SOON)."""
        if (self.serve_lead_sec > 0 and self.graph.queue and not j.soon
                and j.task.state == 'IN_PROGRESS'
                and self._cook_left(j) <= self.serve_lead_sec):
            j.soon = True
            self._event(j.task, 'READY_SOON')

    def _cook_tick(self):
        """조리 작업마다 공정을 진행한다(한 번에 즉시 끝나는 공정 최대 8개)."""
        # [수정 2026-12-05] 작업 지시 35 C: 복귀 결과가 너무 늦으면 실패
        self._recover_tick()
        # [수정 2026-12-11] 작업 지시 47 C-9(T-109): 오른팔만 잡는 공정 먼저
        # [수정 2026-12-23] 작업 지시 99 보충 2:
        # 묶기 대기 로봇 몫 칸, 연달아 조리할 주문
        hold = self._bundle_slot_hold()
        lead = self._cook_lead()
        for j in self._cook_order():
            t = j.task
            # [수정 2026-12-01] 작업 지시 24 F1: 취소된 COOK 의 팔 작업이
            # 아직 돌면 취소를 보내고, 결과(또는 COOK_CANCEL_WAIT)까지 팔을
            # 놓지 않음. 전에는 자원만 풀어 다음 COOK 이 움직이는 팔에 새
            # 목표를 보낼 수 있었음
            if t.state == 'CANCELED' and j.busy:
                if j.cancel_at is None:
                    j.cancel_at = self.now
                    self.io.cancel_arm(j.arm, t.id)
                    self.io.log('COOK_CANCEL', task_id=t.id,
                                order_id=t.order_id, robot_id=j.arm,
                                result=j.label)
                elif self.now - j.cancel_at > COOK_CANCEL_WAIT:
                    j.busy = False
                    self.io.log('COOK_CANCEL', task_id=t.id,
                                order_id=t.order_id, robot_id=j.arm,
                                result='FAIL', reason='no cancel result')
                if j.busy:
                    continue
            # [수정 2026-12-05] 작업 지시 32 R05-07: 전체 정지로 취소한 팔
            # 작업의 결과가 COOK_CANCEL_WAIT 넘게 없으면 팔을 놓음(정지 목록에
            # 든 구동부·Master 는 스스로 섬, T-80·T-82). 그 뒤 RETRY_TASK 가능
            if (t.state == 'SUSPENDED' and t.reason == 'E_STOP' and j.busy
                    and j.cancel_at is not None
                    and self.now - j.cancel_at > COOK_CANCEL_WAIT):
                j.busy = False
                self.io.log('COOK_STOP_WAIT', task_id=t.id,
                            order_id=t.order_id, robot_id=j.arm,
                            result='FAIL', reason=f'{j.label} no stop result')
            # [수정 2026-12-01] 작업 지시 24 F7: 조리 팔 작업 결과가 제한
            # 시각까지 오지 않으면 취소하고 보류(SUSPENDED, 관리자 알람)
            if (t.state == 'IN_PROGRESS' and j.busy and j.deadline
                    and self.now > j.deadline):
                self.io.cancel_arm(j.arm, t.id)
                j.busy = False
                t.state, t.reason = 'SUSPENDED', 'ARM_TIMEOUT'
                self.io.log('COOK_TIMEOUT', task_id=t.id,
                            order_id=t.order_id, robot_id=j.arm,
                            result=j.label, reason='ARM_TIMEOUT')
                self._event(t, 'SUSPENDED', t.reason)
                continue
            # [수정 2026-12-05] 작업 지시 28 6번: 전체 비상 정지 중에는 새
            # 조리 공정을 시작하지 않음(새로 받은 COOK 도)
            if self.all_stopped and t.state == 'IN_PROGRESS':
                continue
            if t.state != 'IN_PROGRESS':
                if t.state in ('CANCELED', 'DONE'):
                    # 잡은 팔·조리기를 풂(_cook_release 는 SLOT: 자원은 놓지
                    # 않음)
                    self._cook_release(j, set(self.res_owner))
                    # [수정 2026-12-05] 작업 지시 28 1번(R16-05): 취소된
                    # COOK 이 잡은 받는 곳 칸을 돌려줌. 내놓기를 보낸 뒤면
                    # 접시가 놓였을 수 있어 칸을 그대로 두고 기록만 함
                    if t.state == 'CANCELED':
                        self._cook_return_slots(j)
                    self.cook_jobs.remove(j)
                continue
            for _ in range(8):                              # advance through instant ops
                if j.busy or j.pc >= len(j.ops):
                    break
                op = j.ops[j.pc]
                if op[0] == 'acq':                          # all-or-nothing: never wait while holding an arm
                    arms = {x for x in op[1] if not x.startswith('SLOT:')}
                    slots = [x[5:] for x in op[1] if x.startswith('SLOT:')]
                    # [수정 2026-12-11] 작업 지시 47 C-9(T-109): 기다린 시각
                    if j.acq_wait is None:
                        j.acq_wait = self.now
                    # [수정 2026-12-22] 줄 선 셀 조리가 있으면 끝날 때까지 자원을 잡지 않음
                    if any(o is not j and o.pc > 0 and o.ops[0][0] == 'line'
                           for o in self.cook_jobs):
                        break
                    if any(self.res_owner[a] not in (None, t.id) for a in arms) or \
                       any(self.slots[s] >= self.slot_cap for s in slots):
                        break
                    # [수정 2026-12-23] 작업 지시 99 보충 2:
                    # 기다리는 로봇 몫 칸을 남기고,
                    # 덧붙임: 다른 주문이 끼어들지 않음(묶기 켬일 때만)
                    if (self._slot_held(t, slots, hold)
                            or (j.pc == 0 and self._cook_blocked(t, lead))):
                        break
                    # [수정 2026-12-05] 작업 지시 35 C: 복귀 중인 팔은 잡지 않음
                    if any(RECOVER_RES[x] in arms for x in self._recovering()):
                        break
                    j.acq_wait = None
                    for a in arms:
                        self.res_owner[a] = t.id
                    for s in slots:
                        self.slots[s] += 1
                    # [수정 2026-12-05] 작업 지시 28 1번: 잡은 칸을 기억
                    j.slots.extend(slots)
                    if j.pc == 0:
                        j.label = 'COOKING'
                        self._event(t, 'COOKING')
                    j.pc += 1
                elif op[0] == 'line':
                    # [수정 2026-12-22] 사용자: 조리 순서는 마스터가 온 순서대로 정함 → 셀 조리끼리는 팔·조리기를
                    # 기다리지 않고 보냄. 받는 곳 칸과, 셀이 아닌 조리(양념)가 쥔 자원만 기다림
                    slots = [x[5:] for x in op[1] if x.startswith('SLOT:')]
                    if (any(self.slots[s] >= self.slot_cap for s in slots)
                            or self._held_by_other(op[1])):
                        break
                    # [수정 2026-12-23] 작업 지시 99 보충 2: 줄 서기(line)도
                    # 자원 잡기(acq)와 같이 기다리는 로봇 몫 칸을 남기고
                    # 다른 주문이 끼어들지 않게 함(병합 뒤 검사가 빠졌음)
                    if (self._slot_held(t, slots, hold)
                            or self._cook_blocked(t, lead)):
                        break
                    for s in slots:
                        self.slots[s] += 1
                    j.slots.extend(slots)
                    j.label = 'COOKING'
                    self._event(t, 'COOKING')
                    j.pc += 1
                elif op[0] == 'rel':  # 자원 놓기
                    self._cook_release(j, op[1])
                    j.pc += 1
                elif op[0] == 'arm':  # 조리 팔 작업(끝나면 on_arm_result)
                    # [수정 2026-12-05] 작업 지시 35 C: 그 팔(셀이면 두 팔)이
                    # 복귀 중이면 기다림(이미 잡은 자원으로 보내지 않게)
                    want = (RECOVER_ORDER if op[1] == 'CELL'
                            else (COOK_ARM_IDS[op[1]],))
                    if set(want) & set(self._recovering()):
                        break
                    # [수정 2026-12-22] 멈춘 다른 셀 조리가 있으면 사람이 정리(재시도·취소)할 때까지 보내지 않음
                    # (전에는 ARM_A 를 쥐고 있어 막혔음). 취소를 보내고 멈춘 답을 기다리는 중이어도 같음
                    if op[1] == 'CELL' and any(
                            o is not j and o.task.state != 'IN_PROGRESS'
                            and o.pc < len(o.ops) and o.ops[o.pc][:2] == ('arm', 'CELL')
                            for o in self.cook_jobs):
                        break
                    if j.ops[0][0] == 'line':
                        if self._held_by_other(j.ops[0][1]):
                            break
                        for x in j.ops[0][1]:      # 빈 자원에 이름을 적음(화면·팔 복귀 판단용)
                            if self.res_owner.get(x, '') is None:
                                self.res_owner[x] = t.id
                    j.busy, j.label = True, op[2]
                    j.op_at = self.now  # [수정 2026-12-17] 작업 지시 72
                    params = {'cook_task_id': t.id, 'menu': t.menu}
                    if op[2] in ('DROP_IN_FRYER', 'COOK_FRIED_CHICKEN'):
                        params['fry_time'] = FRY_UNSCALED_SEC / self.cook_scale
                    # [수정 2026-12-01] 작업 지시 20: 셀 작업은 cook_cell
                    arm_id = COOK_ARM_IDS[op[1]]
                    # [수정 2026-12-01] 작업 지시 24 F1·F7: 취소·시간 제한용
                    j.arm, j.cancel_at = arm_id, None
                    # [수정 2026-12-05] 작업 지시 28 1번: 내놓기를 보냄
                    # [수정 2026-12-21] 셀 튀김은 작업 안에서 인계 자리에 접시를 놓으므로 보낸 뒤
                    # 취소되면 접시가 있을 수 있음 → PLACE_HANDOFF 와 같이 칸 유지
                    if op[2] in ('PLACE_HANDOFF', 'COOK_FRIED_CHICKEN'):
                        j.placed = True
                    # [수정 2026-12-24] 셀 조리(볶음밥·튀김)는 관제 시간 제한을 두지 않음
                    # (관제 담당 요청): 볶음밥 중간에 끼운 튀김 시간까지 세어 300초에
                    # 멀쩡한 조리가 ARM_TIMEOUT 으로 취소됐음. 동작마다의 제한은 마스터가 봄.
                    # 전: max([self.now] + 앞 조리의 제한 시각) + max(120, 3 × 계획) (+ 튀김 대기)
                    if op[1] == 'CELL':
                        j.deadline = 0.0     # 0 = 검사하지 않음
                    else:
                        j.deadline = self.now + max(
                            COOK_ARM_TIMEOUT_MIN,
                            COOK_ARM_TIMEOUT_FACTOR * op[3])
                    self.io.arm_job(arm_id, t.id, op[2], op[3], params)
                    self.io.log('COOK_STEP', task_id=t.id,
                                order_id=t.order_id, robot_id=arm_id,
                                result=op[2])
                elif op[0] == 'timer':  # 튀김 등 시간 대기
                    if j.until == 0.0:
                        j.until, j.label = self.now + op[1], op[2]
                        self.io.log('COOK_STEP', task_id=t.id, order_id=t.order_id, result=op[2], reason=f'{op[1]:.1f}s')
                        break
                    if self.now < j.until:
                        break
                    j.until = 0.0
                    j.pc += 1
                elif op[0] == 'doneness':  # 익힘 판정(5초 안에 없으면 완료)
                    if not self.use_doneness:
                        j.pc += 1
                        continue
                    if j.wait_doneness_since is None:
                        j.wait_doneness_since, j.label = self.now, 'DONENESS_CHECK'
                    d = self.doneness.get(t.id)
                    fresh = d and d[1] >= j.wait_doneness_since
                    if not fresh and self.now - j.wait_doneness_since < 5.0:
                        break
                    decision = d[0] if fresh else 'DONE'           # AI server silent: degrade to timer only
                    self.io.log('DONENESS', task_id=t.id, order_id=t.order_id, result=decision,
                                reason='ai' if fresh else 'timeout_fallback')
                    j.wait_doneness_since = None
                    if decision == 'UNDERCOOKED' and j.retries < 2:
                        j.retries += 1
                        j.ops.insert(j.pc, ('timer', 120.0 / self.cook_scale, f'REFRY_{j.retries}'))
                        continue
                    j.pc += 1
                elif op[0] == 'ready':  # 조리 완료: 받는 곳에 놓임
                    t.state, t.finished_at, j.label = 'DONE', self.now, 'READY'
                    self.io.log('COOK_READY', task_id=t.id, order_id=t.order_id, zone_id=op[1],
                                reason=f'dur={self.now - t.created:.1f}')
                    self._event(t, 'READY', op[1])
                    self.cook_jobs.remove(j)
                    break
            self._cook_soon(j)  # [수정 2026-12-17] 작업 지시 72

    # [수정 2026-12-05] 작업 지시 28 1번(R16-05): 신규
    def _cook_return_slots(self, j: CookJob) -> None:
        """취소된 조리 작업 j 가 잡은 받는 곳 칸을 돌려준다.

        내놓기(PLACE_HANDOFF)를 보낸 뒤 취소됐으면 접시가 받는 곳에 놓였을
        수 있으므로 칸을 그대로 두고 COOK_SLOT_KEPT 를 남긴다(관리자가
        치워야 함). 그 전이면 칸 수를 줄이고 COOK_SLOT_RETURN 을 남긴다.

        Args:
            j: 취소된 조리 작업.
        """
        t = j.task
        for s in j.slots:
            if j.placed:
                self.io.log('COOK_SLOT_KEPT', task_id=t.id,
                            order_id=t.order_id, zone_id=s,
                            reason='canceled after PLACE_HANDOFF')
            else:
                self.slots[s] = max(0, self.slots[s] - 1)
                self.io.log('COOK_SLOT_RETURN', task_id=t.id,
                            order_id=t.order_id, zone_id=s,
                            reason=f'slots={self.slots[s]}')
        j.slots = []

    def _cook_release(self, j, names):
        """작업 j 가 잡은 자원 중 names 에 든 것을 놓는다(SLOT: 제외)."""
        for a in names:
            if not a.startswith('SLOT:') and self.res_owner.get(a) == j.task.id:
                self.res_owner[a] = None

    # ------------------------------------------------------------------ state for UI
    def robot_state(self, r):
        """화면에 보일 로봇 상태 이름(MOVING, SERVING, E_STOP 등).

        Args:
            r: 로봇.

        Returns:
            상태 이름 문자열.
        """
        # [수정 2026-11-20] T-49: 위치를 모르는 로봇(LOCALIZING 등)
        if r.localizing and not r.online:
            return r.localizing
        if r.estop:
            # [수정 2026-11-17] UR-18: 일시 중단은 따로 표시
            return 'PAUSED' if r.paused else 'E_STOP'
        t = r.task
        if t and t.state == 'SUSPENDED':
            return 'SUSPENDED'
        if r.arm_busy:
            return {'LOAD': 'LOADING', 'UNLOAD': 'UNLOADING', 'COLLECT_DISHES': 'COLLECTING',
                    'RETURN_DISHES': 'RETURNING_DISHES'}.get(r.arm_busy, r.arm_busy)
        if t:
            if t.type == 'MOVE':
                return 'MOVING'
            if t.type == 'GUIDE':
                return 'GUIDING' if t.pi >= 2 else 'TO_START'
            if t.type == 'SERVE':
                return 'SERVING' if t.carrying else 'TO_PICKUP'
            return 'TO_DISH_RETURN' if t.carrying else 'TO_TABLE'
        if r.returning or r.route:
            return 'RETURNING'
        if r.node in self.graph.standby_nodes:
            return 'STANDBY'
        return 'CHARGING' if r.charging else 'IDLE'

    def active_grants(self):
        """(robot, task id, plan version, granted index) of every route that holds a permission: the node repeats
        them so that a lost TrafficGrant message cannot leave a robot waiting for ever."""
        return [(r.id, r.task.id if r.task else 'RETURN', r.plan_version, r.granted)
                for r in self.robots.values() if r.route and r.granted > 0 and not r.estop]

    def estopped(self):
        """비상 정지·일시 중단 중인 로봇 id 목록(생존 신호의 정지 목록).

        [수정 2026-12-05] 작업 지시 28 10.2 2·6번: 전체 비상 정지 중이면 조리
        팔 이름(cook_arm_a, cook_arm_b, cook_cell)도 넣어 조리 팔 구동부와
        Master 가 섬(관제가 취소를 보내지 못하는 경우에도).
        """
        out = [r.id for r in self.robots.values() if r.estop]
        if self.all_stopped:
            out += sorted(COOK_ARM_IDS.values())
        return out

    def _off_node(self, r):
        """서 있는 로봇이 노드에서 off_node_dist 넘게 벗어났는지(화면·알람)."""
        return bool(r.online and not r.route and not r.heading
                    and math.dist((r.x, r.y), self.graph.nodes[r.node]) > self.off_node_dist)

    def _arm_job_of(self, arm):
        """Arm job a cooking arm ('A' / 'B') is running right now.

        '' when it stands still.
        """
        for j in self.cook_jobs:
            # [수정 2026-12-01] 작업 지시 20: 셀 작업은 두 팔이 함께 함
            if (j.busy and j.pc < len(j.ops) and j.ops[j.pc][0] == 'arm'
                    and j.ops[j.pc][1] in (arm, 'CELL')):
                return j.ops[j.pc][2]
        return ''

    # [수정 2026-11-20] T-53: 화면의 '남은 거리'. 누적 주행 거리(r.dist)가
    # 아니라 지금 경로의 남은 길이(보고 위치 → 다음 노드 → 경로 끝)
    def _remaining(self, r: Robot) -> float:
        """현재 경로의 남은 거리(m)를 돌려준다.

        Args:
            r: 관제가 보는 로봇.

        Returns:
            보고 위치에서 아직 도착하지 않은 다음 경로 노드까지의 직선 거리와
            그 노드부터 경로 마지막 노드까지의 통로 길이 합. 경로가 없거나
            마지막 노드에 도착했으면 0.
        """
        if not r.route:
            return 0.0
        # idx 는 마지막으로 도착한 경로 칸(-1 이면 route[0] 으로 가는 중)
        k = max(r.idx + 1, 0)
        if k >= len(r.route):
            return 0.0
        nodes = [s.node for s in r.route[k:]]
        rest = sum(self.graph.dist(a, b)
                   for a, b in zip(nodes, nodes[1:], strict=False) if a != b)
        return math.dist((r.x, r.y), self.graph.nodes[nodes[0]]) + rest

    def snapshot(self):
        """화면용 전체 상태(/fms/state 의 JSON).

        Returns:
            알고리즘, 로봇, 최근 임무 40건, 락, 조리 셀, 지표를 담은 dict.
        """
        return {
            'now': self.now,
            'map_id': self.graph.map_id,
            'algorithms': {'scheduler': self.scheduler.name, 'planner': self.planner.name,
                           'schedulers': {k: v.description for k, v in SCHEDULERS.items()},
                           'planners': {k: v.description for k, v in PLANNERS.items()}, 'standby': self.use_standby},
            # [수정 2026-11-17] UR-17~21: paused, fault_since, at_home,
            # available, unavailable_reason, arm 추가. 일시 중단 중에는 로봇이
            # 보고하는 EMERGENCY_STOP(정지 목록에 든 결과)을 오류로 보이지 않음
            'min_battery': self.min_battery,
            # [수정 2026-12-11] 작업 지시 47 B(R10-05, T-108): 낮음 해제 기준
            'battery_resume': self._resume_level(),
            'robots': [{'id': r.id, 'state': self.robot_state(r), 'node': r.node, 'heading': r.heading,
                        'device': device_state.mobile_state(self.robot_state(r), r.online,
                                                            error='' if r.paused else r.error),
                        'error': '' if r.paused else r.error,
                        'paused': r.paused, 'fault_since': dict(r.fault_since),
                        # [수정 2026-12-17] 작업 지시 78(T-139)
                        'incident': r.id in self.inc.items,
                        'restart_wait': r.restart is not None,
                        'at_home': r.node == r.home and not r.heading and not r.route,
                        'available': self._available(r),
                        'unavailable_reason': self._unavailable_reason(r),
                        'arm': self._serving_arm(r), 'off_node': self._off_node(r), 'yield_to': r.yield_to or r.yield_note,
                        'x': r.x, 'y': r.y, 'yaw': r.yaw, 'battery': round(r.battery, 1), 'charging': r.charging,
                        # [수정 2026-12-17] 작업 지시 81(T-137): 로봇이 앞의
                        # 로봇을 알아보는 데 씀. 위치를 받은 뒤 지난 시간(초),
                        # 믿어도 되는지(사고로 밀리거나 들린 로봇은 아님)
                        'pose_age': round(self.now - r.last_status, 2),
                        'pose_ok': (r.online and not r.localizing
                                    and r.error != 'SENSOR_ERROR'
                                    and r.id not in self.inc.items),
                        # [수정 2026-12-11] 작업 지시 47 B(R10-05, T-108):
                        # 원값(battery 는 판단값)과 배터리 낮음 상태
                        'battery_raw': round(r.battery_raw, 1),
                        'battery_low': r.batt_low,
                        # [수정 2026-12-14] 작업 지시 52(T-120): 관제 판단
                        # 충전, 판단값 고정 여부
                        'charge_judged': r.charge_judged,
                        # [수정 2026-12-14] 작업 지시 53(T-121): 길 막힘 알람
                        # 경과 초(None = 아님)
                        'path_blocked': (round(self.now - r.blk_alarm_since, 1)
                                         if r.blk_alarm_since is not None
                                         else None),
                        'battery_frozen': r.batt_frozen is not None,
                        'task': r.task.id if r.task else '', 'task_type': r.task.type if r.task else '',
                        # [수정 2026-12-23] 작업 지시 99: 쟁반의
                        # 임무(지금 임무 + 함께 실은 임무), 조리대에서
                        # 남은 접시를 기다린 시간(초, None = 아님)
                        'tray': [x.id for x in self._tray(r)],
                        'bundle_wait': (
                            round(self.now - r.bundle_since, 1)
                            if r.bundle_since is not None else None),
                        # [수정 2026-12-23] 작업 지시 99 보충 2
                        'bundle_stuck': r.bundle_stuck,
                        'carrying': bool(r.task and r.task.carrying), 'plan_version': r.plan_version,
                        'blocked_by': r.blocked_by if r.wait_since is not None else '', 'online': r.online,
                        'route': [s.node for s in r.route[max(r.idx, 0):]] if r.route else [],
                        # [수정 2026-11-20] T-53: remaining = 현재
                        # 경로의 남은 거리(m). dist 는 누적 주행 거리
                        # (벤치 지표, 화면 '누적 주행 거리' 항목)
                        'remaining': round(self._remaining(r), 2),
                        'dist': round(r.dist, 2)} for r in self.robots.values()],
            'tasks': [{'id': t.id, 'type': t.type, 'state': t.state, 'robot': t.robot_id, 'table': t.table_id,
                       'menu': t.menu, 'visit': t.visit_id, 'order': t.order_id, 'item': t.item_id,
                       'reason': t.reason,
                       'age': round(self.now - t.created, 1),
                       'carrying': t.carrying,
                       # [수정 2026-12-23] 작업 지시 99: 쟁반 칸
                       'tray_slot': t.tray_slot}
                      for t in list(self.tasks.values())[-40:]],
            'locks': dict(self.locks),
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 로봇과 막은 구역
            'incident': self.inc.state(),
            # [수정 2026-12-17] 작업 지시 72: 조리대 차례와 줄
            'counter_queue': self.cq.state(),
            # [수정 2026-12-05] 작업 지시 28 6번: 전체 비상 정지 중인지
            'all_stopped': self.all_stopped,
            # [수정 2026-12-05] 작업 지시 31 R05-03: 전체 재개 뒤에도 남을 로봇·
            # 보류 임무(화면의 '전체 재개' 버튼 옆 표시)
            'all_stop_kept': self._all_stop_kept(),
            'cooking': {'resources': dict(self.res_owner), 'slots': dict(self.slots),
                        # [수정 2026-12-05] 작업 지시 35 C: 팔 복귀 상태
                        'recover': {a: dict(state=v['state'],
                                            reason=v['reason'],
                                            age=round(self.now - v['t'], 1))
                                    for a, v in self.arm_recover.items()},
                        # [수정 2026-12-01] 작업 지시 24 control B-06: 팔 이름은
                        # COOK_ARM_IDS 표로
                        'arms': {COOK_ARM_IDS[a]: self._cook_arm_device(
                            COOK_ARM_IDS[a], a) for a in 'AB'},
                        # [수정 2026-11-18] W2: v4 조리 작업 상태 state 추가
                        # (step 은 화면이 쓰는 공정 단계 이름이라 그대로 둠)
                        'jobs': [{'task': j.task.id, 'menu': j.task.menu,
                                  'step': j.label, 'state': _cook_state(j),
                                  'order': j.task.order_id,
                                  'retries': j.retries,
                                  # [수정 2026-12-05] 작업 지시 32 R05-05:
                                  # 전체 정지로 보류된 조리의 멈춘·다음 공정
                                  'hold': self._cook_hold_step(j)
                                  if j.task.state == 'SUSPENDED'
                                  and j.task.reason == 'E_STOP' else ''}
                                 for j in self.cook_jobs]},
            'metrics': {k: (round(v, 2) if isinstance(v, float) else v) for k, v in self.m.items()},
        }
