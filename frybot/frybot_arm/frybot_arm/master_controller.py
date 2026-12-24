"""FrybotArm Master Controller: 조리 구역의 창구.

SW 아키텍처 v016: Task Manager --ROS2--> FrybotArm Master Controller
--ROS2--> FrybotArm Controller (A, B).

Task Manager 는 조리 팔 작업을 모두 /frybot_arm/arm_job 으로 보내고,
Master Controller 가 목표의 arm_id 를 보고 해당 팔의 /<arm_id>/arm_job 으로
넘깁니다. 피드백·결과와 취소 요청을 그대로 전달합니다. 실물 구동부
cook_arm_driver 는 취소를 받고, 대역 arm_controller 는 키프레임 하위
작업만 받습니다(그 밖의 작업은 끝까지 감).
팔 A/B 사이의 순서와 자원
(튀김기, 웍) 조율은 지금처럼 Task Manager(fleet_core 의 조리 셀 조율)가
하며, 여기서는 하지 않습니다.

[수정 2026-12-01] 양팔 조리 셀: arm_id = cook_cell 인 셀 작업을 구간별 팔
하위 작업으로 풀어 보내고, 구간의 팔이 모두 끝나야 다음 구간으로 갑니다
(맞추는 점은 Master, 팔끼리는 통신하지 않음). 한 팔이 없거나
(ARM_OFFLINE) 실패·취소되면 다른 팔의 하위 작업을 취소하고 그 사유로
끝냅니다. 한 팔 작업도 자세 파일
(poses_file, config/cook_arm_poses.yaml)에 궤적이 있으면(예: cook_arm_b
PLATE, menu SEASONED = 치킨담기2) 키프레임으로 바꿔 보냅니다(cell_motion).
[수정 2026-12-11] 작업 지시 48 E(T-115): 예전 5단계 볶음밥용 셀 작업
(STIR_ASSIST·PLATE·PLACE_HANDOFF 구간 계획과 젓기 시간표 cell_timelines),
웍 팔 STIR_FRY 웍질 궤적(wok_toss), IK 배치(cell_plan:=ik, choreography·
cook_cell·kinematics)와 파라미터 cell_plan·cell_config 를 지움. 셀 작업은
아래 젯코봇 도구 동작만 받음.
[수정 2026-12-11] 작업 지시 49: 장면 상태 토픽 /frybot_arm/cell_state(그리퍼,
접시·음식 위치)와 그 값을 바꾸던 키프레임 이벤트 처리 삭제(받는 쪽 cell_scene
이 작업 지시 48 에서 지워졌고, 도구 동작에는 이벤트가 없어 값이 바뀌지 않음,
I/F 목록에 없음). 피드백 진행률은 그대로.
[수정 2026-12-11] 작업 지시 47 C-10: cook_cell:=false 때의 예전 동작 설명
삭제(파라미터를 지움). C-5: 바깥에서 받은 작업이 쓰는 팔에 새 작업이 오면
거절(REJECTED, 대기열 없음). 거절 로그에 그 팔을 쓰는 작업을 적음.

[수정 2026-12-10] 젯코봇 도구 동작(config/cell_motions.yaml, cook_cell 과 상관없이
  켜짐): 여기 적힌 셀 작업(예: COOK_FRIED_RICE, COOK_FRIED_CHICKEN, 볶음밥
  조각 PICK_PLATE 등)은 젯코봇 도구에서 만든 동작 파일의 자세 목록을 자세마다
  구간 하나(그 팔만)로 보내고, 하위 작업 params_json 에 play = "steps" 를
  실어 구동부가 자세 하나씩 실행합니다. 설명: frybot_arm/tool_motion.py

[수정 2026-12-19] 통합 3단계 1차, 이름 동작 순서(cell_motions.yaml 의 phases, 지금은
  COOK_FRIED_RICE): 마스터는 어느 팔(aa85·aab4·aa1f)이 무슨 이름 동작을 언제 할지만
  정함. 구간마다 팔별 목록을 동시에 실행하고(한 목록은 순서대로, {wait: 초} 는 앞 동작
  성공 뒤부터), 구간의 팔이 모두 끝나야 다음 구간. 한 팔이 실패하면 다른 팔 동작을
  취소하고 그 사유로 끝냄(자동 복구·재시도 없음). 하위 작업에 speed 를 싣지 않음.
  시작 전 세 팔 READY 확인만 하고 마스터 J6 사전 검사는 하지 않음(사용자 결정).

[수정 2026-12-23] 실패·취소 뒤 복귀: 큐를 멈춰 두고 두 팔에 RECOVER_PLAN 을 물음. 둘 다 빈손·대기 자세면 큐를
  이어 가고, 두 계획이 모두 auto 면 스스로 되돌리고, 아니면 관제의 RECOVER 를 기다림. RECOVER 는 어느 팔로 오든
  두 팔 전체를 cell_motions.yaml 의 recover 순서로 되돌림. 복귀는 목표와 따로 도는 스레드 하나(_Recovery)가 함.
"""
# [수정 2026-12-04] 정정 1: import 묶음을 가이드 순서로(ruff I001, 한 줄씩)
import json
import math

# [수정 2026-12-04] os, get_package_share_directory: 자세 파일 기본 경로
# [수정 2026-12-14] 작업 지시 54(T-122): signal·sys 추가(종료 신호를 직접 받음)
import os
import signal
import sys
import threading
import time
import types

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml
# [수정 2026-12-11] 작업 지시 49: 장면 상태 발행과 함께 DurabilityPolicy·
# QoSProfile·String import 삭제

from frybot_arm import ARM_IDS
from frybot_arm import MASTER_ACTION
# [수정 2026-12-10] 젯코봇 도구 동작(config/cell_motions.yaml)
from frybot_arm.core import action_wait
from frybot_arm.core import cook_order
from frybot_arm import job_params
from frybot_arm.core import joint_motion
from frybot_arm.core import ros_compat
from frybot_arm import tool_motion
from frybot_arm.core import wok_sync
from frybot_arm.arm_motion import JOINTS

# [수정 2026-12-11] 작업 지시 48 E(T-115): 공용 자료형은 cell_types 에서.
# 셀 작업 시간표(TimelineRun)·CELL_JOBS·WOK_JOBS 는 지움
from frybot_arm.cell_types import CELL_ID
from frybot_arm.cell_types import Phase
from frybot_arm.fms_watch import E_STOP
from frybot_arm.fms_watch import FMS_LOST
from frybot_arm.fms_watch import FmsWatch
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import FleetHeartbeat

# 하위 팔의 목표 수락·결과를 기다릴 때 확인 간격(초)
_POLL_SEC = 0.02
# [수정 2026-12-01] 셀 작업 중 팔 액션 서버가 이 시간(초) 넘게 보이지
# 않으면 그 팔이 끊긴 것으로 봄(ARM_OFFLINE)
_OFFLINE_SEC = 1.0
# [수정 2026-12-14] 작업 지시 54(T-122): 노드 종료(SIGINT·SIGTERM)로 멈춘
# 작업의 사유, 종료 신호 뒤 하위 작업 취소·결과를 기다리는 최대 시간(s,
# action_wait 취소 대기 2 s 포함), 이 시간(s) 안에 끝나지 않으면 프로세스를 바로 끝냄
SHUTDOWN_REASON = 'SHUTDOWN'
SHUTDOWN_GRACE_SEC = 3.0
EXIT_LIMIT_SEC = 4.5
# [수정 2026-12-19] 이름 동작 순서에서 상위 params_json 중 하위 작업에 넘기는 값
# (speed·play·keyframes 는 넘기지 않음)
# [수정 2026-12-21] fry_time: 튀김 대기({wait, param: fry_time})에 쓰고 하위 작업에도 실음
NAMED_PASS_KEYS = ('cook_task_id', 'menu', 'fry_time')
# [수정 2026-12-21] 이름 동작별 하위 작업 결과 제한(초). 없으면 result_timeout_sec(300).
# 튀김 전체는 대기 없이 180~210 s(추정)에 접시가 없으면 180 s 더 기다림: 바구니를 쥔
# 구간에 300 s 취소가 나지 않게 관제 제한(420 s)보다 조금 짧게(aa85 탭 권고 12-21)
NAMED_RESULT_SEC = {'MOTION_COOK_FRIED_CHICKEN': 400.0}
# [수정 2026-12-23] 이 사유로 멈춘 뒤에는 스스로 복귀하지 않고 사람의 RECOVER 를 기다림
HARD_STOPS = (E_STOP, FMS_LOST, SHUTDOWN_REASON)
WAIT_RECOVER = 'WAIT_RECOVER'     # 자동 확인 결과: 사람의 RECOVER 를 기다림
WOK_READY = 'MOTION_WOK_STANDBY'     # [수정 2026-12-24] 웍질 앞의 자세 확인. 끊지 않고 이어 가면 필요 없음
RECOVER_MARK = f'두 팔 {cook_order.RECOVER}'     # 복귀가 쥔 팔의 _busy 표시


def wait_sec(item: tuple, params: dict) -> float:
    """[수정 2026-12-21] 이름 동작 순서의 대기 시간(초)을 정한다.

    Args:
        item: ('wait', 초) 또는 ('wait', params 이름, 기본 초).
        params: 셀 작업 params_json 에서 넘긴 값(NAMED_PASS_KEYS).

    Returns:
        params 의 그 값이 양수 유한 숫자면 그 값, 아니면 기본 초.
    """
    if len(item) == 3:
        v = params.get(item[1])
        if (not isinstance(v, bool) and isinstance(v, (int, float))
                and math.isfinite(v) and v > 0):
            return float(v)
    return float(item[-1])


def item_text(item: tuple) -> str:
    """[수정 2026-12-22] 할 일 하나의 로그 문구."""
    if item[0] == 'motion':
        return item[1]
    if item[0] == 'after':
        return f'after {item[1]}+{item[-1]:g}s'
    if item[0] == 'repeat':
        return f'repeat {item[1]} until {item[2]}'
    return f'wait{item[-1]:g}'


def cell_j6_paths(motion):
    """각 팔의 실제 실행 순서를 유지한다. 번호는 그리퍼를 포함한 셀 단계 번호다."""
    paths = {}
    for i, (arm, kind, q) in enumerate(motion['steps'], 1):
        if kind == 'pose':
            # SubJob.to_params가 전송하는 정밀도와 일치시킨다.
            paths.setdefault(arm, []).append((f'step{i}', round(q[5], 3)))
    return paths


# [수정 2026-12-23] 신규
class _Recovery:
    """두 팔 복귀 한 번. _run_lanes·_dispatch 에 목표 핸들 대신 넘긴다.

    마스터의 _recovery 하나가 상태를 나타낸다(모두 _busy_lock 안에서 바꿈).
      진행 중   done 이 꺼짐. 두 팔 표시를 쥠. 온 RECOVER 는 여기에 붙음
      답 대기   done 이 켜지고 hold 가 None. 성공을 관제에 답하기 전. 두 팔 표시를 쥠
      큐 붙잡음 hold 시각까지. 답을 받은 관제가 다음 팔의 RECOVER 를 보낼 때까지 조리를 시작하지 않음
    """

    is_active = False       # 피드백은 내지 않음

    def __init__(self, manual: bool) -> None:
        self.request = ArmJob.Goal(job=cook_order.RECOVER, task_id=cook_order.RECOVER)
        self.manual = manual            # 사람이 RECOVER 를 눌렀는지(아니면 마스터의 자동 확인)
        self.goals = {}                 # 아직 답하지 않은 RECOVER: id → 목표 핸들(실행 콜백 전이면 None)
        self.arms = set()               # 이 복귀에서 성공을 답한 팔
        self.started = self.moved = self.canceled = False
        self.notice = ''                # 복귀 뒤 사람이 치울 것
        self.done, self.reason, self.hold = threading.Event(), '', None

    @property
    def is_cancel_requested(self) -> bool:
        """아직 답하지 않은 목표가 취소됐는지(이미 답한 목표의 취소는 복귀를 끊지 않음)."""
        return self.canceled or any(g.is_cancel_requested for g in tuple(self.goals.values()) if g)


class _Carry:
    """[수정 2026-12-24] 볶음밥이 접시를 놓은 뒤 주걱 구간까지 끊지 않고 이어 가는 웍질 하나.

    접시 구간의 웍 팔 스레드가 다음 구간까지 그대로 돈다. 두 구간이 실패·멈춤 표시(sync)를 함께 써서, 한 팔이
    실패하거나 취소되면 한 구간일 때와 똑같이 두 팔이 모두 멈춘다.
    """

    def __init__(self, gh, arm: str) -> None:
        self.gh, self.arm = gh, arm
        self.sync = [], threading.Lock(), threading.Event()     # _run_lanes 의 failed, lock, halt
        self.thread = None                  # 웍질 스레드(접시 구간이 시작되면 생김)
        self.where = None                   # 이어 간 구간의 (이름, 앞 시간 합)
        self._until, self._decided = None, threading.Event()

    def decide(self, until=None, where=None) -> None:
        """접시를 놓은 뒤 웍질을 어떻게 할지 정한다. until: 이 동작이 끝날 때까지 이어 감, 없으면 하던 묶음까지만."""
        self._until, self.where = until, where
        self._decided.set()

    def holding(self, placed: threading.Event) -> bool:
        """접시는 놓았는데 아직 정하지 않았는지(이때 새 묶음을 시작하지 않음)."""
        return placed.is_set() and not self._decided.is_set()

    def over(self, placed: threading.Event) -> bool:
        """새 묶음 없이 끝낼 때인지."""
        return (placed.is_set() and self._decided.is_set()
                and (self._until is None or self._until.is_set()))

    def finish(self, reason: str = '') -> str:
        """웍질이 끝나기를 기다린다. reason 이 있으면 하던 묶음도 멈춘다. 돌려주는 값: 'OK' 또는 첫 실패 사유."""
        failed, lock, halt = self.sync
        if reason:
            with lock:
                if not failed:
                    failed.append(reason)
                halt.set()
        self.thread.join()
        return failed[0] if failed else 'OK'


class _ArmClient:
    """팔 액션 클라이언트 껍데기. 움직이는 목표를 보내기 직전에 on_move 를 부르고, 구동부가 그 목표를 거절한 것이
    확실하면 on_move 가 준 함수로 되돌린다(응답이 없으면 그대로 둠). RECOVER_PLAN 의 답 'PLAN ...' 은 action_wait 가
    성공('OK ...')으로 보게 바꾼다."""

    def __init__(self, client, on_move) -> None:
        self._client, self._on_move = client, on_move

    def __getattr__(self, name):
        return getattr(self._client, name)

    def send_goal_async(self, goal, feedback_callback=None):
        if goal.job not in (joint_motion.READY_JOB, wok_sync.CHECK, cook_order.RECOVER_PLAN):
            undo = self._on_move(goal)

            def answered(handle):
                if not handle.accepted:
                    undo()
                return handle
            return _Mapped(self._client.send_goal_async(goal, feedback_callback=feedback_callback),
                           'result', answered)
        future = self._client.send_goal_async(goal, feedback_callback=feedback_callback)
        if goal.job != cook_order.RECOVER_PLAN:
            return future
        return _Mapped(future, 'result', lambda handle: _Mapped(
            handle, 'get_result_async', lambda f: _Mapped(f, 'result', _plan_reply)))


class _Mapped:
    """객체의 메서드 하나의 반환값만 바꾸는 껍데기."""

    def __init__(self, obj, method: str, change) -> None:
        self._obj = obj
        setattr(self, method, lambda: change(getattr(obj, method)()))

    def __getattr__(self, name):
        return getattr(self._obj, name)


def _plan_reply(reply):
    """액션 결과 응답의 'PLAN ...' 앞에 'OK ' 를 붙인 사본(그 밖에는 그대로)."""
    res = reply.result
    if not (res.success and res.reason.startswith('PLAN ')):
        return reply
    return types.SimpleNamespace(status=reply.status, result=ArmJob.Result(success=True, reason='OK ' + res.reason))


# [수정 2026-12-11] 작업 지시 49: 장면 상태의 처음 값(cell_types.SCENE0)
# 안내 주석 삭제(장면 상태 발행 삭제)


class ArmMasterController(Node):
    """조리 팔 작업을 받아 팔별 Arm Controller 로 넘기는 노드."""

    # [수정 2026-12-23] 두 팔 복귀 상태(값을 바꿀 때는 _busy_lock 을 잡음)
    _recover_steps = None       # cell_motions.yaml 의 recover. 없으면 RECOVER 를 그 팔에 그대로 넘김
    _cook_off = ''              # recover 설정이 틀린 이유. 있으면 조리와 조리 팔의 RECOVER 를 받아 움직이지 않고 끝냄
    _carry = None               # [수정 2026-12-24] 볶음밥의 접시 구간에서 주걱 구간으로 이어 가는 웍질(_Carry)
    _handoff_from = {}          # cell_motions.yaml 의 handoff_from: 셀 작업 → 인계 자리에 접시가 갈 수 있는 첫 동작
    _recovery = None            # 두 팔 복귀의 상태 하나(_Recovery). 있으면 조리를 시작하지 않음
    _auto_ok = False            # 이번 멈춤에서 스스로 복귀해도 되는지(정지·끊김, 복귀 실패 뒤에는 False)
    _plan_seen = True           # 이번 멈춤에서 두 팔 계획을 한 번 읽었는지
    _clear_first = False        # 사람이 치울 접시가 있음: 다시 누른 RECOVER 가 성공해야 지우고 큐를 이어 감
    _poured = None              # 마지막 볶음밥이 웍을 붓기 시작했는지(None = 모름)
    _check_first = False        # 켜진 뒤(마스터나 구동부) 첫 주문이 오면 두 팔 상태부터 확인함. 주문 전에는 움직이지 않음
    _drivers = None             # 본 적 있는 구동부 액션 서버의 GID. 새 것이면 구동부가 다시 켜진 것(None = 보지 않음)
    _check_at = 0.0             # 다음 자동 확인 시각(time.monotonic)
    _beats = 0                  # 받은 생존 신호 수
    _pause_beat = 0             # 멈췄을 때의 _beats

    def __init__(self) -> None:
        # [수정 2026-11-18] P2: 노드 이름을 실행 파일과 같게
        super().__init__('master_controller')
        p = self.declare_parameter
        # arm_ids: 넘길 팔 목록. server_wait_sec: 팔 액션 서버를 기다릴 시간
        arm_ids = p('arm_ids', list(ARM_IDS)).value
        # [수정 2026-12-18] aa1f 탭: 접시 이송 팔도 Master 를 거침(Task Manager →
        # Master → /jetcobot_aa1f/arm_job, 예: AMR 이 도크에 서면 MOTION_TRANSFER_PLATE).
        # 런치가 arm_ids 를 두 조리 팔로 주어도 더함. 빈 문자열이면 끔
        transfer = p('transfer_arm', joint_motion.TRANSFER_ARM).value
        if transfer and transfer not in arm_ids:
            arm_ids = list(arm_ids) + [transfer]
        self._server_wait = p('server_wait_sec', 2.0).value
        self._accept_sec = p('accept_timeout_sec', 5.0).value
        self._result_sec = p('result_timeout_sec', 300.0).value
        self._ready_sec = p('ready_timeout_sec', 5.0).value
        for seconds in (self._server_wait, self._accept_sec, self._result_sec, self._ready_sec):
            if not math.isfinite(seconds) or seconds <= 0:
                raise ValueError('ArmJob 대기 시간은 유한한 양수여야 합니다.')
        cb = ReentrantCallbackGroup()
        # 팔 이름 -> 그 팔의 /<arm_id>/arm_job 액션 클라이언트
        self._arms = {
            arm_id: ActionClient(self, ArmJob, f'/{arm_id}/arm_job',
                                 callback_group=cb)
            for arm_id in arm_ids}
        # Task Manager 가 보내는 /frybot_arm/arm_job. 취소 요청은 받아 팔에 넘김
        ActionServer(self, ArmJob, MASTER_ACTION,
                     execute_callback=self._execute,
                     goal_callback=self._on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        # [수정 2026-12-05] 작업 지시 28 10.2 2번: 관제 생존 신호 감시. 한 번
        # 받은 뒤 fms_timeout(s, 0 이하면 끊김은 안 봄) 넘게 끊기거나 정지
        # 목록에 팔 이름(또는 cook_cell)이 있으면 하위 작업을 취소하고
        # FMS_LOST·E_STOP 으로 끝냄. 각 팔 구동부도 따로 같은 감시를 함
        self._fms = FmsWatch(float(p('fms_timeout', 3.0).value),
                             list(arm_ids) + [CELL_ID],
                             # [수정 2026-12-17] 작업 지시 71(T-134): 한 번도
                             # 못 받았으면 시작하지 않음(매장 기동에서 켬)
                             p('fms_required', False).value)
        self._fms_warned = False
        self.create_subscription(
            FleetHeartbeat, '/fms/heartbeat',
            lambda m: self._on_beat(m.estop), 10, callback_group=cb)
        # [수정 2026-12-11] 작업 지시 48 E(T-115): IK 안무(_chor)·웍질
        # 상태(_wok_at_hold, _wok_arm)와 파라미터 cell_plan·cell_config 삭제.
        # 한 팔 궤적 작업 계획(_motion)만 남김(실패하면 로그 뒤 키프레임 없이
        # 그대로 넘김)
        # [수정 2026-12-11] 작업 지시 49: 장면 상태(_scene)와 발행 준비
        # (_make_scene_pub) 삭제
        self._poses_file = p('poses_file', '').value
        self._motion = self._setup_motion()
        # [수정 2026-12-11] 작업 지시 47 C-5(T-109): 바깥(관제·send_goal)에서
        # 받은 작업이 쓰는 팔 → 그 작업 설명. 쓰는 팔에 새 작업은 거절(대기열
        # 없음). Master 가 자기 하위 작업을 보낼 때는 팔 액션으로 바로 가서
        # 여기를 거치지 않음. 결과를 돌려주기 전에 지움
        self._busy = {}
        # [수정 2026-12-22] 사용자 지시: 종료 미확인 잠금(_unconfirmed) 삭제. 푸는 길이 없어 신호가 잠깐 끊기면
        # 마스터를 다시 켤 때까지 새 작업을 거절했음. 새 작업 전에는 전처럼 각 팔에 준비 확인(READY)을 물음
        self._order = cook_order.CookOrder()   # 조리 주문 큐(볶음밥 먼저, 볶음밥 사이에 튀김 끼우기)
        self._plan = {}                        # 볶음밥 사이에 끼운 튀김 → 실제로 할 동작 이름
        self._pending = {}
        self._recover_goals = {}               # 아직 실행하지 않은 RECOVER 목표 → 붙은 복귀
        self._busy_lock = threading.Lock()
        self.create_timer(.5, self._expire_pending, callback_group=cb)
        # [수정 2026-12-14] 작업 지시 54(T-122)(R09-19): 노드 종료 표시. 켜지면
        # _stop_reason 이 SHUTDOWN 을 돌려 하위 작업을 취소하고, 새 작업은
        # 거절. 전에는 Ctrl+C 에 실행기만 빠져나가 하위 목표를 취소하지 않았고
        # 작업 스레드에서 RCLError(context invalid) traceback 이 났음
        self.stopping = threading.Event()
        self._stop_t = None
        # [수정 2026-12-02] 셀 동작(두 팔 협동 동작 파일)
        self._motions = self._load_motions(
            p('cell_motions', '').value, p('wok_order_sim', False).value)
        # [수정 2026-12-23] 두 팔 복귀 순서와, 멈춘 큐를 이어 갈 수 있는지 보는 확인
        self._recover_steps = self._load_recover(self.get_parameter('cell_motions').value)
        self._drivers = set()
        if self._recover_steps:
            self._check_before_next()
        self.create_timer(.5, self._check_paused, callback_group=cb)
        self._clock_pub = self.create_publisher(String, wok_sync.TOPIC, 1)
        self._j6_lock = threading.Lock()
        self._j6 = {}
        if self._motions:
            for arm in arm_ids:
                self.create_subscription(
                    JointState, f'/{arm}/joint_states',
                    lambda msg, a=arm: self._observe_j6(a, msg), 1, callback_group=cb)
        self.get_logger().info(
            f'arm master controller up: {", ".join(self._arms)}'
            # [수정 2026-12-11] 작업 지시 48 E(T-115): cell_plan 삭제
            + (f' + {CELL_ID}' if self._motions else '')
            # [수정 2026-12-02] 젯코봇 도구 동작
            + (f', tool motions: {", ".join(self._motions)}'
               if self._motions else ''))

    # [수정 2026-12-11] 작업 지시 48 E(T-115): _cell_on(IK 또는 팀 동작 구간
    # 셀이 켜졌는지) 삭제. 셀 작업은 도구 동작(self._motions)만

    # [수정 2026-12-02] 새 메서드
    def _load_motions(self, path: str, wok_order_sim: bool = False) -> dict:
        """셀 동작 설정을 읽는다. 실패하면 셀 동작 없이 뜬다.

        Args:
            path: cell_motions.yaml 경로. 비우면 설치된 기본 파일, 'none'
                이면 끔.
            wok_order_sim: 가상 양팔 시험에서만 볶음밥 주문에 웍질을 포함한다.

        Returns:
            셀 작업 이름 → 동작(tool_motion.load_config 의 항목).
        """
        if path == 'none':
            return {}
        if not path:
            from ament_index_python.packages import \
                get_package_share_directory
            path = os.path.join(get_package_share_directory('frybot_arm'),
                                'config', 'cell_motions.yaml')
        try:
            motions = tool_motion.load_config(path)
        except (OSError, ValueError, KeyError) as e:
            self.get_logger().error(f'cell motions disabled: {e}')
            return {}
        for job, m in list(motions.items()):
            # [수정 2026-12-10] 구동부는 자세 단위(steps)만 받음(점 재생은
            # 팀 자세 파일의 motion·windows 작업으로)
            # [수정 2026-12-19] 이름 동작 순서(named)도 받음
            if m['mode'] not in (tool_motion.PLAY_STEPS, tool_motion.PLAY_NAMED):
                self.get_logger().error(
                    f'tool motion {job}: mode {m["mode"]} 은 지원 안 함(steps, named 만)')
                del motions[job]
                continue
            used = {arm for arm, _, _ in m['steps']} | set(tool_motion.named_arms(m))
            missing = sorted(used - self._arms.keys())
            if missing:
                self.get_logger().error(
                    f'cell motion {job}: arms not in arm_ids: {missing}')
                del motions[job]
        rice = motions.get('COOK_FRIED_RICE')
        # [수정 2026-12-19] 볶음밥이 이름 동작 순서면 옛 51단계 기준의 양팔 웍질
        # 가상 시험(wok_order_sim)은 쓸 수 없음(그 경우 아래에서 볶음밥을 뺌)
        if rice and rice['mode'] != tool_motion.PLAY_STEPS:
            rice = None
        if wok_order_sim:
            # 검증에 실패하면 원래 동작으로 대체하지 않고 주문을 거절한다.
            motions.pop('COOK_FRIED_RICE', None)
        # [수정 2026-12-18] 볶음밥에 이름 동작 단계(aab4 웍질)가 있어도 양팔 웍질
        # 가상 시험은 원래 50단계(이름 동작을 뺀 것) 기준으로 확인·재생한다
        if rice:
            rice = dict(rice, steps=[s for s in rice['steps'] if s[1] != 'motion'])
        if rice and {s[0] for s in rice['steps']} == set(ARM_IDS):
            try:
                rows = wok_sync.tracks()
                motions[wok_sync.PAIR] = dict(
                    rice, name=wok_sync.PAIR,
                    steps=[(arm, 'pose', rows[arm][0]) for arm in ARM_IDS])
                # 22번 원본 교시의 삽입점을 다시 확인한다.
                preview = wok_sync.tracks(True)
                steps = rice['steps']
                if (len(steps) == 50 and steps[17] == (wok_sync.A, 'gripper', 0)
                        and steps[18] == (wok_sync.A, 'pose', preview[wok_sync.A][0])
                        and steps[19] == (wok_sync.B, 'pose', preview[wok_sync.B][0])):
                    motions[wok_sync.PREVIEW] = dict(
                        rice, name=wok_sync.PREVIEW, wok_preview=True)
                    if wok_order_sim:
                        motions['COOK_FRIED_RICE'] = motions[wok_sync.PREVIEW]
                        self.get_logger().info('COOK_FRIED_RICE: 19단계 뒤 양팔 웍질 (FakeBackend 전용)')
            except (OSError, ValueError, KeyError) as exc:
                self.get_logger().error(f'웍질 자료 확인 필요: {exc}')
        if wok_order_sim and 'COOK_FRIED_RICE' not in motions:
            self.get_logger().error('COOK_FRIED_RICE 비활성화: 웍질 자료 또는 연결 자세 불일치')
        return motions

    # [수정 2026-12-23] 신규
    def _read_handoff(self, raw) -> dict:
        """handoff_from 을 읽는다. 그 작업 순서에 없는 동작이면 오류를 남기고 뺀다(아무 동작이나 나간 뒤부터로 봄)."""
        out = {}
        for job, motion in (raw if isinstance(raw, dict) else {}).items():
            phases = self._motions.get(job, {}).get('phases') or ()
            if any(i[:2] == ('motion', motion) for _, lanes in phases for lane in lanes.values() for i in lane):
                out[job] = motion
            else:
                self.get_logger().error(f'cell_motions.yaml handoff_from: {job} 순서에 {motion} 이 없어 쓰지 않음')
        return out

    def _load_recover(self, path: str):
        """cell_motions.yaml 의 recover 를 읽는다.

        Args:
            path: cell_motions.yaml 경로. 비우면 설치된 기본 파일.

        Returns:
            cook_order.Step 목록. 없거나 틀리면 None 이고 오류를 남김. 실패 뒤 되돌릴 길이 없으므로 조리는 받아서
            NOT_STARTED 로 끝내고, 조리 팔의 RECOVER 도 하위로 보내지 않고 이유와 함께 실패로 끝낸다(_cook_off).
        """
        if not any(job in self._motions for job in cook_order.JOBS):
            return None
        path = path or os.path.join(get_package_share_directory('frybot_arm'), 'config', 'cell_motions.yaml')
        try:
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            self._handoff_from = self._read_handoff(data.get('handoff_from'))
            steps = cook_order.recover_steps(data.get('recover'), self._motions[cook_order.RICE])
            missing = set(cook_order.recover_arms(steps)) - self._arms.keys()
            if missing:
                raise ValueError(f'arm_ids 에 없는 팔: {sorted(missing)}')
        except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
            self._cook_off = f'RECOVER_CONFIG {type(exc).__name__}: {exc}'
            self.get_logger().error(f'cell_motions.yaml 의 recover 를 쓸 수 없어 조리를 시작하지 않음: {exc}')
            return None
        return steps

    # [수정 2026-12-11] 작업 지시 48 E(T-115): _setup_cell(cook_cell.yaml 배치와
    # IK 자세 표) 삭제. _setup_motion 은 팔 목록(arm_ids)으로 궤적 계획만
    def _setup_motion(self):
        """자세 파일을 읽어 한 팔 궤적 계획기를 만든다(실패하면 None).

        Returns:
            cell_motion.MotionChoreographer 또는 None.
        """
        from frybot_arm.cell_motion import MotionChoreographer
        path = self._poses_file or os.path.join(
            get_package_share_directory('frybot_arm'), 'config',
            'cook_arm_poses.yaml')
        try:
            motion = MotionChoreographer(path, list(self._arms))
        except (OSError, ValueError) as e:
            self.get_logger().error(f'arm poses {path}: {e} - one-arm '
                                    'trajectories disabled')
            return None
        self.get_logger().info(f'one-arm trajectories: {path}')
        return motion

    # [수정 2026-12-11] 작업 지시 49: _make_scene_pub(/frybot_arm/cell_state
    # 퍼블리셔) 삭제

    def _on_goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """모르는 팔로 가는 작업과 관제가 세운 동안의 작업은 받지 않는다."""
        # [수정 2026-12-14] 작업 지시 54(T-122): 종료 중이면 받지 않음
        if self.stopping.is_set():
            self.get_logger().warning(f'{goal.job} rejected: shutting down')
            return GoalResponse.REJECT
        # [수정 2026-12-05] 작업 지시 28 10.2 2번
        why = self._fms.reason()
        if why:
            self.get_logger().warning(f'{goal.job} rejected: {why}')
            return GoalResponse.REJECT
        # [수정 2026-12-01] 셀 작업은 셀이 켜져 있고 아는 작업일 때만
        if not math.isfinite(goal.duration) or goal.duration < 0:
            return GoalResponse.REJECT
        try:
            job_params.load(goal.params_json)
        except ValueError:
            return GoalResponse.REJECT
        if goal.arm_id == CELL_ID:
            # [수정 2026-12-02] 젯코봇 도구 동작은 cook_cell 과 상관없이 받음
            # [수정 2026-12-11] 작업 지시 47 C-5(T-109): 셀 작업도 쓰는 팔을
            # 표시하고 바쁜 팔이면 거절(전에는 여기서 바로 받아 표시가 빠짐)
            if goal.job in self._motions:
                return self._claim(goal)
            # [수정 2026-12-11] 작업 지시 48 E(T-115): 셀 작업은 도구 동작만
            # (5단계용 CELL_JOBS·시간표 셀 작업 삭제)
            self.get_logger().warning(f'cell job rejected: {goal.job!r} '
                                      '(not in cell_motions)')
            return GoalResponse.REJECT
        if goal.arm_id not in self._arms:
            self.get_logger().warning(f'unknown arm_id: {goal.arm_id!r}')
            return GoalResponse.REJECT
        return self._claim(goal)

    # [수정 2026-12-11] 작업 지시 47 C-5(T-109): 신규
    def _goal_arms(self, goal: ArmJob.Goal) -> list:
        """바깥 작업이 쓰는 팔(셀 작업이면 도구 동작의 팔, 아니면 두 팔)."""
        if goal.arm_id != CELL_ID:
            return [goal.arm_id]
        return self._job_arms(self._plan.get(id(goal), goal.job))

    def _job_arms(self, job: str) -> list:
        """셀 동작이 쓰는 팔."""
        m = self._motions.get(job)
        if not m:
            return sorted(self._arms)
        # 협동 궤적(mode traj)은 arms, 자세 단위(mode steps, 볶음밥 22)는
        # steps 의 팔 이름에 팔이 있음(steps 면 arms 가 비어 있음)
        # [수정 2026-12-19] 이름 동작 순서(named)는 phases 의 팔
        arms = set(m.get('arms') or {}) | {
            s[0] for s in m.get('steps') or ()} | set(tool_motion.named_arms(m))
        return sorted(arms) if arms else sorted(self._arms)

    def _claim(self, goal: ArmJob.Goal) -> GoalResponse:
        """쓰는 팔이 비어 있으면 표시하고 받고, 아니면 거절한다.

        Args:
            goal: 바깥 작업(관제 또는 ros2 action send_goal).

        Returns:
            ACCEPT 또는 REJECT(거절 로그에 그 팔을 쓰는 작업 이름).
        """
        arms = self._goal_arms(goal)
        with self._busy_lock:
            if goal.job == cook_order.RECOVER and goal.arm_id in cook_order.recover_arms(self._recover_steps):
                return self._claim_recover(goal)
            if self._recover_off(goal):
                return GoalResponse.ACCEPT      # 팔을 쓰지 않음. _execute 가 이유를 답함
            # [수정 2026-12-23] 사용자: 관제는 주문 한 건을 한 번만 보냄. 앞 조리가 있으면 거절하지 않고 큐에
            # 세우고, 차례가 되면 _execute 가 시작함(전에는 WAIT 로 답하고 관제가 다시 물었음)
            cook = goal.arm_id == CELL_ID and goal.job in cook_order.JOBS
            # 같은 임무가 이미 기다리거나 조리 중이면 거절(두 번 조리하지 않음)
            if cook and self._order.has(goal.task_id):
                self.get_logger().warning(f'{goal.job}({goal.task_id}) rejected: already queued or running')
                return GoalResponse.REJECT
            # 큐가 멈춰 있거나 두 팔 복귀 중이면 큐에 세워 두 팔이 대기 자세로 온 뒤 시작
            if cook and (not self._order.idle() or self._order.paused or self._recovering()):
                self._check_at = 0.0
                self._order.add(id(goal), goal.job, goal.task_id)
                self._pending[id(goal)] = (goal, time.monotonic())
                self.get_logger().info(
                    f'{goal.job}({goal.task_id}) 주문 큐 {len(self._order.waiting())}번째')
                return GoalResponse.ACCEPT
            used = {a: self._busy[a] for a in arms if a in self._busy}
            if used:
                self.get_logger().warning(
                    f'{goal.arm_id}/{goal.job} rejected: arm busy '
                    + ', '.join(f'{a} <- {w}' for a, w in used.items()))
                return GoalResponse.REJECT
            self._pending[id(goal)] = (goal, time.monotonic())
            if cook:
                self._order.add(id(goal), goal.job, goal.task_id)
                self._order.begin(id(goal))
            self._mark_busy(goal, arms)
        return GoalResponse.ACCEPT

    def _recover_off(self, goal: ArmJob.Goal) -> bool:
        """recover 설정이 틀려, 두 팔을 순서대로 되돌릴 수 없는 조리 팔의 RECOVER 인지."""
        return bool(self._cook_off and goal.job == cook_order.RECOVER
                    and goal.arm_id in {arm for arm, _, _ in cook_order.RECOVER_ORDER})

    def _mark_busy(self, goal: ArmJob.Goal, arms: list) -> None:
        """쓰는 팔에 작업 이름을 적는다(잠금은 부르는 쪽이 잡음)."""
        for a in arms:
            self._busy[a] = f'{goal.arm_id}/{goal.job}({goal.task_id or "-"})'

    # [수정 2026-12-23] 신규
    def _wait_turn(self, gh: ServerGoalHandle) -> str:
        """큐에 선 조리의 차례를 기다린다.

        Args:
            gh: 큐에 선 조리의 목표 핸들.

        Returns:
            '' 면 시작해도 됨(팔 표시까지 마침, 볶음밥 사이에 끼운 튀김이면 _plan 에 적음). 아니면 멈출 사유
            (취소·정지·종료)이고 큐에서 빠짐. 앞 조리가 실패해 큐가 멈춰 있으면 풀릴 때까지 기다림.
        """
        goal, key = gh.request, id(gh.request)
        while True:
            reason = self._stop_reason(gh)
            with self._busy_lock:
                if reason:
                    self._order.leave(key)
                    return reason
                if self._order.inserted == key:     # 볶음밥이 두 팔을 쥔 채 자리를 내줌
                    self._plan[key] = cook_order.FRY_TOSS
                    return ''
                arms = self._goal_arms(goal)
                # 팔이 바깥 작업(대기 자세 복귀 등) 중이면 끝날 때까지 기다림
                if (self._order.ready(key) and not self._recovering()
                        and not any(a in self._busy for a in arms)):
                    self._order.begin(key)
                    self._mark_busy(goal, arms)
                    return ''
            time.sleep(_POLL_SEC)

    # [수정 2026-12-23] 신규
    def _fry_first(self, gh: ServerGoalHandle) -> str:
        """볶음밥이 주걱을 잡기 직전에 큐를 본다. 튀김이 있으면 먼저 하게 하고 끝나기를 기다린다.

        Args:
            gh: 볶음밥의 목표 핸들.

        Returns:
            'OK' 면 이어서 주걱을 잡음. 끼운 튀김이 실패하면 aa85 가 바구니나 접시를 들고 있을 수 있어
            FRY_FAILED, 그 밖에는 취소·정지 사유.
        """
        while True:
            reason = self._stop_reason(gh)
            if reason:
                return reason
            with self._busy_lock:
                fry = self._order.give_fry()
            if fry is None:
                return 'OK'
            self.get_logger().info(f'{gh.request.job}: 주걱 잡기 전, 큐의 튀김을 먼저 함')
            # 볶음밥이 취소돼도 튀김이 끝날 때까지 기다림(두 팔 표시를 볶음밥이 쥐고 있음)
            while self._order.inserted == fry:
                time.sleep(_POLL_SEC)
            if not self._order.insert_ok:
                return self._stop_reason(gh) or cook_order.FRY_FAILED

    # [수정 2026-12-24] 신규
    @staticmethod
    def _carry_arm(lanes: dict, after: dict) -> str:
        """이 구간의 되풀이를 주걱 구간까지 끊지 않고 이어 갈 팔.

        Args:
            lanes: 이 구간의 팔별 할 일.
            after: 다음 구간의 팔별 할 일.

        Returns:
            다음 구간에 주걱 잡기가 있고 두 구간이 같은 동작·같은 쉬는 시간의 되풀이로 끝나는 팔(다음 구간의
            되풀이 앞에는 대기 자세 확인만 있어야 함). 없으면 ''(전처럼 구간이 모두 끝나야 넘어감).
        """
        if not _has_turner(after):
            return ''
        for arm, lane in lanes.items():
            nxt = after.get(arm) or [('',)]
            if (lane[-1][0] == nxt[-1][0] == 'repeat' and lane[-1][1::2] == nxt[-1][1::2]
                    and all(i[:2] == ('motion', WOK_READY) for i in nxt[:-1])):
                return arm
        return ''

    # [수정 2026-12-24] 신규
    def _after_plate(self, gh: ServerGoalHandle, carry: _Carry) -> str:
        """접시를 놓은 순간 큐를 한 번 본다. 웍 팔은 아직 웍질 중일 수 있다.

        기다리는 튀김이 있으면 하던 웍질 묶음까지만 하고(끼운 튀김도 웍질을 하므로 겹치지 않게) 튀김을 먼저 한다.
        없으면 웍질을 끊지 않고 바로 주걱으로 간다. 이 뒤에 온 튀김은 볶음밥 다음이다.

        Args:
            gh: 볶음밥의 목표 핸들.
            carry: 이어 가는 웍질.

        Returns:
            'OK' 면 이어서 주걱을 잡음. 아니면 멈출 사유(웍질도 멈춘 뒤 돌려줌).
        """
        reason = self._stop_reason(gh)
        if reason:
            return carry.finish(reason)
        with self._busy_lock:
            fry = any(job == cook_order.FRY for job, _ in self._order._line.values())
        if not fry:
            return 'OK'
        self._carry = None          # 주걱 구간은 대기 자세 확인부터 새로 시작
        carry.decide()
        reason = carry.finish()
        return self._fry_first(gh) if reason == 'OK' else reason

    # ---- [수정 2026-12-23] 신규: 두 팔 복귀와 멈춘 큐 ----

    def _on_beat(self, estop) -> None:
        """생존 신호를 반영한다. 끊겼었거나 비상 정지면 이번 멈춤에서는 스스로 복귀하지 않는다."""
        lost = self._fms.reason()
        self._fms.beat(estop)
        with self._busy_lock:
            self._beats += 1
            self._halt(self._fms.reason() or lost)

    def _halt(self, reason: str) -> None:
        """정지 사유가 있으면, 끝났지만 아직 큐를 이어 가지 않은 복귀를 멈춘 큐로 되돌린다(잠금은 부르는 쪽)."""
        if reason:
            self._auto_ok = False
            if self._recovering() and self._recovery.done.is_set():
                self._close_recovery(self._recovery, reason)

    def _recovering(self) -> bool:
        """두 팔 복귀 때문에 조리를 시작하면 안 되는지(잠금은 부르는 쪽이 잡음)."""
        rec = self._recovery
        if rec is not None and rec.hold is not None and time.monotonic() >= rec.hold:
            self._recovery = None
        return self._recovery is not None

    def _claim_recover(self, goal: ArmJob.Goal) -> GoalResponse:
        """관제의 RECOVER 를 받을지 정한다(잠금은 부르는 쪽이 잡음).

        복귀가 진행 중이면 거기에 붙고, 아니면 새로 시작해 계획부터 다시 읽는다. 조리가 돌고 있으면 그 조리가
        쓰지 않는 팔이어도 거절한다(두 팔 간섭). 큐에서 기다리기만 하는 조리는 막지 않는다.
        """
        rec = self._recovery if self._recovering() else None
        if rec is not None and not rec.done.is_set():
            rec.manual = True
        else:
            used = {a: w for a, w in self._busy.items()
                    if a in cook_order.recover_arms(self._recover_steps) and w != RECOVER_MARK}
            if used or self._order.cooking():
                self.get_logger().warning(f'{goal.arm_id}/{goal.job} rejected: arm busy '
                                          + ', '.join(f'{a} <- {w}' for a, w in used.items()))
                return GoalResponse.REJECT
            rec = self._new_recovery(True)
        rec.goals[id(goal)] = None
        self._recover_goals[id(goal)] = rec
        self._pending[id(goal)] = (goal, time.monotonic())
        return GoalResponse.ACCEPT

    def _new_recovery(self, manual: bool) -> _Recovery:
        """복귀를 만들고 두 팔을 표시한다(잠금은 부르는 쪽이 잡음)."""
        self._recovery = rec = _Recovery(manual)
        self._busy.update(dict.fromkeys(cook_order.recover_arms(self._recover_steps), RECOVER_MARK))
        return rec

    def _close_recovery(self, rec: _Recovery, reason: str) -> None:
        """복귀를 끝낸다. 큐를 멈추거나 이어 가는 곳은 여기뿐이다(잠금은 부르는 쪽이 잡음).

        성공이면 큐를 이어 가되, 관제에 답했으면 다음 팔의 RECOVER 가 올 수 있게 accept_timeout_sec 동안 붙잡는다
        (이 복귀에서 두 팔 모두 답했거나 'RECOVERING' 으로만 답했으면 올 것이 없어 바로 이어 감).
        """
        rec.reason, self._recovery = reason, None
        for arm in [a for a, w in self._busy.items() if w == RECOVER_MARK]:
            del self._busy[arm]
        self._order.paused = reason != 'OK'
        if reason == 'OK':
            self._check_first = False       # 두 팔을 확인했으니 켜진 뒤의 첫 확인도 끝남
            self._clear_first = self._clear_first and not rec.manual
            if rec.arms and rec.arms != set(cook_order.recover_arms(self._recover_steps)):
                rec.hold, self._recovery = time.monotonic() + self._accept_sec, rec

    def _check_before_next(self) -> None:
        """켜지기 전에 팔이 무엇을 들고 멈췄는지 모르므로, 다음 조리 전에 두 팔 계획을 확인하게 큐를 멈춰 둔다."""
        self._order.paused, self._check_first = True, True
        self._auto_ok, self._plan_seen, self._pause_beat = True, False, self._beats

    def _new_drivers(self) -> bool:
        """처음 보는 조리 팔 구동부가 있는지(다시 켜지면 액션 서버의 GID 가 바뀜). 잠금 밖에서 부른다.

        복귀하는 동안에는 보지 않고 끝난 뒤에 봄(그 사이 켜진 구동부를 복귀 성공이 확인한 것으로 지우지 않게).
        """
        rec = self._recovery
        if self._drivers is None or self.stopping.is_set() or rec is not None and rec.hold is None:
            return False
        seen = {bytes(i.endpoint_gid) for a in cook_order.recover_arms(self._recover_steps)
                for i in self.get_publishers_info_by_topic(f'/{a}/arm_job/_action/status')}
        new = seen - self._drivers
        self._drivers |= new
        return bool(new)

    def _check_paused(self) -> None:
        """멈춰 둔 큐가 있으면 두 팔 상태를 확인하는 자동 복귀를 시작한다(여기서 기다리지 않음).

        조리가 실패한 직후, 팔을 쓰던 작업이 끝났을 때, 새 주문이 왔을 때 본다. 기다리는 주문이 있거나 두 팔의
        계획을 아직 못 읽었으면 ready_timeout_sec 마다 다시 본다. 마스터나 구동부가 켜진 뒤에는 첫 주문이 왔을 때 본다.
        """
        new = self._new_drivers()
        with self._busy_lock:
            if new:
                self.get_logger().info('조리 팔 구동부가 새로 켜짐: 다음 조리 전에 두 팔 상태를 확인함')
                self._check_before_next()
            stop = SHUTDOWN_REASON if self.stopping.is_set() else self._fms.reason()
            self._halt(stop)
            if (stop or not self._recover_steps or not self._order.paused or self._recovering()
                    or self._order.cooking() or time.monotonic() < self._check_at
                    or self._check_first and not self._order.waiting()
                    or any(a in self._busy for a in cook_order.recover_arms(self._recover_steps))):
                return
            self._check_first = False
            rec = self._new_recovery(False)
            rec.started = True
        self._start_recovery(rec)

    def _start_recovery(self, rec: _Recovery) -> None:
        """복귀 스레드를 띄운다."""
        threading.Thread(target=self._recover_run, args=(rec,), daemon=True, name='recover').start()

    def _execute_recover(self, gh: ServerGoalHandle, rec: _Recovery, accepted: float) -> ArmJob.Result:
        """관제의 RECOVER 하나에 한 번 답한다. 복귀 자체는 _recover_run 이 한다.

        관제는 RECOVER 의 task_id 를 늘 같은 값으로 보내므로, 답이 늦어 다음 요청의 답으로 읽히지 않게
        goal.duration(0 이면 끝까지)이 지나거나 취소되면 복귀가 끝나지 않았어도 바로 답한다.

        Args:
            gh: RECOVER 목표 핸들.
            rec: 이 목표가 붙은 복귀.
            accepted: 목표를 받은 시각(time.monotonic).

        Returns:
            복귀 결과, 아직이면 'RECOVERING ...'(복귀는 이어짐).
        """
        with self._busy_lock:
            rec.goals[id(gh.request)] = gh
            first, rec.started = not rec.started, True
        if first:
            self._start_recovery(rec)
        end = accepted + gh.request.duration if gh.request.duration > 0 else math.inf
        while not (rec.done.wait(_POLL_SEC) or gh.is_cancel_requested or time.monotonic() >= end):
            pass
        with self._busy_lock:
            del rec.goals[id(gh.request)]
            stop = self._stop_reason(gh)
            if not rec.done.is_set():
                rec.canceled = rec.canceled or stop == 'CANCELED'
                reason = stop or 'RECOVERING 두 팔 복귀 진행 중'
            else:
                reason = rec.reason if rec.reason != 'OK' else stop or 'OK'
                if self._recovery is rec:       # 답 대기: 답하는 지금 큐를 정함
                    rec.arms.add(gh.request.arm_id)
                    if reason != 'OK' or not rec.goals:
                        self._close_recovery(rec, reason)
        # 멈출 사유는 큐를 정할 때 함께 봤음. 여기서 다시 보면 큐와 답이 어긋남
        return self._finish(gh, gh.request.job, reason, recheck=False)

    def _recover_run(self, rec: _Recovery) -> None:
        """복귀 스레드: 끝까지 하고 결과를 남긴다."""
        while not rec.done.is_set():
            manual = rec.manual
            try:
                reason = self._recover_all(rec)
            except Exception as exc:   # noqa: BLE001  표시가 남아 팔이 잠기지 않게
                reason = f'RECOVER_ERROR {type(exc).__name__}: {exc}'
            with self._busy_lock:
                # 자동 확인에 사람의 RECOVER 가 붙었으면 다시 함(웍 팔 base 까지)
                if manual or not rec.manual or reason not in ('OK', WAIT_RECOVER):
                    self._end_recovery(rec, reason)
        self.get_logger().info(f'두 팔 복귀({"관제" if rec.manual else "자동 확인"}) -> {rec.reason}')

    def _end_recovery(self, rec: _Recovery, reason: str) -> None:
        """복귀 결과를 정한다. 성공인데 답할 목표가 있으면 답할 때까지 두 팔을 쥔다(잠금은 부르는 쪽이 잡음)."""
        if reason == 'OK':
            reason = self._stop_reason(rec) or 'OK'     # 마지막 확인 뒤에 온 정지
        if rec.notice:
            # 접시가 남아 있음. 다른 팔이 실패해도 잊지 않고 사유에 함께 알림
            self._clear_first = True
            clear = f'{rec.notice} (치운 뒤 다시 대기 자세로)'
            reason = f'NEED_PERSON {clear}' if reason == 'OK' else f'{reason}; {clear}' if rec.manual else reason
        if rec.moved or rec.manual or reason in HARD_STOPS:
            self._auto_ok = False
        again = self._order.waiting() or not self._plan_seen
        self._check_at = time.monotonic() + self._ready_sec if again else math.inf
        rec.reason = reason
        if reason != 'OK' or not rec.goals:
            self._close_recovery(rec, reason)
        rec.done.set()

    def _ask_arms(self, rec: _Recovery, job: str) -> tuple:
        """두 팔에 움직이지 않는 작업(READY, RECOVER_PLAN)을 묻는다. (실패 사유, {팔: 결과})."""
        arms = cook_order.recover_arms(self._recover_steps)
        requests = {a: (ArmJob.Goal(task_id=rec.request.task_id, arm_id=a, job=job), None) for a in arms}
        return self._dispatch(rec, requests, self._ready_sec)

    def _recover_plans(self, rec: _Recovery) -> tuple:
        """두 팔의 RECOVER_PLAN 을 읽는다.

        Returns:
            (실패 사유, {팔: 계획}). 사람이 해야 할 일이 있으면 사유가 'NEED_PERSON <이유>'.
        """
        reason, replies = self._ask_arms(rec, cook_order.RECOVER_PLAN)
        if reason:
            return reason, {}
        try:
            plans = {a: cook_order.read_plan(r.reason) for a, r in replies.items()}
        except ValueError as exc:
            return f'RECOVER_PLAN_BAD {exc}', {}
        self.get_logger().info(f'RECOVER_PLAN {plans}')
        with self._busy_lock:
            self._plan_seen = True
        for plan in plans.values():
            if plan.get('need_person'):
                return f'NEED_PERSON {plan["need_person"]}', plans
            if plan['holding'] == 'unknown':
                return 'NEED_PERSON 무엇을 들고 있는지 모름', plans
            # 접시를 되돌리지 않고 두고 오면 사람이 치워야 함
            left = self._poured is not False and set(plan['parts']) & set(plan.get('skip', ()))
            rec.notice = rec.notice or str(plan.get('notice') or '') or (
                '접시에 볶음밥이 담겼을 수 있음, 접시를 치워야 함' if left else '')
        return '', plans

    def _recover_all(self, rec: _Recovery) -> str:
        """두 팔을 정한 순서로 대기 자세까지 되돌린다.

        순서마다 계획을 다시 읽고, 그 팔이 다음에 할 part 일 때만 보낸다. 한 팔이 실패하면 거기서 끝낸다.

        Returns:
            'OK'(두 팔이 빈손·대기 자세인 것을 확인함), WAIT_RECOVER(자동으로 하면 안 됨) 또는 실패 사유.
        """
        def stopped() -> str:
            return self._stop_reason(rec)

        reason = self._fms.wait_first(lambda: bool(stopped())) or stopped()
        if reason:
            return reason
        # 정지 미확인·연결 끊김은 구동부가 READY 에서 풀어 줌. 앞 작업의 정지 확인이 action_wait 의 취소 대기(2 s)보다
        # 길면 구동부가 아직 그 작업을 쥐고 있어 거절함: 움직이지 않는 READY 만 ready_timeout_sec 까지 다시 물음
        end = time.monotonic() + self._ready_sec
        while True:
            reason, _ = self._ask_arms(rec, joint_motion.READY_JOB)
            reason = stopped() or reason
            if reason != 'REJECTED' or time.monotonic() >= end:
                break
            time.sleep(self._ready_sec / 10)
        if reason:
            return reason
        reason, plans = self._recover_plans(rec)
        if reason:
            return reason

        def left() -> dict:
            return cook_order.recover_todo(self._recover_steps, plans, rec.manual, self._poured)

        if not rec.manual:
            if self._clear_first or rec.notice:
                return WAIT_RECOVER
            if not all(p['auto'] or cook_order.at_rest(p) and not left()[a] for a, p in plans.items()):
                return WAIT_RECOVER
            if any(left().values()):
                reason = self._auto_allowed(rec)
                if reason:
                    return reason
        for step in self._recover_steps:
            todo = left()
            lanes = cook_order.recover_lanes(step, todo)
            if not lanes:
                continue
            rec.moved = True
            reason = self._run_lanes(rec, step.name, lanes, {}, 0.0, 0.0)
            if reason != 'OK':
                return reason
            reason, plans = self._recover_plans(rec)
            if reason:
                return reason
        off = [a for a, p in plans.items() if not cook_order.at_rest(p)]
        return f'NOT_AT_REST {", ".join(off)}' if off else stopped() or 'OK'

    def _auto_allowed(self, rec: _Recovery) -> str:
        """스스로 움직여도 되는지 본다.

        관제의 전체 정지는 작업 취소가 먼저 오고 정지 목록(생존 신호)이 뒤에 올 수 있다. 멈춘 뒤 생존 신호를 두 번
        받아(두 번째는 멈춘 뒤에 보낸 것) 정지가 아닌 것을 확인하고 움직인다.

        Returns:
            '' 면 움직여도 됨. 아니면 WAIT_RECOVER 또는 멈출 사유.
        """
        while True:
            reason = self._stop_reason(rec)
            if reason:
                return reason
            with self._busy_lock:
                if rec.manual:
                    return ''
                if not self._auto_ok:
                    return WAIT_RECOVER
                if not self._fms.ever or self._beats >= self._pause_beat + 2:
                    return ''
            time.sleep(_POLL_SEC)

    def _expire_pending(self):
        # 수락 응답 전송 자체가 실패하면 rclpy는 execute 콜백을 호출하지 않는다.
        with self._busy_lock:
            for key, (goal, accepted) in list(self._pending.items()):
                if time.monotonic() - accepted > self._accept_sec:
                    del self._pending[key]
                    if goal.job == cook_order.RECOVER and key in self._recover_goals:
                        # [수정 2026-12-23] 시작하지 못한 두 팔 복귀
                        rec = self._recover_goals.pop(key)
                        del rec.goals[key]
                        if not rec.goals and rec is self._recovery and (rec.done.is_set() or not rec.started):
                            self._close_recovery(rec, rec.reason or 'ARM_TIMEOUT')
                    elif key in self._order.waiting() or key == self._order.inserted:
                        self._order.leave(key)      # 큐에서 기다리던 주문: 팔 표시는 앞 조리의 것
                    else:
                        self._order.leave(key)
                        for arm in self._goal_arms(goal):
                            self._busy.pop(arm, None)
                    self.get_logger().warning(f'{goal.job} 실행 전 수락 만료')

    def _release(self, goal: ArmJob.Goal, ok: bool = False, reason: str = '') -> None:
        """작업이 쓰던 팔 표시를 지운다(결과를 돌려주기 전)."""
        with self._busy_lock:
            # 볶음밥 사이에 끼운 튀김이면 팔 표시는 볶음밥의 것이라 그대로 둠
            if self._plan.pop(id(goal), None) is None:
                for a in self._goal_arms(goal):
                    self._busy.pop(a, None)
            # [수정 2026-12-23] 멈춘 큐를 이어 갈 수 있는지 볼 준비
            if id(goal) in (self._order.now, self._order.inserted):
                if not ok:
                    if not self._order.paused:
                        self._auto_ok, self._plan_seen = True, False
                    if reason in HARD_STOPS:
                        self._auto_ok = False
                    self._pause_beat, self._check_first = self._beats, False     # 실패 뒤의 확인이 대신함
            self._order.end(id(goal), ok)
            self._check_at = 0.0        # 팔을 쓰던 작업이 끝났으니 다시 확인

    # [수정 2026-12-11] 작업 지시 47 C-5(T-109): 본문은 _run_goal, 여기서는
    # 끝난 뒤(결과를 돌려주기 전) 팔 표시를 지움
    def _execute(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업을 실행하고, 결과를 돌려주기 전에 쓰던 팔 표시를 지운다.

        Args:
            gh: Task Manager 가 보낸 목표의 핸들.

        Returns:
            _run_goal 의 결과. [수정 2026-12-23] 팔에 움직이는 목표를 보낸 적 없이 끝난 조리는 어떤 길로 끝나도,
            움직였어도 접시가 인계 자리에 갈 수 있는 동작(handoff_from) 전에 취소·정지된 조리는 사유가
            NOT_STARTED(관제가 받는 곳 칸을 돌려줌). 실제 사유는 로그에 남긴다. 큐를 멈추는 판정(_release)은 이미
            실제 사유로 끝났으므로 이 답에 영향받지 않는다.
        """
        goal, key = gh.request, id(gh.request)
        if self._recover_off(goal):
            return self._finish(gh, goal.job, self._cook_off)
        with self._busy_lock:
            claim = self._pending.pop(key, None)
            queued = key in self._order.waiting() or key == self._order.inserted
            rec = self._recover_goals.pop(key, None) if goal.job == cook_order.RECOVER and claim else None
        if rec is not None:     # [수정 2026-12-23] 두 팔 복귀
            return self._execute_recover(gh, rec, claim[1])
        result = self._execute_claimed(gh, claim, queued)
        with self._busy_lock:
            moved, out = self._order.pop_moved(key)
        if (goal.arm_id == CELL_ID and goal.job in cook_order.JOBS and not result.success
                and (not moved or not out and result.reason in ('CANCELED', *HARD_STOPS))):
            self.get_logger().info(f'{goal.job}({goal.task_id}) '
                                   f'{"접시를 내놓기 전에 멈춤" if moved else "시작하지 않음"}: {result.reason}')
            result.reason = cook_order.NOT_STARTED
        return result

    def _execute_claimed(self, gh: ServerGoalHandle, claim, queued: bool) -> ArmJob.Result:
        """받은 작업 하나를 차례를 기다려 실행한다. claim: _pending 의 값(만료됐으면 None), queued: 큐에 섰는지."""
        job = gh.request.job
        if claim is None:
            return self._finish(gh, job, 'REJECTED')
        if queued:      # [수정 2026-12-23] 큐에 선 조리: 차례가 될 때까지 쥐고 있음
            reason = self._wait_turn(gh)
            if reason:
                return self._finish(gh, job, reason)
        ok, why = False, ''
        try:
            if self._cook_off and job in cook_order.JOBS:
                ok = True       # 움직이지 않았으니 큐를 멈추지 않음
                return self._finish(gh, job, self._cook_off)
            if not queued and time.monotonic() - claim[1] > self._accept_sec:
                return self._finish(gh, job, 'ARM_TIMEOUT')
            result = self._run_goal(gh)
            ok, why = bool(getattr(result, 'success', False)), getattr(result, 'reason', '')
            return result
        finally:
            self._release(gh.request, ok, why)

    def _run_goal(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업을 해당 팔에 넘기고 끝날 때까지 기다린다.

        Args:
            gh: Task Manager 가 보낸 목표의 핸들.

        Returns:
            팔이 돌려준 결과. 팔과 연결되지 않으면 ARM_OFFLINE, 팔이
            목표를 받지 않으면 REJECTED.
        """
        goal = gh.request
        # [수정 2026-12-05] 작업 지시 28 10.2 2번: 생존 신호 없이 작업하면
        # 경고 한 번(막지는 않음, 팔 단독 시험)
        # [수정 2026-12-17] 작업 지시 71(T-134): 첫 생존 신호 확인
        # 기다리는 중 취소·종료됐으면 하위 팔에 목표를 보내지 않음
        lost = (self._fms.wait_first(
            lambda: gh.is_cancel_requested or self.stopping.is_set())
            or self._stop_reason(gh))
        if lost:
            return self._finish(gh, goal.job, lost)
        if not self._fms.ever and not self._fms_warned:
            self._fms_warned = True
            self.get_logger().warning(
                'no /fms/heartbeat received yet: running without the Task '
                'Manager liveness / emergency-stop check (stand-alone test)')
        # [수정 2026-12-01] 셀 작업
        # [수정 2026-12-11] 작업 지시 48 E(T-115): 웍 팔 STIR_FRY 웍질 궤적
        # 분기(_execute_wok) 삭제. STIR_FRY 는 다른 한 팔 작업처럼 넘김
        if goal.arm_id == CELL_ID:
            return self._execute_cell(gh)
        # [수정 2026-12-04] 한 팔 작업도 자세 파일에 궤적이 있으면 키프레임
        if self._motion is not None:
            ph = self._motion.single(goal.arm_id, goal.job,
                                     self._menu(goal))
            if ph is not None:
                reason = self._run_phase(gh, goal, ph, 0.0,
                                         _phase_len(ph))
                if reason == 'OK':
                    self._motion.commit([ph])
                return self._finish(gh, goal.job, reason)
        reason, replies = self._dispatch(gh, {
            goal.arm_id: (goal, lambda fb: self._feedback(gh, fb))})
        if reason:
            return self._finish(gh, goal.job, reason)
        gh.succeed()
        return replies[goal.arm_id]

    def _dispatch(self, gh, requests, timeout=None, pulse=None, stop=None, on_fail=None):
        # [수정 2026-12-19] stop: 멈출 사유를 돌려주는 함수(이름 동작 순서에서 다른 팔
        # 목록이 실패하면 이 팔도 멈추게). 없으면 상위 목표의 취소·정지·종료만 봄
        return action_wait.dispatch(
            {a: _ArmClient(self._arms[a], lambda child: self._mark_moved(gh, child)) for a in requests},
            requests, stop or (lambda: self._stop_reason(gh)), self.get_logger(),
            server_wait=self._server_wait, accept_sec=self._accept_sec,
            result_sec=timeout or self._result_sec, pulse=pulse,
            on_fail=on_fail)

    def _mark_moved(self, gh, child: ArmJob.Goal):
        """조리가 팔에 움직이는 목표(child)를 보냄(NOT_STARTED 로 끝낼지 가르는 데만 씀). 되돌리기 함수를 돌려준다."""
        goal = getattr(gh, 'request', None)
        if goal is not None and goal.job in cook_order.JOBS:
            first = self._handoff_from.get(self._plan.get(id(goal), goal.job), child.job)
            return self._order.mark_moved(id(goal), child.job == first)
        return lambda: None

    def _check_arms(self, gh, motion):
        """그리퍼 전용 단계도 포함한다. 구버전의 일반 OK는 준비 응답이 아니다."""
        check = (wok_sync.CHECK if motion.get('wok_preview')
                 else joint_motion.READY_JOB)
        # [수정 2026-12-19] 이름 동작 순서(named)는 phases 의 팔 모두
        arms = {s[0] for s in motion['steps']} | set(tool_motion.named_arms(motion))
        requests = {
            arm: (ArmJob.Goal(arm_id=arm, job=check,
                              task_id=gh.request.task_id), None)
            for arm in sorted(arms)}
        reason, replies = self._dispatch(gh, requests, self._ready_sec)
        if reason:
            return reason
        for arm in requests:
            if replies[arm].reason != joint_motion.READY_OK:
                return f'STATE_UNCONFIRMED arm={arm}'
        return ''

    def _observe_j6(self, arm, msg):
        """joint_states는 라디안이며 축 순서는 이름으로 확인한다."""
        angle = None
        if len(msg.name) == len(msg.position) and msg.name.count(JOINTS[5]) == 1:
            angle = math.degrees(msg.position[msg.name.index(JOINTS[5])])
        with self._j6_lock:
            self._j6[arm] = (time.monotonic(), angle)

    def _check_cell_j6(self, gh, motion):
        try:
            for arm, kind, value in motion['steps']:
                if kind == 'pose':
                    joint_motion.check_angles(value)
                elif kind == 'motion':     # [수정 2026-12-18] 허용된 이름 동작만
                    if value not in tool_motion.STEP_MOTIONS.get(arm, {}):
                        return 'BAD_PARAMS'
                elif kind != 'gripper' or type(value) is not int or not 0 <= value <= 100:
                    return 'BAD_PARAMS'
        except ValueError as exc:
            return str(exc)
        paths = cell_j6_paths(motion)
        for arm, path in paths.items():
            problem = joint_motion.j6_path_error(path)
            if problem:
                return f'{problem} arm={arm}'
        # 그리퍼가 첫 단계인 경우에도 양팔의 진입 구간을 먼저 확인한다.
        started = time.monotonic()
        while True:
            stop = self._stop_reason(gh)
            if stop:
                return stop
            with self._j6_lock:
                samples = dict(self._j6)
            now = time.monotonic()
            pending = []
            for arm, path in paths.items():
                stamp, angle = samples.get(arm, (0, None))
                if stamp < started or now - stamp > _OFFLINE_SEC or angle is None:
                    pending.append(arm)
                    continue
                label, target = path[0]
                problem = joint_motion.j6_problem(angle, target, 'current', label)
                if problem:
                    return f'{problem} arm={arm}'
            if not pending:
                return ''
            if now - started >= self._server_wait:
                self.get_logger().warning(f'J6 joint_states 수신 시간 초과: {pending}')
                return 'ARM_OFFLINE'
            time.sleep(_POLL_SEC)

    def _run_wok(self, gh, job, speed, done, total):
        clock = wok_sync.Conductor(self._clock_pub, job)
        duration = wok_sync.duration(job)
        params = json.dumps(dict(cell_job=job, digest=wok_sync.DIGEST,
                                 session=clock.session, speed=speed))

        def feedback(arm, msg):
            clock.observe(arm, msg.feedback)
            if not msg.feedback.phase.endswith((':armed', ':synced')):
                self._cell_feedback(gh, arm, msg, (done, duration, total))

        requests = {
            arm: (ArmJob.Goal(task_id=gh.request.task_id, arm_id=arm,
                              job=wok_sync.CHILD, duration=duration, params_json=params),
                  lambda msg, a=arm: feedback(a, msg))
            for arm in ARM_IDS}
        reason, replies = self._dispatch(gh, requests, pulse=clock.pulse)
        if reason:
            return reason
        if clock.frame != clock.last or any(r.reason != 'OK' for r in replies.values()):
            return 'WOK_INCOMPLETE'
        return 'OK'

    def _execute_cell(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """셀 작업 하나를 구간별로 두 팔에 보내고 맞춘다.

        Args:
            gh: 관제가 보낸 셀 작업 목표 핸들(작업 지시 48 E: cell_demo 삭제).

        Returns:
            성공하면 OK. 한 팔이 없거나 끊기면 ARM_OFFLINE, 하위 작업이
            실패하면 그 사유, 취소되면 CANCELED.
        """
        goal = gh.request
        # [수정 2026-12-02] 셀 동작: 동작 파일의 두 팔 궤적
        plan = self._plan.get(id(goal), goal.job)     # 볶음밥 사이의 튀김이면 웍질을 함께 하는 동작
        if plan in self._motions:
            m = self._motions[plan]
            if plan != goal.job:
                self.get_logger().info(f'{goal.job}: 볶음밥 주걱 잡기 전에 끼움({plan})')
            # [수정 2026-12-19] 이름 동작 순서(볶음밥): 팔별 목록 + 구간 끝 합류.
            # 마스터 J6 사전 검사는 하지 않음(사용자 결정: 세 팔 READY 확인 + 각
            # 동작의 자체 진입 검사). 치킨·옛 자세 단위 경로는 아래 그대로
            if m['mode'] == tool_motion.PLAY_NAMED:
                return self._finish(gh, goal.job, self._run_named(gh, m))
            # 상위 피드백과 결과에는 관제의 작업명을 유지한다.
            job = wok_sync.PREVIEW if m.get('wok_preview') else goal.job
            if job in wok_sync.JOBS:
                speed = job_params.load(goal.params_json).get('speed', m['speed'])
                if type(speed) is not int or not 1 <= speed <= m['speed']:
                    return self._finish(gh, goal.job, 'BAD_PARAMS')
                m = dict(m, speed=speed)
            problem = self._check_cell_j6(gh, m) or self._check_arms(gh, m)
            if problem:
                return self._finish(gh, goal.job, problem)
            if job == wok_sync.PAIR:
                reason = self._run_wok(gh, job, m['speed'], 0., wok_sync.duration(job))
                return self._finish(gh, goal.job, reason)
            # [수정 2026-12-09] 자세 단위(mode steps): 자세마다 구간 하나,
            # 그 자세의 팔만 움직이고 끝나야 다음 자세(두 팔 차례 그대로)
            try:
                phases = tool_motion.plan_steps(job, m)
            except ValueError as exc:
                self.get_logger().warning(str(exc))
                return self._finish(gh, goal.job, 'BAD_PARAMS')
            extra = {'play': tool_motion.PLAY_STEPS, 'speed': m['speed']}
            total = sum(max(s.duration for s in ph.subjobs.values())
                        for ph in phases)
            if job == wok_sync.PREVIEW:
                extra['play'] = wok_sync.PREVIEW
                total += wok_sync.duration(job)
            self.get_logger().info(
                f'tool motion {goal.job}: {m["name"]}, {m["mode"]}, '
                f'{len(phases)} phase(s), {total:.1f} s planned')
        else:
            # [수정 2026-12-11] 작업 지시 48 E(T-115): 팀 동작 구간 계획
            # (MotionChoreographer.plan)·젓기 시간표·IK 안무(Choreographer)
            # 분기 삭제. _on_goal 이 도구 동작만 받으므로 여기 오지 않음
            return self._finish(gh, goal.job, 'NO_POSE')
        done = 0.0
        for index, ph in enumerate(phases):
            if job == wok_sync.PREVIEW and index == 19:
                reason = self._run_wok(gh, job, m['speed'], done, total)
                if reason != 'OK':
                    return self._finish(gh, goal.job, reason)
                done += wok_sync.duration(job)
            reason = self._run_phase(gh, goal, ph, done, total, extra)
            if reason != 'OK':
                return self._finish(gh, goal.job, reason)
            # [수정 2026-12-11] 작업 지시 48 E(T-115): 팀 동작 구간 계획의
            # commit 삭제(도구 동작은 따로 commit 하지 않았음)
            done += max(s.duration for s in ph.subjobs.values())
        return self._finish(gh, goal.job, 'OK')

    # [수정 2026-12-11] 작업 지시 48 E(T-115): _execute_timeline(젓기 시간표
    # 셀 작업)과 _execute_wok(웍 팔 STIR_FRY 웍질 궤적) 삭제

    # [수정 2026-12-19] 통합 3단계 1차: 이름 동작 순서 실행(신규)
    def _run_named(self, gh: ServerGoalHandle, m: dict) -> str:
        """이름 동작 순서를 구간별로 실행한다.

        시작 전에 순서의 팔 모두에 준비 확인(READY)을 보낸다. 구간마다 팔별
        목록을 동시에 실행하고, 구간의 팔이 모두 끝나야 다음 구간으로 간다.
        [수정 2026-12-24] 볶음밥이 접시를 놓은 뒤에는 하던 웍질을 기다리지 않고 주걱으로 간다(_after_plate).

        Args:
            gh: 셀 작업 목표 핸들.
            m: tool_motion.load_named 의 결과.

        Returns:
            'OK' 또는 첫 실패 사유(취소·정지·종료 포함).
        """
        goal = gh.request
        problem = self._check_arms(gh, m)
        if problem:
            return problem
        # 하위 작업에는 위치 정보만 넘김. speed·play·keyframes 는 싣지 않음
        # (관제가 speed 를 보내도 넘기지 않음: 속도는 각 팔의 설정)
        up = job_params.load_or_empty(goal.params_json)
        base = {k: up[k] for k in NAMED_PASS_KEYS if k in up}
        if goal.job == cook_order.RICE:
            self._poured = False
        if goal.job == cook_order.FRY and 'fry_time' in base:
            base['fry_time'] = self._fry_left(goal)     # 시작할 때 남은 시간(계획용). 대기할 때 다시 계산함
        def seconds(item):
            return wait_sec(item, base) if item[0] == 'wait' else item[-1]

        lens = [max(sum(map(seconds, lane)) for lane in lanes.values())
                for _, lanes in m['phases']]
        total, done = sum(lens), 0.0
        self.get_logger().info(
            f'named order {goal.job}: {len(lens)} phase(s), {total:.1f} s planned, '
            f'arms {", ".join(tool_motion.named_arms(m))}')
        started = time.monotonic()
        for n, ((name, lanes), ph_len) in enumerate(zip(m['phases'], lens)):
            # [수정 2026-12-23] 볶음밥은 주걱을 잡기 직전에 큐를 보고 튀김이 있으면 먼저 함
            if goal.job == cook_order.RICE:
                if _has_turner(lanes):
                    carry = self._carry
                    reason = (self._after_plate(gh, carry) if carry is not None and carry.thread
                              else self._fry_first(gh))
                    if reason != 'OK':
                        return reason
                else:       # [수정 2026-12-24] 다음이 주걱 구간이면 웍질을 이어 갈 준비
                    after = m['phases'][n + 1][1] if n + 1 < len(lens) else {}
                    arm = self._carry_arm(lanes, after)
                    self._carry = _Carry(gh, arm) if arm else None
            t0 = time.monotonic()
            self.get_logger().info(f'{goal.job}/{name} start: ' + '; '.join(
                f'{arm}=' + ' > '.join(f'wait{seconds(i):g}' if i[0] == 'wait' else item_text(i)
                                       for i in lane) for arm, lane in lanes.items()))
            reason = self._run_lanes(gh, name, lanes, base, done, total)
            self.get_logger().info(
                f'{goal.job}/{name} -> {reason} ({time.monotonic() - t0:.1f} s, '
                f'order {time.monotonic() - started:.1f} s)')
            if reason != 'OK':
                return reason
            done += ph_len
        return 'OK'

    def _fry_left(self, goal: ArmJob.Goal) -> float:
        """[수정 2026-12-23] 관제 fry_time 에서 지금까지 튀겨진 시간(큐에서 기다림·접시 준비 포함)을 뺀 남은 대기(초)."""
        return max(0.1, job_params.load_or_empty(goal.params_json)['fry_time'] - self._order.fried_sec(id(goal)))

    def _run_lanes(self, gh: ServerGoalHandle, phase: str, lanes: dict,
                   base: dict, done: float, total: float) -> str:
        """한 구간의 팔별 목록을 동시에 실행하고 모두 끝날 때까지 기다린다.

        한 팔이 실패하면 나머지 팔의 진행 중 하위 작업을 취소하고(action_wait
        가 취소 결과를 기다림) 그 팔의 다음 할 일은 보내지 않는다.

        Args:
            gh: 셀 작업 목표 핸들.
            phase: 구간 이름.
            lanes: 팔 id → [('motion', 이름, 초) | ('wait', 초)
                | ('wait', params 이름, 기본 초)].
                [수정 2026-12-22] ('after', 동작, 초), ('repeat', 동작, 끝 동작,
                쉬는 초, 초)는 tool_motion.load_named 설명 참고.
            base: 하위 작업 params_json 에 함께 실을 값.
            done: 앞 구간들의 예상 시간 합(초, 진행률용).
            total: 전체 예상 시간(초).

        [수정 2026-12-24] 이어 가는 웍질(_carry)이 있으면, 접시 구간은 그 팔을 기다리지 않고 끝나고 주걱
        구간은 그 팔에 새로 보내지 않고 돌던 웍질이 끝나기를 기다린다. 실패·멈춤은 두 구간이 함께 본다.

        Returns:
            'OK' 또는 첫 실패 사유.
        """
        carry = self._carry if self._carry is not None and self._carry.gh is gh else None
        resumed = carry is not None and carry.thread is not None
        failed, lock, halt = carry.sync if carry else ([], threading.Lock(), threading.Event())
        # [수정 2026-12-22] 다른 팔에 맞출 때 봄: 동작 이름 → 출발 시각, 끝남
        began = {i[1]: threading.Event() for lane in lanes.values()
                 for i in lane if i[0] == 'motion'}
        began_at, ended = {}, {name: threading.Event() for name in began}

        def on_begin(job: str) -> None:
            with lock:
                began_at.setdefault(job, time.monotonic())
            began[job].set()

        def repeat(arm: str, item: tuple, offset: float) -> str:
            _, job, until, rest, sec = item
            count = 0
            mine = carry if carry and arm == carry.arm else None

            def over() -> bool:
                return mine.over(ended[until]) if mine else ended[until].is_set()

            while True:
                at, before = mine and mine.where or (phase, offset)
                reason = self._named_motion(gh, arm, job, sec, at, base, stop,
                                            (before, sec, total), on_fail=fail)
                if reason != 'OK':
                    return reason
                count += 1
                # 쉬는 동안 끝 동작이 끝나면 바로 넘어감
                rest_end = time.monotonic() + rest
                while not over() and (time.monotonic() < rest_end or mine and mine.holding(ended[until])):
                    reason = stop()
                    if reason:
                        return reason
                    time.sleep(_POLL_SEC)
                if over():
                    self.get_logger().info(f'{gh.request.job}/{phase} {arm} {job} {count}번')
                    return stop() or 'OK'

        def after(item: tuple) -> str:
            while not began[item[1]].wait(_POLL_SEC):
                reason = stop()
                if reason:
                    return reason
            return self._named_wait(began_at[item[1]] + item[-1] - time.monotonic(), stop)

        def stop() -> str:
            return self._stop_reason(gh) or ('CANCELED' if halt.is_set() else '')

        def fail(reason: str) -> None:
            with lock:
                if not failed:
                    failed.append(reason)
                halt.set()

        def run(arm: str, lane: list) -> None:
            offset = done
            try:
                for item in lane:
                    sec = item[-1]
                    if item[0] == 'wait':
                        # [수정 2026-12-21] params 값 대기(예: 관제 fry_time)
                        sec = (self._fry_left(gh.request) if gh.request.job == cook_order.FRY
                               and item[1] == 'fry_time' and 'fry_time' in base else wait_sec(item, base))
                        reason = self._named_wait(sec, stop)
                    elif item[0] == 'after':
                        reason = after(item)
                    elif item[0] == 'repeat':
                        reason = repeat(arm, item, offset)
                    else:
                        reason = self._named_motion(gh, arm, item[1], item[2], phase,
                                                    base, stop, (offset, item[2], total),
                                                    lambda job=item[1]: on_begin(job), fail)
                    if reason != 'OK':
                        fail(reason)
                        return
                    if item[0] == 'motion':
                        on_begin(item[1])     # 피드백을 못 받았어도 끝났으면 출발한 것
                        ended[item[1]].set()
                    offset += sec
            except Exception as exc:   # noqa: BLE001  다른 팔도 멈추게 사유로 남김
                fail(f'{type(exc).__name__}: {exc}')

        if resumed:
            lane = lanes[carry.arm]
            carry.decide(ended[lane[-1][2]], (phase, done + sum(i[-1] for i in lane[:-1])))
        threads = {arm: threading.Thread(target=run, args=(arm, lane), daemon=True, name=f'lane-{arm}')
                   for arm, lane in lanes.items() if not (resumed and arm == carry.arm)}
        if carry and not resumed:
            carry.thread = threads[carry.arm]
        for t in threads.values():
            t.start()
        for t in threads.values():
            if not carry or t is not carry.thread:
                t.join()
        if carry:
            reason = self._stop_reason(gh)
            if resumed or failed or reason:
                carry.finish(reason)        # 멈출 사유가 있으면 웍질도 멈춘 뒤 끝냄
        return failed[0] if failed else (self._stop_reason(gh) or 'OK')

    def _named_motion(self, gh: ServerGoalHandle, arm: str, job: str, sec: float,
                      phase: str, base: dict, stop, times: tuple,
                      on_begin=None, on_fail=None) -> str:
        """팔 하나에 이름 동작 하나를 보내고 결과를 기다린다(재전송 없음).

        Args:
            gh: 셀 작업 목표 핸들.
            arm: 팔 id.
            job: 이름 동작(MOTION_*).
            sec: 예상 시간(초). 하위 목표 duration(대역 팔 재생 시간)과 진행률.
            phase: 구간 이름.
            base: params_json 에 함께 실을 값.
            stop: 멈출 사유를 돌려주는 함수.
            times: (앞 시간 합, 이 동작 예상 시간, 전체 예상 시간) 초.
            on_begin: [수정 2026-12-22] 팔이 움직이기 시작했을 때 부를 함수. 진행률이
                0 보다 큰 첫 피드백으로 봄(구동부는 이동 명령을 보낸 뒤에만 0 보다 크게 냄).
            on_fail: [수정 2026-12-22] 실패가 정해지면 취소 정리 전에 부를 함수.

        Returns:
            'OK'(팔이 정확히 성공을 돌려줌) 또는 실패 사유.
        """
        goal = gh.request
        # [수정 2026-12-23] 'RECOVER:<part>' 는 구동부 작업 RECOVER 에 part 만 실음
        name, _, part = job.partition(':')
        if name == cook_order.POUR:
            self._poured = True         # 보내기 전에 적음(보냈는지 불확실해도 부은 쪽으로 봄)
        child = ArmJob.Goal(task_id=goal.task_id, arm_id=arm, job=name,
                            duration=float(sec), params_json=json.dumps(
                                {'part': part} if part else dict(base, cell_job=goal.job, phase=phase)))
        self.get_logger().info(f'sub-goal {goal.job}/{phase} -> /{arm}/arm_job job={job}')
        t0 = time.monotonic()

        def feedback(fb) -> None:
            if on_begin and fb.feedback.progress > 0:
                on_begin()
            self._cell_feedback(gh, arm, fb, times)

        reason, _ = self._dispatch(gh, {arm: (child, feedback)},
                                   NAMED_RESULT_SEC.get(job), stop=stop, on_fail=on_fail)
        reason = reason or 'OK'
        self.get_logger().info(
            f'sub-goal {goal.job}/{phase} {arm} {job} -> {reason} '
            f'({time.monotonic() - t0:.1f} s)')
        return reason

    @staticmethod
    def _named_wait(sec: float, stop) -> str:
        """팔 목록 안의 대기(앞 동작 성공 뒤부터 셈). 멈출 사유가 생기면 바로 끝낸다."""
        end = time.monotonic() + sec
        while True:
            reason = stop()
            if reason:
                return reason
            left = end - time.monotonic()
            if left <= 0:
                return 'OK'
            time.sleep(min(_POLL_SEC, left))

    def _finish(self, gh: ServerGoalHandle, job: str,
                reason: str, recheck: bool = True) -> ArmJob.Result:
        """셀 작업 목표를 끝낸다(성공·취소·중단). recheck: OK 여도 끝내기 전에 멈출 사유를 한 번 더 볼지."""
        if reason == 'OK' and recheck:
            reason = self._stop_reason(gh) or reason
        self.get_logger().info(f'{job} -> {reason}')
        if reason == 'OK':
            gh.succeed()
        elif reason == 'CANCELED' and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()
        return ArmJob.Result(success=reason == 'OK', reason=reason)

    def _run_phase(self, gh: ServerGoalHandle, goal: ArmJob.Goal,
                   ph: Phase, t_done: float, t_total: float,
                   more: dict | None = None) -> str:
        """한 구간의 하위 작업들을 동시에 보내고 모두 끝날 때까지 기다린다.

        Args:
            gh: 상위(셀 작업) 목표 핸들.
            goal: 상위 목표.
            ph: 구간.
            t_done: 앞 구간들의 계획 시간 합(초, 진행률용).
            t_total: 셀 작업 전체 계획 시간(초).
            more: [수정 2026-12-02] 하위 작업 params_json 에 더 실을 값
                (셀 동작의 play, speed).

        Returns:
            'OK' 또는 실패 사유(ARM_OFFLINE, CANCELED, REJECTED, 팔의 사유).
        """
        extra = job_params.load_or_empty(goal.params_json)
        for key in ('cell_job', 'phase', 'play', 'keyframes'):
            extra.pop(key, None)
        extra.update(more or {})
        cell_job = goal.job
        # [수정 2026-12-11] 작업 지시 49: 장면 상태용 키프레임 이벤트 모으기
        # (events·fired) 삭제
        ph_len = max(s.duration for s in ph.subjobs.values())
        requests = {}
        for arm_id, sub in ph.subjobs.items():
            child = ArmJob.Goal(
                task_id=goal.task_id, arm_id=arm_id, job=sub.job,
                duration=float(sub.duration),
                params_json=json.dumps(sub.to_params(
                    cell_job, ph.name, **extra)))
            self.get_logger().info(
                f'sub-goal {cell_job}/{ph.name} -> /{arm_id}/arm_job '
                f'job={sub.job} duration={sub.duration:.2f} '
                f'keyframes={len(sub.keyframes)}')
            requests[arm_id] = (child, lambda fb, a=arm_id: self._cell_feedback(
                gh, a, fb, (t_done, ph_len, t_total)))
        reason, _ = self._dispatch(gh, requests)
        return reason or 'OK'

    # [수정 2026-12-14] 작업 지시 54(T-122)(R09-19): 신규. 신호를 받은 그 자리
    # (main 의 신호 처리기)에서 부름
    def begin_shutdown(self, why: str) -> bool:
        """종료 표시를 켠다(실행 중인 셀·팔 작업은 하위 작업을 취소하고 끝냄).

        Args:
            why: 신호 이름(로그용).

        Returns:
            처음 받은 신호면 True.
        """
        first = not self.stopping.is_set()
        if first:
            self._stop_t = time.monotonic()
            self.get_logger().warning(
                f'{why}: shutting down, canceling arm sub-jobs '
                f'({SHUTDOWN_REASON})')
        self.stopping.set()
        return first

    # [수정 2026-12-14] 작업 지시 54(T-122)(R09-19): 신규
    def shutdown_ready(self) -> bool:
        """종료 신호 뒤 바깥 작업이 모두 끝났거나 유예 시간이 지났는지.

        Returns:
            종료 신호 뒤 바깥 작업(_busy)이 없거나 SHUTDOWN_GRACE_SEC 가
            지났으면 True. 종료 신호 전이면 False.
        """
        if not self.stopping.is_set():
            return False
        if self._stop_t is None:
            self._stop_t = time.monotonic()
        with self._busy_lock:
            idle = not self._busy and self._order.idle()
        return idle or time.monotonic() - self._stop_t >= SHUTDOWN_GRACE_SEC

    # [수정 2026-12-05] 작업 지시 28 10.2 2번: 신규
    def _stop_reason(self, gh: ServerGoalHandle) -> str:
        """지금 멈춰야 하는 사유.

        Args:
            gh: 실행 중인 상위 목표 핸들.

        Returns:
            'CANCELED'(관제 취소), 'E_STOP'(정지 목록), 'FMS_LOST'(생존 신호
            끊김) 또는 ''.
        """
        if gh.is_cancel_requested:
            return 'CANCELED'
        # [수정 2026-12-14] 작업 지시 54(T-122): 노드 종료
        if self.stopping.is_set():
            return SHUTDOWN_REASON
        return self._fms.reason()

    def _cell_feedback(self, gh: ServerGoalHandle, arm_id: str, fb,
                       times: tuple) -> None:
        """하위 작업 피드백을 상위 목표의 진행으로 낸다.

        Args:
            gh: 상위 목표 핸들.
            arm_id: 피드백을 보낸 팔.
            fb: 팔의 피드백 메시지.
            times: (앞 구간 합, 이 구간 길이, 전체 길이) 초.
        """
        phase = fb.feedback.phase
        t_done, ph_len, t_total = times
        if gh.is_active and t_total > 0:
            prog = (t_done + fb.feedback.progress * ph_len) / t_total
            gh.publish_feedback(ArmJob.Feedback(
                phase=f'{gh.request.job}:{arm_id}:{phase}',
                progress=float(min(1.0, prog))))

    # [수정 2026-12-11] 작업 지시 49: _apply_event(키프레임 이벤트 → 장면
    # 상태)와 _publish_scene(/frybot_arm/cell_state 발행) 삭제

    # [수정 2026-12-04] 신규: 상위 목표의 메뉴(params_json 의 menu)
    @staticmethod
    def _menu(goal: ArmJob.Goal) -> str:
        # [수정 2026-12-11] 작업 지시 48 C(T-113): job_params 로 읽음
        return str(job_params.load_or_empty(goal.params_json).get('menu', ''))

    # 팔의 피드백을 Task Manager 쪽 목표로 그대로 전달(끝난 목표는 버림)
    @staticmethod
    def _feedback(gh: ServerGoalHandle, fb) -> None:
        if gh.is_active:
            gh.publish_feedback(fb.feedback)


# [수정 2026-12-11] 작업 지시 48 E(T-115): _SubGoal(TimelineRun 의 하위 작업
# 객체) 삭제


# [수정 2026-12-24] 신규: _run_named 에 있던 확인을 옮김
def _has_turner(lanes: dict) -> bool:
    """구간의 팔별 할 일에 주걱 잡기가 있는지."""
    return any(i[:2] == ('motion', cook_order.TURNER) for lane in lanes.values() for i in lane)


# [수정 2026-12-04] 신규: 구간 길이(가장 긴 하위 작업, 초)
def _phase_len(ph: Phase) -> float:
    return max(s.duration for s in ph.subjobs.values())


# [수정 2026-12-14] 작업 지시 54(T-122): 신규. 종료 신호 뒤 EXIT_LIMIT_SEC
# 가 지나도 프로세스가 남으면 바로 끝냄
def _exit_after(sec: float) -> None:
    """정한 시간 뒤 프로세스를 바로 끝낸다(데몬 스레드에서 부름).

    Args:
        sec: 기다릴 시간(s).
    """
    time.sleep(sec)
    sys.stderr.write(f'master_controller: not exited {sec:g} s after the '
                     'shutdown signal, exiting now\n')
    sys.stderr.flush()
    os._exit(1)


def main() -> None:
    """Master Controller 노드를 8 스레드 실행기로 돌린다.

    [수정 2026-12-14] 작업 지시 54(T-122, R09-19): 종료 신호(SIGINT·
    SIGTERM)는 rclpy 기본 처리기 대신 여기서 받아 종료 표시를 켬. 실행
    중인 작업이 하위 작업을 취소하고 SHUTDOWN 으로 끝날 때까지(최대
    SHUTDOWN_GRACE_SEC) 실행기를 더 돌린 뒤 끝냄.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ArmMasterController()
    # 팔마다 실행 중인 작업이 스레드 하나를 잡고 있음
    # [수정 2026-12-23] 8 → 16: 큐에서 기다리는 주문마다 스레드 하나를 씀(관제가 보내는 조리는 최대 6건)
    executor = MultiThreadedExecutor(num_threads=16)
    executor.add_node(node)

    def on_signal(signum, _frame) -> None:
        if node.begin_shutdown(signal.Signals(signum).name):
            threading.Thread(target=_exit_after, args=(EXIT_LIMIT_SEC,),
                             daemon=True).start()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        while rclpy.ok() and not node.shutdown_ready():
            executor.spin_once(timeout_sec=0.1)
    finally:
        # 마지막 spin_once가 예약한 콜백이 실행기 가드 해제와 겹치지 않도록
        # 새 입력을 끊고 한 주기만 비운다. SDK 작업의 무기한 종료 대기는 금지.
        executor.remove_node(node)
        if rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
        # [수정 2026-12-17] 구버전 rclpy 장비에서 실행해도 TypeError 가 없게
        ros_compat.shutdown_executor(executor)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
