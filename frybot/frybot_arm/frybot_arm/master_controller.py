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
"""
# [수정 2026-12-04] 정정 1: import 묶음을 가이드 순서로(ruff I001, 한 줄씩)
import json

# [수정 2026-12-04] os, get_package_share_directory: 자세 파일 기본 경로
# [수정 2026-12-14] 작업 지시 54(T-122): signal·sys 추가(종료 신호를 직접 받음)
import os
import signal
import sys
import threading
import time

from action_msgs.msg import GoalStatus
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
# [수정 2026-12-11] 작업 지시 49: 장면 상태 발행과 함께 DurabilityPolicy·
# QoSProfile·String import 삭제

from frybot_arm import ARM_IDS
from frybot_arm import MASTER_ACTION
# [수정 2026-12-10] 젯코봇 도구 동작(config/cell_motions.yaml)
from frybot_arm import job_params
from frybot_arm import tool_motion

# [수정 2026-12-11] 작업 지시 48 E(T-115): 공용 자료형은 cell_types 에서.
# 셀 작업 시간표(TimelineRun)·CELL_JOBS·WOK_JOBS 는 지움
from frybot_arm.cell_types import CELL_ID
from frybot_arm.cell_types import Phase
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
# _wait_results 2 s 포함), 이 시간(s) 안에 끝나지 않으면 프로세스를 바로 끝냄
SHUTDOWN_REASON = 'SHUTDOWN'
SHUTDOWN_GRACE_SEC = 3.0
EXIT_LIMIT_SEC = 4.5
# [수정 2026-12-11] 작업 지시 49: 장면 상태의 처음 값(cell_types.SCENE0)
# 안내 주석 삭제(장면 상태 발행 삭제)


class ArmMasterController(Node):
    """조리 팔 작업을 받아 팔별 Arm Controller 로 넘기는 노드."""

    def __init__(self) -> None:
        # [수정 2026-11-18] P2: 노드 이름을 실행 파일과 같게
        super().__init__('master_controller')
        p = self.declare_parameter
        # arm_ids: 넘길 팔 목록. server_wait_sec: 팔 액션 서버를 기다릴 시간
        arm_ids = p('arm_ids', list(ARM_IDS)).value
        self._server_wait = p('server_wait_sec', 2.0).value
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
            lambda m: self._fms.beat(m.estop), 10, callback_group=cb)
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
        self._busy_lock = threading.Lock()
        # [수정 2026-12-14] 작업 지시 54(T-122)(R09-19): 노드 종료 표시. 켜지면
        # _stop_reason 이 SHUTDOWN 을 돌려 하위 작업을 취소하고, 새 작업은
        # 거절. 전에는 Ctrl+C 에 실행기만 빠져나가 하위 목표를 취소하지 않았고
        # 작업 스레드에서 RCLError(context invalid) traceback 이 났음
        self.stopping = threading.Event()
        self._stop_t = None
        # [수정 2026-12-02] 셀 동작(두 팔 협동 동작 파일)
        self._motions = self._load_motions(p('cell_motions', '').value)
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
    def _load_motions(self, path: str) -> dict:
        """셀 동작 설정을 읽는다. 실패하면 셀 동작 없이 뜬다.

        Args:
            path: cell_motions.yaml 경로. 비우면 설치된 기본 파일, 'none'
                이면 끔.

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
            if m['mode'] != tool_motion.PLAY_STEPS:
                self.get_logger().error(
                    f'tool motion {job}: mode {m["mode"]} 은 지원 안 함(steps 만)')
                del motions[job]
                continue
            missing = [a for a in m['arms'] if a not in self._arms]
            if missing:
                self.get_logger().error(
                    f'cell motion {job}: arms not in arm_ids: {missing}')
                del motions[job]
        return motions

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
        m = self._motions.get(goal.job)
        if not m:
            return sorted(self._arms)
        # 협동 궤적(mode traj)은 arms, 자세 단위(mode steps, 볶음밥 22)는
        # steps 의 팔 이름에 팔이 있음(steps 면 arms 가 비어 있음)
        arms = set(m.get('arms') or {}) | {
            s[0] for s in m.get('steps') or ()}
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
            used = {a: self._busy[a] for a in arms if a in self._busy}
            if used:
                self.get_logger().warning(
                    f'{goal.arm_id}/{goal.job} rejected: arm busy '
                    + ', '.join(f'{a} <- {w}' for a, w in used.items()))
                return GoalResponse.REJECT
            for a in arms:
                self._busy[a] = (f'{goal.arm_id}/{goal.job}'
                                 f'({goal.task_id or "-"})')
        return GoalResponse.ACCEPT

    def _release(self, goal: ArmJob.Goal) -> None:
        """작업이 쓰던 팔 표시를 지운다(결과를 돌려주기 전)."""
        with self._busy_lock:
            for a in self._goal_arms(goal):
                self._busy.pop(a, None)

    # [수정 2026-12-11] 작업 지시 47 C-5(T-109): 본문은 _run_goal, 여기서는
    # 끝난 뒤(결과를 돌려주기 전) 팔 표시를 지움
    def _execute(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업을 실행하고, 결과를 돌려주기 전에 쓰던 팔 표시를 지운다.

        Args:
            gh: Task Manager 가 보낸 목표의 핸들.

        Returns:
            _run_goal 의 결과.
        """
        try:
            return self._run_goal(gh)
        finally:
            self._release(gh.request)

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
        arm = self._arms[goal.arm_id]
        if not arm.wait_for_server(timeout_sec=self._server_wait):
            gh.abort()
            return ArmJob.Result(success=False, reason='ARM_OFFLINE')
        sent = arm.send_goal_async(
            goal, feedback_callback=lambda fb: self._feedback(gh, fb))
        while not sent.done():
            time.sleep(_POLL_SEC)
        child = sent.result()
        if not child.accepted:
            gh.abort()
            return ArmJob.Result(success=False, reason='REJECTED')
        # 결과를 기다리며, 취소 요청이 오면 팔 쪽 목표에 한 번 넘김
        result_future = child.get_result_async()
        cancel_sent = False
        why = ''   # [수정 2026-12-05] 작업 지시 28 2번: 관제 정지 사유
        while not result_future.done():
            stop = self._stop_reason(gh)
            if stop and not cancel_sent:
                child.cancel_goal_async()
                cancel_sent = True
                why = '' if stop == 'CANCELED' else stop
            time.sleep(_POLL_SEC)
        # 팔의 결과 상태대로 이 목표도 끝냄(취소, 성공, 그 밖은 중단)
        wrapped = result_future.result()
        result = wrapped.result
        # [수정 2026-12-05] 작업 지시 28 2번: 관제 정지로 취소했으면 그 사유로
        # 중단(취소 요청이 없는 목표는 canceled 로 끝낼 수 없음)
        if why and not result.success:
            gh.abort()
            result.reason = why
        elif wrapped.status == GoalStatus.STATUS_CANCELED:
            gh.canceled()
            result.reason = result.reason or 'CANCELED'
        elif result.success:
            gh.succeed()
            # [수정 2026-12-11] 작업 지시 48 E(T-115): 대기 자세 복귀 뒤 웍질을
            # 처음(toss1)부터 하게 하던 처리 삭제(웍질 궤적을 지움)
        else:
            gh.abort()
        return result

    # ---- [수정 2026-12-01] 양팔 조리 셀 ----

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
        if goal.job in self._motions:
            m = self._motions[goal.job]
            # [수정 2026-12-09] 자세 단위(mode steps): 자세마다 구간 하나,
            # 그 자세의 팔만 움직이고 끝나야 다음 자세(두 팔 차례 그대로)
            phases = tool_motion.plan_steps(goal.job, m)
            extra = {'play': tool_motion.PLAY_STEPS, 'speed': m['speed']}
            total = sum(max(s.duration for s in ph.subjobs.values())
                        for ph in phases)
            self.get_logger().info(
                f'tool motion {goal.job}: {m["name"]}, {m["mode"]}, '
                f'{len(phases)} phase(s), {total:.1f} s planned')
        else:
            # [수정 2026-12-11] 작업 지시 48 E(T-115): 팀 동작 구간 계획
            # (MotionChoreographer.plan)·젓기 시간표·IK 안무(Choreographer)
            # 분기 삭제. _on_goal 이 도구 동작만 받으므로 여기 오지 않음
            return self._finish(gh, goal.job, 'NO_POSE')
        done = 0.0
        for ph in phases:
            reason = self._run_phase(gh, goal, ph, done, total, extra)
            if reason != 'OK':
                return self._finish(gh, goal.job, reason)
            # [수정 2026-12-11] 작업 지시 48 E(T-115): 팀 동작 구간 계획의
            # commit 삭제(도구 동작은 따로 commit 하지 않았음)
            done += max(s.duration for s in ph.subjobs.values())
        return self._finish(gh, goal.job, 'OK')

    # [수정 2026-12-11] 작업 지시 48 E(T-115): _execute_timeline(젓기 시간표
    # 셀 작업)과 _execute_wok(웍 팔 STIR_FRY 웍질 궤적) 삭제

    def _finish(self, gh: ServerGoalHandle, job: str,
                reason: str) -> ArmJob.Result:
        """셀 작업 목표를 끝낸다(성공·취소·중단)."""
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
        # 모든 팔이 보여야 시작(한 팔이라도 없으면 아무 팔도 움직이지 않음)
        for arm_id in ph.subjobs:
            if not self._arms[arm_id].wait_for_server(
                    timeout_sec=self._server_wait):
                self.get_logger().warning(f'{arm_id} offline')
                return 'ARM_OFFLINE'
        # [수정 2026-12-11] 작업 지시 48 C(R09-22, T-113): JSON 객체가 아니면
        # 빈 값(전에는 목록·숫자면 update 에서 예외로 셀 작업이 끝나지 않음)
        extra = job_params.load_or_empty(goal.params_json)
        extra.update(more or {})
        cell_job = goal.job
        # [수정 2026-12-11] 작업 지시 49: 장면 상태용 키프레임 이벤트 모으기
        # (events·fired) 삭제
        ph_len = max(s.duration for s in ph.subjobs.values())
        sent = {}
        for arm_id, sub in ph.subjobs.items():
            child = ArmJob.Goal(
                task_id=goal.task_id, arm_id=arm_id, job=sub.job,
                duration=float(sub.duration),
                params_json=json.dumps(sub.to_params(
                    cell_job, ph.name, **{k: v for k, v in extra.items()
                                          if k != 'keyframes'})))
            self.get_logger().info(
                f'sub-goal {cell_job}/{ph.name} -> /{arm_id}/arm_job '
                f'job={sub.job} duration={sub.duration:.2f} '
                f'keyframes={len(sub.keyframes)}')
            sent[arm_id] = self._arms[arm_id].send_goal_async(
                child, feedback_callback=(
                    lambda fb, a=arm_id: self._cell_feedback(
                        gh, a, fb, (t_done, ph_len, t_total))))
        handles = {}
        while len(handles) < len(sent):
            for arm_id, fut in sent.items():
                if arm_id not in handles and fut.done():
                    handles[arm_id] = fut.result()
            time.sleep(_POLL_SEC)
        if not all(h.accepted for h in handles.values()):
            self._cancel_all(handles)
            return 'REJECTED'
        results = {a: h.get_result_async() for a, h in handles.items()}
        gone = {a: None for a in handles}
        while not all(f.done() for f in results.values()):
            # [수정 2026-12-05] 작업 지시 28 2번: 취소와 관제 정지
            stop = self._stop_reason(gh)
            if stop:
                self._cancel_all(handles, results)
                self._wait_results(results)
                return stop
            now = time.time()
            for a, f in results.items():
                if f.done():
                    res = f.result()
                    if res.status != GoalStatus.STATUS_SUCCEEDED:
                        self._cancel_all(handles, results)
                        self._wait_results(results)
                        return res.result.reason or 'ARM_FAIL'
                    continue
                # 하위 작업 중 팔 노드가 사라지면 결과가 오지 않음
                if self._arms[a].server_is_ready():
                    gone[a] = None
                elif gone[a] is None:
                    gone[a] = now
                elif now - gone[a] > _OFFLINE_SEC:
                    self.get_logger().warning(f'{a} went offline')
                    self._cancel_all(handles, results)
                    return 'ARM_OFFLINE'
            time.sleep(_POLL_SEC)
        for a, f in results.items():
            res = f.result()
            self.get_logger().info(
                f'sub-result {cell_job}/{ph.name} <- {a} '
                f'success={res.result.success} reason={res.result.reason}')
            if res.status != GoalStatus.STATUS_SUCCEEDED:
                return res.result.reason or 'ARM_FAIL'
        # [수정 2026-12-11] 작업 지시 49: 구간 끝에 놓친 키프레임 이벤트를
        # 장면 상태에 적용하던 부분 삭제
        return 'OK'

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
            idle = not self._busy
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

    def _cancel_all(self, handles: dict, results: dict | None = None):
        """끝나지 않은 하위 작업을 모두 취소한다."""
        for a, h in handles.items():
            if results is None or not results[a].done():
                h.cancel_goal_async()
                self.get_logger().info(f'cancel {a} sub-job')

    @staticmethod
    def _wait_results(results: dict, timeout: float = 2.0) -> None:
        """취소한 하위 작업의 결과를 잠깐 기다린다."""
        t0 = time.time()
        while (not all(f.done() for f in results.values())
               and time.time() - t0 < timeout):
            time.sleep(_POLL_SEC)

    # [수정 2026-12-11] 작업 지시 49: 키프레임 이벤트 적용(인자 events·
    # fired)을 지우고 진행률 전달만 남김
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
    executor = MultiThreadedExecutor(num_threads=8)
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
        executor.shutdown(timeout_sec=0, wait_for_threads=False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
