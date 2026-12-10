"""FrybotArm Master Controller: 조리 구역의 창구.

SW 아키텍처 v016: Task Manager --ROS2--> FrybotArm Master Controller
--ROS2--> FrybotArm Controller (A, B).

Task Manager 는 조리 팔 작업을 모두 /frybot_arm/arm_job 으로 보내고,
Master Controller 가 목표의 arm_id 를 보고 해당 팔의 /<arm_id>/arm_job 으로
넘깁니다. 피드백·결과와 취소 요청을 그대로 전달합니다. 실물 구동부
cook_arm_driver 는 취소를 받고, 대역 arm_controller 는 키프레임 하위
작업만 받습니다(그 밖의 작업은 끝까지 감). [수정 2026-12-01] 작업 지시 24 C:
주석 정정.
팔 A/B 사이의 순서와 자원
(튀김기, 웍) 조율은 지금처럼 Task Manager(fleet_core 의 조리 셀 조율)가
하며, 여기서는 하지 않습니다.

[수정 2026-12-01] 양팔 조리 셀(파라미터 cook_cell:=true 일 때만):
  - arm_id = cook_cell 인 셀 작업(STIR_ASSIST, PLATE, PLACE_HANDOFF)을
    choreography 로 구간별 두 팔 하위 작업으로 풀어 동시에 보내고, 두 팔이
    모두 끝나야 다음 구간으로 갑니다(맞추는 점은 Master, 팔끼리는 통신하지
    않음). 한 팔이 없거나(ARM_OFFLINE) 실패·취소되면 다른 팔의 하위 작업을
    취소하고 그 사유로 끝냅니다.
  - cook_arm_b 의 STIR_FRY 는 wok_toss.py 가 만든 웍질 궤적(기본 two_pose:
    크랭크의 두 자세 0.6초 왕복)의 키프레임으로 바꿔 보냅니다. 실물
    구동부(cook_arm_driver)는 키프레임을 쓰지 않고 자기 자세표로 움직임
    ([수정 2026-12-01] 작업 지시 24 C: 주석 정정).
  - 장면 상태(그리퍼 닫힘·열림, 접시·음식 위치)를 /frybot_arm/cell_state
    (std_msgs/String JSON, latched)로 냅니다.
  - [수정 2026-12-04] cell_plan:=motion(기본)이면 IK 배치(choreography) 대신
    구동부와 같은 자세 파일(poses_file, config/cook_arm_poses.yaml)의 팀
    동작 구간으로 하위 작업과 키프레임을 만듭니다(cell_motion.py). 웍질은
    toss1(화구로 가며 웍질 1) / toss2(웍질 2 뒤 준비 자세로)를 번갈아
    보내고, 젓기는 grab(주걱 잡기) → stir 두 구간입니다. 한 팔 작업도 자세
    파일에 궤적이 있으면(예: cook_arm_b PLATE, menu SEASONED = 치킨담기2)
    키프레임으로 바꿔 보냅니다. cell_plan:=ik 이면 2026-12-01 과 같습니다.
  - [수정 2026-12-04] 정정 3(사용자·기획 확정): 관제는 공정 단계마다 작업
    하나를 보냅니다(볶음밥: cook_arm_b STIR_FRY → 셀 STIR_ASSIST →
    cook_arm_b STIR_FRY → 셀 PLATE → 셀 PLACE_HANDOFF). 자세 파일의
    cell_timelines 에 있는 셀 작업(젓기 STIR_ASSIST)은 Master 가 셀 작업
    시작부터 잰 시각에 팔마다 하위 작업을 보냅니다(두 팔이 원본처럼 겹침,
    cell_motion.TimelineRun). 하위 작업 하나가 실패·취소되면 다른 팔 것도
    취소하고 그 사유로 끝내며, 앞 하위 작업이 늦게 끝나면 끝난 직후 보내고
    경고합니다. 정정 1 의 셀 STIR_FRY(웍질·젓기 묶음)는 폐기해 받지
    않습니다(시간표에서 지움). cell_plan:=ik 는 2026-12-01 구간 방식.
cook_cell:=false(기본, 가상 매장 sim.launch.py)이면 예전과 같습니다.

[수정 2026-12-10] 젯코봇 도구 동작(config/cell_motions.yaml, cook_cell 과 상관없이
  켜짐): 여기 적힌 셀 작업(예: COOK_FRIED_RICE, COOK_FRIED_CHICKEN, 볶음밥
  조각 PICK_PLATE 등)은 젯코봇 도구에서 만든 동작 파일의 자세 목록을 자세마다
  구간 하나(그 팔만)로 보내고, 하위 작업 params_json 에 play = "steps" 를
  실어 구동부가 자세 하나씩 실행합니다. 설명: frybot_arm/tool_motion.py
"""
# [수정 2026-12-04] 정정 1: import 묶음을 가이드 순서로(ruff I001, 한 줄씩)
import json

# [수정 2026-12-04] os, get_package_share_directory: 자세 파일 기본 경로
import os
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
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import String

from frybot_arm import ARM_IDS
from frybot_arm import MASTER_ACTION
# [수정 2026-12-10] 젯코봇 도구 동작(config/cell_motions.yaml)
from frybot_arm import tool_motion

# [수정 2026-12-04] 정정 1: 셀 작업 시간표 실행
from frybot_arm.cell_motion import TimelineRun
from frybot_arm.choreography import CELL_ID
from frybot_arm.choreography import CELL_JOBS
from frybot_arm.choreography import SCENE0
from frybot_arm.choreography import WOK_JOBS
from frybot_arm.choreography import Phase
from frybot_arm.fms_watch import FmsWatch
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import FleetHeartbeat

# 하위 팔의 목표 수락·결과를 기다릴 때 확인 간격(초)
_POLL_SEC = 0.02
# [수정 2026-12-01] 셀 작업 중 팔 액션 서버가 이 시간(초) 넘게 보이지
# 않으면 그 팔이 끊긴 것으로 봄(ARM_OFFLINE)
_OFFLINE_SEC = 1.0
# [수정 2026-12-01] 작업 지시 24 arm B-9: 장면 상태의 처음 값은
# choreography.SCENE0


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
                             list(arm_ids) + [CELL_ID])
        self._fms_warned = False
        self.create_subscription(
            FleetHeartbeat, '/fms/heartbeat',
            lambda m: self._fms.beat(m.estop), 10, callback_group=cb)
        # [수정 2026-12-01] 양팔 조리 셀(cook_cell:=true 일 때만 켬)
        self._chor = None
        self._wok_at_hold = False
        self._scene = dict(SCENE0)
        # [수정 2026-12-04] 팀 동작 구간 계획(cell_plan:=motion)과 웍 팔 id
        self._motion = None
        self._wok_arm = ''
        self._cell_plan = p('cell_plan', 'motion').value
        self._poses_file = p('poses_file', '').value
        if p('cook_cell', False).value:
            self._setup_cell(p('cell_config', '').value)
        # [수정 2026-12-02] 셀 동작(두 팔 협동 동작 파일)
        self._motions = self._load_motions(p('cell_motions', '').value)
        self.get_logger().info(
            f'arm master controller up: {", ".join(self._arms)}'
            + (f' + {CELL_ID} ({self._cell_plan})' if self._cell_on
               else '')
            # [수정 2026-12-02] 젯코봇 도구 동작
            + (f', tool motions: {", ".join(self._motions)}'
               if self._motions else ''))

    # [수정 2026-12-04] 셀이 켜졌는지(IK 또는 팀 동작 구간)
    @property
    def _cell_on(self) -> bool:
        return self._chor is not None or self._motion is not None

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

    # [수정 2026-12-01] 새 메서드: 셀 배치·자세 표 준비
    def _setup_cell(self, path: str) -> None:
        """셀 설정을 읽고 IK 자세 표를 만든다. 실패하면 셀을 끈다."""
        from frybot_arm.cook_cell import load_config
        # [수정 2026-12-04] 팀 동작 구간: IK 없이 자세 파일만 읽음
        if self._cell_plan == 'motion':
            self._setup_motion(load_config(path or None))
            return
        from frybot_arm.choreography import Choreographer
        from frybot_arm.cook_cell import CookCell
        cell = CookCell(load_config(path or None))
        chor = Choreographer(cell)
        if not chor.ok:
            self.get_logger().error(
                f'cook_cell IK failed: {", ".join(chor.failed())} '
                '- cell jobs disabled')
            return
        missing = [a for a in (cell.left, cell.right) if a not in self._arms]
        if missing:
            self.get_logger().error(f'cook_cell arms not in arm_ids: '
                                    f'{missing} - cell jobs disabled')
            return
        self._chor = chor
        self._wok_arm = cell.left
        self._make_scene_pub()
        lay = cell.layout
        self.get_logger().info(
            f'cook_cell: spacing {lay["spacing"]:.2f} m, burner '
            f'({lay["burner"][0]:.2f}, {lay["burner"][1]:.2f}), inward '
            f'{lay["inward"]:.0f} deg, handle {cell.handle_deg:.0f} deg')

    # [수정 2026-12-04] 신규: 팀 동작 구간 계획 준비
    def _setup_motion(self, cfg: dict) -> None:
        """자세 파일을 읽어 cell_motion 계획기를 만든다. 실패하면 셀을 끈다.

        Args:
            cfg: cook_cell.yaml(팔 id 를 읽음).
        """
        from frybot_arm.cell_motion import MotionChoreographer
        lay = cfg['layout']
        left, right = lay['left_arm'], lay['right_arm']
        missing = [a for a in (left, right) if a not in self._arms]
        if missing:
            self.get_logger().error(f'cook_cell arms not in arm_ids: '
                                    f'{missing} - cell jobs disabled')
            return
        path = self._poses_file or os.path.join(
            get_package_share_directory('frybot_arm'), 'config',
            'cook_arm_poses.yaml')
        try:
            self._motion = MotionChoreographer(path, left, right)
        except (OSError, ValueError) as e:
            self.get_logger().error(f'cook_cell motion: {e} - cell jobs '
                                    'disabled')
            return
        self._wok_arm = left
        self._make_scene_pub()
        self.get_logger().info(f'cook_cell motion plan: {path}')

    def _make_scene_pub(self) -> None:
        """[수정 2026-12-04] _setup_cell 에서 나눔: 장면 상태 발행 준비."""
        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_scene = self.create_publisher(
            String, '/frybot_arm/cell_state', qos)
        self._publish_scene()

    def _on_goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """모르는 팔로 가는 작업과 관제가 세운 동안의 작업은 받지 않는다."""
        # [수정 2026-12-05] 작업 지시 28 10.2 2번
        why = self._fms.reason()
        if why:
            self.get_logger().warning(f'{goal.job} rejected: {why}')
            return GoalResponse.REJECT
        # [수정 2026-12-01] 셀 작업은 셀이 켜져 있고 아는 작업일 때만
        if goal.arm_id == CELL_ID:
            # [수정 2026-12-02] 젯코봇 도구 동작은 cook_cell 과 상관없이 받음
            if goal.job in self._motions:
                return GoalResponse.ACCEPT
            # [수정 2026-12-04] 팀 동작 구간 계획도 셀이 켜진 것으로 봄
            # [수정 2026-12-04] 정정 1·3: 자세 파일 시간표의 셀 작업도
            known = goal.job in CELL_JOBS or (
                self._motion is not None
                and goal.job in self._motion.timelines)
            if not self._cell_on or not known:
                self.get_logger().warning(
                    f'cell job rejected: {goal.job!r} '
                    f'(cell {"on" if self._cell_on else "off"})')
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT
        if goal.arm_id not in self._arms:
            self.get_logger().warning(f'unknown arm_id: {goal.arm_id!r}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh: ServerGoalHandle) -> ArmJob.Result:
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
        if not self._fms.ever and not self._fms_warned:
            self._fms_warned = True
            self.get_logger().warning(
                'no /fms/heartbeat received yet: running without the Task '
                'Manager liveness / emergency-stop check (stand-alone test)')
        # [수정 2026-12-01] 셀 작업과 셀 모드의 웍 팔 웍질
        if goal.arm_id == CELL_ID:
            return self._execute_cell(gh)
        # [수정 2026-12-04] 웍 팔 id 는 _wok_arm(두 계획 방식 공통)
        if (self._cell_on and goal.job in WOK_JOBS
                and goal.arm_id == self._wok_arm):
            return self._execute_wok(gh)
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
            # [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀 뒤 웍 팔은
            # 화구 위에 있지 않으므로 다음 웍질은 처음(toss1, 접근 포함)부터
            if goal.job == 'RECOVER' and goal.arm_id == self._wok_arm:
                self._wok_at_hold = False
                if self._motion is not None:
                    self._motion.reset_wok()
        else:
            gh.abort()
        return result

    # ---- [수정 2026-12-01] 양팔 조리 셀 ----

    def _execute_cell(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """셀 작업 하나를 구간별로 두 팔에 보내고 맞춘다.

        Args:
            gh: 관제(또는 cell_demo)가 보낸 셀 작업 목표 핸들.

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
            # [수정 2026-12-01] 작업 지시 24 arm A-12: plan() 의 duration 인자 삭제
            # [수정 2026-12-04] 팀 동작 구간 계획이면 메뉴를 넘기고, 작업 값이
            # 없으면 NO_POSE
            # [수정 2026-12-04] 정정 1: 시간표가 있는 셀 작업은 팔별 시각으로
            if (self._motion is not None
                    and goal.job in self._motion.timelines):
                return self._finish(gh, goal.job, self._execute_timeline(gh))
            if self._motion is not None:
                try:
                    plan = self._motion.plan(goal.job, self._menu(goal))
                except ValueError as e:
                    self.get_logger().warning(f'{goal.job}: {e}')
                    return self._finish(gh, goal.job, 'NO_POSE')
            else:
                plan = self._chor.plan(goal.job)
            phases, extra, total = plan.phases, {}, plan.duration
            self.get_logger().info(
                f'cell job {goal.job}: {len(plan.phases)} phase(s), '
                f'{plan.duration:.1f} s planned')
        done = 0.0
        for ph in phases:
            reason = self._run_phase(gh, goal, ph, done, total, extra)
            if reason != 'OK':
                return self._finish(gh, goal.job, reason)
            # [수정 2026-12-10] 도구 동작은 팀 동작 구간 계획과 따로(commit 안 함)
            if self._motion is not None and goal.job not in self._motions:
                self._motion.commit([ph])
            done += max(s.duration for s in ph.subjobs.values())
        return self._finish(gh, goal.job, 'OK')

    # [수정 2026-12-04] 정정 1·3(사용자 결정): 두 팔이 함께 하는 셀 작업(젓기)
    # 의 팔별 타이밍은 Master. 시간표(자세 파일 cell_timelines)대로 보냄
    def _execute_timeline(self, gh: ServerGoalHandle) -> str:
        """시간표 셀 작업을 팔마다 정해진 시각에 보내고 끝까지 맞춘다.

        Args:
            gh: 셀 작업 목표 핸들.

        Returns:
            'OK', 'CANCELED', 'NO_POSE', 'ARM_OFFLINE', 'REJECTED' 또는
            하위 작업의 실패 사유(그때 다른 팔 하위 작업은 취소함).
        """
        goal = gh.request
        job = goal.job
        try:
            items = self._motion.timeline(job, self._menu(goal))
        except ValueError as e:
            self.get_logger().warning(f'{job}: {e}')
            self._motion.reset_wok()
            return 'NO_POSE'
        arms = sorted({a for _, ph in items for a in ph.subjobs})
        # 모든 팔이 보여야 시작(한 팔이라도 없으면 아무 팔도 움직이지 않음)
        for arm_id in arms:
            if not self._arms[arm_id].wait_for_server(
                    timeout_sec=self._server_wait):
                self.get_logger().warning(f'{arm_id} offline')
                return 'ARM_OFFLINE'
        try:
            extra = json.loads(goal.params_json or '{}')
        except json.JSONDecodeError:
            extra = {}
        extra.pop('keyframes', None)
        total = max(at + _phase_len(ph) for at, ph in items)
        self.get_logger().info(
            f'cell job {job}: timeline {len(items)} sub-job(s), '
            f'{total:.1f} s planned')
        done = []

        def start(at, ph, arm_id):
            sub = ph.subjobs[arm_id]
            events = {arm_id: {k.label: k.event for k in sub.keyframes
                               if k.event}}
            fired = set()
            child = ArmJob.Goal(
                task_id=goal.task_id, arm_id=arm_id, job=sub.job,
                duration=float(sub.duration),
                params_json=json.dumps(sub.to_params(job, ph.name,
                                                     **extra)))
            self.get_logger().info(
                f'sub-goal {job}/{ph.name} -> /{arm_id}/arm_job '
                f'job={sub.job} at +{at:.2f} s duration={sub.duration:.2f} '
                f'keyframes={len(sub.keyframes)}')
            fut = self._arms[arm_id].send_goal_async(
                child, feedback_callback=(
                    lambda fb: self._cell_feedback(
                        gh, arm_id, fb, events, fired,
                        (at, sub.duration, total))))
            return _SubGoal(self._arms[arm_id], fut, sub, arm_id, fired,
                            self._apply_event)

        def on_done(arm_id, ph):
            done.append(ph)

        # [수정 2026-12-04] 정정 3: rclpy 로거는 한 호출 자리에서 심각도를
        # 바꾸면 ValueError(늦은 출발 경고 때 Master 가 죽음) → 자리를 나눔
        def log(level, msg):
            if level == 'warn':
                self.get_logger().warning(f'{job}: {msg}')
            else:
                self.get_logger().info(f'{job}: {msg}')

        run = TimelineRun(items, start, log=log, on_done=on_done)
        # [수정 2026-12-05] 작업 지시 28 2번: 관제 정지도 멈춤 조건(사유 기록)
        why = []

        def stop() -> bool:
            r = self._stop_reason(gh)
            if r and not why:
                why.append(r)
            return bool(r)

        reason = run.run(stop, _POLL_SEC)
        if reason == 'CANCELED' and why:
            reason = why[0]
        if reason == 'OK':
            self._motion.commit(done)
        else:
            self._motion.commit(done)
            self._motion.reset_wok()
        self.get_logger().info(
            f'{job} timeline starts: '
            + ', '.join(f'{a}/{p} {t:.2f}(+{t - at:.2f})'
                        for a, p, at, t in run.started))
        return reason

    def _execute_wok(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """웍 팔 STIR_FRY 를 wok_toss 웍질 궤적의 키프레임으로 바꿔 보낸다."""
        goal = gh.request
        # [수정 2026-12-04] 팀 동작 구간: toss1 / toss2
        if self._motion is not None:
            try:
                ph = self._motion.wok(self._menu(goal))
            except ValueError as e:
                self.get_logger().warning(f'{goal.job}: {e}')
                return self._finish(gh, goal.job, 'NO_POSE')
            self.get_logger().info(
                f'wok {goal.job}/{ph.name}: {_phase_len(ph):.1f} s')
            reason = self._run_phase(gh, goal, ph, 0.0, _phase_len(ph))
            if reason == 'OK':
                self._motion.commit([ph])
            else:
                self._motion.reset_wok()
            return self._finish(gh, goal.job, reason)
        sub = self._chor.wok_toss(goal.duration, at_hold=self._wok_at_hold)
        self.get_logger().info(
            f'wok {goal.job}: {sub.duration:.1f} s '
            f'({"at burner" if self._wok_at_hold else "with approach"})')
        ph = Phase('toss', {sub.arm: sub})
        reason = self._run_phase(gh, goal, ph, 0.0, sub.duration)
        if reason == 'OK':
            self._wok_at_hold = True
        return self._finish(gh, goal.job, reason)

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
        try:
            extra = json.loads(goal.params_json or '{}')
        except json.JSONDecodeError:
            extra = {}
        extra.update(more or {})
        cell_job = goal.job
        events = {arm_id: {k.label: k.event for k in sub.keyframes
                           if k.event}
                  for arm_id, sub in ph.subjobs.items()}
        fired = set()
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
                        gh, a, fb, events, fired,
                        (t_done, ph_len, t_total))))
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
        # 피드백을 놓쳤어도 이 구간의 이벤트는 순서대로 모두 적용
        for arm_id, sub in ph.subjobs.items():
            for k in sub.keyframes:
                if k.event and (arm_id, k.label) not in fired:
                    fired.add((arm_id, k.label))
                    self._apply_event(k.event)
        return 'OK'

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

    def _cell_feedback(self, gh, arm_id, fb, events, fired, times) -> None:
        """하위 작업 피드백: 이벤트를 적용하고 상위 목표에 진행을 낸다.

        Args:
            gh: 상위 목표 핸들.
            arm_id: 피드백을 보낸 팔.
            fb: 팔의 피드백 메시지.
            events: 팔 → (키프레임 이름 → 이벤트).
            fired: 이미 적용한 (팔, 키프레임 이름).
            times: (앞 구간 합, 이 구간 길이, 전체 길이) 초.
        """
        phase = fb.feedback.phase
        label = phase.split(':', 1)[1] if ':' in phase else ''
        ev = events.get(arm_id, {}).get(label)
        if ev and (arm_id, label) not in fired:
            fired.add((arm_id, label))
            self._apply_event(ev)
        t_done, ph_len, t_total = times
        if gh.is_active and t_total > 0:
            prog = (t_done + fb.feedback.progress * ph_len) / t_total
            gh.publish_feedback(ArmJob.Feedback(
                phase=f'{gh.request.job}:{arm_id}:{phase}',
                progress=float(min(1.0, prog))))

    def _apply_event(self, ev: str) -> None:
        """키프레임 이벤트로 장면 상태를 바꾸고 낸다."""
        s = self._scene
        if ev == 'grip:spatula':
            s.update(gripper='closed', spatula='hand')
        elif ev == 'release:spatula':
            s.update(gripper='open', spatula='stand')
        elif ev == 'grip:plate':
            s.update(gripper='closed', plate='hand')
        elif ev == 'release:plate':
            s.update(gripper='open', plate='handoff')
        elif ev == 'food:wok':
            if s['food'] in ('none', 'plate') and s['plate'] != 'hand':
                s['food'] = 'wok'
        elif ev == 'food:plate':
            s['food'] = 'plate'
        self.get_logger().info(f'event {ev}: {s}')
        self._publish_scene()

    def _publish_scene(self) -> None:
        """장면 상태 JSON 을 /frybot_arm/cell_state 로 낸다."""
        self._pub_scene.publish(String(data=json.dumps(
            dict(self._scene, stamp=time.time()))))

    # [수정 2026-12-04] 신규: 상위 목표의 메뉴(params_json 의 menu)
    @staticmethod
    def _menu(goal: ArmJob.Goal) -> str:
        try:
            return str(json.loads(goal.params_json or '{}').get('menu', ''))
        except (json.JSONDecodeError, AttributeError):
            return ''

    # 팔의 피드백을 Task Manager 쪽 목표로 그대로 전달(끝난 목표는 버림)
    @staticmethod
    def _feedback(gh: ServerGoalHandle, fb) -> None:
        if gh.is_active:
            gh.publish_feedback(fb.feedback)


# [수정 2026-12-04] 정정 1: TimelineRun 의 하위 작업 객체(ROS 액션 하나)
class _SubGoal:
    """보낸 하위 작업 하나의 수락·결과·끊김을 확인한다."""

    def __init__(self, client, fut, sub, arm_id, fired, apply_event):
        self._client, self._fut, self._sub = client, fut, sub
        self._arm, self._fired, self._apply = arm_id, fired, apply_event
        self._handle = self._result = None
        self._cancel = False
        self._gone = None

    def cancel(self) -> None:
        """취소(수락 전이면 수락되는 대로 취소)."""
        self._cancel = True
        if self._handle is not None and not self._result.done():
            self._handle.cancel_goal_async()

    def poll(self):
        """None(진행 중) 또는 (성공 여부, 사유)."""
        if self._handle is None:
            if not self._fut.done():
                return None
            self._handle = self._fut.result()
            if not self._handle.accepted:
                return (False, 'REJECTED')
            self._result = self._handle.get_result_async()
            if self._cancel:
                self._handle.cancel_goal_async()
        if self._result.done():
            res = self._result.result()
            if res.status != GoalStatus.STATUS_SUCCEEDED:
                return (False, res.result.reason or 'ARM_FAIL')
            # 피드백을 놓쳤어도 이 하위 작업의 이벤트는 순서대로 적용
            for k in self._sub.keyframes:
                if k.event and (self._arm, k.label) not in self._fired:
                    self._fired.add((self._arm, k.label))
                    self._apply(k.event)
            return (True, 'OK')
        # 하위 작업 중 팔 노드가 사라지면 결과가 오지 않음
        now = time.time()
        if self._client.server_is_ready():
            self._gone = None
        elif self._gone is None:
            self._gone = now
        elif now - self._gone > _OFFLINE_SEC:
            return (False, 'ARM_OFFLINE')
        return None


# [수정 2026-12-04] 신규: 구간 길이(가장 긴 하위 작업, 초)
def _phase_len(ph: Phase) -> float:
    return max(s.duration for s in ph.subjobs.values())


def main() -> None:
    """Master Controller 노드를 8 스레드 실행기로 돌린다."""
    rclpy.init()
    node = ArmMasterController()
    # 팔마다 실행 중인 작업이 스레드 하나를 잡고 있음
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
