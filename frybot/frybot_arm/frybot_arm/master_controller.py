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
cook_cell:=false(기본, 가상 매장 sim.launch.py)이면 예전과 같습니다.
"""
import json
import time

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.action import CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import String

from frybot_interfaces.action import ArmJob

from frybot_arm import ARM_IDS, MASTER_ACTION
from frybot_arm.choreography import CELL_ID
from frybot_arm.choreography import CELL_JOBS
from frybot_arm.choreography import WOK_JOBS
from frybot_arm.choreography import Phase
from frybot_arm.choreography import SCENE0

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
        # [수정 2026-12-01] 양팔 조리 셀(cook_cell:=true 일 때만 켬)
        self._chor = None
        self._wok_at_hold = False
        self._scene = dict(SCENE0)
        if p('cook_cell', False).value:
            self._setup_cell(p('cell_config', '').value)
        self.get_logger().info(
            f'arm master controller up: {", ".join(self._arms)}'
            + (f' + {CELL_ID}' if self._chor else ''))

    # [수정 2026-12-01] 새 메서드: 셀 배치·자세 표 준비
    def _setup_cell(self, path: str) -> None:
        """셀 설정을 읽고 IK 자세 표를 만든다. 실패하면 셀을 끈다."""
        from frybot_arm.choreography import Choreographer
        from frybot_arm.cook_cell import CookCell
        from frybot_arm.cook_cell import load_config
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
        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_scene = self.create_publisher(
            String, '/frybot_arm/cell_state', qos)
        self._publish_scene()
        lay = cell.layout
        self.get_logger().info(
            f'cook_cell: spacing {lay["spacing"]:.2f} m, burner '
            f'({lay["burner"][0]:.2f}, {lay["burner"][1]:.2f}), inward '
            f'{lay["inward"]:.0f} deg, handle {cell.handle_deg:.0f} deg')

    def _on_goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """모르는 팔로 가는 작업은 받지 않는다."""
        # [수정 2026-12-01] 셀 작업은 셀이 켜져 있고 아는 작업일 때만
        if goal.arm_id == CELL_ID:
            if self._chor is None or goal.job not in CELL_JOBS:
                self.get_logger().warning(
                    f'cell job rejected: {goal.job!r} '
                    f'(cell {"on" if self._chor else "off"})')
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
        # [수정 2026-12-01] 셀 작업과 셀 모드의 웍 팔 웍질
        if goal.arm_id == CELL_ID:
            return self._execute_cell(gh)
        if (self._chor is not None and goal.job in WOK_JOBS
                and goal.arm_id == self._chor.cell.left):
            return self._execute_wok(gh)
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
        while not result_future.done():
            if gh.is_cancel_requested and not cancel_sent:
                child.cancel_goal_async()
                cancel_sent = True
            time.sleep(_POLL_SEC)
        # 팔의 결과 상태대로 이 목표도 끝냄(취소, 성공, 그 밖은 중단)
        wrapped = result_future.result()
        result = wrapped.result
        if wrapped.status == GoalStatus.STATUS_CANCELED:
            gh.canceled()
            result.reason = result.reason or 'CANCELED'
        elif result.success:
            gh.succeed()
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
        # [수정 2026-12-01] 작업 지시 24 arm A-12: plan() 의 duration 인자 삭제
        plan = self._chor.plan(goal.job)
        self.get_logger().info(
            f'cell job {goal.job}: {len(plan.phases)} phase(s), '
            f'{plan.duration:.1f} s planned')
        done = 0.0
        for ph in plan.phases:
            reason = self._run_phase(gh, goal, ph, done, plan.duration)
            if reason != 'OK':
                return self._finish(gh, goal.job, reason)
            done += max(s.duration for s in ph.subjobs.values())
        return self._finish(gh, goal.job, 'OK')

    def _execute_wok(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """웍 팔 STIR_FRY 를 wok_toss 웍질 궤적의 키프레임으로 바꿔 보낸다."""
        goal = gh.request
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
                   ph: Phase, t_done: float, t_total: float) -> str:
        """한 구간의 하위 작업들을 동시에 보내고 모두 끝날 때까지 기다린다.

        Args:
            gh: 상위(셀 작업) 목표 핸들.
            goal: 상위 목표.
            ph: 구간.
            t_done: 앞 구간들의 계획 시간 합(초, 진행률용).
            t_total: 셀 작업 전체 계획 시간(초).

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
            if gh.is_cancel_requested:
                self._cancel_all(handles, results)
                self._wait_results(results)
                return 'CANCELED'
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

    # 팔의 피드백을 Task Manager 쪽 목표로 그대로 전달(끝난 목표는 버림)
    @staticmethod
    def _feedback(gh: ServerGoalHandle, fb) -> None:
        if gh.is_active:
            gh.publish_feedback(fb.feedback)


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
