"""Task Manager node (Main Server): wraps FleetCore with ROS 2 actions / topics / services."""
import collections
import json
import math
import os
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from frybot_interfaces.action import ArmJob, NavigateRoute
from frybot_interfaces.msg import (ArmStatus, FleetHeartbeat, RobotStatus,
                                   TaskEvent, TrafficGrant, Waypoint)
from frybot_interfaces.srv import FleetCommand, SubmitTask

from .fleet_core import FleetCore, FleetIO
# [수정 2026-11-18] P1(D1): 지도 이름 없이 뜨지 않음
from .map_catalog import require_map_id
# [수정 2026-12-17] 작업 지시 78(T-139): 재출발 안내 이름
from .voice_events import RESTART

# 놓치면 안 되는 메시지용 QoS(README 의 EVENT): reliable, volatile, 깊이 100
# [수정 2026-12-17] 작업 지시 71(T-134): 관제 계산이 늦으면 생존 신호도 같이
# 늦어 로봇이 섬(로봇은 1초에 멈춤). 발행 간격이 이보다 길면 경고(초)
LATE_SEC = 0.5
LATE_LOG_EVERY = 5.0  # 경고 사이 최소 간격(초)

QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)


# [수정 2026-12-11] 작업 지시 47 C-1(T-109): 신규
def _cook_arm_base() -> dict:
    """설치된 frybot_arm 자세 파일의 조리 팔 대기 자세·닿음 기준.

    Returns:
        FleetCore 인자 dict(cook_arm_base, cook_arm_tol). frybot_arm 이 없거나
        파일을 못 읽으면 빈 dict(FleetCore 의 COOK_ARM_BASE_DEG 를 씀).
    """
    try:
        from ament_index_python.packages import PackageNotFoundError
        from ament_index_python.packages import get_package_share_directory
    except ImportError:
        return {}
    try:
        path = os.path.join(get_package_share_directory('frybot_arm'),
                            'config', 'cook_arm_poses.yaml')
        with open(path, encoding='utf-8') as fh:
            data = yaml.safe_load(fh) or {}
    except (PackageNotFoundError, OSError, yaml.YAMLError):
        return {}
    base = {a: [float(v) for v in spec['base']]
            for a, spec in (data.get('arms') or {}).items()
            if isinstance(spec, dict) and spec.get('base')}
    if not base:
        return {}
    return {'cook_arm_base': base,
            'cook_arm_tol': float(data.get('tolerance_deg', 3.0))}


class TaskManager(Node, FleetIO):
    """Task Manager ROS 노드: FleetCore 의 입력·출력을 ROS 통신으로 잇는다.

    FleetIO 를 구현해 관제 코어의 경로·허가·팔 작업·이벤트를 액션과
    토픽으로 내보내고, 로봇 상태·AI 결과·서비스 요청을 코어에 넣는다.

    Raises:
        RuntimeError: FRYBOT_MAP_ID 가 없을 때(require_map_id).
    """

    def __init__(self):
        super().__init__('task_manager')
        require_map_id('task_manager')
        p = self.declare_parameter
        # [수정 2026-11-18] P1: 노드 기본값을 실기기 값으로(robot_ids 는
        # real.launch.py 의 등록 없음 기본과 같은 pinky1, use_standby 끔).
        # 시뮬 런치가 예전 값을 명시함. [수정 2026-12-01] 작업 지시 24 C: 주석
        # 정정: auto_home 노드 기본은
        # 켬이지만 real.launch.py 가 T-48 부터 false 를 넘김. FleetCore 기본값은
        # 그대로(오프라인 도구가 씀)
        self.robot_ids = p('robot_ids', ['pinky1']).value  # 관제할 AMR 이름
        # [수정 2026-12-09] 기본 플래너 sipp -> ccbs. T-103: CCBS 수정 뒤 가상 매장
        # 6조건·v07 30회 모두 --check 통과, 혼잡할 때 sipp 보다 빠름
        self.core = FleetCore(self, robot_ids=self.robot_ids, scheduler=p('scheduler', 'min_cost_eta_rh').value,
                              planner=p('planner', 'ccbs').value, speed=p('speed', 0.08).value,
                              guide_speed=p('guide_speed', 0.05).value, cook_time_scale=p('cook_time_scale', 20.0).value,
                              stall_timeout=p('stall_timeout', 3.0).value, use_doneness=p('use_doneness', True).value,
                              use_standby=p('use_standby', False).value, prefer_yield=p('prefer_yield', True).value,
                              route_retries=p('route_retries', 2).value,
                              # [수정 2026-11-17] 기동 후 출발 노드 자동 이동
                              # (실측 지도에서만 동작)
                              # 노드 기본값은 켬(11-18 P1)이지만 실기기는
                              # real.launch.py 기본 false 를 넘김(T-48)
                              auto_home=p('auto_home', True).value,
                              # [수정 2026-11-18] W6: 계획의 구간 지연(초)
                              plan_overhead=p('plan_overhead', 0.0).value,
                              # [수정 2026-11-20] T-47: 서빙을 맡길 로봇
                              # (쉼표로 구분, 비면 모든 로봇)
                              serving_robots=[
                                  s.strip() for s in
                                  p('serving_robots', '').value.split(',')
                                  if s.strip()],
                              # [수정 2026-12-21] 작업 지시 95(T-154):
                              # 서빙 팔 OFFLINE 보고를 대기로 봄(기본 켬)
                              serving_arm_always_online=p(
                                  'serving_arm_always_online', True).value,
                              # [수정 2026-12-01] 실측 지도에서도 COOK 을
                              # 받음(매장 시뮬만 켬, 기본 거절)
                              cooking=p('cooking', False).value,
                              # [수정 2026-12-16] 작업 지시 66: 안내 시작의
                              # happy, 자리 도착 문구를 보이는 동안 서 있는
                              # 시간(초, 0 이면 바로 움직임)
                              # [수정 2026-12-21] 작업 지시 93: 3.5 -> 4.5
                              # (happy 3.4초 + 문구 1초 + 전달 지연)
                              guide_start_hold=p(
                                  'guide_start_hold', 4.5).value,
                              guide_arrive_hold=p(
                                  'guide_arrive_hold', 2.0).value,
                              # [수정 2026-12-21] 작업 지시 93: 입구 옆
                              # 자리가 비기를 기다리는 상한(초)과, 손님
                              # 쪽에서 이만큼(도) 넘게 벗어나면 돎
                              greet_wait_sec=p(
                                  'greet_wait_sec', 10.0).value,
                              greet_turn_tol_deg=p(
                                  'greet_turn_tol_deg', 25.0).value,
                              # [수정 2026-12-17] 작업 지시 72: 음식이
                              # 완성되기 몇 초 전에 서빙 로봇을 보낼지(0 =
                              # 완성된 뒤. 대기 줄이 있는 지도에서만 동작)
                              serve_lead_sec=p('serve_lead_sec', 0.0).value,
                              # [수정 2026-12-23] 작업 지시 99: 서빙 묶기
                              # (같은 주문 접시를 한 로봇이 최대 이만큼,
                              # 1 = 묶지 않음)
                              # [수정 2026-12-23] 사용자 결정: 기본 1 -> 2
                              tray_capacity=p('tray_capacity', 2).value,
                              # [수정 2026-12-23] 작업 지시 99 보충 2:
                              # bundle_wait_sec 삭제(사용자 결정 "무조건
                              # 다 실어야 출발", 보충 1 기본 300초)
                              # [수정 2026-12-17] 작업 지시 76(T-137):
                              # 사람·장애물 앞에 이 시간(초) 넘게 서 있으면
                              # 알람(0 = 안 냄. 런치는 person_stop 일 때 10)
                              front_alarm_sec=p(
                                  'front_alarm_sec', 0.0).value,
                              # [수정 2026-12-17] 작업 지시 78(T-139): 정지를
                              # 풀 때 재출발 음성을 기다리는 최대 시간(초,
                              # 0 = 음성 없이 바로), 사고 잠금을 저장할
                              # 파일('' = 저장 안 함)
                              restart_voice_sec=p(
                                  'restart_voice_sec', 0.0).value,
                              incident_file=p('incident_file', '').value,
                              # [수정 2026-12-11] 작업 지시 47 C-10(T-109):
                              # 파라미터 cook_cell 삭제(볶음밥은 늘 양팔 셀
                              # 공정). C-1: 조리 팔 대기 자세·닿음 기준
                              **_cook_arm_base())
        self.session = f'{int(time.time()):x}'       # tells the robots when the Task Manager has been restarted
        # 로봇마다 경로 실행 액션 클라이언트(/<robot>/navigate_route)
        self.nav = {r: ActionClient(self, NavigateRoute, f'/{r}/navigate_route') for r in self.robot_ids}
        # [수정 2026-11-17] SW 아키텍처 v016: 조리 팔 작업은 팔마다 따로 보내지
        # 않고 FrybotArm Master Controller(frybot_arm) 한 곳으로 보냄.
        # 서빙 팔은 전처럼 로봇마다 /<robot>/arm_job
        self.arm = {r: ActionClient(self, ArmJob, f'/{r}/arm_job')
                    for r in self.robot_ids}
        cook = ActionClient(self, ArmJob, '/frybot_arm/arm_job')
        # [수정 2026-12-01] 작업 지시 20: 양팔 셀 작업(arm_id cook_cell)도
        # 같은 Master 로
        self.arm.update({a: cook for a in ('cook_arm_a', 'cook_arm_b',
                                           'cook_cell')})
        self.nav_goal = {}  # 로봇 -> (plan_version, 수락된 목표 핸들)
        self.nav_sent, self.nav_void = {}, set()     # newest plan version sent per robot / goals canceled before acceptance
        # [수정 2026-12-22] 볶음밥이 도는 동안 튀김이 cook_cell 에 차례를 물으므로 (팔, 임무)마다 따로 둠.
        # 팔 이름만 쓰면 묻는 목표가 도는 목표를 지워 비상 정지 때 취소를 못 보냄
        self.arm_goal = {}  # (팔 이름, 임무) -> 진행 중인 팔 작업 목표 핸들
        # 출력 토픽: 생존 신호(5 Hz), 통행 허가, 임무 이벤트, 화면 상태,
        # 실행 로그
        self.pub_beat = self.create_publisher(FleetHeartbeat, '/fms/heartbeat', 10)
        self.pub_grant = self.create_publisher(TrafficGrant, '/fms/traffic_grant', QOS)
        self.pub_event = self.create_publisher(
            TaskEvent, '/fms/task_events', QOS)
        self.pub_state = self.create_publisher(String, '/fms/state', 10)
        self.pub_log = self.create_publisher(String, '/frybot/event_log', QOS)
        # 입력: 로봇 상태(10 Hz), central_control 이 넘기는 AI 결과(JSON)
        self.create_subscription(RobotStatus, '/fleet/robot_status', self._status, 50)
        self.create_subscription(String, '/ai/results', self._ai, 50)
        # [수정 2026-12-17] 작업 지시 78(T-139): voice_player 가 재출발
        # 안내를 틀기 시작하면 알림(토픽 이름은 I/F 승인 전)
        self.create_subscription(String, '/voice_started',
                                 self._voice_started, 10)
        # [수정 2026-11-17] UR-17, 19: 로봇팔(조리 팔, 서빙 팔)의 상태·오류 보고
        self.create_subscription(
            ArmStatus, '/fleet/arm_status',
            lambda m: self.core.on_arm_status(
                m.arm_id, m.state, m.job, m.task_id, m.error), 20)
        # [수정 2026-12-11] 작업 지시 47 C-1(T-109): 조리 팔 관절값(라디안 →
        # 도). 도구 동작 셀 작업 재시도 전 대기 자세 확인에 씀
        for arm in ('cook_arm_a', 'cook_arm_b'):
            self.create_subscription(
                JointState, f'/{arm}/joint_states',
                lambda m, a=arm: self.core.on_arm_joints(
                    a, [math.degrees(v) for v in m.position]), 10)
        # central_control 이 부르는 서비스: 임무 접수, 관리자 명령
        self.create_service(SubmitTask, '/fms/submit_task', self._submit)
        self.create_service(FleetCommand, '/fms/command', self._command)
        # [수정 2026-12-17] 작업 지시 71(T-134): 계산 시간·발행 간격 기록.
        # 최근 약 30분의 tick 시간(초), 앞 발행 뒤 가장 길었던 tick
        self._tick_secs = collections.deque(maxlen=18000)
        self._tick_top, self._beat_t, self._beat_gap = 0.0, None, 0.0
        self._late_n, self._late_log = 0, float('-inf')
        # 주기: 코어 계산 0.1초, 화면 상태 0.25초, 생존 신호 0.2초,
        # 허가 재발행 0.5초(모두 같은 단일 스레드 실행기에서 돎)
        self.create_timer(0.1, self._tick)
        self.create_timer(0.25, self._publish_state)
        self.create_timer(0.2, self._heartbeat)
        self.create_timer(0.5, self._regrant)
        self.get_logger().info(f'task manager up: scheduler={self.core.scheduler.name} planner={self.core.planner.name}')
        # [수정 2026-11-20] T-47: 서빙 임무를 받는 로봇을 기동 로그에 남김
        self.get_logger().info(
            'serving robots (SERVE, COLLECT): '
            f'{sorted(self.core.serving_robots) or "all"}, '
            'serving arm always online: '
            f'{self.core.serving_arm_always_online}')

    # ---------------------------------------------------------------- FleetIO
    def send_route(self, rid, task_id, pv, mode, visit_id, steps):
        """경로를 NavigateRoute 목표로 로봇에 보낸다(FleetIO).

        Args:
            rid: 로봇 이름.
            task_id: 임무 번호(임무 없는 이동은 관제가 정한 값).
            pv: 경로 번호(plan_version).
            mode: NORMAL / GUIDE / YIELD. 입구 한 노드짜리 GUIDE 는
                제자리에서 손님 쪽으로 돌라는 뜻(작업 지시 93).
            visit_id: 손님 안내면 방문 번호, 아니면 0.
            steps: 노드(node)와 출발 예정 시각(depart)을 가진 경로 단계 목록.
        """
        g = NavigateRoute.Goal(task_id=task_id, robot_id=rid, plan_version=pv, mode=mode, visit_id=int(visit_id))
        for s in steps:
            x, y = self.core.graph.nodes[s.node]
            g.route.append(Waypoint(node_id=s.node, x=x, y=y, not_before=float(s.depart)))
        self.nav_sent[rid] = pv
        fut = self.nav[rid].send_goal_async(g, feedback_callback=lambda fb, rid=rid: self.core.on_route_progress(
            rid, fb.feedback.plan_version, fb.feedback.reached_index))
        fut.add_done_callback(lambda f, rid=rid, pv=pv: self._nav_accepted(f, rid, pv))

    # 경로 목표의 수락 결과: 거절은 REJECTED 실패로 코어에 알리고, 수락 전에
    # 취소된 목표는 바로 취소, 가장 최근 목표면 핸들을 기억
    def _nav_accepted(self, fut, rid, pv):
        gh = fut.result()
        if not gh.accepted:
            self.nav_void.discard((rid, pv))
            self.core.on_route_result(rid, pv, False, 'REJECTED', -1)
            return
        if (rid, pv) in self.nav_void:               # canceled (e.g. emergency stop) before the robot accepted it
            self.nav_void.discard((rid, pv))
            gh.cancel_goal_async()
            return
        if self.nav_sent.get(rid) == pv:
            self.nav_goal[rid] = (pv, gh)
        gh.get_result_async().add_done_callback(lambda f, rid=rid: self._nav_result(f, rid))

    # 경로 실행이 끝난 결과(성공 여부, 사유, 마지막 도달 순번)를 코어로
    def _nav_result(self, fut, rid):
        r = fut.result().result
        self.core.on_route_result(rid, r.plan_version, r.success, r.reason, r.reached_index)

    def grant(self, rid, task_id, pv, index):
        """통행 허가를 발행한다(FleetIO). 로봇은 index 번째 노드까지 간다.

        Args:
            rid: 로봇 이름.
            task_id: 임무 번호(기록용).
            pv: 경로 번호.
            index: 허가한 마지막 경로 순번(granted_index).
        """
        self.pub_grant.publish(TrafficGrant(robot_id=rid, task_id=task_id, plan_version=pv, granted_index=index))

    def cancel_route(self, rid):
        """로봇의 경로 목표를 취소한다(FleetIO).

        아직 수락되지 않은 최신 목표는 nav_void 에 넣어 수락되는 즉시 취소한다.

        Args:
            rid: 로봇 이름.
        """
        pv, gh = self.nav_goal.pop(rid, (None, None))
        if gh is not None:
            gh.cancel_goal_async()
        sent = self.nav_sent.get(rid)
        if sent is not None and sent != pv:          # the newest goal has no handle yet: cancel it once it is accepted
            self.nav_void.add((rid, sent))

    def cancel_arm(self, arm_id, task_id=''):
        """진행 중인 팔 작업을 취소한다(FleetIO). 수락 전이면 아무것도 안 한다.

        Args:
            arm_id: 팔 이름(로봇 이름 또는 cook_arm_a, cook_arm_b,
                cook_cell).
            task_id: 그 임무의 작업만(비우면 그 팔의 모든 작업).
        """
        for key in [k for k in self.arm_goal if k[0] == arm_id and task_id in ('', k[1])]:
            self.arm_goal.pop(key).cancel_goal_async()

    def _heartbeat(self):
        """Liveness + emergency-stop channel: robots stop when this goes silent, and hold while they are listed."""
        self._watch_beat()  # [수정 2026-12-17] 작업 지시 71(T-134)
        self.pub_beat.publish(FleetHeartbeat(stamp=self.get_clock().now().to_msg(), session=self.session,
                                             estop=self.core.estopped()))

    def _regrant(self):
        """Repeat the current permission of every active route (a lost message must not park a robot for ever)."""
        for rid, task_id, pv, index in self.core.active_grants():
            self.pub_grant.publish(TrafficGrant(robot_id=rid, task_id=task_id, plan_version=pv, granted_index=index))

    def arm_job(self, arm_id, task_id, job, duration, params):
        """팔 작업을 ArmJob 목표로 보낸다(FleetIO).

        서빙 팔은 /<robot>/arm_job, 조리 팔(cook_arm_a/b)과 양팔 셀
        작업(cook_cell)은 /frybot_arm/arm_job 으로 간다.
        거절·결과는 코어의 on_arm_result 로 알린다.

        Args:
            arm_id: 팔 이름.
            task_id: 임무 번호.
            job: 작업 이름(LOAD 등).
            duration: 작업 시간(초).
            params: params_json 으로 보낼 dict.
        """
        g = ArmJob.Goal(task_id=task_id, arm_id=arm_id, job=job, duration=float(duration), params_json=json.dumps(params))
        fut = self.arm[arm_id].send_goal_async(g)

        def accepted(f):
            gh = f.result()
            if not gh.accepted:
                self.core.on_arm_result(arm_id, task_id, False, 'REJECTED')
                return
            self.arm_goal[arm_id, task_id] = gh

            # 결과가 사유 없이 실패면 CANCELED 로 봄
            def done(f2):
                if self.arm_goal.get((arm_id, task_id)) is gh:
                    del self.arm_goal[arm_id, task_id]
                r = f2.result().result
                self.core.on_arm_result(arm_id, task_id, r.success, r.reason or ('' if r.success else 'CANCELED'))
            gh.get_result_async().add_done_callback(done)
        fut.add_done_callback(accepted)

    def task_event(self, ev):
        """임무 상태 변화를 /fms/task_events 로 보낸다(FleetIO).

        Args:
            ev: 임무 이벤트 dict(task_id, task_type, state, robot_id 등).
        """
        m = TaskEvent(
            task_id=ev['task_id'], task_type=ev['task_type'],
            state=ev['state'], robot_id=ev['robot_id'],
            visit_id=int(ev['visit_id']), order_id=int(ev['order_id']),
            item_id=int(ev['item_id']), table_id=int(ev['table_id']),
            plan_version=int(ev['plan_version']),
            reason=str(ev.get('reason', '')))
        m.stamp = self.get_clock().now().to_msg()
        self.pub_event.publish(m)

    def log(self, event, **f):
        """실행 로그 한 줄을 JSON 으로 /frybot/event_log 에 보낸다(FleetIO).

        central_control 이 받아 events.csv 와 DB 에 쓴다.

        Args:
            event: 이벤트 이름.
            **f: runlog.COLUMNS 의 열 값.
        """
        f.update(event=event, timestamp=time.time())
        self.pub_log.publish(String(data=json.dumps(f, ensure_ascii=False, default=str)))

    # ---------------------------------------------------------------- inputs
    # 로봇 상태 보고(/fleet/robot_status)를 코어로
    def _status(self, m):
        self.core.on_robot_status(m.robot_id, m.x, m.y, m.yaw, m.battery, m.charging, m.state, m.error)

    # AI 결과 중 익힘 판정(DONENESS)만 코어로 넘김. 다른 kind 는 무시
    def _ai(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if d.get('kind') == 'DONENESS' and d.get('cook_task_id'):
            self.core.on_doneness(d['cook_task_id'], d['decision'], time.time())

    # 임무 접수 서비스: 코어가 거절(예외)하면 accepted=False 와 사유
    def _submit(self, req, res):
        try:
            res.task_id = self.core.submit_task(req.task_type, req.visit_id, req.order_id, req.item_id, req.table_id,
                                                req.menu, req.priority)
            res.accepted = True
        # [수정 2026-12-05] 작업 지시 29 Q-1: 코어는 거절을 ValueError 로
        # 냄(필요한 지점 없음, 서빙 로봇 제한 등)
        except ValueError as e:
            res.accepted, res.message = False, str(e)
        # 그 밖의 예외가 서비스 콜백 밖으로 나가면 executor 가 멈춰 관제
        # 전체가 죽으므로 넓게 받아 거절로 돌리고 오류 로그를 남김
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(
                f'submit_task 처리 오류: {type(e).__name__}: {e}')
            res.accepted, res.message = False, f'{type(e).__name__}: {e}'
        return res

    # 관제 명령 서비스(ESTOP, MOVE_TO_VERTEX 등): 코어의 (ok, message)
    def _command(self, req, res):
        res.ok, res.message = self.core.command(req.command, req.target, req.arg)
        # [수정 2026-12-05] 작업 지시 28 7번(A-12): 정지·해제는 다음 주기
        # (0.2 s)를 기다리지 않고 생존 신호(정지 목록)를 바로 한 번 더 냄.
        # 해제 직후 로봇이 옛 목록으로 새 경로를 E_STOP 으로 끝내는 틈과
        # 정지가 로봇에 닿는 시간을 줄임
        # [수정 2026-12-17] 작업 지시 78(T-139): 사고·사고 종료도 같음
        if res.ok and req.command in ('ESTOP', 'PAUSE', 'RESUME', 'INCIDENT',
                                      'INCIDENT_END', 'INCIDENT_CLEAR'):
            self._heartbeat()
        return res

    # [수정 2026-12-17] 작업 지시 78(T-139): 신규
    def _voice_started(self, m: String) -> None:
        """재출발 안내의 재생이 시작되면 기다리던 로봇을 출발시킨다."""
        if m.data == RESTART:
            self.core.on_restart_voice()
            self._heartbeat()  # 로봇이 옛 정지 목록으로 새 경로를 끝내지 않게

    # 코어 주기 계산(배정, 계획, 허가). 시각은 벽시계(unix 초)
    def _tick(self):
        # [수정 2026-12-17] 작업 지시 71(T-134): 걸린 시간을 잼
        t0 = time.monotonic()
        held = self.core.estopped()
        self.core.tick(time.time())
        # [수정 2026-12-17] 작업 지시 78(T-139): 안내를 확인하지 못해 주기
        # 안에서 풀린 로봇도 정지 목록을 바로 알림
        if self.core.estopped() != held:
            self._heartbeat()
        sec = time.monotonic() - t0
        self._tick_secs.append(sec)
        self._tick_top = max(self._tick_top, sec)

    # [수정 2026-12-17] 작업 지시 71(T-134): 아래 둘은 신규
    def _watch_beat(self) -> None:
        """생존 신호 발행 간격을 재고, LATE_SEC 를 넘으면 경고한다."""
        now = time.monotonic()
        gap = 0.0 if self._beat_t is None else now - self._beat_t
        top, self._tick_top, self._beat_t = self._tick_top, 0.0, now
        self._beat_gap = max(self._beat_gap, gap)
        if gap <= LATE_SEC:
            return
        self._late_n += 1
        if now - self._late_log < LATE_LOG_EVERY:
            return
        self.get_logger().warning(
            f'생존 신호가 {gap:.2f}초 만에 나감(그사이 가장 긴 tick '
            f'{top:.2f}초, 늦은 횟수 {self._late_n}). 1초를 넘으면 로봇이 섬')
        self._late_log = now

    def load_summary(self) -> str:
        """계산(tick) 시간과 생존 신호 간격을 한 줄로 만든다(종료 로그용)."""
        secs = sorted(self._tick_secs)
        if not secs:
            return 'tick 기록 없음'
        return (f'tick {len(secs)}회: 중앙값 {secs[len(secs) // 2] * 1e3:.1f} '
                f'ms, 상위 1% {secs[int(len(secs) * 0.99)] * 1e3:.1f} ms, '
                f'최댓값 {secs[-1] * 1e3:.1f} ms. 생존 신호 최대 간격 '
                f'{self._beat_gap:.2f}초, 0.5초 넘은 횟수 {self._late_n}')

    # 화면용 관제 상태(JSON)
    def _publish_state(self):
        self.pub_state.publish(String(data=json.dumps(self.core.snapshot(), ensure_ascii=False)))


def main():
    """task_manager 명령의 진입점. Ctrl+C 까지 노드를 돌린다."""
    from frybot_control.control_guard import node_lease
    rclpy.init()
    # Keep the lease in the main frame until spin exits.
    _guard = node_lease(rclpy.get_default_context().get_domain_id(), 'task_manager')
    n = TaskManager()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        # [수정 2026-12-17] 작업 지시 71(T-134): 계산 시간 요약 한 줄
        n.get_logger().info(n.load_summary())


if __name__ == '__main__':
    main()
