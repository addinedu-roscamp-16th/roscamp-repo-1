#!/usr/bin/env python3
# [수정 2026-12-16] 작업 지시 67: 신규
"""세 대 시나리오를 돌리고 감시·기록한다(시뮬과 실기기 공용).

  python3 scripts/fleet_run.py sim  --run-dir <폴더>   # 시뮬 20분
  python3 scripts/fleet_run.py real --stage ready      # 기동·확인만(안 움직임)
  python3 scripts/fleet_run.py real --stage dock       # 한 대씩 도킹 점검
  python3 scripts/fleet_run.py real --stage full       # 20분 시나리오
  python3 scripts/fleet_run.py estop                   # 전체 정지(다른 터미널)
  python3 scripts/fleet_run.py cleanup                 # 도구가 죽었을 때 정리

실기기 순서: 공유기·등록부 확인 → 천장 카메라 녹화 → 카메라 허브(화면 나이) →
로봇 프로그램 → 도킹 프로그램(듣는 쪽이 하나인지) → 위치·방향 확인 → 사용자가
go 를 친 뒤에만 출발. 끝나거나 Ctrl-C 면 로봇 정지 → 도킹 프로그램 → 로봇
프로그램 → 허브 → 녹화 순서로 끈다. 자동으로 재개하지 않는다.

기록(실행 폴더): timeline.csv(1초마다 로봇별 값과 임무), probe.jsonl(CPU·
온도), latency.csv(허가·경로 왕복), docks.csv, alerts.csv, result.json,
report.md, 그래프 png. events.csv 는 관제가 남긴다.
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

import fleet_scenario as fs
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
import robot_side as rs
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool  # [수정 2026-12-18] 작업 지시 89: drive_ok
from std_msgs.msg import String

from frybot_control.layout import Graph
from frybot_interfaces.msg import RobotStatus
from frybot_interfaces.msg import TrafficGrant
from frybot_interfaces.srv import FleetCommand
from frybot_interfaces.srv import SubmitTask

ROOT = pathlib.Path(__file__).resolve().parents[1]
DOCK_REST = ('IDLE', 'DONE', 'UNDOCKED', 'FAIL')
HOME_DIST, HOME_YAW = 0.15, math.radians(20)  # 출발 전 자세 허용(m, rad)
TIMELINE = ('t', 'time', 'robot', 'x', 'y', 'yaw', 'state', 'task', 'type',
            'table', 'node', 'battery', 'online', 'activity', 'cpu', 'temp',
            'throttled', 'mem', 'wifi', 'wifi_changes', 'hub_age', 'ping',
            'status_gap', 'status_hz')
# [수정 2026-12-18] 작업 지시 89: 차례 기동·출발 전 통신 안정 확인의 기본값.
# 설정 파일의 bringup: 에 적은 것만 바꿈(bringup_config)
BRINGUP = dict(
    stagger=True,       # 로봇 프로그램을 한 대씩 띄움(false: 예전처럼 동시)
    stagger_wait=60.0,  # 앞 로봇 준비를 기다리는 상한(초)
    stable_sec=30.0,    # go 전에 통신이 이어서 안정해야 하는 시간(초)
    stable_gap=0.5,     # 상태 보고·drive_ok 가 이보다 오래 끊기면 다시 셈(초)
    stable_limit=180.0)  # 이 안에 통과 못 하면 go 를 묻지 않고 끝냄(초)
ONLINE_WAIT = 240.0  # 로봇 연결 대기(초, 동시 기동 기준)


def bringup_config(config: dict) -> dict:
    """설정의 bringup: 을 기본값 위에 얹는다."""
    out = dict(BRINGUP)
    out.update(config.get('bringup') or {})
    return out


def online_wait(b: dict, robots: int) -> float:
    """로봇 연결을 기다릴 시간(초).

    차례 기동이면 마지막 로봇이 앞 로봇들을 기다린 만큼(많아야
    (대수-1) x stagger_wait) 늦게 시작하므로 그만큼 늘린다.
    """
    if not b['stagger'] or robots < 2:
        return ONLINE_WAIT
    return ONLINE_WAIT + (robots - 1) * float(b['stagger_wait'])


class Steady:
    """세 대의 통신이 이어서 stable_sec 초 안정한지 센다(시뮬·실기기 공통).

    한 대라도 아래 중 하나면 그때부터 다시 센다.
    - 관제가 받은 상태 보고가 stable_gap 초 넘게 끊김
    - 관제가 그 로봇의 ROBOT_OFFLINE 을 냄
    - 로봇의 drive_ok 가 stable_gap 초 넘게 안 오거나 false 를 냄. 로봇은
      관제 생존 신호를 놓치면(또는 정지면) false 를 낸다(mobile_controller).
      서 있을 때는 상태 보고에 생존 신호 끊김이 드러나지 않아 이것으로 봄.
    """

    def __init__(self, robots: list[str], b: dict, now: float) -> None:
        """기준과 시작 시각을 받는다."""
        self.robots, self.b = list(robots), b
        self.start = self.since = now
        self.resets = 0  # 안정하다가 끊긴 횟수(끊긴 동안은 한 번으로 셈)
        self.bad = False
        self.why = ''
        self.seen: dict[str, tuple] = {}

    def step(self, now: float, look: dict) -> str:
        """지금 값을 보고 다시 셀 이유를 돌려준다(없으면 '').

        Args:
            now: 단조 시각(초).
            look: 로봇 -> dict(last=마지막 상태 보고 시각 또는 None,
                offline=ROBOT_OFFLINE 수, ok=마지막 drive_ok 값 또는 None,
                ok_t=받은 시각 또는 None, ok_false=false 받은 수).
        """
        gap, why = float(self.b['stable_gap']), []
        for rid in self.robots:
            v = look[rid]
            old = self.seen.get(rid, (v['offline'], v['ok_false']))
            self.seen[rid] = (v['offline'], v['ok_false'])
            if v['last'] is None or now - v['last'] > gap:
                late = '-' if v['last'] is None else f"{now - v['last']:.1f}"
                why.append(f'{rid} 상태 보고 {late}초 끊김')
            if v['offline'] > old[0]:
                why.append(f'{rid} ROBOT_OFFLINE')
            if v['ok_t'] is None or now - v['ok_t'] > gap:
                late = '-' if v['ok_t'] is None else f"{now - v['ok_t']:.1f}"
                why.append(f'{rid} drive_ok {late}초 안 옴')
            elif v['ok'] is False or v['ok_false'] > old[1]:
                why.append(f'{rid} drive_ok false(로봇이 관제 생존 신호를 '
                           '놓침 또는 정지)')
        if why:
            self.since, self.why = now, '; '.join(why)
            self.resets += not self.bad
        self.bad = bool(why)
        return '; '.join(why)

    def held(self, now: float) -> float:
        """이어서 안정한 시간(초)."""
        return now - self.since

    def passed(self, now: float) -> bool:
        """stable_sec 초를 채웠는지."""
        return self.held(now) >= float(self.b['stable_sec'])

    def expired(self, now: float) -> bool:
        """상한이 지났는지."""
        return now - self.start >= float(self.b['stable_limit'])


class Comm:
    """로봇 한 대의 통신 기록."""

    def __init__(self) -> None:
        self.last, self.gap, self.count = None, 0.0, 0
        self.max_gap, self.total, self.first = 0.0, 0, None
        self.pings: list[float] = []
        self.lost = 0
        self.ping: float | None = None

    def status(self, now: float) -> None:
        """상태 보고가 온 때를 남긴다."""
        if self.last is not None:
            self.gap = max(self.gap, now - self.last)
            self.max_gap = max(self.max_gap, now - self.last)
        self.first = now if self.first is None else self.first
        self.last, self.count, self.total = now, self.count + 1, self.total + 1

    def on_ping(self, ms: float | None) -> None:
        """핑 하나의 결과(손실이면 None)."""
        self.ping = ms
        if ms is None:
            self.lost += 1
        else:
            self.pings.append(ms)

    def take(self) -> tuple[float, int]:
        """지난번 뒤의 (최대 간격, 보고 수)를 주고 비운다."""
        out = self.gap, self.count
        self.gap, self.count = 0.0, 0
        return out

    def summary(self) -> dict:
        """시험 전체의 요약."""
        p = sorted(self.pings)
        span = (self.last - self.first) if self.total > 1 else 0.0
        sent = len(p) + self.lost
        return dict(
            status_hz=round((self.total - 1) / span, 2) if span else None,
            status_max_gap=round(self.max_gap, 2),
            ping_avg=round(sum(p) / len(p), 1) if p else None,
            ping_p95=p[min(len(p) - 1, int(len(p) * 0.95))] if p else None,
            ping_max=p[-1] if p else None,
            ping_loss=round(100 * self.lost / sent, 2) if sent else None)


class Watcher(Node):
    """관제·로봇의 토픽을 모으고 명령을 보낸다."""

    def __init__(self, robots: list[str], run_dir: pathlib.Path,
                 limits: fs.SafetyLimits, probes: bool) -> None:
        """구독을 만들고 기록 파일을 연다.

        Args:
            robots: 로봇 이름.
            run_dir: 기록을 둘 폴더.
            limits: 자동 정지 기준.
            probes: 로봇의 온도를 재는지(실기기).
        """
        super().__init__('fleet_run')
        self.robots, self.dir = list(robots), run_dir
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.safety = fs.SafetyMonitor(robots, limits, probes)
        self.comm = {r: Comm() for r in robots}
        self.snap: dict | None = None
        self.snap_t = 0.0
        self.scan: dict[str, LaserScan] = {}
        self.dock_state = dict.fromkeys(robots, '')
        self.docks: list[dict] = []
        self._dock_t: dict[str, float] = {}
        self.dock_result: dict[str, str] = {}
        self.offline = collections.Counter()
        self.usage = fs.Usage()
        self.node_at: dict[str, str] = {}  # 로봇 -> 마지막 도착 노드
        self._waiting: dict[str, tuple] = {}  # 허가를 기다리는 로봇
        self._granted: dict[str, tuple] = {}
        self._routed: dict[str, tuple] = {}
        self.alerts: list[str] = []
        self._open(probes)
        self.create_subscription(String, '/fms/state', self._state, 10)
        self.create_subscription(RobotStatus, '/fleet/robot_status',
                                 self._status, 50)
        self.create_subscription(TrafficGrant, '/fms/traffic_grant',
                                 self._grant, 50)
        self.create_subscription(String, '/frybot/event_log', self._event, 50)
        for r in robots:
            # dock/cmd 는 구독하지 않음: 듣는 쪽 수로 도킹 프로그램을 확인함
            self.create_subscription(
                String, f'/{r}/dock/state',
                lambda m, r=r: self._dock(r, m.data), 10)
        self.dock_cmd = {r: self.create_publisher(
            String, f'/{r}/dock/cmd', 10) for r in robots} if probes else {}
        # [수정 2026-12-18] 작업 지시 89: 출발 전 통신 안정 확인용.
        # 로봇 -> (마지막 값, 받은 단조 시각), false 받은 수
        self.drive_ok: dict[str, tuple] = dict.fromkeys(robots, (None, None))
        self.drive_false = collections.Counter()
        for r in robots:
            self.create_subscription(
                Bool, f'/{r}/drive_ok',
                lambda m, r=r: self._drive_ok(r, m.data), 10)
        self.cli_task = self.create_client(SubmitTask, '/fms/submit_task')
        self.cli_cmd = self.create_client(FleetCommand, '/fms/command')

    def _open(self, probes: bool) -> None:
        self.files = []

        def table(name, header):
            stream = open(self.dir / name, 'w', newline='',
                          buffering=1)
            self.files.append(stream)
            out = csv.writer(stream)
            out.writerow(header)
            return out

        self.w_time = table('timeline.csv', TIMELINE)
        self.w_lat = table('latency.csv', ('t', 'robot', 'kind', 'ms'))
        self.w_dock = table('docks.csv', ('t', 'robot', 'sec', 'result'))
        self.w_alert = table('alerts.csv', ('t', 'time', 'kind', 'text'))
        self.probe_file = open(self.dir / 'probe.jsonl', 'w', buffering=1)
        self.files.append(self.probe_file)
        del probes

    def now(self) -> float:
        """이 도구를 켠 뒤의 시각(초)."""
        return time.monotonic() - self.t0

    # ------------------------------------------------------------ 받기
    def _state(self, m: String) -> None:
        with self.lock:
            self.snap, self.snap_t = json.loads(m.data), time.monotonic()

    def _status(self, m: RobotStatus) -> None:
        if m.robot_id not in self.comm:
            return
        now, rid = time.monotonic(), m.robot_id
        with self.lock:
            self.comm[rid].status(now)
            self.safety.status(now, rid, m.x, m.y, m.yaw, m.state)
            pos = {r: p for r, p in self.safety.pos.items()
                   if now - p[3] < 0.5}
            # [수정 2026-12-17] 작업 지시 70: 최소 간격 기록에 노드도 남김
            self.node_at[rid] = m.node_id
            self.usage.distance(now - self.t0, pos, self.node_at)
            # 허가 → 로봇이 움직이기 시작했다는 보고까지(왕복)
            sent = self._granted.get(rid)
            if sent and m.state != 'WAIT_GRANT':
                if m.plan_version == sent[0]:
                    self._latency(rid, '허가', now - sent[1])
                del self._granted[rid]
            if m.state == 'WAIT_GRANT':
                self._waiting[rid] = (m.plan_version, m.reached_index)
            else:
                self._waiting.pop(rid, None)
            sent = self._routed.get(rid)
            if sent and m.plan_version >= sent[0]:
                if m.plan_version == sent[0]:
                    self._latency(rid, '경로', now - sent[1])
                del self._routed[rid]

    # [수정 2026-12-18] 작업 지시 89: 신규
    def _drive_ok(self, rid: str, ok: bool) -> None:
        with self.lock:
            self.drive_ok[rid] = (ok, time.monotonic())
            if not ok:
                self.drive_false[rid] += 1

    def steady_look(self) -> dict:
        """Steady.step 에 줄 로봇별 값."""
        with self.lock:
            return {r: dict(last=self.comm[r].last,
                            offline=self.offline[r],
                            ok=self.drive_ok[r][0], ok_t=self.drive_ok[r][1],
                            ok_false=self.drive_false[r])
                    for r in self.robots}

    def _latency(self, rid: str, kind: str, sec: float) -> None:
        self.w_lat.writerow([f'{self.now():.2f}', rid, kind,
                             f'{sec * 1000:.0f}'])

    def _grant(self, m: TrafficGrant) -> None:
        # 0.5초마다 되풀이되는 허가 중, 기다리는 로봇의 다음 구간 것만 셈
        with self.lock:
            wait = self._waiting.get(m.robot_id)
            if (wait == (m.plan_version, m.granted_index - 1)
                    and m.robot_id not in self._granted):
                self._granted[m.robot_id] = (m.plan_version,
                                             time.monotonic())

    def _event(self, m: String) -> None:
        d = json.loads(m.data)
        rid = d.get('robot_id')
        with self.lock:
            if d['event'] == 'ROBOT_OFFLINE':
                self.offline[rid] += 1
            elif d['event'] in ('PLAN', 'REPLAN') and rid in self.comm:
                self._routed[rid] = (int(d.get('plan_version') or 0),
                                     time.monotonic())

    def _dock(self, rid: str, text: str) -> None:
        word = text.split()[0] if text else ''
        with self.lock:
            old, self.dock_state[rid] = self.dock_state[rid], word
            if word not in DOCK_REST:
                self._dock_t.setdefault(rid, time.monotonic())
            elif rid in self._dock_t:
                sec = time.monotonic() - self._dock_t.pop(rid)
                self.dock_result[rid] = text
                row = dict(t=round(self.now(), 1), robot=rid,
                           sec=round(sec, 1), result=text)
                self.docks.append(row)
                self.w_dock.writerow(row.values())
            elif word == 'FAIL' and old != 'FAIL':  # 움직이기 전에 실패
                self.dock_result[rid] = text
                row = dict(t=round(self.now(), 1), robot=rid, sec=0.0,
                           result=text)
                self.docks.append(row)
                self.w_dock.writerow(row.values())

    def on_probe(self, name: str, data: dict) -> None:
        """로봇(또는 이 PC)의 CPU·온도 한 줄."""
        with self.lock:
            self.safety.probe(time.monotonic(), name, data)
            self.probe_file.write(json.dumps(dict(
                t=round(self.now(), 1), name=name,
                activity=self.activity(name), **data),
                ensure_ascii=False) + '\n')

    def activity(self, rid: str) -> str:
        """서 있음·주행·도킹 중 무엇을 하는지(이 PC 는 '')."""
        state = self.safety.state.get(rid)
        if state is None:
            return ''
        if self.dock_state.get(rid, '') not in ('', *DOCK_REST) \
                or state == 'DOCKING':
            return '도킹'
        return '주행' if state in ('MOVING', 'TURN', 'YIELD', 'BACKOFF') \
            else '서 있음'

    def alert(self, kind: str, text: str) -> None:
        """알림을 화면과 기록에 남긴다(같은 글은 한 번)."""
        if f'{kind} {text}' in self.alerts:
            return
        self.alerts.append(f'{kind} {text}')
        self.w_alert.writerow([f'{self.now():.1f}',
                               time.strftime('%H:%M:%S'), kind, text])
        print(f'\a[{kind}] {text}', flush=True)

    # ------------------------------------------------------------ 명령
    def _call(self, client, request, timeout: float = 5.0):
        """서비스를 부르고 기다린다. 응답이 없으면 None."""
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future, done = client.call_async(request), threading.Event()
        future.add_done_callback(lambda _: done.set())
        return future.result() if done.wait(timeout) else None

    def command(self, name: str, target: str = '', arg: str = '') -> tuple:
        """관제 명령을 보낸다. (성공, 글)."""
        r = self._call(self.cli_cmd, FleetCommand.Request(
            command=name, target=target, arg=arg))
        return (False, '관제가 답하지 않음') if r is None else (r.ok, r.message)

    def submit(self, kind: str, table: int) -> tuple:
        """임무를 낸다. (임무 번호 또는 '', 글)."""
        r = self._call(self.cli_task, SubmitTask.Request(
            task_type=kind, table_id=table,
            menu=fs.MENU if kind == 'SERVE' else ''))
        if r is None:
            return '', '관제가 답하지 않음'
        return r.task_id if r.accepted else '', r.message

    def state(self) -> dict | None:
        """마지막 관제 상태(2초보다 오래되면 None)."""
        with self.lock:
            if time.monotonic() - self.snap_t > 2.0:
                return None
            return self.snap

    def estop(self, why: str) -> bool:
        """전체 정지를 보내고 관제가 섰다고 알릴 때까지 확인한다."""
        self.alert('전체 정지', why)
        for _ in range(3):
            ok, text = self.command('ESTOP', 'ALL', f'fleet_run: {why}'[:120])
            if ok and rs.wait_until(
                    lambda: (self.state() or {}).get('all_stopped'), 2.0):
                return True
            self.alert('경고', f'전체 정지를 확인하지 못함: {text}')
        return False

    def stop_docks(self, sides: dict) -> None:
        """도킹 중인 로봇이 정지를 듣지 않으면 도킹 프로그램을 끈다.

        mobile_controller 는 정지 때 stop 을 한 번 보낸다. 도킹 프로그램은 그
        뒤에도 속도를 직접 낼 수 있으므로, 상태가 쉬는 상태로 바뀌지 않으면
        stop 을 다시 보내고 1초 뒤에도 그대로면 프로그램을 끈다.

        Args:
            sides: 로봇 -> robot_side.RobotSide.
        """
        def active() -> list[str]:
            with self.lock:
                return [r for r in sides
                        if self.dock_state[r] not in ('', *DOCK_REST)]

        end = time.monotonic() + 1.0
        while active() and time.monotonic() < end:
            for r in active():
                self.dock_cmd[r].publish(String(data='stop'))
            time.sleep(0.1)
        jobs = []
        for r in active():
            self.alert('경고', f'{r} 도킹 프로그램이 정지를 듣지 않아 끔')
            jobs.append(threading.Thread(target=sides[r].kill_dock))
            jobs[-1].start()
        for job in jobs:
            job.join(12.0)

    # ------------------------------------------------------------ 기록
    def sample(self) -> list[dict]:
        """1초 기록 한 묶음을 남기고 돌려준다."""
        snap, now = self.state() or {'robots': [], 'tasks': []}, self.now()
        tables = {k['id']: k['table'] for k in snap['tasks']}
        rows = []
        with self.lock:
            for r in snap['robots']:
                rid = r['id']
                h = self.safety.health.get(rid, {})
                gap, count = self.comm[rid].take()
                last = self.comm[rid].last
                gap = max(gap, time.monotonic() - last if last else 0.0)
                bits = h.get('throttled')
                rows.append(dict(zip(TIMELINE, (
                    round(now, 1), time.strftime('%H:%M:%S'), rid,
                    round(r['x'], 3), round(r['y'], 3), round(r['yaw'], 3),
                    self.safety.state.get(rid, ''), r['task'],
                    r['task_type'], tables.get(r['task'], ''), r['node'],
                    r['battery'], int(r['online']), self.activity(rid),
                    h.get('cpu'), h.get('temp'),
                    None if bits is None else hex(bits), h.get('mem'),
                    h.get('wifi'), h.get('wifi_changes'), h.get('hub_age'),
                    self.comm[rid].ping, round(gap, 2), count),
                    strict=True)))
        for row in rows:
            self.w_time.writerow(row.values())
        return rows

    def close(self) -> None:
        """기록 파일을 닫는다."""
        for stream in self.files:
            stream.close()


def screen(watch: Watcher, plan: fs.Scenario, rows: list[dict],
           video: str) -> None:
    """한 화면에 세 대의 값을 그린다(터미널이 아니면 30초마다 한 줄)."""
    t = 0.0 if plan.t0 is None else time.monotonic() - plan.t0
    head = (f'{t / 60:4.1f}분 {plan.phase} 끝난 임무 {len(plan.done)} 진행 '
            f'{len(plan.open)} 몸체 간격 최소 '
            f'{watch.usage.min_gap * 100:.1f} cm '
            f'도킹 {len(watch.docks)} {video}')
    lines = [f"{r['robot']} {r['type'] or '-':8}T{r['table'] or '-'} "
             f"{r['state'] or '-':12}{r['node']:8} CPU {r['cpu'] or '-'} % "
             f"{r['temp'] or '-'} ℃ {r['throttled'] or '-'} "
             f"배터리 {r['battery']} % 핑 {r['ping'] or '-'} ms "
             f"보고 {r['status_hz']} Hz 끊김 {r['status_gap']} s "
             f"허브 {r['hub_age'] if r['hub_age'] is not None else '-'} s"
             for r in rows]
    pc = watch.safety.health.get('pc', {})
    lines.append(f"PC     CPU {pc.get('cpu', '-')} % {pc.get('temp', '-')} ℃")
    if sys.stdout.isatty():
        print('\033[H\033[J' + '\n'.join(
            [head, *lines, '', *watch.alerts[-8:],
             'Ctrl-C: 전체 정지하고 끝냄']), flush=True)
    elif round(t) % 30 == 0:
        print(' | '.join([head, *lines]), flush=True)


class Recorder:
    """천장 카메라 녹화(scripts/cam_record.py)."""

    def __init__(self, run_dir: pathlib.Path) -> None:
        """녹화를 시작한다."""
        self.dir, self.size, self.grew = run_dir, 0, time.monotonic()
        self.log = open(run_dir / 'cam_record.log', 'w')
        self.proc = subprocess.Popen(
            [sys.executable, str(ROOT / 'scripts/cam_record.py'),
             '--runs-dir', str(run_dir.parent), '--run-id', run_dir.name,
             '--no-preview'], stdout=self.log, stderr=subprocess.STDOUT,
            start_new_session=True)

    def writing(self) -> bool:
        """영상 파일이 최근 10초 안에 커졌는지."""
        size = sum(p.stat().st_size for p in self.dir.glob('camera_*.mp4'))
        if size > self.size:
            self.size, self.grew = size, time.monotonic()
        return (self.proc.poll() is None and self.size > 0
                and time.monotonic() - self.grew < 10.0)

    def close(self) -> None:
        """SIGINT 로 닫는다(파일이 깨지지 않게)."""
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(15.0)
            except subprocess.TimeoutExpired:
                print('녹화가 SIGINT 로 끝나지 않음: 그대로 둠 '
                      f'(번호 {self.proc.pid})', flush=True)
        self.log.close()


def drive(watch: Watcher, plan: fs.Scenario, overlap: fs.OverlapCounter,
          sides: dict, recorder: Recorder | None,
          interrupted: threading.Event) -> None:
    """시나리오를 끝까지 돌린다. 정지 조건이면 전체 정지하고 돌아온다."""
    next_sample = 0.0
    while plan.phase not in ('DONE', 'STOPPED'):
        time.sleep(0.2)
        now = time.monotonic()
        snap = watch.state()
        with watch.lock:
            stop, hold, warn = watch.safety.check(now)
        if interrupted.is_set():
            stop = ['사용자가 멈춤(Ctrl-C)', *stop]
        if snap is None:
            stop.append('관제 상태가 2초 넘게 오지 않음')
        elif snap['all_stopped']:
            stop.append('다른 곳에서 전체 정지함')
        if (plan.hold_why and plan.end_t is not None
                and now - plan.end_t > plan.c.finish_timeout):
            stop.append(f'멈춘 채 풀리지 않음: {plan.hold_why}')
        if stop:
            plan.stop('; '.join(stop))
            watch.estop(plan.stop_why)
            watch.stop_docks(sides)
            break
        for text in hold:
            plan.hold(text)
        for text in warn:
            watch.alert('알림', text.rsplit(' ', 1)[0])
        if isinstance(plan, fs.DockCheck):
            with watch.lock:
                plan.docked.update(watch.dock_result)
                watch.dock_result.clear()
        was = plan.hold_why
        todo = plan.step(now, snap)
        if plan.hold_why and plan.hold_why != was or (hold and not was):
            watch.alert('새 임무 멈춤', plan.hold_why)
        overlap.update(now - plan.t0, snap['robots'])
        watch.usage.update(now - plan.t0, snap['robots'])
        _act(watch, plan, todo)
        if now >= next_sample:
            next_sample = now + 1.0
            video = ''
            if recorder:
                video = '녹화 중' if recorder.writing() else '녹화 끊김'
                if video == '녹화 끊김':
                    watch.alert('알림', '천장 카메라 녹화가 끊김')
            screen(watch, plan, watch.sample(), video)
        # 보류로 멈춘 뒤 할 일이 남지 않으면 끝냄(보류는 사람이 풀음)
        if plan.hold_why and isinstance(plan, fs.DockCheck):
            break


def _act(watch: Watcher, plan: fs.Scenario, todo: tuple | None) -> None:
    """시나리오가 고른 일 하나를 관제에 보낸다."""
    if not todo:
        return
    if todo[0] == 'submit':
        task, text = watch.submit(*todo[1:])
        if task:
            plan.submitted(time.monotonic(), *todo[1:], task)
        else:
            plan.hold(f'임무를 받지 않음 {todo[1:]}: {text}')
        return
    command = {'home': ('GO_HOME', 'ALL'), 'home_one': ('GO_HOME', *todo[1:]),
               'move': ('MOVE_TO_VERTEX', *todo[1:])}[todo[0]]
    ok, text = watch.command(*command)
    if not ok:
        plan.hold(f'명령을 받지 않음 {command}: {text}')


def check_poses(watch: Watcher, graph: Graph, use_scan: bool) -> list[str]:
    """세 대가 자기 홈에서 벽을 보고 있는지 본다.

    시작 자세를 준 로봇은 실제 자리와 달라도 준 값을 그대로 보고하므로,
    실기기는 라이다 스캔이 그 자세와 맞는지도 본다(반대로 돌아 섰는지 포함).

    Args:
        watch: 감시 노드.
        graph: 지도.
        use_scan: 라이다 스캔도 볼지(실기기).

    Returns:
        어긋난 것(비면 통과).
    """
    import numpy as np

    from frybot_control.map_catalog import profile
    from frybot_mobile.scan_match import ScanMatcher
    bad = []
    matcher = ScanMatcher(profile(graph.map_id)['yaml']) if use_scan else None
    for rid in watch.robots:
        pos = watch.safety.pos.get(rid)
        if pos is None:
            bad.append(f'{rid} 위치를 보고하지 않음')
            continue
        hx, hy = graph.pos(graph.home_of(rid))
        want = graph.home_yaw(rid)
        off = math.hypot(pos[0] - hx, pos[1] - hy)
        turn = abs(math.remainder(pos[2] - want, 2 * math.pi))
        line = (f'{rid} {graph.home_of(rid)} 에서 {off * 100:.1f} cm, '
                f'벽 쪽에서 {math.degrees(turn):.1f}도')
        ok = off <= HOME_DIST and turn <= HOME_YAW
        if matcher:
            watch.scan.pop(rid, None)
            sub = watch.create_subscription(
                LaserScan, f'/{rid}/scan',
                lambda m, rid=rid: watch.scan.__setitem__(rid, m),
                qos_profile_sensor_data)
            got = rs.wait_until(lambda rid=rid: rid in watch.scan, 5.0)
            watch.destroy_subscription(sub)
            if got:
                m = watch.scan[rid]
                pts = matcher.points(np.asarray(m.ranges), m.angle_min,
                                     m.angle_increment)
                here = matcher.score(pts, *pos[:3])
                back = matcher.score(pts, pos[0], pos[1], pos[2] + math.pi)
                line += f', 스캔 점수 {here:.3f}(반대쪽 {back:.3f})'
                # 0.04·0.006 은 mobile_controller 의 max_score·margin
                ok = ok and here <= 0.04 and here < back - 0.006
            else:
                line, ok = line + ', 스캔이 오지 않음', False
        print(('  확인 ' if ok else '  어긋남 ') + line, flush=True)
        if not ok:
            bad.append(line)
    return bad


def save(watch: Watcher, plan: fs.Scenario, overlap: fs.OverlapCounter,
         extra: dict) -> dict:
    """결과를 json·md·그래프로 남긴다."""
    result = fs.report(plan, overlap, watch.usage, dict(
        comm={r: dict(c.summary(), offline=watch.offline[r])
              for r, c in watch.comm.items()},
        docks=watch.docks, alerts=watch.alerts,
        start=0.0 if plan.t0 is None else round(plan.t0 - watch.t0, 1),
        # [수정 2026-12-17] 작업 지시 74: 온도 상한 표시가 처음 뜬 때
        # (timeline·alerts 와 같은 시각 기준)와 온도
        heat={r: dict(h, t=round(h['t'] - watch.t0, 1))
              for r, h in watch.safety.heat_first.items()},
        overlap_events=overlap.events, **extra))
    (watch.dir / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=1))
    watch.close()
    # -s: 시스템 matplotlib 은 사용자 폴더의 numpy 2 와 함께 쓰지 못함. 보고서가
    # 실패해도 기록은 남아 있고 나중에 다시 만들 수 있음
    done = subprocess.run(
        [sys.executable, '-s', str(ROOT / 'scripts/fleet_report.py'),
         str(watch.dir)], capture_output=True, text=True)
    if done.returncode:
        print(f'보고서를 만들지 못함: {done.stderr[-400:]}', flush=True)
    return result


def end_process(proc: subprocess.Popen, timeout: float) -> str:
    """런치를 SIGINT 로 끝낸다."""
    if proc.poll() is None:
        os.kill(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout)
        except subprocess.TimeoutExpired:
            return f'끝나지 않음(번호 {proc.pid})'
    return '끝남'


def launch(words: list[str], log: pathlib.Path) -> subprocess.Popen:
    """런치 하나를 띄우고 출력은 파일에 둔다."""
    stream = open(log, 'w')
    return subprocess.Popen(['ros2', 'launch', *words], stdout=stream,
                            stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, start_new_session=True)


def real_launch(config: dict, robots: list[str], registry: str,
                run_id: str) -> list[str]:
    """실기기 런치 인자(작업 지시 67 C)."""
    # [수정 2026-12-17] imu:=false -> true. IMU 는 늘 켬(사용자 결정)
    return ['frybot_bringup', 'real.launch.py', f"map_id:={config['map_id']}",
            f'robots_file:={registry}', f"robots:={','.join(robots)}",
            'planner:=ccbs', 'serving_robots:=all',
            'guest_track_required:=false', 'guest_follow_check:=false',
            'ceiling_camera:=false', 'cooking:=false', 'store:=false',
            'imu:=true', 'voice:=true', 'rviz:=false', f'run_id:={run_id}',
            # [수정 2026-12-18] 작업 지시 89: 로봇 프로그램 차례 기동
            *_stagger_words(config)]


# [수정 2026-12-18] 작업 지시 89: 신규
def _stagger_words(config: dict) -> list[str]:
    """real.launch.py 의 차례 기동 인자."""
    b = bringup_config(config)
    return [f"bringup_stagger:={'true' if b['stagger'] else 'false'}",
            f"bringup_wait_sec:={float(b['stagger_wait']):g}"]


def sim_launch(config: dict, run_dir: pathlib.Path) -> list[str]:
    """시뮬 런치 인자(매장 대역 없이 관제와 로봇만)."""
    where = os.path.relpath(run_dir, pathlib.Path('~/frybot_ws/runs')
                            .expanduser())
    return ['frybot_bringup', 'sim.launch.py', f"map_id:={config['map_id']}",
            f"robots:={len(config['robots'])}", 'planner:=ccbs',
            'store:=false', 'voice:=false', 'rviz:=false', 'auto_home:=false',
            f'run_id:={where}'] + (
        # [수정 2026-12-18] 작업 지시 89: --domain 으로 격리했으면 그 도메인
        # 그대로(sim.launch 의 net:=sim 은 도메인 74·SUBNET 으로 바꿈)
        ['net:=local'] if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
        == 'LOCALHOST' else [])


class Session:
    """한 번의 실행: 켜기, 확인, 시나리오, 끄기."""

    def __init__(self, a: argparse.Namespace, config: dict) -> None:
        """인자와 설정을 받는다."""
        self.a, self.config = a, config
        self.real = a.command == 'real'
        self.robots = (a.robots.split(',') if a.robots
                       else list(config['robots']))
        # [수정 2026-12-24] pinky1 사용 불가로 설정이 pinky2·pinky3 이 됨.
        # 시뮬은 robots:=N 이 늘 pinky1..N 이라 같은 대수의 이름으로 봄
        if not self.real and not a.robots:
            self.robots = [f'pinky{i + 1}'
                           for i in range(len(config['robots']))]
        self.run_dir = a.run_dir.resolve()
        self.interrupted = threading.Event()
        self.sides: dict[str, rs.RobotSide] = {}
        self.readers: list[rs.LineReader] = []
        self.shells: list = []
        self.proc = self.watch = self.recorder = None
        self.registry, self.executor = '', None
        self.off: list[str] = []  # 끄면서 남은 문제

    def step(self, text: str) -> None:
        """단계를 알린다. Ctrl-C 가 눌렸으면 여기서 그만둔다."""
        if self.interrupted.is_set():
            raise RuntimeError('사용자가 멈춤(Ctrl-C)')
        print(f'== {text}', flush=True)

    def run(self) -> int:
        """전체 순서를 돌린다. 통과하면 0."""
        self.run_dir.mkdir(parents=True)
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, lambda *_: self.interrupted.set())
        signal.signal(signal.SIGHUP, lambda *_: self._hangup())
        plan = self._plan()
        overlap, spin = fs.OverlapCounter(), None
        result = None
        try:
            if self.real:
                self._prepare_robots()
            # [수정 2026-12-16] 작업 지시 67: rclpy 가 Ctrl-C 를 받으면 통신을
            # 먼저 닫아 전체 정지를 보내지 못함(실기기 20261216_05). 신호는
            # 위의 이 도구 처리만 씀
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            self.watch = Watcher(self.robots, self.run_dir,
                                 self.config['safety'], self.real)
            executor = SingleThreadedExecutor()
            self.executor = executor
            executor.add_node(self.watch)
            spin = threading.Thread(target=executor.spin, daemon=True)
            spin.start()
            self._start_fleet()
            # [수정 2026-12-18] 작업 지시 89: go 를 묻기 전 통신 안정 확인
            self._steady()
            if self._go():
                drive(self.watch, plan, overlap, self.sides, self.recorder,
                      self.interrupted)
        except RuntimeError as err:
            plan.stop(str(err))
            print(f'[중단] {err}', flush=True)
        finally:
            self._shutdown()
            if self.watch:
                result = save(self.watch, plan, overlap,
                              # [수정 2026-12-17] 작업 지시 73: map_id
                              dict(stage=self.a.stage, left=self.off,
                                   map_id=self.config['map_id'],
                                   # [수정 2026-12-18] 작업 지시 89
                                   steady=self.steady))
                self.executor.shutdown()
                spin.join(3.0)
                rclpy.try_shutdown()
        return self._verdict(result)

    def _hangup(self) -> None:
        """터미널이 닫힘: 출력을 파일로 돌리고(끄기가 끊기지 않게) 끝낸다."""
        fd = os.open(self.run_dir / 'console.log',
                     os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
        os.dup2(fd, 1)
        os.dup2(fd, 2)
        self.interrupted.set()

    def _verdict(self, result: dict | None) -> int:
        if result is None:
            return 1
        bad = fs.passed(result) if self.a.stage == 'full' else (
            [] if result['result'] == 'DONE' else [result['stop']
                                                   or result['hold']])
        if self.a.stage == 'ready' and not result['stop']:
            bad = []
        bad += self.off
        print(f"{'통과' if not bad else '통과 못 함: ' + '; '.join(bad)}\n"
              f'기록: {self.run_dir}', flush=True)
        return int(bool(bad))

    def _plan(self) -> fs.Scenario:
        if self.a.stage == 'dock':
            return fs.DockCheck(self.config['scenario'], self.robots)
        if self.a.duration:
            self.config['scenario'].duration = self.a.duration
        return fs.Scenario(self.config['scenario'])

    # ------------------------------------------------------------ 켜기
    def _prepare_robots(self) -> None:
        """공유기 확인, 녹화, 카메라 허브까지."""
        from frybot_bringup import robot_remote as rr
        real = self.config['real']
        self.step('공유기와 등록부')
        ssid = subprocess.run(['iwgetid', '-r'], capture_output=True,
                              text=True).stdout.strip()
        if ssid != real['ssid']:
            raise RuntimeError(f"공유기가 {ssid!r}: {real['ssid']} 이어야 함")
        os.environ['ROS_DOMAIN_ID'] = str(real['domain_id'])
        self.registry = rs.registry_without_arms(real['robots_file'])
        reg = rr.load_registry(self.registry)
        os.environ['ROS_STATIC_PEERS'] = ';'.join(
            str(reg[r]['host']) for r in self.robots)
        self.step('천장 카메라 녹화')
        self.recorder = Recorder(self.run_dir)
        if not rs.wait_until(self.recorder.writing, 15.0):
            raise RuntimeError('천장 카메라 영상이 써지지 않음: '
                               f'{self.run_dir}/cam_record.log')
        for rid in self.robots:
            cfg = reg[rid]
            shell = rr.Ssh(rid, cfg)
            self.shells.append(shell)
            self.sides[rid] = rs.RobotSide(
                rid, shell, real['robot_dir'],
                rr.setup_lines(cfg, rr.pc_address(cfg['host'])))
        self.hosts = {r: str(reg[r]['host']) for r in self.robots}
        self.step('로봇에 켜져 있는 프로그램이 없는지')
        for rid, side in self.sides.items():
            busy = side.running()
            if busy:
                raise RuntimeError(f'{rid} 에 이미 켜져 있음: {busy}')
        self.step('카메라 허브')
        for side in self.sides.values():
            side.start('hub')

    def _start_fleet(self) -> None:
        """측정, 관제·로봇 프로그램, 도킹 프로그램까지."""
        w = self.watch
        pc = rs.LocalShell()
        self.readers.append(rs.probe_reader(
            pc, lambda d: w.on_probe('pc', d)))
        for rid, side in self.sides.items():
            self.readers.append(rs.probe_reader(
                side.shell, lambda d, rid=rid: w.on_probe(rid, d)))
            self.readers.append(rs.ping_reader(
                self.hosts[rid], w.comm[rid].on_ping))
        if self.sides:
            self.step('허브 화면 나이와 온도')
            self._wait('허브 화면이 0.5초 안에 들어오지 않거나 온도·속도 '
                       '제한을 읽지 못함', self._camera_ok, 30.0)
        self.step('관제와 로봇 프로그램')
        words = (real_launch(self.config, self.robots, self.registry,
                             self.run_dir.name)
                 if self.real else sim_launch(self.config, self.run_dir))
        (self.run_dir / 'launch_cmd.txt').write_text(
            'ros2 launch ' + ' '.join(words) + '\n')
        self.proc = launch(words, self.run_dir / 'launch.log')
        # [수정 2026-12-18] 작업 지시 89: 차례 기동이면 마지막 로봇이 늦게
        # 시작하는 만큼 연결 대기를 늘림(240초 + (대수-1) x 한 대 상한)
        b = bringup_config(self.config)
        wait = online_wait(b, len(self.robots)) if self.real else ONLINE_WAIT
        self._wait('로봇이 연결되지 않음', self._online, wait)
        if self.sides:
            self.step('도킹 프로그램')
            self._start_docks()
            time.sleep(3.0)  # 늦게 보이는 두 번째가 없는지 한 번 더
            self._wait('/<로봇>/dock/cmd 를 듣는 쪽이 하나가 아님',
                       lambda r: w.count_subscribers(f'/{r}/dock/cmd') == 1,
                       1.0)
        self.step('위치와 방향')
        # 로봇은 서 있는 동안 8초마다 위치를 다시 맞추므로 몇 번 더 봄
        for left in (2, 1, 0):
            bad = check_poses(w, Graph(self.config['map_id']), self.real)
            if not bad or not left or self.interrupted.wait(10.0):
                break
        if bad:
            raise RuntimeError('자세가 맞지 않음: ' + '; '.join(bad))

    # [수정 2026-12-18] 작업 지시 89: 신규. 세 대를 한꺼번에 켜면 새 끝점이
    # 몰려 탐색이 폭주함(86) -> 한 대 켜고 그 로봇의 dock/cmd 를 듣는 쪽이
    # 하나가 된 것을 본 뒤 다음 로봇
    def _start_docks(self) -> None:
        """도킹 프로그램을 한 대씩 켠다.

        Raises:
            RuntimeError: 30초 안에 듣는 쪽이 하나가 되지 않음.
        """
        w = self.watch
        for rid, side in self.sides.items():
            t0 = time.monotonic()
            side.start('dock')
            ok = rs.wait_until(
                lambda rid=rid: self._check_stop() or w.count_subscribers(
                    f'/{rid}/dock/cmd') == 1, 30.0)
            if not ok:
                raise RuntimeError('/<로봇>/dock/cmd 를 듣는 쪽이 하나가 '
                                   f'아님: [{rid!r}]')
            print(f'  {rid} 도킹 프로그램 켬 ({time.strftime("%H:%M:%S")}, '
                  f'{time.monotonic() - t0:.1f}초)', flush=True)

    def _check_stop(self) -> bool:
        """멈춤 요청·런치 종료면 예외(기다리는 중에 부름)."""
        if self.interrupted.is_set():
            raise RuntimeError('사용자가 멈춤(Ctrl-C)')
        if self.proc and self.proc.poll() is not None:
            raise RuntimeError('런치가 끝남: launch.log 를 볼 것')
        return False

    # [수정 2026-12-18] 작업 지시 89: 신규. go 를 묻기 전에 통신 안정 확인
    def _steady(self) -> None:
        """세 대 통신이 이어서 stable_sec 초 안정할 때까지 기다린다.

        0.1초마다 보고, 1초마다 기록(timeline)을 남기며, 5초마다와 다시
        셀 때 진행을 보여 준다. 출발 전 이상(온도 등)이면 바로 멈춘다.

        Raises:
            RuntimeError: stable_limit 안에 통과 못 함(이유를 담음).
        """
        b = bringup_config(self.config)
        if float(b['stable_sec']) <= 0:
            return
        self.step(f"통신 안정 확인({float(b['stable_sec']):g}초 이어서, "
                  f"끊김 기준 {float(b['stable_gap']):g}초, "
                  f"상한 {float(b['stable_limit']):g}초)")
        w, t0 = self.watch, time.monotonic()
        check = Steady(self.robots, b, t0)
        shown = said = t0
        told = 0
        while True:
            self._check_stop()
            now = time.monotonic()
            why = check.step(now, w.steady_look())
            # 끊김이 시작될 때와 끊긴 동안 2초마다 한 줄
            if why and (check.resets != told or now - said >= 2.0):
                print(f'  다시 셈({now - t0:.0f}초): {why}', flush=True)
                told, said = check.resets, now
            if check.passed(now):
                self.steady = dict(sec=round(now - t0, 1),
                                   resets=check.resets, last_why=check.why)
                print(f'  통과: {now - t0:.1f}초 걸림, 다시 셈 '
                      f'{check.resets}번', flush=True)
                return
            if check.expired(now):
                self.steady = dict(sec=None, resets=check.resets,
                                   last_why=check.why)
                raise RuntimeError(
                    f"통신 안정 확인 {float(b['stable_limit']):g}초 안에 통과 "
                    f"못 함(가장 길게 이어진 것이 모자람, 다시 셈 "
                    f"{check.resets}번, 마지막 이유: {check.why or '-'})")
            if now - shown >= 1.0:
                shown = now
                w.sample()
                with w.lock:
                    stop, _, _ = w.safety.check(now)
                if stop:
                    raise RuntimeError('출발 전 이상: ' + '; '.join(stop))
                held = check.held(now)
                if int(now - t0) % 5 == 0:
                    print(f"  통신 안정 {held:.0f}/"
                          f"{float(b['stable_sec']):g}초", flush=True)
            time.sleep(0.1)

    steady: dict | None = None

    def _camera_ok(self, rid: str) -> bool:
        h = self.watch.safety.health.get(rid, {})
        age = h.get('hub_age')
        return (age is not None and age < 0.5 and h.get('temp') is not None
                and h.get('throttled') is not None)

    def _online(self, rid: str) -> bool:
        snap = self.watch.state()
        return bool(snap) and rid in self.watch.safety.pos and any(
            r['id'] == rid and r['online'] for r in snap['robots'])

    def _wait(self, why: str, ok, timeout: float) -> None:
        """모든 로봇이 ok(로봇)일 때까지 기다린다."""
        def ready() -> bool:
            if self.interrupted.is_set():
                raise RuntimeError('사용자가 멈춤(Ctrl-C)')
            if self.proc and self.proc.poll() is not None:
                raise RuntimeError('런치가 끝남: launch.log 를 볼 것')
            return all(ok(r) for r in self.robots)
        if not rs.wait_until(ready, timeout):
            late = [r for r in self.robots if not ok(r)]
            raise RuntimeError(f'{why}: {late}')

    def _go(self) -> bool:
        """출발해도 되는지. 실기기는 사용자가 go 를 쳐야 한다."""
        self.watch.sample()
        # [수정 2026-12-18] 작업 지시 89: 시뮬도 --stage ready 면 확인만 하고
        # 끝냄(예전에는 ready 여도 출발)
        if not self.real:
            return self.a.stage != 'ready'
        if self.a.stage == 'ready':
            input_text = '확인만 하고 끝냅니다. Enter 를 누르면 끕니다: '
        else:
            input_text = ('로봇 주변을 비우고 정지할 준비가 됐으면 go 를 치세요'
                          '(다른 글이면 끔): ')
        print(input_text, end='', flush=True)
        import select
        while not self.interrupted.is_set():
            self.watch.sample()
            with self.watch.lock:
                stop, _, _ = self.watch.safety.check(time.monotonic())
            if stop:
                raise RuntimeError('출발 전 이상: ' + '; '.join(stop))
            if select.select([sys.stdin], [], [], 1.0)[0]:
                word = sys.stdin.readline().strip()
                if self.a.stage == 'ready':
                    return False
                if word == 'go':
                    return True
                raise RuntimeError('출발하지 않음')
        raise RuntimeError('사용자가 멈춤(Ctrl-C)')

    # ------------------------------------------------------------ 끄기
    def _shutdown(self) -> None:
        """로봇 정지 → 도킹 → 로봇 프로그램 → 허브 → 녹화 순서로 끈다."""
        if self.real and self.watch and self.proc:
            self._off('로봇 정지', self._halt)
        for rid, side in self.sides.items():
            self._off(f'{rid} 도킹 프로그램', side.stop, 'dock')
        if self.proc:
            self._off('런치', end_process, self.proc, 150.0)
        for reader in self.readers:
            reader.close()
        for rid, side in self.sides.items():
            self._off(f'{rid} 카메라 허브', side.stop, 'hub')
            self._off(f'{rid} 에 남은 것', self._left, side)
        if self.recorder:
            self._off('녹화', self.recorder.close)
        for shell in self.shells:
            shell.close()
        if self.registry:
            os.remove(self.registry)

    def _halt(self) -> str:
        """움직이는 로봇을 세운다(이미 전체 정지면 그대로)."""
        snap = self.watch.state()
        if not (snap or {}).get('all_stopped') \
                and not self.watch.estop('시험을 끝내며 정지'):
            raise RuntimeError('전체 정지를 확인하지 못함')
        self.watch.stop_docks(self.sides)
        return '전체 정지'

    @staticmethod
    def _left(side: rs.RobotSide) -> str:
        busy = side.running()
        if busy:
            raise RuntimeError(f'꺼지지 않음 {busy}')
        return '없음'

    def _off(self, name: str, func, *args) -> None:
        """끄는 일 하나. 실패해도 나머지를 계속 끄도록 적어만 둔다."""
        try:
            end = func(*args) or '끝'
        except Exception as err:  # noqa: BLE001 - 무엇이 나도 이어서 꺼야 함
            end = f'실패 {err}'
        print(f'   {name}: {end}', flush=True)
        if end.startswith(('TIMEOUT', '실패', '끝나지')):
            self.off.append(f'{name}: {end}')


def estop_once() -> int:
    """다른 터미널에서 부르는 전체 정지. 확인되면 0."""
    rclpy.init()
    node = rclpy.create_node('fleet_estop')
    client = node.create_client(FleetCommand, '/fms/command')
    request = FleetCommand.Request(command='ESTOP', target='ALL',
                                   arg='fleet_run estop')
    for _ in range(5):
        if client.wait_for_service(timeout_sec=3.0):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            if future.done() and future.result().ok:
                print(future.result().message)
                return 0
        print('관제가 답하지 않음, 다시 보냄', flush=True)
    print('전체 정지를 보내지 못함: 로봇을 들거나 전원을 끄세요')
    return 1


def cleanup(config: dict) -> int:
    """도구가 죽어 남은 도킹 프로그램 → 로봇 프로그램 → 허브를 끈다."""
    from frybot_bringup import robot_remote as rr
    real, left = config['real'], 0
    reg = rr.load_registry(os.path.expanduser(real['robots_file']))
    for rid in config['robots']:
        shell = rr.Ssh(rid, reg[rid])
        side = rs.RobotSide(rid, shell, real['robot_dir'])
        dock = side.stop('dock')
        shell.run(rr.stop_script(), timeout=30)
        hub = side.stop('hub')
        busy = side.running()
        left += bool(busy)
        print(f'{rid}: 도킹 {dock}, 허브 {hub}, 남음 {busy}', flush=True)
        shell.close()
    return int(bool(left))


def main() -> int:
    """명령을 고른다."""
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('command', choices=('sim', 'real', 'estop', 'cleanup'))
    ap.add_argument('--config', type=pathlib.Path, default=fs.CONFIG)
    ap.add_argument('--stage', choices=('ready', 'dock', 'full'),
                    default='full')
    ap.add_argument('--robots', default='', help='쉼표. 비우면 설정의 로봇')
    ap.add_argument('--domain', type=int, default=0,
                    help='estop 을 보낼 ROS 도메인. 0 이면 실기기. '
                    'sim 에 주면 그 도메인·LOCALHOST 로 격리(작업 지시 89)')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='임무를 내는 시간(초). 0 이면 설정값')
    ap.add_argument('--run-dir', type=pathlib.Path,
                    help='기록 폴더(새로 만듦). 실기기는 runs/ 아래')
    a = ap.parse_args()
    config = fs.load_config(a.config)
    if a.command == 'estop':
        # 터미널에 다른 도메인이 있어도 실기기로 감
        os.environ['ROS_DOMAIN_ID'] = str(a.domain
                                          or config['real']['domain_id'])
        return estop_once()
    if a.command == 'cleanup':
        return cleanup(config)
    if a.run_dir is None:
        ap.error('--run-dir 이 필요합니다')
    if a.command == 'real' and a.run_dir.resolve().parent != ROOT / 'runs':
        ap.error('실기기 기록은 runs/YYYYMMDD_NN_이름 이어야 합니다')
    if a.command == 'sim' and a.domain:
        # [수정 2026-12-18] 작업 지시 89: 시험용 격리(T-148). 이 PC 안에서만
        os.environ['ROS_DOMAIN_ID'] = str(a.domain)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        os.environ.pop('ROS_STATIC_PEERS', None)
    elif a.command == 'sim':
        os.environ['ROS_DOMAIN_ID'] = '74'
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
    if a.command == 'real':
        from frybot_control.control_guard import lease, preflight
        domain = int(config['real']['domain_id'])
        with lease(domain, 'fleet_run'):
            preflight(domain)
            return Session(a, config).run()
    return Session(a, config).run()


if __name__ == '__main__':
    sys.exit(main())
