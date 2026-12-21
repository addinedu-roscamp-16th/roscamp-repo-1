#!/usr/bin/env python3
# [수정 2026-12-16] 작업 지시 67: 신규
"""세 대 시나리오의 판단 부분(ROS 없음)과 빠른 모의 실행.

시뮬·실기기(fleet_run.py)와 빠른 모의가 같은 Scenario 를 쓴다. 테이블마다
안내 → 서빙 → 회수 순서를 지키면서, 지금 덜 하고 있는 종류의 임무를 먼저 내어
세 종류가 겹치게 한다.

  python3 scripts/fleet_scenario.py --runs 10           # 빠른 모의 10회
  python3 scripts/fleet_scenario.py --dock 60 --dock-fail 0.3
"""
from __future__ import annotations

import argparse
import collections
import dataclasses
import itertools
import json
import math
import pathlib
import sys

import body_gap
import yaml

# [수정 2026-12-17] 작업 지시 73: 기본 지도 v07 -> v08(사용자 결정)
CONFIG = pathlib.Path(__file__).with_name('fleet_scenario_v08.yaml')
TYPES = ('GUIDE', 'SERVE', 'COLLECT')
MENU = 'FRIED'  # 조리는 하지 않으므로 받는 곳(조리대)만 정함
FINISHED = ('DONE', 'CANCELED', 'FAILED')

# 조리대에서 로봇을 세우는 노드
# [수정 2026-12-17] 작업 지시 73 후속: 조리대 차례를 기다리는 N1·N2 도 셈
# (기다리는 로봇의 경로가 여기서 끝나 겹침을 놓쳤음. v07 에는 없는 노드)
COUNTER = ('D1_IN', 'D1_STOP', 'N1', 'N2')


@dataclasses.dataclass
class ScenarioConfig:
    """시나리오 설정(yaml 의 scenario)."""

    duration: float = 1200.0
    tables: tuple = (4, 1, 6, 2, 5, 3)
    max_tasks: int = 3
    max_tables: int = 4
    meal_sec: float = 20.0
    submit_gap: float = 2.0
    finish_timeout: float = 600.0


@dataclasses.dataclass
class SafetyLimits:
    """자동 정지 기준(yaml 의 safety).

    temp_stop: 지시 값. Raspberry Pi 가 스스로 크게 늦추기 시작하는 온도.
    status_warn: 상태 보고가 이만큼 끊기면 알림만 낸다.
    status_gap: 이만큼 끊기면 전체 정지. 일반 주행 로봇은 관제 신호가 1초
        끊기면 스스로 서지만(mobile_controller fms_timeout), 마커 도킹
        중에는 서지 않고 이 시간까지 더 움직일 수 있다.
    gap_warn: 두 몸체 사이 간격(m, body_gap.gap)이 이보다 작으면 알림만.
    gap_stop: 이보다 작으면 전체 정지. 시험 통과 기준도 같은 값.
    probe_gap: 온도를 모르면 과열을 볼 수 없어 새 임무를 멈춘다.
    """

    temp_stop: float = 85.0
    # [수정 2026-12-16] 작업 지시 67: status_gap 2 -> 5(사용자 결정), 2초는
    # 알림만. 실기기 20261216_04 가 2.0초 끊김으로 1분 50초에 멈춤
    status_warn: float = 2.0
    status_gap: float = 5.0
    # [수정 2026-12-17] 작업 지시 70: 중심 거리 min_distance 0.14 -> 몸체 사이
    # 간격(사용자 결정). 몸체가 앞뒤 17.5 cm 라 14 cm 면 이미 닿은 뒤였음
    gap_warn: float = 0.03
    gap_stop: float = 0.01
    probe_gap: float = 30.0


def load_config(path: pathlib.Path = CONFIG) -> dict:
    """설정 파일을 읽어 scenario·safety 를 자료형으로 바꿔 준다."""
    data = yaml.safe_load(pathlib.Path(path).read_text())
    data['scenario'] = ScenarioConfig(**data['scenario'])
    data['safety'] = SafetyLimits(**data['safety'])
    return data


class Scenario:
    """정해진 규칙으로 다음 임무를 고른다.

    phase: RUN(임무를 냄) → DRAIN(남은 임무를 기다림) → HOME(홈으로) → DONE.
    hold() 하면 새 임무를 멈추고, stop() 하면 STOPPED 로 끝난다.
    """

    def __init__(self, config: ScenarioConfig) -> None:
        self.c = config
        self.phase, self.t0, self.end_t = 'RUN', None, None
        self.hold_why = ''
        self.stop_why = ''
        # 테이블 -> [다음 임무 종류, 낼 수 있는 시각]
        self.next = {t: ['GUIDE', 0.0] for t in config.tables}
        self.open: dict[str, dict] = {}  # 끝나지 않은 임무
        self.done: list[dict] = []
        self.last_submit = -1e9
        self.trio_at = None  # 세 종류가 처음으로 함께 진행된 시각
        self.suspended: set = set()  # 한 번이라도 보류된 임무

    def hold(self, why: str) -> None:
        """새 임무를 멈춘다(스스로 풀지 않음)."""
        self.hold_why = self.hold_why or why

    def stop(self, why: str) -> None:
        """시나리오를 멈춤으로 끝낸다."""
        if self.phase != 'DONE':
            self.phase, self.stop_why = 'STOPPED', why

    def submitted(self, now: float, kind: str, table: int,
                  task_id: str) -> None:
        """관제가 임무를 받았음을 알린다."""
        self.last_submit = now
        self.next[table] = ['', math.inf]
        self.open[task_id] = dict(id=task_id, type=kind, table=table,
                                  submit=now - self.t0, start=None, end=None,
                                  robot='', state='PENDING')

    def step(self, now: float, snap: dict) -> tuple | None:
        """상태를 반영하고 지금 할 일 하나를 돌려준다.

        Args:
            now: 시각(초).
            snap: 관제 상태(/fms/state, FleetCore.snapshot()).

        Returns:
            ('submit', 종류, 테이블), ('home',), 할 일이 없으면 None.
        """
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        self._update(now, snap)
        if self.phase == 'RUN' and (t >= self.c.duration or self.hold_why):
            self.phase, self.end_t = 'DRAIN', now
        if self.phase == 'DRAIN' and not self.open:
            self.phase = 'HOME'
            return ('home',)
        if self.phase == 'HOME' and all(
                r['at_home'] and not r['task'] for r in snap['robots']):
            self.phase = 'DONE'
        if (self.phase in ('DRAIN', 'HOME') and not self.hold_why
                and now - self.end_t > self.c.finish_timeout):
            self.hold('남은 임무나 홈 복귀가 '
                      f'{self.c.finish_timeout:.0f}초 안에 끝나지 않음')
        return self._pick(now) if self.phase == 'RUN' else None

    def _update(self, now: float, snap: dict) -> None:
        t = now - self.t0
        for row in snap['tasks']:
            task = self.open.get(row['id'])
            if task is None:
                continue
            task['robot'] = row['robot'] or task['robot']
            task['state'] = row['state']
            if task['start'] is None and row['state'] == 'IN_PROGRESS':
                task['start'] = t
            if row['state'] == 'SUSPENDED':
                self.suspended.add(row['id'])
                self.hold(f"임무 보류 {row['id']} {row['type']} "
                          f"{row['robot']}: {row['reason']}")
            elif row['state'] in FINISHED:
                task['end'] = t
                self.done.append(self.open.pop(row['id']))
                self._advance(now, task)
        running = {k['type'] for k in self.open.values()
                   if k['state'] == 'IN_PROGRESS'}
        if self.trio_at is None and running == set(TYPES):
            self.trio_at = t

    def _advance(self, now: float, task: dict) -> None:
        """끝난 임무 다음에 그 테이블에 낼 임무를 정한다."""
        if task['state'] != 'DONE':
            self.hold(f"임무가 끝나지 못함: {task['id']} {task['state']}")
            return
        wait = self.c.meal_sec if task['type'] == 'SERVE' else 0.0
        kind = TYPES[(TYPES.index(task['type']) + 1) % len(TYPES)]
        self.next[task['table']] = [kind, now + wait]

    def _pick(self, now: float) -> tuple | None:
        """지금 덜 하고 있는 종류부터 다음 임무를 고른다."""
        if (len(self.open) >= self.c.max_tasks
                or now - self.last_submit < self.c.submit_gap):
            return None
        busy = sum(kind != 'GUIDE' for kind, _ in self.next.values())
        count = collections.Counter(k['type'] for k in self.open.values())
        ready = [(count[kind], -TYPES.index(kind), since, i, kind, table)
                 for i, (table, (kind, since)) in enumerate(self.next.items())
                 if kind and since <= now
                 and (kind != 'GUIDE' or busy < self.c.max_tables)]
        if not ready:
            return None
        *_, kind, table = min(ready)
        return 'submit', kind, table


class DockCheck(Scenario):
    """한 대씩 충전소 → 조리대 → 충전소를 다녀오는 점검(실기기 2단계).

    각 도착에서 마커 도킹이 성공했는지(docked)도 보고, 아니면 멈춘다.
    """

    def __init__(self, config: ScenarioConfig, robots: list[str]) -> None:
        """점검할 로봇 순서를 받는다."""
        super().__init__(config)
        self.plan = [(r, goal) for r in robots for goal in ('D1_STOP', '')]
        self.at: tuple | None = None
        self.there = 0.0  # 목적지에 닿은 시각(0 이면 아직)
        self.docked: dict[str, str] = {}  # 로봇 -> 마지막 도킹 결과

    def step(self, now: float, snap: dict) -> tuple | None:
        """('move', 로봇, 노드) 또는 ('home_one', 로봇)을 차례로 준다."""
        self.t0 = now if self.t0 is None else self.t0
        for row in snap['tasks']:
            if row['state'] == 'SUSPENDED':
                self.suspended.add(row['id'])
                self.hold(f"임무 보류 {row['id']} {row['robot']}: "
                          f"{row['reason']}")
        if self.phase != 'RUN' or self.hold_why:
            return None
        if self.at:
            rid, goal, since = self.at
            r = next(k for k in snap['robots'] if k['id'] == rid)
            there = r['node'] == goal if goal else r['at_home']
            if now - since > self.c.finish_timeout:
                self.hold(f'{rid} 가 {goal or "홈"}에 가지 못함')
            if not there or r['task'] or r['route'] or now - since < 3.0:
                return None
            # 도킹 결과가 상태보다 늦게 올 수 있어 닿은 뒤 5초까지 기다림
            self.there = self.there or now
            if rid not in self.docked and now - self.there < 5.0:
                return None
            self.there = 0.0
            name = f'{rid} {goal or "홈"} 도킹'
            result = self.docked.pop(rid, '')
            self.done.append(dict(id=name, type='DOCK', table='', robot=rid,
                                  submit=since - self.t0, start=None,
                                  end=now - self.t0, state=result or '없음'))
            self.at = None
            if not result.startswith('DONE'):
                self.hold(f'{name} 실패: {result or "도킹하지 않음"}')
                return None
        if not self.plan:
            self.phase = 'DONE'
            return None
        rid, goal = self.plan.pop(0)
        self.at = (rid, goal, now)
        self.docked.pop(rid, None)
        return ('move', rid, goal) if goal else ('home_one', rid)


class OverlapCounter:
    """경로 겹침을 종류별로 센다.

    같은 두 로봇의 겹침이 이어지는 동안은 한 번이고, 끊겼다 다시 생기면 또
    센다. 상태의 route 는 지금 노드부터 남은 경로이다.
    """

    KINDS = {'entrance': '입구(B5) 안내와 충전소 출입',
             'counter': '조리대 한 곳을 향한 서빙·회수',
             'head_on_A': 'A 통로 마주 오기',
             'head_on_B': 'B 통로 마주 오기',
             'cross_C2': '가운데 통로(C2) 함께 지남',
             'wait': '다른 로봇이 막아 기다림'}

    def __init__(self) -> None:
        self.count = collections.Counter()
        self.seconds = collections.Counter()
        self.events: list[dict] = []
        self._on: set = set()
        self._last = None

    def update(self, t: float, robots: list[dict]) -> None:
        """상태 한 장을 반영한다."""
        now_on = set()
        for a, b in itertools.combinations(robots, 2):
            for kind in self._pair(a, b):
                now_on.add((kind, a['id'], b['id']))
        dt = 0.0 if self._last is None else t - self._last
        self._last = t
        for key in sorted(now_on):
            self.seconds[key[0]] += dt
            if key not in self._on:
                self.count[key[0]] += 1
                self.events.append(dict(t=round(t, 1), kind=key[0],
                                        robots=list(key[1:])))
        self._on = now_on

    @staticmethod
    def _edges(robot: dict) -> set:
        route = robot['route']
        return set(zip(route, route[1:], strict=False))

    def _pair(self, a: dict, b: dict) -> list[str]:
        out = []
        ra, rb = set(a['route']), set(b['route'])
        for x, rx, ry in ((a, ra, rb), (b, rb, ra)):
            if (x['task_type'] == 'GUIDE' and 'B5' in rx and 'B5' in ry
                    and any(n.startswith('H') for n in ry)):
                out.append('entrance')
                break
        types = {a['task_type'], b['task_type']}
        if types <= {'SERVE', 'COLLECT'} and all(
                r & set(COUNTER) or z['node'] in COUNTER
                for z, r in ((a, ra), (b, rb))):
            out.append('counter')
        opposite = {(v, u) for u, v in self._edges(a)} & self._edges(b)
        out += [f'head_on_{row}' for row in 'AB'
                if any(u[0] == v[0] == row for u, v in opposite)]
        if 'C2' in ra and 'C2' in rb:
            out.append('cross_C2')
        if b['id'] == a['blocked_by'] or a['id'] == b['blocked_by']:
            out.append('wait')
        return out


class Usage:
    """로봇별 움직인 시간·거리·임무 시간과 로봇 사이 최소 간격."""

    MOVING = 0.01  # 이보다 빠르면(m/s) 움직인 것으로 봄

    def __init__(self) -> None:
        self.robots: dict[str, dict] = {}
        self._last: dict[str, tuple] = {}
        self.min_distance, self.min_pair = math.inf, None
        # [수정 2026-12-17] 작업 지시 70: 몸체 사이 간격의 최솟값
        self.min_gap, self.min_gap_pair = math.inf, None

    def update(self, t: float, robots: list[dict]) -> None:
        """상태 한 장을 반영한다(0.2초보다 자주 주어도 됨)."""
        for r in robots:
            use = self.robots.setdefault(
                r['id'], dict(drive=0.0, task=0.0, dist=0.0))
            old = self._last.get(r['id'])
            if old and t - old[0] < 0.2:
                continue
            self._last[r['id']] = (t, r['x'], r['y'])
            if not old:
                continue
            dt, step = t - old[0], math.dist(old[1:], (r['x'], r['y']))
            if step > self.MOVING * dt:
                use['drive'] += dt
                use['dist'] += step
            if r['task']:
                use['task'] += dt

    def distance(self, t: float, pos: dict[str, tuple],
                 nodes: dict[str, str] | None = None) -> None:
        """같은 때의 로봇 자세로 최소 거리와 최소 몸체 간격을 고친다.

        Args:
            t: 시각(초).
            pos: 로봇 -> (x, y, yaw, ...).
            nodes: 로봇 -> 마지막으로 도착한 노드(기록용).
        """
        for (a, pa), (b, pb) in itertools.combinations(pos.items(), 2):
            d = math.dist(pa[:2], pb[:2])
            if d < self.min_distance:
                self.min_distance = d
                self.min_pair = dict(t=round(t, 1), robots=[a, b],
                                     at=[[round(v, 3) for v in p[:2]]
                                         for p in (pa, pb)])
            # [수정 2026-12-17] 작업 지시 70: 몸체 사이 간격도 남김
            g = body_gap.gap(pa, pb)
            if g < self.min_gap:
                self.min_gap = g
                self.min_gap_pair = dict(
                    t=round(t, 1), robots=[a, b],
                    nodes=[(nodes or {}).get(r, '') for r in (a, b)],
                    at=[[round(v, 3) for v in p[:2]] for p in (pa, pb)],
                    yaw_deg=[round(math.degrees(p[2]))
                             if body_gap.known(p[2]) else None
                             for p in (pa, pb)], center=round(d, 3))


class SafetyMonitor:
    """감시 값으로 전체 정지·새 임무 멈춤을 판단한다.

    시각은 모두 이 PC 에서 값을 받은 때(초)이다.
    """

    # [수정 2026-12-17] 작업 지시 70: 경고 뒤 이만큼(m) 더 벌어져야 같은 쌍을
    # 다시 경고함(3 cm 근처에서 흔들릴 때 쏟아지지 않게)
    GAP_CLEAR = 0.01

    # get_throttled: 1·2 번 비트는 지금 주파수 제한·스로틀, 17·18 번은 켠 뒤
    # 한 번이라도 있었음. 0 번(전압 낮음)은 알림만
    # [수정 2026-12-17] 작업 지시 74(C-03): 온도 상한 표시(3·19 번)는 정지에서
    # 빼고 알림만(사용자 결정. 전: 0xE, 0xE0000). 12-16 주행이 81.8 ℃ 의
    # 0x80000 으로 멈춤
    THROTTLE_NOW, THROTTLE_PAST, UNDERVOLT = 0x6, 0x60000, 0x1
    HEAT_NOW, HEAT_PAST = 0x8, 0x80000

    def __init__(self, robots: list[str], limits: SafetyLimits,
                 probes: bool = False) -> None:
        """감시할 로봇과 기준을 정한다.

        Args:
            robots: 로봇 이름.
            limits: 기준값.
            probes: True 면 온도 기록이 끊겨도 새 임무를 멈춘다(실기기).
        """
        self.l, self.robots, self.probes = limits, list(robots), probes
        self.pos: dict[str, tuple] = {}  # 로봇 -> (x, y, yaw, 받은 시각)
        self.status_t: dict[str, float] = {}
        self.state: dict[str, str] = {}
        self.health: dict[str, dict] = {}
        self.health_t: dict[str, float] = {}
        self.base: dict[str, int] = {}  # 시작할 때 이미 있던 발생 이력
        # 로봇 -> 온도 상한 표시가 처음 뜬 때의 시각·온도·값
        self.heat_first: dict[str, dict] = {}
        self.near: set = set()  # 경고를 내고 아직 벌어지지 않은 쌍
        self.near_count: collections.Counter = collections.Counter()

    def status(self, now: float, rid: str, x: float, y: float, yaw: float,
               state: str) -> None:
        """로봇 상태 보고 하나를 받는다."""
        self.status_t[rid], self.state[rid] = now, state
        if state in ('LOCALIZING', 'NOT_LOCALIZED'):
            self.pos.pop(rid, None)  # 이때의 좌표는 뜻이 없음
        else:
            self.pos[rid] = (x, y, yaw, now)

    def probe(self, now: float, rid: str, data: dict) -> None:
        """온도·속도 제한 기록 하나를 받는다."""
        self.health[rid], self.health_t[rid] = data, now
        bits = data.get('throttled')
        if bits is None:
            return
        past = self.THROTTLE_PAST | self.HEAT_PAST
        new = bits & past & ~self.base.setdefault(rid, bits & past)
        # [수정 2026-12-17] 작업 지시 74: 처음 뜬 때만 남김
        if bits & self.HEAT_NOW or new & self.HEAT_PAST:
            self.heat_first.setdefault(
                rid, dict(t=now, temp=data.get('temp'), throttled=bits))

    def check(self, now: float) -> tuple[list[str], list[str], list[str]]:
        """지금 값으로 판단한다.

        Returns:
            (전체 정지 사유, 새 임무를 멈출 사유, 알림).
        """
        stop, hold, warn = [], [], []
        for rid in self.robots:
            gap = now - self.status_t.get(rid, -math.inf)
            if gap > self.l.status_gap:
                stop.append(f'{rid} 상태 보고가 {gap:.1f}초 끊김')
            elif gap > self.l.status_warn:
                warn.append(f'{rid} 상태 보고가 끊김 {gap:.1f}초')
            if self.state.get(rid) in ('LOCALIZING', 'NOT_LOCALIZED'):
                hold.append(f'{rid} 위치를 모름({self.state[rid]})')
            self._heat(now, rid, stop, hold, warn)
        for (a, pa), (b, pb) in itertools.combinations(self.pos.items(), 2):
            self._close(a, b, body_gap.gap(pa, pb), stop, warn)
        return stop, hold, warn

    # [수정 2026-12-17] 작업 지시 70: 신규(중심 거리 판정을 대신함)
    def _close(self, a: str, b: str, gap: float, stop: list,
               warn: list) -> None:
        """몸체 간격으로 정지·경고를 정한다. 경고는 가까워질 때마다 한 번."""
        text = f'{a}·{b} 몸체 간격 {gap * 100:.1f} cm'
        if gap < self.l.gap_stop - 1e-9:
            stop.append(text)
        if gap < self.l.gap_warn - 1e-9 and (a, b) not in self.near:
            self.near.add((a, b))
            self.near_count[a, b] += 1
            # fleet_run 은 마지막 낱말을 떼고 같은 글을 한 번만 알림
            warn.append(f'{text}({self.near_count[a, b]}번째) 경고')
        elif gap >= self.l.gap_warn + self.GAP_CLEAR:
            self.near.discard((a, b))

    def _heat(self, now: float, rid: str, stop: list, hold: list,
              warn: list) -> None:
        data = self.health.get(rid, {})
        temp, bits = data.get('temp'), data.get('throttled')
        if temp is not None and temp >= self.l.temp_stop:
            stop.append(f'{rid} 온도 {temp:.1f} ℃')
        if bits is not None:
            new = bits & self.THROTTLE_PAST & ~self.base.get(rid, 0)
            if bits & self.THROTTLE_NOW or new:
                stop.append(f'{rid} 속도 제한 {bits:#x}')
            if bits & self.UNDERVOLT:
                warn.append(f'{rid} 전압 낮음 {bits:#x}')
        # [수정 2026-12-17] 작업 지시 74: 글이 늘 같아 fleet_run 이 로봇마다
        # 한 번만 알림(마지막 낱말은 떼고 비교함)
        if rid in self.heat_first:
            first = self.heat_first[rid]
            warn.append(f"{rid} 온도 상한 표시가 뜸(처음 {first['temp']} ℃) "
                        f"{first['throttled']:#x}")
        if (data.get('hub_age') or 0.0) > 1.0:
            warn.append(f"{rid} 허브 화면이 {data['hub_age']:.1f}초 지남")
        # 읽기가 끊겼거나, 왔는데 값이 비면 온도를 모르는 것
        gap = now - self.health_t.get(rid, -math.inf)
        if self.probes and (gap > self.l.probe_gap or temp is None
                            or bits is None):
            hold.append(f'{rid} 온도·속도 제한을 알 수 없음')


def report(scenario: Scenario, overlap: OverlapCounter, usage: Usage,
           extra: dict | None = None) -> dict:
    """결과를 한 dict 로 모은다."""
    tasks = sorted(scenario.done + list(scenario.open.values()),
                   key=lambda k: k['submit'])
    for k in tasks:
        for name in ('submit', 'start', 'end'):
            k[name] = None if k[name] is None else round(k[name], 1)
    done = collections.Counter(
        k['type'] for k in scenario.done if k['state'] == 'DONE')
    return dict(
        result=scenario.phase, hold=scenario.hold_why, stop=scenario.stop_why,
        done={k: done[k] for k in TYPES}, unfinished=len(scenario.open),
        suspended=sorted(scenario.suspended), trio_at=scenario.trio_at,
        overlap={k: dict(count=overlap.count[k],
                         seconds=round(overlap.seconds[k], 1))
                 for k in overlap.KINDS},
        robots={r: {k: round(v, 2) for k, v in u.items()}
                for r, u in sorted(usage.robots.items())},
        min_distance=(round(usage.min_distance, 3)
                      if usage.min_pair else None),
        min_pair=usage.min_pair,
        # [수정 2026-12-17] 작업 지시 70
        min_gap=round(usage.min_gap, 4) if usage.min_gap_pair else None,
        min_gap_pair=usage.min_gap_pair, tasks=tasks, **(extra or {}))


def passed(result: dict) -> list[str]:
    """예행연습 기준에 어긋난 것을 돌려준다(비면 통과)."""
    bad = []
    if result['result'] != 'DONE':
        bad.append(f"끝까지 가지 못함({result['result']} "
                   f"{result['stop'] or result['hold']})")
    if result['suspended'] or result['unfinished']:
        bad.append('보류되거나 끝나지 않은 임무가 있음')
    bad += [f'{k} 완료 0건' for k, n in result['done'].items() if not n]
    bad += [f'겹침 {k} 0번' for k, v in result['overlap'].items()
            if not v['count']]
    # [수정 2026-12-17] 작업 지시 70: 중심 거리 0.14 m -> 몸체 간격(정지 기준)
    if result['min_gap'] is None or result['min_gap'] < SafetyLimits.gap_stop:
        bad.append(f"몸체 간격 {result['min_gap']} m {result['min_gap_pair']}")
    return bad


def markdown(result: dict) -> str:
    """결과를 표로 적는다."""
    trio = result['trio_at']
    lines = [f"- 결과: {result['result']} {result['stop'] or result['hold']}",
             f"- 완료: {result['done']}, 보류 {len(result['suspended'])}건, "
             f"남음 {result['unfinished']}건",
             '- 세 종류가 처음 함께 진행된 때: '
             + ('없음' if trio is None else f'{trio:.0f}초'),
             # [수정 2026-12-17] 작업 지시 70: 예전 기록에는 min_gap 이 없음
             f"- 몸체 사이 최소 간격: {result.get('min_gap')} m "
             f"{result.get('min_gap_pair')}",
             f"- 중심 사이 최소 거리(참고): {result['min_distance']} m "
             f"{result['min_pair']}",
             # [수정 2026-12-17] 작업 지시 74: 예전 기록에는 heat 가 없음
             '- 온도 상한 표시가 처음 뜬 때: ' + (', '.join(
                 f"{r} {h['t']:.0f}초 {h['temp']} ℃({h['throttled']:#x})"
                 for r, h in sorted(result['heat'].items())) or '없음')
             if 'heat' in result else '- 온도 상한 표시: 기록 없음',
             '', '| 겹침 | 횟수 | 시간(초) |', '|---|---|---|']
    lines += [f"| {OverlapCounter.KINDS[k]} | {v['count']} | {v['seconds']} |"
              for k, v in result['overlap'].items()]
    lines += ['', '| 로봇 | 움직인 시간(초) | 임무 시간(초) | 거리(m) |',
              '|---|---|---|---|']
    lines += [f"| {r} | {u['drive']} | {u['task']} | {u['dist']} |"
              for r, u in result['robots'].items()]
    lines += ['', '| 냄 | 시작 | 끝 | 임무 | 테이블 | 로봇 | 상태 |',
              '|---|---|---|---|---|---|---|']
    lines += [f"| {k['submit']} | {k['start']} | {k['end']} | {k['type']} | "
              f"{k['table']} | {k['robot']} | {k['state']} |"
              for k in result['tasks']]
    return '\n'.join(lines) + '\n'


# ------------------------------------------------------------------ 빠른 모의
def run_mock(config: dict, seed: int = 0, dock: float = 25.0,
             dock_fail: float = 0.0) -> dict:
    """FleetCore 와 모의 로봇으로 시나리오 하나를 돌린다.

    모의 로봇은 A1·B1 → 조리대(대기 줄이 있는 v08 은 D1_IN → 조리대), 앞
    지점 → 충전대의 마지막 이동을 마커 도킹처럼 dock 초 동안 한 번에 하고,
    관제에는 끝난 뒤 마지막 노드 도착만 알린다(mobile_controller 와 같음).
    실패하면 그 시간을 제자리에서 보낸 뒤 원래 이동을 한다(실제 충전대와
    v08 조리대는 멈추고 임무를 보류하므로 다름).

    Args:
        config: load_config() 결과.
        seed: 난수 씨앗(구간 시간 흔들림, 도킹 실패).
        dock: 마커 도킹 한 번의 시간(초).
        dock_fail: 도킹이 실패할 비율.

    Returns:
        report() 결과.
    """
    from frybot_control import mock_fleet as mf

    class DockFleet(mf.MockFleet):
        """마지막 이동을 마커 도킹으로 하는 모의 함대."""

        docks: dict = {}
        count = collections.Counter()

        def _move(self, bot):
            tgt = bot.reached + 1
            end = len(bot.route) - 1
            names = [n for n, _, _ in bot.route]
            key = (bot.id, bot.pv)
            # [수정 2026-12-17] 작업 지시 73: v08 은 D1_IN 에서 도킹을 시작함
            queue = self.core.graph.queue
            counter = (not queue and names[-1] == 'D1_STOP'
                       and tgt == end - 1 and tgt > 0
                       and names[tgt - 1] in ('A1', 'B1'))
            last = names[-1] in self.homes or (
                queue and names[-1] == queue['dock'])
            home = last and tgt == end and tgt > 0
            state = self.docks.get(key)
            if state == 'skip' or not (counter or home) \
                    or tgt > bot.granted:
                super()._move(bot)
                return
            if state is None:
                ok = self._rng.random() >= dock_fail
                self.count['dock' if ok else 'dock_fail'] += 1
                state = self.docks[key] = [0.0, (bot.x, bot.y), ok]
            state[0] += self.dt
            part = min(1.0, state[0] / dock) if dock > 0 else 1.0
            _, tx, ty = bot.route[-1]
            if not state[2]:
                if part >= 1.0:
                    self.docks[key] = 'skip'
                return
            sx, sy = state[1]
            bot.x, bot.y = sx + (tx - sx) * part, sy + (ty - sy) * part
            # [수정 2026-12-17] 작업 지시 73: 들어가는 방향(벽 쪽)을 보게 함.
            # 전에는 앞 이동의 방향이 남아 홈에서 옆을 보는 것으로 셌고, 홈
            # 사이가 23.0 cm 인 v08 에서 몸체 간격이 0.4 cm 로 잘못 나옴
            bot.yaw = math.atan2(ty - sy, tx - sx)
            if part >= 1.0:
                bot.reached, pv = end, bot.pv
                self.core.on_route_progress(bot.id, pv, end)
                if bot.pv == pv:
                    bot.route = None

    robots = config['robots']
    fleet = DockFleet(
        robots, mf.TimeModel('measured', mf.MEASURED_SPEED,
                             mf.MEASURED_OVERHEAD, jitter=0.2,
                             guide_speed=0.05),
        seed=seed, pv_base=0, scheduler='min_cost_eta_rh', planner='ccbs',
        # [수정 2026-12-21] 작업 지시 93: 3.5 -> 4.5(런치 기본값과 같게)
        guide_start_hold=4.5, guide_arrive_hold=2.0)
    fleet.docks, fleet.count = {}, collections.Counter()
    graph = fleet.core.graph
    fleet.homes = {graph.home_of(r) for r in robots}
    for rid in robots:
        fleet.place(rid, graph.home_of(rid))
    for _ in range(10):
        fleet.step()
    scenario, overlap = Scenario(config['scenario']), OverlapCounter()
    usage = Usage()
    start = fleet.t
    limit = (config['scenario'].duration
             + 2 * config['scenario'].finish_timeout)
    while scenario.phase != 'DONE' and fleet.t - start < limit:
        fleet.step()
        usage.distance(fleet.t - start,
                       {b.id: (b.x, b.y, b.yaw)
                        for b in fleet.bots.values()},
                       {r.id: r.node for r in fleet.core.robots.values()})
        if round(fleet.t / fleet.dt) % 3:
            continue
        snap = fleet.core.snapshot()
        overlap.update(fleet.t - start, snap['robots'])
        usage.update(fleet.t - start, snap['robots'])
        todo = scenario.step(fleet.t, snap)
        if todo and todo[0] == 'submit':
            task = fleet.core.submit_task(
                todo[1], table_id=todo[2],
                menu=MENU if todo[1] == 'SERVE' else '')
            scenario.submitted(fleet.t, todo[1], todo[2], task)
        elif todo:
            fleet.core.command('GO_HOME', 'ALL')
    return report(scenario, overlap, usage, dict(
        map_id=graph.map_id,  # [수정 2026-12-17] 작업 지시 73
        seed=seed, seconds=round(fleet.t - start, 1), dock=dict(fleet.count),
        close_time=round(fleet.close_time, 1), stall30=fleet.stall30,
        unplanned30=fleet.unplanned30))


def main() -> int:
    """빠른 모의를 여러 번 돌려 요약을 출력한다.

    Returns:
        모두 통과하면 0.
    """
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config', type=pathlib.Path, default=CONFIG)
    ap.add_argument('--runs', type=int, default=10)
    ap.add_argument('--dock', type=float, default=25.0,
                    help='마커 도킹 한 번의 시간(초)')
    ap.add_argument('--dock-fail', type=float, default=0.0)
    ap.add_argument('--out', type=pathlib.Path, help='결과 json 파일')
    a = ap.parse_args()
    config, results = load_config(a.config), []
    import os
    os.environ['FRYBOT_MAP_ID'] = config['map_id']
    for seed in range(a.runs):
        r = run_mock(config, seed, a.dock, a.dock_fail)
        r['bad'] = passed(r)
        results.append(r)
        print(f"#{seed} {r['seconds']:.0f}s 완료 {r['done']} "
              f"몸체 간격 {r['min_gap']} m 정지30 {r['unplanned30']} "
              f"도킹 {r['dock']} 이동 "
              f"{[round(u['drive']) for u in r['robots'].values()]} 겹침 "
              f"{[v['count'] for v in r['overlap'].values()]} "
              f"세종류 {r['trio_at']} {'통과' if not r['bad'] else r['bad']}",
              flush=True)
    if a.out:
        a.out.write_text(json.dumps(results, ensure_ascii=False, indent=1))
    return int(any(r['bad'] for r in results))


if __name__ == '__main__':
    sys.exit(main())
