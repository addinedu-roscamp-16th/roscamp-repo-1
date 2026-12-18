"""사고 잠금과 사고 구역(작업 지시 78, T-139).

[수정 2026-12-17] 작업 지시 78(T-139): 신규. 관리자가 로봇의 "사고"를 누르면
그 로봇을 세우고, 처리자와 메모를 적어 "사고 종료"를 하기 전에는 어떤 명령으로도
움직이지 않게 한다. 사고 자리의 노드는 다른 로봇의 계획과 허가에서 뺀다(노드를
못 쓰면 거기에 닿는 통로도 못 씀). 이웃 노드는 막지 않는다.

명령 INCIDENT·INCIDENT_END 와 보류 사유 INCIDENT 는 Confluence I/F v0.3 에 없는
이름이다(I/F 승인 전). 메시지 정의는 바꾸지 않고 기존 명령 통로의 값으로 쓴다.
"""
from __future__ import annotations

import json
import math
import os

# [수정 2026-12-17] 작업 지시 82(T-140): INCIDENT_CLEAR(충돌 확인 결과 이상
# 없음) 추가. 로봇이 스스로 선 충돌(COLLISION, COLLISION_CHECK 상태)도 여기서
# 등록함. 이름은 모두 I/F 승인 전
COMMANDS = ('INCIDENT', 'INCIDENT_END', 'INCIDENT_CLEAR')
_HIT_AGAIN = 2.0   # 끝낸 충돌을 로봇이 계속 알리면 다시 등록할 때까지(초)
# 사고 중인 로봇에 거절하는 명령(로봇이나 그 로봇의 임무가 대상)
_REFUSED = ('RESUME', 'PAUSE', 'RETRY_TASK', 'REASSIGN', 'GO_HOME',
            'MOVE_TO_VERTEX')
_RETRY_SEC = 2.0   # 구역 안에 선 로봇을 다시 내보내 보는 간격(초)
_BAD_FILE = '사고 기록 파일을 읽지 못해 모든 로봇을 잠금'


# [수정 2026-12-17] 작업 지시 85 후속: 로봇이 보낸 이유 이름 -> 화면 문구
# (frybot_mobile/collision.py 의 REASONS 와 같은 이름)
_REASONS = {'turn': '스스로 돌던 중이라 회전은 근거 아님',
            'still': '회전이 거의 없음',
            'wall': '가까운 것은 지도 벽뿐',
            'none': '라이다에 물체 없음'}


# [수정 2026-12-17] 작업 지시 82(T-140): 신규
def _side(text: str) -> str:
    """부딪힌 쪽의 도(앞 0, 왼쪽 90)를 말로 바꾼다."""
    if text == 'v':
        return '위아래'
    try:
        return ('앞', '왼쪽', '뒤', '오른쪽')[round(float(text) / 90) % 4]
    except ValueError:
        return '방향 모름'


class IncidentManager:
    """사고 중인 로봇과 막은 구역을 관리한다.

    Attributes:
        items: 로봇 id -> 사고 정보(위치 노드, 시각, 임무 등).
        zone: 막은 노드 집합.
        notices: 관리자에게 보일 알림(취소한 음식 서빙).
    """

    def __init__(self, core, path: str = '') -> None:
        """관제 코어와 저장 파일을 받고, 남아 있는 잠금을 다시 건다.

        Args:
            core: FleetCore(로봇 목록이 만들어진 뒤).
            path: 잠금을 저장할 JSON 파일. 비면 저장하지 않음.
        """
        self.core = core
        self.path = os.path.expanduser(path) if path else ''
        self.items: dict[str, dict] = {}
        self.zone: frozenset = frozenset()
        self.notices: list[dict] = []
        self._restored: list[dict] = []
        self._waits: dict[str, str] = {}  # 막혀 기다리는 로봇 -> 목적지
        # [수정 2026-12-17] 작업 지시 82: 로봇 -> (끝낸 충돌 번호, 끝낸 시각)
        self._ended: dict[str, tuple] = {}
        self._load()

    # ------------------------------------------------------------ 저장
    def _load(self) -> None:
        """저장된 잠금을 읽어 로봇을 세운 채로 시작한다.

        파일이 깨졌으면 어느 로봇이 사고였는지 모르므로 모두 잠근다.
        """
        if not self.path or not os.path.exists(self.path):
            return
        try:
            with open(self.path, encoding='utf-8') as fh:
                rows = json.load(fh)['incidents']
            # [수정 2026-12-17] 작업 지시 82: 예전 파일에 없는 칸을 채움
            self.items = {str(i['robot']): {
                **self._row(str(i['robot']), ''), **i,
                'nodes': list(i['nodes'])} for i in rows}
        except (OSError, ValueError, KeyError, TypeError) as e:
            self.items = {rid: self._row(rid, f'{_BAD_FILE}: {e}')
                          for rid in self.core.robots}
        for i in self.items.values():
            if i.get('map_id') != self.core.graph.map_id:
                i['nodes'] = []  # 다른 지도의 노드: 위치 보고 뒤 다시 정함
            r = self.core.robots.get(i['robot'])
            if r is not None:
                r.estop, r.homed = True, True
        # 관제 노드의 발행자가 아직 없으므로 기록은 첫 주기에 남김
        self._restored = list(self.items.values())
        self._refresh()

    def _save(self) -> str:
        """잠금을 파일에 쓴다.

        Returns:
            실패하면 화면에 덧붙일 문구, 아니면 ''.
        """
        if not self.path:
            return ''
        tmp = f'{self.path}.tmp'
        try:
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
            with open(tmp, 'w', encoding='utf-8') as fh:
                json.dump({'incidents': list(self.items.values())}, fh,
                          ensure_ascii=False, indent=1)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, self.path)
        except OSError as e:
            self.core.io.log('INCIDENT_SAVE_FAIL', result='FAIL',
                             reason=str(e))
            return (' (주의: 사고 기록을 저장하지 못해 관제를 다시 켜면 '
                    '잠금 상태가 화면과 다를 수 있습니다)')
        return ''

    def _row(self, rid: str, note: str) -> dict:
        """저장할 사고 정보 한 줄."""
        return dict(robot=rid, nodes=[], map_id=self.core.graph.map_id,
                    since=self.core.now, note=note, task='', task_type='',
                    table=0, order=0, menu='', food=False,
                    source='', detail='',
                    # [수정 2026-12-17] 작업 지시 82: 충돌 번호, 관리자가
                    # 사고인지 이상 없음인지 골라야 하는지
                    hit='', check=False)

    # ------------------------------------------------------------ 구역
    def _locate(self, r) -> list[str]:
        """보고 위치가 속한 노드. 두 노드 사이면 양 끝."""
        g, pos = self.core.graph, (r.x, r.y)
        near = g.nearest_node(*pos)
        if math.dist(pos, g.nodes[near]) <= self.core.off_node_dist:
            return [near]
        best = (g.safe_dist / 2, None)
        for a, b in g.edges:
            (ax, ay), (bx, by) = g.nodes[a], g.nodes[b]
            size = (bx - ax) ** 2 + (by - ay) ** 2
            k = ((pos[0] - ax) * (bx - ax) + (pos[1] - ay) * (by - ay)) / size
            if not 0.0 < k < 1.0:
                continue
            d = math.dist(pos, (ax + k * (bx - ax), ay + k * (by - ay)))
            if d < best[0]:
                best = (d, [a, b])
        return best[1] or [near]

    def _refresh(self) -> None:
        """막은 노드를 다시 모으고, 오래된 계획 실패 묶음을 지운다."""
        self.zone = frozenset(n for i in self.items.values()
                              for n in i['nodes']
                              if n in self.core.graph.nodes)
        for r in self.core.robots.values():
            r.plan_fail = None

    def _component(self, start: str) -> set:
        """막은 노드를 지나지 않고 start 에서 갈 수 있는 노드."""
        seen, todo = {start}, [start]
        while todo:
            for n, _ in self.core.graph.adj[todo.pop()]:
                if n not in seen and n not in self.zone:
                    seen.add(n)
                    todo.append(n)
        return seen

    def no_way(self, r, goal: str) -> str:
        """로봇 r 이 goal 로 갈 수 없는 이유('' = 막히지 않음)."""
        if not self.zone:
            return ''
        if goal in self.zone:
            return f'{goal} 는 사고 구역입니다'
        if goal not in self._component(r.heading or r.node):
            return f'사고 구역({self.text()})에 막혀 {goal} 로 갈 길이 없습니다'
        return ''

    def text(self) -> str:
        """막은 노드 이름을 이은 문구."""
        return ', '.join(sorted(self.zone))

    def can_do(self, r, t) -> bool:
        """임무 t 의 이동 단계를 모두 갈 수 있는 로봇인지(새 배정용)."""
        if not self.zone:
            return True
        g, ok = self.core.graph, self._component(r.heading or r.node)
        return all(any(n in ok and n not in self.zone for n in
                       g.table_nodes.get(ph[1]) or [g.resolve(ph[1])])
                   for ph in t.phases[t.pi:] if ph[0] == 'move')

    def goal_for(self, r, goal: str) -> str:
        """막힌 테이블 자리 대신 같은 테이블의 갈 수 있는 자리를 고른다.

        Args:
            r: 로봇.
            goal: 가려던 노드.

        Returns:
            바꾼 노드. 바꿀 것이 없으면 goal 그대로.
        """
        t = r.task
        if (not self.no_way(r, goal) or t is None or not t.table_id
                or t.pi >= len(t.phases) or t.phases[t.pi][0] != 'move'):
            return goal
        g = self.core.graph
        sides = g.table_nodes.get(f'T{t.table_id}:serve', ())
        if g.resolve(t.phases[t.pi][1]) != goal or goal not in sides:
            return goal
        free = [n for n in sides if not self.no_way(r, n)]
        if not free:
            return goal
        side = min(free, key=lambda n: g.shortest_dist(r.node, n))
        ph = t.phases[t.pi]
        t.phases[t.pi] = (ph[0], side, *ph[2:])
        return side

    def hold(self, r, goal: str, mode: str) -> str:
        """가려는 길이 사고 구역에 막혔으면 기다리게 한다.

        Args:
            r: 로봇.
            goal: 가려는 노드.
            mode: 이동 방식.

        Returns:
            '' 막히지 않음, 'STAY' 지금 자리(또는 이미 허가받은 노드)에서
            기다림, 'NODE' 노드 사이에 서 있으니 앞 노드까지만 가서 기다림,
            'OUT' 구역 밖으로 나가기 시작함.
        """
        # 구역 쪽으로 가다 섰는데 돌아갈 노드가 없으면 그대로 기다림(노드로
        # 돌아가는 첫 구간은 허가 없이 가므로 구역을 첫 노드로 주면 안 됨)
        stuck = r.heading in self.zone and not r.route
        if not stuck and not self.no_way(r, goal):
            r.zone_wait = None
            return ''
        c = self.core
        r.zone_wait, r.zone_try = (goal, mode), c.now
        if stuck:
            r.pending_goal = None
            return 'STAY'
        if self._must_leave(r):
            return 'OUT' if c._retreat(r, None, goal=goal, mode=mode,
                                       clear=c.cq.inner) else 'STAY'
        r.pending_goal = None
        r.yield_to = r.yield_from = ''
        if r.heading and r.route:  # 달리는 중: 허가받은 노드까지만
            r.route = r.route[:max(r.granted, r.idx) + 1]
            return 'STAY'
        if r.route:
            c._stop_route(r)
        return 'NODE' if r.heading else 'STAY'

    def _must_leave(self, r) -> bool:
        """비워야 할 자리에 서 있는지(구역 안, 또는 기다리며 선 조리대)."""
        return not r.heading and (r.node in self.zone or (
            r.zone_wait is not None and r.node in self.core.cq.inner))

    def _clear(self) -> None:
        """구역으로 허가받았거나 가는 중인 로봇을 세우고 다시 계획한다."""
        c = self.core
        for r in sorted(c.robots.values(), key=lambda o: o.id):
            if r.id in self.items:
                continue
            pos = c.graph.nodes.get(r.heading)
            entering = r.heading in self.zone and (
                r.heading != r.node
                or math.dist((r.x, r.y), pos) > c.off_node_dist)
            if entering:
                goal, mode = r.pending_goal[:2] if r.pending_goal \
                    else (r.goal, r.mode)
                was = bool(r.route or r.pending_goal)
                if r.route:
                    c._stop_route(r)
                r.yield_to = r.yield_from = ''
                c._rejoin(r, avoid=self.zone)
                if r.task is None and not r.returning:
                    goal, mode = r.node, 'NORMAL'
                if was:
                    r.pending_goal = (goal, mode, c.now + 1.0)
                c.io.log('ZONE_STOP', robot_id=r.id, zone_id=r.node,
                         task_id=r.task.id if r.task else '',
                         reason=f'incident_zone={self.text()}')
            elif r.route and any(s.node in self.zone
                                 for s in r.route[r.idx + 1:]):
                r.needs_replan = True

    # ------------------------------------------------------------ 명령
    def refuse(self, cmd: str, target: str) -> str:
        """사고 때문에 받을 수 없는 명령이면 이유, 아니면 ''."""
        if cmd not in _REFUSED:
            return ''
        t = self.core.tasks.get(target)
        rid = t.robot_id if t is not None else target
        if rid not in self.items:
            return ''
        if self.items[rid]['check']:
            return (f'{rid} 은(는) 충돌 확인이 필요해 서 있습니다. 로봇을 보고 '
                    '"사고" 또는 "이상 없음"을 먼저 고르세요.')
        return (f'{rid} 은(는) 사고 처리 중이라 움직일 수 없습니다. 처리자와 '
                '메모를 적어 "사고 종료"를 먼저 하세요.')

    def command(self, cmd: str, rid: str, arg: str) -> tuple[bool, str]:
        """사고(INCIDENT)와 사고 종료(INCIDENT_END) 명령.

        Args:
            cmd: COMMANDS 중 하나. INCIDENT_CLEAR 는 충돌 확인이 필요한
                로봇에만 쓴다(처리자·메모 없이 풀림).
            rid: 로봇 id.
            arg: INCIDENT 는 메모(없어도 됨), INCIDENT_END 는
                {"by": 처리자, "memo": 메모} JSON.

        Returns:
            (성공 여부, 화면에 보일 문구).

        Raises:
            KeyError: 없는 로봇일 때.
        """
        if cmd == 'INCIDENT':
            if rid in self.items and self.items[rid]['check']:
                return self._confirm(rid, arg)
            return self.start(self.core.robots[rid], arg)
        if cmd == 'INCIDENT_CLEAR':
            return self._no_damage(rid)
        return self._end(rid, arg)

    def start(self, r, note: str = '', source: str = 'BUTTON',
              detail: str = '', hit: str = '',
              check: bool = False) -> tuple[bool, str]:
        """로봇을 잠그고 구역을 막는다.

        관리자 버튼 말고 다른 곳(작업 지시 82 의 충돌 감지)에서도 부른다.

        Args:
            r: 로봇.
            note: 메모.
            source: 시작한 방법. BUTTON(관리자 버튼), AUTO(자동 감지).
            detail: 감지 값(충격 크기·방향 등, 기록과 화면용).
            hit: 로봇이 매긴 충돌 번호.
            check: 관리자가 사고인지 이상 없음인지 골라야 하는지.

        Returns:
            (성공 여부, 화면에 보일 문구). 이미 사고 중이면 실패.
        """
        c = self.core
        if r.id in self.items:
            return False, f'{r.id} 은(는) 이미 사고 처리 중입니다.'
        row = self._row(r.id, note)
        row.update(source=source, detail=detail, hit=hit, check=check)
        row['nodes'], t = self._locate(r), r.task
        if t is not None:
            row.update(task=t.id, task_type=t.type, table=t.table_id,
                       order=t.order_id, menu=t.menu, food=self._food(t))
        self.items[r.id] = row
        c._estop_robot(r, note, 'INCIDENT')
        if c.all_stopped:
            c.all_stop_held[r.id] = '사고'
        saved = self._save()
        self._refresh()
        c.io.log('COLLISION_CHECK' if check else 'INCIDENT',
                 robot_id=r.id, zone_id='-'.join(row['nodes']),
                 task_id=row['task'], order_id=row['order'] or '',
                 result='ADMIN_NOTIFIED',
                 reason=' '.join(filter(None, (f'source={source}', detail,
                                               note))))
        self._clear()
        return True, (f'{r.id} 사고: 로봇을 세우고 {self.text()} 을(를) '
                      f'막았습니다.{saved}')

    # [수정 2026-12-17] 작업 지시 82(T-140): 아래 셋은 신규
    def on_collision(self, r, text: str) -> None:
        """로봇이 충돌로 스스로 섰다고 알린 상태를 사고로 등록한다.

        로봇은 풀릴 때까지 같은 값을 계속 보내므로 번호로 한 번만 센다.

        Args:
            r: 로봇(위치 보고를 반영한 뒤).
            text: COLLISION 또는 COLLISION_CHECK 로 시작하는 상태
                (frybot_mobile/collision.py).
        """
        # [수정 2026-12-17] 작업 지시 85 후속: 여섯째 칸의 이유로 문구를
        # 만듦(전: 확인 필요면 늘 "라이다에 물체 없음", 넘어져도 충격으로만
        # 보임). 이유 칸이 없는 예전 로봇은 전과 같은 문구
        name, _, rest = text.partition(':')
        key, size, side, near, why = (rest.split(':') + [''] * 5)[:5]
        codes = [c for c in why.split('+') if c]
        if 'tip' in codes:
            detail = f'넘어짐({_side(side)}), 충격 {size} m/s²'
        else:
            detail = f'충격 {size} m/s², {_side(side)}'
            if near not in ('', '-'):
                detail += f', 물체 {near} cm'
            if name != 'COLLISION' and not codes:
                codes = ['none']
            detail += ''.join(f', {_REASONS[c]}' for c in codes
                              if c in _REASONS)
        row = self.items.get(r.id)
        if row is not None:
            if row['hit'] != key:    # 버튼을 먼저 눌렀거나 사고 중 또 충돌
                row.update(hit=key, detail=detail)
                self._save()
                self.core.io.log('INCIDENT_HIT', robot_id=r.id,
                                 task_id=row['task'], reason=detail)
            return
        old, when = self._ended.get(r.id, ('', 0.0))
        if old != key or self.core.now - when >= _HIT_AGAIN:
            self.start(r, source='AUTO', detail=detail, hit=key,
                       check=name != 'COLLISION')

    def _confirm(self, rid: str, note: str) -> tuple[bool, str]:
        """충돌 확인 결과 사고로 정한다(잠금과 구역은 그대로)."""
        row = self.items[rid]
        row.update(check=False, note=note)
        saved = self._save()
        self.core.io.log(
            'INCIDENT', robot_id=rid, zone_id='-'.join(row['nodes']),
            task_id=row['task'], order_id=row['order'] or '',
            result='ADMIN_NOTIFIED',
            reason=f'source=AUTO {row["detail"]} confirmed {note}'.strip())
        return True, (f'{rid} 사고로 처리합니다. 처리한 뒤 "사고 종료"를 '
                      f'하세요.{saved}')

    def _no_damage(self, rid: str) -> tuple[bool, str]:
        """충돌 확인 결과 이상 없음: 하던 임무를 이어 간다."""
        row = self.items.get(rid)
        if row is None or not row['check']:
            return False, f'{rid} 은(는) 충돌 확인을 기다리는 로봇이 아닙니다.'
        self.core.io.log('COLLISION_CLEAR', robot_id=rid,
                         task_id=row['task'], result='OK',
                         zone_id='-'.join(row['nodes']),
                         reason=row['detail'])
        return True, f'{rid} 이상 없음: 다시 출발합니다.{self._unlock(rid)[1]}'

    def _unlock(self, rid: str, drop_food: bool = False) -> tuple[str, str]:
        """잠금과 구역을 풀고 로봇들을 다시 보낸다.

        [수정 2026-12-17] 작업 지시 82: _end 에서 나눔(내용은 그대로).

        Args:
            rid: 로봇 id.
            drop_food: 싣고 있던 음식의 서빙을 취소할지.

        Returns:
            (음식 취소 문구, 덧붙일 문구).
        """
        c, row = self.core, self.items.pop(rid)
        if row['hit']:
            self._ended[rid] = (row['hit'], c.now)
        saved = self._save()
        self._refresh()
        r = c.robots.get(rid)
        food = self._drop_food(r, row) if drop_food else ''
        acts = [] if r is None else self._release(r, bool(food))
        # 구역 때문에 기다리던 로봇도 같은 안내를 듣고 출발
        acts += [(o, lambda o=o: self._resume(o))
                 for o in c.robots.values() if self._can_go(o)]
        c._restart(acts)
        return food, ((' 전체 정지 중이라 전체 재개 뒤에 움직입니다.'
                       if c.all_stopped else '') + saved)

    @staticmethod
    def _food(t) -> bool:
        """음식이 로봇 위에 있는 서빙인지.

        정지 중에 팔 작업이 끝나면 단계 번호만 넘어가고 화물 표시는 그대로라,
        싣기를 마친 것과 내리기를 마친 것을 다음 단계로 구분한다.
        """
        if t.type != 'SERVE' or t.state in ('DONE', 'CANCELED'):
            return False
        step = t.phases[t.pi][:2] if t.pi < len(t.phases) else ()
        if t.carrying:
            return step != ('event', 'DELIVERED')
        return step == ('event', 'LOADED')

    def _end(self, rid: str, arg: str) -> tuple[bool, str]:
        """처리자와 메모를 확인하고 잠금을 푼다."""
        c = self.core
        if rid not in self.items:
            return False, f'{rid} 은(는) 사고 처리 중이 아닙니다.'
        if self.items[rid]['check']:  # [수정 2026-12-17] 작업 지시 82
            return False, self.refuse('RESUME', rid)
        try:
            d = json.loads(arg)
            by = str(d.get('by') or '').strip()
            memo = str(d.get('memo') or '').strip()
        except (ValueError, AttributeError):
            by = memo = ''
        if not by or not memo:
            msg = '처리자와 메모를 모두 적어야 사고를 끝낼 수 있습니다.'
            c.io.log('CMD_REJECT', robot_id=rid, result='INCIDENT_END',
                     reason=msg)
            return False, msg
        row = self.items[rid]
        c.io.log('INCIDENT_END', robot_id=rid, task_id=row['task'],
                 zone_id='-'.join(row['nodes']), result='OK',
                 order_id=row['order'] or '', reason=f'by={by} memo={memo}')
        food, more = self._unlock(rid, drop_food=True)
        msg = f'{rid} 사고 종료(처리자 {by}).'
        if food:
            msg += f' {food}'
        return True, msg + more

    def _drop_food(self, r, row: dict) -> str:
        """싣고 있던 음식의 서빙을 취소하고 관리자 알림을 남긴다.

        재조리 주문은 만들지 않는다.

        Args:
            r: 로봇(관제에 없으면 None).
            row: 사고 정보.

        Returns:
            알림 문구. 음식이 없었으면 ''.
        """
        c, t = self.core, r.task if r is not None else None
        if t is not None:
            if not self._food(t):
                return ''
            if not t.carrying:  # 싣기만 끝남: 받는 곳의 접시도 줄임
                c.take_dish(t)
            c.command('CANCEL_TASK', t.id, 'INCIDENT_FOOD')
        elif not row['food'] or (row['task'] in c.tasks):
            return ''  # 음식이 없었거나, 사고 중에 이미 취소한 임무
        msg = (f'싣고 있던 음식(주문 #{row["order"]}, {row["table"]}번 테이블, '
               f'{row["menu"]})의 서빙 {row["task"]} 을(를) 취소했습니다. 로봇 '
               '위의 음식을 치우고 재조리 여부를 정하세요.')
        self.notices.append(dict(t=c.now, robot=row['robot'],
                                 task=row['task'], msg=msg))
        del self.notices[:-10]
        c.io.log('ALERT', robot_id=row['robot'], task_id=row['task'],
                 order_id=row['order'] or '', result='ADMIN_NOTIFIED',
                 reason='INCIDENT_FOOD canceled, no auto remake')
        return msg

    def _release(self, r, food: bool) -> list:
        """사고가 끝난 로봇의 재출발 동작을 만든다.

        Args:
            r: 로봇.
            food: 음식 서빙을 취소해 홈으로 보낼 로봇인지.

        Returns:
            [(로봇, 출발 동작)]. 전체 정지 중이면 전체 재개에 맡기고 [].
        """
        c, t = self.core, r.task
        # 음식을 치운 로봇, 홈에서 쉬던 로봇, 조리대를 막고 선 로봇은 홈으로.
        # 관리자가 이동 명령으로 세워 둔 로봇은 예전 RESUME 처럼 그 자리
        if (t is None and c.graph.map_id and r.node != r.home
                and (food or r.rest_home or c.cq.inside(r))):
            r.rest_home = r.returning = True
            r.park = r.home
            r.return_tries, r.home_failed = 0, False
        if c.all_stopped:  # 전체 재개가 이 로봇도 풀게 넘김
            c.all_stop_held.pop(r.id, None)
            c.all_stop_robots.add(r.id)
            if t is not None and t.state == 'SUSPENDED':
                t.reason = 'E_STOP'
                c.all_stop_tasks[t.id] = r.id
            return []
        return [(r, lambda: c._resume_stopped(r, 'INCIDENT_END'))]

    # ------------------------------------------------------------ 주기
    def _can_go(self, r) -> bool:
        """기다리던 로봇이 이제 출발할 수 있는지."""
        return bool(
            r.zone_wait and r.restart is None and r.online and not r.estop
            and not r.route and not r.pending_goal
            and not (r.task and r.task.state != 'IN_PROGRESS')
            and not self.no_way(r, r.zone_wait[0]))

    def _resume(self, r) -> None:
        """기다리던 로봇을 다시 보낸다."""
        if r.zone_wait and not r.estop:
            goal, mode = r.zone_wait
            self.core._start_move(r, goal, mode)

    def _wait_goal(self, r) -> str:
        """구역에 막혀 기다리는 목적지('' = 아님).

        조리대가 막히면 대기 자리(N1·N2)에서 차례를 기다리는 로봇도 해당한다.
        """
        if r.zone_wait:
            return r.zone_wait[0]
        t, spec = r.task, self.core.cq.spec
        if (spec and t is not None and t.state == 'IN_PROGRESS'
                and t.pi < len(t.phases) and t.phases[t.pi][0] == 'queue'
                and self.no_way(r, spec['dock'])):
            return spec['dock']
        return ''

    def waiting(self, r) -> bool:
        """구역에 막혀 기다리는 로봇인지(알람용)."""
        return r.id in self._waits

    def _note_waits(self) -> None:
        """막혀 기다리는 로봇을 모으고, 새로 막힌 로봇은 한 번 알린다."""
        c, now = self.core, {}
        for r in c.robots.values():
            goal = self._wait_goal(r)
            if not goal:
                continue
            now[r.id] = goal
            if r.id not in self._waits:
                c.io.log('ALERT', robot_id=r.id, zone_id=goal,
                         task_id=r.task.id if r.task else '',
                         result='ADMIN_NOTIFIED',
                         reason=f'INCIDENT_ZONE_WAIT zone={self.text()}')
        self._waits = now

    def tick(self) -> None:
        """위치를 다시 정하고, 기다리는 로봇과 구역 안 로봇을 움직인다."""
        c = self.core
        for i in self._restored:
            c.io.log('INCIDENT_RESTORED', robot_id=i['robot'],
                     zone_id='-'.join(i['nodes']), result='LOCKED',
                     reason=i.get('note', ''))
        self._restored = []
        for rid, i in self.items.items():
            r = c.robots.get(rid)
            if not i['nodes'] and r is not None and r.online:
                i.update(nodes=self._locate(r), map_id=c.graph.map_id)
                self._save()
                self._refresh()
                self._clear()
        for r in c.robots.values():
            if r.zone_wait and r.task is None and not r.returning:
                r.zone_wait = None  # 임무가 취소됨
                continue
            if self._can_go(r) and c.now - r.zone_try >= _RETRY_SEC:
                self._resume(r)
            elif self._must_leave(r) and r.id not in self.items:
                self._leave(r)
        self._note_waits()

    def _leave(self, r) -> None:
        """구역이나 조리대에 선 로봇을 밖으로 보낸다(팔 작업이 끝난 뒤)."""
        c, t = self.core, r.task
        if (not r.online or r.estop or r.route or r.pending_goal or r.heading
                or r.arm_busy or r.restart or (t and t.state == 'SUSPENDED')
                or c.now - r.zone_try < _RETRY_SEC):
            return
        if t is not None and not r.zone_wait:
            return  # 잠깐 서는 단계: 끝나면 다음 이동으로 나감
        r.zone_try = c.now
        if r.zone_wait:
            c._start_move(r, *r.zone_wait)
        elif c.graph.map_id and r.rest_home and r.node != r.home:
            c._return_home(r, reason='incident_zone')
        else:
            c._retreat(r, None, stay=True)

    def state(self) -> dict:
        """화면용 상태."""
        c = self.core
        return dict(
            items=[dict(i, age=round(c.now - i['since'], 1))
                   for i in self.items.values()],
            zone=sorted(self.zone),
            waiting=dict(self._waits),
            notices=list(self.notices))
