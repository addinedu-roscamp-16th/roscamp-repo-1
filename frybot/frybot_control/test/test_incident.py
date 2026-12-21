"""사고 잠금, 사고 구역, 재출발 음성(작업 지시 78, T-139).

[수정 2026-12-17] 작업 지시 78: 신규. 관제 코어는 실기기와 같고 로봇만
모의(MockFleet)이다. 지도는 test_map_v08.
"""
import json
import math

import pytest

from frybot_control.fleet_core import STATUS_TIMEOUT_SEC
from frybot_control.layout import Graph
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel
from frybot_control.restaurant import Restaurant
from frybot_control.voice_events import VoiceEvents

END = json.dumps({'by': '홍길동', 'memo': '바닥 닦음'})
NODES = sorted(Graph('test_map_v08').nodes)


class _World(MockFleet):
    """허가와 경로를 남기는 세 대 모의."""

    def __init__(self, starts=('H1', 'H2', 'H3'), **core):
        ids = [f'pinky{i + 1}' for i in range(len(starts))]
        self.granted, self.cut = [], set()
        super().__init__(ids, TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                         scheduler='min_cost_eta_rh', planner='ccbs', **core)
        status = self.core.on_robot_status

        def on_status(rid, *a, **k):
            if rid not in self.cut:
                status(rid, *a, **k)
        self.core.on_robot_status = on_status
        for rid, node in zip(ids, starts, strict=True):
            self.place(rid, node)
        self.run(0.3)

    def grant(self, robot_id, task_id, plan_version, index):
        """허가한 노드를 남긴다."""
        node = self.core.robots[robot_id].route[index].node
        self.granted.append((self.t, robot_id, node))
        super().grant(robot_id, task_id, plan_version, index)

    def run(self, sec):
        """SEC 초 돌린다."""
        end = self.t + sec
        while self.t < end - 1e-9:
            self.step()

    def until(self, cond, limit=400.0):
        """cond() 가 참이 될 때까지 돌린다."""
        end = self.t + limit
        while not cond():
            assert self.t < end, self.where()
            self.step()

    def where(self):
        """막혔을 때 볼 로봇 상태."""
        return {r.id: (r.node, r.heading, r.task and (
            r.task.id, r.task.state, r.task.reason, r.task.phases[r.task.pi:]),
            r.zone_wait, r.pending_goal, r.blocked_by, r.returning)
            for r in self.core.robots.values()}

    def give(self, rid, kind='SERVE', table=5):
        """임무 하나를 이 로봇에게 맡긴다."""
        tid = self.core.submit_task(kind, table_id=table, menu='FRIED'
                                    if kind == 'SERVE' else '')
        t = self.core.tasks[tid]
        self.core._assign(t, self.core.robots[rid])
        return t

    def count(self, event, rid=''):
        """관제 로그에서 event 가 나온 횟수."""
        return sum(e['event'] == event and rid in ('', e['robot_id'])
                   for e in self.events)

    def quiet(self):
        """진행 중인 임무와 이동이 모두 끝났는지."""
        c = self.core
        return (all(t.state in ('DONE', 'CANCELED')
                    for t in c.tasks.values())
                and not any(r.route or r.pending_goal or r.task or r.returning
                            for r in c.robots.values()))


@pytest.fixture
def world(monkeypatch):
    """v08 모의를 만드는 함수."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    return _World


def _pos(w, rid):
    return w.bots[rid].x, w.bots[rid].y


# ------------------------------------------------------------ 잠금
def test_no_command_moves_the_locked_robot(world):
    """어떤 명령으로도 움직이지 않고 거절 이유가 나온다."""
    w = world()
    t = w.give('pinky1')
    w.run(6.0)
    ok, msg = w.core.command('INCIDENT', 'pinky1')
    assert ok and '사고' in msg
    assert (t.state, t.reason) == ('SUSPENDED', 'INCIDENT')
    at = _pos(w, 'pinky1')
    for cmd, target, arg in (
            ('RESUME', 'pinky1', ''), ('RETRY_TASK', t.id, ''),
            ('REASSIGN', t.id, ''), ('GO_HOME', 'pinky1', ''),
            ('MOVE_TO_VERTEX', 'pinky1', 'B3'), ('PAUSE', 'pinky1', ''),
            ('RESUME', 'pinky1', '')):
        ok, msg = w.core.command(cmd, target, arg)
        assert not ok and '사고 종료' in msg, cmd
        w.run(3.0)
        assert _pos(w, 'pinky1') == at
    for cmd in ('GO_HOME', 'ESTOP', 'RESUME'):
        w.core.command(cmd, 'ALL')
        w.run(3.0)
    w.core.command('ESTOP', 'pinky1')
    w.core.command('RESUME', 'ALL')
    w.core.command('CANCEL_TASK', t.id)
    w.run(60.0)
    assert _pos(w, 'pinky1') == at
    assert 'pinky1' in w.core.estopped()


def test_resume_all_keeps_the_locked_robot(world):
    """전체 재개는 다른 로봇만 푼다."""
    w = world()
    w.core.command('INCIDENT', 'pinky1')
    w.core.command('ESTOP', 'ALL')
    ok, msg = w.core.command('RESUME', 'ALL')
    assert ok and 'pinky1: 사고' in msg
    assert w.core.estopped() == ['pinky1']


def test_end_during_all_stop_waits_for_resume_all(world):
    """전체 정지 중 사고를 끝내면 전체 재개 때 이어 간다."""
    w = world()
    t = w.give('pinky1', 'COLLECT')
    w.run(5.0)
    w.core.command('ESTOP', 'ALL')
    w.core.command('INCIDENT', 'pinky1')
    assert t.reason == 'INCIDENT'
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]
    at = _pos(w, 'pinky1')
    w.run(5.0)
    assert _pos(w, 'pinky1') == at and 'pinky1' in w.core.estopped()
    w.core.command('RESUME', 'ALL')
    w.until(w.quiet)
    assert t.state == 'DONE'


@pytest.mark.parametrize('arg', [
    '', 'x', '[]', '{}', '{"by": "", "memo": "m"}', '{"by": " ", "memo": "m"}',
    '{"by": "a", "memo": ""}', '{"by": null, "memo": "m"}'])
def test_end_needs_name_and_memo(world, arg):
    """처리자나 메모가 비면 풀리지 않는다."""
    w = world()
    w.core.command('INCIDENT', 'pinky2')
    ok, msg = w.core.command('INCIDENT_END', 'pinky2', arg)
    assert not ok and '처리자' in msg
    assert w.core.estopped() == ['pinky2']


def test_record_has_name_and_memo(world):
    """기록에 처리자와 메모가 남는다."""
    w = world()
    w.core.command('INCIDENT', 'pinky2')
    assert w.core.command('INCIDENT_END', 'pinky2', END)[0]
    row = next(e for e in w.events if e['event'] == 'INCIDENT_END')
    assert row['reason'] == 'by=홍길동 memo=바닥 닦음'
    assert not w.core.command('INCIDENT_END', 'pinky2', END)[0]


def test_idle_robot_raises_an_alarm(world):
    """임무가 없는 로봇도 사고 목록과 기록에 나온다."""
    w = world()
    w.core.command('INCIDENT', 'pinky3')
    s = w.core.snapshot()
    assert [i['robot'] for i in s['incident']['items']] == ['pinky3']
    assert s['robots'][2]['incident']
    assert s['robots'][2]['unavailable_reason'] == 'INCIDENT'
    assert w.count('INCIDENT', 'pinky3') == 1


def test_other_sources_can_start_an_incident(world):
    """버튼이 아닌 곳에서 시작해도 같은 잠금이고 방법이 기록된다."""
    w = world()
    r = w.core.robots['pinky1']
    assert w.core.inc.start(r, source='AUTO', detail='impact=7.2')[0]
    assert not w.core.inc.start(r, source='AUTO')[0]
    assert not w.core.command('RESUME', 'pinky1')[0]
    item = w.core.snapshot()['incident']['items'][0]
    assert (item['source'], item['detail']) == ('AUTO', 'impact=7.2')
    row = next(e for e in w.events if e['event'] == 'INCIDENT')
    assert row['reason'] == 'source=AUTO impact=7.2'


def test_unknown_robot_and_double_press(world):
    """없는 로봇과 두 번 누르기는 거절한다."""
    w = world()
    assert not w.core.command('INCIDENT', 'pinky9')[0]
    assert w.core.command('INCIDENT', 'pinky1')[0]
    assert not w.core.command('INCIDENT', 'pinky1')[0]


# ------------------------------------------------------------ 저장
def test_lock_survives_restart(world, tmp_path):
    """관제를 다시 켜도 잠금과 구역이 남고, 종료하면 사라진다."""
    path = str(tmp_path / 'runs' / 'incidents.json')
    starts = ('A3', 'H2', 'H3')
    w = world(starts, incident_file=path)
    w.core.command('INCIDENT', 'pinky1', '넘어짐')
    w = world(starts, incident_file=path)
    assert w.core.estopped() == ['pinky1']
    assert w.core.inc.zone == {'A3'}
    for cmd in ('RESUME', 'GO_HOME'):
        assert not w.core.command(cmd, 'pinky1')[0]
    w.run(20.0)
    assert _pos(w, 'pinky1') == w.core.graph.nodes['A3']
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]
    w = world(starts, incident_file=path)
    assert not w.core.estopped() and not w.core.inc.zone


def test_broken_file_locks_every_robot(world, tmp_path):
    """잠금 파일을 읽지 못하면 모두 잠근다."""
    path = tmp_path / 'incidents.json'
    path.write_text('{"incidents": [')
    w = world(incident_file=str(path))
    assert len(w.core.estopped()) == 3
    for rid in ('pinky1', 'pinky2', 'pinky3'):
        assert w.core.command('INCIDENT_END', rid, END)[0]
    assert not w.core.estopped()


def test_save_failure_is_shown(world, tmp_path):
    """저장에 실패하면 문구로 알리고 잠금은 그대로 건다."""
    (tmp_path / 'f').write_text('')
    w = world(incident_file=str(tmp_path / 'f' / 'incidents.json'))
    ok, msg = w.core.command('INCIDENT', 'pinky1')
    assert ok and '저장하지 못해' in msg
    assert w.core.estopped() == ['pinky1']


def test_other_map_keeps_lock_and_finds_place_again(world, tmp_path):
    """다른 지도의 기록이면 노드는 위치 보고로 다시 정한다."""
    path = tmp_path / 'incidents.json'
    path.write_text(json.dumps({'incidents': [dict(
        robot='pinky1', nodes=['D1_IN'], map_id='test_map_v07', since=1.0,
        note='', task='', task_type='', table=0, order=0, menu='',
        food=False)]}))
    w = world(('B3', 'H2', 'H3'), incident_file=str(path))
    assert w.core.inc.zone == {'B3'}


# ------------------------------------------------------------ 음식
def test_food_serving_is_canceled_not_resumed(world):
    """음식을 실은 서빙은 종료 뒤 취소되고 재조리는 만들지 않는다."""
    w = world()
    t = w.give('pinky1')
    w.until(lambda: t.carrying and w.core.robots['pinky1'].route)
    w.run(3.0)
    w.core.command('INCIDENT', 'pinky1')
    ok, msg = w.core.command('INCIDENT_END', 'pinky1', END)
    assert ok and '재조리' in msg
    assert t.state == 'CANCELED' and len(w.core.tasks) == 1
    assert len(w.core.snapshot()['incident']['notices']) == 1
    w.until(w.quiet)
    assert w.core.robots['pinky1'].node == 'H1'


def test_food_taken_while_stopping_is_canceled(world):
    """정지 직후 싣기가 끝났어도 음식을 실은 것으로 본다."""
    w = world()
    t = w.give('pinky1')
    w.core.slots['FRY_PICKUP'] = 1
    w.until(lambda: w.core.robots['pinky1'].arm_busy == 'LOAD')
    w.core.command('INCIDENT', 'pinky1')
    w.run(5.0)
    assert not t.carrying
    assert '재조리' in w.core.command('INCIDENT_END', 'pinky1', END)[1]
    assert t.state == 'CANCELED' and w.core.slots['FRY_PICKUP'] == 0


def test_food_already_put_down_is_delivered(world):
    """정지 직후 내리기가 끝났으면 전달로 이어 간다."""
    w = world()
    t = w.give('pinky1')
    w.until(lambda: w.core.robots['pinky1'].arm_busy == 'UNLOAD')
    w.core.command('INCIDENT', 'pinky1')
    w.run(5.0)
    assert '재조리' not in w.core.command('INCIDENT_END', 'pinky1', END)[1]
    w.until(w.quiet)
    assert t.state == 'DONE'


def test_restaurant_updates_the_open_alarm():
    """이미 보류된 임무를 사고로 바꾸면 알람이 둘로 늘지 않는다."""
    class _IO:
        def __getattr__(self, name):
            return lambda *a, **k: None
    rest = Restaurant(_IO())
    ev = dict(task_id='S1', task_type='SERVE', state='SUSPENDED',
              robot_id='pinky1', visit_id=0, order_id=0, item_id=0,
              table_id=1, reason='E_STOP')
    rest.on_task_event(ev)
    rest.on_task_event(dict(ev, reason='INCIDENT'))
    assert [i['reason'] for i in rest.incidents] == ['INCIDENT']


# ------------------------------------------------------------ 구역
def _tasks(w):
    for i, kind in enumerate(('SERVE', 'COLLECT', 'GUIDE', 'SERVE', 'COLLECT',
                              'SERVE')):
        w.core.submit_task(kind, table_id=i + 1,
                           menu='FRIED' if kind == 'SERVE' else '')


def _watch(w, sec):
    """구역 안에 새로 들어간 로봇과 허가를 센다."""
    c, start = w.core, len(w.granted)
    zone = set(c.inc.zone)
    locked = set(c.inc.items)

    def inside():
        return {b.id for b in w.bots.values() if b.id not in locked and any(
            math.dist((b.x, b.y), c.graph.nodes[n]) < 0.03 for n in zone)}
    was, new = inside(), 0
    end = w.t + sec
    while w.t < end:
        w.step()
        now = inside()
        new += len(now - was)
        was = now
    return new + sum(n in zone for _, _, n in w.granted[start:]), was


@pytest.mark.parametrize('node', NODES)
def test_incident_at_every_node(world, node):
    """모든 노드: 새 진입 0, 종료 뒤 임무가 모두 끝난다."""
    others = [h for h in ('H1', 'H2', 'H3') if h != node]
    w = world((node, *others[:2]))
    _tasks(w)
    w.core.command('INCIDENT', 'pinky1')
    assert w.core.inc.zone == {node}
    new, _ = _watch(w, 90.0)
    assert new == 0
    assert not any(t.state == 'SUSPENDED' and t.robot_id != 'pinky1'
                   for t in w.core.tasks.values())
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]
    w.until(w.quiet, 900.0)


@pytest.mark.parametrize('node', NODES)
def test_already_granted_robot_turns_back(world, node):
    """구역으로 허가받아 가던 로봇도 세우고, 종료 뒤 임무를 마친다.

    평소에는 사고 로봇이 그 노드를 잡고 있어 생기지 않는다. 로봇이 손에
    밀리거나 들려 다른 노드에 놓인 경우를 흉내 낸다.
    """
    homes = [h for h in ('H1', 'H2', 'H3') if h != node]
    w = world((homes[0], homes[1]) if len(homes) == 2 else ('H1', 'H2'))
    c, r = w.core, w.core.robots['pinky1']
    c._start_move(r, node, 'NORMAL') if node in ('N1', 'N2', 'D1_STOP') \
        else c.command('MOVE_TO_VERTEX', 'pinky1', node)
    w.until(lambda: r.heading == node)
    w.run(0.5)
    bot = w.bots['pinky2']
    bot.x, bot.y = c.graph.nodes[node]
    w.report(bot)
    c.command('INCIDENT', 'pinky2')
    assert c.inc.zone == {node}
    new, inside = _watch(w, 40.0)
    assert new == 0 and not inside
    assert not r.route
    bot.x, bot.y = c.graph.nodes[homes[1]]
    w.run(0.3)
    c.command('INCIDENT_END', 'pinky2', END)
    w.until(lambda: not r.route and not r.zone_wait and not r.task, 200.0)


def test_between_two_nodes_blocks_both(world):
    """두 노드 사이의 사고는 양 끝을 막는다."""
    w = world(('A3', 'H2', 'H3'))
    w.core.command('MOVE_TO_VERTEX', 'pinky1', 'A4')
    w.until(lambda: w.core.robots['pinky1'].heading == 'A4')
    w.run(1.2)
    w.core.command('INCIDENT', 'pinky1')
    assert w.core.inc.zone == {'A3', 'A4'}


def test_detour_round_the_zone(world):
    """돌아갈 길이 있으면 구역을 피해 임무를 마친다."""
    w = world(('A3', 'H1', 'H3'))
    w.core.command('INCIDENT', 'pinky1')
    t = w.give('pinky2', 'COLLECT', 2)
    w.until(lambda: t.state == 'DONE')
    assert not any(n == 'A3' for _, _, n in w.granted)


def test_other_side_of_the_same_table(world):
    """테이블 한쪽이 막히면 다른 쪽 자리로 간다."""
    w = world(('A2', 'H2', 'H3'))
    w.core.command('INCIDENT', 'pinky1')
    t = w.give('pinky2', 'COLLECT', 3)
    w.until(lambda: t.state == 'DONE')
    assert any(n == 'B2' for _, _, n in w.granted)


def test_waits_with_alarm_when_cut_off(world):
    """길이 없으면 보류하지 않고 알람을 띄우고, 풀리면 스스로 간다."""
    w = world(('H2', 'D1_IN', 'H3'))
    t = w.give('pinky1')
    w.run(1.0)
    w.core.command('INCIDENT', 'pinky2')
    w.run(60.0)
    r = w.core.robots['pinky1']
    assert w.core.snapshot()['incident']['waiting'] == {'pinky1': 'D1_STOP'}
    assert r.node == 'N1' and t.state == 'IN_PROGRESS'
    assert 'INCIDENT_ZONE_WAIT' in r.fault_since
    assert w.count('ALERT', 'pinky1') == 1
    w.core.command('INCIDENT_END', 'pinky2', END)
    w.until(lambda: t.state == 'DONE')


def test_homeless_robot_waits_off_the_counter(world):
    """홈 앞이 막히면 조리대를 비우고 기다렸다가, 풀리면 홈으로 간다."""
    w = world(('A3', 'H2', 'B5'))
    r, o = w.core.robots['pinky1'], w.core.robots['pinky3']
    o.rest_home = True
    t = w.give('pinky1', 'COLLECT', 2)
    w.core.command('INCIDENT', 'pinky3')
    w.until(lambda: t.state == 'DONE')
    w.run(40.0)
    assert r.zone_wait and r.zone_wait[0] == 'H1' and not r.home_failed
    assert r.node not in w.core.cq.inner and not r.route
    w.core.command('INCIDENT_END', 'pinky3', END)
    w.until(lambda: r.node == 'H1' and o.node == 'H3' and w.quiet(), 200.0)


def test_unreachable_task_stays_in_queue(world):
    """갈 수 없는 임무는 로봇에 주지 않고 대기열에 둔다."""
    w = world(('D1_IN', 'H2', 'H3'))
    w.core.command('INCIDENT', 'pinky1')
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    w.run(30.0)
    assert w.core.tasks[tid].state == 'PENDING'
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'D1_IN')
    assert not ok and '사고 구역' in msg


# ------------------------------------------------------------ 재출발 음성
def _stopped(world, **core):
    w = world(restart_voice_sec=2.0, **core)
    t = w.give('pinky1', 'COLLECT')
    w.run(5.0)
    w.core.command('ESTOP', 'pinky1')
    w.run(1.0)
    return w, t, _pos(w, 'pinky1')


def test_resume_waits_for_the_voice(world):
    """재생 시작 알림이 올 때까지 움직이지 않는다."""
    w, t, at = _stopped(world)
    ok, msg = w.core.command('RESUME', 'pinky1')
    assert ok and '안내' in msg
    w.run(1.5)
    assert _pos(w, 'pinky1') == at and w.core.estopped() == ['pinky1']
    w.core.on_restart_voice()
    w.run(1.0)
    assert t.state == 'IN_PROGRESS' and _pos(w, 'pinky1') != at


def test_resume_goes_after_two_seconds_without_voice(world):
    """재생을 확인하지 못하면 2초 뒤 출발하고 기록한다."""
    w, _, at = _stopped(world)
    t0 = w.t
    w.core.command('RESUME', 'pinky1')
    w.until(lambda: not w.core.estopped())
    assert 1.8 <= w.t - t0 <= 2.2
    assert any(e['event'] == 'RESTART_VOICE' and e['result'] == 'TIMEOUT'
               for e in w.events)
    w.run(1.0)
    assert _pos(w, 'pinky1') != at


@pytest.mark.parametrize('cmd, target', [
    ('ESTOP', 'pinky1'), ('ESTOP', 'ALL'), ('PAUSE', 'pinky1'),
    ('INCIDENT', 'pinky1')])
def test_stop_during_the_voice_cancels_the_start(world, cmd, target):
    """음성을 기다리는 사이 세우면 출발하지 않는다."""
    w, _, at = _stopped(world)
    w.core.command('RESUME', 'pinky1')
    assert w.core.command(cmd, target)[0]
    w.core.on_restart_voice()
    w.run(10.0)
    assert _pos(w, 'pinky1') == at
    if target == 'ALL':
        w.core.command('RESUME', 'ALL')
        w.run(5.0)
        assert _pos(w, 'pinky1') != at


def test_resume_all_and_incident_end_use_the_voice(world):
    """전체 재개와 사고 종료도 음성 뒤에 출발한다."""
    w, _, at = _stopped(world)
    w.core.command('INCIDENT', 'pinky1')
    w.core.command('INCIDENT_END', 'pinky1', END)
    w.run(1.5)
    assert _pos(w, 'pinky1') == at
    w.run(2.0)
    assert _pos(w, 'pinky1') != at
    w.core.command('ESTOP', 'ALL')
    at = _pos(w, 'pinky1')
    w.core.command('RESUME', 'ALL')
    w.run(1.5)
    assert _pos(w, 'pinky1') == at
    w.until(w.quiet)


def test_idle_robot_resumes_without_voice(world):
    """풀어도 움직이지 않는 로봇은 음성 없이 바로 푼다."""
    w = world(restart_voice_sec=2.0)
    w.core.command('ESTOP', 'pinky1')
    w.core.command('RESUME', 'pinky1')
    assert not w.core.estopped() and not w.count('RESTART_VOICE')


def test_short_disconnect_has_no_voice(world):
    """짧은 끊김 뒤에는 음성 없이 스스로 이어 간다."""
    w = world(restart_voice_sec=2.0)
    t = w.give('pinky1', 'COLLECT')
    w.run(4.0)
    w.cut.add('pinky1')
    w.run(STATUS_TIMEOUT_SEC + 1.0)
    w.cut.clear()
    w.until(lambda: t.state == 'DONE')
    assert not w.count('RESTART_VOICE')


def test_voice_event_is_not_dropped_as_repeat():
    """재출발 안내는 5초 안에 이어져도 낸다(로봇 화면은 그대로)."""
    v = VoiceEvents()
    row = {'event': 'RESTART_VOICE', 'robot_id': 'pinky1', 'result': 'WAIT'}
    for now in (0.0, 1.0):
        out = json.loads(v.from_log(row, now))
        assert out == {'event': 'restart_move', 'robot_id': '', 'speak': True}
    assert v.from_log(dict(row, result='TIMEOUT'), 2.0) is None


# ------------------------------------------------------------ 자동 감지
# [수정 2026-12-17] 작업 지시 82(T-140)
HIT = 'COLLISION:17000:8.3:92:3.1'
CHECK = 'COLLISION_CHECK:17001:6.0:-3:-'


def _report(w, rid, text, sec):
    """로봇이 SEC 초 동안 충돌 상태를 보낸다(몸은 제자리)."""
    r, end = w.core.robots[rid], w.t + sec
    w.cut.add(rid)
    while w.t < end - 1e-9:
        w.step()
        r.last_status = w.t
        _status_once(w, rid, text)


def _status_once(w, rid, text):
    """충돌 상태 보고 하나."""
    b = w.bots[rid]
    w.cut.discard(rid)
    w.core.on_robot_status(rid, b.x, b.y, 0.0, 90.0, False, text,
                           'EMERGENCY_STOP')
    w.cut.add(rid)


def _row(w, rid='pinky1'):
    return next(i for i in w.core.snapshot()['incident']['items']
                if i['robot'] == rid)


def test_collision_becomes_an_incident_once(world):
    """라이다까지 맞은 충돌은 바로 사고. 같은 번호는 한 번만 센다."""
    w = world()
    t = w.give('pinky1')
    w.run(6.0)
    _report(w, 'pinky1', HIT, 3.0)
    assert w.core.estopped() == ['pinky1']
    assert (t.state, t.reason) == ('SUSPENDED', 'INCIDENT')
    row = _row(w)
    assert (row['source'], row['check']) == ('AUTO', False)
    assert row['detail'] == '충격 8.3 m/s², 왼쪽, 물체 3.1 cm'
    assert w.count('INCIDENT') == 1
    assert not w.core.command('RESUME', 'pinky1')[0]
    assert not w.core.command('INCIDENT_CLEAR', 'pinky1')[0]


def test_old_number_right_after_the_end_is_ignored(world):
    """끝낸 직후의 늦은 보고는 무시하고, 계속 오면 다시 잠근다."""
    w = world()
    _report(w, 'pinky1', HIT, 1.0)
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]
    _report(w, 'pinky1', HIT, 1.0)
    assert w.core.estopped() == []
    _report(w, 'pinky1', HIT, 2.0)
    assert w.core.estopped() == ['pinky1']
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]
    _report(w, 'pinky1', 'COLLISION:17999:5.5:v:0.0', 0.3)
    assert _row(w)['detail'].startswith('충격 5.5 m/s², 위아래')


# [수정 2026-12-17] 작업 지시 85 후속: 로봇이 보낸 이유가 화면 문구로
@pytest.mark.parametrize(('text', 'check', 'detail'), [
    ('COLLISION:18001:24.9:90:-:tip', False,
     '넘어짐(왼쪽), 충격 24.9 m/s²'),
    ('COLLISION_CHECK:18002:12.6:0:1.8:still', True,
     '충격 12.6 m/s², 앞, 물체 1.8 cm, 회전이 거의 없음'),
    ('COLLISION_CHECK:18003:13.2:180:-:wall', True,
     '충격 13.2 m/s², 뒤, 가까운 것은 지도 벽뿐'),
    ('COLLISION_CHECK:18004:15.6:-90:-:still+none', True,
     '충격 15.6 m/s², 오른쪽, 회전이 거의 없음, 라이다에 물체 없음'),
    ('COLLISION:18005:11.4:0:2.0:turn', False,
     '충격 11.4 m/s², 앞, 물체 2.0 cm, 스스로 돌던 중이라 회전은 근거 아님'),
    ('COLLISION_CHECK:18006:12.0:0:-:new', True, '충격 12.0 m/s², 앞'),
    (CHECK, True, '충격 6.0 m/s², 앞, 라이다에 물체 없음'),
    (HIT, False, '충격 8.3 m/s², 왼쪽, 물체 3.1 cm')])
def test_reason_reaches_the_screen(world, text, check, detail):
    """이유 칸대로 문구가 나오고, 이유가 없는 예전 로봇은 전과 같다."""
    w = world()
    _report(w, 'pinky1', text, 0.3)
    row = _row(w)
    assert (row['check'], row['detail']) == (check, detail)


def test_check_is_locked_until_the_admin_chooses(world):
    """확인 필요: 잠긴 채로 기다리고, 종료가 아니라 둘 중 하나를 고른다."""
    w = world()
    w.give('pinky1')
    w.run(6.0)
    _report(w, 'pinky1', CHECK, 1.0)
    assert _row(w)['check'] and w.count('COLLISION_CHECK') == 1
    assert '앞, 라이다에 물체 없음' in _row(w)['detail']
    for cmd, arg in (('RESUME', ''), ('GO_HOME', ''), ('INCIDENT_END', END)):
        ok, msg = w.core.command(cmd, 'pinky1', arg)
        assert not ok and '이상 없음' in msg
    ok, _ = w.core.command('INCIDENT', 'pinky1', 'admin')
    assert ok and not _row(w)['check']
    assert not w.core.command('INCIDENT_CLEAR', 'pinky1')[0]
    assert 'pinky1' in w.core.estopped()
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]


def test_no_damage_goes_on_with_the_food(world):
    """이상 없음이면 음식을 취소하지 않고 서빙을 마친다."""
    w = world()
    t = w.give('pinky1')
    w.until(lambda: t.carrying and w.core.robots['pinky1'].route)
    _report(w, 'pinky1', CHECK, 1.0)
    assert _row(w)['food']
    assert w.core.command('INCIDENT_CLEAR', 'pinky1')[0]
    assert w.core.snapshot()['incident']['items'] == []
    w.cut.clear()
    w.until(w.quiet)
    assert t.state == 'DONE' and w.count('INCIDENT_END') == 0


def test_collision_while_offline_is_registered_on_return(world):
    """끊긴 동안 부딪힌 로봇은 다시 이어지면 사고가 된다."""
    w = world()
    w.cut.add('pinky1')
    w.run(STATUS_TIMEOUT_SEC + 2.0)
    assert not w.core.robots['pinky1'].online
    _report(w, 'pinky1', HIT, 0.2)
    assert w.core.estopped() == ['pinky1'] and _row(w)['source'] == 'AUTO'


def test_button_first_keeps_the_button_and_adds_the_value(world):
    """버튼을 먼저 눌렀으면 시작 방법은 버튼이고 충격 값만 더한다."""
    w = world()
    w.core.command('INCIDENT', 'pinky1', '넘어짐')
    _report(w, 'pinky1', HIT, 1.0)
    row = _row(w)
    assert (row['source'], row['note']) == ('BUTTON', '넘어짐')
    assert '8.3' in row['detail'] and w.count('INCIDENT_HIT') == 1


def test_check_survives_a_restart(world, tmp_path):
    """관제를 다시 켜도 확인 필요 그대로. 예전 파일도 읽는다."""
    path = tmp_path / 'i.json'
    w = world(incident_file=str(path))
    _report(w, 'pinky1', CHECK, 0.2)
    w = world(incident_file=str(path))
    assert _row(w)['check'] and w.core.estopped() == ['pinky1']
    _report(w, 'pinky1', CHECK, 3.0)
    assert w.count('COLLISION_CHECK') == 0       # 이미 아는 번호
    d = json.loads(path.read_text())
    for k in ('hit', 'check'):
        del d['incidents'][0][k]
    path.write_text(json.dumps(d))
    w = world(incident_file=str(path))
    assert w.core.command('INCIDENT_END', 'pinky1', END)[0]
