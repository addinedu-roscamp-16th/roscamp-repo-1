"""단계별 안내 표와 되풀이 억제(작업 지시 59·63)."""
import json
import threading
import types

import pytest

from frybot_control import voice_events
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel


def _read(data: str) -> tuple:
    d = json.loads(data)
    return d['event'], d['robot_id'], d['speak']


@pytest.mark.parametrize('task,state,robot,event,speak', [
    ('GUIDE', 'ASSIGNED', 'pinky2', 'welcome', False),
    ('GUIDE', 'AT_START', 'pinky2', 'guide_follow', True),
    ('GUIDE', 'ARRIVED', 'pinky2', 'guide_arrive', True),
    ('GUIDE', 'DONE', 'pinky2', 'go_home', True),
    ('COOK', 'COOKING', '', 'cooking_start', True),
    ('COOK', 'READY', '', 'cooking_done', True),
    ('SERVE', 'SERVING', 'pinky1', 'serve_start', True),
    ('SERVE', 'DELIVERED', 'pinky1', 'serve_arrive', True),
    ('SERVE', 'DONE', 'pinky1', 'go_home', True),
    ('COLLECT', 'COLLECTED', 'pinky3', 'return_done', True),
    ('COLLECT', 'DONE', 'pinky3', 'go_home', True),
    ('SERVE', 'SUSPENDED', 'pinky1', 'error_stop', True),
    ('COOK', 'SUSPENDED', '', 'error_stop', True),
    ('MOVE', 'SUSPENDED', 'pinky1', 'error_stop', True),
    ('SERVE', 'RESUMED', 'pinky1', 'idle', False),
    ('SERVE', 'CANCELED', 'pinky1', 'idle', False),
])
def test_task_event_table(task, state, robot, event, speak):
    """표의 이벤트마다 안내 이름과 로봇 이름이 나온다."""
    out = voice_events.VoiceEvents().from_task(task, state, robot, 0.0)
    assert _read(out) == (event, robot, speak)


@pytest.mark.parametrize('task,state,robot', [
    ('MOVE', 'DONE', 'pinky1'), ('SERVE', 'ARRIVED', 'pinky1'),
    ('SERVE', 'LOADED', 'pinky1'), ('COLLECT', 'RETURNED', 'pinky1'),
    ('COOK', 'RESUMED', ''), ('COOK', 'CANCELED', '')])
def test_events_without_announcement(task, state, robot):
    """표에 없는 이벤트와 로봇 없는 표정 전용 안내는 내지 않는다."""
    v = voice_events.VoiceEvents()
    assert v.from_task(task, state, robot, 0.0) is None


def test_repeat_is_suppressed_per_robot():
    """같은 로봇의 같은 안내만 5초 안에서 막고, 사이에 다른 안내면 냄."""
    v = voice_events.VoiceEvents()
    assert v.from_task('GUIDE', 'AT_START', 'pinky1', 10.0)
    assert v.from_task('GUIDE', 'AT_START', 'pinky1', 14.9) is None
    assert v.from_task('GUIDE', 'AT_START', 'pinky2', 14.9)
    assert v.from_task('GUIDE', 'AT_START', 'pinky1', 15.0)
    assert v.from_task('SERVE', 'SUSPENDED', 'pinky1', 15.1)
    assert v.from_task('SERVE', 'RESUMED', 'pinky1', 15.2)
    assert v.from_task('SERVE', 'SUSPENDED', 'pinky1', 15.3)


def test_low_battery_return_log():
    """배터리 낮음 복귀 기록만 안내하고 보통 복귀는 안내하지 않는다."""
    v = voice_events.VoiceEvents()
    row = dict(event='RETURN_HOME', robot_id='pinky1',
               reason='low_battery=22.0% raw=22.0%')
    assert _read(v.from_log(row, 0.0)) == ('battery_low', 'pinky1', True)
    assert v.from_log(dict(row, reason='released=canceled'), 9.0) is None
    assert v.from_log(dict(event='ROUTE', robot_id='pinky1'), 9.0) is None


# [수정 2026-12-16] 작업 지시 63: 안내 재개의 문구와, fleet_core 가 실제로 내는
# 이벤트 순서에서 임무를 놓은 로봇에 문구가 남지 않는지
def _guide_world():
    """안내 하나가 손님을 만나(AT_START) 테이블로 가는 모의 관제."""
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0, scheduler='min_cost_eta_rh',
                  planner='sipp')
    for rid, node in (('pinky1', 'H1'), ('pinky2', 'H2'), ('pinky3', 'H3')):
        w.place(rid, node)
    voice, said = voice_events.VoiceEvents(), []

    def add(data):
        if data is not None:
            said.append(_read(data)[:2])
    io, task_event, log = w.core.io, w.core.io.task_event, w.core.io.log

    def on_task(ev):
        add(voice.from_task(ev['task_type'], ev['state'], ev['robot_id'],
                            w.t))
        return task_event(ev)

    def on_log(event, **row):
        add(voice.from_log(dict(row, event=event), w.t))
        return log(event, **row)
    io.task_event, io.log = on_task, on_log
    return w, said


def _until(w, done, limit=300.0):
    end = w.t + limit
    while not done():
        assert w.t < end, '시간 초과'
        w.step()


def _start_guide(w, said, event):
    """안내를 넣고 event 가 나올 때까지 돌린 뒤 맡은 로봇을 준다."""
    tid = w.core.submit_task('GUIDE', table_id=1)
    _until(w, lambda: any(e == event for e, _ in said))
    return tid, w.core.tasks[tid].robot_id


@pytest.mark.usefixtures('v06b_map_env')
def test_guide_resume_after_start_shows_text_again():
    """손님을 만난 뒤 멈췄다 재개하면 guide_resume, 도착까지 이어진다."""
    w, said = _guide_world()
    tid, rid = _start_guide(w, said, 'guide_follow')
    w.core.command('PAUSE', rid, 'x')
    w.core.command('RESUME', rid)
    _until(w, lambda: w.core.tasks[tid].state == 'DONE')
    assert [e for e, r in said if r == rid] == [
        'welcome', 'guide_follow', 'error_stop', 'guide_resume',
        'guide_arrive', 'go_home']


@pytest.mark.usefixtures('v06b_map_env')
def test_guide_resume_before_start_is_idle():
    """손님을 만나기 전에 멈췄다 재개하면 예전처럼 idle."""
    w, said = _guide_world()
    _, rid = _start_guide(w, said, 'welcome')
    w.core.command('PAUSE', rid, 'x')
    w.core.command('RESUME', rid)
    assert [e for e, _ in said] == ['welcome', 'error_stop', 'idle']


@pytest.mark.usefixtures('v06b_map_env')
@pytest.mark.parametrize('command', ['REASSIGN', 'CANCEL_TASK'])
def test_released_robot_does_not_keep_text(command):
    """안내를 놓은 로봇의 마지막 안내는 문구를 끄는 것이다."""
    w, said = _guide_world()
    tid, rid = _start_guide(w, said, 'guide_follow')
    for _ in range(50):
        w.step()
    w.core.on_route_result(rid, w.core.robots[rid].plan_version, False,
                           'NO_PROGRESS', 0)
    assert said[-1] == ('error_stop', rid)
    assert w.core.command(command, tid)[0]
    assert [e for e, r in said if r == rid] == [
        'welcome', 'guide_follow', 'error_stop', 'idle']


def test_guide_text_state_does_not_leak_to_next_task():
    """안내를 놓은 로봇의 다음 임무 재개에는 문구를 띄우지 않는다."""
    v = voice_events.VoiceEvents()

    def ev(task, state):
        out = v.from_task(task, state, 'pinky1', 0.0)
        return out and _read(out)[0]
    ev('GUIDE', 'AT_START')
    ev('GUIDE', 'SUSPENDED')
    assert ev('SERVE', 'RESUMED') == 'idle'
    ev('GUIDE', 'ASSIGNED')
    assert ev('GUIDE', 'RESUMED') == 'idle'


def _central(accepted=True, replayed=False):
    """central_control 콜백만 부르기 위한 대역."""
    node_mod = pytest.importorskip('frybot_control.central_control_node')
    sent = []
    rest = types.SimpleNamespace(
        now=0.0, order_requests={(1, 'k')} if replayed else set(),
        check_in=lambda n: (accepted, 1, 2, ''),
        place_order=lambda *a, **k: (accepted, 5, ''))
    n = types.SimpleNamespace(
        lock=threading.RLock(), rest=rest, order_session='s',
        pub_voice=types.SimpleNamespace(
            publish=lambda m: sent.append(_read(m.data))))
    n._say = types.MethodType(node_mod.CentralControl._say, n)
    return node_mod.CentralControl, n, sent


@pytest.mark.parametrize('accepted', [True, False])
def test_check_in_says_welcome_only_when_accepted(accepted):
    """접수를 받은 때만 매장 공통 환영 안내."""
    cls, n, sent = _central(accepted)
    cls._check_in(n, types.SimpleNamespace(party_size=2),
                  types.SimpleNamespace())
    assert sent == ([('welcome', '', True)] if accepted else [])


@pytest.mark.parametrize('replayed', [True, False])
def test_order_says_received_once(replayed):
    """새 주문만 안내하고 같은 요청의 재응답은 안내하지 않는다."""
    cls, n, sent = _central(replayed=replayed)
    cls._place_order(n, types.SimpleNamespace(
        session='s', request_key='k', visit_id=1, table_id=2,
        menu_codes=['FRIED'], quantities=[1]), types.SimpleNamespace())
    assert sent == ([] if replayed else [('order_received', '', True)])


def test_voice_off_publishes_nothing():
    """voice:=false(발행자 없음)면 아무 일도 하지 않는다."""
    cls, n, sent = _central()
    n.pub_voice = None
    cls._check_in(n, types.SimpleNamespace(party_size=2),
                  types.SimpleNamespace())
    assert sent == []
