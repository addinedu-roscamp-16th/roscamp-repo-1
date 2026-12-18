"""차례 기동과 출발 전 통신 안정 확인(가짜 값).

[수정 2026-12-18] 작업 지시 89: 신규.
  python3 -m pytest scripts/tests/test_fleet_bringup.py
"""
import pathlib
import sys
import threading
import types

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import fleet_run as fr  # noqa: E402

ROBOTS = ['pinky1', 'pinky2', 'pinky3']
B = dict(fr.BRINGUP, stable_sec=30.0, stable_gap=0.5, stable_limit=180.0)


def _look(now, **bad):
    """모두 정상인 세 대 값. bad 로 로봇 하나의 값을 바꿈."""
    out = {r: dict(last=now - 0.1, offline=0, ok=True, ok_t=now - 0.1,
                   ok_false=0) for r in ROBOTS}
    for rid, change in bad.items():
        out[rid].update(change)
    return out


def _run(check, start, end, step=0.1, bad=None):
    """start~end 를 0.1초씩 돌리며 bad(t) 가 준 값을 넣는다."""
    t = start
    while t <= end + 1e-9:
        check.step(t, _look(t, **(bad(t) if bad else {})))
        t += step
    return t


def test_passes_after_stable_sec():
    """30초 이어서 정상이면 통과, 그 전에는 아님."""
    c = fr.Steady(ROBOTS, B, 0.0)
    _run(c, 0.0, 29.8)
    assert not c.passed(29.8)
    _run(c, 29.9, 30.1)
    assert c.passed(30.1) and c.resets == 0


@pytest.mark.parametrize(('change', 'word'), [
    (dict(last=None), '상태 보고 -초'),
    (dict(ok=False), 'drive_ok false'),
    (dict(ok_t=None), 'drive_ok -초 안 옴'),
])
def test_bad_value_restarts(change, word):
    """상태 보고 끊김·drive_ok false·안 옴이면 다시 센다."""
    c = fr.Steady(ROBOTS, B, 0.0)
    _run(c, 0.0, 20.0)
    why = c.step(20.1, _look(20.1, pinky2=change))
    assert 'pinky2' in why and word in why
    assert c.held(40.0) == pytest.approx(19.9)
    assert not c.passed(40.0) and c.passed(50.1)


def test_status_gap_over_limit_restarts():
    """상태 보고가 0.5초 넘게 안 오면 다시 센다(0.4초는 괜찮음)."""
    c = fr.Steady(ROBOTS, B, 0.0)
    assert not c.step(10.0, _look(10.0, pinky1=dict(last=9.6)))
    why = c.step(10.1, _look(10.1, pinky1=dict(last=9.5)))
    assert 'pinky1 상태 보고 0.6초 끊김' in why


def test_offline_and_short_false_counted():
    """ROBOT_OFFLINE 수가 늘거나, 사이에 false 가 왔다 가도 다시 센다."""
    c = fr.Steady(ROBOTS, B, 0.0)
    c.step(1.0, _look(1.0))
    assert 'ROBOT_OFFLINE' in c.step(1.1, _look(1.1, pinky3=dict(offline=1)))
    assert not c.step(1.2, _look(1.2, pinky3=dict(offline=1)))
    why = c.step(1.3, _look(1.3, pinky3=dict(offline=1, ok_false=1)))
    assert 'pinky3 drive_ok false' in why


def test_one_outage_counts_once():
    """1.5초 이어진 끊김은 다시 셈 한 번으로 센다."""
    c = fr.Steady(ROBOTS, B, 0.0)
    _run(c, 0.0, 10.0)
    _run(c, 10.1, 11.6, bad=lambda t: dict(pinky1=dict(last=10.0)))
    _run(c, 11.7, 20.0)
    assert c.resets == 1


def test_expires_when_never_stable():
    """계속 끊기면 상한(180초)에 끝나고 마지막 이유가 남는다."""
    c = fr.Steady(ROBOTS, B, 0.0)
    _run(c, 0.0, 180.0, step=0.5,
         bad=lambda t: dict(pinky2=dict(ok=False)) if int(t) % 20 == 0
         else {})
    assert c.expired(180.0) and not c.passed(180.0)
    assert 'pinky2' in c.why and c.resets > 0


def test_online_wait_grows_with_stagger():
    """차례 기동이면 연결 대기 240초에 (대수-1) x 한 대 상한을 더한다."""
    assert fr.online_wait(dict(B, stagger=False), 3) == 240.0
    assert fr.online_wait(dict(B, stagger=True, stagger_wait=60.0), 3) == 360.0
    assert fr.online_wait(dict(B, stagger=True), 1) == 240.0


def test_launch_words_follow_config():
    """설정 bringup: 이 런치 인자로 간다(없으면 기본: 켬, 60초)."""
    words = fr.real_launch(dict(map_id='m'), ROBOTS, 'r.yaml', 'run')
    assert 'bringup_stagger:=true' in words
    assert 'bringup_wait_sec:=60' in words
    words = fr.real_launch(dict(map_id='m', bringup=dict(stagger=False)),
                           ROBOTS, 'r.yaml', 'run')
    assert 'bringup_stagger:=false' in words


class _Side:
    """켜면 기록하고, 잠시 뒤 구독자가 하나 생기는 도킹 프로그램 대역."""

    def __init__(self, rid, log, subs, fail=False):
        self.rid, self.log, self.subs, self.fail = rid, log, subs, fail

    def start(self, name):
        self.log.append((self.rid, name, dict(self.subs)))
        if not self.fail:
            threading.Timer(0.05, self.subs.__setitem__,
                            (f'/{self.rid}/dock/cmd', 1)).start()


def _session(sides, subs):
    s = fr.Session.__new__(fr.Session)
    s.sides, s.proc = sides, None
    s.interrupted = threading.Event()
    s.watch = types.SimpleNamespace(
        count_subscribers=lambda topic: subs.get(topic, 0))
    return s


def test_docks_start_one_by_one():
    """도킹 프로그램은 앞 로봇의 듣는 쪽이 하나가 된 뒤에 다음을 켠다."""
    log, subs = [], {}
    sides = {r: _Side(r, log, subs) for r in ROBOTS}
    _session(sides, subs)._start_docks()
    assert [x[0] for x in log] == ROBOTS
    assert log[1][2] == {'/pinky1/dock/cmd': 1}
    assert log[2][2] == {'/pinky1/dock/cmd': 1, '/pinky2/dock/cmd': 1}


def test_dock_that_never_listens_stops(monkeypatch):
    """듣는 쪽이 생기지 않으면 그 로봇 이름으로 멈추고 다음은 켜지 않는다."""
    monkeypatch.setattr(fr.rs, 'wait_until',
                        lambda ok, timeout: ok() or False)
    log, subs = [], {}
    sides = {r: _Side(r, log, subs, fail=r == 'pinky2') for r in ROBOTS}
    subs['/pinky1/dock/cmd'] = 1
    with pytest.raises(RuntimeError, match='pinky2'):
        _session(sides, subs)._start_docks()
    assert [x[0] for x in log] == ['pinky1', 'pinky2']
