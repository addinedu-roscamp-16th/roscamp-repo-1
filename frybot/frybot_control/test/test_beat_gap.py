"""생존 신호 발행 간격 경고와 계산 시간 요약(작업 지시 71, T-134).

[수정 2026-12-17] 신규. 시각만 바꿔 _watch_beat·_tick 을 직접 부른다.
"""
import collections
import types

import pytest

from frybot_control import task_manager_node as tmn


@pytest.fixture(name='tm')
def _tm(monkeypatch):
    """ROS 없이 만든 TaskManager 와 손으로 넘기는 시계."""
    n = tmn.TaskManager.__new__(tmn.TaskManager)
    n.clock, n.warns = 0.0, []
    monkeypatch.setattr(tmn.time, 'monotonic', lambda: n.clock)
    log = types.SimpleNamespace(warning=n.warns.append)
    n.get_logger = lambda: log
    n._tick_secs = collections.deque(maxlen=18000)
    n._tick_top, n._beat_t, n._beat_gap = 0.0, None, 0.0
    n._late_n, n._late_log = 0, float('-inf')
    n.took = 0.01

    def tick(_now):
        n.clock += n.took

    # [수정 2026-12-17] 작업 지시 78(T-139): _tick 이 정지 목록도 봄
    n.core = types.SimpleNamespace(tick=tick, estopped=lambda: [])
    return n


def _beat(n, gap):
    """tick 한 번 뒤, 앞 발행에서 gap 초 지나 생존 신호를 낸다."""
    t = n.clock
    n._tick()
    n.clock = max(n.clock, t + gap)
    n._watch_beat()


def test_normal_interval_is_silent(tm):
    """0.2초 간격이면 경고하지 않는다."""
    for _ in range(50):
        _beat(tm, 0.2)
    assert tm.warns == [] and tm._late_n == 0


def test_slow_tick_warns_with_its_time(tm):
    """0.5초를 넘으면 걸린 시간과 함께 경고하고, 5초에 한 번만 낸다."""
    _beat(tm, 0.2)
    tm.took = 0.7
    for _ in range(4):
        _beat(tm, 0.7)
    assert tm._late_n == 4 and len(tm.warns) == 1
    assert '0.70초' in tm.warns[0]
    for _ in range(6):
        _beat(tm, 0.7)
    assert len(tm.warns) == 2


def test_summary(tm):
    """종료 로그 한 줄에 최댓값과 늦은 횟수가 있다."""
    assert tm.load_summary() == 'tick 기록 없음'
    _beat(tm, 0.2)
    tm.took = 0.6
    _beat(tm, 0.6)
    text = tm.load_summary()
    assert '최댓값 600.0 ms' in text and '넘은 횟수 1' in text
