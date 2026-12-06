"""서 있는 로봇의 heading 잔여로 경로가 허가 없는 노드에서 시작하는 문제.

[수정 2026-12-05] 작업 지시 37 신규(T-101): 허가 직후·출발 전에 비상
정지·일시 중단되거나 재시도 이유(REJECTED 등)로 실패한 로봇은 heading 이
허가한 노드로 남아, 다음 경로가 그 노드에서 시작했다(로봇은 경로 첫
노드까지 허가 없이 감). 경로 없이 서 있고 보고 위치가 서 있는 노드에서
off_node_dist 안이면 다음 경로는 서 있는 노드에서 시작해야 한다. 구간
중간(6 cm 밖)이거나 위치 보고가 오래된 로봇은 예전처럼 heading 을 쓴다.
"""
import pytest
import test_heading_failed_start as hf


@pytest.fixture(autouse=True)
def _v07(monkeypatch: pytest.MonkeyPatch) -> None:
    """시험 동안 FRYBOT_MAP_ID 를 test_map_v07 로 둔다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', hf.V07)


def _granted(w, rid: str = 'pinky1', out: float = 0.0):
    """rid 에 첫 허가가 나고 출발 노드에서 out(m) 나간 때까지 돌린다."""
    r = w.core.robots[rid]
    bot = w.bots[rid]
    for _ in range(400):
        w.step()
        if r.heading and r.heading != r.node:
            nx, ny = w.core.graph.nodes[r.node]
            if ((bot.x - nx) ** 2 + (bot.y - ny) ** 2) ** 0.5 >= out:
                return r
    raise AssertionError('no grant')


def _serve_on_pinky1(w):
    """pinky2·3 을 일시 중단하고 pinky1 에 SERVE 를 준다."""
    w.core.command('PAUSE', 'pinky2', 'keep out')
    w.core.command('PAUSE', 'pinky3', 'keep out')
    return w.core.submit_task('SERVE', table_id=1, menu='FRIED')


def _first_route_after(w, rid: str, n0: int) -> list:
    """w.sent[n0:] 중 rid 의 첫 경로 노드 목록."""
    routes = [nodes for r, _, nodes in w.sent[n0:] if r == rid]
    assert routes, 'no route'
    return routes[0]


@pytest.mark.parametrize('stop', ['ESTOP', 'PAUSE'])
def test_stop_cancel_resume_new_task_starts_on_its_node(stop):
    """허가 직후 정지 → 취소 → 재개 → 새 임무: 서 있는 노드에서 시작."""
    w = hf._world()
    tid = _serve_on_pinky1(w)
    r = _granted(w)
    w.core.command(stop, 'pinky1', 'test')
    hf._run(w, 2.0)
    w.core.command('CANCEL_TASK', tid)
    hf._run(w, 2.0)
    w.core.command('RESUME', 'pinky1')
    hf._run(w, 3.0)
    n0 = len(w.sent)
    w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    hf._run(w, 3.0)
    first = _first_route_after(w, 'pinky1', n0)
    assert first[0] == 'H1', first
    assert r.id == 'pinky1'


@pytest.mark.parametrize('reason', ['REJECTED', 'FMS_RESTART',
                                    'DOCK_NO_ENTRY', 'E_STOP'])
def test_retry_after_failed_start_starts_on_its_node(reason):
    """출발 전 재시도 이유 실패: 재시도 경로는 서 있는 노드(H1)에서."""
    w = hf._world()
    w.fail_reason = reason
    _serve_on_pinky1(w)
    hf._run(w, 5.0)
    assert w.hits and w.hits[0][2] == 'B5'
    pv = w.hits[0][1]
    nxt = hf._routes_after(w, 'pinky1', pv)
    assert nxt and nxt[0][0] == 'H1', nxt


def test_estop_resume_same_task_starts_on_its_node():
    """허가 직후 ESTOP → RESUME(임무 그대로): 서 있는 노드에서 다시 시작."""
    w = hf._world()
    tid = _serve_on_pinky1(w)
    r = _granted(w)
    pv = r.plan_version
    w.core.command('ESTOP', 'pinky1', 'test')
    hf._run(w, 2.0)
    w.core.command('RESUME', 'pinky1')
    hf._run(w, 3.0)
    nxt = hf._routes_after(w, 'pinky1', pv)
    assert nxt and nxt[0][0] == 'H1', nxt
    hf._run(w, 250.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_mid_segment_estop_resume_keeps_heading():
    """구간 중간(8 cm)에서 ESTOP → RESUME: 예전처럼 앞 노드에서 시작."""
    w = hf._world()
    _serve_on_pinky1(w)
    r = _granted(w, out=0.08)
    head, pv = r.heading, r.plan_version
    w.core.command('ESTOP', 'pinky1', 'test')
    hf._run(w, 2.0)
    w.core.command('RESUME', 'pinky1')
    hf._run(w, 3.0)
    nxt = hf._routes_after(w, 'pinky1', pv)
    assert nxt and nxt[0][0] == head, nxt


@pytest.mark.parametrize('stale', ['localizing', 'old_status'])
def test_stale_position_keeps_heading(stale):
    """위치를 믿을 수 없는 로봇(LOCALIZING·오래된 보고)은 판정하지 않음."""
    w = hf._world()
    _serve_on_pinky1(w)
    r = _granted(w)
    w.core.command('ESTOP', 'pinky1', 'test')
    hf._run(w, 2.0)
    if stale == 'localizing':
        r.localizing = 'LOCALIZING'
    else:
        r.last_status = w.core.now - 5.0
    assert not w.core._settle_on_node(r)
    assert r.heading == 'B5'
