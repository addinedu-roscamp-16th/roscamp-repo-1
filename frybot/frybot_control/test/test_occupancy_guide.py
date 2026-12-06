"""자리 점유 기반 안내(occupancy_guide) 시험.

[수정 2026-12-05] 작업 지시 28 10.3 신규. 접수 배정이 자리 점유 카메라의 테이블
착석 인원(TABLE_OCCUPANCY)을 보는지, 배정 뒤 다른 사람이 앉으면 다른
테이블로 바꾸는지(관제 SET_GUIDE_TABLE → RETABLED), 바꿀 수 없으면 알람을
내는지, 스위치를 끄면 예전과 같은지 본다. 마지막 두 시험은 관제 코어 +
모의 로봇 세 대(OfflineWorld, 가상 매장)로 끝까지 돌린다.
"""
import pytest

from frybot_control.fleet_core import FleetCore
from frybot_control.restaurant import Restaurant
from frybot_control.restaurant import RestaurantIO

VALID, HOLD = 5.0, 3.0


class _IO(RestaurantIO):
    """임무 요청·관제 명령·기록을 모으는 RestaurantIO 대역."""

    def __init__(self) -> None:
        self.tasks, self.cmds, self.logs = [], [], []

    def submit_task(self, cb, **kw):
        """임무 요청을 모으고 G 번호를 준다."""
        self.tasks.append(kw)
        cb(f'G{len(self.tasks):04d}')

    def fleet_command(self, cmd, target, arg=''):
        """관제 명령을 모은다."""
        self.cmds.append((cmd, target, str(arg)))

    def log(self, event, **f):
        """기록을 모은다."""
        self.logs.append((event, f))

    def persist(self, table, row):
        """저장은 버린다."""

    def events(self, name: str) -> list[dict]:
        """이름이 name 인 기록의 열 값 목록."""
        return [f for e, f in self.logs if e == name]


def _rest(guide: bool = True, unknown_ok: bool = True):
    """테이블 1(4인석), 2(2인석), 3(2인석)인 매장(지금 시각 100)."""
    io = _IO()
    r = Restaurant(io, tables={1: {'seats': 4}, 2: {'seats': 2},
                               3: {'seats': 2}},
                   occupancy_valid_sec=VALID, occupancy_guide=guide,
                   occupancy_unknown_ok=unknown_ok, occupancy_hold_sec=HOLD)
    r.now = 100.0
    return r, io


def _see(r: Restaurant, **occ: int) -> None:
    """지금 시각에 테이블별 착석 인원을 받는다(예: T1=0, T2=1)."""
    for k, n in occ.items():
        tid = int(k[1:])
        r.on_table_occupancy(tid, r.tables[tid]['seats'], n)


def _ev(state: str, vid: int, table: int, task: str = 'G0001') -> dict:
    """GUIDE TaskEvent dict."""
    return dict(task_id=task, task_type='GUIDE', state=state,
                robot_id='pinky1', visit_id=vid, order_id=0, item_id=0,
                table_id=table)


def _wait(r: Restaurant, sec: float, **occ: int) -> None:
    """sec 초 동안 1초마다 같은 관측을 받고 tick 한다."""
    for _ in range(int(sec)):
        r.now += 1.0
        _see(r, **occ)
        r.tick(r.now)


# ---- 접수 배정
def test_switch_off_keeps_old_assignment():
    """꺼져 있으면 사람 있음 관측이 있어도 예전처럼 작은 테이블·번호 순."""
    r, io = _rest(guide=False)
    _see(r, T1=0, T2=2, T3=0)
    ok, _, tid, _ = r.check_in(2)
    assert ok and tid == 2
    assert io.events('CHECKIN')[0]['reason'] == 'party=2'
    r.tick(200.0)                                # 재확인·알람 없음
    assert not io.cmds and not r.incidents


def test_occupied_table_is_skipped():
    """사람 있는 테이블(T2)은 빼고 다음 후보(T3)."""
    r, io = _rest()
    _see(r, T1=0, T2=1, T3=0)
    ok, _, tid, _ = r.check_in(2)
    assert ok and tid == 3
    assert 'occupancy=empty' in io.events('CHECKIN')[0]['reason']


def test_empty_is_preferred_over_unknown():
    """관측 없는 작은 테이블(T2·T3)보다 비어 있음이 확인된 T1 이 먼저."""
    r, io = _rest()
    _see(r, T1=0)
    ok, _, tid, _ = r.check_in(2)
    assert ok and tid == 1


def test_unknown_used_only_without_empty_and_logged():
    """확인된 빈 테이블이 없으면 모름 테이블, 기록에 occupancy=unknown."""
    r, io = _rest()
    _see(r, T1=3)
    ok, _, tid, _ = r.check_in(2)
    assert ok and tid == 2
    assert 'occupancy=unknown' in io.events('CHECKIN')[0]['reason']


def test_unknown_not_used_when_disabled():
    """occupancy_unknown_ok=False 면 모름도 빼고 거절(사유 occupied)."""
    r, io = _rest(unknown_ok=False)
    _see(r, T1=3)
    ok, _, tid, msg = r.check_in(2)
    assert not ok and tid == 0 and '사람이 없는' in msg
    assert io.events('CHECKIN_REJECT')[0]['reason'] == 'party=2 occupied'


def test_stale_observation_counts_as_unknown():
    """유효 시간이 지난 '없음'은 모름. 확인된 빈 테이블 T1 이 우선."""
    r, io = _rest()
    _see(r, T2=0, T3=0)
    r.now += VALID + 1
    _see(r, T1=0)
    ok, _, tid, _ = r.check_in(2)
    assert ok and tid == 1
    assert r.snapshot()['tables'][1]['occ_state'] == 'unknown'


def test_reject_reasons_are_separated():
    """모두 사람 있음 → occupied, 맞는 테이블 없음 → no_table."""
    r, io = _rest()
    _see(r, T1=1, T2=1, T3=1)
    assert not r.check_in(2)[0]
    assert not r.check_in(5)[0]
    reasons = [f['reason'] for f in io.events('CHECKIN_REJECT')]
    assert reasons == ['party=2 occupied', 'party=5 no_table']


# ---- 배정 뒤 재확인
def _assigned(r: Restaurant) -> tuple[int, int]:
    """세 테이블 모두 비어 있을 때 2명을 접수(T2)."""
    _see(r, T1=0, T2=0, T3=0)
    ok, vid, tid, _ = r.check_in(2)
    assert ok and tid == 2
    return vid, tid


def test_retable_before_guest_met():
    """ASSIGNED 동안 T2 에 hold 넘게 사람 → T3 로 요청, RETABLED 로 확정."""
    r, io = _rest()
    vid, _ = _assigned(r)
    _wait(r, HOLD - 1, T1=0, T2=1, T3=0)
    assert not io.cmds                           # hold 전에는 바꾸지 않음
    _wait(r, 2, T1=0, T2=1, T3=0)
    assert io.cmds == [('SET_GUIDE_TABLE', 'G0001', '3')]
    assert r.tables[3]['state'] == 'ASSIGNED' and r.tables[3]['visit'] == vid
    assert io.events('GUIDE_RETABLE')[0]['result'] == 'REQUESTED'
    _wait(r, 2, T1=0, T2=1, T3=0)
    assert len(io.cmds) == 1                     # 확인 대기 중에는 다시 안 보냄
    r.on_task_event(_ev('RETABLED', vid, 3))
    assert r.visits[vid]['table'] == 3
    assert r.tables[2]['state'] == 'AVAILABLE' and r.tables[2]['visit'] == 0
    r.on_task_event(_ev('AT_START', vid, 3))
    r.on_task_event(_ev('ARRIVED', vid, 3))
    # [수정 2026-12-05] 착석 확인(편집장 요청): 도착 뒤 관리자 착석 확인
    assert r.admin('SEAT_CONFIRM', '3')[0]
    assert r.tables[3]['state'] == 'IN_USE'
    assert r.tables[2]['intruder'] is False      # 다음 tick 에서 표시
    _wait(r, 1, T1=0, T2=1, T3=2)
    assert r.tables[2]['intruder'] is True       # 미배정 테이블의 사람


def test_no_candidate_raises_one_alarm():
    """다른 후보가 없으면 바꾸지 않고 GUIDE_TABLE_OCCUPIED 알람 한 번."""
    r, io = _rest()
    vid, _ = _assigned(r)
    _wait(r, HOLD + 3, T1=1, T2=1, T3=1)
    assert not io.cmds
    assert len(io.events('GUIDE_TABLE_OCCUPIED')) == 1
    assert [i['reason'] for i in r.incidents] == ['GUIDE_TABLE_OCCUPIED']
    r.on_task_event(_ev('AT_START', vid, 2))
    r.on_task_event(_ev('ARRIVED', vid, 2))
    assert r.incidents[0]['resolved'] == 'SEATED'


def test_guiding_only_alarms():
    """안내 중(GUIDING)이면 목적지를 바꾸지 않고 알람만."""
    r, io = _rest()
    vid, _ = _assigned(r)
    r.on_task_event(_ev('AT_START', vid, 2))
    _wait(r, HOLD + 2, T1=0, T2=1, T3=0)
    assert not io.cmds
    alarm = io.events('GUIDE_TABLE_OCCUPIED')
    assert len(alarm) == 1 and 'guiding' in alarm[0]['reason']


def test_retable_refused_falls_back_to_old_table():
    """바꾸기를 기다리는데 옛 테이블로 AT_START → 새 테이블을 놓고 알람."""
    r, io = _rest()
    vid, _ = _assigned(r)
    _wait(r, HOLD + 1, T1=0, T2=1, T3=0)
    assert r.tables[3]['state'] == 'ASSIGNED'
    r.on_task_event(_ev('AT_START', vid, 2))
    assert r.tables[3]['state'] == 'AVAILABLE'
    assert r.visits[vid]['table'] == 2 and r.visits[vid]['state'] == 'GUIDING'
    assert io.events('GUIDE_RETABLE')[-1]['result'] == 'FAIL'
    assert 'refused' in io.events('GUIDE_TABLE_OCCUPIED')[0]['reason']


def test_cancel_during_retable_frees_both_tables():
    """바꾸기를 기다리는 중 안내 취소 → 두 테이블 모두 AVAILABLE."""
    r, io = _rest()
    vid, _ = _assigned(r)
    _wait(r, HOLD + 1, T1=0, T2=1, T3=0)
    r.on_task_event(_ev('CANCELED', vid, 2))
    assert r.tables[2]['state'] == 'AVAILABLE'
    assert r.tables[3]['state'] == 'AVAILABLE'


def test_own_guest_after_arrival_is_normal():
    """ARRIVED 뒤 그 테이블에 사람(안내한 손님)은 정상: 알람·바꾸기 없음."""
    r, io = _rest()
    vid, _ = _assigned(r)
    r.on_task_event(_ev('AT_START', vid, 2))
    r.on_task_event(_ev('ARRIVED', vid, 2))
    _wait(r, HOLD + 3, T1=0, T2=2, T3=0)
    assert not io.cmds and not r.incidents
    assert not io.events('TABLE_OCCUPIED_UNASSIGNED')


# ---- 표시·알람
def test_unassigned_occupied_logged_once():
    """AVAILABLE 테이블에 hold 넘게 사람: 상태는 그대로, 기록 한 번."""
    r, io = _rest()
    _wait(r, HOLD + 4, T1=0, T2=1, T3=0)
    assert r.tables[2]['state'] == 'AVAILABLE'
    assert len(io.events('TABLE_OCCUPIED_UNASSIGNED')) == 1
    snap = {t['id']: t for t in r.snapshot()['tables']}
    assert snap[2]['intruder'] and snap[2]['occ_state'] == 'occupied'
    assert not snap[1]['intruder']


def test_occupancy_lost_alarm_and_restore():
    """3 × valid 넘게 관측이 없으면 OCCUPANCY_LOST 한 번, 다시 오면 해결."""
    r, io = _rest()
    _see(r, T1=0)
    r.tick(r.now + 3 * VALID - 0.5)
    assert not io.events('OCCUPANCY_LOST')
    r.tick(r.now + 1.0)
    r.tick(r.now + 5.0)
    assert len(io.events('OCCUPANCY_LOST')) == 1
    assert r.snapshot()['occupancy_cfg']['lost'] is True
    _see(r, T1=0)
    assert r.incidents[0]['resolved'] == 'RESTORED'
    assert io.events('OCCUPANCY_RESTORED')


# [수정 2026-12-05] 작업 지시 28 10.6 삭제: 의자 QR 엇갈림 기록 시험
# (_qr_cross_check 를 지움)


# ---- 관제 SET_GUIDE_TABLE
class _FleetIO:
    """임무 이벤트·기록을 모으는 FleetIO 대역."""

    def __init__(self) -> None:
        self.events, self.logs = [], []

    def task_event(self, ev):
        """임무 이벤트를 모은다."""
        self.events.append(ev)

    def log(self, event, **f):
        """기록을 모은다."""
        self.logs.append(dict(f, event=event))

    def __getattr__(self, name):
        return lambda *a, **k: None


def test_fleet_set_guide_table(monkeypatch: pytest.MonkeyPatch):
    """AT_START 전에는 목적 단계만 바꾸고 RETABLED, 뒤에는 거절."""
    monkeypatch.delenv('FRYBOT_MAP_ID', raising=False)
    io = _FleetIO()
    core = FleetCore(io, robot_ids=['pinky1', 'pinky2', 'pinky3'],
                     pv_base=0)
    tid = core.submit_task('GUIDE', visit_id=1, table_id=2)
    ok, msg = core.command('SET_GUIDE_TABLE', tid, '5')
    assert ok, msg
    t = core.tasks[tid]
    assert t.table_id == 5 and t.phases[2] == ('move', 'T5:guide', 'GUIDE')
    ev = [e for e in io.events if e['state'] == 'RETABLED']
    assert ev and ev[0]['table_id'] == 5 and ev[0]['reason'] == 'T2->T5'
    assert not core.command('SET_GUIDE_TABLE', tid, 'x')[0]
    assert not core.command('SET_GUIDE_TABLE', tid, '99')[0]
    t.pi = 2                                     # 손님을 만난 뒤
    ok, msg = core.command('SET_GUIDE_TABLE', tid, '1')
    assert not ok and 'AT_START' in msg and t.table_id == 5
    serve = core.submit_task('SERVE', visit_id=1, order_id=1, item_id=1,
                             table_id=2, menu='FRIED')
    assert not core.command('SET_GUIDE_TABLE', serve, '1')[0]


# ---- 세 대 모의 끝까지
ARRIVALS = [(2.0, 'arrive', (2.0, 2, [('FRIED', 1)], 5, 30))] * 3


def _world(monkeypatch: pytest.MonkeyPatch, guide: bool = True):
    """가상 매장, 로봇 세 대, 2명 손님 세 팀이 2초에 도착."""
    from frybot_control.offline_bench import OfflineWorld
    monkeypatch.delenv('FRYBOT_MAP_ID', raising=False)
    w = OfflineWorld('min_cost_eta_rh', 'sipp', [], robots=3)
    w.rest.occupancy_guide = guide
    w.rest.occupancy_hold_sec = HOLD
    w.todo = list(ARRIVALS)
    return w


def _run(w, until: float, extra: dict) -> None:
    """until 초까지 돌리며 1초마다 테이블 관측(착석 손님 + extra)을 넣는다."""
    next_obs = 0.0
    while w.t < until:
        w.step()
        if w.t >= next_obs:
            next_obs = w.t + 1.0
            seated = {v['table'] for v in w.rest.visits.values()
                      if v['state'] == 'SEATED'}
            w.rest.now = w.t
            for tid, t in w.rest.tables.items():
                n = (2 if tid in seated else 0) + extra.get(tid, 0)
                w.rest.on_table_occupancy(tid, t['seats'], n)


def test_three_robots_guide_retables_and_arrives(
        monkeypatch: pytest.MonkeyPatch):
    """세 대: 마지막 팀(로봇이 입구에 늦게 닿음) 테이블에 사람 → 바꿔서 착석."""
    w = _world(monkeypatch)
    _run(w, 4.0, {})
    assert len(w.rest.visits) == 3
    v3 = w.rest.visits[3]
    first = v3['table']
    assert v3['state'] == 'ASSIGNED'
    _run(w, 400.0, {first: 1})
    assert v3['table'] != first and v3['seated'] > 0
    seated = [w.rest.visits[v]['table'] for v in (1, 2, 3)]
    assert all(w.rest.visits[v]['seated'] > 0 for v in (1, 2, 3))
    assert first not in seated and len(set(seated)) == 3
    fleet = [e for e in w.events if e.get('event') == 'GUIDE_RETABLE']
    # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 매장의 REQUESTED 기록이 관제
    # 명령 앞으로 옮겨져 관제의 OK 가 그 뒤에 옴
    res = [e['result'] for e in fleet]
    assert 'OK' in res and res.index('REQUESTED') < res.index('OK')
    assert w.rest.tables[first]['state'] == 'AVAILABLE'
    assert w.rest.tables[first]['intruder'] is True
    assert w.stats['deliver'] and len(w.stats['seat']) == 3


def test_three_robots_switch_off_same_as_before(
        monkeypatch: pytest.MonkeyPatch):
    """세 대, 꺼짐: 사람 있는 테이블로도 예전처럼 배정·안내."""
    w = _world(monkeypatch, guide=False)
    _run(w, 4.0, {})
    tables = [w.rest.visits[v]['table'] for v in (1, 2, 3)]
    _run(w, 400.0, {tables[2]: 1})
    assert [w.rest.visits[v]['table'] for v in (1, 2, 3)] == tables
    assert all(w.rest.visits[v]['seated'] > 0 for v in (1, 2, 3))
    assert not [e for e in w.events if e.get('event') == 'GUIDE_RETABLE']
