"""배터리 낮음 해제 기준(T-67)과 5 % 위험 알람(T-66).

[수정 2026-11-27] 신규. 25 % 하한의 해제 기준(battery_resume 30 %)과
critical_battery(5 %) 알람(임무·주행은 그대로). 모의 함대(test_map_v06)에서
FleetCore.on_robot_status 를 감싸 로봇별 배터리를 넣는다.
"""
import os

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06'

from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402


def _world(p1: float = 100.0, **kw) -> tuple[MockFleet, dict]:
    """pinky1 은 H1(배터리 p1), pinky2 는 H2 에 세운 모의 관제와 배터리 표.

    pinky2 는 비상 정지로 묶어 배정 대상에서 뺀다.
    """
    os.environ['FRYBOT_MAP_ID'] = 'test_map_v06'
    w = MockFleet(['pinky1', 'pinky2'], TimeModel('ideal', 0.08), dt=0.1,
                  pv_base=0, scheduler='min_cost_eta_rh', planner='sipp')
    # [수정 2026-12-11] 작업 지시 47 B(T-108): 판단값 창을 끄고 보고값
    # 그대로(이 시험은 낮음 상태 기계를 봄, 창은 test_battery_window)
    w.core.battery_window = 0
    for k, v in kw.items():
        setattr(w.core, k, v)
    batt = {'pinky1': p1, 'pinky2': 100.0}
    orig = w.core.on_robot_status

    def status(rid, x, y, yaw, battery, charging, state, error=''):
        orig(rid, x, y, yaw, batt[rid], charging, state, error)
    w.core.on_robot_status = status
    w.place('pinky1', 'H1')
    w.place('pinky2', 'H2')
    for _ in range(5):
        w.step()
    ok, msg = w.core.command('ESTOP', 'pinky2', 'test')
    assert ok, msg
    return w, batt


def _run(w: MockFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


def _serve(w: MockFleet):
    """서빙 임무를 넣고 Task 를 돌려준다."""
    w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    return w.core.tasks[sorted(w.core.tasks)[-1]]


def _move_task(w: MockFleet):
    """pinky1 을 B1 으로 보내는 이동 임무."""
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'B1')
    assert ok, msg
    return w.core.robots['pinky1'].task


def test_low_state_holds_until_resume():
    """24 -> 27 로 올라도 미배정·이동 거절 유지, 31 에서 풀려 배정."""
    w, batt = _world(24.0)
    t = _serve(w)
    _run(w, 3.0)
    batt['pinky1'] = 27.0
    _run(w, 5.0)
    assert t.robot_id in ('', None) and t.state == 'PENDING'
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'B2')
    assert not ok
    assert '배터리 27%' in msg and '30% 이상에서 해제' in msg
    assert 'GO_HOME 은 가능' in msg
    rej = [e for e in w.events if e.get('event') == 'MOVE_REJECT']
    assert rej and '30% 이상에서 해제' in rej[-1].get('reason', '')
    batt['pinky1'] = 31.0
    _run(w, 3.0)
    assert t.robot_id == 'pinky1'


def test_reject_text_below_threshold():
    """24 % 거절 문구: '배터리 24% < 25% (30% 이상에서 해제)'."""
    w, _ = _world(24.0)
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'B2')
    assert not ok and '배터리 24% < 25% (30% 이상에서 해제)' in msg


def test_starting_at_27_is_not_low():
    """처음부터 27 % 인 로봇은 낮음 상태가 아니라 정상 배정."""
    w, _ = _world(27.0)
    t = _serve(w)
    _run(w, 3.0)
    assert t.robot_id == 'pinky1'
    assert not w.core.robots['pinky1'].batt_low


def test_resume_below_min_is_old_behaviour():
    """battery_resume < min_battery 면 예전처럼 25 % 이상에서 바로 풀림."""
    w, batt = _world(24.0, battery_resume=10.0)
    t = _serve(w)
    _run(w, 3.0)
    assert t.state == 'PENDING'
    batt['pinky1'] = 26.0
    _run(w, 3.0)
    assert t.robot_id == 'pinky1'
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'B2')
    assert not ok


def _alerts(w: MockFleet) -> list:
    """CRITICAL_BATTERY 알람 이력(ALERT ... ADMIN_NOTIFIED)."""
    return [e for e in w.events if e.get('event') == 'ALERT'
            and 'CRITICAL_BATTERY' in e.get('reason', '')]


def _steps(w: MockFleet, n: int) -> None:
    """n 걸음(0.1 s 씩)."""
    for _ in range(n):
        w.step()


def test_critical_alarm_once_on_falling_edge():
    """6 -> 4 에서 알람 1회(화면용 fault_since 에도 남음)."""
    w, batt = _world(6.0)
    _run(w, 2.0)
    assert not _alerts(w)
    batt['pinky1'] = 4.0
    _steps(w, 3)
    al = _alerts(w)
    assert len(al) == 1 and al[0].get('result') == 'ADMIN_NOTIFIED'
    assert al[0].get('robot_id') == 'pinky1'
    assert 'CRITICAL_BATTERY' in w.core.robots['pinky1'].fault_since


def test_critical_alarm_not_repeated_while_bouncing():
    """4 <-> 6 를 오르내려도 이력은 1회."""
    w, batt = _world(6.0)
    for _ in range(5):
        batt['pinky1'] = 4.0
        _steps(w, 3)
        batt['pinky1'] = 6.0
        _steps(w, 3)
    assert len(_alerts(w)) == 1


def test_critical_alarm_again_after_charging_to_resume():
    """31 % 까지 충전된 뒤 다시 4 % 면 다시 1회(합 2회)."""
    w, batt = _world(6.0)
    batt['pinky1'] = 4.0
    _steps(w, 3)
    batt['pinky1'] = 29.0
    _steps(w, 3)
    batt['pinky1'] = 4.0
    _steps(w, 3)
    assert len(_alerts(w)) == 1
    batt['pinky1'] = 31.0
    _steps(w, 3)
    batt['pinky1'] = 4.0
    _steps(w, 3)
    assert len(_alerts(w)) == 2


def test_task_continues_at_4_percent():
    """임무 중 4 % 여도 임무는 계속(보류 없음, 알람만)."""
    w, batt = _world()
    t = _move_task(w)
    _run(w, 4.0)
    batt['pinky1'] = 4.0
    _run(w, 60.0)
    assert t.state == 'DONE'
    assert len(_alerts(w)) == 1
    assert not [e for e in w.events if e.get('event') == 'TASK_SUSPEND']


def test_critical_alarm_off_when_zero():
    """critical_battery 0 이면 알람 없음."""
    w, batt = _world(6.0, critical_battery=0.0)
    batt['pinky1'] = 4.0
    _run(w, 2.0)
    assert not _alerts(w)
    assert 'CRITICAL_BATTERY' not in w.core.robots['pinky1'].fault_since
