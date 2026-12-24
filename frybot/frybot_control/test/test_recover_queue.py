"""[신규 2026-12-23] 마스터 주문 큐와 조리 팔 대기 자세 복귀(ARM_RECOVER)가 겹칠 때.

관제 코어와 실제 마스터를 이은 test_cook_line.Chain 을 쓴다(겹쳐 움직이면 chain fixture 가 끝에서 실패).
기대값은 decisions.md 4·7 과 CONTRACT 5·6·9~11.
"""
import threading
import time

import pytest

from frybot_control.fleet_core import COOK_ARM_BASE_DEG
from test_cook_cell import _core
from test_cook_line import A, B, chain, plan, stuck  # noqa: F401

OK = {A: ('OK', ''), B: ('OK', '')}


def base(c):
    for a, deg in COOK_ARM_BASE_DEG.items():
        c.core.on_arm_joints(a, list(deg))


def book(core):
    return ([(j.task.id, j.pc, j.busy, j.arm, j.deadline, tuple(j.slots)) for j in core.cook_jobs],
            dict(core.res_owner), dict(core.slots))


def failed(chain, **k):  # noqa: F811
    """볶음밥이 붓기 전에 실패하고 튀김이 큐에 멈춰 있는 상태."""
    c = chain(fail=['turner_toss'])
    c.arms.plans = stuck()
    for name, v in k.items():
        setattr(c.core, name, v)
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'turner_toss')
    f = c.add('FRIED')
    c.run(c.now() + 200, lambda: c.core.tasks[r].state == 'SUSPENDED')
    assert c.core.tasks[r].state == 'SUSPENDED' and c.m._order.paused
    return c, r, f


@pytest.mark.parametrize('cancel', [False, True])
def test_recover_then_fry_goes_on(chain, cancel):  # noqa: F811
    """볶음밥 실패(→ 취소) → 복귀 → 튀김 이어 하기."""
    c, r, f = failed(chain)
    if cancel:
        assert c.core.command('CANCEL_TASK', r)[0]
        c.run(c.now() + 5)
        assert [j.task.id for j in c.core.cook_jobs] == [f]
    assert c.recover() == OK
    assert c.arms.log == [(A, 'turner'), (B, 'wok'), (A, 'plate'), (A, 'base'), (B, 'base')]
    c.finish()
    assert c.states() == {r: 'CANCELED' if cancel else 'SUSPENDED', f: 'DONE'}
    if not cancel:
        c.fail.clear()
        base(c)
        ok, msg = c.core.command('RETRY_TASK', r)
        assert ok, msg
        c.finish()
        assert c.states()[r] == 'DONE'
    assert not c.m._busy and c.m._order.idle()


@pytest.mark.parametrize('menu, at', [('FRIED_RICE', 'prep'), ('FRIED', 'fry')])
@pytest.mark.parametrize('target', [A, B, 'ALL'])
def test_running_cook_rejects_recover_and_books_same(chain, menu, at, target):  # noqa: F811
    """약속 9: 조리 중이면 안 쓰는 팔도 거절. 관제 장부 그대로, 조리 결과는 정상 반영."""
    c = chain()
    t = c.add(menu)
    c.until_phase(t, at)
    c.run(c.now() + 2)
    before = book(c.core)
    got = c.recover(target)
    assert got[A if target == 'ALL' else target] == ('FAIL', 'REJECTED')
    assert book(c.core) == before and not c.arms.log
    c.finish()
    assert c.states() == {t: 'DONE'}
    assert c.recover() == OK


@pytest.mark.parametrize('where', ['after_rice', 'between_arms'])
def test_queued_fry_never_overlaps_all_recover(chain, where):  # noqa: F811
    """약속 11: 볶음밥 종료 직후, A 성공과 B 사이에 큐의 튀김이 복귀와 겹치지 않음."""
    c = chain()
    c.arms.plans = {A: plan(['base']), B: plan(['base'], rest=True)}
    c.arms.sec = {'base': 8.0}         # 두 팔 합쳐 30초(약속 5) 안
    gate, real = threading.Event(), c.m._wait_turn
    c.m._wait_turn = lambda gh: (gate.wait(5), real(gh))[1]      # 튀김이 차례를 보기 전의 틈을 늘림
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'turner_toss')
    f = c.add('FRIED')
    c.run(c.now() + 400, lambda: c.core.tasks[r].state == 'DONE')
    assert c.core.command('ARM_RECOVER', 'ALL')[0]
    if where == 'after_rice':
        gate.set()
    else:       # A 가 끝난 순간 튀김이 시작하고 그 뒤에 B 요청이 감
        real_start = c.core._recover_start

        def start(arm, note=''):
            if arm == B:
                gate.set()
                end = time.monotonic() + .03        # 튀김이 (잘못) 시작할 틈을 줌
                while not c.names('fry') and time.monotonic() < end:
                    time.sleep(.001)
            real_start(arm, note)
        c.core._recover_start = start
    c.run(c.now() + 200, lambda: not c.core._recovering() and not c.core.recover_queue)
    assert {a: v['state'] for a, v in c.core.arm_recover.items()} == {A: 'OK', B: 'OK'}
    c.finish()
    assert c.states() == {r: 'DONE', f: 'DONE'} and c.arms.log == [(A, 'base'), (B, 'base')]


@pytest.mark.parametrize('first', ['ALL', A])
def test_leftover_ok_is_not_used_for_a_later_cook(chain, first):  # noqa: F811
    """약속 9·11: 뒤따라 온 팔에 한 번만 OK. 복귀가 다 끝난 뒤 새 조리 중에 누른 복귀는 거절."""
    c = chain()
    assert c.recover(first)[A] == ('OK', '')
    f = c.add('FRIED')
    c.until_phase(f, 'fry')
    c.run(c.now() + 2)
    for arm in (A, B):
        assert c.recover(arm)[arm] == ('FAIL', 'REJECTED')
    c.finish()
    assert c.states() == {f: 'DONE'}


@pytest.mark.parametrize('press', ['while', 'after'])
def test_long_recovery_answers_recovering_then_ok(chain, press):  # noqa: F811
    """약속 5: 30초를 넘으면 'RECOVERING', 복귀는 이어짐. 다시 누르면 OK, 튀김은 그 뒤 이어 감."""
    c, r, f = failed(chain)
    c.arms.sec = {'turner': 45.0}
    got = c.recover()
    assert got[A][0] == 'FAIL' and got[A][1].startswith('RECOVERING') and got[B][0] == 'SKIPPED'
    assert c.arms.now or c.m._recovery
    if press == 'after':
        c.run(c.now() + 200, lambda: c.m._recovery is None)
        # 약속 5-보충: 복귀가 끝나 큐의 튀김이 이미 시작됐으면 거절이 맞음(움직이는 중에 OK 를 주지 않음)
        again = c.recover()
        assert again == OK or (again[A] == ('FAIL', 'REJECTED') and c.names('fry')), again
    else:
        assert c.recover() == OK
    c.finish()
    assert c.states()[f] == 'DONE' and len([x for x in c.arms.log if x == (A, 'turner')]) == 1


def test_control_time_limit_in_paused_queue(chain):  # noqa: F811
    """멈춘 큐에서 관제 시간 제한: 튀김은 보류, 마스터 큐에서 빠짐. 시작한 적 없으니 취소하면 칸을 돌려줌."""
    c, r, f = failed(chain)
    c.run(c.now() + 1000, lambda: c.core.tasks[f].state == 'SUSPENDED')
    assert c.core.tasks[f].reason == 'ARM_TIMEOUT'
    c.run(c.now() + 5)
    assert not c.m._order.waiting() and not c.names('fry')
    assert c.recover() == OK
    c.core.command('CANCEL_TASK', f)
    c.core.command('CANCEL_TASK', r)
    c.run(c.now() + 5)
    assert not c.core.cook_jobs and set(c.core.res_owner.values()) == {None}
    assert c.core.slots['WOK_PICKUP'] == 0
    assert c.core.slots['FRY_PICKUP'] == 0


def test_control_time_limit_while_fry_is_moving_keeps_slot(chain):  # noqa: F811
    """이미 움직인 튀김이 시간 제한으로 보류·취소되면 접시가 있을 수 있어 칸을 그대로 둠(사람이 치움)."""
    c = chain()
    f = c.add('FRIED')
    c.until_phase(f, 'fry')
    c.core.cook_jobs[0].deadline = c.now()
    c.run(c.now() + 10)
    assert (c.core.tasks[f].state, c.core.tasks[f].reason) == ('SUSPENDED', 'ARM_TIMEOUT')
    c.core.command('CANCEL_TASK', f)
    c.run(c.now() + 5)
    assert c.core.slots['FRY_PICKUP'] == 1 and not c.core.cook_jobs


def test_time_limited_order_can_be_retried(chain):  # noqa: F811
    c, r, f = failed(chain)
    c.run(c.now() + 1000, lambda: c.core.tasks[f].state == 'SUSPENDED')
    assert c.recover() == OK
    c.core.command('CANCEL_TASK', r)
    c.run(c.now() + 5)
    base(c)
    ok, msg = c.core.command('RETRY_TASK', f)
    assert ok, msg
    c.finish()
    assert c.states()[f] == 'DONE' and c.core.slots['FRY_PICKUP'] == 1     # 접시 하나, 두 번 세지 않음


@pytest.mark.parametrize('when', ['paused', 'recovering'])
def test_estop_all(chain, when):  # noqa: F811
    """전체 정지: 스스로 움직이지 않고 복귀 거절. 재개 뒤 복귀 → 재시도로 튀김이 됨."""
    c, r, f = failed(chain)
    c.arms.sec = {'turner': 10.0}
    if when == 'recovering':
        assert c.core.command('ARM_RECOVER', 'ALL')[0]
        c.run(c.now() + 50, lambda: bool(c.arms.log))
    c.core.command('ESTOP', 'ALL', 'test')
    c.run(c.now() + 10)
    n = len(c.arms.log)
    assert '전체 정지' in c.recover() and not c.arms.now and not c.m._busy
    assert c.states() == {r: 'SUSPENDED', f: 'SUSPENDED'} and c.m._order.paused
    c.core.command('RESUME', 'ALL')
    c.run(c.now() + 30)
    assert len(c.arms.log) == n and not c.names('fry')
    assert c.recover() == OK
    assert c.core.command('CANCEL_TASK', r)[0]
    c.run(c.now() + 3)
    base(c)
    ok, msg = c.core.command('RETRY_TASK', f)
    assert ok, msg
    c.finish()
    assert c.states()[f] == 'DONE'


@pytest.mark.parametrize('by', ['cancel', 'beat'])
def test_estop_waiting_fry_gives_slot_back(chain, by):  # noqa: F811
    """멈춘 큐의 튀김이 전체 정지로 끝난 뒤 취소되면 칸을 돌려줌. beat: 정지 목록이 취소보다 먼저 닿은 경우."""
    c, r, f = failed(chain)
    if by == 'beat':
        cancel, c.io.cancel_arm = c.io.cancel_arm, lambda *a, **k: None
    c.core.command('ESTOP', 'ALL', 'test')
    c.run(c.now() + 5)
    if by == 'beat':
        c.io.cancel_arm = cancel
    c.core.command('RESUME', 'ALL')
    c.core.command('CANCEL_TASK', f)
    c.run(c.now() + 15)
    assert c.core.slots['FRY_PICKUP'] == 0


def test_cancel_retry_and_new_order_during_recover(chain):  # noqa: F811
    """복귀 중 재시도는 거절, 취소는 받음. 새 조리는 복귀 뒤 시작."""
    c, r, f = failed(chain)
    c.arms.sec = {'turner': 15.0}
    assert c.core.command('ARM_RECOVER', 'ALL')[0]
    ok, msg = c.core.command('RETRY_TASK', r)
    assert not ok and '복귀 중' in msg
    assert c.core.command('CANCEL_TASK', r)[0] and c.core.command('CANCEL_TASK', f)[0]
    n = c.add('FRIED')
    c.run(c.now() + 10)
    assert c.core._recovering() and not c.names('fry')
    c.finish()
    assert c.states() == {r: 'CANCELED', f: 'CANCELED', n: 'DONE'}
    assert c.core.slots['WOK_PICKUP'] == 0


def test_seasoned_still_rejected():
    """줄 서지 않는 조리(양념)가 팔을 쥐면 전처럼 거절."""
    core, io = _core()
    core.submit_task('COOK', menu='SEASONED', table_id=1)
    core.tick(1.0)
    assert io.jobs and io.jobs[-1][0] == A
    for target in (A, B, 'ALL'):
        assert not core.command('ARM_RECOVER', target)[0]


def test_empty_ops_does_not_raise():
    core, _ = _core()
    core.submit_task('COOK', menu='FRIED', table_id=1)
    core.cook_jobs[0].ops = []
    core.command('ARM_RECOVER', 'ALL')
