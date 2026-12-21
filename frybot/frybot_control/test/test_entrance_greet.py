"""입구에서 손님 쪽으로 돌고 인사하기와 옆 자리 잡기(작업 지시 93).

[수정 2026-12-21] 작업 지시 93(T-152): 신규.
"""
import math

import pytest

from frybot_control.layout import Graph
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

START = 4.5
SIDES = ('B4', 'C3')


@pytest.fixture(autouse=True)
def _v08(monkeypatch):
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')


class _World(MockFleet):
    """보낸 경로와 임무 상태의 시각을 남기는 모의."""

    def __init__(self, places, **args):
        ids = [f'pinky{i + 1}' for i in range(len(places))]
        super().__init__(ids, TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                         scheduler='min_cost_eta_rh', planner='ccbs',
                         guide_start_hold=START, **args)
        self.routes, self.states = [], []
        self.cut, self.stuck = set(), False
        status = self.core.on_robot_status
        self.core.on_robot_status = (
            lambda rid, *a, **k: None if rid in self.cut
            else status(rid, *a, **k))
        for rid, node in zip(ids, places, strict=True):
            self.place(rid, node)
        for _ in range(5):
            self.step()

    def _turn(self, bot):
        """stuck 이면 돌지 못하는 로봇."""
        if not self.stuck:
            super()._turn(bot)

    def send_route(self, rid, task_id, pv, mode, visit_id, steps):
        """보낸 경로를 남긴다."""
        self.routes.append((self.t, rid, mode, [s.node for s in steps]))
        super().send_route(rid, task_id, pv, mode, visit_id, steps)

    def task_event(self, ev):
        """임무 상태를 남긴다."""
        self.states.append((self.t, ev['task_id'], ev['state']))
        super().task_event(ev)

    def at(self, tid, state):
        """임무가 그 상태가 된 시각들."""
        return [t for t, i, s in self.states if (i, s) == (tid, state)]

    def turns(self):
        """입구 회전 경로를 보낸 시각들."""
        return [t for t, _, mode, nodes in self.routes
                if mode == 'GUIDE' and nodes == ['B5']]

    def logs(self, event, result):
        """기록 중 이벤트와 결과가 맞는 것."""
        return [e for e in self.events
                if (e['event'], e['result']) == (event, result)]

    def until(self, cond, limit=120.0):
        """cond() 가 참이 될 때까지 돌린다."""
        end = self.t + limit
        while not cond():
            assert self.t < end, '시간 초과'
            self.step()

    def run(self, sec):
        """sec 초 돌린다."""
        for _ in range(round(sec / self.dt)):
            self.step()

    def guide(self, table=1):
        """안내를 넣고 배정될 때까지 돌려 (임무, 로봇)을 준다."""
        tid = self.core.submit_task('GUIDE', table_id=table)
        self.until(lambda: self.core.tasks[tid].robot_id)
        task = self.core.tasks[tid]
        return task, self.core.robots[task.robot_id]

    def owned(self, rid):
        """그 로봇이 잡은 옆 자리."""
        return tuple(n for n in SIDES if self.core.locks.get(n) == rid)


def _to_turn(w):
    """안내를 넣고 도는 중이 될 때까지 돌린다."""
    task, r = w.guide()
    w.until(w.turns)
    w.run(0.3)
    assert w.bots[r.id].turning
    return task, r


def test_turns_then_greets_then_leaves():
    """H1 에서 오면 돈 뒤 AT_START, 정한 시간 뒤 출발. 떠나면 풀림."""
    w = _World(['H1'])
    task, r = w.guide()
    w.until(lambda: 'B5' in (r.heading, r.node))
    assert w.owned(r.id) == SIDES  # B5 허가와 함께
    w.until(lambda: w.at(task.id, 'AT_START'))
    t0, bot = w.at(task.id, 'AT_START')[0], w.bots[r.id]
    assert len(w.turns()) == 1 and w.turns()[0] < t0
    assert math.cos(bot.yaw + math.pi / 2) > 0.999
    w.until(lambda: w.routes[-1][3][-1] == 'B2')
    assert START <= w.routes[-1][0] - t0 + 1e-6 <= START + 0.3
    w.until(lambda: r.heading == 'B4')
    assert w.owned(r.id) == SIDES  # 떠나며 도는 동안도 잡고 있음
    w.until(lambda: r.node == 'B4')
    w.run(0.2)
    assert 'C3' not in w.owned(r.id) and not w.core.greet.held
    w.until(lambda: task.state == 'DONE')


@pytest.mark.parametrize('deg,turns', [
    (-101, 0), (-84, 0), (-114, 0), (-60, 1), (0, 1), (90, 1)])
def test_only_turns_when_off_by_more_than_the_limit(deg, turns):
    """이미 B5 에 있어도 각도로만 판단하고, 옆 자리는 똑같이 잡는다."""
    w = _World(['B5'])
    w.bots['pinky1'].yaw = math.radians(deg)
    w.run(0.3)
    task, r = w.guide()
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert len(w.turns()) == turns and w.owned(r.id) == SIDES


def test_waits_for_the_neighbour_then_enters():
    """C3 이 차 있으면 B5 허가를 미루고, 비면 함께 잡고 들어간다."""
    w = _World(['H1', 'C3'])
    w.core.robots['pinky2'].battery = 100.0
    w.core.command('PAUSE', 'pinky2')
    task, r = w.guide()
    w.run(6.0)
    assert r.node == 'H1' and not r.heading and not w.owned(r.id)
    assert w.core.command('RESUME', 'pinky2')[0]
    assert w.core.command('MOVE_TO_VERTEX', 'pinky2', 'A4')[0]
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert len(w.turns()) == 1 and w.logs('GREET_HOLD', 'OK')
    assert not w.logs('GREET_HOLD', 'SKIP')


def test_gives_up_after_the_limit_and_greets_without_turning():
    """옆 로봇이 서 있으면 10초 뒤 들어가 돌지 않고 바로 인사한다."""
    w = _World(['H1', 'C3'])
    w.core.command('PAUSE', 'pinky2')
    task, r = w.guide()
    t0 = w.t
    w.until(lambda: r.heading == 'B5')
    assert 9.5 <= w.t - t0 <= 12.0
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert not w.turns() and not w.owned(r.id)
    assert w.core.locks['C3'] == 'pinky2'
    assert w.logs('GREET_TURN', 'SKIP')


def test_parked_home_robot_does_not_block():
    """H1 에 주차한 로봇은 막는 조건이 아니다."""
    w = _World(['H1', 'H2'])
    w.core.command('PAUSE', 'pinky1')
    task, r = w.guide()
    assert r.id == 'pinky2'
    w.until(lambda: r.node == 'B5')
    assert w.owned(r.id) == SIDES  # 지나온 C3 도 놓지 않음
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert not w.logs('GREET_HOLD', 'WAIT')


def test_others_get_no_permission_until_it_leaves():
    """잡은 동안 다른 로봇은 C3 에 들어오지 못하고, 떠나면 들어온다."""
    w = _World(['H1', 'H2'])
    _, r = w.guide()
    w.until(lambda: r.heading == 'B5')
    other = w.core.robots['pinky2']
    assert w.core.command('MOVE_TO_VERTEX', other.id, 'A5')[0]
    w.until(lambda: r.node == 'B4' or 'C3' in (other.node, other.heading))
    assert r.node == 'B4'  # 안내가 떠난 것이 먼저
    w.until(lambda: other.node == 'A5')


def test_passing_robot_is_unchanged():
    """안내가 아닌 이동은 잡지도 돌지도 않는다."""
    w = _World(['H1', 'C3'])
    assert w.core.command('MOVE_TO_VERTEX', 'pinky1', 'B5')[0]
    r = w.core.robots['pinky1']
    w.until(lambda: r.node == 'B5' and r.task is None)
    assert not w.turns() and not w.logs('GREET_HOLD', 'OK')


@pytest.mark.parametrize('cmd', ['PAUSE', 'ESTOP', 'ALL'])
def test_stop_while_turning_releases_and_resumes(cmd):
    """도는 중 정지하면 회전을 취소하고 풀며, 재개하면 다시 돈다."""
    w = _World(['H1'])
    task, r = _to_turn(w)
    args = ('ESTOP', 'ALL') if cmd == 'ALL' else (cmd, r.id)
    assert w.core.command(*args, 'x')[0]
    yaw = w.bots[r.id].yaw
    w.run(0.2)
    # 취소를 받기 전 한 주기(0.1초)만 더 돎
    assert w.bots[r.id].route is None
    assert abs(w.bots[r.id].yaw - yaw) <= 0.081
    w.run(3.0)
    assert task.state == 'SUSPENDED' and not w.owned(r.id)
    assert not w.at(task.id, 'AT_START')
    assert w.core.command('RESUME', args[1] if cmd == 'ALL' else r.id)[0]
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert len(w.turns()) == 2 and w.owned(r.id) == SIDES
    w.until(lambda: task.state == 'DONE')


@pytest.mark.parametrize('cmd', ['CANCEL_TASK', 'REASSIGN'])
@pytest.mark.parametrize('when', ['approach', 'turn', 'hold'])
def test_released_when_the_guide_ends_early(cmd, when):
    """취소·재배정되면 어느 때든 옆 자리가 남지 않는다."""
    w = _World(['H1'])
    task, r = w.guide()
    w.until({'approach': lambda: r.heading == 'B5', 'turn': w.turns,
             'hold': lambda: w.at(task.id, 'AT_START')}[when])
    w.run(0.2)
    assert w.owned(r.id) == SIDES
    if cmd == 'REASSIGN':
        assert w.core.command('PAUSE', r.id)[0]
    assert w.core.command(cmd, task.id)[0]
    w.run(3.0)
    assert not w.owned(r.id) and not w.core.greet.held


def test_kept_while_disconnected():
    """끊긴 동안은 어디 있는지 몰라 놓지 않고, 돌아오면 이어 간다."""
    w = _World(['H1'])
    task, r = _to_turn(w)
    w.cut.add(r.id)
    w.run(5.0)
    assert not r.online and w.owned(r.id) == SIDES
    w.cut.clear()
    w.until(lambda: w.at(task.id, 'AT_START'))
    w.until(lambda: task.state == 'DONE')


def test_long_disconnect_releases_after_it_comes_back():
    """오래 끊겨 보류된 안내의 자리는 연결이 돌아온 뒤 푼다."""
    w = _World(['H1'])
    task, r = _to_turn(w)
    w.stuck = True
    w.cut.add(r.id)
    w.until(lambda: task.state == 'SUSPENDED')
    w.run(5.0)
    assert w.owned(r.id) == SIDES
    w.cut.clear()
    w.run(3.0)
    assert not w.owned(r.id)


def test_turn_timeout_greets_anyway():
    """회전이 끝나지 않아도 보류하지 않고 인사로 넘어간다."""
    w = _World(['H1'])
    w.stuck = True
    task, _ = _to_turn(w)
    w.until(lambda: w.at(task.id, 'AT_START'), 20.0)
    assert w.logs('GREET_TURN', 'TIMEOUT') and task.state == 'IN_PROGRESS'
    w.until(lambda: task.state == 'DONE')


@pytest.mark.parametrize('reason', ['NO_PROGRESS', 'REJECTED', 'ARM_BUSY'])
def test_turn_failure_greets_anyway(reason):
    """로봇이 회전을 실패·거절해도 임무를 보류하지 않는다."""
    w = _World(['H1'])
    task, r = _to_turn(w)
    w.core.on_route_result(r.id, r.plan_version, False, reason, -1)
    w.bots[r.id].route = None
    assert w.at(task.id, 'AT_START') and task.state == 'IN_PROGRESS'
    w.until(lambda: task.state == 'DONE')


def test_stale_stop_result_is_sent_again():
    """정지가 막 풀린 로봇이 E_STOP 으로 돌려주면 다시 보낸다."""
    w = _World(['H1'])
    task, r = _to_turn(w)
    w.core.on_route_result(r.id, r.plan_version, False, 'E_STOP', -1)
    w.bots[r.id].route = None
    assert not w.at(task.id, 'AT_START')
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert len(w.turns()) == 2


def test_two_guides_beside_the_entrance_do_not_wait_for_each_other():
    """B4·C3 의 두 안내는 한 대만 바로 들어가고, 다음 로봇은 돈다."""
    w = _World(['B4', 'C3'], greet_wait_sec=30.0)
    ids = [w.core.submit_task('GUIDE', table_id=n) for n in (1, 2)]
    w.until(lambda: all(w.at(i, 'AT_START') for i in ids), 60.0)
    skip = w.logs('GREET_HOLD', 'SKIP')
    assert len(skip) == 1 and float(
        skip[0]['reason'].split('waited=')[1][:-1]) < 1.0
    assert len(w.logs('GREET_HOLD', 'OK')) == 1
    w.until(lambda: all(w.core.tasks[i].state == 'DONE' for i in ids), 180.0)


def test_standing_at_the_entrance_does_not_wait_for_a_follower():
    """입구에 선 로봇은 입구로 오려는 C3 의 로봇을 기다리지 않는다."""
    w = _World(['B5', 'C3'])
    w.core.submit_task('GUIDE', table_id=1)
    assert w.core.command('MOVE_TO_VERTEX', 'pinky2', 'B4')[0]
    task = w.core.tasks['G0001']
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert w.t < 12.0
    w.until(lambda: task.state == 'DONE')


@pytest.mark.parametrize('goal', ['H1', 'B4', 'B5'])
def test_no_deadlock_with_a_robot_leaving_c3(goal):
    """C3 의 로봇이 B5 쪽으로 가려는 때 H1 의 안내가 겹쳐도 끝난다."""
    w = _World(['H1', 'C3'])
    assert w.core.command('MOVE_TO_VERTEX', 'pinky2', goal)[0]
    task = w.core.tasks[w.core.submit_task('GUIDE', table_id=1)]
    w.until(lambda: task.state == 'DONE', 180.0)
    w.until(lambda: w.core.robots['pinky2'].task is None, 180.0)


def test_maps_without_the_direction_do_not_turn(monkeypatch):
    """방향 값이 없는 지도는 단계가 예전과 같다."""
    assert Graph('test_map_v08').greet_yaw == pytest.approx(-math.pi / 2)
    for name in ('proto', 'test_map_v06b', 'test_map_v07'):
        assert Graph(name).greet_yaw is None
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    w = _World(['H1'])
    task, _ = w.guide()
    assert [p[0] for p in task.phases[:3]] == ['move', 'event', 'hold']
    w.until(lambda: task.state == 'DONE')
    assert not w.turns()
