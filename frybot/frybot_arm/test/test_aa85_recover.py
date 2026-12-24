"""[신규 2026-12-23] aa85 되돌아가기(결정 3·4·5): 동작 중 아무 곳에서나 멈춘 뒤 recover 가 물건을 떨어뜨리지 않는지.

가짜 팔에 '무엇이 어디 있는지'를 붙여(_World) 그리퍼가 열리고 닫힐 때 접시·주걱이 어디 놓이는지 봄.
"""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.arms.aa85 import aa85_basket as ab  # noqa: E402
from frybot_arm.arms.aa85 import aa85_live  # noqa: E402
from frybot_arm.arms.aa85 import aa85_motions as M  # noqa: E402
from frybot_arm.arms.aa85 import aa85_recover as R  # noqa: E402
from frybot_arm.core import joint_motion  # noqa: E402
from frybot_arm.core.held_state import HeldState  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend, JobRunner, load_arm_config  # noqa: E402
from frybot_arm.vision import aa85_vision, arm_vision  # noqa: E402

pytestmark = pytest.mark.skipif(not arm_vision.available(), reason='OpenCV 없음')
HERE = os.path.dirname(__file__)
POSES = os.path.join(HERE, '..', 'config', 'cook_arm_poses.yaml')
OPEN = joint_motion.GRIP_OPEN
CAL = arm_vision.calib('cook_arm_a')
TOOL = np.array(CAL['tool_offset_flange_mm'], float)


def _tip(q):
    return ab.tcp(q, TOOL)[:3, 3]


def _plate_down(took, q):
    """평평한 접시를 took 자세로 잡아 q 로 갔을 때 접시 바닥이 보는 방향."""
    return ab.tcp(q, TOOL)[:3, :3] @ ab.tcp(took, TOOL)[:3, :3].T @ [0.0, 0.0, -1.0]


def _off_level(took, q):
    """놓는 순간 접시 방향이 볶음밥 접시(POSE_4 로 잡아 FRY_16)와 다른 각도(도)."""
    return float(np.degrees(np.arccos(np.clip(_plate_down(took, q) @ _plate_down(M.POSE_4, M.FRY_16), -1, 1))))


class _Cell:
    """가짜 팔 한 대와 상태 폴더. stop_at: n 번째 이동·그리퍼 명령에서 멈춤(mid 면 이동은 반쯤 감)."""

    def __init__(self, mp, tmp, start=M.POSE_1):
        cfg = load_arm_config(POSES, 'cook_arm_a')
        self.fake = FakeBackend(cfg['base'], 0.0)
        self.fake._from = self.fake._to = list(start)
        self.runner = JobRunner(self.fake, cfg)
        self.path = tmp / 'held.json'
        self.runner.held = HeldState(self.path)
        self.tmp = tmp
        self.acts, self.stop_at, self.mid = [], None, True
        self.names = []
        mp.setattr(aa85_live, 'STATE', tmp)
        mp.setattr(ab, 'STATE', tmp)
        mp.setattr(ab, 'STILL_HOLD_S', 0.0)
        mp.setattr(ab, 'STILL_POLL_S', 0.001)
        self.img = arm_vision.imread(os.path.join(HERE, 'data', 'aa85_plate', 'turner_pose5.png'))
        mp.setattr(arm_vision, 'snap', lambda host, port, timeout=7.0: self.img)
        mp.setattr(arm_vision, 'calib', lambda arm: {k: v for k, v in CAL.items() if k != 'camera_turn'})
        mp.setattr(aa85_vision, 'cook_state', lambda im, cal: ('cooked', {}))
        # [수정 2026-12-23] 접시가 실제로 있는 칸(plates)·손에 든 것·내려놓은 곳을 따라감
        self.plates, self.in_hand, self.put, self.poured_on, self.looks = {2, 3}, False, [], [], 0

        def slots(im, cal):
            self.looks += 1
            return sorted(self.plates)
        mp.setattr(aa85_vision, 'obs_slots', slots)
        mp.setattr(ab.Basket, '_plate_at', lambda s, name, up=0.0, settle=True: (
            (np.zeros(3), 0.0, s.track.t_key.copy()) if self.in_hand or self._slot_here() in self.plates else None))
        mp.setattr(ab.PlateTracker, 'locate', lambda s, im: (
            dict(t=s.t_key.copy()) if self._slot_here() in self.plates else None))
        mp.setattr(joint_motion, 'GRIP_SEC', 0.0)
        cell = self

        def play(runner, seg, canceled, fb):
            """재생을 건너뛰고 끝 자세로 옮김(경로 계산은 Live._go 가 그대로 함)."""
            if cell._stop():
                k = len(seg.angles) // 2 if cell.mid else 0
                cell._put(seg.angles[k])
                return 'CANCELED'
            for q in seg.angles:
                joint_motion.check_angles(q)
            cell._put(seg.angles[-1])
            if np.abs(np.array(seg.angles[-1]) - M.FRY_11).max() < .05:
                cell.poured_on.append(sorted(cell.plates))
            cell.acts.append(('move', list(seg.angles[-1]), [list(q) for q in seg.angles]))
            return 'OK'

        def grip(runner, value, sec, canceled):
            if cell._stop():
                if cell.mid:        # 명령은 나갔는데 결과를 못 봄
                    cell._hand(value)
                return 'CANCELED'
            cell._hand(value)
            return 'OK'
        mp.setattr(JobRunner, '_play', play)
        mp.setattr(JobRunner, 'grip_step', grip)
        self.count, self.tol = 0, 1.0     # tol: 칸에 놓을 때 허용하는 높이 차이(mm)

    def _put(self, q):
        self.fake._from = self.fake._to = list(q)

    def _slot_here(self):
        """손끝 바로 아래의 칸 번호(옆으로 5 mm 안), 없으면 None."""
        t = _tip(self.fake._to)
        for n in (1, 2, 3):
            g = _tip(CAL['plate']['known_grasp'][f'slot{n}'])
            if np.abs(t - g)[:2].max() < 5 and t[2] - g[2] < 35:
                return n
        return None

    def _hand(self, value):
        """그리퍼 명령의 결과: 접시를 집거나 놓음. 접시가 있는 칸에 또 놓거나 칸 밖에 떨어뜨리면 실패."""
        q = list(self.fake._to)
        self.acts.append(('grip', value, q))
        n = self._slot_here()
        if value != OPEN and not self.in_hand:
            if n in self.plates:
                self.plates.discard(n)
                self.in_hand, self.took = True, q
            elif 'rice' in self.put and np.abs(np.array(q) - M.POSE_4).max() < .05:
                self.put.remove('rice')
                self.in_hand, self.took = True, q
        elif value == OPEN and self.in_hand:
            self.in_hand = False
            if n:
                assert n not in self.plates, f'{n}번 칸에 접시가 있는데 또 놓음'
                assert abs(_tip(q)[2] - _tip(CAL['plate']['known_grasp'][f'slot{n}'])[2]) < self.tol
                self.plates.add(n)
            elif np.abs(np.array(q) - M.POSE_4).max() < .05:
                self.put.append('rice')
            else:
                # [수정 2026-12-24] 튀김은 손 기울기를 고쳐 놓음: 손끝 자리는 FRY_16, 접시 기울기는 볶음밥과 3도 안
                assert np.linalg.norm(_tip(q) - _tip(M.FRY_16)) < 2.0, f'접시를 떨어뜨림 {q}'
                assert _off_level(self.took, q) < 3.0, f'접시가 기움 {q}'
                self.put.append('out')

    def reset(self, plates):
        """초기 자세, 빈손, 접시 배치 plates, 기억 없음."""
        self._put(M.POSE_1)
        self.runner.held.clear()
        for f in ('plate_queue.json', 'plate_known.json', ab.TURNER_GRASP):
            (self.tmp / f).unlink(missing_ok=True)
        self.plates, self.in_hand, self.put, self.poured_on, self.acts = set(plates), False, [], [], []
        self.runner.plate_memory = None

    def _stop(self):
        self.count += 1
        return self.stop_at is not None and self.count == self.stop_at

    def do(self, name, stop_at=None, mid=True):
        self.count, self.stop_at, self.mid = 0, stop_at, mid
        track = M.TRACKS[name]
        reason = track(self.runner, lambda: False, lambda *_: None, 40)
        self.stop_at = None
        return reason

    def reboot(self):
        """구동부가 꺼졌다 켜짐: 기록은 파일에서 다시 읽음."""
        self.runner.held = HeldState(self.path)
        self.runner.plate_memory = None

    def plan(self):
        return joint_motion.recover_plan(joint_motion.recover_state(self.runner), M)

    def recover(self, part=None):
        self.count = 0
        return joint_motion.recover(self.runner, 'cook_arm_a', M, part, lambda: False, lambda *_: None, 20)

    def opens(self, since=0):
        return [a[2] for a in self.acts[since:] if a[0] == 'grip' and a[1] == OPEN]

    def queue(self):
        f = self.tmp / 'plate_queue.json'
        return json.loads(f.read_text()) if f.exists() else []


@pytest.fixture
def cell(monkeypatch, tmp_path):
    return _Cell(monkeypatch, tmp_path)


def _slot_q(cell):
    return json.loads((cell.tmp / 'plate_known.json').read_text())['slot2']


def _at_base(cell):
    return np.abs(np.array(cell.fake._to)).max() < 0.05


def _clean(cell):
    s = cell.runner.held.get()
    return s['holding'] is None and s['stage'] == '' and s['data'] == {}


def _grips(cell, since):
    return [(v, q) for k, v, q in cell.acts[since:] if k == 'grip']


@pytest.mark.parametrize('mid', [False, True])
@pytest.mark.parametrize('step', range(1, 6))
def test_plate_goes_back_from_every_step(cell, step, mid):
    """결정 3: 접시를 들고 놓는 어느 단계에서 멈춰도(재시작해도) 같은 칸 같은 자리에 되돌리고 대기 자세."""
    assert cell.do('pick_plate') == 'OK'
    q = _slot_q(cell)
    assert cell.queue() == [3]
    reason = cell.do('place_plate', stop_at=step, mid=mid)
    n = len(cell.acts)
    if step == 5:        # 이동 2(POSE_2 는 지나감) + 열기 + 이동 1 = 4 단계: 끝까지 함
        assert reason == 'OK'
    else:
        assert reason == 'CANCELED'
    cell.reboot()
    plan = cell.plan()
    assert plan['parts'] == ['plate', 'base'] and not plan['auto'] and not plan['need_person'], plan
    assert cell.recover() == 'OK'
    grips = _grips(cell, n)
    # 접시를 쥔 채로는 칸의 잡은 자리에서만 엶
    held = held_at_stop = plan['holding'] == 'plate'
    for v, at in grips:
        if v != OPEN:
            held = True
        elif held:
            assert np.abs(np.array(at) - q).max() < 0.05, (v, at)
            held = False
    assert held_at_stop or any(v != OPEN and np.abs(np.array(at) - M.POSE_4).max() < .05 for v, at in grips)
    assert cell.queue() == [2, 3] and _at_base(cell) and _clean(cell)
    assert cell.plan()['parts'] == []


def test_plate_return_path_is_the_way_it_came(cell):
    """내려놓은 뒤: POSE_3 → POSE_4 닫기 → POSE_3 → POSE_2 → 30 mm 위 → 잡은 자리 → 열기 → 위 → 대기 자세."""
    assert cell.do('pick_plate') == 'OK' and cell.do('place_plate') == 'OK'
    q, n = _slot_q(cell), len(cell.acts)
    assert cell.recover() == 'OK'
    ends = [a[1] for a in cell.acts[n:] if a[0] == 'move']

    def at(p):
        return next(i for i, e in enumerate(ends) if np.abs(np.array(e) - p).max() < .05)
    down = at(q)
    assert at(M.POSE_4) < at(M.POSE_2) < down
    for k in (down - 1, down + 1):
        assert np.abs(_tip(ends[k]) - _tip(q) - [0, 0, CAL['plate']['lift_mm']]).max() < 0.6
    # 접시를 든 채 기울지 않음(손끝이 아래를 봄): 붓기 전 접시라도 옆 접시와 부딪히지 않게
    i = down - 1
    carry = next(a[2] for a in cell.acts[n:] if a[0] == 'move' and a[1] == ends[i])
    assert max(np.degrees(np.arccos(-ab.tcp(p, TOOL)[2, 2])) for p in carry) < 15


def test_pick_stopped_while_closing_leaves_plate_in_slot(cell):
    """닫는 순간이나 드는 중에 멈추면 그 칸에 그대로 둠."""
    for name in ('plate_grip', 'plate_lift'):
        cell.reset({2, 3})
        cell.do('pick_plate')
        total = cell.count
        stop = total - 1 if name == 'plate_grip' else total
        cell.reset({2, 3})
        assert cell.do('pick_plate', stop_at=stop) == 'CANCELED'
        s = cell.runner.held.get()
        assert (s['holding'], s['stage']) == ('plate', name)
        q, n = s['data']['hand']['q'], len(cell.acts)
        assert cell.recover() == 'OK'
        assert np.abs(np.array(cell.opens(n)[0]) - q).max() < .05
        assert cell.queue() == [2, 3] and _at_base(cell) and _clean(cell)


def _rice_until_turner(cell):
    assert cell.do('pick_plate') == 'OK' and cell.do('place_plate') == 'OK'


def test_every_stop_in_turner_pick_ends_with_turner_in_holder(cell):
    """결정 5: 주걱을 잡는 동작의 모든 단계에서 멈춰 보고, 든 뒤면 꽂고 접시도 되돌림."""
    _rice_until_turner(cell)
    assert cell.do('pick_turner') == 'OK'
    total = cell.count
    grasp = np.array(json.loads((cell.tmp / ab.TURNER_GRASP).read_text())['T'])
    release = grasp[:3, 3] + [0, 0, CAL['turner']['place']['release_mm']]
    seen = set()
    for step in range(1, total + 1):
        for mid in (False, True):
            cell.reset({2, 3})
            _rice_until_turner(cell)
            assert cell.do('pick_turner', stop_at=step, mid=mid) == 'CANCELED'
            cell.reboot()
            plan, n = cell.plan(), len(cell.acts)
            seen.add(plan['stage'])
            want = ['turner', 'plate', 'base'] if plan['holding'] == 'turner' else ['plate', 'base']
            assert plan['parts'] == want and plan['skip'] == [], plan
            assert plan['auto'] == (plan['stage'] == 'turner_look')      # 결정 4: 보는 중이고 빈손일 때만
            if plan['holding'] == 'turner':
                assert cell.recover('turner') == 'OK'
                assert np.abs(_tip(cell.opens(n)[0]) - release).max() < 1.0   # 홈 안에서만 엶
                assert cell.plan()['parts'] == ['plate', 'base']
            assert cell.recover() == 'OK'
            assert cell.queue() == [2, 3] and _at_base(cell) and _clean(cell)
    assert {'turner_look', 'turner_reach', 'turner_grip', 'turner_lift'} <= seen, seen


@pytest.mark.parametrize('mid', [False, True])
def test_every_stop_in_turner_place(cell, mid):
    """꽂는 동작의 모든 단계: 내려가는 중이면 곧게 올라가 다시, 여는 중이면 그 높이에서 열고, 놓은 뒤면 올라가기만."""
    seen, step = set(), 0
    while True:
        step += 1
        cell._put(M.POSE_1)
        cell.runner.held.clear()
        assert cell.do('pick_turner') == 'OK'
        T = np.array(json.loads((cell.tmp / ab.TURNER_GRASP).read_text())['T'])
        cell._put(M.POSE_13)
        cell.runner.held.set(poured=True)
        reason = cell.do('place_turner', stop_at=step, mid=mid)
        if reason == 'OK':
            break
        cell.reboot()
        plan, n = cell.plan(), len(cell.acts)
        at_top = abs(_tip(cell.fake._to)[2] - T[2, 3] - CAL['turner']['place']['above_mm']) < 1.0
        seen.add(plan['stage'])
        assert plan['parts'] == ['turner', 'base'], plan          # 부은 뒤: 접시는 되돌리지 않음
        assert not plan['auto'] and '사람' in plan['notice']
        assert cell.recover() == 'OK'
        moves = [a for a in cell.acts[n:] if a[0] == 'move']
        if plan['stage'] in ('turner_insert', 'turner_release', 'turner_up') and not at_top:
            # 첫 이동은 홈 축을 따라 곧게 위로
            xy = np.array([_tip(q)[:2] - T[:2, 3] for q in moves[0][2]])
            assert np.abs(xy).max() < 1.5
            assert _tip(moves[0][1])[2] - T[2, 3] == pytest.approx(CAL['turner']['place']['above_mm'], abs=1.0)
        if plan['stage'] == 'turner_up':
            assert len(cell.opens(n)) == 1                        # 다시 꽂지 않음(끝의 열기만)
        else:
            z = _tip(cell.opens(n)[0])[2] - T[2, 3]
            assert z == pytest.approx(CAL['turner']['place']['release_mm'], abs=1.0)
        assert _at_base(cell) and _clean(cell)
    assert seen == {'turner_carry', 'turner_insert', 'turner_release', 'turner_up'}, seen


@pytest.mark.parametrize('blocked_times,reason', [(1, 'OK'), (9, 'NEED_PERSON')])
def test_blocked_turner_is_tried_once_more(cell, monkeypatch, blocked_times, reason):
    """걸리면 한 번만 더. 또 걸리면 열지 않고 든 채 사람을 기다림. 사람이 받은 뒤 OPEN_START 로 기록을 지움."""
    assert cell.do('pick_turner') == 'OK'
    left, tries, orig = [blocked_times], [0], ab.Basket._short_of

    def short(self, q, z):
        tries[0] += 1
        left[0] -= 1
        return (20.0, 0.0) if left[0] >= 0 else orig(self, q, z)
    monkeypatch.setattr(ab.Basket, '_short_of', short)
    n = len(cell.acts)
    got = cell.recover('turner')
    assert got.startswith(reason) and tries[0] == 2, got
    if reason == 'OK':
        return
    assert not cell.opens(n)
    assert cell.plan()['need_person'] and cell.recover().startswith('NEED_PERSON') and tries[0] == 2
    assert joint_motion.execute(cell.runner, 'cook_arm_a', 'open_start', lambda: False, lambda *_: None, 40) == 'OK'
    assert cell.plan()['need_person'] == ''


def test_blocked_in_order_leaves_one_try(cell, monkeypatch):
    """조리 중에 이미 한 번 걸렸으면 되돌리기는 한 번만 해 봄."""
    assert cell.do('pick_turner') == 'OK'
    tries = []
    monkeypatch.setattr(ab.Basket, '_short_of', lambda self, q, z: tries.append(1) or (20.0, 0.0))
    assert cell.do('place_turner').startswith('TURNER_INSERT_BLOCKED')
    assert cell.recover('turner').startswith('NEED_PERSON') and len(tries) == 2


def test_wok_may_have_poured_after_turner_is_out(cell):
    """주걱을 다 뺀 뒤에는 웍이 부었는지 aa85 가 모름: 접시는 이름을 적어 시킬 때만 되돌림."""
    _rice_until_turner(cell)
    assert cell.do('pick_turner') == 'OK'
    assert cell.plan()['skip'] == ['plate']
    n = len(cell.acts)
    assert cell.recover() == 'OK'
    assert cell.queue() == [3] and _at_base(cell) and _clean(cell)
    assert not any(v != OPEN for v, _ in _grips(cell, n))       # 접시를 다시 잡지 않음


def test_serve_rice_marks_plate_as_food(cell):
    """쓸어 담기가 시작되면 접시는 사람 몫. 속도는 구간별 최종 배율."""
    _rice_until_turner(cell)
    assert cell.do('pick_turner') == 'OK'
    sent = []
    orig = JobRunner._settle

    def settle(self, target, canceled, speed, **k):
        sent.append(speed)
        cell._put(target)
        return 'OK'
    JobRunner._settle = settle
    try:
        r = joint_motion.execute(cell.runner, 'cook_arm_a', 'serve_rice', lambda: False, lambda *_: None, 40)
    finally:
        JobRunner._settle = orig
    assert r == 'OK' and sent == [24, 48, 32, 52, 32]
    plan = cell.plan()
    assert plan['parts'] == ['turner', 'base'] and plan['notice'] and not plan['auto']


def test_food_plate_in_hand_needs_person_then_hand_off_clears(cell):
    """음식 담긴 접시를 든 동안은 사람, 내놓은 뒤에는 빈손 복귀, 끝까지 하면 기록이 없음."""
    _rice_until_turner(cell)
    assert cell.do('move_food_plate') == 'OK'
    total = cell.count
    assert _clean(cell)
    kinds = []
    for step in range(1, total + 1):
        cell.reset({2, 3})
        _rice_until_turner(cell)
        assert cell.do('move_food_plate', stop_at=step) == 'CANCELED'
        plan, n = cell.plan(), len(cell.acts)
        assert not plan['auto'] and 'plate' not in plan['parts']
        r = cell.recover()
        if plan['holding'] == 'plate':
            assert r.startswith('NEED_PERSON') and len(cell.acts) == n
        else:
            assert r == 'OK' and _at_base(cell)
        kinds.append(plan['holding'])
    assert kinds[0] is None and 'plate' in kinds and kinds[-1] is None


PLACES = [{1, 2}, {2, 3}, {1, 3}, {1, 2, 3}]


def _chicken_photo(cell):
    cell.img = arm_vision.imread(os.path.join(HERE, 'data', 'aa85_basket', 'obs_shift19.png'))


def _finish_rice(cell):
    """주걱 잡기부터 볶음밥 접시 내놓기까지(쓸어 담기는 자세만 옮김)."""
    turner = arm_vision.imread(os.path.join(HERE, 'data', 'aa85_plate', 'turner_pose5.png'))
    old, cell.img = cell.img, turner
    assert cell.do('pick_turner') == 'OK'
    cell._put(M.POSE_13)
    assert cell.do('place_turner') == 'OK' and cell.do('move_food_plate') == 'OK'
    cell.img = old
    cell._put(M.POSE_17)


@pytest.mark.parametrize('order', ['fry', 'rice_then_fry', 'fry_inside_rice'])
@pytest.mark.parametrize('plates', PLACES, ids=str)
def test_chicken_always_uses_slot1(cell, plates, order):
    """사용자 확정: 접시 배치 4가지 x 주문 3가지에서 늘 1번 칸 접시에 붓고 그 접시를 내놓음. 볶음밥은 작은 번호."""
    _chicken_photo(cell)
    cell.reset(plates)
    left = set(plates)
    if order != 'fry':
        _rice_until_turner(cell)
        left.discard(min(plates))
        assert cell.plates == left and cell.put == ['rice']
        if order == 'rice_then_fry':
            _finish_rice(cell)
            assert cell.put == ['out'] and _clean(cell)
    moved = 1 not in left
    known = bool(cell.queue())
    looks, n = cell.looks, len(cell.acts)
    assert cell.do('cook_fried_chicken') == 'OK'
    assert len(cell.poured_on) == 1 and 1 in cell.poured_on[0]
    left.discard(1 if not moved else min(left))
    assert cell.plates == left and cell.queue() == sorted(left)
    assert cell.looks - looks == (4 if moved else 0 if known else 2)   # 사진 두 장씩: 1번이 기억에 있으면 안 봄
    closes = [a for a in cell.acts[n:] if a[0] == 'grip' and a[1] == CAL['plate']['close_value']]
    assert len(closes) == (2 if moved else 1)
    if order == 'fry_inside_rice':
        cell._put(M.POSE_17)
        _finish_rice(cell)
        assert cell.put == ['out', 'out']
    else:
        assert cell.put[-1] == 'out'
    assert _clean(cell) and not cell.in_hand


def test_plate_list_used_up_is_looked_at_again(cell):
    """기억한 접시를 다 쓰면 볶음밥도 튀김도 다시 관측. 남아 있으면 볶음밥은 다시 보지 않음."""
    _chicken_photo(cell)
    cell.reset({1, 2})
    assert cell.do('cook_fried_chicken') == 'OK' and cell.queue() == [2]
    cell._put(M.POSE_17)
    looks = cell.looks
    _rice_until_turner(cell)
    assert cell.looks == looks and cell.queue() == []
    _finish_rice(cell)
    cell.plates = {2, 3}                       # 사람이 채움
    assert cell.do('cook_fried_chicken') == 'OK'
    assert cell.looks - looks == 4 and 1 in cell.poured_on[-1] and cell.queue() == [3]


ORDERS = ['F', 'FF', 'FFF', 'RF', 'r', 'FRF', 'RFF', 'RRF']      # F 튀김, R 볶음밥, r 볶음밥 사이 튀김


@pytest.mark.parametrize('orders', ORDERS)
@pytest.mark.parametrize('plates', [{1, 2}, {1, 3}, {1, 2, 3}], ids=str)
def test_orders_in_a_row(cell, plates, orders):
    """사용자 12-24: 접시는 1번을 포함해 둠. 첫 튀김은 1번을 그대로, 1번을 쓴 뒤에는 남은 것을 1번으로 옮김.

    12 mm 확인 없이, 다 쓰면 다시 관측(사람이 처음처럼 채운 것으로 함).
    """
    _chicken_photo(cell)
    cell.reset(plates)
    left, seen = set(plates), False
    checks = []
    mp_check = ab.Basket._slot_has_plate

    def refill():
        nonlocal left, seen
        if not left:
            left, seen = set(plates), False
            cell.plates = set(plates)

    def rice():
        nonlocal seen
        refill()
        looks = cell.looks
        _rice_until_turner(cell)
        assert cell.looks - looks == (0 if seen else 2)
        left.discard(min(left))
        seen = True
        assert cell.plates == left and cell.put[-1] == 'rice'

    def fry():
        nonlocal seen
        refill()
        moved, looks, n = 1 not in left, cell.looks, len(cell.acts)
        cell.runner.held.set(task_id=f'F{n}')
        assert cell.do('ready_fry_plate') == 'OK' and 1 in cell.plates
        assert cell.looks - looks == (4 if moved else 0 if seen else 2)
        if not moved and seen:                     # 관측 자세로 가지 않음
            assert all(np.abs(np.array(a[1]) - CAL['plate']['obs_q']).max() > 3 for a in cell.acts[n:])
        assert cell.do('cook_fried_chicken') == 'OK' and 1 in cell.poured_on[-1]
        left.discard(min(left) if moved else 1)
        seen = True
        assert cell.plates == left and cell.queue() == sorted(left) and not cell.in_hand

    ab.Basket._slot_has_plate = lambda s, *a, **k: checks.append(a) or mp_check(s, *a, **k)
    try:
        for o in orders:
            if o in 'Rr':
                rice()
            if o in 'Fr':
                fry()
                cell._put(M.POSE_17)
            if o in 'Rr':
                _finish_rice(cell)
    finally:
        ab.Basket._slot_has_plate = mp_check
    assert not checks and _clean(cell)


@pytest.mark.parametrize('case,reason', [('refilled', 'OK'), ('ghost', 'FRY_SLOT_UNSURE'), ('other_gone', 'OK')])
def test_photo_differs_from_memory(cell, monkeypatch, case, reason):
    """1번을 썼다고 기억하는데 사진이 기억과 다르면 12 mm 위에서 한 번 더 보고 정함."""
    _chicken_photo(cell)
    cell.reset({1, 2, 3})
    assert cell.do('cook_fried_chicken') == 'OK' and cell.queue() == [2, 3]
    cell._put(M.POSE_17)
    if case == 'refilled':
        cell.plates.add(1)
    elif case == 'other_gone':
        cell.plates.discard(2)
    else:
        monkeypatch.setattr(aa85_vision, 'obs_slots', lambda im, cal: [1, 2, 3])
    assert cell.do('ready_fry_plate').startswith(reason)
    log = [json.loads(v) for v in (cell.tmp / 'basket.jsonl').read_text().splitlines()]
    assert [e for e in log if e['step'] == 'slot_check']
    assert cell.plates == {'refilled': {1, 2, 3}, 'other_gone': {1}, 'ghost': {2, 3}}[case] and not cell.in_hand


def test_first_order_after_restart_looks_again(cell):
    """구동부를 다시 켠 뒤 첫 주문은 파일에 남은 기억을 믿지 않고 관측함."""
    _chicken_photo(cell)
    for name in ('pick_plate', 'ready_fry_plate'):
        cell.reset({1, 2})
        (cell.tmp / 'plate_queue.json').write_text('[1, 3]')
        looks = cell.looks
        assert cell.do(name) == 'OK' and cell.looks == looks + 2
        assert cell.queue() == ([2] if name == 'pick_plate' else [1, 2])


def test_no_plate_leaves_basket_alone(cell, monkeypatch):
    """접시가 하나도 없으면 PLATE_NOT_FOUND: 바구니 쪽으로 가지 않음."""
    _chicken_photo(cell)
    cell.reset(set())
    look = ab.Basket._look_slots
    monkeypatch.setattr(ab.Basket, '_look_slots', lambda s, sure=None, *a, **k: look(s, sure, wait_s=0.0))
    monkeypatch.setattr(JobRunner, '_pause', lambda *a: False)
    assert cell.do('cook_fried_chicken').startswith('PLATE_NOT_FOUND')
    assert not any(np.abs(np.array(a[1]) - M.FRY_2).max() < 1 for a in cell.acts if a[0] == 'move')
    assert cell.plan()['auto']


def test_moved_plate_not_seen_stops_before_basket(cell, monkeypatch):
    """옮긴 접시가 붓는 칸에 안 보이면 붓지 않고 멈춤."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    monkeypatch.setattr(aa85_vision, 'obs_slots', lambda im, cal: sorted(cell.plates - {1}))
    monkeypatch.setattr(ab.PlateTracker, 'locate', lambda s, im: None)
    assert cell.do('cook_fried_chicken').startswith('FRY_PLATE_NOT_SEEN')
    assert not cell.poured_on and cell.recover() == 'OK' and _clean(cell)


def test_observation_misses_plate_in_slot1(cell, monkeypatch):
    """관측이 1번 접시를 두 장 모두 놓쳐도 12 mm 위에서 알아채 옆 칸 접시를 겹쳐 놓지 않음."""
    _chicken_photo(cell)
    cell.reset({1, 3})
    monkeypatch.setattr(aa85_vision, 'obs_slots', lambda im, cal: sorted(cell.plates - {1}))
    assert cell.do('ready_fry_plate') == 'OK'
    assert cell.plates == {1, 3} and cell.queue() == [1, 3]
    assert not [a for a in cell.acts if a[0] == 'grip' and a[1] != OPEN]


@pytest.mark.parametrize('d,reason', [([33., 5., -160.], 'OK'), ([-41., 2., 0.], 'OK'),
                                      ([2., 1., -160.], 'FRY_SLOT_UNSURE'), ([16., 0., 0.], 'FRY_SLOT_UNSURE'),
                                      ([-18., 0., 0.], 'FRY_SLOT_UNSURE')])
def test_slot1_check_other_things(cell, monkeypatch, d, reason):
    """옆 칸의 접시·받침 아닌 것이면 옮김. 이 칸에서 벗어나 있거나 높이가 맞지 않으면 옮기지 않고 빈손으로 멈춤."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    monkeypatch.setattr(ab.PlateTracker, 'locate', lambda s, im: dict(t=s.t_key))
    monkeypatch.setattr(ab.PlateTracker, 'offset', lambda s, t, up=0.0, rot=None: np.array(d))
    assert cell.do('ready_fry_plate').startswith(reason)
    assert cell.plates == ({1, 3} if reason == 'OK' else {2, 3}) and not cell.in_hand
    assert cell.recover() == 'OK' and _at_base(cell)


@pytest.mark.parametrize('seen,reason', [([0, 0, 0], 'OK'), ([0, 0, 1], 'FRY_SLOT_UNSURE'), ([0, 3], 'OK'),
                                         ([1, 0, 0], 'FRY_SLOT_UNSURE')])
def test_empty_needs_three_looks(cell, monkeypatch, seen, reason):
    """빈 칸은 세 번 모두 못 찾아야 비었음. 한 번이라도 보이면 확실하지 않음. 뒤늦게 두 장 넘게 보이면 있음."""
    _chicken_photo(cell)
    there = 3 in seen
    cell.reset({1, 2} if there else {2, 3})
    monkeypatch.setattr(aa85_vision, 'obs_slots', lambda im, cal: sorted(cell.plates - ({1} if there else set())))
    n = [0]

    def locate(s, im):
        k, i = divmod(n[0], 3)
        n[0] += 1
        return dict(t=s.t_key.copy()) if i < seen[k] else None
    monkeypatch.setattr(ab.PlateTracker, 'locate', locate)
    assert cell.do('ready_fry_plate').startswith(reason)
    assert n[0] == 3 * len(seen) and not cell.in_hand
    assert cell.plates == ({1, 2} if there else {1, 3} if reason == 'OK' else {2, 3})


# 12-22 실물 관절 기록(pick_plate_speed/*_joints.jsonl)에서 뽑은 '멈춘 자리 - 목표'(밑동 기준 mm)
REAL_LIFT = [[-.5, .2, -2.4], [.8, -.4, -.2], [2.1, .6, -1.2], [1.6, 1.9, -4.9], [-1.6, 1.5, -4.1], [.4, .4, -3.],
             [1.4, 1.9, -3.7], [-1.4, .1, -3.5]]                    # 접시를 들고 30 mm 위
REAL_DOWN = [[[-1., -.2, .2]], [[.6, -1.7, 2.2]], [[-1.6, 2.8, -2.6]], [[2.4, -.6, 2.9]],
             [[3.2, -2.5, 4.2], [2.5, -.1, 1.6]], [[1., -3.4, 5.6], [2.7, -1.3, 3.8], [2.5, -.4, 1.2]],
             [[3.6, -3.5, 5.2], [-2.2, -.7, 1.8]], [[1.4, 0., -.9]]]     # 내려간 자리: 처음, 위에서 다시 내려간 뒤


def _errors(cell, mp, lift=(), down=()):
    """접시를 든 이동이 칸 위(30 mm)·칸 안에서 끝날 때 목표에서 벗어나 섬. 목록을 다 쓰면 마지막 값을 되풀이."""
    play, obj = JobRunner._play, type('T', (), {'tool': TOOL})()
    left = {'lift': [list(v) for v in lift], 'down': [list(v) for v in down]}
    used = {'lift': 0, 'down': 0}

    def moved(runner, seg, canceled, fb):
        r, q = play(runner, seg, canceled, fb), list(seg.angles[-1])
        up = min((_tip(q)[2] - _tip(g)[2] for g in CAL['plate']['known_grasp'].values()
                  if np.abs(_tip(q) - _tip(g))[:2].max() < 15), key=abs, default=99)
        kind = 'down' if abs(up) < 5 else 'lift' if 24 < up < 34 else ''
        if r == 'OK' and cell.in_hand and kind and left[kind]:
            e = left[kind].pop(0) if len(left[kind]) > 1 else left[kind][0]
            used[kind] += 1
            cell._put(ab.Basket._shift(obj, q, e))
        return r
    mp.setattr(JobRunner, '_play', moved)
    return used


@pytest.mark.parametrize('down', REAL_DOWN, ids=str)
def test_real_arm_errors_still_put_down(cell, monkeypatch, down):
    """실물에서 잰 멈춘 오차(처짐·덜 내려감)로는 옮기기와 되돌리기가 멈추지 않음."""
    _chicken_photo(cell)
    cell.tol = CAL['plate']['stacked_mm']
    for lift in REAL_LIFT:
        cell.reset({2, 3})
        with monkeypatch.context() as mp:
            used = _errors(cell, mp, [lift], down)
            assert cell.do('ready_fry_plate') == 'OK' and cell.plates == {1, 3} and not cell.in_hand
            assert used['down'] <= 3
        cell.reset({2, 3})
        assert cell.do('pick_plate') == 'OK' and cell.do('place_plate', stop_at=1) == 'CANCELED'
        with monkeypatch.context() as mp:
            _errors(cell, mp, [lift], down)
            assert cell.recover() == 'OK' and cell.plates == {2, 3} and _clean(cell)


@pytest.mark.parametrize('down,tries', [([[4.5, 0, 0], [0, 0, 0]], 2), ([[0, 4.5, 1.]], 3), ([[0, 0, 6.]], 3)])
def test_put_down_tries_again(cell, monkeypatch, down, tries):
    """한 번 벗어나면 위에서 다시, 같은 만큼 되풀이해 벗어나면 그만큼 뺀 목표로."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    cell.tol = 3.1
    with monkeypatch.context() as mp:
        used = _errors(cell, mp, (), down)
        assert cell.do('ready_fry_plate') == 'OK' and used['down'] == tries
    assert cell.plates == {1, 3}


@pytest.mark.parametrize('deg', [3., 8., 15.])
def test_bad_reading_does_not_aim_at_next_slot(cell, monkeypatch, deg):
    """멈춘 뒤 읽은 J1 이 두 번 튀어도 다시 내려가는 목표는 칸에서 put_xy_mm 넘게 벗어나지 않음."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    cell.tol = CAL['plate']['stacked_mm']
    log, settle, read, bad = cell.tmp / 'basket.jsonl', ab.Basket._settle, ab.Basket._read, [2, False]

    def settled(s):
        settle(s)
        bad[1] = cell.in_hand and s.held.get()['stage'] == 'slot_lower' and bad[0] > 0

    def reading(s):
        q = list(read(s))
        if bad[1]:
            bad[0], bad[1], q[0] = bad[0] - 1, False, q[0] + deg
        return q
    n = len(log.read_text().splitlines()) if log.exists() else 0
    with monkeypatch.context() as mp:
        mp.setattr(ab.Basket, '_settle', settled)
        mp.setattr(ab.Basket, '_read', reading)
        r = cell.do('ready_fry_plate')
    # 놓았거나, 안 맞으면 열지 않고 든 채 멈춤
    assert (r == 'OK' and cell.plates == {1, 3}) or (r.startswith('PLATE_IN_SLOT_OFF') and cell.in_hand)
    slot = _tip(CAL['plate']['known_grasp']['slot1'])
    goals = [_tip(e['to']) - slot for e in map(json.loads, log.read_text().splitlines()[n:])
             if e['step'] == 'move' and e['name'] == 'plate_down']
    assert bad[0] == 0 and len(goals) == 3
    assert max(np.abs(g[:2]).max() for g in goals) <= CAL['plate']['put_xy_mm'] + .1


@pytest.mark.parametrize('lift,down,reason', [
    ([[0, 0, 0], [4.5, 0, 0], [-4.5, 0, 0], [4.5, 0, 0]], (), 'PLATE_OVER_SLOT_OFF'),    # 맨 앞은 집어 드는 이동
    ((), [[4.5, 0, 0], [-4.5, 0, 0], [-4.5, 0, 0]], 'OK'),
    ((), [[0, 4.5, 0], [0, -4.5, 0], [0, 4.5, 0]], 'PLATE_IN_SLOT_OFF')])
def test_plate_not_released_off_target(cell, monkeypatch, lift, down, reason):
    """세 번 해도 옆으로 벗어나면 열지 않고 든 채 위에서 멈춤. 복귀는 원래 칸."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    with monkeypatch.context() as mp:
        _errors(cell, mp, lift, down)
        assert cell.do('ready_fry_plate').startswith(reason)
    if reason == 'OK':
        assert cell.plates == {1, 3}
        return
    assert cell.in_hand and cell.runner.held.get()['holding'] == 'plate' and cell.plates == {3}
    assert _tip(cell.fake._to)[2] - _tip(CAL['plate']['known_grasp']['slot1'])[2] > 25     # 내린 채 서 있지 않음
    assert cell.recover() == 'OK' and cell.plates == {2, 3} and _clean(cell)


@pytest.mark.parametrize('high', [11., 15.])
def test_plate_on_top_of_another_is_not_released(cell, monkeypatch, high):
    """관측과 12 mm 확인이 모두 1번 접시를 놓친 때: 겹친 만큼 덜 내려가 서면 더 누르지 않고 든 채 멈춤, 원래 칸으로."""
    _chicken_photo(cell)
    cell.reset({1, 2})
    with monkeypatch.context() as mp:
        mp.setattr(aa85_vision, 'obs_slots', lambda im, cal: sorted(cell.plates - {1}))
        mp.setattr(ab.PlateTracker, 'locate', lambda s, im: None)
        used = _errors(cell, mp, [REAL_LIFT[3]], [[0, 0, high]])
        reason = cell.do('ready_fry_plate')
    assert reason.startswith('PLATE_IN_SLOT_OFF') and '얹힌' in reason and used['down'] == 1
    assert cell.in_hand and cell.plates == {1}
    assert cell.recover() == 'OK' and cell.plates == {1, 2} and _clean(cell)


HOLDS = [(None, ''), ('plate', 'plate_lift'), ('plate', 'food_carry'), ('turner', 'turner_carry'),
         ('basket', 'basket_grip'), ('unknown', '')]
OKAY = {'open_start': HOLDS, 'place_plate': [HOLDS[1]], 'serve_rice': [HOLDS[3]], 'place_turner': [HOLDS[3]]}


@pytest.mark.parametrize('hold,stage', HOLDS)
def test_guard_table(cell, hold, stage):
    """구동부가 움직이기 전에 부르는 guard: 기록과 맞지 않는 모든 동작을 거절. 표에 없는 작업은 빈손일 때만."""
    from types import SimpleNamespace

    from frybot_arm.cook_arm_driver import CookArmDriver
    names = [*joint_motion.jobs_for('cook_arm_a'), *joint_motion.tracks_for('cook_arm_a')]
    me = SimpleNamespace(guard=joint_motion.guard_for('cook_arm_a'), runner=cell.runner,
                         motion_jobs={joint_motion.PREFIX + n.upper(): n for n in names})
    cell.runner.held.set(holding=hold, stage=stage)
    n = len(cell.acts)
    for name in [*names, 'TOOL_STEP', 'PLATE', 'MOVE_XY']:
        job = joint_motion.PREFIX + name.upper() if name in names else name
        why = CookArmDriver._guard(me, job, lambda: False)
        assert (why == '') == ((hold, stage) in OKAY.get(name, HOLDS[:1])), (name, why)
        assert not why or why.startswith('HOLDING_MISMATCH')
    assert len(cell.acts) == n


def test_guard_passes_whole_orders(cell):
    """정상 순서(볶음밥, 볶음밥 사이 튀김)는 동작마다 guard 를 통과하고, 되돌아간 뒤 새 주문도 통과."""
    do, turner = cell.do, arm_vision.imread(os.path.join(HERE, 'data', 'aa85_plate', 'turner_pose5.png'))

    def checked(name, **k):
        assert M.guard(cell.runner, name, None) == '', name
        return do(name, **k)
    cell.do = checked
    cell.reset({2, 3})
    for name in ('pick_plate', 'place_plate', 'ready_fry_plate', 'cook_fried_chicken'):
        _chicken_photo(cell)
        assert cell.do(name) == 'OK', name
    assert M.guard(cell.runner, 'cell_return', None) == ''
    cell._put(M.POSE_17)
    cell.img = turner
    assert cell.do('pick_turner') == 'OK' and M.guard(cell.runner, 'serve_rice', None) == ''
    cell._put(M.POSE_13)
    assert cell.do('place_turner') == 'OK' and cell.do('move_food_plate') == 'OK'
    cell.reset({2, 3})
    assert cell.do('pick_plate') == 'OK'
    assert M.guard(cell.runner, 'pick_plate', None) and cell.recover() == 'OK'
    assert cell.do('pick_plate') == 'OK'


def test_recover_never_faster_than_agreed(cell):
    """되돌아가기의 모든 이동은 요청 speed 20 = 배율 0.5 이하(1.7 을 곱하지 않음)."""
    _rice_until_turner(cell)
    f = cell.tmp / 'basket.jsonl'
    n = len(f.read_text().splitlines())
    assert cell.recover() == 'OK'
    moves = [e for e in map(json.loads, f.read_text().splitlines()[n:]) if e['step'] == 'move']
    assert len(moves) > 5 and {e['motion'] for e in moves} >= {'recover_plate', 'recover_base'}
    assert max(e['scale'] for e in moves) <= 0.5


def test_person_takes_basket_then_rice_plate_goes_back(cell):
    """바구니를 든 채 멈춤: 사유에 할 일이 있고, 사람이 받아 열면 놓아 둔 볶음밥 접시는 잊지 않고 되돌림."""
    _rice_until_turner(cell)
    cell.runner.held.set(holding='basket', stage='basket_grip')
    cell._put(M.FRY_9)
    assert 'MOTION_OPEN_START' in cell.recover()

    def opened():
        return joint_motion.execute(cell.runner, 'cook_arm_a', 'open_start', lambda: False, lambda *_: None, 40)
    assert opened() == 'OK'
    assert cell.plan()['parts'] == ['plate', 'base'] and not cell.plan()['auto']
    assert cell.recover() == 'OK' and cell.plates == {2, 3} and _clean(cell)
    cell.runner.held.set(placed={'slot': 2, 'q': _slot_q(cell)})     # 빈손일 때 보내면 모두 지움
    assert opened() == 'OK' and _clean(cell)


@pytest.mark.parametrize('plates', [{2, 3}, {3}], ids=str)
def test_between_slots_stays_above_plates(cell, plates):
    """1번 확인 뒤 다음 칸으로(빈손, 관측 자세를 거치지 않음), 접시를 들고 1번으로: 처짐 5.1 mm 를 빼도 접시 위 10 mm."""
    _chicken_photo(cell)
    cell.reset(plates)
    assert cell.do('ready_fry_plate') == 'OK'
    src = min(plates)
    log = [json.loads(v) for v in (cell.tmp / 'basket.jsonl').read_text().splitlines()]
    names = [e['name'] for e in log if e['step'] == 'move']
    paths = [a[2] for a in cell.acts if a[0] == 'move']
    i = names.index('slot1_check_up12')
    assert names[i + 1:i + 3] == [f'slot{src}_over', f'slot{src}_up12']
    ground = {n: _tip(CAL['plate']['known_grasp'][f'slot{n}']) for n in (1, 2, 3)}
    for name, away, wide in ((f'slot{src}_over', 1, 30.), ('plate_over_slot', None, 35.2)):
        for n in {2, 3} if away else {2, 3} - {src}:       # 떠나거나 도착하는 1번 칸은 비어 있음
            z = [_tip(q)[2] - ground[n][2] for q in paths[names.index(name)] if abs(_tip(q)[0] - ground[n][0]) < wide]
            assert not z or min(z) - 21.6 - 5.1 > 10, (name, n, min(z))


def test_broken_record_is_released_by_open_start(cell):
    """깨진 기록: 사유에 할 일이 있고, 사람이 OPEN_START 로 열면 기록이 풀려 RECOVER 가 끝남."""
    cell.path.write_text('{', encoding='utf-8')
    cell.reboot()
    assert cell.plan()['holding'] == 'unknown'
    reason = cell.recover()
    assert reason.startswith('NEED_PERSON') and reason.endswith(M.UNKNOWN_HELP)
    assert joint_motion.execute(cell.runner, 'cook_arm_a', 'open_start', lambda: False, lambda *_: None, 40) == 'OK'
    assert _clean(cell) and cell.recover() == 'OK'


@pytest.mark.parametrize('inside', [False, True])
@pytest.mark.parametrize('plates', PLACES, ids=str)
def test_ready_then_cook_looks_once(cell, plates, inside):
    """같은 주문에서 준비가 끝났으면 튀김은 접시를 다시 보지 않음. 다른 주문·기록 없음이면 다시 봄."""
    _chicken_photo(cell)
    cell.reset(plates)
    if inside:
        _rice_until_turner(cell)
    n = len(cell.plates)
    cell.runner.held.set(task_id='F1')
    assert cell.do('ready_fry_plate') == 'OK'
    assert 1 in cell.plates and len(cell.plates) == n and not cell.in_hand
    assert np.abs(np.array(cell.fake._to) - M.POSE_1).max() < .05
    cell.reboot()
    plan = cell.plan()                       # 익기를 기다리는 동안 멈춤: 빈손, 스스로 복귀해도 됨
    assert plan['holding'] is None and plan['auto']
    looks = cell.looks
    assert cell.do('cook_fried_chicken') == 'OK' and cell.looks == looks
    assert 1 in cell.poured_on[0] and len(cell.plates) == n - 1
    assert 'fry_ready' not in {k for k, v in cell.runner.held.get()['data'].items() if v}


@pytest.mark.parametrize('why', ['other_task', 'no_task', 'recovered', 'slot_used'])
def test_cook_prepares_when_not_ready(cell, why):
    """준비 기록이 이 주문 것이 아니거나 지워졌으면 바구니 전에 직접 준비."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    cell.runner.held.set(task_id='' if why == 'no_task' else 'F1')
    assert cell.do('ready_fry_plate') == 'OK'
    if why == 'other_task':
        cell.runner.held.set(task_id='F2')
    elif why == 'recovered':
        assert cell.recover() == 'OK'
        cell.runner.held.set(task_id='F1')
    elif why == 'slot_used':
        cell.plates.discard(1)
        (cell.tmp / 'plate_queue.json').write_text('[3]')
    looks = cell.looks
    assert cell.do('cook_fried_chicken') == 'OK' and 1 in cell.poured_on[0]
    log = [json.loads(v) for v in (cell.tmp / 'basket.jsonl').read_text().splitlines()]
    assert [e['ready'] for e in log if e['step'] == 'fry_ready'] == [False]
    # [수정 2026-12-24] 1번이 기억에 남아 있으면 준비를 다시 불러도 사진은 다시 찍지 않음
    assert (cell.looks > looks) == (why == 'slot_used')


def test_poured_plate_missing_never_takes_another(cell):
    """부은 뒤 1번 칸에 접시가 안 보이면 2·3번에 있어도 집지 않음."""
    cell.reset({2, 3})
    reason = cell.do('fried_plate_handoff')
    assert reason.startswith('PLATE_NO_RIM_AT_12'), reason
    assert cell.plates == {2, 3} and not cell.in_hand
    assert not cell.plan()['auto'] and cell.plan()['notice']


@pytest.mark.parametrize('plates', [{1, 2}, {2, 3}], ids=str)
def test_every_stop_in_chicken(cell, plates):
    """튀김(볶음밥 사이): 모든 단계에서 멈춤. 빈 접시를 옮기는 중이면 칸에, 볶음밥 접시도 빈 칸에 되돌림.

    보는 중만 스스로 복귀, 바구니·튀김 접시를 들면 사람, 그 밖에는 들어온 길로 빠져 복귀.
    """
    _chicken_photo(cell)
    cell.reset(plates)
    _rice_until_turner(cell)
    assert cell.do('cook_fried_chicken') == 'OK'
    total = cell.count
    s = cell.runner.held.get()
    assert s['stage'] == 'between' and s['data']['placed']['slot'] == 2      # 볶음밥 접시가 돌아갈 빈 칸
    stages = set()
    for step in range(1, total + 1):
        for mid in (False, True):
            cell.reset(plates)
            _rice_until_turner(cell)
            assert cell.do('cook_fried_chicken', stop_at=step, mid=mid) == 'CANCELED'
            cell.reboot()
            plan, n = cell.plan(), len(cell.acts)
            stages.add(plan['stage'])
            if plan['need_person']:
                assert plan['holding'] == 'basket' or plan['stage'] == 'food_carry' or plan['notice'] == ''
                assert cell.recover().startswith('NEED_PERSON') and len(cell.acts) == n
                continue
            poured = bool(cell.runner.held.get()['data'].get('fry_poured'))
            assert plan['parts'] == ['plate', 'base'], plan
            assert plan['auto'] == (plan['stage'] in ('basket_look', 'plate_look') and not poured)
            assert cell.recover() == 'OK', plan
            assert _at_base(cell) and _clean(cell) and not cell.in_hand, plan
            if not poured:       # 접시 수가 그대로이고 기억과 실제가 같음
                assert len(cell.plates) == len(plates) and cell.queue() == sorted(cell.plates), (plan, cell.plates)
    assert {'basket_look', 'basket_reach', 'basket_grip', 'basket_off', 'plate_look', 'plate_reach', 'plate_grip',
            'plate_lift', 'slot_carry', 'slot_lower', 'slot_release', 'plate_back', 'food_carry',
            'handoff'} <= stages, sorted(stages)


def test_every_stop_in_ready(cell):
    """접시 준비(볶음밥 사이)의 모든 단계에서 멈춤: 접시를 떨어뜨리거나 겹치지 않고 모두 칸으로 되돌림."""
    _chicken_photo(cell)
    cell.reset({2, 3})
    _rice_until_turner(cell)
    assert cell.do('ready_fry_plate') == 'OK'
    total = cell.count
    for step in range(1, total + 1):
        for mid in (False, True):
            cell.reset({2, 3})
            _rice_until_turner(cell)
            assert cell.do('ready_fry_plate', stop_at=step, mid=mid) == 'CANCELED'
            cell.reboot()
            plan = cell.plan()
            assert plan['parts'] == ['plate', 'base'] and not plan['need_person'], plan
            assert plan['auto'] == (plan['stage'] == 'plate_look'), plan
            assert cell.recover() == 'OK', plan
            assert _at_base(cell) and _clean(cell) and not cell.in_hand
            assert len(cell.plates) == 2 and cell.queue() == sorted(cell.plates), (plan, cell.plates)


def test_interrupted_recovery_can_continue(cell):
    """되돌리다 다시 멈춰도 이어서 끝남(꽂기 → 접시 → 대기 자세의 모든 단계)."""
    step = 0
    while True:
        step += 1
        cell.reset({2, 3})
        _rice_until_turner(cell)
        assert cell.do('pick_turner', stop_at=5) == 'CANCELED'
        assert cell.plan()['holding'] == 'turner'
        cell.stop_at = step
        r = cell.recover()
        cell.stop_at = None
        if r == 'OK':
            break
        assert r == 'CANCELED', r
        cell.reboot()
        assert cell.recover() == 'OK', step
        assert cell.queue() == [2, 3] and _at_base(cell) and _clean(cell), step
    assert step > 15


def test_plan_without_record_or_with_bad_record(cell, tmp_path):
    """기록이 없으면 빈손 복귀(스스로는 안 함), 깨졌으면 사람. 대기 자세면 할 일 없음."""
    assert cell.plan()['parts'] == []
    cell._put(M.POSE_5)
    assert (cell.plan()['parts'], cell.plan()['auto']) == (['base'], False)
    cell.path.write_text('{')
    cell.reboot()
    assert cell.plan()['need_person'] and cell.recover().startswith('NEED_PERSON')
    assert R.plan({'holding': 'plate', 'stage': 'plate_carry', 'task_id': '', 'data': {}})['need_person']


def test_speed_values_live_in_calib():
    """결정 8: 값은 calib.json 한 곳, serve_rice 는 이동 수와 같음."""
    assert M.segment_speeds('serve_rice') == [1.2, 1.2, 0.8, 1.3, 0.8]
    assert M.segment_speeds('home') is None and M.segment_speeds('fry_pour') is None
    assert aa85_live.speed_of('fry_pour') == 0.56


def test_motion_ends_only_after_board_says_stopped(cell):
    """가상 시험에서 찾음: 끝난 직후 보드가 아직 '움직임'이면 기다렸다 끝내 다음 동작이 거절되지 않음."""
    busy, play = [0], JobRunner._play

    def moving():
        busy[0] -= 1
        return int(busy[0] >= 0)
    cell.fake.is_moving = moving

    def played(self, seg, canceled, fb):
        reason = play(self, seg, canceled, fb)
        busy[0] = 3               # 마지막 명령 뒤 세 번은 '움직임'
        return reason
    JobRunner._play = played
    try:
        assert cell.do('pick_plate') == 'OK'
        assert cell.do('place_plate') == 'OK'
    finally:
        JobRunner._play = play


# ---- [추가 2026-12-24] 접시 기울기·바구니 넣기·초기 자세 복귀·든 뒤 확인 ----
def _log(cell):
    return [json.loads(v) for v in (cell.tmp / 'basket.jsonl').read_text().splitlines()]


def _speed(seg):
    """재생 점(0.05초 간격)의 관절 최고 속도(도/초)."""
    return float(np.abs(np.diff(np.array(seg), axis=0)).max()) / 0.05


def test_fried_plate_is_level_on_the_ramp(cell):
    """1번 칸에서 기운 손으로 잡아도 놓을 때 접시 기울기가 볶음밥과 같고, 빠질 때 손이 구르지 않음."""
    cell.reset({1})
    assert _off_level(CAL['plate']['known_grasp']['slot1'], M.FRY_16) > 10.0      # 고치기 전
    assert cell.do('fried_plate_handoff') == 'OK' and cell.put == ['out'] and _clean(cell)
    at = [i for i, a in enumerate(cell.acts) if a[:2] == ('grip', OPEN)][-1]
    q = cell.acts[at][2]
    assert _off_level(cell.took, q) < 3.0
    carry, leave = cell.acts[at - 1][2], cell.acts[at + 1][2]
    down = np.array([_plate_down(cell.took, p) for p in carry])
    assert np.diff(down[:, 1]).max() < 0.01                    # 옆 기울기는 가는 동안 줄기만 함
    assert _speed(carry) < 20.0 and 2.0 < len(carry) * 0.05 < 4.0
    roll = [ab.tcp(p, TOOL)[1, 2] for p in leave]              # 손끝 축의 옆 성분: 접시 옆에서는 그대로
    assert np.ptp(roll) < 0.08 and _tip(leave[0])[0] - _tip(leave[-1])[0] > 35.0
    assert np.abs(np.array(cell.acts[at + 2][1]) - M.FRY_17).max() < .05


def test_unreachable_plate_pose_stops_before_basket(cell, monkeypatch):
    """놓는 자세가 안 풀리면 바구니를 잡기 전에 빈손으로 멈춤."""
    _chicken_photo(cell)
    cell.reset({1, 2})
    monkeypatch.setattr(ab, 'POS_TOL_MM', 0.01)
    assert cell.do('cook_fried_chicken').startswith('PLATE_LIKE_IK')
    assert cell.runner.held.get()['holding'] is None and not cell.poured_on and cell.plates == {1, 2}


def test_basket_goes_in_straight_and_slow(cell):
    """튀김기 밖 높이에서 방향을 맞춘 뒤, 방향을 바꾸지 않고 직선으로 천천히 내려감."""
    _chicken_photo(cell)
    cell.reset({1, 2})
    assert cell.do('cook_fried_chicken') == 'OK'
    at = next(i for i, a in enumerate(cell.acts) if a[0] == 'grip' and np.abs(np.array(a[2]) - M.FRY_14).max() < .05)
    down = [ab.tcp(q, TOOL) for q in cell.acts[at - 1][2]]
    goal = ab.tcp(M.FRY_14, TOOL)
    assert down[0][2, 3] - goal[2, 3] > 49.0                   # FRY_13 만큼은 높음
    z = np.array([t[2, 3] for t in down])
    assert np.diff(z).max() < 0.2
    assert max(np.degrees(np.arccos(np.clip((np.trace(t[:3, :3].T @ goal[:3, :3]) - 1) / 2, -1, 1))) for t in down) < 1.5
    assert _speed(cell.acts[at - 1][2]) <= 10.5 and len(down) * 0.05 > 2.0
    over = np.array([_tip(q)[2] for q in cell.acts[at - 2][2]])
    assert over.min() > _tip(M.FRY_13)[2] - 1.0                # 앞으로 가는 동안 내려가지 않음


def test_cell_return_is_a_smooth_path(cell):
    """초기 자세 복귀: 한 번의 부드러운 궤적, 최고 30도/초 아래. 끝에 그리퍼를 열고 기록을 바꿈."""
    assert 'cell_return' not in joint_motion.jobs_for('cook_arm_a')
    cell._put(M.FRY_18)
    n = len(cell.acts)
    assert cell.do('cell_return') == 'OK'
    move, grip = cell.acts[n:]
    assert move[0] == 'move' and np.abs(np.array(move[1]) - M.POSE_17).max() < .05 and _speed(move[2]) < 30.0
    assert grip[:2] == ('grip', OPEN) and cell.runner.held.get()['holding'] is None


@pytest.mark.parametrize('slips,looks,ok', [([0.5], ['held'], True), ([None, 0.5], ['held', 'held_again'], True),
                                            ([9.0, 9.0], ['held', 'held_again'], False)])
def test_held_look_does_not_wait_first(cell, monkeypatch, slips, looks, ok):
    """접시를 든 뒤 첫 확인은 기다리지 않음. 못 보거나 미끄러져 보이면 멈춘 뒤 한 번 더 보고 정함."""
    cell.reset({1})
    seen, left = [], list(slips)
    real = ab.Basket._plate_at

    def look(s, name, up=0.0, settle=True):
        r = real(s, name, up, settle)
        if not name.startswith('held'):
            return r
        seen.append((name, settle))
        v = left.pop(0)
        return None if v is None else (r[0], r[1], r[2] + [v, 0, 0])
    monkeypatch.setattr(ab.Basket, '_plate_at', look)
    assert cell.do('pick_plate') == ('OK' if ok else 'PLATE_HOLD_BAD')
    assert seen == [(n, n != 'held') for n in looks]
