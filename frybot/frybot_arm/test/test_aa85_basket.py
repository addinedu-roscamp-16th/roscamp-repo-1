"""aa85 튀김 바구니 잡기(aa85_basket): 태그로 바구니 이동량 → 잡기 자세, 가짜 팔로 전체 순서.

[신규 2026-12-18] aa85 탭. 사진은 2026-12-18 실물(관측 자세 FRY_1):
  obs_ref.png    기준 바구니 위치(이동량 0)
  obs_shift19.png 옆으로 19 mm 옮긴 바구니. 이 사진으로 PC 실험(tag_grasp.py)이 계산해 실제로
                  잡은 관절값(EXECUTED)과 같아야 함(사용자 확인 "너무 잘 잡혔어").
"""
import json
from types import SimpleNamespace
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.arms.aa85 import aa85_basket as ab  # noqa: E402
from frybot_arm.arms.aa85 import aa85_live  # noqa: E402
from frybot_arm.vision import aa85_vision  # noqa: E402
from frybot_arm.arms.aa85 import aa85_motions as M  # noqa: E402
from frybot_arm.vision import arm_vision  # noqa: E402
from frybot_arm.core import joint_motion  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend, JobRunner, load_arm_config  # noqa: E402

pytestmark = pytest.mark.skipif(not arm_vision.available(), reason='OpenCV 없음')
DATA = os.path.join(os.path.dirname(__file__), 'data', 'aa85_basket')
PDATA = os.path.join(os.path.dirname(__file__), 'data', 'aa85_plate')
POSES = os.path.join(os.path.dirname(__file__), '..', 'config', 'cook_arm_poses.yaml')
OBS_SHIFT19 = [-14.41, 3.42, -38.49, 3.16, 12.74, -7.29]     # 그 사진을 찍은 관절값
EXECUTED = {'C': [-7.03, -24.47, -102.67, 122.85, 12.13, 0.63],
            'B': [-8.47, -41.59, -108.06, 143.0, 14.6, -0.15],
            '21': [-2.41, -60.03, -82.51, 143.0, 4.65, 1.75],
            'G': [-0.62, -69.92, -65.12, 136.44, 1.5, 1.94]}
STEPS = {'C': (M.FRY_3, 30, 50), 'B': (M.FRY_3, 30, 0), '21': (M.FRY_3, 0, 0), 'G': (M.FRY_4, 0, 0)}


CALIB = arm_vision.calib


@pytest.fixture(autouse=True)
def _photos_from_reference_camera(monkeypatch):
    """[수정 2026-12-22] 시험 사진은 카메라를 다시 고정하기 전 것이라 camera_turn 보정을 뺀다."""
    monkeypatch.setattr(arm_vision, 'calib', lambda arm: {
        k: v for k, v in CALIB(arm).items() if k != 'camera_turn'})


def _img(name):
    return arm_vision.imread(os.path.join(DATA, name))


def test_shift_zero_on_reference_photo():
    cal = ab._cal()
    d = ab.basket_shift(cal['basket']['obs_q'], _img('obs_ref.png'), cal)
    assert np.abs(d).max() < 0.5


def test_shift19_matches_executed_grasp():
    """옆 19 mm 사진 → 실물에서 잡은 관절값과 0.1 도 안."""
    cal = ab._cal()
    d = ab.basket_shift(OBS_SHIFT19, _img('obs_shift19.png'), cal)
    assert abs(d[1] - 19.1) < 0.5 and abs(d[0]) < 2
    seed = OBS_SHIFT19
    for k in ('C', 'B', '21', 'G'):
        q, pe, re = ab.solve(STEPS[k][0], d, STEPS[k][1], STEPS[k][2], cal, seed=seed)
        seed = q
        assert np.abs(q - EXECUTED[k]).max() < 0.1, (k, q.round(2).tolist())
        assert pe <= ab.POS_TOL_MM and re <= ab.ROT_TOL_DEG


def _runner(start):
    cfg = load_arm_config(POSES, 'cook_arm_a')
    fake = FakeBackend(cfg['base'], 0.01)
    fake._from = fake._to = list(start)
    return JobRunner(fake, cfg), fake


GOOD_LOOK = dict(e=np.zeros(2), s=1.0, angle=0.0, top=358.3, w=513.5)


def _run(monkeypatch, tmp_path, img, start=M.FRY_1, speed=40, cook=None, slots=None, look=None,
         steps=M.cook_fried_chicken):
    """가짜 팔로 cook_fried_chicken. 사진은 img 하나. 생/익음·접시 판단은 cook·slots·look(없으면 익음·홈 1·딱 맞음)."""
    monkeypatch.setattr(aa85_live, 'STATE', tmp_path)
    monkeypatch.setattr(ab, 'STATE', tmp_path)
    monkeypatch.setattr(arm_vision, 'snap', img if callable(img) else (lambda host, port, timeout=7.0: img))
    monkeypatch.setattr(aa85_vision, 'cook_state', cook or (lambda im, cal: ('cooked', {})))
    monkeypatch.setattr(aa85_vision, 'obs_slots', slots or (lambda im, cal: [1]))
    monkeypatch.setattr(aa85_vision, 'plate_look', look or (lambda im, cal, abs_top=False: dict(GOOD_LOOK)))
    runner, fake = _runner(start)
    if steps is M.cook_fried_chicken:
        reason = ab.run(runner, lambda: False, lambda *_: None, speed, steps, M.FROM_GRASP)
    else:
        reason = ab.run(runner, lambda: False, lambda *_: None, speed, steps, name=steps.__name__)
    log = [json.loads(x) for x in (tmp_path / 'basket.jsonl').read_text().splitlines()] \
        if (tmp_path / 'basket.jsonl').exists() else []
    return reason, fake, log


def test_full_sequence_follows_basket(monkeypatch, tmp_path):
    """가짜 팔: 관측 → 태그 → 위 → 내려감 → 21 → 잡기 → 들기·털기 → … → 22 놓기 → 빠지기 → 23~28."""
    reason, fake, log = _run(monkeypatch, tmp_path, _img('obs_shift19.png'))
    assert reason == 'OK', reason
    solved = [e for e in log if e['step'] == 'solve']
    # 바구니 따라가는 네 자세(가짜 팔의 관측 관절값 FRY_1 이 사진을 찍은 값과 0.2~0.4 도 달라 이동량이
    # 1 mm 안쪽으로 다름 -> 1.5 도 안)
    for e, name in zip(solved[:4], ('C', 'B', '21', 'G')):
        assert np.abs(np.array(e['q']) - EXECUTED[name]).max() < 1.5, (name, e['q'])
    assert [e['name'] for e in solved[4:9]] == ['lift1', 'lift2', 'lift1', 'lift3', 'lift4']
    moves = [e for e in log if e['step'] == 'move']
    assert moves[0]['scale'] <= aa85_live.FIRST_SCALE
    shake = [m for m in moves if m['name'] in ('lift2', 'lift1')][1:3]
    assert all(m['scale'] == 2.0 for m in shake)
    assert any(m['scale'] == 0.7 for m in moves)
    streams = [e for e in fake.log if e[0] == 'stream']
    assert streams and all(e[2] == aa85_live.PLAY_HINT['speed'] for e in streams)
    end = np.array(streams[-1][1])
    assert any(m['name'].startswith('rel(back=40,up=30)') for m in moves)   # 22 에서 놓고 빠지기
    # 카메라 접시 잡기: 관측 -> 홈 1 -> 24·12 mm 위 -> 잡는 높이 -> 닫기(35) -> 30 mm 들기 -> 25 -> 26(직선) …
    names = [m['name'] for m in moves]
    i = names.index('plate_obs')
    assert names[i + 1:i + 5] == ['slot1_up24', 'slot1_up12', 'to_grasp', 'plate_lift']
    assert [e['grip'] for e in log if e['step'] == 'plate_close'] == [35]
    assert names[-3:] == ['line:moveJ', 'moveJ', 'line:moveJ']
    assert np.abs(np.array(moves[-3]['to']) - M.FRY_16).max() < .05
    known = json.loads((tmp_path / 'plate_known.json').read_text())
    assert 'slot1' in known
    assert np.abs(end - M.FRY_18).max() < .05   # 원래 31 단계 끝(자세 28)까지


def test_no_tag_stops_after_observation(monkeypatch, tmp_path):
    black = np.zeros((480, 640, 3), np.uint8)
    reason, fake, log = _run(monkeypatch, tmp_path, black)
    assert reason.startswith('BASKET_TAG_NOT_FOUND')
    streams = [e for e in fake.log if e[0] == 'stream']
    assert np.abs(np.array(streams[-1][1]) - M.FRY_2).max() < .05   # 관측 자세에서 멈춤


def test_j6_boundary_rejected_before_moving(monkeypatch, tmp_path):
    reason, fake, _ = _run(monkeypatch, tmp_path, _img('obs_ref.png'), start=[0.] * 5 + [180.])
    assert reason.startswith('J6_BOUNDARY')
    assert not [e for e in fake.log if e[0] in ('stream', 'send_angles')]


def test_live_tracks_only_for_checked_motions():
    """부드러운 실행기: 카메라·직선 이동을 쓰는 동작만. 나머지는 joint_motion.execute.

    [수정 2026-12-21] 튀김 접시 인계(fried_plate_handoff, 이미 TRACKS 였음)와 주걱 놓기(place_turner, 잡은 자리 기준 꽂기) 추가.
    """
    tracks = joint_motion.tracks_for('cook_arm_a')
    assert set(tracks) == {'pick_plate', 'pick_turner', 'place_plate', 'move_food_plate', 'cook_fried_chicken',
                           'fried_plate_handoff', 'place_turner'}
    assert 'place_turner' not in joint_motion.jobs_for('cook_arm_a')
    jobs = joint_motion.jobs_for('cook_arm_a')
    assert 'home' in jobs and 'pick_plate' not in jobs and 'pick_turner' not in jobs and 'move_food_plate' not in jobs and 'cook_fried_chicken' not in jobs


def test_pick_turner_follows_tag23(monkeypatch, tmp_path):
    """POSE_5 에서 태그 23(기준 사진 = 받침 그대로) -> 이동량 약 0 -> POSE_6·POSE_7 은 저장값 그대로, 닫기 뒤 POSE_8."""
    reason, fake, log = _run(monkeypatch, tmp_path, arm_vision.imread(os.path.join(PDATA, 'turner_pose5.png')),
                             start=M.POSE_1, steps=M.pick_turner)
    assert reason == 'OK', reason
    seen = [e for e in log if e['step'] == 'see_turner']
    assert len(seen) == 1 and np.linalg.norm(seen[0]['shift']) < 0.5
    solved = [e for e in log if e['step'] == 'solve']
    assert np.abs(np.array(solved[0]['q']) - M.POSE_6).max() < 0.5
    assert np.abs(np.array(solved[1]['q']) - M.POSE_7).max() < 0.5
    streams = [e for e in fake.log if e[0] == 'stream']
    assert np.abs(np.array(streams[-1][1]) - M.POSE_8).max() < .05


def test_pick_turner_stops_without_tag(monkeypatch, tmp_path):
    black = np.zeros((480, 640, 3), np.uint8)
    reason, fake, log = _run(monkeypatch, tmp_path, black, start=M.POSE_1, steps=M.pick_turner)
    assert reason.startswith('TURNER_TAG_NOT_FOUND'), reason
    streams = [e for e in fake.log if e[0] == 'stream']
    assert np.abs(np.array(streams[-1][1]) - M.POSE_5).max() < .05   # 태그 보는 자세에서 멈춤


def test_pick_plate_uses_seen_plates_in_number_order(monkeypatch, tmp_path):
    """사용자 순서(12-15): 관측 한 번에 홈 1·2·3 -> 1, 2, 3 차례로(관측 사진 없이) -> 다 쓰면 다시 관측."""
    seen = []

    def slots(im, cal):
        seen.append(1)
        return [1, 2, 3]
    picked = []
    for _ in range(4):
        reason, fake, log = _run(monkeypatch, tmp_path, _img('obs_shift19.png'), start=M.POSE_1,
                                 slots=slots, steps=M.pick_plate)
        assert reason == 'OK', reason
        held = [e for e in log if e['step'] == 'plate_held']
        picked.append(held[-1]['slot'])
        streams = [e for e in fake.log if e[0] == 'stream']
        tool = SimpleNamespace(tool=np.array(ab._cal()['tool_offset_flange_mm'], float))
        lift = ab.Basket._shift(tool, json.loads(
            (tmp_path / 'plate_known.json').read_text())[held[-1]['slot']], [0, 0, 30])
        assert np.abs(np.array(streams[-1][1]) - lift).max() < .05   # 접시 든 채 30 mm 위에서 끝
    assert picked == ['slot1', 'slot2', 'slot3', 'slot1']
    assert len(seen) == 4   # 관측 사진 두 장씩: 첫 번째와 다 쓴 뒤 네 번째만


def test_line_move_keeps_tcp_on_the_line(monkeypatch, tmp_path):
    """moveJ(line=True): 재생한 모든 점의 TCP 가 25 -> 26 직선에서 1 mm 안(PC line_move 와 같은 경로)."""
    monkeypatch.setattr(aa85_live, 'STATE', tmp_path)
    runner, fake = _runner(M.FRY_15)
    live = aa85_live.Live(runner, lambda: False, lambda *_: None, 40, 'line')
    live.first = False
    live.moveJ(M.FRY_16, line=True)
    tool = np.array(ab._cal()['tool_offset_flange_mm'])
    a, b = ab.tcp(M.FRY_15, tool)[:3, 3], ab.tcp(M.FRY_16, tool)[:3, 3]
    u = (b - a) / np.linalg.norm(b - a)
    pts = [ab.tcp(e[1], tool)[:3, 3] for e in fake.log if e[0] == 'stream']
    off = max(np.linalg.norm((p - a) - ((p - a) @ u) * u) for p in pts)
    assert len(pts) > 20 and off < 1.0, off
    assert np.abs(np.array(pts[-1]) - b).max() < .5


def test_vision_matches_pc_on_real_photos():
    """2026-12-18 실물 사진: 관측 -> 홈 1, 잡는 높이 사진은 닫기 허용 안, 12 mm 위 사진은 옆 6.6 mm(PC 기록), 생/익음."""
    cal = ab._cal()
    assert aa85_vision.obs_slots(arm_vision.imread(os.path.join(PDATA, 'obs_slot1.png')), cal) == [1]
    g = aa85_vision.plate_look(arm_vision.imread(os.path.join(PDATA, 'grasp_ok.png')), cal, abs_top=True)
    assert abs(g['e'][0]) <= 1.2 and abs(g['e'][1]) <= 3.0 and 0.96 <= g['s'] <= 1.04
    a = aa85_vision.plate_look(arm_vision.imread(os.path.join(PDATA, 'above12_off.png')), cal)
    assert np.abs(a['e']).max() > 4.0
    assert aa85_vision.cook_state(arm_vision.imread(os.path.join(PDATA, 'cook_raw.png')), cal)[0] == 'raw'
    assert aa85_vision.cook_state(arm_vision.imread(os.path.join(PDATA, 'cook_cooked.png')), cal)[0] == 'cooked'


def test_waits_while_raw_then_goes(monkeypatch, tmp_path):
    """생 -> 생 -> 익음: 관측 자세에서 두 번 기다린 뒤 진행."""
    seq = iter(['raw', 'raw'])
    cal = ab._cal()
    cal['cook']['wait_s'] = 0.01
    monkeypatch.setattr(ab, '_cal', lambda: cal)
    reason, fake, log = _run(monkeypatch, tmp_path, _img('obs_shift19.png'),
                             cook=lambda im, c: (next(seq, 'cooked'), {}))
    assert reason == 'OK', reason
    assert [e['state'] for e in log if e['step'] == 'cook_check'] == ['raw', 'raw', 'cooked']


def test_camera_retries_until_picture(monkeypatch, tmp_path):
    """사진을 못 받으면 계속 다시 시도(사용자 12-18)."""
    n = {'k': 0}
    img = _img('obs_shift19.png')

    def snap(host, port, timeout=7.0):
        n['k'] += 1
        if n['k'] <= 4:
            raise ConnectionRefusedError('sender restarting')
        return img
    reason, fake, log = _run(monkeypatch, tmp_path, snap)
    assert reason == 'OK', reason
    assert [e for e in log if e['step'] == 'camera_retry']


def test_plate_not_aligned_goes_up_and_stops(monkeypatch, tmp_path):
    """잡는 높이에서 계속 어긋나면 닫지 않고 24 mm 위 -> 관측 자세에서 멈춤."""
    bad = dict(GOOD_LOOK, e=np.array([3.0, 0.0]))
    reason, fake, log = _run(monkeypatch, tmp_path, _img('obs_shift19.png'),
                             look=lambda im, cal, abs_top=False: dict(bad) if abs_top else dict(GOOD_LOOK))
    assert reason.startswith('PLATE_NOT_OK'), reason
    assert not [e for e in log if e['step'] == 'plate_close']
    streams = [e for e in fake.log if e[0] == 'stream']
    assert np.abs(np.array(streams[-1][1]) - ab._cal()['plate']['obs_q']).max() < .05


def test_bad_scale_photo_is_dropped(monkeypatch, tmp_path):
    """[수정 2026-12-21] 12:11 PLATE_OFF_AT_12: 과노출 사진 한 장(배율 0.05·e 300 mm)은 버리고 다시 찍어 진행."""
    looks = iter([dict(e=np.array([288.0, 399.0]), s=0.05, angle=-3.0, top=10.0, w=50.0)])

    def look(im, cal, abs_top=False):
        return next(looks, dict(GOOD_LOOK))
    reason, fake, log = _run(monkeypatch, tmp_path, _img('obs_shift19.png'), look=look)
    assert reason == 'OK', reason
    rej = [e for e in log if e['step'] == 'plate_look_reject']
    assert len(rej) == 1 and rej[0]['scale'] == 0.05
    assert not [e for e in log if e['step'] == 'plate_stop']


def test_camera_warmup_after_retry(monkeypatch, tmp_path):
    """[수정 2026-12-21] 송신기 재연결 뒤 첫 SNAP_WARMUP 장은 버림(자동 노출 전)."""
    img = _img('obs_shift19.png')
    calls = {'n': 0}

    def snap(host, port, timeout=7.0):
        calls['n'] += 1
        if calls['n'] == 1:
            raise ConnectionRefusedError(111, 'Connection refused')
        return img
    reason, fake, log = _run(monkeypatch, tmp_path, snap)
    assert reason == 'OK', reason
    warm = [e for e in log if e['step'] == 'camera_warmup']
    assert len(warm) == 1 and warm[0]['dropped'] == ab.SNAP_WARMUP


# ---- [신규 2026-12-21] 주걱 꽂기(Basket.insert_turner) ----
# 사용자 2026-12-21: 뽑기(POSE_7 -> POSE_8)는 잘 되지만 꽂기(POSE_8 -> POSE_15 관절 보간 뒤 열어 떨어뜨림)는
# 거치대 위까지 와서 일직선으로 못 내려가 앞으로 튀어나옴. 거치대 3D 파일(flipper_holder_high): 홈 58.7 x 10.0 mm.
# 주걱은 '잡는 점에서 날 끝까지 곧은 막대'로 봄(사용자: 잡는 지점부터 일자로 끝 지점이 정해져 있음).
# 홈 안에서 잡을 때 주걱은 수직 -> 그리퍼 좌표계의 주걱 축 = 잡기 방향^T (0, 0, -1).
SLOT_HALF_MM = 5.0
TURNER_LEN_MM = (0.0, 60.0, 120.0, 180.0)   # 잡는 점부터 날 끝까지 길이(실측 없음: 여러 값으로 봄)


def _tcp(q):
    return ab.tcp(q, np.array(ab._cal()['tool_offset_flange_mm'], float))


def _turner_off(q, grasp_T):
    """자세 q 에서 주걱 위 점들(잡는 점~날 끝)의 홈 축(잡을 때의 수직선)에서 수평 거리 최대(mm)."""
    axis = grasp_T[:3, :3].T @ np.array([0, 0, -1.0])
    t = _tcp(q)
    worst = 0.0
    for L in TURNER_LEN_MM:
        p = t[:3, 3] + t[:3, :3] @ axis * L
        worst = max(worst, float(np.hypot(*(p[:2] - grasp_T[:2, 3]))))
    return worst


def test_old_place_path_leaves_slot():
    """교시값 그대로(POSE_8 -> POSE_15 관절 보간)는 주걱이 홈 축에서 반 폭(5 mm)보다 멀리 벗어남(문제 재현)."""
    g = _tcp(M.POSE_7)
    offs = [_turner_off(np.array(M.POSE_8) + s * (np.array(M.POSE_15) - np.array(M.POSE_8)), g)
            for s in np.linspace(0, 1, 30)]
    assert min(offs) > SLOT_HALF_MM and max(offs) > 10.0


def _pick_then_place(monkeypatch, tmp_path, after_pick=None, patch=None):
    """가짜 팔: 태그 23 기준 사진으로 주걱 잡기 -> (serve_rice 끝 자세 POSE_13 에서) 주걱 놓기."""
    img = arm_vision.imread(os.path.join(PDATA, 'turner_pose5.png'))
    reason, _, _ = _run(monkeypatch, tmp_path, img, start=M.POSE_1, steps=M.pick_turner)
    assert reason == 'OK', reason
    if after_pick:
        after_pick()
    moves = []
    orig = ab.Basket._go

    def go(self, pts, sc, names, along=False):
        moves.append((names, [list(p) for p in pts], sc))
        return orig(self, pts, sc, names, along)
    monkeypatch.setattr(ab.Basket, '_go', go)
    if patch:
        patch(monkeypatch)
    reason, fake, log = _run(monkeypatch, tmp_path, img, start=M.POSE_13, steps=M.place_turner)
    # basket.jsonl 은 잡기·놓기가 같은 파일에 이어 씀 -> 놓기 기록만
    return reason, fake, [e for e in log if e.get('motion') == 'place_turner'], moves


def test_pick_turner_saves_grasp(monkeypatch, tmp_path):
    img = arm_vision.imread(os.path.join(PDATA, 'turner_pose5.png'))
    reason, _, _ = _run(monkeypatch, tmp_path, img, start=M.POSE_1, steps=M.pick_turner)
    assert reason == 'OK', reason
    rec = json.loads((tmp_path / ab.TURNER_GRASP).read_text())
    assert np.abs(np.array(rec['q']) - M.POSE_7).max() < 0.5          # 이동량 약 0 -> 교시 잡기 자세
    assert np.abs(np.array(rec['T'])[:3, 3] - _tcp(M.POSE_7)[:3, 3]).max() < 1.0


def test_place_turner_goes_straight_down_the_grasp_axis(monkeypatch, tmp_path):
    reason, fake, log, moves = _pick_then_place(monkeypatch, tmp_path)
    assert reason == 'OK', reason
    names = [m[0] for m in moves]
    assert names == ['moveJ', 'turner_above', 'line:turner_down', 'line:turner_up'], names
    g = _tcp(M.POSE_7)
    pc = ab._cal()['turner']['place']
    # 홈 위: 잡은 자리 수직 위 above_mm, 방향 같음. 교시 POSE_8(뽑은 자세)과 관절 몇 도 안
    up = _tcp(moves[1][1][-1])
    assert np.abs(up[:3, 3] - (g[:3, 3] + [0, 0, pc['above_mm']])).max() < 1.0
    assert np.abs(np.array(moves[1][1][-1]) - M.POSE_8).max() < 6.0
    # 내려가는 직선의 모든 점: 주걱(길이 0~180 mm)이 홈 축에서 1 mm 안, 끝 높이 = release_mm
    down = moves[2][1]
    assert max(_turner_off(q, g) for q in down) < 1.0
    assert abs(_tcp(down[-1])[2, 3] - (g[2, 3] + pc['release_mm'])) < 1.0
    assert moves[2][2] == pc['down_speed']
    # 실제로 보낸 궤적(관절 보간된 스트림)도 홈 축에서 1.5 mm 안
    k_open = [i for i, e in enumerate(fake.log) if e[0] == 'gripper' and e[1] == joint_motion.GRIP_OPEN][-1]
    streams = [e[1] for e in fake.log[:k_open] if e[0] == 'stream']
    # 홈 위 자세(q_up)에 닿은 마지막 점부터 열기 전까지 = 내려가는 구간(POSE_13 -> POSE_14 -> 홈 위 이동은 뺌)
    q_up = np.array(moves[1][1][-1])
    k_up = max(i for i, q in enumerate(streams) if np.abs(np.array(q) - q_up).max() < 0.05)
    tail = streams[k_up:]
    assert len(tail) > 5 and max(_turner_off(q, g) for q in tail) < 1.5
    # 열기는 꽂는 높이에서, 그 뒤 수직으로 빠짐. 쓴 기준은 지움
    grips = [e for e in log if e['step'] == 'grip']
    assert [e['value'] for e in grips] == [joint_motion.GRIP_OPEN]
    assert max(_turner_off(q, g) for q in moves[3][1]) < 1.0
    assert not (tmp_path / ab.TURNER_GRASP).exists()


def test_place_turner_follows_moved_holder(monkeypatch, tmp_path):
    """잡을 때 태그로 옮긴 자리(받침 이동)를 놓기도 따라감: 저장한 잡은 자리를 옆으로 12 mm 옮겨 놓고 확인."""
    def shift():
        f = tmp_path / ab.TURNER_GRASP
        rec = json.loads(f.read_text())
        T = np.array(rec['T'])
        T[0, 3] += 12.0
        rec['T'] = T.tolist()
        f.write_text(json.dumps(rec))
    reason, _, _, moves = _pick_then_place(monkeypatch, tmp_path, after_pick=shift)
    assert reason == 'OK', reason
    g = _tcp(M.POSE_7)
    g[0, 3] += 12.0
    assert max(_turner_off(q, g) for q in moves[2][1]) < 1.0


def test_place_turner_stale_record_stops(monkeypatch, tmp_path):
    def old():
        f = tmp_path / ab.TURNER_GRASP
        rec = json.loads(f.read_text())
        rec['wall'] -= ab._cal()['turner']['place']['max_age_s'] + 10
        f.write_text(json.dumps(rec))
    reason, fake, _, _ = _pick_then_place(monkeypatch, tmp_path, after_pick=old)
    assert reason.startswith('TURNER_PLACE_NO_REF'), reason
    assert not [e for e in fake.log if e[0] == 'gripper']


def test_place_turner_blocked_does_not_open(monkeypatch, tmp_path):
    """내려가다 걸림(목표보다 20 mm 위에서 멈춤) -> 열지 않고 위로 빠져서 TURNER_INSERT_BLOCKED, 기준은 남김."""
    def patch(mp):
        orig = ab.Basket._line

        def line(self, goal, sc, name):
            r = orig(self, goal, sc, name)
            if name == 'turner_down':
                T = _tcp(goal)
                T[2, 3] += 20.0
                q = ab._ik(T[:3, 3], T[:3, :3], goal, self.tool, 60.0)
                self.r.b._from = self.r.b._to = [float(v) for v in q]
            return r
        mp.setattr(ab.Basket, '_line', line)
    reason, fake, log, moves = _pick_then_place(monkeypatch, tmp_path, patch=patch)
    assert reason.startswith('TURNER_INSERT_BLOCKED'), reason
    assert not [e for e in log if e['step'] == 'grip']
    assert moves[-1][0] == 'line:turner_back'
    assert (tmp_path / ab.TURNER_GRASP).exists()


def test_place_turner_move_error_does_not_open(monkeypatch, tmp_path):
    """내려가는 이동 자체가 실패(ARM_TIMEOUT 등) -> 열지 않음."""
    def patch(mp):
        orig = ab.Basket._line

        def line(self, goal, sc, name):
            if name == 'turner_down':
                raise ab.Stop('ARM_TIMEOUT (line:turner_down)')
            return orig(self, goal, sc, name)
        mp.setattr(ab.Basket, '_line', line)
    reason, fake, log, moves = _pick_then_place(monkeypatch, tmp_path, patch=patch)
    assert reason.startswith('TURNER_INSERT_BLOCKED ARM_TIMEOUT'), reason
    assert not [e for e in log if e['step'] == 'grip']


def test_place_turner_no_record_does_not_move(monkeypatch, tmp_path):
    """잡은 기록이 없으면 POSE_14 로도 움직이지 않음(주걱 든 채 그 자리)."""
    reason, fake, _ = _run(monkeypatch, tmp_path, None, start=M.POSE_13, steps=M.place_turner)
    assert reason.startswith('TURNER_PLACE_NO_REF'), reason
    assert not [e for e in fake.log if e[0] in ('stream', 'send_angles', 'gripper')]   # 움직이지도 열지도 않음


def _down_raises(why):
    """내려가는 직선(turner_down)에서 why 로 멈추게 하는 patch."""
    def patch(mp):
        orig = ab.Basket._line

        def line(self, goal, sc, name):
            if name == 'turner_down':
                raise ab.Stop(why)
            return orig(self, goal, sc, name)
        mp.setattr(ab.Basket, '_line', line)
    return patch


@pytest.mark.parametrize('why', ['ARM_TIMEOUT error=32 (충돌 보호)', 'ARM_OFFLINE', 'CANCELED'])
def test_place_turner_other_stop_stays_and_does_not_open(monkeypatch, tmp_path, why):
    """오류 코드·끊김·취소는 위로 빼지 않고 그 자리에서 그 이유로 멈춤(다른 동작과 같음), 열지 않음."""
    reason, fake, log, moves = _pick_then_place(monkeypatch, tmp_path, patch=_down_raises(why))
    assert reason.startswith(why.split(' ')[0]) and not reason.startswith('TURNER_INSERT_BLOCKED'), reason
    assert 'turner_back' not in ' '.join(m[0] for m in moves)
    assert not [e for e in log if e['step'] == 'grip']
    assert (tmp_path / ab.TURNER_GRASP).exists()


def test_place_turner_cancel_while_backing_up_is_canceled(monkeypatch, tmp_path):
    """걸려서 위로 빠지는 중 취소 -> 결과는 CANCELED(관제가 취소로 받음)."""
    def patch(mp):
        orig = ab.Basket._line

        def line(self, goal, sc, name):
            if name == 'turner_down':
                raise ab.Stop('ARM_TIMEOUT (line:turner_down)')
            if name == 'turner_back':
                raise ab.Stop('CANCELED')
            return orig(self, goal, sc, name)
        mp.setattr(ab.Basket, '_line', line)
    reason, _, log, _ = _pick_then_place(monkeypatch, tmp_path, patch=patch)
    assert reason == 'CANCELED', reason
    assert not [e for e in log if e['step'] == 'grip']


def test_place_turner_joint_off_counts_as_blocked(monkeypatch, tmp_path):
    """높이는 거의 맞아도 관절이 arrive_deg 넘게 다르면(구동부 3 도 도착 판정 통과) 열지 않음."""
    def patch(mp):
        orig = ab.Basket._line

        def line(self, goal, sc, name):
            r = orig(self, goal, sc, name)
            if name == 'turner_down':
                q = list(goal)
                q[0] += 2.5          # J1 만 2.5 도: 높이는 그대로, 옆으로 어긋남
                self.r.b._from = self.r.b._to = q
            return r
        mp.setattr(ab.Basket, '_line', line)
    reason, _, log, moves = _pick_then_place(monkeypatch, tmp_path, patch=patch)
    assert reason.startswith('TURNER_INSERT_BLOCKED'), reason
    assert not [e for e in log if e['step'] == 'grip']


def test_pick_turner_clears_old_record_on_failure(monkeypatch, tmp_path):
    """잡기를 새로 시작하면 옛 기록을 지움: 태그를 못 찾아 실패해도 옛 기록으로 놓지 않음."""
    (tmp_path / ab.TURNER_GRASP).write_text(json.dumps(dict(T=np.eye(4).tolist(), q=[0] * 6, wall=0)))
    black = np.zeros((480, 640, 3), np.uint8)
    reason, _, _ = _run(monkeypatch, tmp_path, black, start=M.POSE_1, steps=M.pick_turner)
    assert reason.startswith('TURNER_TAG_NOT_FOUND'), reason
    assert not (tmp_path / ab.TURNER_GRASP).exists()


def test_pick_turner_not_held_saves_no_record(monkeypatch, tmp_path):
    """닫은 값이 주걱 범위 밖(NOT_HELD)이면 잡은 기록을 남기지 않음(가짜 팔 그리퍼는 늘 OK 라 닫기 결과를 바꿈)."""
    orig = aa85_live.Live._grip

    def grip(self, value, held=None):
        if value == joint_motion.GRIP_CLOSED:
            raise aa85_live.Stop('NOT_HELD gripper=10')
        return orig(self, value, held)
    monkeypatch.setattr(aa85_live.Live, '_grip', grip)
    img = arm_vision.imread(os.path.join(PDATA, 'turner_pose5.png'))
    reason, _, _ = _run(monkeypatch, tmp_path, img, start=M.POSE_1, steps=M.pick_turner)
    assert reason.startswith('NOT_HELD'), reason
    assert not (tmp_path / ab.TURNER_GRASP).exists()


def test_grip_value_is_only_recorded_while_check_is_off(monkeypatch, tmp_path):
    """[수정 2026-12-22] GRIP_CHECK 가 꺼져 있으면 주걱 닫힘 값 16 으로 멈추지 않고, 켜면 범위를 넘김."""
    assert ab.GRIP_CHECK is False
    seen = []
    monkeypatch.setattr(ab.Live, 'gripper_close', lambda self, held=None: seen.append(held) or 16)
    monkeypatch.setattr(ab.Basket, '_save_turner_grasp', lambda self, g: seen.append(g))
    monkeypatch.setattr(ab, 'tag_shift', lambda *a: np.array([-0.7, 4.4]))
    monkeypatch.setattr(ab, 'STATE', tmp_path)
    for check, want in ((False, None), (True, (6, 11))):
        monkeypatch.setattr(ab, 'GRIP_CHECK', check)
        b = ab.Basket.__new__(ab.Basket)
        b.cal, b.n, b.last_T, b.canceled = ab._cal(), 0, None, lambda: False
        b.flush = lambda: None
        b._read = lambda: [0.0] * 6
        b.fb = lambda *a: None
        b.log = lambda **k: None
        b._snap = lambda name=None: None
        b.see_turner()
        assert b.gripper_close() == 16
        assert seen == [want, 16]
        seen.clear()


def test_level_turns_picture_back_to_reference_camera():
    """[수정 2026-12-22] camera_turn 이 없으면 그대로, 있으면 지금 카메라의 점이 기준 카메라 자리로 옮겨짐."""
    cal = CALIB('cook_arm_a')
    img = np.full((480, 640, 3), 200, np.uint8)
    img[244:251, 304:311] = 0
    assert ab.arm_vision.level(img, {k: v for k, v in cal.items() if k != 'camera_turn'}) is img
    out = ab.arm_vision.level(img, cal)
    y, x = np.argwhere(out[:, :, 0] < 60).mean(0)
    assert out.shape == img.shape and 335 < y < 355 and 295 < x < 320
