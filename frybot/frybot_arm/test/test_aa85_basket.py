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
    """부드러운 실행기: 카메라 접시 잡기·접시 놓기·치킨만(PC 실물 확인). 나머지는 joint_motion.execute."""
    tracks = joint_motion.tracks_for('cook_arm_a')
    assert set(tracks) == {'pick_plate', 'pick_turner', 'place_plate', 'move_food_plate', 'cook_fried_chicken'}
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
