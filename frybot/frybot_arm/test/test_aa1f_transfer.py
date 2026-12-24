"""[신규 2026-12-18] aa1f 접시 옮기기(MOTION_TRANSFER_PLATE)·초기 자세(MOTION_TRAY_OBS) 오프라인 확인.

카메라 사진이 필요한 전체 순서는 실험 폴더의 2026-12-17 t14 사진으로 따로 확인함
(같은 사진 → 같은 홈·접시·놓기 값, 가짜 팔에서 OK 50 s).
"""
import json
import os

import numpy as np
import pytest

from frybot_arm.arms.aa1f import aa1f_motions as M
from frybot_arm.vision import arm_vision
from frybot_arm.core import joint_motion
from frybot_arm.cook_arm_driver import FakeBackend, JobRunner, load_arm_config

UPRIGHT = [-0.61, -0.61, -0.43, -0.87, 0.79, -0.7]   # 원본 자세 1(똑바로 선 자세)
POSES = os.path.join(os.path.dirname(__file__), '..', 'config', 'cook_arm_poses.yaml')


@pytest.fixture
def tr(tmp_path, monkeypatch):
    monkeypatch.setenv('FRYBOT_AA1F_STATE', str(tmp_path))
    from frybot_arm.arms.aa1f import aa1f_transfer
    monkeypatch.setattr(aa1f_transfer, 'STATE', tmp_path)
    return aa1f_transfer


def _runner(start):
    cfg = load_arm_config(POSES, joint_motion.TRANSFER_ARM)
    fake = FakeBackend([float(v) for v in start], 0.02)
    return JobRunner(fake, cfg), fake


def test_tracks_registered():
    assert set(joint_motion.tracks_for(joint_motion.TRANSFER_ARM)) == {'transfer_plate', 'transfer_plate2', 'tray_obs', 'rest', 'fold', 'stand'}
    assert joint_motion.jobs_for(joint_motion.TRANSFER_ARM) == {}     # 고정값 원본은 실행 작업 아님


def test_fixed_poses_in_limits():
    for q in (M.POSE_TRAY_OBS, M.POSE_OBS):
        joint_motion.check_angles(q)


def test_bias_matches_data(tr):
    ref = arm_vision.calib('jetcobot_aa1f')
    assert ref['arm'] == 'jetcobot_aa1f'
    assert np.allclose(np.array(M.POSE_TRAY_OBS) - tr.BIAS, ref['tray_obs']['q'], atol=0.01)
    assert np.allclose(np.array(M.POSE_OBS) - tr.BIAS, ref['obs']['q'], atol=0.01)


def test_place_ik_reachable(tr):
    pq = tr.place_qs(np.zeros(2), 0.0, 120.0)
    for q in [pq['place'], pq['pre'], *pq['down']]:
        joint_motion.check_angles([float(v) for v in q])
    assert -45 < pq['place'][5] < -25          # J6 가 -35 근처(팀 174도 회전 없음)
    z = [tr.FK(q)[2, 3] for q in [pq['pre'], *pq['down'], pq['place']]]
    assert z == sorted(z, reverse=True)        # 위에서 차례로 내려감


def test_tray_obs_from_pose1(tr):
    r, fake = _runner(UPRIGHT)
    reason = joint_motion.execute(r, joint_motion.TRANSFER_ARM, 'tray_obs', lambda: False,
                                  lambda n, p: None, 20)
    assert reason == 'OK'
    assert np.allclose(fake.get_angles(), M.POSE_TRAY_OBS, atol=0.05)
    assert fake.get_gripper_value() == M.TRAY_OBS_GRIP      # 초기 자세는 그리퍼 열기까지


def test_transfer_needs_tray_obs_start(tr):
    pytest.importorskip('cv2')
    r, _ = _runner(UPRIGHT)
    reason = joint_motion.execute(r, joint_motion.TRANSFER_ARM, 'transfer_plate', lambda: False,
                                  lambda n, p: None, 20)
    assert reason.startswith('ENTRY_MISMATCH')


def test_calib_per_arm(monkeypatch):
    monkeypatch.delenv('FRYBOT_CAMERA_JETCOBOT_AA1F', raising=False)   # conftest 가 막은 주소 대신 calib 값만 읽음(접속 안 함)
    with pytest.raises(KeyError):
        arm_vision.calib('no_such_arm')
    assert arm_vision.camera('jetcobot_aa1f') == ('192.168.0.103', 55005)


def test_transfer_cancel_before_start(tr):
    r, fake = _runner(np.array(M.POSE_TRAY_OBS) - tr.BIAS)
    reason = joint_motion.execute(r, joint_motion.TRANSFER_ARM, 'transfer_plate', lambda: True,
                                  lambda n, p: None, 20)
    assert reason == 'CANCELED'


def test_camera_sender_reads_arm_calib(monkeypatch):
    monkeypatch.delenv('FRYBOT_CAMERA_JETCOBOT_AA1F', raising=False)   # conftest 가 막은 주소 대신 calib 값만 읽음(접속 안 함)
    from frybot_arm.vision import arm_camera_sender as cs
    cam = cs.arm_camera('jetcobot_aa1f')
    assert cam['bind_ip'] == '192.168.0.103' and cam['capture_port'] == 55005
    assert cam['camera'] == '/dev/jetcocam0' and cam['preview_port'] == 55014
    assert arm_vision.camera('jetcobot_aa1f') == (cam['bind_ip'], cam['capture_port'])


def test_tray_start_without_history(tr):
    # 새 Pi(기록 없음)도 실험과 같은 곳에서 홈을 보기 시작
    assert not (tr.STATE / 'tray_last.json').exists()
    assert np.allclose(tr.TR['start_dxy'], [-16.79, 1.6])


def test_via_passes_without_stop(tr):
    # [2026-12-19] 경유점은 다음 부드러운 이동에 붙어 한 번에 지나가고, 사진·그리퍼 전에는 먼저 감
    r, fake = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    names = []
    job.log = lambda **k: names.append(k.get('name')) if k.get('step') == 'move' else None
    job.moveJ(M.POSE_24)
    job.moveJ(M.POSE_11)
    assert names == []                                   # 아직 안 감
    job.raw('04_obs', M.POSE_OBS, one=True)
    # [2026-12-19] 대기 자세 J6 -127 → POSE_24 J6 -30 은 한 구간 90° 넘음 → POSE_24 에서 한 번 멈추고 나머지는 한 번에
    assert names == ['POSE_24', 'POSE_11+04_obs']
    assert np.allclose(fake.get_angles(), M.POSE_OBS, atol=0.05)
    job.moveJ(M.POSE_11)
    job.grip(100)                                        # 그리퍼 전에 경유점까지 가서 멈춤
    assert names[-1] == 'POSE_11'
    assert np.allclose(fake.get_angles(), M.POSE_11, atol=0.05)


def test_tray_obs_from_holder_goes_back_reverse(tr):
    # [2026-12-19] 거치대 쪽(관측 자세)에서 초기 자세로 갈 때 POSE_11 → POSE_24 를 거쳐 감(벽 피함)
    for start in (M.POSE_OBS, [40.34, -74.0, -58.18, 44.64, -0.35, -5.0]):   # 관측 자세, 잡기 실패 뒤 든 자세(12-19)
        r, fake = _runner(start)
        job = tr.Transfer(r, lambda: False, lambda n, p: None)
        names = []
        job.log = lambda **k: names.append(k.get('name')) if k.get('step') == 'move' else None
        job.goto_tray_obs()
        assert names and names[0].startswith('tray_obs_back11+tray_obs_back24')
        assert np.allclose(fake.get_angles(), M.POSE_TRAY_OBS, atol=0.05)



def test_tray_obs_from_zero_turns_upright(tr):
    # [2026-12-19] 0 자세(밀기 구간에 aa85 가 거치대 쪽 작업 중)에서는 거치대 쪽 POSE_11 로 가지 않고 선 채로 돌린 뒤 내려감
    r, fake = _runner([0.87, 0.26, -1.05, -1.93, 0.52, -0.79])
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    names = []
    job.log = lambda **k: names.append(k.get('name')) if k.get('step') == 'move' else None
    job.goto_tray_obs()
    assert names and names[0] == 'tray_obs_turn'
    assert not any('back11' in n for n in names)
    assert np.allclose(fake.get_angles(), M.POSE_TRAY_OBS, atol=0.05)


class _FakeV:
    """홈 검출 결과를 차례로 돌려주는 가짜 비전(사진은 안 씀)."""

    def __init__(self, seq):
        self.seq = list(seq)

    def snap(self, *a):
        return None

    def imwrite(self, *a):
        pass

    def groove(self, img, near=None):
        g = self.seq.pop(0) if len(self.seq) > 1 else self.seq[0]
        return None if g is None else dict(ok=True, area=50000, c=list(g[:2]), ang=g[2])


def _job_with(tr, monkeypatch, seq, **tr_over):
    r, _ = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None, _FakeV(seq))
    job.log = lambda **k: None
    monkeypatch.setitem(tr.TR, 'far', None)   # 가짜 비전에는 사진이 없음
    monkeypatch.setattr(tr.Transfer, 'pause', lambda self, s: None)
    for k, v in tr_over.items():
        monkeypatch.setitem(tr.TR, k, v)
    return job


def test_groove_wait_goes_when_still(tr, monkeypatch):
    # [2026-12-19] AMR 이 없다가(None) 움직이다가(중심이 바뀜) 멈추면 진행
    seq = [None, None, (100, 100, 0), (140, 120, 2), (200, 200, 1.0), (201, 199, 1.2)]
    job = _job_with(tr, monkeypatch, seq, wait_still_s=0.0, wait_max_s=5.0)
    job.wait_groove('po0')


def test_groove_wait_timeout(tr, monkeypatch):
    job = _job_with(tr, monkeypatch, [None], wait_still_s=0.0, wait_max_s=0.05)
    with pytest.raises(tr.Stop, match='GROOVE_WAIT_TIMEOUT'):
        job.wait_groove('po0')


# ---- [수정 2026-12-21] C0004 NO_PLATE_AT_GRASP: 덜 간 접근을 밀지 않음 + rearrive 이중 보정 ----

def _push_job(tr, reads):
    r, _ = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    job.log = lambda **k: None
    seq = list(reads)
    job.read = lambda: np.array(seq.pop(0) if len(seq) > 1 else seq[0], float)
    sent = []
    job._send = lambda q, speed: sent.append(np.array(q, float))
    job.settle = lambda q, timeout=12.0: None
    return job, sent


def test_push_clips_instead_of_skipping(tr):
    """C0004 실물: J1 3.207·J6 3.588 덜 감 → 전에는 0 번 밂. 이제 목표에서 push_max 까지 잘라 밂."""
    q = np.zeros(6)
    goal = q + tr.BIAS
    short = goal.copy()
    short[0] -= 3.207
    short[5] -= 3.588
    job, sent = _push_job(tr, [short])
    job.push('05_approach', q)
    assert sent, '한 번도 안 밂'
    lim = tr.GR['push_max']
    assert np.allclose(sent[0][[0, 5]], goal[[0, 5]] + lim)
    assert np.allclose(sent[0][1:5], goal[1:5])
    # 같은 자리에 막혀 있으면 한도에서 더 늘리지 않고 끝남(재전송 반복 없음)
    assert len(sent) == 1


def test_push_small_short_unchanged(tr):
    """한도 안의 부족분은 예전과 같이 그대로 더해 밂."""
    q = np.zeros(6)
    goal = q + tr.BIAS
    short = goal.copy()
    short[0] -= 1.428
    job, sent = _push_job(tr, [short, goal])
    job.push('05_approach', q)
    assert len(sent) == 1 and np.isclose(sent[0][0], goal[0] + 1.428)


def test_rearrive_base_uses_actual_j1_j6_only(tr):
    """덜 간 자리에서 잰 e 는 실제 J1·J6 기준으로 보정. J2~J5(높이)는 목표 그대로."""
    r, _ = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    qi = np.array([37.04, -83.6, -50.4, 46.4, 1.4, -7.66]) - tr.BIAS
    read = np.array([33.83, -83.58, -50.44, 46.49, 1.49, -11.25])   # C0004 05_approach 읽은 값(명령값)
    job.read = lambda: read.copy()
    base = job.actual_base(qi)
    assert np.allclose(base[[0, 5]], (read - tr.BIAS)[[0, 5]])
    assert np.allclose(base[1:5], qi[1:5])


def _approach_job(tr, shorts):
    """approach 만 시험: 이동 이름을 모으고 push 가 정한 부족분을 차례로 돌려줌."""
    r, _ = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    job.log = lambda **k: None
    job.gest = tr.GZ0.copy()
    job.floor = -1e9
    names, seq = [], list(shorts)
    job.moves = lambda name, *qs, **k: names.append(name)
    job.push = lambda name, q, joints=None: np.array(seq.pop(0), float)
    return job, names


def test_approach_blocked_retries_from_above(tr):
    """[2026-12-21] C0004: 밀고도 push_max 넘게 덜 가면 swing_h 위로 올라갔다 다시 들어가고, 되면 계속."""
    job, names = _approach_job(tr, [[3.2, 3.6], [0.1, 0.0]])
    job.approach(tr.G0)
    assert names == ['05_approach', '05_retry0']


def test_approach_blocked_twice_stops(tr):
    """다시 들어가도 막히면 24 mm 위로 빠지고 APPROACH_BLOCKED(접시를 건드리지 않음)."""
    job, names = _approach_job(tr, [[3.2, 3.6], [3.3, 3.5]])
    with pytest.raises(tr.Stop, match='APPROACH_BLOCKED'):
        job.approach(tr.G0)
    assert names == ['05_approach', '05_retry0', 'abort_up']


def test_approach_normal_no_retry(tr):
    job, names = _approach_job(tr, [[0.4, 0.0]])
    job.approach(tr.G0)
    assert names == ['05_approach']


# ---- [수정 2026-12-21] MOTION_REST: 0 자세 대기(사용자: 관측 자세에 계속 서 있지 말고) ----

def _rest_job(tr, start, grip=100):
    r, fake = _runner(start)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    names = []
    job.log = lambda **k: names.append(k.get('name')) if k.get('step') == 'move' else None
    job.grip_value = lambda: grip
    return job, fake, names


def test_rest_from_tray_obs_straightens_then_turns(tr):
    job, fake, names = _rest_job(tr, M.POSE_TRAY_OBS)
    job.rest()
    assert names[0].startswith('rest_up') and 'rest' in names[-1]
    assert not any('p11' in n or 'lift' in n for n in names)
    assert np.allclose(fake.get_angles(), M.POSE_REST, atol=0.05)


def test_rest_from_abort_up_lifts_then_pose11(tr):
    # C0005 10:52 실물 abort_up 자세(명령값으로 읽은 값)
    job, fake, names = _rest_job(tr, [37.7, -72.86, -58.53, 44.64, 1.31, -7.47])
    route = [n for n, _ in job.rest_route(np.array([37.7, -72.86, -58.53, 44.64, 1.31, -7.47]))]
    assert route[0].startswith('rest_lift') and 'rest_p11' in route and route[-2:] == ['rest_up', 'rest']
    job.rest()
    assert np.allclose(fake.get_angles(), M.POSE_REST, atol=0.05)


def test_rest_from_pose_obs_goes_via_pose11(tr):
    job, fake, names = _rest_job(tr, M.POSE_OBS)
    route = [n for n, _ in job.rest_route(np.array(M.POSE_OBS))]
    assert route == ['rest_p11', 'rest_up', 'rest']


def test_rest_at_zero_does_not_move(tr):
    start = [104.23, 0.08, -1.05, -0.96, -0.35, -122.43]   # [수정 2026-12-23] 새 0 자세(쟁반 관측 자세에서 곧바로 선 자세) 실물 도착 값
    job, fake, names = _rest_job(tr, start)
    job.rest()
    assert names == [] and np.allclose(fake.get_angles(), start)


def test_rest_refuses_when_holding_plate(tr):
    job, fake, names = _rest_job(tr, M.POSE_TRAY_OBS, grip=30)
    with pytest.raises(tr.Stop, match='REST_HOLDING_PLATE'):
        job.rest()
    assert names == [] and np.allclose(fake.get_angles(), M.POSE_TRAY_OBS)


def test_rest_unknown_start_stops(tr):
    job, fake, names = _rest_job(tr, [60.0, -60.0, -60.0, 30.0, 0.0, 0.0])
    with pytest.raises(tr.Stop, match='REST_START_UNKNOWN'):
        job.rest()
    assert names == []


# ---- [수정 2026-12-21] 바닥 파란 테이프 거르기 + 쟁반 홈 두 개 중 하나 고르기 ----

def _blue_img():
    cv2 = pytest.importorskip('cv2')
    img = np.full((480, 640, 3), 200, np.uint8)
    return cv2, img


BLUE = (200, 60, 0)   # BGR: HSV 색상 약 110, 채도·밝기 충분


def test_groove_skips_filled_tape():
    # 12:36 po0: 테이프(속 찬 띠)를 홈으로 잡음 → 속 찬 것은 후보에서 뺌. 테이프가 테두리보다 넓어도 테두리를 고름
    cv2, img = _blue_img()
    cv2.rectangle(img, (60, 100), (180, 220), BLUE, 10)          # 홈 테두리(속 빈)
    cv2.rectangle(img, (40, 330), (440, 400), BLUE, -1)          # 바닥 테이프(속 찬 띠)
    gs = arm_vision.grooves(img)
    assert len(gs) == 1 and gs[0]['ok']
    g = arm_vision.groove(img)
    assert abs(g['c'][0] - 120) < 3 and abs(g['c'][1] - 160) < 3


def test_groove_near_picks_closer_outline():
    # 쟁반 홈 테두리 두 개: near 가 없으면 넓은 것, 있으면 가까운 것
    cv2, img = _blue_img()
    cv2.rectangle(img, (40, 100), (160, 220), BLUE, 10)
    cv2.rectangle(img, (300, 90), (440, 230), BLUE, 10)          # 조금 더 큼
    assert arm_vision.groove(img)['c'][0] > 300
    assert arm_vision.groove(img, near=(100, 160))['c'][0] < 160
    assert len(arm_vision.grooves(img)) == 2


def test_groove_outline_cut_at_edge_kept_tape_at_edge_dropped():
    # 화면 끝에 잘린 테두리는 partial 후보로 남고, 화면 끝에 잘린 테이프는 빠짐
    cv2, img = _blue_img()
    cv2.rectangle(img, (-80, 260), (120, 460), BLUE, 18)         # 왼쪽 끝에 잘린 테두리
    cv2.rectangle(img, (420, -10), (500, 200), BLUE, -1)         # 위쪽 끝에 잘린 테이프
    gs = arm_vision.grooves(img)
    assert len(gs) == 1 and not gs[0]['ok'] and gs[0]['box'][0] == 0


def _plan_job(tr, monkeypatch, looks, dxys):
    """tray_plan 만 돌리는 가짜: looks = 반복마다 groove_look 결과, dxys = 홈 중심 x → 이번 이동 dxy."""
    r, _ = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    logs = []
    job.log = lambda **k: logs.append(k)
    job.goto_po = lambda qo, it: None
    job.seen_shift = lambda qo, d: np.zeros(2)
    seq = list(looks)
    job.groove_look = lambda tag, n=3, near=None: seq.pop(0)
    job.groove_dxy = lambda g, d: (np.array(dxys[g['c'][0]], float), np.zeros(2), np.eye(2), np.zeros(2))
    monkeypatch.setattr(tr, '_ikT', lambda t, seed, what: np.zeros(6))
    monkeypatch.setattr(tr, 'place_qs', lambda dxy, dyaw, z: dict(place=0, pre=0, down=[]))
    monkeypatch.setitem(tr.TR, 'start_dxy', [-16.0, 0.0])
    return job, logs


def _g(x, others=()):
    return dict(c=[x, 220.0], ang=2.9, side=220.0, n=3, others=list(others))


def test_tray_plan_switches_to_other_groove_when_far(tr, monkeypatch):
    monkeypatch.setitem(tr.TR, 'max_mm', 70.0)   # [수정 2026-12-23] 실제 한도(110)와 따로, 한도 밖일 때의 순서만 봄
    # 가까운 홈 A 가 한계(70 mm) 밖이면 같은 사진의 다른 홈 B 로 바꿔 거기에 놓음
    b = dict(c=[600.0, 220.0], ang=2.9, side=220.0, n=1)
    job, logs = _plan_job(tr, monkeypatch, [_g(300.0, [b]), _g(320.0)],
                          {300.0: (-80.0, 0.0), 600.0: (-10.0, 0.0), 320.0: (0.5, 0.0)})
    pl = job.tray_plan()
    assert np.allclose(pl['dxy'], [-25.5, 0.0])
    # [수정 2026-12-22] 첫 사진에서 놓을 수 있는 홈만 후보로 남기므로 groove_random 이 B 하나만 두고 고름
    picks = [k for k in logs if k['step'] == 'groove_random']
    assert len(picks) == 1 and picks[0]['seen'] == 2
    assert [list(c) for c in picks[0]['can']] == [[600.0, 220.0]] and list(picks[0]['pick']) == [600.0, 220.0]


def test_tray_plan_picks_any_reachable_groove(tr, monkeypatch):
    """[수정 2026-12-22] 사용자: 두 홈에 다 놓을 수 있으면 무작위로 하나, 하나만 닿으면 그 홈."""
    b = dict(c=[600.0, 220.0], ang=2.9, side=220.0, n=1)
    got = set()
    for k in (0, 1):
        monkeypatch.setattr(tr.random, 'randrange', lambda n, k=k: k if n == 2 else 0)
        job, logs = _plan_job(tr, monkeypatch, [_g(300.0, [b]), _g(320.0)],
                              {300.0: (5.0, 0.0), 600.0: (40.0, 0.0), 320.0: (0.5, 0.0)})
        (tr.STATE / 'tray_last.json').unlink(missing_ok=True)   # 앞 반복이 남긴 시작 위치를 쓰지 않게
        got.add(round(float(job.tray_plan()['dxy'][0]), 1))
        assert [x['step'] for x in logs].count('groove_random') == 1
    assert got == {-10.5, 24.5}


def test_tray_plan_both_grooves_far_stops(tr, monkeypatch):
    monkeypatch.setitem(tr.TR, 'max_mm', 70.0)   # [수정 2026-12-23] 실제 한도(110)와 따로, 한도 밖일 때의 순서만 봄
    b = dict(c=[600.0, 220.0], ang=2.9, side=220.0, n=1)
    job, logs = _plan_job(tr, monkeypatch, [_g(300.0, [b])], {300.0: (-80.0, 0.0), 600.0: (-70.0, 0.0)})
    with pytest.raises(tr.Stop, match='GROOVE_TOO_FAR'):
        job.tray_plan()
    assert 'groove_switch' not in [k['step'] for k in logs]


# ---- [수정 2026-12-21] J1 한 방향 접근(유격 시험 aa1f_backlash.md, 사용자 OK) ----

def test_push_overshoot_reenters_from_below(tr):
    """J1 이 목표를 넘어 섰으면(+0.46°, 14:57 실물) 더 밀지 않고 목표 앞 pre 도로 물렀다가 다시 들어감."""
    q = np.zeros(6)
    goal = q + tr.BIAS
    over, ok = goal.copy(), goal.copy()
    over[0] += 0.46
    ok[0] -= 0.2
    job, sent = _push_job(tr, [over, ok])
    job.push('05_approach', q)
    pre = float(tr.GR['uni']['pre'])
    assert len(sent) == 2
    assert np.isclose(sent[0][0], goal[0] - pre) and np.isclose(sent[1][0], goal[0])
    assert np.allclose(sent[0][1:], goal[1:])


def test_push_1457_sequence_ends_from_below(tr):
    """14:57 실물 순서: 덜 감 2.97 → 밀기 → 넘침 1.69 → 물렀다 다시 들어감 → 덜 감 0.59 → 위로 밀어 맞춤."""
    q = np.zeros(6)
    goal = q + tr.BIAS
    r1, r2, r3 = goal.copy(), goal.copy(), goal.copy()
    r1[0] -= 2.97
    r2[0] += 1.69
    r3[0] -= 0.59
    job, sent = _push_job(tr, [r1, r2, r3, r3, goal])   # 다시 들어간 뒤 기록용으로 한 번 더 읽음
    short = job.push('05_approach', q)
    pre = float(tr.GR['uni']['pre'])
    assert np.isclose(sent[0][0], goal[0] + 2.97)          # 처음엔 예전처럼 덜 간 만큼 밂
    assert np.isclose(sent[1][0], goal[0] - pre)           # 넘치자 목표 앞으로 물러남
    assert np.isclose(sent[2][0], goal[0])                 # 목표로 다시 들어감
    assert np.isclose(sent[3][0], goal[0] + 0.59)          # 덜 간 것은 위로(같은 방향) 밂
    assert abs(short[0]) <= tr.GR['push_tol']


def test_push_without_uni_keeps_old_behaviour(tr, monkeypatch):
    """calib 에 uni 가 없으면 예전 push 그대로(넘쳐도 되밀기만)."""
    monkeypatch.setitem(tr.GR, 'uni', {})
    q = np.zeros(6)
    goal = q + tr.BIAS
    over = goal.copy()
    over[0] += 0.46
    job, sent = _push_job(tr, [over, goal])
    job.push('05_approach', q)
    assert len(sent) == 1 and np.isclose(sent[0][0], goal[0] - 0.46)


def test_first_arrival_stops_short_on_safe_side(tr):
    """첫 도착은 J1 을 목표 앞 first_back 도(테두리가 화면 안에 남는 쪽)에 세우고 그 자리 기준으로 밂."""
    job, names = _approach_job(tr, [[0.1, 0.0]])
    calls, pushed = [], []
    job.moves = lambda name, *qs, **k: calls.append((name, [np.array(x, float) for x in qs]))
    job.push = lambda name, q, joints=None: (pushed.append(np.array(q, float)), np.array([0.1, 0.0]))[1]
    qi = tr.G0.copy()
    job.approach(qi)
    back = float(tr.GR['uni']['first_back'])
    assert np.isclose(calls[0][1][-1][0], qi[0] - back) and np.allclose(calls[0][1][-1][1:], qi[1:])
    assert np.isclose(pushed[0][0], qi[0] - back)


# [수정 2026-12-21] aa1f 이송도 공통 구동부와 같은 규칙: 목표에서 먼 채 멈추면 마지막 명령을 1번 다시 보냄
def _settle_job(tr, drops):
    r, fake = _runner(M.POSE_TRAY_OBS)
    r.resend_no_start = r.cfg['resend_no_start']
    r.stall_resend = r.cfg['stall_resend']
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    logs = []
    job.log = lambda **k: logs.append(k)
    real = fake.stream_angles
    left = [drops]

    def stream(target, speed):
        if left[0] > 0:   # 팔이 명령을 놓친 것처럼(기록만)
            left[0] -= 1
            fake.log.append(('dropped', list(target), speed))
            return None
        return real(target, speed)
    fake.stream_angles = stream
    return job, fake, logs


def test_settle_resends_once_when_no_start(tr):
    job, fake, logs = _settle_job(tr, 1)
    goal = np.array(M.POSE_TRAY_OBS, float) + np.array([3.0, 0, 0, 0, 0, 0])
    job._send(goal, 20)
    qa = job.settle(goal)
    assert qa is not None and np.max(np.abs(qa - goal)) < 1.0
    assert [k['kind'] for k in logs if k.get('step') == 'resend'] == ['no_start']


# [추가 2026-12-23] 재생 끝의 느린 속도로 멈춘 이동은 보통 속도로 다시 보냄
def test_settle_resend_uses_normal_speed(tr):
    job, fake, logs = _settle_job(tr, 1)
    goal = np.array(M.POSE_TRAY_OBS, float) + np.array([3.0, 0, 0, 0, 0, 0])
    sent = []
    stream = fake.stream_angles
    fake.stream_angles = lambda q, v: (sent.append(v), stream(q, v))[1]
    job._send(goal, 4)
    job.settle(goal)
    assert sent == [4, M.SPEED]


# [추가 2026-12-23] 도착 기준: 접시 관측 자세만 8°, 나머지 이동은 4°
def test_miss_limit_only_relaxed_for_plate_obs(tr):
    job, fake, logs = _settle_job(tr, 0)
    start = np.array(M.POSE_TRAY_OBS, float) - tr.BIAS
    goal = start + np.array([3.0, 0, 0, 0, 0, 0])
    job.play = lambda pts, T, sp, fast=1.0: pts[-1] - np.array([5.0, 0, 0, 0, 0, 0])
    with pytest.raises(tr.Stop, match='MOVE_NOT_REACHED'):
        job.moves('x', goal, one=True)
    job.moves('04_obs', goal, one=True, miss_max=tr.OBS_MISS_MAX)
    job.play = lambda pts, T, sp, fast=1.0: pts[-1] - np.array([8.5, 0, 0, 0, 0, 0])
    with pytest.raises(tr.Stop, match='MOVE_NOT_REACHED'):
        job.moves('04_obs', goal, one=True, miss_max=tr.OBS_MISS_MAX)


def test_settle_resend_only_once(tr):
    job, fake, logs = _settle_job(tr, 2)
    goal = np.array(M.POSE_TRAY_OBS, float) + np.array([3.0, 0, 0, 0, 0, 0])
    job._send(goal, 20)
    qa = job.settle(goal)
    assert qa is not None and np.max(np.abs(qa - goal)) > 2.0   # 두 번째도 놓쳐 그 자리
    assert len([k for k in logs if k.get('step') == 'resend']) == 1


def test_settle_no_resend_when_flag_off(tr):
    job, fake, logs = _settle_job(tr, 1)
    job.r.resend_no_start = False
    goal = np.array(M.POSE_TRAY_OBS, float) + np.array([3.0, 0, 0, 0, 0, 0])
    job._send(goal, 20)
    qa = job.settle(goal)
    assert np.max(np.abs(qa - goal)) > 2.0
    assert not [k for k in logs if k.get('step') == 'resend']


def test_settle_skips_resend_on_error(tr):
    job, fake, logs = _settle_job(tr, 1)
    goal = np.array(M.POSE_TRAY_OBS, float) + np.array([3.0, 0, 0, 0, 0, 0])
    job._send(goal, 20)
    fake.error_code = 19
    qa = job.settle(goal)
    assert np.max(np.abs(qa - goal)) > 2.0
    assert [k['step'] for k in logs if k.get('step', '').startswith('resend')] == ['resend_skip']


# ---- [신규 2026-12-22] 각도 맞춤·정답 위치·관측 사진에서 홈 고르기·놓기 확인(place_1·place_2 실물 값) ----

DATA = os.path.join(os.path.dirname(__file__), 'data')
Q_BEFORE = [104.32, 66.88, -127.96, 14.15, -0.35, -122.43]   # place_2 놓기 전 관측 사진 때 읽은 관절
Q_AFTER = [104.23, 66.79, -128.14, 14.23, -0.35, -122.34]    # 놓은 뒤


def _near(top_deg, right_deg):
    """근접 사진의 위·오른쪽 테두리 각도(도)만 있는 접시 검출 결과."""
    return dict(top=[np.tan(np.radians(top_deg)), 190.0], right=[np.tan(np.radians(right_deg)), 505.0])


def _bare(tr):
    job = tr.Transfer(_runner(M.POSE_TRAY_OBS)[0], lambda: False, lambda n, p: None, arm_vision)
    job.logs = []
    job.log = lambda **k: job.logs.append(k)
    return job


def test_near_turn_from_photos(tr, monkeypatch):
    """정답 사진은 0, place_1(-0.42, -5.99)은 -2.0°, place_2(1.58, -8.17)는 +0.1°. 카메라가 더 돌면 그만큼 뺌."""
    job = _bare(tr)
    monkeypatch.setattr(job, 'cam_rot', lambda: tr.GR['key_rot'])
    assert abs(job.near_turn(_near(*tr.GR['key_ang']))) < 0.01
    assert np.isclose(job.near_turn(_near(-0.42, -5.99)), -2.015, atol=0.01)
    assert np.isclose(job.near_turn(_near(1.58, -8.17)), 0.075, atol=0.01)
    monkeypatch.setattr(job, 'cam_rot', lambda: tr.GR['key_rot'] + 1.0)
    assert np.isclose(job.near_turn(_near(1.58, -8.17)), -0.925, atol=0.01)
    monkeypatch.delitem(tr.GR, 'key_ang')
    assert job.near_turn(_near(-0.42, -5.99)) == 0.0


@pytest.mark.parametrize('yaw', [8.0, -8.0])
def test_yaw_turns_tool_and_side_offset(tr, yaw):
    """집게를 yaw 만큼 돌려도 자리는 그대로, J6 만 같은 만큼 바뀌고, turned() 는 도구 축으로 잰 어긋남의 밑동 방향과 같음."""
    job = _bare(tr)
    job.gest, job.floor = tr.GZ0.copy(), 0.0
    q0 = job.at(tr.G0, [0, 0, 0])
    job.yaw = yaw
    q1 = job.at(tr.G0, [0, 0, 0])
    f0, f1 = tr.FK(q0), tr.FK(q1)
    assert np.allclose(f0[:3, 3], f1[:3, 3], atol=0.5)
    turn = (f1[:3, :3] @ f0[:3, :3].T)[:2, :2]        # 밑동에서 본 집게의 실제 회전
    assert np.allclose(job.turned([1.0, 0.0]), turn @ [1.0, 0.0], atol=0.02)
    assert np.isclose(abs(q1[5] - q0[5]), abs(yaw), atol=0.5)
    assert np.allclose(tr.R0 @ tr._rz(yaw), f1[:3, :3], atol=0.01)


def _grasp_job(tr, monkeypatch, looks, ang):
    """grasp_by_camera 만 돌리는 가짜: looks = 근접 사진마다 (e, 남은 각도)."""
    job = _bare(tr)
    seq = list(looks)
    job.moved = []
    for n in ('raw', 'cam_register', 'approach', 'push', 'via'):
        monkeypatch.setattr(job, n, lambda *a, **k: None)
    monkeypatch.setattr(job, 'moves', lambda name, *q, **k: job.moved.append((name, q[-1])))
    monkeypatch.setattr(job, 'observe', lambda: (tr.OBS_E.copy(), tr.D_LAST, ang, 'obs'))
    monkeypatch.setattr(job, 'actual_base', lambda q: q)
    monkeypatch.setattr(job, 'grip', lambda v: 30)

    def look(tag, h):
        e, job.near_yaw = seq.pop(0)
        return np.array(e, float)
    monkeypatch.setattr(job, 'look_above', look)
    return job


def test_grasp_goes_to_key_dxy(tr, monkeypatch):
    """정답 위치(key_dxy)면 바로 잡고, 0 이면 정답 쪽으로 0.8 배 옮김. 부호가 뒤집히면 반대로 감."""
    key = np.array(tr.GR['key_dxy'])
    ref = tr.REF['plaus']['angle_ref']
    job = _grasp_job(tr, monkeypatch, [(key, 0.0)], ref)
    job.grasp_by_camera()
    assert job.moved == [] and np.allclose(job.e_grip, key)
    job = _grasp_job(tr, monkeypatch, [((0.0, 0.0), 0.0), (key, 0.0)], ref)
    at, seen = job.at, []
    job.at = lambda q, d: (seen.append(np.array(d, float)), at(q, d))[1]
    job.grasp_by_camera()
    # e 가 정답보다 작으면(0 - key) 집게는 +0.8 key 만큼
    assert any(np.allclose(d, [*(0.8 * key), 0], atol=0.01) for d in seen)
    assert job.moved[0][0] == 'rearrive0'


def test_grasp_turns_by_plate_angle(tr, monkeypatch):
    """관측 각도만큼 돌리고 근접 사진에서 남은 각도를 더함. 손안 각도는 돌린 만큼 뺌. 한도를 넘으면 멈춤."""
    key, ref = tr.GR['key_dxy'], tr.REF['plaus']['angle_ref']
    job = _grasp_job(tr, monkeypatch, [(key, 3.0), (key, 0.0)], ref + 4.0)
    job.grasp_by_camera()
    assert np.isclose(job.yaw, 7.0) and np.isclose(job.ang_obs, ref - 3.0)
    job = _grasp_job(tr, monkeypatch, [(key, 0.0)], ref + tr.GR['yaw_max'] + 1.0)
    with pytest.raises(tr.Stop, match='PLATE_ROTATED'):
        job.grasp_by_camera()


def test_grasp_without_yaw_keys_keeps_old_behaviour(tr, monkeypatch):
    for k in ('yaw_max', 'yaw_tol', 'key_dxy', 'key_ang', 'key_rot'):
        monkeypatch.delitem(tr.GR, k)
    job = _grasp_job(tr, monkeypatch, [((0.0, 0.0), 9.0)], tr.REF['plaus']['angle_ref'] + 3.0)
    job.grasp_by_camera()
    assert job.yaw == 0.0 and job.moved == []


def test_far_xy_matches_measured_grooves(tr):
    """관측 사진 홈 px → 놓기 위치: 쟁반 위 사진으로 잰 값(오른쪽 [-9.3, -6.1], 왼쪽은 거기서 [-54.2, -9.9])과 3 mm 안."""
    q = np.array(Q_BEFORE) - tr.BIAS
    r, l_ = tr.far_xy(q, [368.9, 94.9]), tr.far_xy(q, [178.2, 83.7])
    assert np.linalg.norm(r - [-9.27, -6.06]) < 3 and np.linalg.norm(l_ - [-63.47, -15.96]) < 3
    # 카메라 기울기는 홈 모양에서 구한 약 15°(예전 값은 약 24° 로 잘못돼 접시 높이 시차가 y 로 샜음)
    rot, _ = tr.far_ray(q, None)
    assert 11 < np.degrees(np.arccos(-rot[2, 2])) < 19
    assert np.allclose(tr.far_px(q, r), [368.9, 94.9], atol=0.01)
    # 다른 자세(tray_left, J1 이 같고 J3·J4 가 다름)에서도
    q = np.array([104.15, 67.41, -127.0, 15.46, 0.43, -121.9]) - tr.BIAS
    assert np.linalg.norm(tr.far_xy(q, [390.0, 142.0]) - [-8.6, -6.2]) < 5


def _obs_job(tr, monkeypatch, after, pick):
    cv2 = pytest.importorskip('cv2')
    job = _bare(tr)
    img = cv2.imread(os.path.join(DATA, 'aa1f_place2_before.jpg'))
    job.obs0 = dict(img=img, gs=[g for g in arm_vision.grooves(img) if g['ok']], q=np.array(Q_BEFORE) - tr.BIAS)
    monkeypatch.setattr(job, 'choose', lambda xy: int((np.argmax if pick == 'R' else np.argmin)([p[0] for p in xy])))
    job.start = job.far_groove()
    monkeypatch.setattr(job, 'snap', lambda tag: after)
    monkeypatch.setattr(job, 'read', lambda: np.array(Q_AFTER))
    return job


def _after():
    return pytest.importorskip('cv2').imread(os.path.join(DATA, 'aa1f_place2_after.jpg'))


def test_far_groove_sees_both_and_starts_above_pick(tr, monkeypatch):
    """place_2: 관측 사진에서 두 홈이 다 후보. 왼쪽을 고르면 왼쪽 홈 위에서 시작(place_2 는 오른쪽으로 갔음)."""
    a, b = (_obs_job(tr, monkeypatch, None, p) for p in 'RL')
    assert len(a.logs[0]['can']) == 2
    assert np.allclose(a.start, [-9.3, -6.1], atol=3) and np.allclose(b.start, [-63.5, -16.0], atol=3)


def test_tray_plan_starts_at_far_pick(tr, monkeypatch):
    """관측 사진에서 골랐으면 지난 기록·start_dxy 대신 거기서 시작하고 첫 사진에서 다시 고르지 않음."""
    job, logs = _plan_job(tr, monkeypatch, [_g(320.0, [dict(c=[600.0, 220.0], ang=2.9, side=220.0, n=1)])],
                          {320.0: (0.5, 0.0), 600.0: (40.0, 0.0)})
    (tr.STATE / 'tray_last.json').write_text('{"dxy": [30.0, 0.0]}')
    job.far_groove = lambda: np.array([-60.0, -16.0])
    assert np.allclose(job.tray_plan()['dxy'], [-59.5, -16.0])
    assert 'groove_random' not in [k['step'] for k in logs]


def test_place_check_obs_judges_by_distance_not_blue(tr, monkeypatch):
    """[수정 2026-12-23] 사용자가 잘 들어갔다고 확인한 접시(14:36 오른쪽, 파란 비율 0.30)는 합격. 홈에서 5 mm 벗어난 것이면 불합격."""
    img = pytest.importorskip('cv2').imread(os.path.join(DATA, 'aa1f_seated_after.jpg'))
    job = _obs_job(tr, monkeypatch, _after(), 'R')
    q = np.array([104.23, 66.79, -128.14, 14.15, -0.26, -122.34]) - tr.BIAS
    monkeypatch.setattr(job, 'snap', lambda tag: img)
    monkeypatch.setattr(job, 'read', lambda: q + tr.BIAS)
    c = np.mean(arm_vision.plate_quads(img)[-1], 0)
    f = tr.TR['far']
    xy = tr.far_ray(q, c, f['z'] + f['rim_h'])[:2] - tr.P16_XYZ[:2] - np.array(f['c'])
    job.obs0['gs'] = [job.obs0['pick']]                  # 남은 홈으로 고치는 것 없이 봄
    for off, ok in ((2.0, True), (5.0, False)):          # 홈 여유 4 mm: 2 mm 까지는 들어간 채로 움직일 수 있음
        job.obs0['xy'] = xy + [off, 0.0]
        job.place_check_obs()
        assert (job.place_fail is None) is ok, job.place_fail
    assert job.place_fail.startswith('PLACE_CHECK_NOT_SEATED')


def _tray_photo(tr, q, grooves):
    """그 관절에서 보일 쟁반(흰 바탕에 파란 홈 테두리)."""
    cv2 = pytest.importorskip('cv2')
    img = np.full((480, 640, 3), 225, np.uint8)
    for g in grooves:
        box = [tr.far_px(q, np.asarray(g) + d) for d in ([-16, -16], [16, -16], [16, 16], [-16, 16])]
        cv2.polylines(img, [np.round(box).astype(np.int32)], True, (200, 80, 20), 5)
    return img


@pytest.mark.parametrize('shift, moves', [((0.0, 0.0), True), ((25.0, 20.0), False), ((-60.0, 0.0), None)])
def test_center_tray_moves_only_as_much_as_needed(tr, monkeypatch, shift, moves):
    """홈이 사진 끝에 가까우면(14:52 자리) 조금 옮겨 다시 보고, 충분하면 안 움직임. 너무 멀면 멀리 따라가지 않음."""
    job = tr.Transfer(_runner(M.POSE_TRAY_OBS)[0], lambda: False, lambda n, p: None, arm_vision)
    gs = [np.array(g) + shift for g in ([-45.7, -15.9], [-97.6, -27.4])]
    now = dict(q=np.array(M.POSE_TRAY_OBS, float) - tr.BIAS)
    monkeypatch.setattr(job, 'raw', lambda name, q, **k: now.update(q=np.asarray(q, float) - tr.BIAS))
    monkeypatch.setattr(job, 'read', lambda: now['q'] + tr.BIAS)
    monkeypatch.setattr(job, 'pause', lambda s: None)
    monkeypatch.setattr(job, 'snap', lambda tag: _tray_photo(tr, now['q'], gs))
    img = job.snap('')
    job.obs0 = dict(img=img, gs=[g for g in arm_vision.grooves(img) if tr.whole(g)], q=now['q'].copy())
    job.center_tray()
    dq = np.abs(now['q'] + tr.BIAS - M.POSE_TRAY_OBS).max()
    assert dq <= tr.TR['far']['view_max_deg']
    if moves is None:
        return
    assert (job.view is not None) == moves and (dq > 0.1) == moves
    b = np.array([g['box'] for g in job.obs0['gs']])
    assert len(b) == 2 and b[:, :2].min() >= tr.TR['far']['view_px'] - 6


def test_place_check_obs_wrong_groove_and_no_plate(tr, monkeypatch):
    """왼쪽을 골랐는데 접시가 오른쪽에 있으면 불합격, 접시가 없으면 NO_PLATE."""
    job = _obs_job(tr, monkeypatch, _after(), 'L')
    job.place_check_obs()
    assert job.place_fail == 'PLACE_CHECK_NO_PLATE'
    job = _obs_job(tr, monkeypatch, None, 'R')
    monkeypatch.setattr(job, 'snap', lambda tag: job.obs0['img'])
    job.place_check_obs()
    assert job.place_fail == 'PLACE_CHECK_NO_PLATE'


def test_push_reenter_does_not_use_up_pushes(tr):
    """place_1 실물: 되물림 두 번 뒤 J1 이 0.96° 덜 간 채 끝났음. 되물림은 밀기 횟수에서 빼 끝까지 밂."""
    q = np.zeros(6)
    goal = q + tr.BIAS
    over, low = goal.copy(), goal.copy()
    over[0] += 1.0
    low[0] -= 0.96
    # 읽는 순서: 넘침 → (되물림 기록) → 덜 감 → 밀었더니 넘침 → (기록) → 덜 감 → 밀어서 맞음
    job, _ = _push_job(tr, [over, low, low, over, low, low, goal])
    assert abs(job.push('10_preplace', q)[0]) <= tr.GR['push_tol']


def _place_job(tr, monkeypatch, e, cam_rot=None):
    """place_by_camera 의 놓기 목표만 봄. place_2 의 홈(tray_plan) 값."""
    job = _bare(tr)
    job.e_grip, job.ang_obs, got = np.array(e, float), 2.0, []
    job.pl = dict(dxy=np.array([-9.275, -6.058]), acc=np.array([-8.52, -6.73]), d_g=134.2, z_rel=118.0, qo=None,
                  g0=dict(c=[211.1, 259.3], ang=-2.53))
    monkeypatch.setattr(job, 'cam_rot', lambda: tr.GR['key_rot'] if cam_rot is None else cam_rot)

    def stop(dxy, dyaw, z):
        assert z == 118.0 + tr.TR['open_up']         # 놓을 자리보다 3 mm 위에서 엶
        got.extend([np.array(dxy, float), dyaw])
        raise tr.Stop('여기까지')
    monkeypatch.setattr(tr, 'place_qs', stop)
    with pytest.raises(tr.Stop, match='여기까지'):
        job.place_by_camera()
    return got


def test_place_target_moves_to_seated_side(tr, monkeypatch):
    """place_2 는 [8.89, 4.83], -1.28° 에 놓아 다른 홈 쪽(-x)으로 1.9 mm, -2.3° 틀어져 걸침 → +x, + 각도로 옮겨야 함."""
    dxy, dyaw = _place_job(tr, monkeypatch, [1.468, -4.393])
    assert 0.2 < dxy[0] - 8.89 < 2.0 and abs(dxy[1] - 4.83) < 1.5
    assert 1.0 < dyaw - (-1.28) < 3.0
    # place_5 는 홈에서 x +20.2 에 놓아 바깥쪽(+x)으로 1.7 mm 지나침 → 그보다 덜 가야 함
    assert 18.0 < dxy[0] - (-9.275) < 19.5


def test_place_target_ignores_offset_removed_by_closing(tr, monkeypatch):
    """닫히는 쪽 어긋남(e_y)은 집게가 없애므로 목표가 그대로, 옆 어긋남(e_x)은 같은 만큼(base +y) 옮김. 카메라가 돌면 각도에서 뺌."""
    kx, ky = tr.GR['key_dxy']
    a, ang = _place_job(tr, monkeypatch, [kx, ky])
    b, _ = _place_job(tr, monkeypatch, [kx, ky + 2.0])
    c, _ = _place_job(tr, monkeypatch, [kx + 1.0, ky])
    assert np.allclose(a, b) and np.allclose(c - a, [0.0, 1.0])
    _, turned = _place_job(tr, monkeypatch, [kx, ky], cam_rot=tr.GR['key_rot'] + 1.0)
    assert np.isclose(turned, ang - 1.0)


def test_place_target_without_hold_keeps_old_formula(tr, monkeypatch):
    monkeypatch.delitem(tr.TR, 'hold')
    a, _ = _place_job(tr, monkeypatch, [1.468, -4.393])
    b, _ = _place_job(tr, monkeypatch, [1.468, -2.393])
    assert np.allclose(b - a, [-2.0, 0.0])          # 예전에는 e_y 를 그대로 더함


def test_place5_cut_groove_still_a_choice(tr):
    """place_5: 왼쪽 홈 위쪽이 사진 끝에 닿아 후보가 하나뿐이었음 → 거의 다 보이면 후보, 많이 잘린 것은 아님."""
    g = dict(ok=False, area=14000, wh=[128.0, 117.0])
    assert tr.whole(g) and tr.whole(dict(g, ok=True, wh=[10, 100]))
    assert not tr.whole(dict(g, wh=[128.0, 80.0])) and not tr.whole(dict(g, area=3000))


# ---- [신규 2026-12-22] 이동 1.7배, 잡고 들기·놓고 올라오기 시작은 그대로 ----

def test_play_time_per_segment(tr):
    p = [np.zeros(6), np.r_[30.0, np.zeros(5)], np.r_[90.0, np.zeros(5)]]
    assert np.isclose(tr._play_T(p, 1.0), 1.875 * 3)
    assert np.isclose(tr._play_T(p, 1.7), tr._play_T(p, 1.0) / 1.7)
    assert np.isclose(tr._play_T(p, [1.0, 2.0]), 1.875 * 2)      # 30/1 + 60/2 = 60


def test_speed_up_keeps_grasp_and_place_ends(tr, monkeypatch):
    """접시를 든 이동은 2.5배(한도), 들기 첫 30 mm 만 느리게. 내려놓기 0.55·놓고 올라오기 1.0·접시로 다가가기 1.0 은 그대로."""
    r, _ = _runner(M.POSE_TRAY_OBS)
    job = tr.Transfer(r, lambda: False, lambda n, p: None)
    got = []
    monkeypatch.setattr(job, 'play', lambda pts, T, speed, fast=1.0: (got.append((list(np.atleast_1d(fast)), speed)), pts[-1])[1])
    job.via('07_lift30', np.array(M.POSE_11) - tr.BIAS, fast=M.LIFT)
    job.moveJ(M.POSE_24, carry=True)
    monkeypatch.setattr(job, 'read', lambda: np.array(M.POSE_11) - 5)
    job.moves('10_preplace', np.array(M.POSE_24) - tr.BIAS + 5, one=True, fast=M.CARRY_FAST)
    assert got == [([M.LIFT, 2.5, 2.5], 50)]
    assert M.FAST == 1.7 and M.LIFT < M.CARRY and M.UP == 1.0


# ---- [신규 2026-12-23] 접시 개수에 따라 옮기기 ----

Q_TWO = [22.41, -48.69, -64.16, 24.69, 2.1, -22.67]     # aa1f_two_plates.jpg 를 찍은 관절값(12-23 13:08 실물)


def _two_img():
    return pytest.importorskip('cv2').imread(os.path.join(DATA, 'aa1f_two_plates.jpg'))


def _two_job(tr, monkeypatch, img):
    job = _bare(tr)
    monkeypatch.setattr(job, 'snap', lambda tag: img)
    monkeypatch.setattr(job, 'read', lambda: np.array(Q_TWO))
    return job


@pytest.mark.parametrize('job, side', [('transfer_plate', 'left'), ('transfer_plate2', 'right')])
def test_transfer_moves_one_plate_to_given_groove(tr, monkeypatch, job, side):
    """[수정 2026-12-23] 결정 12: 한 번에 한 개, 홈은 작업 이름이 정함. 든 채 시작하면 그리퍼를 열지 않고 홈만 다시 봄."""
    for held in (False, True):
        calls = []

        class Rec:
            def __getattr__(self, name):
                def f(*a, **k):
                    calls.append((name, a[0]) if name.startswith('find') else name)
                    return held if name == 'holding' else None
                return f

            def again(self, step, back):
                step()

        monkeypatch.setattr(tr, 'run', lambda r, c, f, steps: steps(Rec()))
        joint_motion.tracks_for(joint_motion.TRANSFER_ARM)[job](None, None, None)
        want = ([('find_groove_held', side)] if held else
                [('find_groove', side), 'moveJ', 'moveJ', 'gripper_open', 'grasp_first'])
        assert calls == ['holding'] + want + ['deliver', 'home', 'rest']


def _hide(img, *which):
    """실물 사진에서 접시를 가림(0 = 뒤, 1 = 원래 자리)."""
    img = img.copy()
    qs = arm_vision.plate_quads(img)
    for k in which:
        x0, y0, x1, y1 = [int(v) for v in (*qs[k].min(0), *qs[k].max(0))]
        img[max(0, y0 - 12):y1 + 13, max(0, x0 - 12):x1 + 13] = 215
    return img


def test_look_plates_counts_and_measures(tr, monkeypatch):
    """실물 사진: 두 개면 뒤 접시는 앞 접시에서 [5, -39] mm, 12° 틀어짐. 하나만 두면 어느 자리인지 알고, 없으면 none."""
    img = _two_img()
    kind, m = _two_job(tr, monkeypatch, img).look_plates()
    assert kind == 'both' and np.allclose(m[:2], [5.1, -39.1], atol=1.0) and np.isclose(m[2], -12.1, atol=1.0)
    assert _two_job(tr, monkeypatch, _hide(img, 0)).look_plates() == ('front', None)
    assert _two_job(tr, monkeypatch, _hide(img, 0, 1)).look_plates() == ('none', None)
    kind, one = _two_job(tr, monkeypatch, _hide(img, 1)).look_plates()
    assert kind == 'rear' and np.linalg.norm(one[:2] - (_two_job(tr, monkeypatch, img).front_xy() + [5.0, -46.0])) < 5


def test_look_plates_unclear_does_not_grasp(tr, monkeypatch):
    """사진마다 개수가 다르면 멈춤. 한 장만 하나로 보인 것(14:55 실물)은 두 개."""
    img = _two_img()
    one = _hide(img, 0)
    job = _two_job(tr, monkeypatch, img)
    seq = iter([img, one, img, img])
    monkeypatch.setattr(job, 'snap', lambda tag: next(seq))
    assert job.look_plates()[0] == 'both'
    seq2 = iter([img, one, one, one])
    monkeypatch.setattr(job, 'snap', lambda tag: next(seq2))
    with pytest.raises(tr.Stop, match='PLATES_UNCLEAR'):
        job.look_plates()


def test_rear_yaw_turns_gripper_like_the_plate(tr, monkeypatch):
    """집게의 밑동 기준 회전이 두 접시의 밑동 기준 각도 차이와 같은 방향·크기. 부호가 틀리면 24° 어긋남."""
    q = np.array(Q_TWO) - tr.BIAS
    back, front = (tr.plate_pose(q, c, tr.GR['rear']['rim_z']) for c in arm_vision.plate_quads(_two_img()))
    job = _bare(tr)
    job.gest, job.floor = tr.GZ0.copy(), 0.0
    f0 = tr.FK(job.at(tr.G0, [0, 0, 0]))
    job.yaw = _two_job(tr, monkeypatch, _two_img()).look_plates()[1][2]
    turn = tr.FK(job.at(tr.G0, [0, 0, 0]))[:3, :3] @ f0[:3, :3].T
    assert np.isclose(np.degrees(np.arctan2(turn[1, 0], turn[0, 0])), back[1] - front[1], atol=1.5)


def _first_job(tr, monkeypatch, kind, m, looks=1, reg=None):
    """grasp_first 용: 거치대 자세 2 에서 기준 각도의 접시가 보이고(뒤 접시뿐이면 안 보임), 거치대 자세 1 의 결과는 kind, m."""
    ref = tr.REF['plaus']['angle_ref']
    job = _grasp_job(tr, monkeypatch, [(tr.GR['key_dxy'], 0.0)] * looks, ref)
    calls = []
    e = np.array(tr.REF['plaus']['center'], float)
    monkeypatch.setattr(job, 'stable_look', lambda tag, n: None if kind in ('rear', 'none') else (e, tr.D_LAST, ref))
    monkeypatch.setattr(job, 'look_plates', lambda: (kind, m))
    monkeypatch.setattr(job, 'rest', lambda: calls.append('rest'))
    if reg:
        def bad():
            raise tr.Stop(reg)
        monkeypatch.setattr(job, 'cam_register', bad)
        monkeypatch.setattr(job, 'last_cam', lambda why: calls.append('last_cam'))
    return job, calls


def test_grasp_first_both_front_rear(tr, monkeypatch):
    """두 개면 앞 접시 자리 + 두 접시 차이, 앞만 있으면 앞 접시, 뒤만 있으면 사진에서 계산한 자리. 큰 각도는 뒤 접시에서만."""
    job, _ = _first_job(tr, monkeypatch, 'front', None)
    job.grasp_first()
    front = job.gest.copy()
    assert np.allclose(front[:2], job.front_xy()) and job.yaw == 0.0
    job, _ = _first_job(tr, monkeypatch, 'both', np.array([5.0, -39.0, -12.0]))
    job.grasp_first()
    assert np.allclose(job.gest - front, [5.0, -39.0, tr.GR['rear']['up_mm']]) and np.isclose(job.yaw, -12.0)
    assert job.yaw_max == tr.GR['yaw_max']
    for reg in (None, 'CAM_REG_FAIL 0.6'):
        job, calls = _first_job(tr, monkeypatch, 'rear', np.array([246.0, 65.0, 10.0]), reg=reg)
        job.grasp_first()
        assert np.allclose(job.gest[:2], [246.0, 65.0]) and np.isclose(job.yaw, 10.0 - tr.REF['plaus']['angle_ref'])
        assert calls == (['last_cam'] if reg else [])
    job, _ = _first_job(tr, monkeypatch, 'both', np.array([5.0, -39.0, -(tr.GR['rear']['yaw_max'] + 1)]), looks=0)
    with pytest.raises(tr.Stop, match='PLATE_ROTATED'):
        job.grasp_first()
    assert job.yaw_max == tr.GR['yaw_max']


def test_grasp_first_no_plate_stops(tr, monkeypatch):
    """접시가 없으면 잡지 않고 멈춤(0 자세는 stopped 가)."""
    job, calls = _first_job(tr, monkeypatch, 'none', None, looks=0, reg='CAM_REG_FAIL 0.6')
    with pytest.raises(tr.Stop, match='PLATE_NOT_SEEN'):
        job.grasp_first()
    assert calls == [] and job.held.get()['holding'] is None


def test_rest_from_two_plate_poses(tr):
    """거치대 자세 1 과 뒤 접시 위(집게가 12° 돌아간 채)에서도 0 자세로 돌아옴. 오늘 거치대 자세 1 에서 REST 가 거절됐음."""
    job, _, _ = _rest_job(tr, M.POSE_OBS1)
    assert [n for n, _ in job.rest_route(np.array(Q_TWO))] == ['rest_p11', 'rest_up', 'rest']
    route = [n for n, _ in job.rest_route(np.array([27.8, -68.0, -63.6, 48.3, 1.1, -29.0]))]
    assert route[0].startswith('rest_lift') and route[-3:] == ['rest_p11', 'rest_up', 'rest']


def test_detect_plate_near_picks_that_plate():
    """near 를 주면 그 자리의 접시, 안 주면 예전과 같음."""
    img = pytest.importorskip('cv2').imread(os.path.join(DATA, 'aa1f_place2_after.jpg'))
    two = np.hstack([img[:, 200:520], img[:, 200:520]])
    a, b = (arm_vision.detect_plate(two, near=(x, 180)) for x in (160, 480))
    assert a['cx'] < 320 < b['cx'] and np.isclose(b['cx'] - a['cx'], 320, atol=3)


def test_low_register_score_ok_only_when_two_masks_agree(tr):
    """14:08 실물: 점수 0.788·0.830 이지만 두 맞춤이 같은 자리면 씀. 자리가 다르거나 점수가 아주 낮으면 안 씀."""
    job = _bare(tr)

    def w(x, y, deg):
        c, s_ = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        return np.array([[c, -s_, x], [s_, c, y]])
    assert job.same_shift((0.788, w(17.2, -5.6, 1.69)), (0.830, w(17.4, -4.9, 1.66)))
    assert not job.same_shift((0.788, w(17.2, -5.6, 1.69)), (0.830, w(27.4, -4.9, 1.66)))
    assert not job.same_shift((0.788, w(17.2, -5.6, 1.69)), (0.830, w(17.4, -4.9, 2.66)))
    assert not job.same_shift((0.60, w(17.2, -5.6, 1.69)), (0.83, w(17.4, -4.9, 1.66)))
    assert not job.same_shift((0.78, w(17.2, -5.6, 1.69)), None)


def test_near_plate_found_when_rim_reflects():
    """14:13 실물 근접 사진: 오른쪽 테두리 아래가 반사돼 끊겨도 찾음. 쟁반의 파란 홈은 접시로 보지 않음."""
    cv2 = pytest.importorskip('cv2')
    d = arm_vision.detect_plate(cv2.imread(os.path.join(DATA, 'aa1f_near_gloss.jpg')), open_left=True)
    assert d and abs(np.polyval(d['top'], 420) - 171) < 4 and abs(np.polyval(d['right'], 200) - 516) < 4
    assert arm_vision.detect_plate(cv2.imread(os.path.join(DATA, 'aa1f_place2_before.jpg')), open_left=True) is None


# ---- [신규 2026-12-23] 결정 12·1: 정해진 홈, 실패 뒤 다시 하기, 접시를 든 채 대기 ----

def _slot(tr, name, side):
    job = _bare(tr)
    img = pytest.importorskip('cv2').imread(os.path.join(DATA, name))
    job.obs0 = dict(img=img, gs=[g for g in arm_vision.grooves(img) if tr.whole(g)], q=np.array(Q_BEFORE) - tr.BIAS)
    job.side = side
    return job


def test_slot_groove_real_photos(tr):
    """실물 사진: 둘 다 비면 왼쪽·오른쪽 그대로. 오른쪽에 접시가 있으면 남은 홈은 왼쪽이고 오른쪽은 놓지 않음."""
    a, b = (_slot(tr, 'aa1f_place2_before.jpg', s).slot_groove()['c'][0] for s in ('left', 'right'))
    assert abs(a - 178) < 3 and abs(b - 369) < 3
    assert abs(_slot(tr, 'aa1f_place2_after.jpg', 'left').slot_groove()['c'][0] - 178) < 5
    with pytest.raises(tr.Stop, match='TRAY_NOT_READY right: 이미 접시'):
        _slot(tr, 'aa1f_place2_after.jpg', 'right').slot_groove()
    job = _slot(tr, 'aa1f_place2_before.jpg', 'right')      # 홈 하나만 보이고 옆에 접시도 없음: 어느 홈인지 모름
    job.obs0['gs'] = job.obs0['gs'][:1]
    with pytest.raises(tr.Stop, match='TRAY_SLOT_UNCLEAR'):
        job.slot_groove()


def test_center_tray_brings_neighbour_plate_into_view(tr, monkeypatch):
    """14:55 자리(남은 오른쪽 홈 x 약 247, 왼쪽 접시는 사진 끝): 옆 홈 자리까지 들어오게 옮김."""
    job = _bare(tr)
    now = dict(q=np.array(M.POSE_TRAY_OBS, float) - tr.BIAS)
    right = tr.far_xy(now['q'], [240.0, 92.0])
    monkeypatch.setattr(job, 'raw', lambda name, q, **k: now.update(q=np.asarray(q, float) - tr.BIAS))
    monkeypatch.setattr(job, 'read', lambda: now['q'] + tr.BIAS)
    monkeypatch.setattr(job, 'pause', lambda s: None)
    monkeypatch.setattr(job, 'snap', lambda tag: _tray_photo(tr, now['q'], [right]))
    img = job.snap('')
    job.side = 'right'
    job.obs0 = dict(img=img, gs=[g for g in arm_vision.grooves(img) if tr.whole(g)], q=now['q'].copy())
    job.center_tray()
    assert job.view is not None
    left = tr.far_px(now['q'], right - np.array(tr.TR['slot_gap']))
    assert left[0] > 90 and np.abs(now['q'] + tr.BIAS - M.POSE_TRAY_OBS).max() <= tr.TR['far']['view_max_deg']


def test_move_short_backs_off_then_tries_once(tr):
    """덜 가면 온 길로 물러났다가 한 번만 더. 0 자세로 가는 길(move_tries 0)은 다시 하지 않음."""
    job, fake, _ = _settle_job(tr, 0)
    start = np.array(M.POSE_TRAY_OBS, float) - tr.BIAS
    goal, plays, sent = start + np.array([10.0, 0, 0, 0, 0, 0]), [], []
    here = [np.array(M.POSE_TRAY_OBS, float)]
    job.read = lambda: here[0].copy()
    job._send = lambda q, v: sent.append(np.array(q))
    job.settle = lambda q, timeout=12.0: here.__setitem__(0, np.array(q)) or np.array(q)

    def play(pts, T, sp, fast=1.0):
        plays.append([p.copy() for p in pts])
        here[0] = pts[-1] - (np.array([5.0, 0, 0, 0, 0, 0]) if len(plays) < 2 else 0.0)
        return here[0].copy()
    job.play = play
    job.moves('x', goal, one=True)
    assert len(plays) == 2 and len(sent) == 1
    assert np.isclose(sent[0][0], plays[0][-1][0] - 5.0 - tr.REF['retry']['back_deg'])     # 멈춘 자리에서 4도 뒤
    assert np.allclose(plays[1][-1], plays[0][-1])
    job.move_tries = 0
    plays.clear()
    with pytest.raises(tr.Stop, match='MOVE_NOT_REACHED'):
        job.moves('x', start, one=True)
    assert len(plays) == 1


@pytest.mark.parametrize('why, steps, backs', [
    ('NO_PLATE_AT_GRASP', 2, 1), ('MOVE_NOT_REACHED x 5.0', 1, 0), ('ARM_OFFLINE', 1, 0), ('CANCELED', 1, 0)])
def test_again_retries_only_empty_hand_reasons(tr, why, steps, backs):
    job, got = _bare(tr), []
    job.grip_value = lambda: 100

    def step():
        got.append('step')
        raise tr.Stop(why)
    with pytest.raises(tr.Stop, match=why.split()[0]):
        job.again(step, lambda: got.append('back'))
    assert got.count('step') == steps and got.count('back') == backs


def test_stopped_empty_goes_to_rest_and_keeps_reason(tr):
    job, fake, _ = _rest_job(tr, M.POSE_OBS)
    assert job.stopped('PLATE_NOT_SEEN') == 'PLATE_NOT_SEEN'
    assert np.allclose(fake.get_angles(), M.POSE_REST, atol=0.05)


@pytest.mark.parametrize('why', ['CANCELED', 'ARM_OFFLINE', 'JOINT_LIMIT error=3: J3', 'ARM_TIMEOUT play'])
def test_stopped_stays_on_arm_faults(tr, why):
    for grip, holding in ((100, None), (30, 'plate')):
        job, fake, _ = _rest_job(tr, M.POSE_24, grip=grip)
        if holding:
            job.held.set(holding, 'carry')
        out = job.stopped(why)
        assert out.startswith(why) and np.allclose(fake.get_angles(), M.POSE_24)
        assert ('HOLDING_PLATE' in out) == bool(holding and why != 'CANCELED')


def test_stopped_with_plate_never_goes_to_rest(tr):
    job, fake, _ = _rest_job(tr, M.POSE_24, grip=30)
    job.held.set('plate', 'carry')
    assert job.stopped('PLACE_ADJUST_TOO_BIG').startswith('HOLDING_PLATE')
    assert np.allclose(fake.get_angles(), M.POSE_24)


def test_holding_uses_record_and_gripper(tr):
    """기록이 없는데 무엇을 잡은 값이면 사람 확인, 기록은 있는데 손이 비었으면 기록을 지움, 못 읽으면 그 자리."""
    job, _, _ = _rest_job(tr, M.POSE_24, grip=30)
    with pytest.raises(tr.Stop, match='HOLDING_PLATE 기록 없이'):
        job.holding()
    job.held.set('plate', 'carry')
    assert job.holding() is True
    job.grip_value = lambda: 23
    assert job.holding() is False and job.held.get()['holding'] is None
    job.grip_value = lambda: None
    with pytest.raises(tr.Stop, match='GRIPPER_UNREADABLE'):
        job.holding()


def test_tray_obs_does_not_open_when_holding(tr):
    r, fake = _runner(M.POSE_24)
    r.held.set('plate', 'wait')
    fake.set_gripper_value(30, 50)
    assert M.tray_obs(r, lambda: False, lambda n, p: None) == 'OK'
    assert np.allclose(fake.get_angles(), M.POSE_24) and fake.get_gripper_value() == 30


def test_rest_from_over_tray_lifts_then_pose24(tr):
    """빈손으로 쟁반 위(대기 자리)에 있으면 똑바로 올린 뒤 온 길로 0 자세."""
    q = tr.place_qs(np.array([-65.0, -15.0]), -6.0, 138.0)['place'] + tr.BIAS
    job, fake, _ = _rest_job(tr, q)
    route = job.rest_route(q)
    assert [n for n, _ in route] == ['rest_lift30', 'rest_p24', 'rest_up', 'rest']
    a, b = tr.FK(q - tr.BIAS), tr.FK(route[0][1] - tr.BIAS)
    assert np.allclose(a[:2, 3], b[:2, 3], atol=0.5) and np.isclose(b[2, 3], tr.TR['z_rel'] + 40, atol=0.5)
    job.rest()
    assert np.allclose(fake.get_angles(), M.POSE_REST, atol=0.05)


def test_retry_after_no_plate_goes_back_to_obs2(tr, monkeypatch):
    """접시 바로 위에서 못 찾으면 똑바로 올라가 거치대 자세 2 부터 다시. 두 번째도 못 찾으면 이유 그대로."""
    job, _ = _first_job(tr, monkeypatch, 'front', None)
    poses = []
    monkeypatch.setattr(job, 'raw', lambda name, *q, **k: poses.append(name))
    monkeypatch.setattr(job, 'look_above', lambda tag, h: None)
    monkeypatch.setattr(job, 'read', lambda: tr.G0 + tr.BIAS)
    job.grip_value = lambda: 100
    with pytest.raises(tr.Stop, match='NO_PLATE_AT_GRASP'):
        job.again(job.grasp_first, job.back_from_holder)
    assert poses.count('04_obs') == 2
    a, b = [i for i, n in enumerate(poses) if n == '04_obs']
    assert any(n.startswith('back_lift') for n in poses[a:b])


# 든 채: 홈 자리 dxy 를 정하면 그 자세에서 보일 위쪽 선을 그린 사진
class _HeldArm:
    """가짜 팔 + 쟁반. 접시를 든 사진(아래는 가려지고 홈의 위쪽 선만 보임)을 자세에 맞춰 그림."""

    FIX = np.array([-0.2, -3.2])

    def __init__(self, tr, monkeypatch, tray=(-37.2, -22.2), q=None, stage='wait'):
        self.tr, self.cv2 = tr, pytest.importorskip('cv2')
        self.tray = None if tray is None else np.array(tray, float)
        self.r, self.fake = _runner(M.POSE_24 if q is None else q)
        self.fake.set_gripper_value(30, 50)
        (tr.STATE / 'tray_fix.json').write_text('{"right": [-0.2, -3.2]}')
        self.job = tr.Transfer(self.r, lambda: False, lambda n, p: None, arm_vision)
        self.logs, self.names, self.opened = [], [], []
        self.job.log = lambda **k: self.logs.append(k)
        monkeypatch.setattr(self.job, 'pause', lambda s: None)
        monkeypatch.setattr(self.job, 'snap', self.photo)
        moves = self.job.moves
        self.job.moves = lambda name, *a, **k: (self.names.append(name), moves(name, *a, **k))[1]
        self.r.held.set('plate', stage, side='right', blind=False, e_grip=list(tr.GR['key_dxy']), ang_obs=2.0, camw=None,
                        dxy=[-37.2, -22.2], ang=tr.TR['ang_p'] - 5.28, z_rel=118.0, path=[M.POSE_11, M.POSE_24])

    def photo(self, tag):
        tr, img = self.tr, np.full((480, 640, 3), 225, np.uint8)
        if self.tray is not None:
            ed, q = tr.TR['edge'], self.job.read() - tr.BIAS
            u = np.array([np.cos(np.radians(ed['ang'])), np.sin(np.radians(ed['ang']))]) * ed['len'] / 2
            mid = self.tray + ed['off']['right'] - self.FIX
            a, b = (tr.far_px(q, mid + s * u) for s in (-1, 1))
            for p0, p1 in ((a, b), (a, a + [0, 200]), (b, b + [0, 200])):
                self.cv2.line(img, *[tuple(int(round(v)) for v in p) for p in (p0, p1)], (200, 80, 20), 12)
        img[60:] = 230
        return img


def test_held_plate_sees_groove_again_without_opening(tr, monkeypatch):
    """든 채 새 실어라: 그리퍼는 그대로, 쟁반이 [4, -6] mm 옮겨졌으면 놓을 자리도 그만큼 옮김."""
    arm = _HeldArm(tr, monkeypatch, tray=(-33.2, -28.2))
    arm.job.find_groove_held('right')
    assert np.allclose(arm.job.pl['dxy'], [-33.2, -28.2], atol=1.0)
    assert np.isclose(arm.job.pl['dyaw'], -5.28, atol=1.0)
    assert arm.fake.get_gripper_value() == 30 and arm.r.held.get()['holding'] == 'plate'


@pytest.mark.parametrize('tray, same', [((-37.2, -22.2), True), ((-31.2, -22.2), False), (None, False)])
def test_same_tray(tr, monkeypatch, tray, same):
    arm = _HeldArm(tr, monkeypatch, tray=tray)
    d = arm.r.held.get()['data']
    arm.job.side, arm.job.e_grip, arm.job.ang_obs = 'right', np.array(d['e_grip']), d['ang_obs']
    arm.job.set_plan(d['dxy'], d['ang'], d['z_rel'])
    assert arm.job.same_tray() is same


def test_held_plate_waits_2cm_above_when_no_tray(tr, monkeypatch):
    """홈이 안 보이면 거절하고, 놓을 자리 2 cm 위에서 수평으로 그리퍼를 닫은 채 대기. 0 자세로 가지 않음."""
    arm = _HeldArm(tr, monkeypatch, tray=None)
    monkeypatch.setattr(tr, 'Transfer', lambda *a, **k: arm.job)
    monkeypatch.setattr(tr, '_start', lambda *a: '')
    out = joint_motion.tracks_for(joint_motion.TRANSFER_ARM)['transfer_plate2'](arm.r, lambda: False, lambda n, p: None)
    assert out.startswith('HOLDING_PLATE') and '홈이 안 보임' in out
    t = tr.FK(np.array(arm.fake.get_angles()) - tr.BIAS)
    assert np.isclose(t[2, 3], 118.0 + 20.0, atol=1.0)
    level = np.degrees(np.arccos(np.clip(t[:3, 2] @ tr.place_T()[:3, 2], -1, 1)))
    assert level < 1.0 and arm.fake.get_gripper_value() == tr.GR['grip_cmd']
    assert arm.r.held.get()['stage'] == 'wait' and not any('rest' in n for n in arm.names)


@pytest.mark.parametrize('tray, tries', [((-37.2, -22.2), 2), (None, 1)])
def test_deliver_tries_once_more_only_if_tray_same(tr, monkeypatch, tray, tries):
    """놓다가 덜 가면: 쟁반이 그대로면 한 번 더, 안 보이면 바로 2 cm 위 대기."""
    arm = _HeldArm(tr, monkeypatch, tray=tray, stage='carry')
    d = arm.r.held.get()['data']
    arm.job.side, arm.job.e_grip, arm.job.ang_obs = 'right', np.array(d['e_grip']), d['ang_obs']
    arm.job.set_plan(d['dxy'], d['ang'], d['z_rel'])
    n = []

    def place():
        n.append(1)
        raise tr.Stop('MOVE_NOT_REACHED 11_place 5.0')
    monkeypatch.setattr(arm.job, 'place_by_camera', place)
    with pytest.raises(tr.Stop, match='HOLDING_PLATE .*11_place'):
        arm.job.deliver()
    assert len(n) == tries and arm.names[-1] == 'hold_wait'


def test_deliver_from_holder_follows_known_path(tr, monkeypatch):
    """거치대와 쟁반 사이에서 멈춘 접시: 온 길 위면 이어 가고, 길 밖이면 움직이지 않음."""
    mid = (np.array(M.POSE_11) + np.array(M.POSE_24)) / 2
    arm = _HeldArm(tr, monkeypatch, q=mid)
    arm.job.to_tray()
    assert np.allclose(arm.fake.get_angles(), M.POSE_24, atol=0.05)
    off = mid + [0, 30.0, 0, 0, 0, 0]
    arm = _HeldArm(tr, monkeypatch, q=off)
    with pytest.raises(tr.Stop, match='HOLDING_PLATE 온 길 밖'):
        arm.job.to_tray()
    assert np.allclose(arm.fake.get_angles(), off)


def test_edge_seen_in_real_held_photo(tr):
    """15:02 실물 held_pre 사진: 든 접시 위로 보이는 선으로 잰 홈이 쟁반 위에서 잰 자리(-38.4, -21.8)와 1.5 mm 안."""
    img = pytest.importorskip('cv2').imread(os.path.join(DATA, 'aa1f_held_pre.jpg'))
    job = _bare(tr)
    job.snap, job.read = lambda tag: img, lambda: np.array([103.71, -39.99, -56.68, 9.75, 1.93, -30.49])
    job.pl, job.side = dict(dxy=np.array([-38.44, -21.84])), 'right'
    fix = np.array([-1.5, -2.5])          # 그 실행의 '쟁반 위에서 잰 자리 - 계산한 자리'
    xy, ang = job.edge_xy('x', fix)
    assert np.linalg.norm(xy - [-38.44, -21.84]) < 1.5 and abs(ang - (-2.32)) < 1.0


def test_grasp_records_plate_before_closing(tr, monkeypatch):
    """닫기 직전에 기록하고, 빈손이면 지움."""
    ref, seen = tr.REF['plaus']['angle_ref'], []
    for value, left in ((30, 'plate'), (23, None)):
        job = _grasp_job(tr, monkeypatch, [(tr.GR['key_dxy'], 0.0)], ref)
        monkeypatch.setattr(job, 'pause', lambda s: None)
        monkeypatch.setattr(job, 'grip', lambda v: (seen.append(job.held.get()['holding']), value)[1])
        try:
            job.grasp_by_camera()
        except tr.Stop as s:
            assert str(s).startswith('GRIP_WEAK')
        assert seen[0] == 'plate' and job.held.get()['holding'] == left
        seen.clear()
    json.dumps(job.held.get())


def test_recover_plan(tr):
    empty = dict(holding=None, stage='', task_id='', data={})
    assert M.recover_plan(dict(empty, angles=M.POSE_TRAY_OBS))['parts'] == ['base']
    assert M.recover_plan(dict(empty, angles=M.POSE_REST))['parts'] == []
    assert M.recover_plan(dict(empty, holding='plate', angles=M.POSE_24))['need_person']
    r, fake = _runner(M.POSE_TRAY_OBS)
    module = joint_motion.recover_module(joint_motion.TRANSFER_ARM)
    args = (r, joint_motion.TRANSFER_ARM, module, None, lambda: False, lambda n, p: None, 20)
    r.held.set('plate', 'wait')
    assert joint_motion.recover(*args).startswith('NEED_PERSON')
    assert np.allclose(fake.get_angles(), M.POSE_TRAY_OBS)
    r.held.clear()
    assert joint_motion.recover(*args) == 'OK' and np.allclose(fake.get_angles(), M.POSE_REST, atol=0.05)


def test_held_plate_is_placed_by_next_load(tr, monkeypatch):
    """2 cm 위에서 기다리던 접시: 새 LOAD 가 홈을 다시 보고 놓은 뒤에야 그리퍼를 열고 0 자세로 감."""
    arm = _HeldArm(tr, monkeypatch, tray=(-34.2, -24.2))
    d = arm.r.held.get()['data']
    arm.job.set_plan(d['dxy'], d['ang'], d['z_rel'])
    q = tr.place_qs(np.array([-18.0, -11.0]), -5.0, 138.0)['place'] + tr.BIAS
    arm.fake.stream_angles([float(v) for v in q], 50)
    arm.job.settle(q)
    monkeypatch.setattr(tr, 'Transfer', lambda *a, **k: arm.job)
    monkeypatch.setattr(tr, '_start', lambda *a: '')
    grips = []
    send = arm.fake.set_gripper_value
    arm.fake.set_gripper_value = lambda v, sp: (grips.append((v, arm.names[-1])), send(v, sp))[1]
    out = joint_motion.tracks_for(joint_motion.TRANSFER_ARM)['transfer_plate2'](arm.r, lambda: False, lambda n, p: None)
    assert out == 'PLACE_CHECK_SKIPPED'          # 이 시험의 기록에는 처음 관측 사진 값이 없음
    assert grips[0] == (100, '11_place')
    assert arm.r.held.get()['holding'] is None
    assert np.allclose(arm.fake.get_angles(), M.POSE_REST, atol=0.05)


def test_cancel_with_plate_stays_and_keeps_record(tr, monkeypatch):
    """접시를 든 채 취소: 그 자리, 기록은 남음."""
    arm = _HeldArm(tr, monkeypatch)
    monkeypatch.setattr(tr, 'Transfer', lambda *a, **k: arm.job)
    monkeypatch.setattr(tr, '_start', lambda *a: '')
    arm.job.canceled = lambda: 'edge0' in arm.names
    out = joint_motion.tracks_for(joint_motion.TRANSFER_ARM)['transfer_plate2'](arm.r, lambda: False, lambda n, p: None)
    assert out == 'CANCELED' and arm.names[-1] == 'edge0'
    assert arm.r.held.get()['holding'] == 'plate' and arm.fake.get_gripper_value() == 30


@pytest.mark.parametrize('gone', ['처음부터', '한 번 보인 뒤'])
def test_first_place_does_not_open_when_tray_gone(tr, monkeypatch, gone):
    """[추가 2026-12-23] 가상 시험 tray_gone: 접시를 든 뒤 쟁반이 사라지면 첫 놓기도 내리지 않고 2 cm 위에서 든 채 대기."""
    arm = _HeldArm(tr, monkeypatch, tray=None if gone == '처음부터' else (-37.2, -22.2), stage='carry')
    d = arm.r.held.get()['data']
    arm.job.side, arm.job.e_grip, arm.job.ang_obs = 'right', np.array(d['e_grip']), d['ang_obs']
    arm.job.set_plan(d['dxy'], d['ang'], d['z_rel'])
    if gone != '처음부터':       # 첫 사진에는 있었으나 덜 가서 다시 하는 사이 사라짐
        moves = arm.job.moves

        def fail(name, *a, **k):
            if name == '11_place':
                arm.tray = None
                raise tr.Stop('MOVE_NOT_REACHED 11_place 5.0')
            return moves(name, *a, **k)
        arm.job.moves = fail
    grips = []
    send = arm.fake.set_gripper_value
    arm.fake.set_gripper_value = lambda v, sp: (grips.append(v), send(v, sp))[1]
    with pytest.raises(tr.Stop, match='HOLDING_PLATE'):
        arm.job.deliver()
    assert 100 not in grips and '11_place' not in arm.names and arm.names[-1] == 'hold_wait'
    assert arm.r.held.get()['holding'] == 'plate'


@pytest.mark.parametrize('moved, opened', [(0.0, True), (6.0, False)])
def test_first_place_opens_only_when_tray_same(tr, monkeypatch, moved, opened):
    """쟁반이 그대로면 사진 한 장(held_pre)만 더 보고 놓음. 6 mm 옮겨졌으면 열지 않음."""
    arm = _HeldArm(tr, monkeypatch, tray=(-37.2 + moved, -22.2), stage='carry')
    d = arm.r.held.get()['data']
    arm.job.side, arm.job.e_grip, arm.job.ang_obs = 'right', np.array(d['e_grip']), d['ang_obs']
    arm.job.set_plan(d['dxy'], d['ang'], d['z_rel'])
    if opened:
        arm.job.deliver()
        assert arm.r.held.get()['holding'] is None and 'edge0' not in arm.names
        assert arm.names.index('10_over') < arm.names.index('11_place')
    else:
        with pytest.raises(tr.Stop, match='HOLDING_PLATE .*PLACE_TRAY_CHANGED'):
            arm.job.deliver()
        assert arm.fake.get_gripper_value() < tr.GR['open_min']


# ---- [추가 2026-12-24] MOTION_FOLD: AMR 주행용 접은 자세 ----

@pytest.mark.parametrize('start', [
    M.POSE_REST, M.POSE_TRAY_OBS, M.POSE_STAND, [0.0, 61.0, -74.0, 71.5, 0.0, 30.0],
    [105.1, 33.6, -63.2, 8.2, 0.4, -121.9], [104.5, 28.0, -88.0, -4.9, 0.8, -76.0],
    [60.0, 10.0, -30.0, 10.0, 0.0, 0.0],
], ids=['rest', 'tray_obs', 'stand', 'folding', 'to_tray_obs', 'to_pose24', 'by_hand'])
def test_fold_from_where_it_stopped(tr, start):
    job, fake, names = _rest_job(tr, start)
    job.fold()
    assert names[-1] == 'fold' and np.allclose(fake.get_angles(), M.POSE_FOLD, atol=0.05)
    assert fake.log.count(('gripper', M.FOLD_GRIP, 50)) == 1


def test_fold_when_folded_does_nothing(tr):
    job, fake, names = _rest_job(tr, M.POSE_FOLD)
    job.fold()
    assert names == [] and not any(x[0] == 'gripper' for x in fake.log)


def test_fold_stays_when_low_or_holding(tr):
    """접시 높이보다 낮은 모르는 자세, 접시를 든 때는 움직이지 않음."""
    for start, grip, why in (([60.0, -60.0, -60.0, 30.0, 0.0, 0.0], 100, 'REST_START_UNKNOWN'),
                             (M.POSE_TRAY_OBS, 30, 'FOLD_HOLDING_PLATE')):
        job, fake, names = _rest_job(tr, start, grip=grip)
        with pytest.raises(tr.Stop, match=why):
            job.fold()
        assert names == [] and np.allclose(fake.get_angles(), start)
