"""[신규 2026-12-18] aa1f 접시 옮기기(MOTION_TRANSFER_PLATE)·초기 자세(MOTION_TRAY_OBS) 오프라인 확인.

카메라 사진이 필요한 전체 순서는 실험 폴더의 2026-12-17 t14 사진으로 따로 확인함
(같은 사진 → 같은 홈·접시·놓기 값, 가짜 팔에서 OK 50 s).
"""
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
    assert set(joint_motion.tracks_for(joint_motion.TRANSFER_ARM)) == {'transfer_plate', 'tray_obs', 'rest'}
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


def test_calib_per_arm():
    with pytest.raises(KeyError):
        arm_vision.calib('no_such_arm')
    assert arm_vision.camera('jetcobot_aa1f') == ('192.168.0.103', 55005)


def test_transfer_cancel_before_start(tr):
    r, fake = _runner(np.array(M.POSE_TRAY_OBS) - tr.BIAS)
    reason = joint_motion.execute(r, joint_motion.TRANSFER_ARM, 'transfer_plate', lambda: True,
                                  lambda n, p: None, 20)
    assert reason == 'CANCELED'


def test_camera_sender_reads_arm_calib():
    from frybot_arm.vision import arm_camera_sender as cs
    cam = cs.arm_camera('jetcobot_aa1f')
    assert cam['bind_ip'] == '192.168.0.103' and cam['capture_port'] == 55005
    assert cam['camera'] == '/dev/jetcocam0' and cam['preview_port'] == 55014
    assert arm_vision.camera('jetcobot_aa1f') == (cam['bind_ip'], cam['capture_port'])


def test_tray_start_without_history(tr):
    # 새 Pi(기록 없음)도 실험과 같은 곳에서 홈을 보기 시작
    assert not (tr.STATE / 'tray_last.json').exists()
    assert np.allclose(tr.TR['start_dxy'], [-16.79, 1.6])


def test_transfer_plate_order():
    # transfer_plate(robot) 순서(2026-12-18: 갈 때 경유를 POSE_24 → POSE_11 로 합침)
    calls = []

    class Rec:
        def __getattr__(self, name):
            return lambda *a, **k: calls.append((name, a[0] if a else None, k.get('carry', False)))

    M.transfer_plate(Rec())
    assert calls == [('find_groove', None, False), ('moveJ', M.POSE_24, False), ('moveJ', M.POSE_11, False),
                     ('gripper_open', None, False),
                     ('grasp_by_camera', None, False), ('moveJ', M.POSE_11, True), ('check_held', None, False),
                     ('moveJ', M.POSE_24, True), ('place_by_camera', None, False), ('home', None, False)]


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
    start = [0.87, 0.17, -0.87, -1.93, 0.43, -0.87]   # 12-21 실물 0 자세 도착 값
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
    # 가까운 홈 A 가 한계(70 mm) 밖이면 같은 사진의 다른 홈 B 로 바꿔 거기에 놓음
    b = dict(c=[600.0, 220.0], ang=2.9, side=220.0, n=1)
    job, logs = _plan_job(tr, monkeypatch, [_g(300.0, [b]), _g(320.0)],
                          {300.0: (-80.0, 0.0), 600.0: (-10.0, 0.0), 320.0: (0.5, 0.0)})
    pl = job.tray_plan()
    assert np.allclose(pl['dxy'], [-25.5, 0.0])
    assert [k['step'] for k in logs].count('groove_switch') == 1


def test_tray_plan_both_grooves_far_stops(tr, monkeypatch):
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
