"""팀 동작 JSON 적용 시험: 구간 자르기·이음매, 궤적 재생, 셀 구간 계획.

[수정 2026-12-04] 신규: 팀 조리 동작 JSON 적용(작업 지시 2026-12-04).
실물·ROS 액션 없이 JobRunner 와 가짜 백엔드(FakeBackend)로 돈다.
"""
import json
import os
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm import team_motion  # noqa: E402
from frybot_arm.cell_motion import MotionChoreographer  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend  # noqa: E402
from frybot_arm.cook_arm_driver import JobRunner  # noqa: E402
from frybot_arm.cook_arm_driver import find_spec  # noqa: E402
from frybot_arm.cook_arm_driver import load_arm_config  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
POSES = os.path.join(CONFIG, 'cook_arm_poses.yaml')
NINE = os.path.join(CONFIG, 'motions', 'fried_rice_9_wok_stir.json')
CHICKEN = os.path.join(CONFIG, 'motions', 'chicken_plate_2.json')
WOK, HELP = 'cook_arm_b', 'cook_arm_a'


def _diff(p, q) -> float:
    return max(abs(a - b) for a, b in zip(p, q, strict=True))


def _seg(arm, job):
    return load_arm_config(POSES, arm)['jobs'][job]['traj']


def test_segments_follow_original():
    """구간의 관절값이 원본 궤적의 같은 시각 값과 같다."""
    tracks = team_motion.load_tracks(NINE)
    b = tracks['jetcobot_aab4']
    seg = _seg(WOK, 'STIR_FRY@toss2')       # [[43.6, 48.6], [58.7, 63.9]]
    for t, q in zip(seg.times, seg.angles, strict=True):
        orig_t = 43.6 + t if t <= 5.0 + 1e-6 else 58.7 + (t - 5.0)
        assert _diff(q, team_motion.angle_at(b.times, b.angles,
                                             orig_t)) < 1e-6
    assert seg.duration == pytest.approx(10.2)


def test_sequence_is_continuous():
    """공정 순서대로 앞 작업 끝 자세 = 다음 작업 시작 자세(2도 안)."""
    b = load_arm_config(POSES, WOK)
    a = load_arm_config(POSES, HELP)
    seq_b = [b['base'], 'STIR_FRY@toss1', 'WOK_HOLD@stir',
             'STIR_FRY@toss2', b['base']]
    seq_a = [a['base'], 'STIR_ASSIST@grab', 'STIR_ASSIST@stir', a['base']]
    for cfg, seq in ((b, seq_b), (a, seq_a)):
        q = seq[0]
        for name in seq[1:-1]:
            seg = cfg['jobs'][name]['traj']
            assert _diff(q, seg.angles[0]) <= team_motion.JOIN_TOL_DEG, name
            q = seg.angles[-1]
        assert _diff(q, seq[-1]) <= cfg['tolerance_deg']
    # 치킨담기2 는 웍 팔 준비 자세(base)에서 시작해 거기서 끝남
    ch = b['jobs']['PLATE/SEASONED']['traj']
    assert _diff(ch.angles[0], b['base']) < 0.1
    assert _diff(ch.angles[-1], b['base']) < 0.1


def test_bad_join_rejected():
    """움직이는 중에 자르면 이음매가 맞지 않아 읽을 때 거부."""
    b = team_motion.load_tracks(NINE)['jetcobot_aab4']
    with pytest.raises(ValueError):
        team_motion.cut(b, [[5.2, 8.0], [18.2, 23.2]])
    with pytest.raises(ValueError):
        team_motion.cut(b, [[60.0, 70.0]])     # 궤적(68.7 s) 밖


def test_gripper_events_in_segment():
    """오른팔 그리퍼: 잡기 6.6 s 닫힘, 젓기 뒤 52 s 열림."""
    grab = _seg(HELP, 'STIR_ASSIST@grab')     # [[0.9, 9.5]]
    stir = _seg(HELP, 'STIR_ASSIST@stir')     # [[23.2, 59.6]]
    assert grab.grip0 == 100 and grab.grips == [(pytest.approx(5.7), 0)]
    assert stir.grip0 == 0 and stir.grips == [(pytest.approx(28.8), 100)]


def test_menu_lookup_order():
    """작업@구간/메뉴 → 작업/메뉴 → 작업@구간 → 작업."""
    jobs = {'P': 1, 'P@x': 2, 'P/m': 3, 'P@x/m': 4}
    assert find_spec(jobs, 'P', 'x', 'm') == 4
    assert find_spec(jobs, 'P', 'y', 'm') == 3
    assert find_spec(jobs, 'P', 'x', 'n') == 2
    assert find_spec(jobs, 'P', '', '') == 1
    assert find_spec(jobs, 'Q', 'x', 'm') is None
    b = load_arm_config(POSES, WOK)['jobs']
    assert find_spec(b, 'PLATE', '', 'SEASONED')['traj'] is not None
    assert find_spec(b, 'PLATE', '', 'FRIED_RICE') is None   # NO_POSE


def _short_motion(tmp_path, grips=()):
    """0.6 s 궤적(J1 0 → 30도) 시험 파일과 자세 파일."""
    pts = [{'positions': [0.0] * 6,
            'time_from_start': {'sec': 0, 'nanosec': 0}}]
    for i in range(1, 13):
        t = i * 0.05
        pts.append({'positions': [0.5236 * i / 12] + [0.0] * 5,
                    'time_from_start': {'sec': int(t),
                                        'nanosec': int(round(t % 1 * 1e9))}})
    data = {'robot': 'r1', 'points': pts, 'gripper': list(grips),
            'play_hint': {'speed': 50, 'lead': 0.12, 'hz': 30}}
    (tmp_path / 'm.json').write_text(json.dumps(data), encoding='utf-8')
    (tmp_path / 'p.yaml').write_text(
        'motions: {m: m.json}\n'
        'arms:\n  x:\n    gripper: true\n    motion_robot: r1\n'
        '    base: [0, 0, 0, 0, 0, 0]\n'
        '    jobs:\n      GO: {motion: m, windows: [[0.0, 0.6]]}\n'
        '      LONG: {motion: m, windows: [[0.0, 0.6]], hz: 10}\n',
        encoding='utf-8')
    cfg = load_arm_config(str(tmp_path / 'p.yaml'), 'x')
    fake = FakeBackend(cfg['base'], 0.02)
    return JobRunner(fake, cfg), fake


def test_trajectory_play_streams_lead_targets(tmp_path):
    """궤적 재생: fresh mode 1, 약 30 Hz 로 0.12 s 앞 자세, 그리퍼는 그 시각."""
    r, fake = _short_motion(tmp_path, grips=[[0.0, 100], [0.3, 0]])
    fb = []
    assert r.run('GO', '', 0.0, lambda: False,
                 lambda n, p: fb.append((n, p))) == 'OK'
    kinds = [c[0] for c in fake.log]
    assert ('fresh_mode', 1) in fake.log
    assert fake.log[kinds.index('fresh_mode', kinds.index('fresh_mode') + 1)
                    ] == ('fresh_mode', 0)           # 원래 값으로 되돌림
    stream = [c for c in fake.log if c[0] == 'stream']
    assert 12 <= len(stream) <= 26                   # 0.6 s × 30 Hz ≈ 19
    assert all(c[2] == 50 for c in stream)
    # 첫 명령은 0.12 s 앞 자세(J1 = 30 × 0.12 / 0.6 = 6도)
    assert stream[0][1][0] == pytest.approx(6.0, abs=1.5)
    assert stream[-1][1][0] == pytest.approx(30.0, abs=0.01)
    grips = [c for c in fake.log if c[0] == 'gripper']
    assert [g[1] for g in grips] == [100, 0]
    # 닫기(0.3 s)는 스트림 중간에 나감
    i_close = fake.log.index(grips[1])
    i_streams = [i for i, c in enumerate(fake.log) if c[0] == 'stream']
    assert i_streams[0] < i_close < i_streams[-1]
    assert fb[-1] == ('traj', 1.0)


def test_trajectory_moves_to_start_first(tmp_path):
    """시작 자세가 멀면 천천히(속도 20) 가서 닿은 뒤 재생."""
    r, fake = _short_motion(tmp_path)
    fake._from = fake._to = [20.0, 0, 0, 0, 0, 0]
    assert r.run('GO', '', 0.0, lambda: False) == 'OK'
    first = fake.log[1] if fake.log[0][0] == 'power_on' else fake.log[0]
    assert first == ('send_angles', [0.0] * 6, 20)


def test_trajectory_cancel_stops(tmp_path):
    """궤적 재생 중 취소: 그 자리에 세우고 CANCELED, fresh mode 되돌림."""
    r, fake = _short_motion(tmp_path)
    flag = threading.Event()
    threading.Timer(0.25, flag.set).start()
    assert r.run('GO', '', 0.0, flag.is_set) == 'CANCELED'
    kinds = [c[0] for c in fake.log]
    assert 'stop' in kinds
    assert kinds[-1] == 'fresh_mode' and fake.log[-1] == ('fresh_mode', 0)
    stop_at = kinds.index('stop')
    assert 'stream' not in kinds[stop_at:]
    assert fake.get_angles()[0] < 29.0               # 끝까지 가지 않음


def test_steps_format_still_works(tmp_path):
    """같은 파일 안 자세 목록(steps) 작업은 예전처럼 send_angles."""
    r, fake = _short_motion(tmp_path)
    r.cfg['jobs']['OLD'] = {'steps': [('pose', [5.0] + [0.0] * 5)],
                            'repeat': False, 'hold': False, 'traj': None}
    assert r.run('OLD', '', 0.0, lambda: False) == 'OK'
    assert [c for c in fake.log if c[0] == 'stream'] == []
    assert ('send_angles', [5.0] + [0.0] * 5, 40) in fake.log


def test_cell_plan_phases_and_holds():
    """셀 계획: 젓기 grab → stir, 정지 작업은 같은 구간 상대 길이만큼."""
    mc = MotionChoreographer(POSES, WOK, HELP)
    plan = mc.plan('STIR_ASSIST')
    assert [p.name for p in plan.phases] == ['grab', 'stir']
    grab, stir = plan.phases
    assert grab.subjobs[WOK].job == 'WOK_HOLD'
    assert grab.subjobs[WOK].duration == pytest.approx(
        grab.subjobs[HELP].duration)
    # stir 의 웍 팔은 9번 구간(자세 10 으로 갔다 옴), 오른팔보다 짧음
    assert len(stir.subjobs[WOK].keyframes) > 100
    assert stir.subjobs[WOK].duration < stir.subjobs[HELP].duration
    events = [k.event for k in grab.subjobs[HELP].keyframes if k.event]
    events += [k.event for k in stir.subjobs[HELP].keyframes if k.event]
    assert events == ['grip:spatula', 'release:spatula']
    plate = mc.plan('PLATE')
    assert [p.name for p in plate.phases] == ['fetch', 'pour']
    pour = plate.phases[1].subjobs[WOK]
    assert pour.job == 'POUR' and pour.keyframes[-1].event == 'food:plate'
    assert plate.phases[1].subjobs[HELP].job == 'FETCH_BOWL'
    assert [p.name for p in mc.plan('PLACE_HANDOFF').phases] == ['place']


def test_wok_toss_alternates_and_continues():
    """STIR_FRY: toss1 → (젓기) → toss2 → toss1, 끝 자세가 다음 시작."""
    mc = MotionChoreographer(POSES, WOK, HELP)
    t1 = mc.wok()
    assert t1.name == 'toss1'
    mc.commit([t1])
    st = mc.plan('STIR_ASSIST')
    hold = st.phases[0].subjobs[WOK]
    assert _diff(hold.keyframes[0].q, t1.subjobs[WOK].keyframes[-1].q) < 1e-6
    mc.commit(st.phases)
    t2 = mc.wok()
    assert t2.name == 'toss2'
    assert _diff(t2.subjobs[WOK].keyframes[0].q,
                 st.phases[1].subjobs[WOK].keyframes[-1].q) < 2.0
    mc.commit([t2])
    assert mc.wok().name == 'toss1'
    mc.reset_wok()
    assert mc.wok().name == 'toss1'


def test_single_chicken_by_menu():
    """한 팔 작업: 웍 팔 PLATE 는 메뉴 SEASONED 일 때만 치킨담기2."""
    mc = MotionChoreographer(POSES, WOK, HELP)
    ph = mc.single(WOK, 'PLATE', 'SEASONED')
    assert ph is not None and ph.subjobs[WOK].duration == pytest.approx(
        0.3 + 17.1)
    assert mc.single(WOK, 'PLATE', 'FRIED_RICE') is None
    assert mc.single(WOK, 'POUR', 'SEASONED') is None    # 자세 목록 작업


def test_motion_files_within_limits():
    """세 파일의 모든 점이 pymycobot 명령 한계 안(읽을 때 검사와 같은 기준)."""
    from frybot_arm.cook_arm_driver import LIMITS_DEG
    for path in (NINE, CHICKEN,
                 os.path.join(CONFIG, 'motions', 'fried_rice_8_old.json')):
        for tr in team_motion.load_tracks(path).values():
            for q in tr.angles:
                for v, (lo, hi) in zip(q, LIMITS_DEG, strict=True):
                    assert lo <= v <= hi


# ---- [수정 2026-12-04] 정정 1·3: 셀 작업 시간표(정정 3: 젓기 STIR_ASSIST) ----

from frybot_arm.cell_motion import TimelineRun  # noqa: E402
from frybot_arm.cell_motion import load_timelines  # noqa: E402

# 젓기 시간표: 잡기(원본 0.9~9.5, 8.6 s) + 여유 0.4 s 뒤 두 팔이 함께 원본
# 23.2 s 부터
_STIR_AT = 9.0


def test_cell_stir_assist_timeline_matches_original():
    """젓기 시간표: 잡기 → 두 팔 23.2 이후 같은 출발, 45 s, 자세 이어짐."""
    mc = MotionChoreographer(POSES, WOK, HELP)
    # 정정 1 의 셀 STIR_FRY 묶음은 폐기(시간표에 없음 = Master 가 거절)
    assert set(mc.timelines) == {'STIR_ASSIST'}
    items = mc.timeline('STIR_ASSIST')
    rows = load_timelines(POSES)['STIR_ASSIST']
    for (at, ph), r in zip(items, rows, strict=True):
        arm = WOK if r['arm'] == 'wok' else HELP
        spec = load_arm_config(POSES, arm)['jobs'][f"{r['job']}@{r['phase']}"]
        # 원본 시각 - 원본 23.2 + 잡기 길이(잡기는 0.9 → 0)
        w0 = spec['traj'].windows[0][0]
        want = 0.0 if r['phase'] == 'grab' else w0 - 23.2 + _STIR_AT
        assert at == pytest.approx(want)
        assert list(ph.subjobs) == [arm]
    span = {(next(iter(ph.subjobs)), ph.name): (at, at + next(iter(
        ph.subjobs.values())).duration) for at, ph in items}
    assert span[(HELP, 'stir')][0] == span[(WOK, 'stir')][0]
    # 잡기 계획 끝(8.65 s)과 젓기 출발 사이 여유(그리퍼 시간) 0.3 s 이상
    grab_end = span[(HELP, 'grab')][1]
    assert grab_end + 0.3 <= _STIR_AT < grab_end + 0.5
    total = max(e for _, e in span.values())
    assert total == pytest.approx(_STIR_AT + 59.6 - 23.2, abs=1.0)
    subs = {(next(iter(ph.subjobs)), ph.name): next(iter(
        ph.subjobs.values())) for _, ph in items}
    # 오른팔: 잡기 끝 = 젓기 시작(원본 9.5~23.2 대기 자세 그대로)
    assert _diff(subs[(HELP, 'grab')].keyframes[-1].q,
                 subs[(HELP, 'stir')].keyframes[0].q) < 2.0
    # 오른팔 젓기 끝 = 0도(담기 시작), 웍 팔: 웍질 1 끝 = 젓기 시작,
    # 젓기 끝 = 웍질 2 시작(화구 위 자세)
    assert _diff(subs[(HELP, 'stir')].keyframes[-1].q, [0.0] * 6) < 2.0
    toss1 = mc._subjob(WOK, 'STIR_FRY', 'toss1', '')
    toss2 = mc._subjob(WOK, 'STIR_FRY', 'toss2', '')
    assert _diff(toss1.keyframes[-1].q,
                 subs[(WOK, 'stir')].keyframes[0].q) < 2.0
    assert _diff(subs[(WOK, 'stir')].keyframes[-1].q,
                 toss2.keyframes[0].q) < 2.0


class _Clock:
    """시험용 시계(초). sleep 대신 step 사이에 손으로 넘김."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class _Job:
    """TimelineRun 의 하위 작업 대역: length 초 뒤 결과."""

    def __init__(self, clock, at, length, result=(True, 'OK')):
        self.clock, self.end, self.result = clock, clock.t + length, result
        self.canceled = False

    def poll(self):
        if self.canceled:
            return (False, 'CANCELED')
        return self.result if self.clock.t >= self.end else None

    def cancel(self):
        self.canceled = True


def _run(items, lengths, results=None, cancel_at=None, until=100.0):
    clock, jobs, logs = _Clock(), {}, []

    def start(at, ph, arm):
        key = (arm, ph.name)
        jobs[key] = _Job(clock, at, lengths[key],
                         (results or {}).get(key, (True, 'OK')))
        return jobs[key]

    run = TimelineRun(items, start, clock=clock,
                      log=lambda lv, s: logs.append((lv, s)))
    res = None
    while res is None and clock.t <= until:
        res = run.step(cancel_at is not None and clock.t >= cancel_at)
        clock.t = round(clock.t + 0.05, 2)
    return res, run, jobs, logs


def _items():
    mc = MotionChoreographer(POSES, WOK, HELP)
    items = mc.timeline('STIR_ASSIST')
    lengths = {(next(iter(ph.subjobs)), ph.name):
               next(iter(ph.subjobs.values())).duration for _, ph in items}
    return items, lengths


def test_timeline_starts_on_schedule():
    """제시간에 끝나면 모든 하위 작업이 표의 시각(0.2 s 안)에 출발."""
    items, lengths = _items()
    res, run, _, logs = _run(items, lengths)
    assert res == 'OK'
    assert len(run.started) == len(items)
    for _arm, _name, at, t in run.started:
        assert t - at < 0.2
    assert not [s for lv, s in logs if lv == 'warn']


def test_timeline_late_previous_starts_right_after():
    """잡기가 5 s 늦게 끝나면 오른팔 젓기는 끝난 직후, 경고(건너뛰지 않음)."""
    items, lengths = _items()
    lengths[(HELP, 'grab')] += 5.0
    res, run, _, logs = _run(items, lengths)
    assert res == 'OK'
    st = {(a, n): (at, t) for a, n, at, t in run.started}
    at, t = st[(HELP, 'stir')]
    want = lengths[(HELP, 'grab')] - at          # 늦은 만큼(여유 0.4 s 를 뺌)
    assert want > 4.0 and want - 0.01 < t - at < want + 0.1
    end1 = [f for f in run.finished if f[:2] == (HELP, 'grab')][0][2]
    assert t - end1 < 0.051
    # 다른 팔(웍 팔 stir)은 제시간
    assert st[(WOK, 'stir')][1] - st[(WOK, 'stir')][0] < 0.2
    assert [s for lv, s in logs if lv == 'warn' and 'late by' in s]


def test_timeline_failure_cancels_other_arm():
    """웍 팔 젓기 하위 작업 실패 → 오른팔 젓기 취소, 그 사유로 끝."""
    items, lengths = _items()
    res, run, jobs, _ = _run(
        items, lengths, results={(WOK, 'stir'): (False, 'ARM_TIMEOUT')})
    assert res == 'ARM_TIMEOUT'
    assert jobs[(HELP, 'stir')].canceled
    assert not jobs[(HELP, 'grab')].canceled      # 앞 작업은 끝났음


def test_timeline_cancel_stops_both_arms():
    """셀 작업 취소(20 s) → 진행 중인 두 팔 하위 작업 취소."""
    items, lengths = _items()
    res, run, jobs, _ = _run(items, lengths, cancel_at=20.0)
    assert res == 'CANCELED'
    assert jobs[(WOK, 'stir')].canceled and jobs[(HELP, 'stir')].canceled
