"""양팔 조리 셀 안무 시험(구간·맞추는 점·키프레임 재생).

[수정 2026-12-01] 신규: 양팔 조리 셀 1단계. ROS 없이 돈다.
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.choreography import CELL_JOBS  # noqa: E402
from frybot_arm.choreography import MOTION_DT  # noqa: E402
from frybot_arm.choreography import Choreographer  # noqa: E402
from frybot_arm.choreography import first_segment_sec  # noqa: E402
from frybot_arm.choreography import interpolate  # noqa: E402
from frybot_arm.cook_cell import CookCell  # noqa: E402


@pytest.fixture(scope='module')
def chor():
    """설정 파일 배치의 안무."""
    return Choreographer(CookCell())


def test_default_layout_ik_ok(chor):
    """설정 파일 배치에서 모든 IK 자세가 성공(5 mm 안)."""
    assert chor.ok, chor.failed()
    assert max(r.pos_err for _, r in chor.ik.values()) <= 0.005


def test_stir_assist_holds_wok(chor):
    """STIR_ASSIST: 한 구간, 웍 팔은 시작 자세에 정지, 그리퍼 닫고 엶."""
    plan = chor.plan('STIR_ASSIST')
    assert len(plan.phases) == 1
    ph = plan.phases[0]
    left = ph.subjobs[chor.cell.left]
    right = ph.subjobs[chor.cell.right]
    assert left.job == 'WOK_HOLD' and right.job == 'STIR_ASSIST'
    assert all(k.q == chor.cell.hold for k in left.keyframes)
    # 웍 팔 정지 시간이 오른팔 동작 전체를 덮음
    assert left.duration >= right.duration
    events = [k.event for k in right.keyframes if k.event]
    assert events == ['grip:spatula', 'release:spatula']
    # 키프레임 이름은 겹치지 않음(이벤트를 이름으로 찾음)
    labels = [k.label for k in right.keyframes]
    assert len(labels) == len(set(labels))
    # 웍 안에 들어가는 키프레임은 웍 위(hover) 사이에만 있음
    i0 = labels.index('a_hover')
    i1 = labels.index('a_hover#2')
    assert all(lb.startswith('a_stir') for lb in labels[i0 + 1:i1])
    assert ('tool', 'tool') in ph.exempt


def test_plate_pour_after_fetch(chor):
    """PLATE: 접시를 먼저 대고(fetch) 다음 구간에서 붓기(pour)."""
    plan = chor.plan('PLATE')
    assert [p.name for p in plan.phases] == ['fetch', 'pour']
    fetch, pour = plan.phases
    r = chor.cell.right
    assert fetch.subjobs[r].keyframes[-1].held == 'plate'
    assert pour.subjobs[chor.cell.left].job == 'POUR'
    # 붓는 동안 오른팔은 같은 자세에 머묾
    qs = {k.q for k in pour.subjobs[r].keyframes}
    assert len(qs) == 1
    ev = [k.event for k in pour.subjobs[chor.cell.left].keyframes]
    assert 'food:plate' in ev


def test_all_cell_jobs_start_end(chor):
    """셀 작업마다 오른팔은 대기 자세로 돌아오거나 접시를 든 채 끝남."""
    for job in CELL_JOBS:
        plan = chor.plan(job)
        last = plan.phases[-1].subjobs[chor.cell.right].keyframes[-1]
        if job == 'PLATE':
            assert last.held == 'plate'
        else:
            assert last.q == chor.poses['a_wait'] and last.held is None


def test_wok_toss_repeats_cycle(chor):
    """STIR_FRY: 주기 수 = 반올림(시간 / 1.2), 시작 자세로 끝남."""
    cell = chor.cell
    sub = chor.wok_toss(6.0)
    cyc = len(cell.toss.cycle)
    ramp = len(cell.toss.ramp_in) + len(cell.toss.ramp_out)
    assert cyc * cell.toss.dt == pytest.approx(1.2)
    assert len(sub.keyframes) == 1 + ramp + cyc * 5
    assert np.allclose(sub.keyframes[-1].q, cell.hold, atol=1e-3)
    dts = np.diff([k.t for k in sub.keyframes])
    assert np.allclose(dts, cell.toss.dt)
    # 화구 위가 아니면 0도 → 화구 이동(5.5초, 0.05초 간격)을 앞에 붙임
    longer = chor.wok_toss(6.0, at_hold=False)
    assert longer.duration == pytest.approx(sub.duration + 5.5, abs=0.06)
    assert MOTION_DT == pytest.approx(0.05)


def test_interpolate_and_first_segment():
    """키프레임 직선 보간과 첫 구간 시간."""
    kfs = [{'t': 1.0, 'q': [10.0] * 6}, {'t': 2.0, 'q': [20.0] * 6}]
    assert interpolate([0.0] * 6, kfs, 0.5) == [5.0] * 6
    assert interpolate([0.0] * 6, kfs, 1.5) == [15.0] * 6
    assert interpolate([0.0] * 6, kfs, 9.0) == [20.0] * 6
    assert first_segment_sec([0.0] * 6, [80.0] + [0.0] * 5, 40.0) == 2.0
