"""JetCobot 280 기구학 시험(FK ↔ IK 왕복, 웍 위치, 웍질 생성 대 팀 동작).

[수정 2026-12-01] 신규: 양팔 조리 셀 1단계. ROS 없이 돈다.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.cook_cell import CookCell  # noqa: E402
from frybot_arm.kinematics import TEAM_LIMITS_DEG  # noqa: E402
from frybot_arm.kinematics import ArmModel  # noqa: E402
from frybot_arm.wok_toss import TossMaker  # noqa: E402

MODEL = ArmModel()


def test_limits_are_team_values_within_urdf():
    """관절 한계는 팀 값과 URDF 중 좁은 쪽(J1 은 URDF 167.997)."""
    for (lo, hi), (tlo, thi) in zip(MODEL.limits_deg, TEAM_LIMITS_DEG,
                                    strict=True):
        assert lo >= tlo - 1e-9 and hi <= thi + 1e-9
    assert abs(MODEL.limits_deg[1][1] - 140.0) < 0.01


def test_fk_ik_roundtrip():
    """여러 자세의 FK 플랜지를 IK 로 다시 풀면 5 mm, 3도 안."""
    rng = np.random.default_rng(1)
    for _ in range(15):
        q = [rng.uniform(lo * 0.6, hi * 0.6) for lo, hi in MODEL.limits_deg]
        q[2] = -abs(q[2]) - 20.0
        tf = MODEL.flange(q)
        res = MODEL.ik(tf[:3, 3], axis=tf[:3, 2], seeds=[q])
        assert res.ok, res
        assert res.pos_err < 0.005 and res.axis_err_deg < 3.0


def test_wok_over_burner_at_toss_start():
    """웍질 시작 자세에서 웍 바닥 중심이 화구 위, 입구는 위를 봄."""
    cell = CookCell()
    wok = cell.wok_frame(cell.hold)
    bx, by = cell.layout['burner']
    assert np.hypot(wok[0, 3] - bx, wok[1, 3] - by) < 0.002
    assert wok[2, 2] > 0.99


def test_toss_maker_matches_team_motion():
    """팀 맵 값(화구 (0.150, -0.179), 손잡이 210도)으로 만든 웍질이 팀
    확정 동작 2 의 관절 범위와 비슷함(URDF J2 높이 8 mm 차이 등으로
    관절별 7도 안)."""
    cell = CookCell()
    toss = TossMaker(MODEL).make((0.150, -0.179), 210.0)
    assert toss.ok
    ours = np.array([toss.start] + toss.ramp_in + toss.cycle
                    + toss.ramp_out)
    team = np.array(cell.load_team_toss())
    assert np.all(np.abs(ours.min(0) - team.min(0)) < 7.0)
    assert np.all(np.abs(ours.max(0) - team.max(0)) < 7.0)
    # 한 칸(0.05초) 변화도 팀 동작과 비슷
    step = np.abs(np.diff(ours, axis=0)).max()
    assert step < 10.0


def test_generated_toss_within_limits():
    """설정 배치의 웍질·이동이 관절 한계(팀 값) 안."""
    cell = CookCell()
    for q in ([cell.toss.start] + cell.toss.ramp_in + cell.toss.cycle
              + cell.toss.ramp_out + cell.motions['approach']):
        assert MODEL.within_limits(q), q
