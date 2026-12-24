"""[수정 2026-12-21] 튀김 셀 작업(COOK_FRIED_CHICKEN) 이름 동작 순서와 관제 fry_time 대기.

사용자 지시(12-21): 관제가 메시지 1개를 보내면 마스터가 튀김 전체를 맡는다. 튀김 대기는
관제 params 의 fry_time, 없으면 600 s.
"""
import math
from pathlib import Path

import pytest

from frybot_arm import tool_motion
from frybot_arm.master_controller import NAMED_PASS_KEYS, wait_sec

CFG = Path(__file__).resolve().parents[1] / 'config' / 'cell_motions.yaml'


def _chicken():
    return tool_motion.load_config(str(CFG))['COOK_FRIED_CHICKEN']


def test_chicken_named_order():
    """튀김: fry(aa85 fry_time 대기 → 튀김 전체) → handoff(aa85 초기자세).

    [수정 2026-12-21] aa1f 이송은 조리 순서에서 빠짐(서빙 LOAD 로 이송)
    """
    m = _chicken()
    assert m['mode'] == tool_motion.PLAY_NAMED
    assert [name for name, _ in m['phases']] == ['fry', 'handoff']
    assert set(m['phases'][0][1]) == {'cook_arm_a'}
    fry = m['phases'][0][1]['cook_arm_a']
    # [수정 2026-12-23] 맨 앞에 1번 칸 접시 준비
    assert fry[0][:2] == ('motion', 'MOTION_READY_FRY_PLATE')
    assert fry[1] == ('wait', 'fry_time', 600.0)
    assert fry[2][:2] == ('motion', 'MOTION_COOK_FRIED_CHICKEN')
    toss = tool_motion.load_config(str(CFG))['COOK_FRIED_CHICKEN_TOSS']['phases'][0][1]['cook_arm_a']
    assert toss[:3] == fry and toss[3][:2] == ('motion', 'MOTION_CELL_RETURN')
    hand = m['phases'][1][1]
    assert [i[1] for i in hand['cook_arm_a']] == ['MOTION_CELL_RETURN']
    assert set(hand) == {'cook_arm_a'}


def test_planned_time_counts_default_wait():
    """예상 시간에는 기본 대기 600 s 가 들어감(lane_sec 는 마지막 값을 더함)."""
    fry = _chicken()['phases'][0][1]['cook_arm_a']
    assert tool_motion.lane_sec(fry) == pytest.approx(75.0 + 600.0 + 200.0)      # [수정 2026-12-23] 접시 준비 75 s


@pytest.mark.parametrize('params, want', [
    ({'fry_time': 2.0}, 2.0),
    ({'fry_time': 600}, 600.0),
    ({}, 600.0),
    ({'fry_time': 0}, 600.0),
    ({'fry_time': -3}, 600.0),
    ({'fry_time': True}, 600.0),
    ({'fry_time': 'x'}, 600.0),
    ({'fry_time': math.inf}, 600.0),
    ({'fry_time': math.nan}, 600.0),
])
def test_wait_uses_control_fry_time(params, want):
    assert wait_sec(('wait', 'fry_time', 600.0), params) == want


def test_plain_wait_unchanged():
    assert wait_sec(('wait', 2.0), {'fry_time': 9.0}) == 2.0


def test_fry_time_reaches_master_params():
    assert 'fry_time' in NAMED_PASS_KEYS


@pytest.mark.parametrize('item', [
    {'wait': 5.0, 'param': ''},
    {'wait': 5.0, 'param': 3},
    {'wait': 0, 'param': 'fry_time'},
    {'wait': 5.0, 'param': 'fry_time', 'x': 1},
])
def test_bad_param_wait_rejected(item):
    spec = {'phases': [{'name': 'p', 'cook_arm_a': [item, 'MOTION_HOME']}]}
    with pytest.raises(ValueError, match='대기'):
        tool_motion.load_named('J', spec, {'MOTION_HOME': 1.0})


def test_chicken_motion_has_longer_result_limit():
    """[수정 2026-12-21] 튀김 전체만 하위 작업 제한 400 s(관제 420 s 안), 나머지는 기본."""
    from frybot_arm.master_controller import NAMED_RESULT_SEC
    assert NAMED_RESULT_SEC == {'MOTION_COOK_FRIED_CHICKEN': 400.0}


def test_named_motion_passes_limit_to_dispatch():
    """_named_motion 이 그 동작의 제한을 _dispatch 의 timeout 으로 넘김."""
    from types import SimpleNamespace
    from frybot_arm.master_controller import ArmMasterController
    m = ArmMasterController.__new__(ArmMasterController)
    m.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    seen = []
    m._dispatch = lambda gh, req, timeout=None, pulse=None, stop=None, on_fail=None: (
        seen.append(timeout) or ('', {}))
    gh = SimpleNamespace(request=SimpleNamespace(task_id='t', job='COOK_FRIED_CHICKEN'))
    for job in ('MOTION_COOK_FRIED_CHICKEN', 'MOTION_CELL_RETURN'):
        assert m._named_motion(gh, 'cook_arm_a', job, 1.0, 'p', {}, lambda: '',
                               (0, 1, 1)) == 'OK'
    assert seen == [400.0, None]
