"""로봇 번호(id 끝 숫자 전체)와 정체 우선순위.

[수정 2026-12-05] 신규 (작업 지시 29 Q-3): _rank 와 world_node 마커가 id 끝
한 자리만 봐 pinky1 과 pinky11 이 같은 번호였다.
"""
import types

import pytest

from frybot_control import fleet_core
from frybot_control.fleet_core import robot_number


@pytest.mark.parametrize('rid, num', [
    ('pinky1', 1), ('pinky11', 11), ('pinky10', 10), ('pinky', 0),
    ('arm_a', 0), ('7', 7)])
def test_robot_number(rid, num):
    """끝 숫자 전체, 없으면 0."""
    assert robot_number(rid) == num


def test_rank_orders_by_full_number():
    """임무가 같으면 번호가 작은 로봇이 앞(pinky2 > pinky11)."""
    rank = fleet_core.FleetCore._rank

    def robot(rid):
        return types.SimpleNamespace(id=rid, task=None)

    assert rank(None, robot('pinky1')) != rank(None, robot('pinky11'))
    assert rank(None, robot('pinky2')) > rank(None, robot('pinky11'))
    assert rank(None, robot('pinky1')) == (0, -1)
