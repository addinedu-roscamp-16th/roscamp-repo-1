"""지도별 로봇 간 안전 거리(작업 지시 70).

[수정 2026-12-17] 신규. 몸체 앞뒤 17.5 cm 에 맞춰 v06·v06b·v07·v08 만 0.20 m
를 쓰고, 함께 서지 못하는 노드 쌍은 v08 의 조리대 쌍 말고는 전과 같아야 한다.
"""
import itertools
import math

import pytest

from frybot_control import layout
from frybot_control.map_catalog import map_ids

MAPS = ['proto', *map_ids()]


def _pairs(graph, limit: float) -> set:
    """중심 거리가 limit 미만인 노드 쌍."""
    return {frozenset(p) for p in itertools.combinations(graph.nodes, 2)
            if math.dist(graph.nodes[p[0]], graph.nodes[p[1]]) < limit}


@pytest.mark.parametrize('name', MAPS)
def test_blocked_pairs_are_the_same_as_before(name):
    """막히는 노드 쌍은 0.155 m 일 때와 같다."""
    g = layout.Graph(name)
    now = {frozenset((a, b)) for a, near in g.conflict.items() for b in near}
    # v08 의 D1_IN-D1_STOP 은 처음에 17.7 cm 라 넣었음(지금은 13 cm)
    # [수정 2026-12-17] 작업 지시 72: 조리대 앞에서 도는 몸체 간격 때문에
    # 거리와 별도로 함께 잠그는 쌍(layout.LOCK_PAIRS_BY_MAP) 추가
    more = {frozenset(p) for p in (
        ('D1_IN', 'D1_STOP'), ('A1', 'A2'), ('B1', 'B2'))} \
        if name == 'test_map_v08' else set()
    assert now == _pairs(g, 0.155) | more


def test_values_per_map():
    """실기기 지도는 0.20 m, 가상 매장과 표에 없는 지도는 0.155 m."""
    for name in ('test_map_v07', 'test_map_v08'):
        g = layout.Graph(name)
        assert g.safe_dist == 0.20 and 'D1_IN' in g.conflict['D1_STOP']
    assert layout.Graph('proto').safe_dist == 0.155
    assert layout.safe_dist('test_map_v05') == 0.155


def test_v07_has_one_pair_and_no_room_above():
    """v07 은 D1_IN-D1_STOP 만 막히고, 0.21 m 면 홈 앞까지 막힌다."""
    g = layout.Graph('test_map_v07')
    assert _pairs(g, g.safe_dist) == {frozenset(('D1_IN', 'D1_STOP'))}
    assert frozenset(('H3', 'A5')) in _pairs(g, 0.21)
