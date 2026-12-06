"""실측 지도 매장 시뮬(store_ops, cooking)과 실기기 기본값 고정.

[수정 2026-12-01] 신규. test_map_v06b 의 roadmap.json store 로 매장 기능을
켤 수 있고, 켜지 않은 값(실기기 real.launch.py 가 넘기는 값)에서는 예전처럼
접수·주문·조리가 거절되는지 본다. ROS 없이 Restaurant·FleetCore 만 쓴다.
"""
import math
import os
from pathlib import Path

import pytest

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control import layout  # noqa: E402
from frybot_control.fleet_core import FleetCore  # noqa: E402
from frybot_control.restaurant import Restaurant, RestaurantIO  # noqa: E402

MAP = 'test_map_v06b'
# 로봇 몸체 반길이(m, 12 cm) - 좌석 구역과 노드·통로 사이 여유 계산용
HALF = 0.062


class _IO(RestaurantIO):
    """임무 요청을 모아 두는 RestaurantIO 대역."""

    def __init__(self):
        self.tasks = []

    def submit_task(self, cb, **kw):
        """임무 요청을 기록만 한다."""
        self.tasks.append(kw)

    def fleet_command(self, cmd, target, arg=''):
        """관제 명령은 버린다."""

    def log(self, event, **f):
        """기록은 버린다."""

    def persist(self, table, row):
        """저장은 버린다."""


class _FleetIO:
    """FleetCore 출력을 모두 버리는 대역."""

    def __getattr__(self, name):
        return lambda *a, **k: None


# [수정 2026-12-01] 작업 지시 24 control B-08: 지도 환경 fixture 는
# conftest.v06b_map_env(시험 뒤 원래 값으로 되돌림)
pytestmark = pytest.mark.usefixtures('v06b_map_env')


def test_default_restaurant_rejects_on_measured_map():
    """store_ops 를 켜지 않은 실측 지도: 테이블 표가 비어 접수를 거절."""
    r = Restaurant(_IO())
    assert r.tables == {}
    ok, _, table, _ = r.check_in(2)
    assert not ok and table == 0
    ok, _, _ = r.place_order(1, [('FRIED', 1)])
    assert not ok


def test_store_tables_accept_check_in_and_order():
    """store 테이블을 주면 접수 -> GUIDE, 착석 뒤 주문 -> COOK 요청."""
    io = _IO()
    r = Restaurant(io, tables=layout.store_tables(MAP))
    assert sorted(r.tables) == [1, 2, 3, 4, 5, 6]
    ok, vid, tid, _ = r.check_in(4)
    assert ok and r.tables[tid]['seats'] == 4
    assert io.tasks[-1]['task_type'] == 'GUIDE'
    r.on_task_event(dict(task_id='G1', task_type='GUIDE', state='ARRIVED',
                         robot_id='pinky1', visit_id=vid, order_id=0,
                         item_id=0, table_id=tid))
    # [수정 2026-12-05] 착석 확인(편집장 요청): 도착 뒤 관리자 착석 확인
    assert r.admin('SEAT_CONFIRM', str(tid))[0]
    ok, _, _ = r.place_order(tid, [('FRIED', 1)])
    assert ok and io.tasks[-1]['task_type'] == 'COOK'


def test_default_fleet_rejects_cook_on_measured_map():
    """cooking 기본(실기기): 실측 지도의 COOK 은 지금처럼 거절."""
    core = FleetCore(_FleetIO(), robot_ids=['pinky1'], pv_base=0)
    with pytest.raises(ValueError, match='COOK'):
        core.submit_task('COOK', menu='FRIED', table_id=1)


def test_cooking_fleet_accepts_store_tasks():
    """cooking=True 면 COOK, DISH_RETURN 이 생겨 COLLECT 도 받음."""
    core = FleetCore(_FleetIO(), robot_ids=['pinky1'], pv_base=0,
                     cooking=True)
    for ty in ('COOK', 'GUIDE', 'SERVE', 'COLLECT'):
        assert core.submit_task(ty, menu='FRIED', table_id=1)
    assert core.graph.resolve('DISH_RETURN') == 'D1_STOP'


def test_store_json_only_where_defined():
    """store 키가 없는 지도(v06)는 None, v06b 는 테이블 6개와 조리 팔 2대."""
    assert layout.store_json('test_map_v06') is None
    assert layout.store_tables('test_map_v06') == {}
    s = layout.store_json(MAP)
    assert s['measured'] and len(s['tables']) == 6
    assert set(s['cook_arms']) == set(layout.COOK_ARMS)
    assert 'proto' in s['note'] or '가정' in s['note']


def _rect_dist(r, p):
    """점 p 에서 사각형 r=[x0, y0, x1, y1] 까지의 거리(안이면 0)."""
    dx = max(r[0] - p[0], 0.0, p[0] - r[2])
    dy = max(r[1] - p[1], 0.0, p[1] - r[3])
    return math.hypot(dx, dy)


def test_seat_zones_clear_of_roadmap():
    """좌석 구역이 노드·통로(로봇 반길이 포함)와 겹치지 않음."""
    s = layout.store_json(MAP)
    g = layout.Graph(MAP)
    for tid, t in s['tables'].items():
        for a, b in g.edges:
            (ax, ay), (bx, by) = g.nodes[a], g.nodes[b]
            for k in range(51):
                p = (ax + (bx - ax) * k / 50, ay + (by - ay) * k / 50)
                assert _rect_dist(t['zone'], p) > HALF, (tid, a, b, p)


def test_real_launch_does_not_turn_store_on():
    """실기기 런치의 store·cooking 인자 기본값이 꺼짐(false)인지.

    [수정 2026-12-01] 작업 지시 24 C: 주석 정정: 원문 '넘기지 않음'은
    store:=true 일 때 넘기므로 틀림.
    """
    root = Path(__file__).resolve().parents[2] / 'frybot_bringup' / 'launch'
    for name in ('real.launch.py', 'robots.launch.py'):
        text = (root / name).read_text()
        # [수정 2026-12-01] 작업 지시 20: real.launch.py 에 조리 팔 연결
        # 인자 cooking 이 생김. 기본은 꺼짐('false')이어야 함
        if name == 'real.launch.py':
            assert "('cooking', 'false')" in text, name
            # [수정 2026-12-01] 작업 지시 21: store 인자가 생김(기본 꺼짐).
            # store_ops 는 그 값만 넘김
            assert "('store', 'false')" in text, name
            assert "'store_ops': store" in text, name
            continue
        assert 'store_ops' not in text and "'cooking'" not in text, name
