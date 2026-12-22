# [수정 2026-12-17] 작업 지시 70: 신규
# [수정 2026-12-22] 작업 지시 96(T-155): 몸체 17.0 cm 기준으로 숫자 갱신
"""로봇 두 대의 몸체 사이 간격을 구한다(ROS 없음).

중심 거리가 같아도 방향에 따라 닿는다(나란히 11.4, 앞뒤로 17.0, 뒤끼리
21.6 cm, 2026-12-22 몸체 기준). 몸체 크기는 Nav2 와 같은 nav2_store.yaml 의
footprint 를 읽는다.
"""
from __future__ import annotations

import ast
import functools
import math
import pathlib

import yaml

# [수정 2026-12-17] 팀 저장소(frybot/)와 우리 작업 공간(src/frybot/)
# 어느 쪽에서도 찾게 함(전에는 팀 저장소에서 파일을 못 찾음)
_ROOT = pathlib.Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src' if (_ROOT / 'src/frybot').is_dir() else _ROOT
NAV2 = _SRC / 'frybot/frybot_mobile/config/nav2_store.yaml'


@functools.cache
def body(path: pathlib.Path = NAV2) -> tuple:
    """Nav2 설정에서 몸체 꼭짓점(m, 중심 기준, 볼록)을 읽는다.

    Args:
        path: nav2_store.yaml.

    Returns:
        ((x, y), ...) 둘레 순서.

    Raises:
        ValueError: 지역·전역 costmap 의 footprint 가 서로 다를 때.
    """
    data = yaml.safe_load(pathlib.Path(path).read_text())
    shapes = [tuple(tuple(p) for p in ast.literal_eval(
        data[k][k]['ros__parameters']['footprint']))
        for k in ('local_costmap', 'global_costmap')]
    if shapes[0] != shapes[1]:
        raise ValueError(f'{path}: 지역·전역 footprint 가 다릅니다 {shapes}')
    return shapes[0]


def known(yaw: float | None) -> bool:
    """방향 값을 쓸 수 있는지."""
    return yaw is not None and math.isfinite(yaw)


def corners(pose: tuple, shape: tuple) -> list[tuple]:
    """자세 (x, y, yaw)에 놓은 몸체의 꼭짓점."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [(pose[0] + c * u - s * v, pose[1] + s * u + c * v)
            for u, v in shape]


def _to_edges(point: tuple, poly: list[tuple]) -> float:
    """점에서 다각형 둘레까지의 거리."""
    best = math.inf
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1], strict=True):
        dx, dy = bx - ax, by - ay
        t = ((point[0] - ax) * dx + (point[1] - ay) * dy) / (dx * dx + dy * dy)
        t = min(1.0, max(0.0, t))
        best = min(best, math.dist(point, (ax + t * dx, ay + t * dy)))
    return best


def _split(p: list[tuple], q: list[tuple]) -> float:
    """변(p)에 수직인 축들에서 가장 크게 떨어진 거리(겹치면 음수)."""
    best = -math.inf
    for (ax, ay), (bx, by) in zip(p, p[1:] + p[:1], strict=True):
        size = math.hypot(bx - ax, by - ay)
        nx, ny = (by - ay) / size, (ax - bx) / size
        u = [x * nx + y * ny for x, y in p]
        v = [x * nx + y * ny for x, y in q]
        best = max(best, min(v) - max(u), min(u) - max(v))
    return best


def gap(a: tuple, b: tuple, shape: tuple | None = None) -> float:
    """두 로봇 몸체 사이의 최소 간격(m).

    방향을 모르는 로봇(None, nan)은 어느 쪽으로 서 있어도 들어가는 원(중심에서
    가장 먼 모서리까지, 12.2 cm)으로 본다. 실제보다 가깝게 나오는 쪽이다.

    Args:
        a: 로봇 하나의 (x, y, yaw).
        b: 다른 로봇의 (x, y, yaw).
        shape: 몸체 꼭짓점. None 이면 body().

    Returns:
        간격. 닿으면 0, 겹치면 음수(겹친 깊이).
    """
    shape = shape or body()
    radius = max(math.hypot(*p) for p in shape)
    if not known(a[2]) and not known(b[2]):
        return math.dist(a[:2], b[:2]) - 2 * radius
    if not known(a[2]) or not known(b[2]):
        circle, robot = (b, a) if known(a[2]) else (a, b)
        poly = corners(robot, shape)
        edge = _to_edges(circle[:2], poly)
        inside = _split(poly, [circle[:2]]) < 0
        return (-edge if inside else edge) - radius
    p, q = corners(a, shape), corners(b, shape)
    split = max(_split(p, q), _split(q, p))
    if split <= 0:
        return split
    return min(min(_to_edges(k, q) for k in p),
               min(_to_edges(k, p) for k in q))
