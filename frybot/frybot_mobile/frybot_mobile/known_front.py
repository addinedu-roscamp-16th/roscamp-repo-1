"""앞에 있는 것이 다른 로봇이나 벽인지 가린다(작업 지시 81, T-137).

[수정 2026-12-17] 작업 지시 81: 신규. 사람이 카메라에 보일 때, 앞 띠 안의
라이다 점이 하나도 빠짐없이 다른 로봇의 몸체나 지도 벽 자리와 맞으면 사람이
아니라고 본다. 다른 로봇의 위치는 관제가 내는 /fms/state 에서 읽는다(로봇끼리는
서로의 토픽을 듣지 못함, T-38). 오래됐거나 불확실한 위치는 쓰지 않는다.
모르는 점은 사람으로 본다.
"""
from __future__ import annotations

import ast
import json
import math
import os

import cv2
import numpy as np
import yaml

LIDAR_X = -0.017  # 라이다는 몸 중심보다 1.7 cm 뒤(URDF rplidar_mount)
MIN_R = 0.06      # 이보다 가까운 값은 자기 몸·무효(_front_min 과 같음)


def footprint(nav2_yaml: str) -> tuple:
    """Nav2 설정에서 몸체 꼭짓점(m, 중심 기준, 볼록)을 읽는다.

    Args:
        nav2_yaml: nav2_store.yaml 경로.

    Returns:
        ((x, y), ...) 둘레 순서.

    Raises:
        OSError: 파일을 못 읽을 때.
        ValueError: footprint 줄이 없을 때.
    """
    with open(nav2_yaml, encoding='utf-8') as stream:
        for line in stream:
            key, _, value = line.strip().partition(':')
            if key == 'footprint':
                return tuple(tuple(p) for p in
                             ast.literal_eval(ast.literal_eval(value.strip())))
    raise ValueError(f'{nav2_yaml}: footprint 가 없음')


def _to_body(px: float, py: float, pose: tuple, shape: tuple) -> float:
    """점에서 자세 pose 에 놓인 몸체까지의 거리(안쪽은 0)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = px - pose[0], py - pose[1]
    u, v = c * dx + s * dy, -s * dx + c * dy     # 그 로봇 기준 좌표
    best, sides = math.inf, set()
    for (ax, ay), (bx, by) in zip(shape, shape[1:] + shape[:1], strict=True):
        ex, ey = bx - ax, by - ay
        sides.add(ex * (v - ay) - ey * (u - ax) > 0)
        t = ((u - ax) * ex + (v - ay) * ey) / (ex * ex + ey * ey)
        t = min(1.0, max(0.0, t))
        best = min(best, math.hypot(u - ax - t * ex, v - ay - t * ey))
    return 0.0 if len(sides) == 1 else best


class KnownFront:
    """앞 띠의 점을 다른 로봇 몸체와 지도 벽에 맞춰 본다."""

    def __init__(self, rid: str, map_yaml: str, shape: tuple,
                 tol: float = 0.03, max_age: float = 1.0) -> None:
        """지도 벽을 읽는다.

        Args:
            rid: 이 로봇 이름.
            map_yaml: 지도 yaml 경로.
            shape: 몸체 꼭짓점(footprint).
            tol: 이만큼(m) 안이면 몸체나 벽으로 봄.
            max_age: 이보다(초) 오래된 다른 로봇 위치는 쓰지 않음.

        Raises:
            OSError: 지도를 못 읽을 때.
            KeyError: 지도 yaml 에 필요한 값이 없을 때.
        """
        self.rid, self.shape, self.tol, self.max_age = rid, shape, tol, max_age
        with open(map_yaml, encoding='utf-8') as stream:
            meta = yaml.safe_load(stream)
        path = os.path.join(os.path.dirname(map_yaml), meta['image'])
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise OSError(f'지도 그림을 읽지 못함: {path}')
        dark = img / 255.0 if meta.get('negate') else 1.0 - img / 255.0
        # 아래 줄이 y 원점이 되게 뒤집음
        self.occ = np.flipud(dark > meta['occupied_thresh'])
        self.res, self.org = meta['resolution'], meta['origin'][:2]
        self._msg, self._at, self._parsed = '', -math.inf, None

    def on_state(self, data: str, now: float) -> None:
        """관제 상태(/fms/state)를 받아 둔다. 쓸 때만 푼다.

        Args:
            data: JSON 문자열.
            now: 받은 시각(단조 시계, 초).
        """
        self._msg, self._at, self._parsed = data, now, None

    def others(self, now: float) -> list[tuple]:
        """위치를 믿을 수 있는 다른 로봇의 자세 [(x, y, yaw)].

        Args:
            now: 단조 시계(초).
        """
        if now - self._at > self.max_age:
            return []
        if self._parsed is None:
            self._parsed = []
            try:
                for r in json.loads(self._msg)['robots']:
                    if r['id'] != self.rid and r['pose_ok']:
                        self._parsed.append(
                            (float(r['pose_age']),
                             (float(r['x']), float(r['y']), float(r['yaw']))))
            except (ValueError, KeyError, TypeError):
                self._parsed = []   # 예전 관제(새 값 없음)나 깨진 값
        wait = now - self._at
        return [p for age, p in self._parsed if age + wait <= self.max_age]

    def _wall(self, px: float, py: float) -> bool:
        """점에서 tol 안에 벽 칸이 있는지."""
        fx, fy = (px - self.org[0]) / self.res, (py - self.org[1]) / self.res
        k = self.tol / self.res
        i0, i1 = max(0, math.floor(fx - k)), math.floor(fx + k) + 1
        j0, j1 = max(0, math.floor(fy - k)), math.floor(fy + k) + 1
        j, i = np.nonzero(self.occ[j0:max(j0, j1), i0:max(i0, i1)])
        if not len(i):
            return False
        # 칸(한 변 1)의 가장 가까운 자리까지
        dx = np.maximum(np.maximum(i + i0 - fx, fx - i - i0 - 1), 0.0)
        dy = np.maximum(np.maximum(j + j0 - fy, fy - j - j0 - 1), 0.0)
        return bool((np.hypot(dx, dy) <= k + 1e-9).any())

    # [수정 2026-12-17] 작업 지시 85(T-149): 신규(충돌 확인용)
    def wall_at(self, u: float, v: float, pose: tuple) -> bool:
        """로봇 기준 점 (u, v)가 지도 벽 자리인지.

        Args:
            u: 앞 방향(m).
            v: 왼쪽 방향(m).
            pose: 이 로봇의 (x, y, yaw).
        """
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return self._wall(pose[0] + c * u - s * v, pose[1] + s * u + c * v)

    def unknown(self, scan, pose: tuple, lidar_yaw: float, half_w: float,
                reach: float, now: float) -> float:
        """앞 띠에서 설명되지 않는 가장 가까운 점까지의 거리.

        Args:
            scan: 라이다 스캔(LaserScan).
            pose: 이 로봇의 (x, y, yaw).
            lidar_yaw: 라이다가 돌아 붙은 각도(rad).
            half_w: 띠의 옆 폭(좌우 m).
            reach: 이보다(라이다 기준 앞 방향 m) 먼 점은 보지 않음.
            now: 단조 시계(초).

        Returns:
            라이다 기준 앞 방향 거리(m). 모두 설명되면 inf.
        """
        x, y, yaw = pose
        lx = x + LIDAR_X * math.cos(yaw)
        ly = y + LIDAR_X * math.sin(yaw)
        others, best = self.others(now), math.inf
        for i, r in enumerate(scan.ranges):
            if not MIN_R <= r <= 2.0 * reach:   # 앞 60도면 r 은 두 배까지
                continue
            a = scan.angle_min + i * scan.angle_increment + lidar_yaw
            ahead, side = r * math.cos(a), r * math.sin(a)
            if (ahead > min(reach, best) or abs(side) > half_w
                    or ahead < 0.5 * r):        # 앞 +-60도 밖
                continue
            px, py = lx + r * math.cos(a + yaw), ly + r * math.sin(a + yaw)
            if not (self._wall(px, py) or any(
                    _to_body(px, py, o, self.shape) <= self.tol + 1e-9
                    for o in others)):
                best = ahead
        return best
