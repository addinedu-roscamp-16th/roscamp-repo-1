"""앞의 것이 로봇·벽인지 가리는 계산(작업 지시 81, T-137).

[수정 2026-12-17] 신규. 로봇은 원점에서 +x 를 보고, 앞끝에서 8 cm 앞에
다른 로봇, 벽, 손(반지름 2 cm)을 놓는다. 스캔은 1도 간격으로 만든다.
"""
import json
import math
import pathlib
import types

import numpy as np
import pytest
from frybot_mobile import known_front as kf
from frybot_mobile import mobile_controller as mcm

NAV2 = pathlib.Path(__file__).parents[1] / 'config/nav2_store.yaml'
SHAPE = kf.footprint(str(NAV2))
OVER, REACH = 0.079, 0.079 + 0.13
GAP = 0.08                          # 앞끝에서 물체까지
FACE = 0.062 + GAP                  # 물체 앞면의 x
# [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(몸체 17 cm)
PARKED = (FACE + 0.108, 0.0, 0.0)   # 꽁무니를 보이고 선 로봇


def _map(folder: pathlib.Path, wall_x: float | None) -> str:
    """2 m 네모 지도(1 cm). wall_x 부터 2 cm 두께의 벽."""
    img = np.full((200, 200), 254, np.uint8)
    if wall_x is not None:
        k = round((wall_x + 1.0) * 100)
        img[:, k:k + 2] = 0
    (folder / 'm.pgm').write_bytes(b'P5 200 200 255\n' + img.tobytes())
    (folder / 'm.yaml').write_text(
        'image: m.pgm\nresolution: 0.01\norigin: [-1.0, -1.0, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(folder / 'm.yaml')


def _outline(pose: tuple) -> np.ndarray:
    """몸체 둘레의 점."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    k = np.linspace(0, 1, 200)[:, None]
    p = np.concatenate([np.array(a) * (1 - k) + np.array(b) * k for a, b in
                        zip(SHAPE, SHAPE[1:] + SHAPE[:1], strict=True)])
    return np.stack([pose[0] + c * p[:, 0] - s * p[:, 1],
                     pose[1] + s * p[:, 0] + c * p[:, 1]], 1)


def _hand(x: float, y: float, r: float = 0.02) -> np.ndarray:
    """손(원)의 둘레 점."""
    a = np.linspace(0, 2 * math.pi, 400)
    return np.stack([x + r * np.cos(a), y + r * np.sin(a)], 1)


def _wall(x: float) -> np.ndarray:
    """X 자리의 벽 점."""
    y = np.linspace(-0.5, 0.5, 2000)
    return np.stack([np.full_like(y, x), y], 1)


def _scan(*things) -> types.SimpleNamespace:
    """점들을 원점의 로봇 라이다로 본 스캔(가려진 점은 안 보임)."""
    p = np.concatenate(things) - (kf.LIDAR_X, 0.0)
    r = np.hypot(p[:, 0], p[:, 1])
    n = np.round(np.degrees(np.arctan2(p[:, 1], p[:, 0]) + math.pi))
    out = np.full(360, np.inf)
    np.minimum.at(out, n.astype(int) % 360, r)
    return types.SimpleNamespace(
        ranges=out.tolist(), angle_min=0.0,
        angle_increment=math.radians(1))


def _state(*robots) -> str:
    """관제 상태. robots: (이름, 자세, 나이, 믿을 수 있는지)."""
    return json.dumps({'robots': [
        {'id': n, 'x': p[0], 'y': p[1], 'yaw': p[2], 'pose_age': age,
         'pose_ok': ok} for n, p, age, ok in robots]})


def _known(tmp_path, wall=None, **kw) -> kf.KnownFront:
    return kf.KnownFront('pinky1', _map(tmp_path, wall), SHAPE, **kw)


def _gap(k, scan, now: float = 0.0) -> float:
    """설명되지 않는 것까지의 거리(앞끝 기준, cm)."""
    return (k.unknown(scan, (0.0, 0.0, 0.0), math.pi, 0.065, REACH, now)
            - OVER) * 100


def test_footprint_is_the_nav2_one():
    """몸체는 앞 6.2, 뒤 10.8, 옆 5.7 cm."""
    # [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(몸체 17 cm)
    assert SHAPE == ((0.062, 0.057), (0.062, -0.057), (-0.108, -0.057),
                     (-0.108, 0.057))


def test_only_a_robot(tmp_path):
    """로봇만 있으면 모두 설명된다. 내 이름의 자세는 쓰지 않는다."""
    k, scan = _known(tmp_path), _scan(_outline(PARKED))
    assert _gap(k, scan) == pytest.approx(8.0, abs=0.1)   # 아직 위치 모름
    k.on_state(_state(('pinky1', PARKED, 0.0, True)), 0.0)
    assert _gap(k, scan) < 10
    k.on_state(_state(('pinky2', PARKED, 0.1, True)), 0.0)
    assert _gap(k, scan) == math.inf


def test_only_a_wall(tmp_path):
    """지도에 있는 벽은 설명되고, 없는 벽은 안 된다."""
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    scan = _scan(_wall(FACE))
    assert _gap(_known(tmp_path / 'a', FACE), scan) == math.inf
    assert _gap(_known(tmp_path / 'b'), scan) == pytest.approx(8, abs=0.1)


def test_person_only(tmp_path):
    """손만 있으면 설명되지 않는다."""
    assert _gap(_known(tmp_path), _scan(_hand(FACE + 0.02, 0.0))) < 8.1


@pytest.mark.parametrize('y', [-0.05, 0.0, 0.05])
def test_hand_beside_a_robot(tmp_path, y):
    """로봇이 더 가까워도, 사이에 낀 손이 보이면 설명되지 않는다."""
    k = _known(tmp_path)
    k.on_state(_state(('pinky2', PARKED, 0.1, True)), 0.0)
    # 몸체 앞으로 5 cm 나온 손
    assert _gap(k, _scan(_outline(PARKED), _hand(FACE - 0.03, y))) < 8
    # 오른쪽 반만 막은 로봇의 옆(더 먼 곳)에 있는 손
    side = (PARKED[0], -0.06, 0.0)
    k.on_state(_state(('pinky2', side, 0.1, True)), 0.0)
    got = _gap(k, _scan(_outline(side), _hand(FACE + 0.03, 0.05)))
    assert 8.5 < got < 10


def test_hand_in_front_of_a_wall(tmp_path):
    """벽 앞으로 나온 손은 설명되지 않는다."""
    k = _known(tmp_path, FACE)
    assert _gap(k, _scan(_wall(FACE), _hand(FACE - 0.03, 0.0))) < 4


@pytest.mark.parametrize(('age', 'wait', 'ok', 'known'), [
    (0.2, 0.7, True, True), (0.2, 0.9, True, False), (1.1, 0.0, True, False),
    (0.0, 0.0, False, False)])
def test_old_or_doubtful_pose(tmp_path, age, wait, ok, known):
    """관제가 받은 뒤와 여기 온 뒤를 더해 1초가 넘으면 쓰지 않는다."""
    k = _known(tmp_path)
    k.on_state(_state(('pinky2', PARKED, age, ok)), 5.0)
    got = _gap(k, _scan(_outline(PARKED)), 5.0 + wait)
    assert (got == math.inf) is known


@pytest.mark.parametrize('text', [
    '', '{', '[]', '{"robots": [{"id": "pinky2"}]}',
    '{"robots": [{"id": "pinky2", "x": 0, "y": 0, "yaw": 0}]}',
    ('{"robots": [{"id": "pinky2", "x": null, "y": 0, "yaw": 0, '
     '"pose_ok": true, "pose_age": 0}]}')])
def test_broken_state_is_not_used(tmp_path, text):
    """깨진 값이나 예전 관제의 상태는 쓰지 않는다."""
    k = _known(tmp_path)
    k.on_state(text, 0.0)
    assert k.others(0.0) == []


@pytest.mark.parametrize(('off', 'known'), [
    ((0.01, 0.0, 0.0), True), ((0.02, 0.0, 0.0), True),
    ((0.029, 0.0, 0.0), True), ((0.031, 0.0, 0.0), False),
    ((0.04, 0.0, 0.0), False), ((-0.04, 0.0, 0.0), True),
    ((0.0, 0.0, math.radians(5)), True),
    ((0.0, 0.0, math.radians(-5)), True),
    ((0.02, 0.0, math.radians(5)), True)])
def test_pose_error(tmp_path, off, known):
    """보고 위치가 어긋난 만큼. 3 cm 까지는 로봇으로 본다.

    보고가 실제보다 앞(내 쪽)이면 점이 몸체 안에 들어가 더 잘 맞는다.
    """
    k = _known(tmp_path)
    said = tuple(a + b for a, b in zip(PARKED, off, strict=True))
    k.on_state(_state(('pinky2', said, 0.1, True)), 0.0)
    assert (_gap(k, _scan(_outline(PARKED))) == math.inf) is known


@pytest.mark.parametrize('tol', [0.02, 0.03, 0.04])
def test_tolerance_edge(tmp_path, tol):
    """허용 오차 경계에서 벽과 몸체가 같게 움직인다."""
    k = _known(tmp_path, FACE, tol=tol)
    k.on_state(_state(('pinky2', (0.5, 0.5, 0.0), 0.0, True)), 0.0)
    # [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(몸체 17 cm)
    edge = 0.5 - 0.108
    for d, want in ((tol - 0.001, True), (tol + 0.001, False)):
        assert k._wall(0.14 - d, 0.005) is want    # 벽 앞면은 칸 경계
        got = kf._to_body(edge - d, 0.5, k.others(0.0)[0], SHAPE)
        assert (got <= tol) is want
    assert not k._wall(-5.0, 9.0)        # 지도 밖


def test_missing_map(tmp_path):
    """지도 그림이 없으면 만들지 못한다."""
    y = _map(tmp_path, None)
    (tmp_path / 'm.pgm').unlink()
    with pytest.raises(OSError, match='지도 그림'):
        kf.KnownFront('pinky1', y, SHAPE)


class _Step:
    """_person_step 만 돌리는 가짜 시계."""

    def __init__(self, monkeypatch, known) -> None:
        self.t = 0.0
        monkeypatch.setattr(mcm, 'time', types.SimpleNamespace(
            time=lambda: 1000.0 + self.t, monotonic=lambda: self.t))
        c = self.c = mcm.MobileController.__new__(mcm.MobileController)
        say = types.SimpleNamespace(info=lambda s: None, warn=lambda s: None)
        c.get_logger = lambda: say
        c.rid, c.x, c.y, c.yaw = 'pinky1', 0.0, 0.0, 0.0
        c.lidar_yaw, c.front_half_w, c.front_overhang = math.pi, 0.065, OVER
        c.person_slow_d, c.person_stop_d = 0.30, 0.10
        c.person_go_d, c.person_clear_d = 0.13, 0.35
        # [수정 2026-12-23] 작업 지시 97: guest_track_stale 기본값 1.5 -> 3.0
        c.person_lost, c.track_stale, c.track = 1.0, 3.0, None
        c.person_mode, c.person_at, c.person_since = '', 0.0, 0.0
        c.known, c.known_since = known, None
        c.front_wanted = 1e9
        c.front_since = 0.0
        c._loc_lost = lambda: False

    def __call__(self, scan, sec: float = 0.1) -> str:
        """SEC 초 동안 같은 스캔으로 돌리고 마지막 상태를 준다."""
        c = self.c
        for _ in range(round(sec / 0.1)):
            self.t += 0.1
            c.person_t = c.person_seen = self.t
            c.last_scan = scan
            c.front, c.front_t = c._front_min(scan), 1000.0 + self.t
            if c.known is not None:
                c.known.on_state(
                    _state(('pinky2', PARKED, 0.1, True)), self.t)
            mode = c._person_step(True)
        return mode


def test_robot_slows_and_hand_stops(tmp_path, monkeypatch):
    """로봇 앞은 감속만, 손이 끼면 서고, 손을 빼면 1초 뒤 감속으로 간다."""
    step = _Step(monkeypatch, _known(tmp_path))
    bare = _scan(_outline(PARKED))
    hand = _scan(_outline(PARKED), _hand(FACE - 0.03, 0.04))
    assert step(bare, 3.0) == 'SLOW'
    assert step(hand) == 'STOP'
    assert step(bare, 0.9) == 'STOP'
    assert step(hand) == 'STOP'          # 다시 보이면 처음부터 셈
    assert step(bare, 0.9) == 'STOP'
    assert step(bare, 0.3) == 'SLOW'


def test_stop_opens_at_once_when_clear(tmp_path, monkeypatch):
    """아무것도 없이 트이면 전처럼 바로 풀린다."""
    step = _Step(monkeypatch, _known(tmp_path))
    assert step(_scan(_hand(FACE - 0.05, 0.0))) == 'STOP'
    assert step(_scan(_hand(0.5, 0.0))) == 'SLOW'


@pytest.mark.parametrize('why', ['map', 'lost'])
def test_unknown_stops_at_a_robot(tmp_path, monkeypatch, why):
    """지도를 못 읽었거나 내 위치를 모르면 로봇 앞에서도 선다."""
    step = _Step(monkeypatch, None if why == 'map' else _known(tmp_path))
    if why == 'lost':
        step.c._loc_lost = lambda: True
    assert step(_scan(_outline(PARKED))) == 'STOP'
