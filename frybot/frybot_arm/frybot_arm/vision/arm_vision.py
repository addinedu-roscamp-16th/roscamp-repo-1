"""팔 손목 카메라 처리(공용): 접시 안쪽 테두리, AMR 트레이 파란 홈, 배경 맞춤, 스냅샷, 팔별 보정값.

[신규 2026-12-18] aa1f 탭: 실험 폴더(experiments/aa1f, wrist_ref)에서 2026-12-17
실물로 확인한 검출을 옮김. 수치와 순서는 실험과 같다(같은 사진이면 같은 값).
aa1f(jetcobot_aa1f)가 먼저 쓰고, aa85(cook_arm_a)도 같은 모듈을 쓸 예정.
  - 접시: 흰 접시 면이 검은 테두리 띠로 둘러싸인 구멍(rim_ring.detect, ink black).
    테두리 '안쪽' 경계를 재므로 접시 뒤 배경(카펫)과 상관없다.
  - 홈: AMR 트레이의 파란 칠 사각형(tray_vision.groove).
  - 배경 맞춤: 관측 자세 사진을 기준 사진에 ECC(회전+이동)로 맞춤. 손목
    카메라가 실행마다 조금씩 돌아가 붙어 있어서(같은 관절값에 수십 px) 매번
    잼(cycle.cam_register).
  - 스냅샷: Pi 카메라 송신기의 TCP 스냅샷('SNAP\\n' → 'PNG1' + 길이 + PNG).
  - 보정값: 팔마다 다르므로 arm_data/<팔 이름>/calib.json 에 따로 두고
    calib(팔 이름)으로 읽는다(예: calib('jetcobot_aa1f'), 나중에 calib('cook_arm_a')).
    같은 폴더의 사진(배경 기준 등)은 data_file(팔 이름, 파일 이름).
보정값 읽기는 numpy·OpenCV 없이 된다. 사진 처리는 OpenCV 가 있어야 한다(없으면
cv2 가 None 이고 available() 이 False).
"""
import json
import os
from pathlib import Path
import socket
import struct

import numpy as np

try:
    import cv2
except ImportError:      # 팔 Pi 에 OpenCV 가 없으면 사진 처리만 못 함
    cv2 = None

DATA = Path(__file__).resolve().parents[1] / 'arm_data'  # [수정 2026-12-19] vision/ 로 옮김
ARMS = ('jetcobot_aa1f', 'cook_arm_a', 'cook_arm_b')   # joint_motion.DEVICE_IDS 의 팔 이름


def available() -> bool:
    """사진 처리(OpenCV)를 쓸 수 있는지."""
    return cv2 is not None


def calib(arm_id: str) -> dict:
    """팔 하나의 카메라 보정값(arm_data/<arm_id>/calib.json).

    Raises:
        KeyError: 모르는 팔. FileNotFoundError: 그 팔의 보정값이 아직 없음.
    """
    if arm_id not in ARMS:
        raise KeyError(f'unknown arm {arm_id!r}')
    data = json.loads((DATA / arm_id / 'calib.json').read_text(encoding='utf-8'))
    if data.get('arm') != arm_id:
        raise ValueError(f'calib.json of {arm_id} says arm={data.get("arm")!r}')
    return data


def data_file(arm_id: str, name: str) -> Path:
    """팔 보정 폴더의 파일 경로(배경 기준 사진 등)."""
    if arm_id not in ARMS:
        raise KeyError(f'unknown arm {arm_id!r}')
    return DATA / arm_id / name


def camera(arm_id: str, cal: dict | None = None) -> tuple:
    """그 팔의 카메라 송신기 스냅샷 주소. 환경 변수 FRYBOT_CAMERA_<팔 이름 대문자>=호스트:포트 가 우선."""
    env = os.environ.get('FRYBOT_CAMERA_' + arm_id.upper())
    if env:
        host, port = env.rsplit(':', 1)
        return host, int(port)
    cam = (cal or calib(arm_id))['camera']
    return cam['host'], int(cam['port'])


def imread(path):
    """사진 파일 읽기(BGR)."""
    return cv2.imread(str(path))


def imwrite(path, img) -> None:
    """사진 파일 쓰기."""
    cv2.imwrite(str(path), img)

# ---- 접시 안쪽 테두리 (wrist_ref/rim_ring.py, ink='black') ----


def _hsv(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).astype(np.float32)
    return hsv[..., 0], hsv[..., 1], hsv[..., 2]


def _clean(m, close=5):
    m = cv2.morphologyEx(m.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((close, close), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def ink_mask(img, close=5, dark=0.55, top=120):
    """검은 테두리: 주변 흰색보다 확실히 어두운 곳(색상은 보지 않음). close: 끊긴 칠을 잇는 폭(px).

    dark, top: 둘레 흰색의 이 비율보다, 그리고 이 밝기보다 어두우면 칠.
    """
    _, _, v = _hsv(img)
    white = cv2.dilate(cv2.GaussianBlur(v, (0, 0), 2), np.ones((41, 41), np.uint8))
    return _clean(v < np.minimum(dark * white, top), close)


def inkness(img):
    """테두리 칠의 정도(주변 흰색 대비 어두움), 경계 세밀 맞춤용."""
    _, _, v = _hsv(img)
    white = cv2.dilate(cv2.GaussianBlur(v, (0, 0), 2), np.ones((41, 41), np.uint8))
    rel = 255 * np.clip(1 - v / np.maximum(white, 1), 0, 1) * 1.6
    return cv2.GaussianBlur(np.minimum(rel, 255).astype(np.float32), (3, 3), 0)


def _fit_x_of_y(ys, xs, tol=2.0, iters=200, seed=0):
    """RANSAC 직선 x = a*y + b 뒤 내점 최소제곱."""
    ys = np.asarray(ys, float)
    xs = np.asarray(xs, float)
    rng = np.random.default_rng(seed)
    best = None
    n = len(ys)
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        if ys[i] == ys[j]:
            continue
        a = (xs[j] - xs[i]) / (ys[j] - ys[i])
        b = xs[i] - a * ys[i]
        k = np.abs(xs - (a * ys + b)) < tol
        if best is None or k.sum() > best.sum():
            best = k
    return np.polyfit(ys[best], xs[best], 1)


def _refine(ink, pts, normal, reach=8):
    """경계점을 normal 방향으로 옮겨 칠과 바탕의 50 % 지점(부화소)에 맞춤."""
    h, w = ink.shape
    out = []
    offs = np.arange(-reach, reach + 0.01, 0.5)
    for (x, y) in pts:
        xs = x + offs * normal[0]
        ys = y + offs * normal[1]
        if xs.min() < 0 or ys.min() < 0 or xs.max() > w - 1 or ys.max() > h - 1:
            out.append((x, y))
            continue
        prof = cv2.remap(ink, xs.astype(np.float32).reshape(1, -1),
                         ys.astype(np.float32).reshape(1, -1), cv2.INTER_LINEAR).ravel()
        inside = np.median(prof[offs <= -4])
        outside = np.median(prof[offs >= 4])
        if inside - outside < 25:
            out.append((x, y))
            continue
        mid = (inside + outside) / 2
        c = np.nonzero((prof[:-1] >= mid) & (prof[1:] < mid))[0]
        if len(c) == 0:
            out.append((x, y))
            continue
        k = c[np.argmin(np.abs(offs[c]))]
        f = (prof[k] - mid) / (prof[k] - prof[k + 1])
        o = offs[k] + f * 0.5
        out.append((x + o * normal[0], y + o * normal[1]))
    return np.array(out)


def _candidates(m, open_left=False):
    """칠로 닫힌 칠 아닌 영역(맨 아래 줄은 칠로 침)."""
    h, w = m.shape
    closed = m.copy()
    closed[-1, :] = 255
    n, lab, st, _ = cv2.connectedComponentsWithStats((closed == 0).astype(np.uint8), connectivity=4)
    out = []
    for i in range(1, n):
        x, y, bw, bh, a = st[i]
        if (x == 0 and not open_left) or y == 0 or x + bw >= w:
            continue
        if bw < 0.15 * w or bh < 0.15 * h or a < 0.5 * bw * bh:
            continue
        out.append((i, x, y, bw, bh, a))
    return lab, out


GLOSS = ((9, 0.55, 120), (9, 0.65, 150), (13, 0.72, 170))   # 근접 사진에서 테두리가 반사될 때 차례로 넓혀 보는 (잇는 폭, 비율, 밝기)


def detect_plate(img, ring_min=0.75, open_left=False, near=None):
    """접시 안쪽 테두리(_detect). 근접 사진(open_left)에서 못 찾으면 검은 칠의 기준을 넓혀 다시 봄.

    [수정 2026-12-23] 14:13 실물: 접시가 화면 안에 다 있는데 오른쪽 검은 테두리 아래가 빛을 반사해 끊겨 NO_PLATE_AT_GRASP.
    먼저 예전 기준으로 보므로 예전에 찾던 사진의 결과는 그대로.
    """
    d = _detect(img, ink_mask(img), ring_min, open_left, near)
    for close, dark, top in GLOSS if open_left else ():
        if d is not None:
            break
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        blue = (hsv[..., 0] >= BLUE_H[0]) & (hsv[..., 0] <= BLUE_H[1]) & (hsv[..., 1] > BLUE_S)   # 쟁반의 파란 홈은 칠이 아님
        d = _detect(img, np.where(blue, 0, ink_mask(img, close, dark, top)).astype(np.uint8), ring_min, open_left, near)
        # 근접 사진의 접시는 화면 폭의 절반을 넘고 위 테두리가 위쪽 절반에 있음
        if d and (d['box'][2] - d['box'][0] < 0.55 * img.shape[1] or d['top_y'] > 0.6 * img.shape[0]):
            d = None
    return d


def _detect(img, m, ring_min, open_left, near):
    """접시 안쪽 테두리. open_left: 왼쪽이 화면 밖인 근접 사진도 받음(위·오른쪽만 잼).

    [수정 2026-12-23] near(px): 접시가 여럿 보일 때 이 자리에 가장 가까운 것(쟁반에 두 개 놓은 뒤 확인용). 없으면 예전과 같음.

    Returns:
        dict(top=[기울기, 절편] y(x), left/right=[기울기, 절편] x(y), cx, top_y,
        width, angle_deg, box=[x0, y0, x1, y1]) 또는 None.
    """
    h, w = img.shape[:2]
    lab, cands = _candidates(m, open_left)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    best, best_score = None, 0.0
    for i, x, y, bw, bh, a in cands:
        hole = (lab == i).astype(np.uint8)
        r = max(4, int(0.03 * np.sqrt(a)))
        ring = cv2.dilate(hole, np.ones((2 * r + 1, 2 * r + 1), np.uint8)) - hole
        ring[-3:, :] = 0
        ring_ink = float((m[ring > 0] > 0).mean()) if ring.any() else 0.0
        # [수정 2026-12-19] 근접 사진(open_left)은 음식이 안쪽을 크게 덮어 안쪽 전체 채도가 기준을 넘음(치킨 89) →
        # 검은 테두리 바로 안쪽 벽 띠만 봄(음식은 가운데). 관측 사진은 배경 구멍과 가르려고 안쪽 전체 그대로
        if open_left:
            look = hole - cv2.erode(hole, np.ones((4 * r + 1, 4 * r + 1), np.uint8))
        else:
            look = hole
        bright = float(np.median(hsv[..., 2][look > 0]))
        sat = float(np.median(hsv[..., 1][look > 0]))
        score = a * ring_ink * (bright > 120) * (sat < 80)
        if near is not None and score > 0:
            score = 1.0 / (1.0 + float(np.hypot(x + bw / 2 - near[0], y + bh / 2 - near[1])))
        if ring_ink >= ring_min and score > best_score:
            best, best_score = (i, x, y, bw, bh), score
    if best is None:
        return None
    i, x, y, bw, bh = best
    hole = lab == i
    ink = inkness(img)
    cols = np.arange(x + int(0.15 * bw), x + int(0.85 * bw))
    tops = np.array([np.argmax(hole[:, c]) for c in cols], float)
    tp = _refine(ink, np.c_[cols, tops], (0.0, 1.0))
    ty = _fit_x_of_y(tp[:, 0], tp[:, 1])
    y0 = int(max(np.polyval(ty, x), np.polyval(ty, x + bw)) + 6)
    y1 = int(min(h - 2, y + bh - 1))
    rows = np.arange(y0, y1)
    if len(rows) < 15:
        return None
    sub = hole[rows]
    has = sub.any(1)
    lefts = np.argmax(sub, 1).astype(float)
    rights = (w - 1 - np.argmax(sub[:, ::-1], 1)).astype(float)
    rr = rows[has].astype(float)
    lp = _refine(ink, np.c_[lefts[has], rr], (1.0, 0.0))
    rp = _refine(ink, np.c_[rights[has], rr], (-1.0, 0.0))
    right = _fit_x_of_y(rp[:, 1], rp[:, 0])
    yc = float(np.polyval(ty, x + bw / 2)) + 15
    xr = float(np.polyval(right, yc))
    if x == 0:
        left, cx, width = None, None, None
        top_y = float(np.polyval(ty, xr - 0.5 * bw))
    else:
        left = _fit_x_of_y(lp[:, 1], lp[:, 0])
        xl = float(np.polyval(left, yc))
        cx, width = (xl + xr) / 2, xr - xl
        top_y = float(np.polyval(ty, cx))
        left = left.tolist()
    return dict(top=ty.tolist(), left=left, right=right.tolist(), cx=cx, top_y=top_y,
                width=width, angle_deg=float(np.degrees(np.arctan(ty[0]))),
                box=[int(x), int(y), int(x + bw), int(y + bh)])


def _edge_line(pts):
    """점들의 직선(가운데 점, 방향). 벗어난 점은 네 번 덜어 냄."""
    for _ in range(4):
        m = pts.mean(0)
        u = np.linalg.svd(pts - m, full_matrices=False)[2][0]
        r = np.abs((pts - m) @ np.array([-u[1], u[0]]))
        pts = pts[r <= max(1.0, 2.0 * float(np.median(r)))]
    return m, u


def _quad(ink, hole):
    """접시 안쪽(참·거짓)의 네 모서리 px(왼위, 오른위, 오른아래, 왼아래). 못 재면 None."""
    cs = cv2.findContours(hole.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    p = max(cs, key=len)[:, 0].astype(float)
    b = cv2.boxPoints(cv2.minAreaRect(p.astype(np.float32))).astype(float)
    k = b - b.mean(0)
    b = b[np.argsort(np.arctan2(k[:, 1], k[:, 0]))]      # 화면에서 시계 방향
    b = np.roll(b, -int(np.argmin(b.sum(1))), 0)
    lines = []
    for a, e in zip(b, np.roll(b, -1, 0)):
        n = np.linalg.norm(e - a)
        d = (e - a) / n
        out = np.array([d[1], -d[0]])
        along, off = (p - a) @ d / n, np.abs((p - a) @ out)
        q = p[(along > 0.12) & (along < 0.88) & (off < 14)]
        if len(q) < 30:
            return None
        lines.append(_edge_line(_refine(ink, q, tuple(out))))
    pts = []
    for (m1, u1), (m2, u2) in zip([lines[3]] + lines[:3], lines):
        pts.append(m1 + u1 * np.linalg.solve(np.c_[u1, -u2], m2 - m1)[0])
    return np.array(pts)


def _blue_share(hsv, where):
    """그 자리에서 홈 테두리의 파란색인 비율."""
    p = hsv[where]
    return float(((p[:, 0] >= BLUE_H[0]) & (p[:, 0] <= BLUE_H[1]) & (p[:, 1] > BLUE_S) & (p[:, 2] >= BLUE_V)).mean())


def plate_quads(img, ring_min=0.75):
    """[신규 2026-12-23] 사진에 다 보이는 접시마다 안쪽 테두리 네 모서리(화면 위쪽 접시부터).

    접시 두 개가 거의 붙어 있으면 테두리 칠이 빛에 끊겨 하나를 놓침(12-23 13:08 앞 접시) → 끊긴 칠을 잇는 폭을
    넓혀 가며 찾고, 모서리는 칠의 정도(inkness)로 다시 맞춤.

    Args:
        img: BGR 사진.
        ring_min: 둘레가 칠인 비율의 최소.

    Returns:
        list[np.ndarray]: 접시마다 4x2 px(왼위, 오른위, 오른아래, 왼아래).
    """
    ink, hsv, out = inkness(img), cv2.cvtColor(img, cv2.COLOR_BGR2HSV), []
    # [수정 2026-12-23] 놓은 뒤 사진에서 테두리가 빛에 옅어져 끊기면(run4·7·8) 접시를 못 찾음 → 근접 사진처럼 칠의 기준을 넓혀 다시 봄
    for close, dark, top in ((5, 0.55, 120), (9, 0.55, 120), (13, 0.55, 120)) + GLOSS[1:]:
        m = ink_mask(img, close, dark, top)
        lab, cands = _candidates(m)
        for i, x, y, bw, bh, a in cands:
            c = np.array([x + bw / 2, y + bh / 2])
            if any(np.linalg.norm(q.mean(0) - c) < 40 for q in out):
                continue
            hole = lab == i
            r = max(4, int(0.03 * np.sqrt(a)))
            ring = cv2.dilate(hole.astype(np.uint8), np.ones((2 * r + 1, 2 * r + 1), np.uint8)) > hole
            if (float((m[ring] > 0).mean()) < ring_min or np.median(hsv[..., 2][hole]) <= 120
                    or np.median(hsv[..., 1][hole]) >= 80):
                continue
            # 기준을 넓히면 빈 홈의 파란 선도 칠로 보임 → 둘레가 홈의 파란색이면 접시가 아님
            if top > 120 and _blue_share(hsv, ring) > 0.5:
                continue
            q = _quad(ink, hole)
            if q is not None:
                out.append(q)
    return sorted(out, key=lambda q: q[:, 1].mean())


def rim_dark(img, d, off=7):
    """찾은 안쪽 테두리 바로 바깥(위·오른쪽·왼쪽)의 밝기 중앙값. 진짜 접시는 검은 띠(~35 이하)."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(float)
    h, w = g.shape
    out = {}
    cx, wd, ty = d['cx'], d['width'], d['top_y']
    xs = np.linspace(cx - 0.3 * wd, cx + 0.3 * wd, 25)
    ys = np.polyval(d['top'], xs) - off
    out['top'] = [g[int(y), int(x)] for x, y in zip(xs, ys) if 0 <= y < h and 0 <= x < w]
    yy = np.linspace(ty + 0.2 * wd, ty + 0.7 * wd, 25)
    for side, sg in (('right', 1), ('left', -1)):
        xx = np.polyval(d[side], yy) + sg * off
        out[side] = [g[int(y), int(x)] for x, y in zip(xx, yy) if 0 <= y < h and 0 <= x < w]
    return {k: (round(float(np.median(v)), 0) if v else None) for k, v in out.items()}


# ---- AMR 트레이 파란 홈 (experiments/aa1f/tray_vision.py) ----

BLUE_H, BLUE_S, BLUE_V = (95, 130), 70, 90
GROOVE_MIN_AREA = 5000


# [수정 2026-12-21] 사용자: 바닥 파란 테이프를 홈으로 잡지 않게(12:36 po0 이 테이프를 'partial 홈' 으로 잡아 GROOVE_TOO_FAR).
# 홈은 속이 빈 얇은 테두리, 테이프는 속이 찬 굵은 띠. 사진 33 장(aa1f_last, 12-18~21)에서
# 테두리: 선 두께/짧은 변 0.09~0.10(화면 끝에 잘린 것 0.29), 채움 0.21~0.23 / 테이프: 0.40~1.0, 채움 1.02~1.10.
GROOVE_THICK_MAX = 0.35   # 선 두께 / 최소 사각형 짧은 변. 넘으면 속 찬 띠(테이프)
GROOVE_FILL_MAX = 0.5     # 화면 안에 다 보이는 것: 바깥 윤곽 넓이 중 파란 비율. 넘으면 속 찬 덩어리
GROOVE_CAND_AREA = 1500   # 이보다 작은 파란 조각은 후보로 보지 않음


def grooves(img):
    """[신규 2026-12-21] 속이 빈 파란 테두리 후보 전부(넓이 큰 순). 쟁반에 홈 테두리가 둘(기본·예비)이고
    바닥에 파란 테이프가 있어서, 가장 큰 덩어리 하나만 고르면 테이프나 다른 홈을 잡을 수 있다.

    Args:
        img: BGR 사진.

    Returns:
        list[dict]: 후보마다 ok·area·c·wh·ang·box(예전 groove 와 같은 키)와 fill(채움 비율)·thick(선 두께 px).
    """
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = ((hsv[..., 0] >= BLUE_H[0]) & (hsv[..., 0] <= BLUE_H[1]) & (hsv[..., 1] > BLUE_S)
         & (hsv[..., 2] >= BLUE_V)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    dist = cv2.distanceTransform(m, cv2.DIST_L2, 5)
    out = []
    for c in cs:
        area = cv2.contourArea(c)
        if area < GROOVE_CAND_AREA:
            continue
        x, y, w, hh = cv2.boundingRect(c)
        (_, _), (a, b), ang = cv2.minAreaRect(c)
        one = np.zeros_like(m)
        cv2.drawContours(one, [c], -1, 1, -1)
        ink = int((m & one).sum())
        fill = ink / max(area, 1.0)
        thick = 2.0 * float(dist[one > 0].max())
        inside = x > 4 and y > 4 and x + w < img.shape[1] - 4 and y + hh < img.shape[0] - 4
        if thick / max(min(a, b), 1.0) > GROOVE_THICK_MAX or (inside and fill > GROOVE_FILL_MAX):
            continue   # 속 찬 띠·덩어리(테이프)
        ang = ((ang + 45) % 90) - 45
        mo = cv2.moments(c)
        mc = (mo['m10'] / mo['m00'], mo['m01'] / mo['m00']) if mo['m00'] else (x + w / 2, y + hh / 2)
        # [수정 2026-12-23] 쟁반을 옮긴 시험(14:53): 왼쪽 홈의 한 변이 사진 끝에 닿아 테두리가 끊기면 윤곽 넓이가 선 넓이만
        # 나와 홈으로 세지 못함. 세 변이 다 보여 크기가 거의 정사각형이면 바깥 네모의 넓이·중심을 씀(ok 는 그대로 False)
        if not inside and area < GROOVE_MIN_AREA and 0.85 < a / max(b, 1) < 1.18:
            hull = cv2.convexHull(c)
            full = cv2.contourArea(hull)
            if full > max(GROOVE_MIN_AREA, 0.85 * a * b) and ink / full < GROOVE_FILL_MAX:
                area, mo = full, cv2.moments(hull)
                mc = (mo['m10'] / mo['m00'], mo['m01'] / mo['m00'])
        ok = bool(area > GROOVE_MIN_AREA and inside and 0.7 < a / max(b, 1) < 1.4)
        out.append(dict(ok=ok, area=int(area), c=[round(mc[0], 1), round(mc[1], 1)],
                        wh=[round(a, 1), round(b, 1)], ang=round(ang, 2), box=[x, y, w, hh],
                        fill=round(fill, 2), thick=round(thick, 1)))
    return sorted(out, key=lambda g: -g['area'])


def groove(img, near=None):
    """파란 홈 테두리 하나 → 중심(모멘트), 최소 사각형 크기·각도(±45로 접음). ok = 충분히 크고 화면 안.

    [수정 2026-12-21] 테이프 등 속 찬 파란 것은 뺀 후보(grooves) 중에서 고름.
    near 가 없으면 넓이가 가장 큰 것(예전과 같음), 있으면 그 px 에 가장 가까운 것.
    ok 인 후보가 있으면 그중에서 고름(화면 끝에 잘린 것은 ok 인 것이 없을 때만).

    Args:
        img: BGR 사진.
        near: (x, y) px. 쟁반 위 사진에서는 놓기 기준 px, 기다릴 때는 앞 사진의 중심.

    Returns:
        dict | None: 고른 홈. 후보가 없으면 None.
    """
    cand = grooves(img)
    if not cand:
        return None
    pool = [g for g in cand if g['ok']] or cand
    if near is None:
        return pool[0]
    return min(pool, key=lambda g: float(np.hypot(g['c'][0] - near[0], g['c'][1] - near[1])))


# ---- 배경 맞춤 (cycle.cam_register) ----

def _gray(img):
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(g.astype(np.float32) / 255, (5, 5), 0)


def register(ref_img, img, plate_box=None, init=None):
    """기준 사진 → 지금 사진의 회전+이동(2x3, ref px → now px). 접시 부분은 가림.

    init: 지난번 맞춘 2x3(있으면 먼저 시도, 상관계수 0.85 이상이면 바로 씀).
    [수정 2026-12-18] 카메라 마운트가 바뀌어 밀림이 고정 시작점들에서 멀면(-41 px) 8 초 걸림.

    Returns:
        (상관계수, W) 또는 None.
    """
    a = _gray(ref_img)
    b = _gray(img)
    mask = np.ones(b.shape, np.uint8)
    if plate_box is not None:
        x0, y0, x1, y1 = plate_box
        mask[max(0, y0 - 25):y1 + 25, max(0, x0 - 25):x1 + 25] = 0
    best = None
    starts = [np.array([[1, 0, s[0]], [0, 1, s[1]]], np.float32) for s in ([0, 0], [0, 40], [10, 75], [0, -40])]
    if init is not None:
        starts.insert(0, np.asarray(init, np.float32).reshape(2, 3))
    for k, w in enumerate(starts):
        if k == 1 and init is not None and best is not None and best[0] >= 0.85:
            break
        try:
            cc, w = cv2.findTransformECC(a, b, w, cv2.MOTION_EUCLIDEAN, (3, 200, 1e-6), mask, 5)
        except cv2.error:
            continue
        if best is None or cc > best[0]:
            best = (float(cc), w.astype(float))
    return best


# ---- 스냅샷 (ubuntu_preview_capture.capture_png 와 같은 규약) ----

def _read_exact(conn, n):
    data = bytearray()
    while len(data) < n:
        piece = conn.recv(n - len(data))
        if not piece:
            raise ConnectionError('snapshot connection closed early')
        data.extend(piece)
    return bytes(data)


def level(img, cal):
    """[수정 2026-12-22] 다시 고정한 카메라의 사진을 기준값을 잡을 때의 카메라 방향으로 되돌린다.

    cal 의 camera_turn.rotvec(라디안, 카메라 좌표계)만큼 돌린 화면으로 바꿈. 없으면 그대로.
    회전만 고치므로 카메라가 옮겨진 거리(수 mm)는 남음. 안 보이는 가장자리는 가까운 색으로 채움.
    """
    turn = cal.get('camera_turn')
    if not turn:
        return img
    k = np.array(cal['intrinsics']['K'], float)
    m = k @ cv2.Rodrigues(np.array(turn['rotvec'], float))[0] @ np.linalg.inv(k)
    return cv2.warpPerspective(img, m, (img.shape[1], img.shape[0]), borderMode=cv2.BORDER_REPLICATE)


def snap(host, port, timeout=7.0):
    """카메라 송신기에서 새 사진 한 장(BGR). 실패하면 예외."""
    with socket.create_connection((host, port), timeout=6) as conn:
        conn.settimeout(timeout)
        conn.sendall(b'SNAP\n')
        head = _read_exact(conn, 8)
        if head[:4] != b'PNG1':
            raise RuntimeError(f'snapshot rejected: {head!r}')
        size = struct.unpack('!I', head[4:])[0]
        if not 8 <= size <= 12_000_000:
            raise RuntimeError(f'bad snapshot length {size}')
        data = _read_exact(conn, size)
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError('snapshot is not an image')
    return img
