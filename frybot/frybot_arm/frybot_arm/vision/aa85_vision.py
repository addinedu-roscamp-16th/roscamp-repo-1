"""aa85 손목 카메라 판단: 접시 테두리(관측·잡기 높이)와 튀김 바구니 안 음식 색(생/익음).

[신규 2026-12-18] aa85 탭: PC 실험에서 실물로 확인한 판단을 그대로 옮김(같은 사진이면 같은 값).
  - 접시 관측(obs_find·obs_compare): experiments/aa85_d17/obs_look.py. 관측 자세 사진에서 검은 테두리
    사각형(속이 빈 정사각형 모양)을 찾아 홈 1·2·3 기준과 맞춤 -> 접시 있는 홈.
  - 테두리(rim_detect): experiments/wrist_ref/rim.py detect(ink black). 칠 덩어리의 '바깥' 위·왼쪽·오른쪽
    경계(접시가 화면 아래로 잘려도 됨). aa1f 가 쓰는 arm_vision.detect_plate(안쪽 경계)와 다름:
    aa85 의 기준 사진·보정(J, FOE)이 바깥 경계로 만들어졌기 때문.
  - 잡기 높이 오차(plate_look): experiments/moveit_traj/vision.py look. 테두리 너비로 높이(배율 s)를,
    FOE 기준으로 배율을 뺀 위치 차이를 J 로 밑동 x·y mm 오차로 바꿈.
  - 음식 색(cook_state): experiments/aa85_tag/basket_vision.py analyse. 태그 24 평면으로 펴서 바구니
    안쪽을 자르고, 흰 바구니로 화이트밸런스 -> 색 있는 덩어리 -> 화소별 색상각이 raw_hue_max 아래(연어색)인
    덩어리가 raw_blob_min 이상이면 생(raw). 사용자 12-17: 생 조각이 하나라도 있으면 기다림.
보정값: arm_data/cook_arm_a/calib.json 의 plate·cook.
"""
import numpy as np

from frybot_arm.vision import arm_vision
from frybot_arm.vision.arm_vision import _fit_x_of_y, _refine, ink_mask, inkness


# ---- 접시 테두리 ----
def rim_detect(img, box=None, min_area=1500):
    """검은 테두리 칠 덩어리의 바깥 위·왼쪽·오른쪽 경계(wrist_ref/rim.py detect, ink black).

    box: 이 상자와 겹치는 덩어리를 우선(잡기 높이에서 기준 테두리 자리).

    Returns:
        dict(cx, top_y, width, angle_deg, box) 또는 None.
    """
    cv2 = arm_vision.cv2
    h, w = img.shape[:2]
    m = ink_mask(img)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    best, best_score = None, 0
    for i in range(1, n):
        x, y, bw, bh, a = st[i]
        if a < min_area or bw < 0.2 * w:
            continue
        fill = a / float(bw * bh)
        if fill > 0.7:              # 꽉 찬 덩어리(그림자 등)는 테두리가 아님
            continue
        score = a * (1 - fill)
        if box is not None:
            rx0, ry0, rx1, ry1 = box
            ox = max(0, min(x + bw, rx1) - max(x, rx0))
            oy = max(0, min(y + bh, ry1) - max(y, ry0))
            score *= 1 + 4 * (ox * oy) / float((rx1 - rx0) * (ry1 - ry0))
        else:
            score *= 1 + (y + bh / 2) / h
        if score > best_score:
            best, best_score = i, score
    if best is None:
        return None
    x, y, bw, bh, a = st[best]
    blob = lab == best
    ink = inkness(img)
    cols = np.arange(x + int(0.15 * bw), x + int(0.85 * bw))
    tops = np.array([np.argmax(blob[:, c]) for c in cols], float)
    ok = blob[tops.astype(int), cols]
    if ok.sum() < 20:
        return None
    tp = _refine(ink, np.c_[cols[ok], tops[ok]], (0.0, -1.0))
    ty = _fit_x_of_y(tp[:, 0], tp[:, 1])
    y0 = int(max(np.polyval(ty, x), np.polyval(ty, x + bw)) + 6)
    y1 = int(min(h - 1, y + bh - 1))
    rows = np.arange(y0, y1)
    if len(rows) < 15:
        return None
    sub = blob[rows]
    has = sub.any(1)
    lefts = np.argmax(sub, 1).astype(float)
    rights = (w - 1 - np.argmax(sub[:, ::-1], 1)).astype(float)
    rr = rows[has].astype(float)
    lp = _refine(ink, np.c_[lefts[has], rr], (-1.0, 0.0))
    rp = _refine(ink, np.c_[rights[has], rr], (1.0, 0.0))
    left = _fit_x_of_y(lp[:, 1], lp[:, 0])
    right = _fit_x_of_y(rp[:, 1], rp[:, 0])
    yc = float(np.polyval(ty, x + bw / 2)) + 15
    xl, xr = float(np.polyval(left, yc)), float(np.polyval(right, yc))
    cx = (xl + xr) / 2
    return dict(cx=cx, top_y=float(np.polyval(ty, cx)), width=xr - xl,
                angle_deg=float(np.degrees(np.arctan(ty[0]))),
                box=[int(x), int(y), int(x + bw), int(y + bh)])


def plate_look(img, cal, abs_top=False):
    """잡기 높이 근처 사진 -> 기준(닫은 접시)과의 차이.

    abs_top: 잡는 높이에서는 x 오차를 테두리 윗변 줄 자체로 잼(PC full_cycle ABS_TOP, 홈 1·2 는 356~360 px 에서 닫음).

    Returns:
        dict(e=[밑동 x, y mm], s=배율(1 = 기준 높이, 작으면 높음), angle=도, top, w) 또는 None(테두리 없음).
    """
    lk = cal['plate']['look']
    d = rim_detect(img, cal['plate']['look_box'])
    if d is None:
        return None
    ref = lk['REF']
    s = d['width'] / ref['w']
    foe = np.array(lk['FOE'], float)
    tgt = foe + (np.array([ref['cx'], ref['top']]) - foe) * s
    J = np.array(lk['J'], float) * (d['width'] / lk['J_W'])
    e = np.linalg.solve(J, np.array([d['cx'], d['top_y']]) - tgt)
    if abs_top:
        e[0] = (d['top_y'] - ref['top']) / (lk['J'][1][0] * d['width'] / lk['J_W'])
    return dict(e=e, s=float(s), angle=d['angle_deg'], top=d['top_y'], w=d['width'])


def obs_find(img, min_side=60):
    """관측 사진의 접시 테두리 사각형들(왼쪽부터): centre, side, angle(도)."""
    cv2 = arm_vision.cv2
    m = ink_mask(img)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if w < min_side or h < min_side:
            continue
        sq = min(w, h) / max(w, h)
        fill = a / float(w * h)
        if sq < 0.6 or fill > 0.5:
            continue
        pts = np.column_stack(np.where(lab == i))[:, ::-1].astype(np.float32)
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(pts)
        out.append(dict(centre=[float(cx), float(cy)], side=float((rw + rh) / 2),
                        angle=float(((ang + 45) % 90) - 45)))
    return sorted(out, key=lambda d: d['centre'][0])


def obs_slots(img, cal):
    """관측 사진에서 접시가 있는 홈 번호(1~3) 목록(obs_look.compare 와 같은 짝짓기)."""
    refs = cal['plate']['obs_refs']
    now = obs_find(img)
    slots = []
    for k, d in enumerate(now):
        if len(now) == len(refs):
            r = k
        else:
            r = min(range(len(refs)), key=lambda j: abs(refs[j]['centre'][0] - d['centre'][0]))
        slots.append(r + 1)
    return sorted(set(slots))


# ---- 바구니 안 음식(생/익음) ----
def find_tag_corners(img, tag_id):
    """태그 네 꼭짓점(4x2 float32) 또는 None. 빛 반사로 못 찾으면 대비를 바꾼 사본으로 다시 찾음."""
    cv2 = arm_vision.cv2
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, 'ArucoDetector'):          # OpenCV 4.7 이상(팔 Pi)
        detect = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers
    else:                                            # 예전 API(개발 PC)
        def detect(x):
            return cv2.aruco.detectMarkers(x, d)
    for x in (g, cv2.createCLAHE(2.0, (8, 8)).apply(g),
              np.clip(((g / 255.0) ** 2.0) * 255, 0, 255).astype(np.uint8)):
        cs, ids, _ = detect(x)
        if ids is not None and tag_id in ids.ravel():
            c = cs[list(ids.ravel()).index(tag_id)].reshape(4, 2).astype(np.float32)
            cv2.cornerSubPix(g, c, (5, 5), (-1, -1), (3, 30, 0.01))
            return c
    return None


def _classify(f, ck):
    if f.get('area', 0) == 0:
        return 'empty'
    sc = ck['scale']
    d = {k: float(np.hypot((f['hue'] - v['hue']) / sc['hue'], (f['L'] - v['L']) / sc['L']))
         for k, v in ck['classes'].items()}
    return min(d, key=d.get)


def cook_state(img, cal):
    """관측 자세 사진 -> ('raw'|'cooked'|'empty'|'no_tag'|'roi_out'|'no_basket', 자세한 값)."""
    cv2 = arm_vision.cv2
    ck = cal['cook']
    c = find_tag_corners(img, cal['tag']['id'])
    if c is None:
        return 'no_tag', {}
    S = ck['tag_px']
    Hm = cv2.getPerspectiveTransform(c, np.float32([[0, 0], [S, 0], [S, S], [0, S]]))
    T = np.array([[1, 0, 100], [0, 1, 40], [0, 0, 1]]) @ Hm
    canvas = tuple(ck['canvas'])
    wimg = cv2.warpPerspective(img, T, canvas)
    inside = cv2.warpPerspective(np.full(img.shape[:2], 255, np.uint8), T, canvas)
    x0, x1, y0, y1 = ck['roi']
    roi = wimg[y0:y1, x0:x1].copy()
    vis = float((inside[y0:y1, x0:x1] > 0).mean())
    if vis < 0.9:                                   # 바구니 안이 사진에 다 안 들어옴(자세가 다름)
        return 'roi_out', dict(roi_visible=round(vis, 2))
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    white = (hsv[..., 1] < 35) & (hsv[..., 2] > 150)
    if white.sum() < 500:
        return 'no_basket', {}
    gain = 230.0 / roi[white].reshape(-1, 3).mean(0)
    wb = np.clip(roi * gain, 0, 255).astype(np.uint8)
    lab = cv2.cvtColor(wb, cv2.COLOR_BGR2LAB).astype(float) - [0, 128, 128]
    ch = np.hypot(lab[..., 1], lab[..., 2])
    m = cv2.morphologyEx((ch > ck['chroma_min']).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lb, st, _ = cv2.connectedComponentsWithStats(m)
    keep = [i for i in range(1, n) if st[i, 4] >= ck['area_min']]
    mask = np.isin(lb, keep)
    if not keep:
        return 'empty', dict(blobs=0)
    items = []
    for i in keep:
        mi = lb == i
        Li, ai, bi = np.median(lab[mi], 0)
        it = dict(area=int(st[i, 4]), L=round(float(Li) * 100 / 255, 1),
                  hue=round(float(np.degrees(np.arctan2(bi, ai))), 1))
        it['state'] = _classify(it, ck)
        items.append(it)
    hue = np.degrees(np.arctan2(lab[..., 2], lab[..., 1]))
    rm = cv2.morphologyEx(((hue < ck['raw_hue_max']) & mask).astype(np.uint8), cv2.MORPH_OPEN,
                          np.ones((5, 5), np.uint8))
    n2, _, st2, _ = cv2.connectedComponentsWithStats(rm)
    raw_blob = int(max([st2[i, 4] for i in range(1, n2)], default=0))
    state = 'raw' if raw_blob >= ck['raw_blob_min'] or any(it['state'] == 'raw' for it in items) else 'cooked'
    return state, dict(raw_blob=raw_blob, items=items)
