"""aa85 접시 추종: 접시 윗면 테두리의 3D 모양을 손목 사진에 맞춰 접시 위치(카메라 기준 mm)를 구한다.

[수정 2026-12-22] 신규. 잡기 직전(12 mm 위·잡는 높이) 위치 맞추기에 씀. 관측(홈 번호 찾기)은 aa85_vision.obs_slots 그대로.
- 사진은 방향 보정(arm_vision.level) 전 원본을 씀. 카메라 K·D 로 바로 맞추므로 보정으로 잘리는 부분이 없음.
- 정답지(calib plate.mbt.key): 접시를 제대로 잡은 채 찍은 접시 위치·기울기. 카메라를 다시 달면 새로 재야 함.
- 접시는 받침에 평평히 놓이므로 기울기는 정답지 근처로 묶고, 위치와 돌아간 각도는 자유롭게 맞춤.
- numpy·cv2 만 씀(aa85 의 scipy 는 numpy 와 버전이 맞지 않음).
"""
import numpy as np

from frybot_arm.vision import arm_vision

NF, NS = 40, 120              # 윗변·옆변 표본 수
REACH = (28, 28, 24, 16, 8, 5, 4, 4)   # 반복마다 테두리를 찾는 거리(px)
MIN_PTS, MIN_EDGE = 30, 6     # 맞춤에 필요한 점 수(전체, 변마다)
HUBER_PX = 1.0
EDGE_MARGIN = 3.0             # 예측한 테두리 양쪽으로 화면 안에 있어야 하는 최소 거리(px)


def _model(half):
    """접시 윗면 바깥 테두리(먼 변·왼쪽·오른쪽)의 점, 바깥 방향, 변 번호."""
    sf, ss = (np.linspace(-half + 1, half - 1, n) for n in (NF, NS))
    pts = np.r_[np.c_[sf, np.full(NF, half), np.zeros(NF)], np.c_[np.full(NS, -half), ss, np.zeros(NS)],
                np.c_[np.full(NS, half), ss, np.zeros(NS)]]
    out = np.r_[np.tile([0., 1, 0], (NF, 1)), np.tile([-1., 0, 0], (NS, 1)), np.tile([1., 0, 0], (NS, 1))]
    return pts, out, np.r_[np.zeros(NF), np.ones(NS), np.full(NS, 2)].astype(int)


def rot(v):
    """회전 벡터 -> 3x3."""
    return arm_vision.cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


def rotvec(r):
    """3x3 -> 회전 벡터."""
    return arm_vision.cv2.Rodrigues(np.asarray(r, float))[0].ravel()


class PlateTracker:
    """calib 의 plate.mbt 값으로 접시 위치를 구한다."""

    def __init__(self, cal):
        self.c = cal['plate']['mbt']
        self.k = np.array(cal['intrinsics']['K'], float)
        self.d = np.array(cal['intrinsics']['D'], float)
        self.pts, self.out, self.edge = _model(float(self.c['half_mm']))
        self.r_key = rot(self.c['key'][:3])
        self.t_key = np.array(self.c['key'][3:], float)
        self.r_ct = rot(self.c['cam_from_tool'])      # 손끝 방향 -> 카메라 방향

    def project(self, r, t, pts):
        """접시 좌표 점 -> 화면 px."""
        p = arm_vision.cv2.projectPoints(np.asarray(pts, float), rotvec(r), np.asarray(t, float), self.k, self.d)[0]
        return p.reshape(-1, 2)

    def _start(self, img):
        """검은 테두리 덩어리의 폭·윗줄로 시작 위치를 어림. 없으면 None."""
        m = arm_vision.ink_mask(img)
        n, _, st, _ = arm_vision.cv2.connectedComponentsWithStats(m)
        best, score = None, 0.0
        for x, y, w, h, a in st[1:n]:
            fill = a / float(w * h)
            if a < 1500 or w < 0.2 * img.shape[1] or fill > 0.7:
                continue
            if y <= 2:     # [수정 2026-12-22] 화면 위에서 잘린 테두리는 옆 홈의 접시(잡을 접시는 윗변이 보임)
                continue
            s = a * (1 - fill) * (1 + (y + h / 2) / img.shape[0])
            if s > score:
                best, score = (x, y, w), s
        if best is None:
            return None
        x, y, w = best
        t = self.t_key.copy()
        for _ in range(4):                       # 높이가 바뀌면 화면 자리도 바뀌므로 몇 번 되풀이
            p = self.project(self.r_key, t, self.pts)
            t[2] *= np.ptp(p[:, 0]) / w
            p = self.project(self.r_key, t, self.pts)
            t[0] += (x + w / 2 - (p[:, 0].min() + p[:, 0].max()) / 2) * t[2] / self.k[0, 0]
            t[1] += (y - p[self.edge == 0, 1].min()) * t[2] / self.k[1, 1]
            if not np.isfinite(t).all() or t[2] < 20:
                return None
        return t

    def _edges(self, ink, r, t, reach):
        """예측한 테두리 바깥 방향으로 검정->배경 경계를 찾음. (점 번호, 경계 px, 방향). 화면 밖은 건너뜀."""
        h, w = ink.shape
        p = self.project(r, t, self.pts)
        n = self.project(r, t, self.pts + 0.5 * self.out) - p
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
        off = np.arange(-reach, reach + 0.01, 0.5)
        xy = p[:, None] + off[None, :, None] * n[:, None]
        seen = (xy >= 1).all(2) & (xy[..., 0] <= w - 2) & (xy[..., 1] <= h - 2)   # 화면 안 표본만 씀
        ok = np.isfinite(xy).all((1, 2)) & seen[:, np.abs(off) <= EDGE_MARGIN].all(1)
        idx = np.flatnonzero(ok)
        if not len(idx):
            return idx, p[idx], n[idx]
        xy, seen = xy[idx].astype(np.float32), seen[idx]
        prof = arm_vision.cv2.remap(ink, xy[..., 0], xy[..., 1], arm_vision.cv2.INTER_LINEAR).astype(float)
        prof[~seen] = np.nan
        order = np.sort(prof, axis=1)                    # nan 은 맨 뒤로
        last, rows = seen.sum(1) - 1, np.arange(len(prof))
        hi, lo = (order[rows, np.round(last * q).astype(int)] for q in (0.9, 0.1))
        half = ((hi + lo) / 2)[:, None]
        cross = (prof[:, :-1] >= half) & (prof[:, 1:] < half)
        dist = np.where(cross, np.abs(off[:-1])[None], np.inf)
        j = dist.argmin(1)
        keep = (hi - lo >= 40) & cross.any(1)
        rows = np.flatnonzero(keep)
        j = j[keep]
        a, b = prof[rows, j], prof[rows, j + 1]
        o = off[j] + (a - half[rows, 0]) / (a - b) * 0.5
        idx = idx[keep]
        return idx, p[idx] + o[:, None] * n[idx], n[idx]

    def locate(self, img):
        """원본 사진 -> dict(t=접시 위치 mm, r=방향, turn=정답지와의 방향 차이(손끝 좌표, 도), rms, n).

        Returns:
            못 찾거나 맞춤이 나쁘면 None(틀린 위치를 정상처럼 돌려주지 않음).
        """
        t = self._start(img)
        if t is None:
            return None
        ink = arm_vision.inkness(img)
        w = np.zeros(3)                              # 정답지 기울기에서 접시 축으로 더 돌린 양(rad)
        c = self.c
        for i_r, reach in enumerate(REACH):
            need = MIN_EDGE if i_r > 2 else 0        # 처음 세 번은 어림한 자리라 한 변이 화면 밖일 수 있음
            r = self.r_key @ rot(w)
            idx, m, n = self._edges(ink, r, t, reach)
            if len(idx) < MIN_PTS or min((self.edge[idx] == e).sum() for e in range(3)) < need:
                return None
            tie = np.array([1.0, 1.0, 0.0]) * float(c['tilt_px_per_deg']) * np.degrees(1) * np.sqrt(len(idx))
            for _ in range(3):
                def res(w_, t_):
                    return ((self.project(self.r_key @ rot(w_), t_, self.pts[idx]) - m) * n).sum(1)
                e = res(w, t)
                jac = np.empty((len(idx), 6))
                for i in range(3):
                    s = np.zeros(3)
                    s[i] = 1e-4
                    jac[:, i] = (res(w + s, t) - e) / 1e-4
                    s[i] = 1e-2
                    jac[:, 3 + i] = (res(w, t + s) - e) / 1e-2
                g = np.sqrt(np.minimum(1.0, HUBER_PX / np.maximum(np.abs(e), 1e-9)))[:, None]
                a = np.r_[jac * g, np.c_[np.diag(tie), np.zeros((3, 3))]]
                b = -np.r_[e * g[:, 0], tie * w]
                step = np.linalg.lstsq(a, b, rcond=None)[0]
                w, t = w + step[:3], t + step[3:]
                if not np.isfinite(t).all() or t[2] < 20 or np.abs(w).max() > 0.6:
                    return None
        rms = float(np.sqrt(np.mean(res(w, t) ** 2)))
        tilt = float(np.degrees(np.abs(w[:2]).max()))
        if rms > c['max_rms_px'] or tilt > c['max_tilt_deg']:
            return None
        r = self.r_key @ rot(w)
        turn = np.degrees(rotvec(self.r_ct.T @ r @ self.r_key.T @ self.r_ct))
        return dict(t=t, r=r, turn=turn, rms=rms, tilt=tilt, n=len(idx))

    def offset(self, t, up=0.0, tool_rot=None):
        """접시를 정답지 자리에 두려면 손끝을 옮길 양(밑동 기준 mm).

        Args:
            t: locate 의 접시 위치.
            up: 지금 높이가 잡는 자리보다 몇 mm 위여야 하는지.
            tool_rot: 지금 손끝 방향(밑동 기준 3x3).
        """
        base_from_cam = tool_rot @ self.r_ct.T
        return base_from_cam @ (np.asarray(t, float) - self.t_key) + np.array([0.0, 0.0, float(up)])
