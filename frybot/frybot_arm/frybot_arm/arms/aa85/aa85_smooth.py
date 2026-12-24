"""aa85 부드러운 관절 이동 계획: 최소저크 한 구간, 경유점(모서리 둥글게, 블렌딩).

[신규 2026-12-18] aa85 탭: PC 실험(experiments/aa85_d17/lib.py Bot.traj, 2026-12-17 사용자 요청
'부드럽게'·'두 배 빠르게'·'경유점에서 멈추지 않게')을 팀 패키지로 옮김. numpy 만 씀.
  - 한 구간: 관절 직선 + 최소저크 시간 법칙 s(u)=10u^3-15u^4+6u^5(시작·끝 속도·가속도 0).
    T = max(TMIN, 1.875 D / VPEAK, sqrt(5.77 D / APEAK)), D = 가장 많이 바뀌는 관절(도).
  - 경유점(via): 직선 구간을 순항 속도로 가고 경유점 근처에서 속도를 최소저크 모양으로 바꿔
    모서리를 자름(모든 관절이 경유점에서 BLEND_DEG 안). 처음·끝은 정지.
기본값 VPEAK 20 도/초, APEAK 40 도/초^2 = 2026-12-17 사용자 확인 'x2' 값(실험 VPEAK/APEAK).
scale: 속도 배수(1.0 = 기본). 최고 속도는 scale 배, 가속도는 scale^2 배(같은 모양을 시간만 줄임).
결과는 0.05 초 간격의 (시각, 관절값) 목록이며 cook_arm_driver.JobRunner._play 로 재생한다.
"""
import numpy as np

VPEAK = 20.0      # 도/초
APEAK = 40.0      # 도/초^2
TMIN = 0.8        # 가장 짧은 구간(초)
BLEND_DEG = 5.0   # 경유점에서 벗어나도 되는 각도
DT = 0.05         # 재생 표본 간격(초)
SCALE_RANGE = (0.2, 3.0)


def _limits(scale):
    s = float(np.clip(scale, *SCALE_RANGE))
    return VPEAK * s, APEAK * s * s


def single(a, b, scale=1.0):
    """a → b 한 구간(정지 → 정지). Returns (times, angles), times[0] = 0."""
    vp, ap = _limits(scale)
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = float(np.abs(b - a).max())
    if d < 0.05:
        return [0.0], [a.round(3).tolist()]
    ts = max(TMIN, 1.875 * d / vp, (5.77 * d / ap) ** 0.5)
    n = max(2, int(np.ceil(ts / DT)))
    times, angles = [0.0], [a.round(3).tolist()]
    for k in range(1, n + 1):
        u = k / n
        s = u ** 3 * (10 - 15 * u + 6 * u * u)
        times.append(round(ts * u, 4))
        angles.append((a + s * (b - a)).round(3).tolist())
    return times, angles


def blend(pts, scale=1.0, radius=BLEND_DEG, speeds=None):
    """경유점을 멈추지 않고 지나감(모서리 둥글게). 처음·끝은 정지. Returns (times, angles).

    speeds: [추가 2026-12-22] 구간마다의 순항 속도(도/초, 점 개수 - 1 개). 없으면 전처럼 scale 만.
        같은 점이 겹치면(0.05도 안) 그 구간의 속도도 뺌.
    """
    vp, ap = _limits(scale)
    big, cpk = 0.078125, 1.875     # 모서리 편차 = |dv| tb big, 최대 가속도 = cpk |dv| / tb
    P = [np.asarray(p, float) for p in pts]
    keep = [i for i, p in enumerate(P) if i == 0 or np.abs(p - P[i - 1]).max() >= 0.05]
    if speeds is not None:
        if len(speeds) != len(P) - 1 or min(speeds) <= 0:
            raise ValueError(f'BAD_SPEEDS {speeds!r}')
        speeds = [float(speeds[i - 1]) for i in keep[1:]]
    P = [P[i] for i in keep]
    if len(P) < 3:
        return single(P[0], P[-1], speeds[0] / VPEAK if speeds else scale)
    n = len(P) - 1
    D = [b - a for a, b in zip(P, P[1:])]
    T = [max(TMIN, float(np.abs(d).max()) / v) for d, v in zip(D, speeds or [vp] * n)]
    for _ in range(60):
        V = [np.zeros(6)] + [d / t for d, t in zip(D, T)] + [np.zeros(6)]
        dv = [float(np.abs(V[k + 1] - V[k]).max()) for k in range(n + 1)]
        tb = [max(cpk * x / ap, 0.2) for x in dv]
        bad = False
        for k in range(1, n):
            if dv[k] * tb[k] * big > radius:
                T[k - 1] *= 1.05
                T[k] *= 1.05
                bad = True
        for k in range(n):
            if tb[k] / 2 + tb[k + 1] / 2 > T[k]:
                T[k] *= 1.05
                bad = True
        if not bad:
            break
    tk = np.concatenate([[tb[0] / 2], tb[0] / 2 + np.cumsum(T)])
    tend = tk[-1] + tb[-1] / 2
    dt = 0.002
    t = np.arange(0, tend + dt / 2, dt)
    vel = np.zeros((len(t), 6))
    for k in range(n + 1):
        u = np.clip((t - (tk[k] - tb[k] / 2)) / tb[k], 0, 1)[:, None]
        vel += (V[k + 1] - V[k]) * (u ** 3 * (10 - 15 * u + 6 * u * u))
    pos = P[0] + np.vstack([np.zeros(6), np.cumsum((vel[1:] + vel[:-1]) / 2 * dt, axis=0)])
    pos += np.outer(t / tend, P[-1] - pos[-1])       # 적분 오차를 끝점에 맞춤
    m = max(2, int(np.ceil(tend / DT)))
    ts = np.linspace(0, tend, m + 1)[1:]
    X = np.array([np.interp(ts, t, pos[:, j]) for j in range(6)]).T
    times = [0.0] + [round(float(v), 4) for v in ts]
    angles = [P[0].round(3).tolist()] + X.round(3).tolist()
    return times, angles


def plan(pts, scale=1.0):
    """pts[0] = 지금 자세. 두 점이면 한 구간, 셋 이상이면 경유점."""
    if len(pts) <= 2:
        return single(pts[0], pts[-1], scale)
    return blend(pts, scale)


def _ease(u):
    """최소저크 0 -> 1 (u 는 0~1)."""
    return u ** 3 * (10 - 15 * u + 6 * u * u)


def ramp_line(knots, length, ramp, vmax=VPEAK * 1.7):
    """[추가 2026-12-23] TCP 직선을 천천히 출발 -> 점점 빠르게 -> 끝에서 감속(사이에 서지 않음).

    사용자 2026-12-23: 주걱 넣기·빼기가 느림. 천천히 시작해 속도를 높이고 열기 전에 줄임. 점(경로)은 along 과 같고 시간만 다름.

    Args:
        knots: 직선 위를 같은 거리로 나눈 관절값들.
        length: 직선 길이(mm).
        ramp: slow_mm(천천히 가는 거리), slow_mms·fast_mms(손끝 속도), up0_s·up_s·down_s(출발·올림·감속 시간).
        vmax: 관절 최고 속도(도/초). 넘으면 전체 시간을 늘림.

    Returns:
        (times, angles). 거리가 짧아 이 모양으로 못 가면 None(부르는 쪽이 along 을 씀).
    """
    z, v1, v2 = (float(ramp[k]) for k in ('slow_mm', 'slow_mms', 'fast_mms'))
    r1, r2, r3 = (float(ramp[k]) for k in ('up0_s', 'up_s', 'down_s'))
    t_slow = (z - v1 * r1 / 2) / v1
    t_fast = (length - z - (v1 + v2) / 2 * r2 - v2 * r3 / 2) / v2
    if t_slow < 0 or t_fast < 0:
        return None
    ta = r1 + t_slow
    tc = ta + r2 + t_fast
    tend = tc + r3
    t = np.linspace(0.0, tend, max(2, int(np.ceil(tend / 0.002))) + 1)
    v = (v1 * _ease(np.clip(t / r1, 0, 1)) + (v2 - v1) * _ease(np.clip((t - ta) / r2, 0, 1))
         - v2 * _ease(np.clip((t - tc) / r3, 0, 1)))
    s = np.concatenate([[0.0], np.cumsum((v[1:] + v[:-1]) / 2 * np.diff(t))])
    K = np.asarray(knots, float)
    n = len(K) - 1
    m = max(2, int(np.ceil(tend / DT)))
    ts = np.linspace(0.0, tend, m + 1)
    at = np.interp(ts, t, s / s[-1] * n)
    X = np.array([np.interp(at, np.arange(n + 1), K[:, j]) for j in range(6)]).T
    peak = float(np.abs(np.diff(X, axis=0)).max()) / (tend / m)
    if peak > vmax:
        ts = ts * peak / vmax
    return [round(float(x), 4) for x in ts], X.round(3).tolist()


def along(knots, scale=1.0):
    """[신규 2026-12-18] 촘촘한 관절 점들(TCP 직선 위를 고르게 나눈 IK 해)을 따라 한 번에(정지 → 정지).

    경로 매개변수 s 를 최소저크로 움직이고 점 사이는 관절 선형 보간. 시간은 single 과 같은 식에
    D = 점 사이 가장 큰 관절 변화 x 구간 수(경로에서 가장 빠른 관절의 기울기)를 넣어 정함.
    Returns (times, angles).
    """
    vp, ap = _limits(scale)
    K = np.asarray(knots, float)
    n = len(K) - 1
    if n < 1:
        return [0.0], [K[0].round(3).tolist()]
    d = float(np.abs(np.diff(K, axis=0)).max()) * n
    if d < 0.05:
        return [0.0], [K[0].round(3).tolist()]
    ts = max(TMIN, 1.875 * d / vp, (5.77 * d / ap) ** 0.5)
    m = max(2, int(np.ceil(ts / DT)))
    idx = np.arange(n + 1)
    times, angles = [0.0], [K[0].round(3).tolist()]
    for k in range(1, m + 1):
        u = k / m
        s = (u ** 3 * (10 - 15 * u + 6 * u * u)) * n
        times.append(round(ts * u, 4))
        angles.append([round(float(np.interp(s, idx, K[:, j])), 3) for j in range(6)])
    return times, angles
