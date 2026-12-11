"""양팔 조리 셀의 공용 자료형: 구간(Phase)·하위 작업(SubJob)·키프레임.

[수정 2026-12-11] 작업 지시 48 E(T-115): choreography.py(IK 배치로 셀 작업을
구간으로 풀던 안무)를 지우면서, Master·tool_motion·cell_motion·대역
arm_controller 가 함께 쓰는 부분만 이 파일로 옮김(내용은 그대로, Phase 의
간섭 예외 쌍 exempt 는 IK 간섭 계산과 함께 삭제).

Master Controller 가 셀 작업 하나(arm_id = cook_cell)를 받으면 구간 목록을
만들고, 구간마다 그 구간의 팔에 하위 작업을 보낸 뒤 모두 끝나야 다음
구간으로 갑니다. 키프레임(구간 시작부터의 시각, 관절값 도)은 하위 작업의
params_json 으로 팔에 실려 가고, 대역 팔은 관절 공간 직선 보간으로
재생합니다(interpolate). 실물 구동부는 키프레임을 쓰지 않습니다.

ROS 없이 동작합니다(numpy 없음, 팔 Pi 에서도 import 가능).
"""

import dataclasses

# 셀 작업의 arm_id
CELL_ID = 'cook_cell'
# [수정 2026-12-11] 작업 지시 49: 장면 상태(/frybot_arm/cell_state)의
# 처음 값 SCENE0 와 키프레임 이벤트 설명 삭제(장면 상태 발행 삭제)
# 키프레임 재생 첫 구간의 최소 시간(초)
FIRST_SEC = 0.3


@dataclasses.dataclass
class Keyframe:
    """키프레임 하나.

    Attributes:
        t: 하위 작업 시작부터의 시각(초).
        q: 관절값(도) 6개.
        label: 이름(피드백 phase 에 '<job>:<label>' 로 실림).
        held: 이 키프레임 뒤 오른팔이 든 것('spatula', 'plate', None).
            주걱은 그리퍼 닫힘으로만 나타내며 간섭 모양은 없음.
    """

    t: float
    q: tuple
    label: str
    held: str | None = None
    # [수정 2026-12-11] 작업 지시 49: event 필드(장면 상태용 키프레임
    # 이벤트) 삭제


@dataclasses.dataclass
class SubJob:
    """한 팔의 하위 작업(한 구간).

    Attributes:
        arm: 팔 id.
        job: 하위 작업 이름(셀 작업 이름 또는 한 팔 작업 이름).
        start_q: 이 구간을 시작할 때 팔이 있다고 보는 관절값(도).
        start_held: 시작할 때 오른팔이 든 것.
        keyframes: 키프레임 목록(시각 오름차순).
    """

    arm: str
    job: str
    start_q: tuple
    start_held: str | None
    keyframes: list

    @property
    def duration(self) -> float:
        """마지막 키프레임 시각(초)."""
        return self.keyframes[-1].t if self.keyframes else 0.0

    def to_params(self, cell_job: str, phase: str, **extra) -> dict:
        """팔에 보낼 params_json 내용.

        Args:
            cell_job: 셀 작업 이름.
            phase: 구간 이름.
            **extra: 함께 실을 값(cook_task_id, menu 등).

        Returns:
            {'cell_job', 'phase', 'keyframes': [{'t', 'q', 'label'}], ...}
        """
        out = dict(extra)
        out.update(cell_job=cell_job, phase=phase, keyframes=[
            {'t': round(k.t, 3), 'q': [round(v, 3) for v in k.q],
             'label': k.label} for k in self.keyframes])
        return out


@dataclasses.dataclass
class Phase:
    """두 팔이 함께 시작해 둘 다 끝나야 넘어가는 구간.

    Attributes:
        name: 구간 이름.
        subjobs: 팔 id → SubJob.
    """

    name: str
    subjobs: dict


def interpolate(start_q, keyframes, t: float) -> list[float]:
    """키프레임 재생: 시각 t 의 관절값(관절 공간 직선 보간).

    Args:
        start_q: 시각 0 의 관절값(도).
        keyframes: (t, q) 를 가진 목록(Keyframe 또는 dict).
        t: 시각(초).

    Returns:
        관절값(도) 6개.
    """
    prev_t, prev_q = 0.0, list(start_q)
    for k in keyframes:
        kt = k['t'] if isinstance(k, dict) else k.t
        kq = k['q'] if isinstance(k, dict) else k.q
        if t < kt:
            span = kt - prev_t
            a = 1.0 if span <= 1e-9 else (t - prev_t) / span
            return [p + (q - p) * a for p, q in zip(prev_q, kq, strict=True)]
        prev_t, prev_q = kt, list(kq)
    return prev_q


def first_segment_sec(start_q, first_q, speed_dps: float) -> float:
    """지금 자세에서 첫 키프레임까지 걸릴 최소 시간.

    팔이 계획과 다른 자세에서 시작할 때(예: 기동 직후) 재생을 늦춤.

    Args:
        start_q: 지금 관절값(도).
        first_q: 첫 키프레임 관절값(도).
        speed_dps: 관절 속도(도/초).

    Returns:
        초.
    """
    delta = max(abs(a - b) for a, b in zip(start_q, first_q, strict=True))
    return max(FIRST_SEC, delta / speed_dps)
