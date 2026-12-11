"""조리 팔 한 팔 작업의 팀 동작 궤적을 키프레임으로 푼다(cook_arm_poses.yaml).

[수정 2026-12-04] 새 파일: 팀 조리 동작 JSON 적용(작업 지시 2026-12-04).
[수정 2026-12-11] 작업 지시 48 E(T-115): 예전 5단계 볶음밥용 셀 작업 구간
계획(CELL_PHASES·plan: 젓기 STIR_ASSIST·담기 PLATE·내놓기 PLACE_HANDOFF),
웍질 구간(WOK_PHASES·wok: STIR_FRY toss1/toss2), 셀 작업 시간표
(cell_timelines·load_timelines·timeline·TimelineRun)를 지움. 볶음밥은 젯코봇
도구 동작(tool_motion, config/cell_motions.yaml)으로만 감. 남은 것은 한 팔
작업 중 자세 파일에 궤적(motion·windows)이 있는 작업(예: 웍 팔 PLATE,
메뉴 SEASONED = 치킨담기2)을 키프레임으로 바꾸는 일뿐.

Master Controller 가 씁니다. 구동부와 같은 자세 파일
(config/cook_arm_poses.yaml)의 작업 값으로 하위 작업과 키프레임을 만들며,
원본 궤적 점(0.05초 간격)을 그대로 키프레임으로 실어 보냅니다(대역
arm_controller 가 재생). 실물 구동부는 키프레임을 쓰지 않고 같은 작업 값을
자기가 재생합니다.
"""

from frybot_arm.cell_types import FIRST_SEC
from frybot_arm.cell_types import Keyframe
from frybot_arm.cell_types import Phase
from frybot_arm.cell_types import SubJob
from frybot_arm.cook_arm_driver import find_spec
from frybot_arm.cook_arm_driver import load_arm_config

# [수정 2026-12-11] 작업 지시 49: 그리퍼 이벤트의 물건(_GRIP_OBJECT, 장면
# 상태용) 삭제(장면 상태 /frybot_arm/cell_state 를 지움)


class MotionChoreographer:
    """자세 파일의 궤적 작업 값으로 한 팔 작업을 구간으로 푼다.

    Attributes:
        cfg: 팔 id → load_arm_config() 결과.
        q: 팔 id → 마지막으로 끝낸 자세(도, 추정).
    """

    # [수정 2026-12-11] 작업 지시 48 E(T-115): 웍 팔·오른팔 구분(left,
    # right)이 셀 구간 계획에만 쓰여 팔 목록 하나로 받음
    def __init__(self, poses_path: str, arms) -> None:
        """팔들의 작업 값을 읽는다.

        Args:
            poses_path: config/cook_arm_poses.yaml 경로.
            arms: 팔 id 목록.

        Raises:
            OSError: 파일을 읽지 못할 때.
            ValueError: 팔 구역이 없거나 값이 잘못됐을 때.
        """
        self.cfg = {a: load_arm_config(poses_path, a) for a in arms}
        self.q = {a: tuple(c['base']) for a, c in self.cfg.items()}

    def spec(self, arm: str, job: str, phase: str = '', menu: str = ''):
        """구동부와 같은 순서로 찾은 작업 값(없으면 None)."""
        return find_spec(self.cfg[arm]['jobs'], job, phase, menu)

    def _subjob(self, arm: str, job: str, menu: str) -> SubJob:
        """궤적 작업 값 하나를 하위 작업(키프레임)으로 만든다."""
        seg = self.spec(arm, job, '', menu)['traj']
        q0 = self.q[arm]
        kfs = [Keyframe(FIRST_SEC + t, tuple(q), f'p{i}')
               for i, (t, q) in enumerate(zip(seg.times, seg.angles,
                                              strict=True))]
        # [수정 2026-12-11] 작업 지시 49: 그리퍼 명령을 키프레임 이벤트
        # (grip:·release:)로 바꾸던 부분 삭제(장면 상태용). 그리퍼는
        # 구동부가 궤적의 grips 로 직접 움직임
        kfs[-1].label = 'end'
        return SubJob(arm, job, q0, None, kfs)

    def single(self, arm: str, job: str, menu: str = '') -> Phase | None:
        """한 팔 작업 중 궤적 작업이면 그 구간(아니면 None)."""
        spec = self.spec(arm, job, '', menu) if arm in self.cfg else None
        if spec is None or spec.get('traj') is None:
            return None
        return Phase('single', {arm: self._subjob(arm, job, menu)})

    def commit(self, phases) -> None:
        """끝난 구간들의 끝 자세를 지금 자세로 삼는다.

        Args:
            phases: 끝까지 성공한 Phase 목록.
        """
        for ph in phases:
            for s in ph.subjobs.values():
                if s.keyframes:
                    self.q[s.arm] = tuple(s.keyframes[-1].q)
