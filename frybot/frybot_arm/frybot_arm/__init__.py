"""Frybot Cooking Package: 조리 팔 A(치킨) / B(웍)의 소프트웨어.

SW 아키텍처 v016 대응:
  FrybotArm Master Controller -> master_controller.py
  FrybotArm Controller        -> cook_arm_driver.py(실물),
                                 arm_controller.py(대역)
  Camera Streamer             -> camera_streamer.py
그 밖의 모듈:
  tool_motion               젯코봇 도구 동작(셀 작업, config/cell_motions.yaml)
  cell_motion·team_motion   한 팔 궤적 작업 키프레임, 팀 동작 JSON 구간
  cell_types                구간·하위 작업·키프레임 자료형
  job_params                params_json 읽기
  arm_motion(대역 자세), cooking(조리 단계), fms_watch(관제 생존 신호)
[수정 2026-12-11] 작업 지시 48 E(T-115): 양팔 셀 IK·웍질 궤적(cook_cell·
choreography·kinematics·wok_toss)과 1단계 시뮬 도구(cell_check·cell_demo·
cell_scene) 삭제, 셀 작업 시간표 실행(cell_motion.TimelineRun) 삭제
[수정 2026-12-19] 패키지 정리: 새로 만든 모듈을 역할별 하위 폴더로 옮김
  core/        공통 동작 부품(joint_motion, sdk_transport, action_wait 등)
  arms/<팔>/   팔별 관절값·이름 동작(aa85, aab4, aa1f)
  vision/      카메라(arm_vision, aa85_vision, arm_camera_sender)
  kinematics/  기구학(team_kinematics, flange_chain.urdf, cartesian*)
  sim/         가상 시험 전용
팀 저장소에 원래 있던 모듈은 이 폴더에 그대로 둠(팀 main 과 합칠 때 충돌 방지).
옛 이름(frybot_arm.joint_motion 등)도 아래 _MOVED 로 계속 쓸 수 있음.
"""

# 조리 팔 ID. frybot_control/layout.py 의 COOK_ARMS 키와 같아야 함.
ARM_IDS = ('cook_arm_a', 'cook_arm_b')

# Task Manager 가 조리 팔 작업을 보내는 액션 (Master Controller 가 받음).
MASTER_ACTION = '/frybot_arm/arm_job'


# [수정 2026-12-19] 패키지 정리: 옮긴 모듈의 옛 이름 → 새 이름. 팔 Pi 의 시험 스크립트,
# 서비스 유닛(python3 -m frybot_arm.arm_camera_sender), 다른 작업 공간이 옛 이름을
# 쓰므로 같은 모듈 객체로 이어 준다(새 코드는 새 이름을 쓸 것).
_MOVED = {
    'joint_motion': 'core', 'sdk_transport': 'core', 'ros_compat': 'core',
    'action_wait': 'core', 'wok_sync': 'core', 'arm_check': 'core',
    'aa85_motions': 'arms.aa85', 'aa85_live': 'arms.aa85', 'aa85_smooth': 'arms.aa85',
    'aa85_basket': 'arms.aa85', 'aab4_motions': 'arms.aab4',
    'aa1f_motions': 'arms.aa1f', 'aa1f_transfer': 'arms.aa1f',
    'arm_vision': 'vision', 'aa85_vision': 'vision', 'arm_camera_sender': 'vision',
    'team_kinematics': 'kinematics', 'cartesian': 'kinematics', 'cartesian_job': 'kinematics',
    'sim_arm_driver': 'sim', 'sim_status_markers': 'sim', 'chicken_order_sim': 'sim',
}


def _install_old_names() -> None:
    """옛 이름 import 를 새 모듈로 잇는 찾기 장치를 등록한다(한 번만).

    import frybot_arm.joint_motion → frybot_arm.core.joint_motion 과 같은 객체.
    python3 -m frybot_arm.arm_camera_sender 처럼 옛 이름으로 실행해도 새 파일이 돈다.
    """
    import importlib
    import importlib.abc
    import importlib.machinery
    import os
    import sys

    here = os.path.dirname(os.path.abspath(__file__))

    def real_name(fullname):
        short = fullname.rpartition('.')[2]
        return f'{__name__}.{_MOVED[short]}.{short}'

    def real_spec(fullname):
        """새 위치 파일의 spec(sys.modules 를 거치지 않고 파일에서 바로)."""
        short = fullname.rpartition('.')[2]
        folder = os.path.join(here, *_MOVED[short].split('.'))
        return importlib.machinery.PathFinder.find_spec(real_name(fullname), [folder])

    class _OldName(importlib.abc.MetaPathFinder, importlib.abc.Loader):
        _frybot_arm_old_names = True

        def find_spec(self, fullname, path=None, target=None):
            pkg, _, short = fullname.rpartition('.')
            if pkg != __name__ or short not in _MOVED:
                return None
            real = real_spec(fullname)
            if real is None:
                return None
            return importlib.machinery.ModuleSpec(fullname, self, origin=real.origin)

        def create_module(self, spec):
            return importlib.import_module(real_name(spec.name))

        def exec_module(self, module):
            # create_module 이 이미 불러온 새 모듈을 돌려줌. import 장치가 덮어쓴
            # __spec__·__loader__ 를 새 파일 것으로 되돌림(reload·runpy 가 새 파일을 씀)
            real = real_spec(module.__spec__.name)
            module.__spec__ = real
            module.__loader__ = real.loader

        def get_code(self, fullname):
            # python3 -m <옛 이름> 용(runpy 가 코드 객체를 요청)
            return real_spec(fullname).loader.get_code(real_name(fullname))

        def is_package(self, fullname):
            return False

    # 맨 앞에 둠: 설치 폴더에 옛 파일이 남아 있어도 옛 이름은 늘 새 모듈로 감
    if not any(getattr(f, '_frybot_arm_old_names', False) for f in sys.meta_path):
        sys.meta_path.insert(0, _OldName())


_install_old_names()
