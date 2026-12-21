"""작업 지시 47 C-5(T-109): Master 가 바깥 작업이 쓰는 팔을 기억.

쓰는 팔에 새 바깥 작업이 오면 거절(REJECTED, 대기열 없음), 거절 로그에
그 팔을 쓰는 작업 이름, 결과를 돌려주기 전에 표시를 지움. ROS 없이
노드 객체를 만들지 않고 메서드만 부른다.
"""
import os
import sys
import threading
import types

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from rclpy.action import GoalResponse  # noqa: E402

from frybot_arm.master_controller import ArmMasterController  # noqa: E402


class _Log:
    def __init__(self) -> None:
        self.warn = []

    def warning(self, msg: str) -> None:
        self.warn.append(msg)

    def info(self, msg: str) -> None:
        pass


def _master() -> ArmMasterController:
    m = ArmMasterController.__new__(ArmMasterController)
    m._busy, m._busy_lock = {}, threading.Lock()
    m._unconfirmed, m._pending, m._accept_sec = set(), {}, 5.0
    # [수정 2026-12-14] 작업 지시 54(T-122): 노드 종료 표시(_on_goal 이 봄)
    m.stopping = threading.Event()
    m._arms = {'cook_arm_a': None, 'cook_arm_b': None}
    # 실제 cell_motions.yaml 과 같은 모양: 자세 단위(steps)는 arms 가 비고
    # steps 에 팔 이름이 있음
    m._motions = {
        'COOK_FRIED_CHICKEN': {'arms': {}, 'steps': [
            ('cook_arm_a', 'gripper', 100), ('cook_arm_a', 'pose', [0] * 6)]},
        'COOK_FRIED_RICE': {'arms': {}, 'steps': [
            ('cook_arm_a', 'gripper', 100), ('cook_arm_b', 'pose', [0] * 6)]},
        'CELL_TRAJ': {'arms': {'cook_arm_a': [], 'cook_arm_b': []}}}
    log = _Log()
    m.get_logger = lambda: log
    m._log = log
    m._fms = types.SimpleNamespace(reason=lambda: '')
    return m


def _goal(arm: str, job: str, task: str = 'C1') -> types.SimpleNamespace:
    return types.SimpleNamespace(arm_id=arm, job=job, task_id=task, duration=0., params_json="")


def test_busy_arm_rejects_new_external_job_with_owner_in_log():
    """볶음밥(두 팔) 중 같은 팔 작업·send_goal 은 거절, 로그에 쓰는 작업."""
    m = _master()
    assert m._claim(_goal('cook_cell', 'COOK_FRIED_RICE')) == \
        GoalResponse.ACCEPT
    assert m._claim(_goal('cook_arm_a', 'LOAD_BASKET', 'C2')) == \
        GoalResponse.REJECT
    assert m._claim(_goal('cook_arm_b', 'RECOVER', 'R')) == \
        GoalResponse.REJECT
    assert 'cook_cell/COOK_FRIED_RICE(C1)' in m._log.warn[0]


def test_on_goal_cell_job_is_claimed_too():
    """관제의 셀 작업(_on_goal 경로)도 팔을 표시해 바깥 작업을 막음."""
    m = _master()
    assert m._on_goal(_goal('cook_cell', 'COOK_FRIED_RICE')) == \
        GoalResponse.ACCEPT
    assert m._on_goal(_goal('cook_arm_b', 'RECOVER', 'DIRECT')) == \
        GoalResponse.REJECT
    assert m._on_goal(_goal('cook_cell', 'COOK_FRIED_RICE', 'C2')) == \
        GoalResponse.REJECT


def test_real_cell_motions_file_arms():
    """설치된 cell_motions.yaml 의 COOK_FRIED_RICE 는 두 팔을 씀.

    [수정 2026-12-19] 이름 동작 순서: aa85·aab4 + 이송 팔 aa1f.
    [수정 2026-12-21] aa1f 는 조리 순서에서 뺌(서빙 LOAD 로 이송): aa85·aab4.
    """
    from ament_index_python.packages import get_package_share_directory

    from frybot_arm import tool_motion
    path = os.path.join(get_package_share_directory('frybot_arm'),
                        'config', 'cell_motions.yaml')
    m = _master()
    m._motions = tool_motion.load_config(path)
    assert m._goal_arms(_goal('cook_cell', 'COOK_FRIED_RICE')) == [
        'cook_arm_a', 'cook_arm_b']


def test_one_arm_tool_motion_leaves_other_arm_free():
    """오른팔만 쓰는 도구 동작 중 웍 팔 작업은 받음."""
    m = _master()
    assert m._claim(_goal('cook_cell', 'COOK_FRIED_CHICKEN')) == \
        GoalResponse.ACCEPT
    assert m._claim(_goal('cook_arm_b', 'STIR_FRY', 'C2')) == \
        GoalResponse.ACCEPT
    assert m._claim(_goal('cook_arm_a', 'PLATE', 'C3')) == \
        GoalResponse.REJECT


def test_busy_cleared_before_the_result_is_returned():
    """_execute 가 결과를 돌려줄 때는 이미 표시가 지워져 있음(예외여도)."""
    m = _master()
    goal = _goal('cook_arm_a', 'LOAD_BASKET')
    m._claim(goal)
    seen = []

    def run(gh):
        seen.append(dict(m._busy))
        return 'RESULT'
    m._run_goal = run
    gh = types.SimpleNamespace(request=goal)
    assert m._execute(gh) == 'RESULT'
    assert seen == [{'cook_arm_a': 'cook_arm_a/LOAD_BASKET(C1)'}]
    assert m._busy == {}

    def boom(gh):
        raise RuntimeError('x')
    m._claim(goal)
    m._run_goal = boom
    try:
        m._execute(gh)
    except RuntimeError:
        pass
    assert m._busy == {}


def test_expired_accept_cannot_steal_new_request():
    m = _master()
    old = _goal('cook_arm_a', 'MOTION_HOME')
    new = _goal('cook_arm_a', 'MOTION_HOME')
    assert m._claim(old) == GoalResponse.ACCEPT
    m._pending[id(old)] = (old, 0.)
    m._expire_pending()
    assert m._claim(new) == GoalResponse.ACCEPT
    gh = types.SimpleNamespace(request=old, abort=lambda: None)
    assert m._execute(gh).reason == 'REJECTED'
    assert 'cook_arm_a' in m._busy


def test_uncertain_result_blocks_replay_but_not_other_arm():
    m = _master()
    m._unresolved('cook_arm_a')
    assert m._claim(_goal('cook_arm_a', 'MOTION_HOME')) == GoalResponse.REJECT
    assert m._claim(_goal('cook_cell', 'COOK_FRIED_RICE')) == GoalResponse.REJECT
    assert m._claim(_goal('cook_arm_b', 'MOTION_HOME')) == GoalResponse.ACCEPT
