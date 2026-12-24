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

from frybot_arm.core.cook_order import CookOrder  # noqa: E402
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
    m._pending, m._accept_sec = {}, 5.0
    m._recover_goals = {}
    m._order, m._plan = CookOrder(), {}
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
    # [수정 2026-12-23] 다음 조리 주문은 거절하지 않고 큐에 세움
    busy = dict(m._busy)
    assert m._on_goal(_goal('cook_cell', 'COOK_FRIED_RICE', 'C2')) == \
        GoalResponse.ACCEPT
    assert len(m._order.waiting()) == 1 and m._busy == busy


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


def test_lost_result_does_not_lock_arm():
    """[수정 2026-12-22] 사용자 지시로 종료 미확인 잠금을 없앰: 결과를 못 받고 끝난 뒤에도 새 작업을 받음."""
    m = _master()
    goal = _goal('cook_cell', 'COOK_FRIED_RICE')
    assert m._claim(goal) == GoalResponse.ACCEPT
    m._run_goal = lambda gh: types.SimpleNamespace(success=False, reason='ARM_TIMEOUT')
    m._execute(types.SimpleNamespace(request=goal))
    assert m._claim(_goal('cook_cell', 'COOK_FRIED_RICE')) == GoalResponse.ACCEPT


def test_order_not_picked_up_leaves_queue():
    """받은 뒤 실행으로 이어지지 않은(만료된) 큐 주문은 빠지고, 앞 조리의 팔 표시는 그대로."""
    m = _master()
    rice, fry = _goal('cook_cell', 'COOK_FRIED_RICE', 'R'), _goal('cook_cell', 'COOK_FRIED_CHICKEN', 'F')
    assert m._claim(rice) == m._claim(fry) == GoalResponse.ACCEPT
    m._pending.pop(id(rice))
    busy = dict(m._busy)
    m._pending[id(fry)] = (fry, 0.)
    m._expire_pending()
    assert m._order.waiting() == [] and m._busy == busy


def test_rejected_order_does_not_stay_in_queue():
    """팔이 바깥 작업으로 바빠 거절된 조리는 큐에 남지 않아 다음 주문을 막지 않음.

    [수정 2026-12-23] 두 팔 복귀 중에 온 조리는 거절하지 않고 큐에 세움(test_master_recover)
    """
    m = _master()
    assert m._claim(_goal('cook_arm_b', 'STIR_FRY', 'R')) == GoalResponse.ACCEPT
    assert m._claim(_goal('cook_cell', 'COOK_FRIED_RICE', 'C1')) == GoalResponse.REJECT
    assert m._order.idle()
    assert m._claim(_goal('cook_cell', 'COOK_FRIED_CHICKEN', 'C2')) == GoalResponse.ACCEPT


# [추가 2026-12-23]
def test_same_task_is_not_cooked_twice():
    """같은 임무 번호는 조리 중에도 기다리는 중에도 다시 받지 않고, 끝난 뒤 재시도는 받음."""
    m = _master()
    first = _goal('cook_cell', 'COOK_FRIED_RICE', 'C1')
    assert m._on_goal(first) == GoalResponse.ACCEPT
    assert m._on_goal(_goal('cook_cell', 'COOK_FRIED_RICE', 'C1')) == GoalResponse.REJECT
    assert m._order.waiting() == []
    second = _goal('cook_cell', 'COOK_FRIED_RICE', 'C2')
    assert m._on_goal(second) == GoalResponse.ACCEPT
    assert m._on_goal(_goal('cook_cell', 'COOK_FRIED_RICE', 'C2')) == GoalResponse.REJECT
    assert m._order.waiting() == [id(second)]
    m._order.leave(id(second))
    m._release(first, False)
    retry = _goal('cook_cell', 'COOK_FRIED_RICE', 'C1')
    assert m._on_goal(retry) == GoalResponse.ACCEPT
