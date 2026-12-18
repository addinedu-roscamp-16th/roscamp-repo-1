"""mobile_controller 의 팔 관절값(/<rid>/arm/joint_states) 발행 조건.

[수정 2026-12-18] 작업 지시 87: 신규. 받는 곳(구독자)이 없으면 JointState 를
만들지도 내지도 않고, 있으면 지금처럼 _publish 주기(10 Hz)마다 낸다.
ROS 실행기 없이 MobileController 를 __new__ 로 만들어 _publish 만 부른다.
"""
import types

from frybot_mobile import mobile_controller as mcm


class _ArmPub:
    """pub_arm_js 대역: 구독자 수를 정하고 낸 메시지를 모은다."""

    def __init__(self, subs: int) -> None:
        self.subs = subs
        self.sent = []

    def get_subscription_count(self) -> int:
        """구독자 수를 돌려준다."""
        return self.subs

    def publish(self, msg) -> None:
        """낸 메시지를 모은다."""
        self.sent.append(msg)


def _controller(subs: int) -> mcm.MobileController:
    """_publish 에 필요한 것만 채운 제어기를 만든다."""
    c = mcm.MobileController.__new__(mcm.MobileController)
    c.rid, c.guard = 'pinky1', None
    c.measured_map, c.have_truth = False, True
    c._fms_log_lost = lambda: None
    c.battery_from_topic, c.sim, c.charging = False, None, False
    c.estop, c.nav_state, c.drive_error = False, 'IDLE', False
    c.arm_state, c.task_id, c.node_id = 'IDLE', '', 'H1'
    c.x = c.y = c.yaw = c.battery = 0.0
    c.pv = c.reached = 0
    c.arm_q = [0.1] * 6
    c._loc_lost = c._arm_offline = lambda: False
    clock = types.SimpleNamespace(now=lambda: types.SimpleNamespace(
        to_msg=lambda: mcm.RobotStatus().stamp))
    c.get_clock = lambda: clock
    c.status = []
    c.pub_status = types.SimpleNamespace(publish=c.status.append)
    c.pub_arm_js = _ArmPub(subs)
    return c


def test_no_subscriber_no_joint_states():
    """구독자가 0이면 팔 관절값을 한 번도 내지 않고 상태 보고는 그대로."""
    c = _controller(0)
    for _ in range(10):
        c._publish()
    assert c.pub_arm_js.sent == []
    assert len(c.status) == 10


def test_subscriber_gets_every_cycle():
    """구독자가 있으면 값이 같아도 매 주기 낸다(1초 줄이기 없음)."""
    c = _controller(1)
    for _ in range(10):
        c._publish()
    assert len(c.pub_arm_js.sent) == 10
    msg = c.pub_arm_js.sent[-1]
    assert list(msg.name) == list(mcm.JOINTS)
    assert list(msg.position) == [0.1] * 6


def test_late_subscriber_starts_receiving():
    """중간에 붙은 구독자(RViz)는 그다음 주기부터 받는다."""
    c = _controller(0)
    c._publish()
    c.pub_arm_js.subs = 1
    c._publish()
    assert len(c.pub_arm_js.sent) == 1
