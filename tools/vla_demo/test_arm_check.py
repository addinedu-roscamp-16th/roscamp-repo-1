from types import SimpleNamespace
import unittest
from arm_check import check_sample, jet_profile


class ArmCheckTests(unittest.TestCase):
    def setUp(self):
        self.status = SimpleNamespace(state="IDLE", job="", task_id="", error="")
        self.names = list("abcdef")
        self.joints = SimpleNamespace(name=self.names.copy(), position=[0.0] * 6)

    def result(self, age=0.1):
        return check_sample(self.status, self.joints, self.names, [0.0]*6, 3.0, age)

    def test_idle_and_stale(self):
        self.assertEqual(self.result(), "observed_idle_at_base")
        self.assertEqual(self.result(3.0), "stale")

    def test_radians(self):
        self.joints.position[3] = 0.06
        self.assertEqual(self.result(), "off_base")
        self.joints.position[3] = float("nan")
        self.assertEqual(self.result(), "off_base")

    def test_layout(self):
        self.joints.name.reverse()
        self.assertEqual(self.result(), "joint_layout")

    def test_gripper_fault(self):
        self.status.error = "GRIPPER_UNCONFIRMED"
        self.assertEqual(self.result(), "busy_or_fault")

    def test_wrong_device(self):
        spec = dict(motion_robot="jetcobot_aab4", gripper=True, base=[0]*6)
        with self.assertRaises(ValueError):
            jet_profile({"arms": {"cook_arm_a": spec}}, {})
