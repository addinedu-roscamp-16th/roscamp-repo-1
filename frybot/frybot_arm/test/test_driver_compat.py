"""[수정 2026-12-17] 신규. 실행기 종료 호환, 팔별 동작 모듈 import, 시리얼 수신 분류.

실제 포트·로봇·ROS 그래프를 쓰지 않는다(rclpy 실행기만 지역 컨텍스트로 만듦).
"""
import inspect
import sys

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor

from frybot_arm import cook_arm_driver, master_controller
from frybot_arm.core import joint_motion, ros_compat
from frybot_arm.core.sdk_transport import _Port


class NewExecutor:
    """Jazzy rclpy 7.1.12 이후 서명."""

    def __init__(self):
        self.calls = []

    def shutdown(self, timeout_sec=None, *, wait_for_threads=True):
        self.calls.append((timeout_sec, wait_for_threads))
        return True


class OldExecutor:
    """7.1.11 이하 서명(aa85에서 TypeError가 난 경우)."""

    def __init__(self):
        self.calls = []

    def shutdown(self, timeout_sec=None):
        self.calls.append(timeout_sec)
        return False


def test_shutdown_passes_flag_only_when_supported():
    new, old = NewExecutor(), OldExecutor()
    assert ros_compat.shutdown_executor(new) is True
    assert new.calls == [(0, False)]
    assert ros_compat.shutdown_executor(old) is False
    assert old.calls == [0]


def test_shutdown_does_not_hide_other_type_errors():
    class Broken(OldExecutor):
        def shutdown(self, timeout_sec=None):
            raise TypeError('inside shutdown')

    with pytest.raises(TypeError, match='inside shutdown'):
        ros_compat.shutdown_executor(Broken())


def test_shutdown_installed_rclpy():
    ctx = Context()
    rclpy.init(context=ctx)
    try:
        ex = MultiThreadedExecutor(num_threads=2, context=ctx)
        assert ros_compat.shutdown_executor(ex) is True
    finally:
        rclpy.shutdown(context=ctx)


@pytest.mark.parametrize('module', [cook_arm_driver, master_controller])
def test_mains_use_compat_shutdown(module):
    src = inspect.getsource(module.main)
    assert 'ros_compat.shutdown_executor(executor)' in src
    assert 'wait_for_threads=' not in src


def test_jobs_for_imports_only_that_arm(monkeypatch):
    # aa1f_motions.py 가 없는 장비 패키지를 흉내 낸다.
    monkeypatch.setitem(sys.modules, 'frybot_arm.arms.aa1f.aa1f_motions', None)
    assert 'home' in joint_motion.jobs_for('cook_arm_a')
    assert joint_motion.jobs_for('cook_arm_b')
    with pytest.raises(ImportError):
        joint_motion.jobs_for(joint_motion.TRANSFER_ARM)
    with pytest.raises(KeyError):
        joint_motion.jobs_for('no_such_arm')


class MemoryPort:
    def __init__(self, *chunks):
        self.chunks = list(chunks)

    def write(self, data):
        return len(data)

    def read(self, *_):
        return self.chunks.pop(0) if self.chunks else b''


SET = 0x67  # SET_GRIPPER_VALUE


def classify(*chunks, op=SET):
    log = {}
    port = _Port(MemoryPort(*chunks), op, False, log)
    port.write(bytes([0xFE, 0xFE, 4, op, 100, 40, 0xFA]))
    while port.read(64):
        pass
    port.finish()
    return log


def test_unframed_is_split_from_incomplete():
    # 12-17 실물 닫기: 20바이트, FE FE·FA 없음(원문은 모름, 임의 값)
    log = classify(bytes(range(1, 21)))
    assert log['rx'] == 'unframed'
    assert log['rx_marks'] == dict(fe_fe=0, fa=0, scanned=20)
    assert log['rx_bytes'] == 20
    assert classify(bytes([0xFE, 0xFE, 3, SET]))['rx'] == 'incomplete'
    assert classify(b'\x00' * 40 + bytes([0xFE, 0xFE, 3, SET, 1, 0xFA]))['rx'] == 'incomplete'
    assert classify()['rx'] == 'silent'
    assert 'rx_marks' not in classify()


def test_marks_counted_across_reads_without_storing_payload():
    log = classify(bytes([0xFE]), bytes([0xFE, 3, SET, 1, 0xFA]))
    assert log['rx'] == 'matched'
    assert log['rx_marks'] == dict(fe_fe=1, fa=1, scanned=6)
    assert all(not isinstance(v, (bytes, bytearray)) for v in log.values())
