"""No live controller, robot, or command publisher is started in these tests."""
import os
import subprocess
import sys
from unittest.mock import Mock

import pytest

from frybot_control import control_guard as guard


def test_process_lease_and_restart():
    role = 'test_' + str(os.getpid())
    code = ('from frybot_control.control_guard import lease; '
            f'lease(99, {role!r})')
    with guard.lease(99, role), guard.lease(98, role):
        child = subprocess.run([sys.executable, '-c', code], capture_output=True)
        assert child.returncode and b'already running' in child.stderr
    subprocess.run([sys.executable, '-c', code], check=True)


@pytest.mark.parametrize('name,topic', [
    ('central_control', ''), ('task_manager', ''), ('', '/fms/state'),
    ('', '/frybot/state'), ('', '/fms/heartbeat')])
def test_detect_existing_controller(name, topic):
    node = Mock()
    node.get_node_names.return_value = [name]
    node.count_publishers.side_effect = lambda t: int(t == topic)
    with pytest.raises(RuntimeError, match='duplicate'):
        guard.check_graph(node, guard.TOPICS)


def test_distinct_roles_and_sim():
    node = Mock()
    node.get_node_names.return_value = ['task_manager']
    node.count_publishers.return_value = 0
    guard.check_graph(node, ['central_control'])
    assert guard.node_lease(74, 'central_control') is None


def test_failed_check_releases_lock(monkeypatch):
    lock = Mock()
    monkeypatch.setattr(guard, 'lease', Mock(return_value=lock))
    monkeypatch.setattr(guard, 'preflight', Mock(side_effect=RuntimeError('busy')))
    with pytest.raises(RuntimeError, match='busy'):
        guard.node_lease(73, 'central_control')
    lock.close.assert_called_once()
