"""robot.launch.py 의 expression 노드 목록(작업 지시 63).

[수정 2026-12-16] 작업 지시 63: 신규.
"""
import importlib.util
from pathlib import Path


def test_emotion_server_is_not_launched(monkeypatch):
    """LCD 를 쓰는 프로그램은 robot_expression 하나뿐이다."""
    path = Path(__file__).parents[1] / 'launch/robot.launch.py'
    spec = importlib.util.spec_from_file_location('robot_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda p: p)
    assert [a.node_executable for a in module.expression_actions('pinky1')
            ] == ['led_server', 'robot_expression']
