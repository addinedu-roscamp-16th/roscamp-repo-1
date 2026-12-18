"""로봇 프로그램 차례 기동(launch 사슬)을 가짜 프로세스로 돌려 본다.

[수정 2026-12-18] 작업 지시 89: 신규. 기동 프로세스는 sleep, 기다리는
쪽(wait_online 대신)은 정해진 시간 뒤 끝나는 python 으로 바꿔 끼움.
"""
import sys
import threading
import time

from launch import LaunchDescription
from launch import LaunchService
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
import pytest

from frybot_bringup.remote import stagger

ROBOTS = ['pinky1', 'pinky2', 'pinky3']


def _run(wait_sec: dict, limit: float, until: float) -> dict:
    """세 대를 차례 기동하고 각 기동 프로세스가 시작한 시각을 돌려준다."""
    started, t0 = {}, time.monotonic()
    steps = [(r, ExecuteProcess(cmd=['sleep', '30'], name=f'remote_{r}'))
             for r in ROBOTS]

    def waiter(rid, sec):
        # 로봇이 준비되는 데 wait_sec[rid] 초 걸리는 셈. 상한 sec 를 넘으면
        # wait_online 처럼 상한에서 끝남
        end = min(wait_sec[rid], sec)
        return ExecuteProcess(cmd=[sys.executable, '-c',
                                   f'import time; time.sleep({end})'],
                              name=f'wait_{rid}')
    watch = [RegisterEventHandler(OnProcessStart(
        target_action=act, on_start=lambda e, c, r=r: started.__setitem__(
            r, time.monotonic() - t0))) for r, act in steps]
    ls = LaunchService()
    ls.include_launch_description(LaunchDescription(
        watch + stagger(steps, limit, waiter=waiter)))
    timer = threading.Timer(until, ls.shutdown)
    timer.start()
    ls.run()
    timer.cancel()
    return started


def test_next_robot_waits_for_ready():
    """앞 로봇이 준비된(기다림이 끝난) 뒤에 다음 로봇이 시작한다."""
    got = _run({'pinky1': 0.6, 'pinky2': 0.3, 'pinky3': 0.1}, 60.0, 3.0)
    assert list(got) == ROBOTS
    assert got['pinky2'] - got['pinky1'] == pytest.approx(0.6, abs=0.35)
    assert got['pinky3'] - got['pinky2'] == pytest.approx(0.3, abs=0.35)


def test_limit_moves_on():
    """준비가 늦어도 상한(여기서는 0.5초)이 지나면 다음 로봇으로 넘어간다."""
    got = _run({'pinky1': 50.0, 'pinky2': 50.0, 'pinky3': 0.1}, 0.5, 3.0)
    assert list(got) == ROBOTS
    assert got['pinky3'] - got['pinky1'] == pytest.approx(1.0, abs=0.5)


def test_shutdown_stops_chain():
    """런치를 내리는 중에는 다음 로봇을 띄우지 않는다."""
    got = _run({'pinky1': 5.0, 'pinky2': 5.0, 'pinky3': 5.0}, 60.0, 1.0)
    assert list(got) == ['pinky1']
