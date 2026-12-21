"""Launch selection, domain isolation and simulated feedback without a ROS graph."""
import os
from pathlib import Path
import runpy
from unittest.mock import patch

from launch import LaunchContext
import pytest

from frybot_arm.cook_arm_driver import FakeBackend

ROOT = Path(__file__).resolve().parents[1]
LAUNCH = runpy.run_path(str(ROOT/'launch/cook_cell.launch.py'))


@pytest.fixture(autouse=True)
def isolated_environment():
    with patch.dict(os.environ):
        yield


def settings(mode='', driver='auto', master='auto', domain='87'):
    ctx = LaunchContext()
    ctx.launch_configurations.update(mode=mode, arm_driver=driver, start_master=master)
    ctx.environment['ROS_DOMAIN_ID'] = domain
    return LAUNCH['_settings'](ctx)


def test_sim_real_and_legacy():
    assert settings('sim') == ('sim', 'fake', True)
    assert settings('real') == ('real', 'none', False)
    assert settings('real', master='true') == ('real', 'none', True)
    assert settings() == ('', 'sim', True)
    assert settings(driver='fake') == ('', 'fake', True)
    with pytest.raises(ValueError):
        settings('real', domain='86')


@pytest.mark.parametrize('mode,driver', [('real', 'fake'), ('sim', 'none'), ('typo', 'auto')])
def test_ambiguous_driver(mode, driver):
    with pytest.raises(ValueError):
        settings(mode, driver)


def test_isolated_launch(tmp_path, monkeypatch):
    (tmp_path/'config').mkdir()
    (tmp_path/'config/fast_loopback.xml').touch()
    monkeypatch.setenv('ROS_STATIC_PEERS', 'unused')
    ctx = LaunchContext()
    for action in LAUNCH['_simulation_env'](str(tmp_path)):
        action.execute(ctx)
    assert ctx.environment['ROS_DOMAIN_ID'] == '86'
    assert ctx.environment['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
    assert ctx.environment['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    assert ctx.environment['FASTRTPS_DEFAULT_PROFILES_FILE'].endswith('fast_loopback.xml')
    assert 'ROS_STATIC_PEERS' not in ctx.environment


def test_simulated_speed_and_stop():
    b = FakeBackend([0.]*6, simulate_motion=True)
    target = [0.]*5 + [-120.]
    b.send_angles(target, 5)
    slow = b._duration
    assert b._now(b._t0+slow/2)[-1] == pytest.approx(-60.)
    b.send_angles(target, 40)
    assert b._duration < slow
    b.stop()
    assert b._now(b._t0+10.) == b.get_angles()
    b.stream_angles([0.]*6, 10)
    assert b._duration == .05
