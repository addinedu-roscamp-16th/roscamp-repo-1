"""Local-only SSH helper tests. All paths, prompts and connections use doubles."""
import importlib.util
from pathlib import Path
import runpy
import sys
from unittest.mock import Mock

import pytest

SYSTEMD = Path(__file__).resolve().parents[1] / 'systemd'


@pytest.fixture
def helper(monkeypatch, tmp_path):
    spec = importlib.util.spec_from_file_location('aa85_ssh', SYSTEMD / 'aa85_ssh.py')
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setattr(sys, 'path', list(sys.path))
    monkeypatch.setitem(sys.modules, 'aa85_ssh', module)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'REGISTRY', tmp_path / 'robots.yaml')
    monkeypatch.setattr(module, 'LOCAL', tmp_path / 'jetcobot')
    monkeypatch.setattr(module.subprocess, 'run', Mock(return_value=Mock(returncode=0)))
    monkeypatch.setattr(module.getpass, 'getpass', Mock(return_value='dummy-for-local-test'))
    monkeypatch.setattr(module.sys, 'stdin', Mock(isatty=lambda: True))
    return module


def test_enroll_missing_preserve_existing(helper, capsys):
    original = 'arms:\n  aa85:\n    host: 192.168.0.101\n    user: jetcobot\n    cook_arm: cook_arm_a\n    role: cooking\n'
    helper.REGISTRY.write_text(original)
    helper.REGISTRY.chmod(0o600)
    for arm in helper.ARMS:
        helper.setup(arm=arm)
        assert helper.settings(arm)['host'] == helper.ARMS[arm][2]
    assert helper.REGISTRY.read_text() == original
    assert helper.getpass.getpass.call_count == 2
    for arm in ('aab4', 'aa1f'):
        path = helper.LOCAL / f'{arm}.yaml'
        assert path.stat().st_mode & 0o777 == 0o600
        helper.setup(arm=arm)
    assert helper.getpass.getpass.call_count == 2
    assert 'dummy-for-local-test' not in capsys.readouterr().out


def test_failed_verification_not_saved(helper):
    helper.subprocess.run.return_value.returncode = 1
    with pytest.raises(SystemExit, match='저장하지'):
        helper.setup(arm='aa1f')
    assert helper.settings('aa1f') is None


def test_unsafe_registry_rejected(helper):
    helper.REGISTRY.write_text('arms: {}')
    helper.REGISTRY.chmod(0o644)
    with pytest.raises(SystemExit, match='권한'):
        helper.settings('aab4')
    helper.REGISTRY.chmod(0o600)
    helper.LOCAL.mkdir()
    (helper.LOCAL / 'aa1f.yaml').symlink_to(helper.REGISTRY)
    with pytest.raises(SystemExit, match='권한'):
        helper.settings('aa1f')


@pytest.mark.parametrize('arm', ['aa85', 'aab4', 'aa1f'])
def test_service_checks_target_and_routes(helper, monkeypatch, arm):
    helper.setup(offline=True, arm=arm)
    monkeypatch.setattr(sys, 'argv', ['arm-service', arm, 'status'])
    with pytest.raises(SystemExit) as result:
        runpy.run_path(str(SYSTEMD/'arm-service'), run_name='__main__')
    assert result.value.code == 0
    cmd = helper.subprocess.run.call_args.args[0]
    arm_id, mac, host = helper.ARMS[arm]
    assert cmd[-2] == 'jetcobot@' + host
    assert mac in cmd[-1] and f'status frybot-cook-arm@{arm_id}.service' in cmd[-1]
    assert cmd.index('StrictHostKeyChecking=yes') < cmd.index('StrictHostKeyChecking=accept-new')
    assert 'dummy-for-local-test' not in ' '.join(cmd)
    env = helper.subprocess.run.call_args.kwargs['env']
    assert not Path(env['SSH_ASKPASS']).exists()


def test_wrong_arm_cannot_use_config(helper):
    with pytest.raises(SystemExit, match='불일치'):
        helper.run(helper.config('aa85'), 'true', arm='aa1f')
    helper.subprocess.run.assert_not_called()
