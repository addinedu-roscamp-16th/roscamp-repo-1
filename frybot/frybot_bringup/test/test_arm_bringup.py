"""[신규 2026-12-22] 관제가 조리 팔 구동부를 켜고 끄는 과정을 가짜 ssh·systemctl 로 돌려 본다.

실제 Pi 에 접속하지 않는다. 등록부의 ssh_bin 자리에 이 PC 의 bash 로 넘기는 스크립트를 준다.
"""
import os
import signal
import subprocess
import sys
import time

import pytest
import yaml

from frybot_bringup import remote
from frybot_bringup import robot_remote

DRIVER = 'frybot-cook-arm@cook_arm_a.service'
CAMERA = 'frybot-arm-camera@cook_arm_a.service'


@pytest.fixture
def pi(tmp_path):
    """가짜 팔 Pi: 켜진 서비스 = on 폴더의 파일. calls 에 systemctl 호출이 남음."""
    on, bin_dir = tmp_path / 'on', tmp_path / 'bin'
    on.mkdir()
    bin_dir.mkdir()
    (tmp_path / 'calls').write_text('')

    def script(name, body):
        path = bin_dir / name
        path.write_text('#!/bin/bash\n' + body)
        path.chmod(0o755)
        return str(path)
    script('systemctl', f'''while [[ $1 == --* ]]; do shift; done
echo "$@" >> {tmp_path}/calls ; act=$1 ; shift ; [[ $1 == --quiet ]] && shift
case $act in
  is-active) [ -e "{on}/$1" ];;
  start) [ -e "{tmp_path}/broken" ] || touch "{on}/$1";;
  stop) for u in "$@"; do rm -f "{on}/$u"; done;;
esac''')
    script('journalctl', 'echo "log line"; [[ "$*" == *-f* ]] && exec sleep 60; exit 0')
    script('cat', f'[ -e {tmp_path}/mac ] && exec /bin/cat {tmp_path}/mac ; echo 00:00')
    ssh = script('ssh', f'''[ -e {tmp_path}/unreachable ] && exit 255
export PATH={bin_dir}:$PATH ; exec bash -c "exec ${{@: -1}}"''')
    reg = tmp_path / 'robots.yaml'
    arm = {'host': '127.0.0.1', 'user': 'x', 'role': 'cooking', 'ssh_bin': ssh}
    reg.write_text(yaml.safe_dump({'robots': {'pinky1': {'host': '127.0.0.1'}}, 'arms': {
        'right': dict(arm, cook_arm='cook_arm_a'), 'wok': dict(arm, cook_arm='cook_arm_b'),
        'noname': dict(arm), 'tray': dict(arm, role='serving', mount='pinky1')}}))
    reg.chmod(0o600)
    return tmp_path, on, str(reg)


def start(reg, arm='right'):
    return subprocess.Popen(
        [sys.executable, '-u', '-m', 'frybot_bringup.robot_remote', arm, '--arm-driver',
         '--robots-file', reg], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env=dict(os.environ, HOME=os.path.dirname(reg)))


def wait_for(check, sec=15):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(.05)
    return False


def finish(proc):
    proc.send_signal(signal.SIGINT)
    out, _ = proc.communicate(timeout=20)
    return proc.returncode, out


def test_units():
    assert robot_remote.arm_units('cook_arm_a') == [CAMERA, DRIVER]     # aa85 는 손목 카메라도
    assert robot_remote.arm_units('cook_arm_b') == ['frybot-cook-arm@cook_arm_b.service']


def test_starts_and_stops_only_its_own(pi):
    """카메라는 이미 켜져 있던 경우: 구동부만 켜고, 끝낼 때 구동부만 끔."""
    root, on, reg = pi
    (on / CAMERA).touch()
    proc = start(reg)
    assert wait_for(lambda: (on / DRIVER).exists())
    time.sleep(4)
    code, out = finish(proc)
    assert code == 0, out
    assert '그대로 둠' in out and '켰음' in out and '관제가 켠 서비스를 껐음' in out
    assert (on / CAMERA).exists() and not (on / DRIVER).exists()
    calls = (root / 'calls').read_text().splitlines()
    assert [c for c in calls if c.startswith('start')] == [f'start {DRIVER}']


def test_running_driver_is_never_restarted(pi):
    root, on, reg = pi
    for unit in (CAMERA, DRIVER):
        (on / unit).touch()
    proc = start(reg)
    assert wait_for(lambda: 'is-active' in (root / 'calls').read_text())
    time.sleep(1)
    code, _ = finish(proc)
    calls = (root / 'calls').read_text()
    assert code == 0 and (on / DRIVER).exists()
    assert 'start ' not in calls and 'stop ' not in calls and 'restart' not in calls


def test_driver_that_dies_is_not_restarted(pi):
    """도중에 꺼진 구동부는 스스로 다시 켜지 않고 알리고 끝남."""
    root, on, reg = pi
    proc = start(reg)
    assert wait_for(lambda: (on / DRIVER).exists())
    time.sleep(4)
    (on / DRIVER).unlink()
    out, _ = proc.communicate(timeout=20)
    assert proc.returncode == 1 and '구동부가 꺼졌습니다' in out
    assert (root / 'calls').read_text().count(f'start {DRIVER}') == 1


def test_failed_start_is_reported(pi):
    root, _, reg = pi
    (root / 'broken').touch()
    out, _ = start(reg).communicate(timeout=20)
    assert '켜지 못함' in out and 'log line' in out


def test_arm_is_found_by_mac_when_registry_has_no_name(pi):
    """등록부에 cook_arm 이 없으면 팔 Pi 의 MAC 으로 구분(웍 팔)."""
    root, on, reg = pi
    (root / 'mac').write_text('2c:cf:67:e5:aa:b4\n')
    proc = start(reg, 'noname')
    assert wait_for(lambda: (on / 'frybot-cook-arm@cook_arm_b.service').exists())
    time.sleep(4)
    code, out = finish(proc)
    assert code == 0 and 'cook_arm_b' in out and not list(on.iterdir())


def test_wrong_arm_is_refused(pi):
    _, _, reg = pi
    for arm in ('noname', 'tray', 'pinky1'):
        proc = start(reg, arm)
        proc.communicate(timeout=20)
        assert proc.returncode == 2


def test_launch_actions_only_for_cooking_arms(pi, monkeypatch, tmp_path):
    from launch.actions import ExecuteProcess, LogInfo
    monkeypatch.setattr(remote, 'get_package_prefix', lambda _: '/x')
    acts = remote.cooking_arm_bringup(pi[2])
    names = [''.join(s.text for s in a.cmd[1]) for a in acts if isinstance(a, ExecuteProcess)]
    assert names == ['noname', 'right', 'wok']
    # [수정 2026-12-22] 접시 이송 팔은 쓰는 로봇에 올린 것만
    acts = remote.serving_arm_bringup(['pinky1'], pi[2])
    assert [''.join(s.text for s in a.cmd[1]) for a in acts] == ['tray']
    assert remote.serving_arm_bringup(['pinky9'], pi[2]) == []
    empty = tmp_path / 'none.yaml'
    empty.write_text('robots: {}\n')
    assert [type(a) for a in remote.cooking_arm_bringup(str(empty))] == [LogInfo]
