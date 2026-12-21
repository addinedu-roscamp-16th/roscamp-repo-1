"""PC helper for all three JetCobots. Keep the original aa85 entry point."""
import argparse
import getpass
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import warnings

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'frybot_bringup'))
from frybot_bringup import robot_remote

REGISTRY = Path(robot_remote.USER_FILE)
LOCAL = REGISTRY.parent / 'jetcobot'
ARMS = {
    'aa85': ('cook_arm_a', '2c:cf:67:e5:aa:85', '192.168.0.101'),
    'aab4': ('cook_arm_b', '2c:cf:67:e5:aa:b4', '192.168.0.102'),
    'aa1f': ('jetcobot_aa1f', '2c:cf:67:e5:aa:1f', '192.168.0.103'),
}


def config(arm):
    arm_id, _, host = ARMS[arm]
    return dict(host=host, user='jetcobot', port=22,
                role='transfer' if arm == 'aa1f' else 'cooking',
                cook_arm=arm_id, domain_id=73, workspace='~/frybot_motion_ws',
                python='~/venv/mycobot/bin/python3')


def settings(arm='aa85'):
    """Read only through the registry API. Never print configuration data."""
    expected = config(arm)
    for path in (LOCAL / f'{arm}.yaml', REGISTRY):
        try:
            info = path.lstat()
        except FileNotFoundError:
            continue
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                or info.st_mode & 0o077):
            raise SystemExit(f'{path.name} 소유자와 권한(600)을 확인하세요.')
        try:
            cfg = robot_remote.load_arms(str(path)).get(arm)
        except (yaml.YAMLError, OSError, ValueError, TypeError, AttributeError):
            raise SystemExit(f'{path.name} 형식을 확인하세요.') from None
        if cfg is None:
            if path != REGISTRY:
                raise SystemExit(f'{arm} 전용 등록 항목이 없거나 비활성입니다.')
            continue
        for key in ('user', 'host', 'cook_arm', 'role', 'port'):
            if cfg.get(key, 22 if key == 'port' else None) != expected[key]:
                raise SystemExit(f'{arm} 등록 정보 불일치 ({key})')
        return cfg
    return None


def run(cfg, command, master=False, *, arm='aa85'):
    _, mac, host = ARMS[arm]
    if cfg.get('host') != host or cfg.get('user') != 'jetcobot' or cfg.get('port', 22) != 22:
        raise SystemExit(f'{arm} 접속 대상 불일치')
    guard = (f'test "$(cat /sys/class/net/eth0/address)" = "{mac}" || '
             f'{{ echo "{arm} MAC mismatch" >&2; exit 1; }}; ')
    conn = robot_remote.Ssh(arm, cfg)
    try:
        # First option wins in OpenSSH. Do not use robot_remote's accept-new default.
        opts = ['-o', 'StrictHostKeyChecking=yes', '-o', 'UpdateHostKeys=no',
                '-o', 'ForwardAgent=no', '-o', 'ClearAllForwardings=yes',
                '-o', 'ControlMaster=no']
        if (LOCAL / 'known_hosts').is_file():
            opts += ['-o', f'UserKnownHostsFile={LOCAL}/known_hosts ~/.ssh/known_hosts']
        if not conn.askpass:
            opts += ['-o', 'BatchMode=yes']
        if master:
            socket = Path.home() / f'.{arm}-deploy' / 'ctl'
            socket.parent.mkdir(mode=0o700, exist_ok=True)
            opts = ['-M', '-S', str(socket)] + opts
        else:
            opts += ['-S', 'none']
        return subprocess.run(['/usr/bin/ssh', '-T', *opts, *conn.opts,
                               conn.target, guard + command], env=conn.env,
                              stdin=None if master else subprocess.DEVNULL).returncode
    finally:
        conn.close()


def setup(offline=False, *, arm='aa85'):
    """Add an entry without rewriting any existing Pinky or arm configuration."""
    if settings(arm) is not None:
        print(f'{arm} 기존 등록 유지')
        return
    if not sys.stdin.isatty():
        raise SystemExit('PC 터미널에서 실행하세요.')
    target = LOCAL / f'{arm}.yaml'
    cfg = config(arm)
    print(f"{arm} SSH 설정 (jetcobot@{cfg['host']})")
    print('오프라인 등록' if offline else '로그인과 MAC 확인 후 저장합니다.')
    print(f'{target}에 평문으로 저장합니다 (600). 빈 입력은 취소입니다.')
    with warnings.catch_warnings():
        warnings.simplefilter('error', getpass.GetPassWarning)
        password = getpass.getpass(f'{arm} SSH 비밀번호 (입력 내용 숨김): ')
        if offline and password and password != getpass.getpass('비밀번호 다시 입력: '):
            raise SystemExit('입력 불일치. 저장하지 않았습니다.')
    if not password:
        raise SystemExit('입력 취소. 저장하지 않았습니다.')
    cfg['password'] = password
    if not offline and run(cfg, 'true', arm=arm):
        raise SystemExit(f'{arm} 접속 또는 장비 확인 실패. 저장하지 않았습니다.')
    LOCAL.mkdir(mode=0o700, parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=LOCAL) as temp:
        yaml.safe_dump({'arms': {arm: cfg}}, temp, sort_keys=False)
        temp.flush()
        os.link(temp.name, target)
    print(f'{arm} 설정 저장 완료')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--arm', choices=(*ARMS, 'all'), default='aa85')
    parser.add_argument('action', choices=['setup', 'setup-offline', 'connect', 'check'],
                        nargs='?', default='connect')
    args = parser.parse_args()
    if args.arm == 'all' and args.action == 'connect':
        parser.error('연결 유지 모드는 팔 하나를 지정하세요.')
    failures = 0
    for arm in ARMS if args.arm == 'all' else (args.arm,):
        if args.action in ('setup', 'setup-offline'):
            setup(offline=args.action == 'setup-offline', arm=arm)
            continue
        cfg = settings(arm)
        if cfg is None:
            print(f'{arm} 미등록. --arm {arm} setup 을 먼저 실행하세요.', file=sys.stderr)
            failures += 1
            continue
        if args.action == 'check':
            failures += bool(run(cfg, f'echo "{arm} SSH OK"', arm=arm))
            continue
        socket = Path.home() / f'.{arm}-deploy' / 'ctl'
        if socket.exists():
            check = subprocess.run(['ssh', '-S', str(socket), '-O', 'check',
                                    f"jetcobot@{cfg['host']}"])
            if check.returncode == 0:
                return 0
            raise SystemExit('이전 SSH 소켓 상태를 확인하세요.')
        return run(cfg, f'echo "{arm} SSH 연결됨. 이 창을 열어 두세요."; exec cat >/dev/null',
                   master=True, arm=arm)
    return int(bool(failures))


if __name__ == '__main__':
    sys.exit(main())
