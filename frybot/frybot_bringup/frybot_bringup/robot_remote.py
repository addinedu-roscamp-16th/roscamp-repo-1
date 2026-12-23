"""Start, stop, check or update the FryBot software of the registered robots from the central PC over SSH.

    ros2 run frybot_bringup robot_remote pinky1 --map-id test_map_v001     # bring one robot up (Ctrl-C stops it)
    ros2 run frybot_bringup robot_remote --all --check                     # can we log in, is the software there?
    ros2 run frybot_bringup robot_remote --all --stop                      # stop whatever still runs on the robots
    ros2 run frybot_bringup robot_remote --all --deploy                    # copy src/frybot to the robots and build
    # [수정 2026-11-20] 팔 Pi 에서 칠 명령 출력
    ros2 run frybot_bringup robot_remote jetcobot1 --arm-command

Hosts, user and password come from the registry config/registry/robots.yaml.
[수정 2026-12-18] 작업 지시 92: 등록부(비밀번호 포함)를 저장소의
frybot_bringup/config/registry/ 로 옮김(사용자 결정, T-30 의 저장소 밖 보관을
되돌림). 기본은 설치된 share/frybot_bringup/config/registry/robots.yaml.
그것이 없고 예전 위치 ~/.config/frybot/robots.yaml 이 있으면 그것을 읽음.
robots_file 인자로 다른 파일을 줄 수 있음.
real.launch.py runs one "up" process per robot, so one launch on the central PC starts the whole fleet.
[수정 2026-11-20] 등록부의 arms 구역(서빙 팔)을 읽음. enabled 이고 mount 가
그 로봇인 서빙 팔이 있으면, 로봇의 탐색 상대(ROS_STATIC_PEERS)에 팔 주소를
더하고 robot.launch.py 에 serving_arm:=real 을 넘김. 팔 Pi 의 구동부는 원격으로
띄우지 않음(실물 모터를 켜는 일이라 현장에서 직접): --arm-command 가 팔 Pi
에서 칠 명령 한 줄을 만들어 보여 줌.
[수정 2026-12-01] serving_arm:=real 을 넘기지 않는 로봇은 robot.launch.py 가
서빙 팔 대역(serving_arm_sim)을 함께 띄움(팔 작업을 받는 쪽을 런치가 고름).
The password never appears on a command line: ssh asks a helper script for it, which reads it from the environment.
"""
import argparse
import os
import shlex
import signal
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time

import yaml

# [수정 2026-12-18] 작업 지시 92: 기본 등록부는 저장소(registry/), 예전
# 위치(~/.config/frybot)는 저장소 파일이 없을 때의 예비
USER_FILE = os.path.expanduser('~/.config/frybot/robots.yaml')  # 예전 위치
REGISTRY_DIR = os.path.join('config', 'registry')  # 패키지 share 기준
# STACK: pgrep/pkill -f 패턴. '[r]obot' 처럼 한 글자를 []로 감싸면 패턴
# 글자 자체와는 맞지 않아, 이 명령을 실행하는 셸을 스스로 죽이지 않음
# what belongs to the robot-side stack: stopped before a start and by --stop
STACK = ['[r]obot.launch.py', 'lib/[f]rybot_mobile', 'lib/[p]inky_bringup', '[s]llidar', '[r]obot_state_publisher',
         '[c]ontroller_server', '[p]lanner_server', '[b]t_navigator', '[l]ifecycle_manager', '[o]pennav_docking',
         '[m]ap_server', 'lib/nav2_amcl/[a]mcl',
         # [수정 2026-12-15] 작업 지시 59: expression:=true 의 노드
         'lib/[f]rybot_voice', 'lib/[p]inky_emotion', 'lib/[p]inky_led']
# DEPLOY: --deploy 가 로봇에 rsync 로 복사해 빌드하는 패키지(--source 기준)
# [수정 2026-11-17] 로봇 모델(frybot_description)도 로봇에 배포: robot.launch.py 가
# pinky_pro 대신 이 사본으로 robot_state_publisher 를 띄움
# [수정 2026-12-15] 작업 지시 59: 표정·LED 노드(frybot_voice) 추가. 마지막
# 이름은 deploy() 가 로봇의 기존 폴더를 찾는 기준이라 frybot_mobile 을 끝에 둠
DEPLOY = ['frybot_interfaces', 'frybot_control', 'frybot_description',
          'frybot_voice', 'frybot_mobile']
# [수정 2026-12-01] 작업 지시 20: 팔 Pi 에 배포하는 패키지(등록부 arms 의
# role 별). 서빙 팔은 serving_arm_driver, 조리 팔은 cook_arm_driver 만 돎
DEPLOY_ARM = {'serving': ['frybot_interfaces', 'frybot_mobile'],
              'cooking': ['frybot_interfaces', 'frybot_arm']}
# [수정 2026-11-18] T-30: 등록부가 없을 때 안내할 예시 파일 이름
EXAMPLE_NAME = 'robots.example.yaml'


def registry_file(path=''):
    """쓸 등록부 파일 경로를 돌려준다.

    Args:
        path: robots_file 인자. 비었으면 기본 위치.

    Returns:
        path 가 있으면 그대로, 없으면 저장소 등록부(없고 USER_FILE 이
        있으면 USER_FILE).
    """
    if path:
        return path
    # [수정 2026-12-18] 작업 지시 92: 저장소 등록부 → 없으면 예전 위치.
    # 둘 다 없으면 저장소 경로를 돌려주고 registry_missing 이 안내함
    repo = repo_registry()
    if not os.path.isfile(repo) and os.path.isfile(USER_FILE):
        return USER_FILE
    return repo


# [수정 2026-12-18] 작업 지시 92: 신규
def repo_registry() -> str:
    """설치된 패키지의 기본 등록부 경로(있는지는 보지 않음)."""
    from ament_index_python.packages import PackageNotFoundError
    from ament_index_python.packages import get_package_share_directory
    try:
        share = get_package_share_directory('frybot_bringup')
    except PackageNotFoundError:
        # 설치 전(소스에서 바로 실행): 이 파일 옆 패키지 폴더 기준
        share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(share, REGISTRY_DIR, 'robots.yaml')


# [수정 2026-11-18] T-30: 등록부가 없으면 빈 목록·traceback 대신 안내 한 줄
def registry_missing(path: str = '') -> str:
    """등록부 파일이 없을 때 보여 줄 안내 문장을 돌려준다.

    Args:
        path: robots_file 인자. 비었으면 기본 위치를 찾는다.

    Returns:
        등록부가 있으면 빈 문자열, 없으면 찾은 경로와 예시 파일 위치를
        담은 한 줄.
    """
    found = registry_file(path)
    if os.path.isfile(found):
        return ''
    from ament_index_python.packages import get_package_share_directory
    example = os.path.join(get_package_share_directory('frybot_bringup'),
                           'config', EXAMPLE_NAME)
    # [수정 2026-12-18] 작업 지시 92: 안내할 위치를 저장소 등록부로
    return (f'로봇 등록부가 없습니다: {found}. {example} 을 '
            'src/frybot/frybot_bringup/config/registry/robots.yaml 로 '
            '복사해 채우고 빌드하세요')


def load_registry(path=''):
    """{robot id: settings} of the enabled robots, defaults filled in, in the order pinky1, pinky2, ..."""
    path = registry_file(path)
    with open(path) as stream:
        data = yaml.safe_load(stream) or {}
    # defaults 구역을 로봇마다 깔고 로봇 항목의 값이 덮어씀
    defaults = data.get('defaults') or {}
    out = {}
    for rid, cfg in (data.get('robots') or {}).items():
        cfg = {**defaults, **(cfg or {})}
        if not cfg.get('enabled', True):  # enabled: false 는 뺌
            continue
        if not cfg.get('host'):
            raise ValueError(f'{path}: robot {rid} has no host')
        out[rid] = cfg
    # 이름 안의 숫자로 정렬(pinky10 이 pinky2 뒤로 가게)
    # [수정 2026-12-05] 작업 지시 29 Q-6: E731 lambda 대입 → def
    def number(rid):
        return int(''.join(c for c in rid if c.isdigit()) or 0)
    return dict(sorted(out.items(), key=lambda kv: number(kv[0])))


# [수정 2026-11-20] 신규: 등록부의 arms 구역(서빙 팔)
def load_arms(path: str = '') -> dict:
    """등록부의 arms 구역에서 쓸 수 있는 팔을 읽는다.

    Args:
        path: 등록부 경로. 비우면 기본 위치.

    Returns:
        {팔 이름: 설정}. arm_defaults 를 채우고 enabled: false 인 팔은 뺌.
        arms 구역이 없으면 빈 dict.

    Raises:
        OSError: 등록부를 읽지 못할 때.
        ValueError: 켜져 있는데 host 가 빈 팔이 있거나, mount 에 robots 에
            없는 로봇이 있을 때.
    """
    path = registry_file(path)
    with open(path) as stream:
        data = yaml.safe_load(stream) or {}
    defaults = data.get('arm_defaults') or {}
    robots = set(data.get('robots') or {})  # mount 검사용(enabled 와 무관)
    out = {}
    for arm_id, cfg in (data.get('arms') or {}).items():
        cfg = {**defaults, **(cfg or {})}
        if not cfg.get('enabled', True):
            continue
        if not cfg.get('host'):
            raise ValueError(f'{path}: arm {arm_id} has no host')
        # [수정 2026-11-20] mount 는 로봇 하나(문자열) 또는 여러 대(목록).
        # 팔 한 대를 여러 로봇에 옮겨 가며 씀. cfg['mounts'] 에 목록으로 둠
        mount = cfg.get('mount') or []
        mounts = [mount] if isinstance(mount, str) else list(mount)
        mounts = [str(m) for m in mounts]
        unknown = [m for m in mounts if m not in robots]
        if unknown:
            raise ValueError(
                f'{path}: arms.{arm_id}.mount 의 {unknown} 는 robots 에 '
                f'없는 로봇입니다(등록된 로봇: {sorted(robots)})')
        cfg['mounts'] = mounts
        out[arm_id] = cfg
    return out


def mounted_arms(rid: str, arms: dict) -> dict:
    """로봇 `rid` 위에 올릴 수 있는 서빙 팔(role serving, rid 가 mount 에 있음).

    Args:
        rid: 로봇 이름.
        arms: load_arms 가 돌려준 팔 목록.

    Returns:
        {팔 이름: 설정}. 없으면 빈 dict.
    """
    # [수정 2026-11-20] mount 목록(load_arms 의 mounts)에서 찾음
    return {arm_id: cfg for arm_id, cfg in arms.items()
            if rid in cfg.get('mounts', ())
            and cfg.get('role', 'serving') == 'serving'}


class Ssh:
    """One robot's SSH access (key first, then the registry password through an askpass helper)."""

    def __init__(self, rid, cfg):
        self.rid, self.cfg = rid, cfg
        self.target = f"{cfg.get('user', 'pinky')}@{cfg['host']}"  # 계정@주소
        self.env = dict(os.environ)
        self.askpass = None  # askpass 스크립트 경로(비밀번호 없으면 None)
        password = str(cfg.get('password') or '')
        if password:
            # 비밀번호는 환경 변수 FRYBOT_SSH_PASSWORD 로만 넘기고, ssh 가
            # 부르는 askpass 스크립트(권한 700)가 그 값을 출력함
            fd, self.askpass = tempfile.mkstemp(prefix='frybot_askpass_', suffix='.sh')
            os.write(fd, b'#!/bin/sh\nprintf "%s\\n" "$FRYBOT_SSH_PASSWORD"\n')
            os.close(fd)
            os.chmod(self.askpass, stat.S_IRWXU)
            self.env.update(FRYBOT_SSH_PASSWORD=password, SSH_ASKPASS=self.askpass, SSH_ASKPASS_REQUIRE='force')
        # 처음 보는 호스트 키는 받아들임, 접속 6초 제한, 10초마다 확인해
        # 6번 응답 없으면 끊음, 비밀번호는 한 번만 시도
        self.opts = ['-p', str(cfg.get('port', 22)), '-o', 'StrictHostKeyChecking=accept-new', '-o', 'ConnectTimeout=6',
                     '-o', 'ServerAliveInterval=10', '-o', 'ServerAliveCountMax=6', '-o', 'TCPKeepAlive=yes', '-o', 'NumberOfPasswordPrompts=1',
                     '-o', 'PreferredAuthentications=publickey,password', '-o', 'LogLevel=ERROR']

    def cmd(self, script, tty=False):
        """ssh command line that runs `script` in a login-like bash on the robot (its ~/.bashrc is read)."""
        return [self.cfg.get('ssh_bin', 'ssh')] + (['-tt'] if tty else []) + self.opts + \
            [self.target, 'bash -ic ' + shlex.quote(script)]

    def run(self, script, timeout=30):
        """로봇에서 script 를 실행하고 끝날 때까지 기다린다.

        Args:
            script: 로봇의 bash 에서 실행할 셸 문자열.
            timeout: 기다릴 시간(초).

        Returns:
            subprocess.CompletedProcess. stdout 에 stderr 를 합친 글.

        Raises:
            subprocess.TimeoutExpired: timeout 안에 끝나지 않을 때.
        """
        return subprocess.run(self.cmd(script), env=self.env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, timeout=timeout)

    def close(self):
        """임시 askpass 스크립트가 있으면 지운다."""
        if self.askpass and os.path.exists(self.askpass):
            os.remove(self.askpass)


# [수정 2026-11-18] T-38: peers 인자 추가. 값이 있으면 로봇의 탐색을
# 로봇 안 + 관제 PC 로 제한(로봇끼리 서로 탐색하지 않음)
def setup_lines(cfg, peers=''):
    """Shell lines that prepare ROS on the robot: same ROS domain and discovery settings as the central PC.

    Args:
        cfg: 등록부의 로봇 설정.
        peers: 관제 PC 주소. 주면 로봇은 자기 안과 그 주소만 탐색한다.

    Returns:
        로봇의 셸에서 실행할 줄의 목록.
    """
    ws = cfg.get('workspace', '~/frybot_robot_ws')
    lines = [f"source {cfg.get('ros_setup', '/opt/ros/jazzy/setup.bash')}",
             f'[ -f {ws}/install/setup.bash ] && source {ws}/install/setup.bash']
    # domain_id: auto 면 관제 PC 의 ROS_DOMAIN_ID, 아니면 등록부 값
    domain = cfg.get('domain_id', 'auto')
    domain = os.environ.get('ROS_DOMAIN_ID', '') if str(domain) == 'auto' else str(domain)
    if domain:
        lines.append(f'export ROS_DOMAIN_ID={shlex.quote(domain)}')
    # 등록부에 소문자 키(rmw_implementation 등)가 있으면 그 값, 없으면 이 PC 값
    for key in ('RMW_IMPLEMENTATION', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_LOCALHOST_ONLY'):
        value = str(cfg.get(key.lower(), os.environ.get(key, '')))
        # [수정 2026-11-18] T-38: 등록부에 값이 없으면 LOCALHOST
        if peers and key == 'ROS_AUTOMATIC_DISCOVERY_RANGE':
            value = str(cfg.get(key.lower(), 'LOCALHOST'))
        if value:
            lines.append(f'export {key}={shlex.quote(value)}')
    # [수정 2026-11-18] T-38: 관제 PC 만 탐색 상대로 지정
    if peers:
        value = str(cfg.get('ros_static_peers', peers))
        lines.append(f'export ROS_STATIC_PEERS={shlex.quote(value)}')
    # 등록부 env 구역의 값은 그대로 export
    for key, value in (cfg.get('env') or {}).items():
        lines.append(f'export {key}={shlex.quote(str(value))}')
    return lines


# [수정 2026-11-18] T-38: 로봇에 알려 줄 관제 PC 주소를 찾음
def pc_address(host: str) -> str:
    """로봇 쪽에서 본 이 PC 의 주소를 돌려준다.

    Args:
        host: 로봇의 주소(등록부의 host).

    Returns:
        그 로봇으로 나가는 인터페이스의 IPv4 주소.

    Raises:
        OSError: 주소를 풀지 못하거나 그 로봇으로 가는 경로가 없을 때.
    """
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, 9))       # UDP: 패킷은 나가지 않고 경로만 정함
        return sock.getsockname()[0]


def stop_script():
    """로봇 쪽 스택(STACK)을 멈추는 셸 한 줄을 만든다.

    하나라도 돌고 있으면 SIGINT 를 보내고 4초 뒤 남은 것을 SIGKILL 한다.
    끝은 항상 true 라 종료 코드는 0 이다.

    Returns:
        셸 문자열.
    """
    # [수정 2026-12-05] 작업 지시 29 Q-6: E731 lambda 대입 → def
    def kill(sig):
        return ' ; '.join(f'pkill -{sig} -f {shlex.quote(p)}'
                          for p in STACK)
    busy = ' || '.join(f'pgrep -f {shlex.quote(p)} >/dev/null' for p in STACK)
    return f'if {busy}; then {kill("INT")}; sleep 4; {kill("9")}; sleep 1; echo "stopped the old robot stack"; fi; true'


LOG = '~/.frybot/robot_launch.log'           # on the robot


# [수정 2026-11-24] 신규 (MT-4): 등록부 wheel_radius·wheel_separation
WHEEL_KEYS = ('wheel_radius', 'wheel_separation')


def wheel_args(rid: str, cfg: dict) -> dict:
    """등록부 로봇 항목의 바퀴 치수를 robot.launch.py 인자로 만든다.

    Args:
        rid: 로봇 이름(오류 메시지용).
        cfg: 등록부의 로봇 설정.

    Returns:
        {'wheel_radius': '0.02763', ...}. 키가 없거나 비었으면 빠짐.

    Raises:
        ValueError: 값이 숫자가 아닐 때(셸 명령에 엉뚱한 글자가 들어가지
            않게 여기서 멈춤. 명목값 +-10% 범위는 robot.launch.py 가 봄).
    """
    out = {}
    for key in WHEEL_KEYS:
        value = cfg.get(key)
        if value is None or str(value).strip() == '':
            continue
        try:
            out[key] = repr(float(value))
        except (TypeError, ValueError):
            raise ValueError(f'등록부 {rid}.{key}: {value!r} 는 숫자(m)가 '
                             '아닙니다') from None
    return out


# [수정 2026-11-18] map_yaml 인자(robot.launch.py 의 map:=)를 지움(사용자 결정).
# 다른 yaml 을 끼우면 roadmap.json 과 지도 이미지가 어긋남. 필요하면 maps/ 에
# 새 map_id 로 추가
# [수정 2026-11-18] T-38: peers(관제 PC 주소)를 setup_lines 에 넘김
def launch_script(rid, cfg, map_id='', extra=(), peers=''):
    """Shell script that (re)starts the robot stack DETACHED from the SSH session, output to LOG. The stack then
    survives a dropped Wi-Fi link; without a heartbeat from the central PC the robot does not drive anyway."""
    # robot.launch.py 인자: robot_id, map_id, 등록부 initial_pose,
    # launch_args, extra(--arg 키:=값) 순으로 뒤의 것이 덮어씀
    args = {'robot_id': rid}
    if map_id:
        args['map_id'] = map_id
    if cfg.get('initial_pose'):
        args['initial_pose'] = str(cfg['initial_pose'])
    # [수정 2026-11-24] MT-4: 등록부의 로봇별 바퀴 치수. 키가 없으면 넘기지
    # 않아 robot.launch.py 의 명목값(예전과 같음). 범위 검사는 robot.launch.py
    args.update(wheel_args(rid, cfg))
    args.update({k: str(v) for k, v in (cfg.get('launch_args') or {}).items()})
    for item in extra:
        key, _, value = item.partition(':=')
        args[key] = value
    words = ' '.join(shlex.quote(f'{k}:={v}') for k, v in args.items())
    # "robot.launch''.py": the name must not appear in one piece in this shell's own command line, or the clean-up
    # at the start of the script (pkill -f robot.launch.py) would kill the shell that runs it
    return ' ; '.join([stop_script()] + setup_lines(cfg, peers) + [
        'mkdir -p ~/.frybot', f': > {LOG}',
        f"setsid -f nohup ros2 launch frybot_mobile robot.launch''.py {words} >> {LOG} 2>&1 < /dev/null",
        'sleep 1', 'echo FRYBOT_STARTED'])


def follow_script(first_line):
    """Print the robot's launch log from `first_line` on, until the launch is gone."""
    return (f'tail -n +{first_line} -F {LOG} 2>/dev/null & T=$! ; '
            'while pgrep -f "[r]obot.launch.py" >/dev/null; do sleep 2; done ; '
            'sleep 1 ; kill $T 2>/dev/null ; echo FRYBOT_LAUNCH_ENDED')


def up(rid, cfg, a):
    """Start the robot stack and show its log until Ctrl-C (which stops the stack). A lost SSH connection is
    re-opened; the stack keeps running meanwhile."""
    ssh = Ssh(rid, cfg)
    # [수정 2026-11-18] T-38: discovery=peers 면 로봇이 관제 PC 만 탐색.
    # PC 주소를 못 찾으면 예전 방식(subnet)으로 띄우고 알림
    peers = ''
    if a.discovery == 'peers':
        try:
            peers = pc_address(cfg['host'])
        except OSError as err:
            print(f'[{rid}] 관제 PC 주소를 찾지 못해 discovery=subnet 으로 '
                  f'띄웁니다: {err}', flush=True)
    # [수정 2026-11-20] 이 로봇에 올린 서빙 팔: 탐색 상대에 팔 주소를 더하고
    # 팔 작업을 실물 구동부로 넘기게 함(--arg serving_arm:=... 가 있으면 그 값)
    extra = list(a.arg)
    arms = mounted_arms(rid, load_arms(a.robots_file))
    if arms:
        hosts = [str(c['host']) for c in arms.values()]
        if peers:
            peers = ';'.join([peers] + hosts)
        if not any(x.startswith('serving_arm:=') for x in extra):
            extra.append('serving_arm:=real')
        print(f'[{rid}] 서빙 팔 {", ".join(arms)} ({", ".join(hosts)}): '
              'serving_arm:=real' + (', 탐색 상대에 추가' if peers else ''),
              flush=True)
    # 기동 셸: 옛 스택 정지 -> 환경 설정 -> SSH 와 분리해 기동(LOG 로 출력)
    # [수정 2026-11-24] MT-4: 등록부 바퀴 치수가 숫자가 아니면 한 줄로 알리고 1
    try:
        script = launch_script(rid, cfg, a.map_id, extra, peers)
    except ValueError as err:
        print(f'[{rid}] {err}', flush=True)
        ssh.close()
        return 1
    wheel = wheel_args(rid, cfg)
    if wheel:
        print(f'[{rid}] 바퀴 치수(등록부): '
              + ', '.join(f'{k} {v}' for k, v in wheel.items()), flush=True)
    if a.dry_run:
        print(f'[{rid}] {ssh.target}: {script}')
        ssh.close()
        return 0
    # stopping: Ctrl-C·SIGTERM 를 받았음.
    # state['proc']: 지금 로봇 로그를 따라가는 ssh 프로세스
    stopping = threading.Event()
    state = {'proc': None}

    # 신호 처리: 한 번만 알리고 로그를 따라가던 ssh 를 끝냄(스택 정지는 아래)
    def stop(*_):
        if not stopping.is_set():
            stopping.set()
            print(f'[{rid}] stopping the robot stack ...', flush=True)
            if state['proc'] is not None and state['proc'].poll() is None:
                state['proc'].terminate()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    print(f'[{rid}] connecting to {ssh.target} ...', flush=True)
    # 기동 스크립트를 최대 5번(사이 5초) 시도
    started = False
    for attempt in range(5):
        if stopping.is_set():
            break
        try:
            out = ssh.run(script, timeout=60)
            started = 'FRYBOT_STARTED' in out.stdout
            if started:
                break
            tail = [ln for ln in out.stdout.strip().splitlines() if 'job control' not in ln and 'process group' not in ln]
            print(f'[{rid}] could not start (try {attempt + 1}/5): {tail[-1] if tail else "no answer"}', flush=True)
        except subprocess.TimeoutExpired:
            print(f'[{rid}] no answer from {ssh.target} (try {attempt + 1}/5)', flush=True)
        stopping.wait(5.0)
    # seen: 이미 보여 준 로그 줄 수(다시 붙으면 그 다음 줄부터).
    # ended: 로봇에서 런치가 끝남
    code, seen, ended = 0, 0, False
    last = {'t': time.time()}  # 마지막으로 로그 줄을 받은 시각

    def patience():                            # the Pinky is slow while Nav2 starts: say that we are still waiting
        while not stopping.wait(20.0) and not ended:
            if time.time() - last['t'] > 40.0:
                print(f'[{rid}] ... no output from the robot for {time.time() - last["t"]:.0f} s (busy starting, or '
                      f'Wi-Fi stalled); still connected and waiting', flush=True)
    threading.Thread(target=patience, daemon=True).start()
    if not started and not stopping.is_set():
        print(f'[{rid}] SSH failed: check that the robot is on, the address {cfg["host"]} and the password '
              f'in {registry_file(a.robots_file)}', flush=True)
        code = 1
    # 로그 따라가기: SSH 가 끊기면 4초 뒤 다시 붙음(스택은 계속 돎)
    while started and not stopping.is_set() and not ended:
        proc = state['proc'] = subprocess.Popen(ssh.cmd(follow_script(seen + 1)), env=ssh.env, stdin=subprocess.DEVNULL,
                                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        for raw in iter(proc.stdout.readline, b''):
            line = raw.decode(errors='replace').rstrip('\r\n')
            if line == 'FRYBOT_LAUNCH_ENDED':
                ended = True
            elif line and 'no job control' not in line and 'terminal process group' not in line \
                    and not (line.startswith('[') and line[1:2].isdigit() and len(line) < 14):   # bash job notice
                seen += 1
                last['t'] = time.time()
                print(f'[{rid}] {line}', flush=True)
        proc.wait()
        if ended:
            print(f'[{rid}] robot launch ended on the robot (see {LOG} there)', flush=True)
            code = 1
        elif not stopping.is_set():
            print(f'[{rid}] SSH connection lost; the robot stack keeps running, reconnecting ...', flush=True)
            stopping.wait(4.0)
    # 정지 요청이면 로봇 쪽 스택까지 멈추고 종료 코드 0
    if stopping.is_set():
        for attempt in range(4):               # the robot may be out of reach for a moment: keep trying
            try:
                if ssh.run(stop_script() + ' ; echo FRYBOT_STOPPED', timeout=22).stdout.count('FRYBOT_STOPPED'):
                    print(f'[{rid}] robot stack stopped', flush=True)
                    break
            except subprocess.TimeoutExpired:
                pass
            if attempt == 3:
                print(f'[{rid}] could NOT reach the robot to stop it: run "robot_remote {rid} --stop" later '
                      f'(without the central PC it stands still)', flush=True)
        code = 0
    ssh.close()
    return code


def check(rid, cfg, a):
    """로봇에 접속해 설치·설정 상태를 점검하고 결과를 출력한다.

    ROS 환경, 작업 공간, 패키지, Python 모듈, 인터페이스 버전,
    스택 실행 여부를 본다.

    Args:
        rid: 로봇 이름.
        cfg: 등록부의 로봇 설정.
        a: 명령줄 인자(쓰지 않음).

    Returns:
        원격 셸의 종료 코드가 0 이면 0, 아니거나 시간 초과면 1.
        마지막 명령이 echo 라 MISSING 이 있어도 0 일 수 있음.
    """
    ssh = Ssh(rid, cfg)
    ws = cfg.get('workspace', '~/frybot_robot_ws')
    script = ' ; '.join(setup_lines(cfg) + [
        'echo "host=$(hostname) ros=$ROS_DISTRO domain=$ROS_DOMAIN_ID range=$ROS_AUTOMATIC_DISCOVERY_RANGE"',
        f'[ -d {ws}/src ] && echo "workspace={ws} ok" || echo "workspace={ws} MISSING"',
        # [수정 2026-11-17] pinky_bringup 대신 내장 드라이버가 쓰는 것들을 점검
        'for p in frybot_interfaces frybot_control frybot_description frybot_mobile sllidar_ros2 '
        'joint_state_publisher nav2_bt_navigator nav2_amcl opennav_docking; do '
        'ros2 pkg prefix $p >/dev/null 2>&1 && echo "package $p ok" || echo "package $p MISSING"; done',
        'for m in dynamixel_sdk pinkylib tf_transformations; do '
        'python3 -c "import $m" >/dev/null 2>&1 && echo "python $m ok" || echo "python $m MISSING"; done',
        '(ros2 interface show frybot_interfaces/msg/FleetHeartbeat >/dev/null 2>&1 && echo "interfaces up to date") '
        '|| echo "interfaces OLD: run robot_remote --deploy"',
        'pgrep -fa "[r]obot.launch.py" >/dev/null && echo "robot stack RUNNING" || echo "robot stack not running"'])
    try:
        out = ssh.run(script, timeout=40)
        ok = out.returncode == 0
        text = out.stdout
    except subprocess.TimeoutExpired:
        ok, text = False, 'timed out'
    for line in text.splitlines():
        if line.strip() and 'cannot set terminal process group' not in line and 'no job control' not in line:
            print(f'[{rid}] {line.strip()}')
    print(f'[{rid}] {"OK" if ok else "FAILED"} ({ssh.target})', flush=True)
    ssh.close()
    return 0 if ok else 1


def stop(rid, cfg, a):
    """로봇 쪽 스택을 멈춘다(--stop).

    Args:
        rid: 로봇 이름.
        cfg: 등록부의 로봇 설정.
        a: 명령줄 인자(쓰지 않음).

    Returns:
        원격 셸의 종료 코드. 시간 초과면 1.
    """
    ssh = Ssh(rid, cfg)
    try:
        out = ssh.run(stop_script() + ' ; echo done', timeout=30)
        print(f'[{rid}] ' + (out.stdout.strip().splitlines() or ['no answer'])[-1], flush=True)
        return out.returncode
    except subprocess.TimeoutExpired:
        print(f'[{rid}] timed out')
        return 1
    finally:
        ssh.close()


# [수정 2026-12-01] 작업 지시 20: packages 인자(팔 Pi 배포). 비우면 예전처럼
# DEPLOY 를 복사해 frybot_mobile 까지 빌드, 주면 그 패키지만 복사·빌드
def deploy(rid, cfg, a, packages=None):
    """Copy the robot-side packages of this PC's source tree to the robot and build them there."""
    ssh = Ssh(rid, cfg)
    src = os.path.expanduser(a.source)
    ws = cfg.get('workspace', '~/frybot_robot_ws')
    pkgs_list = list(packages or DEPLOY)
    marker = pkgs_list[-1]           # 이미 패키지가 있는 폴더를 찾는 기준
    # 이 PC 소스에 배포할 패키지가 모두 있는지
    missing = [p for p in pkgs_list if not os.path.isdir(os.path.join(src, p))]
    if missing:
        print(f'[{rid}] {src} has no {missing}: pass --source <path of src/frybot>')
        ssh.close()
        return 1
    # rsync 가 쓸 ssh 명령(같은 옵션, askpass 환경은 env 로)
    rsh = ' '.join(shlex.quote(w) for w in [cfg.get('ssh_bin', 'ssh')] + ssh.opts)
    # copy into the folder that already holds the packages on this robot (a second copy elsewhere in the workspace
    # would make colcon refuse to build), else into src/frybot
    try:
        found = ssh.run(f'mkdir -p {ws}/src ; d=$(find {ws}/src -maxdepth 3 '
                        f'-type d -name {marker} | head -n 1) ; '
                        f'[ -n "$d" ] && echo "FRYBOT_SRC=$(dirname "$d")" || echo "FRYBOT_SRC={ws}/src/frybot"', timeout=30)
    except subprocess.TimeoutExpired:
        found = None
    where = [ln.split('=', 1)[1].strip() for ln in (found.stdout.splitlines() if found else []) if ln.startswith('FRYBOT_SRC=')]
    if not where:
        print(f'[{rid}] could not reach the robot ({ssh.target})')
        ssh.close()
        return 1
    folder = where[-1]  # 로봇에서 패키지를 둘 폴더
    dest = f'{ssh.target}:{folder[2:] if folder.startswith("~/") else folder}/'
    # --delete: 복사하는 패키지 폴더 안에서 로봇 쪽에만 있는 파일은 지움
    cmd = ['rsync', '-az', '--delete', '--exclude', '__pycache__', '--exclude', '*.pyc', '-e', rsh] + \
        [os.path.join(src, p) for p in pkgs_list] + [dest]
    print(f'[{rid}] copying {", ".join(pkgs_list)} to {dest}', flush=True)
    if a.dry_run:
        print(f'[{rid}] ' + ' '.join(cmd))
        ssh.close()
        return 0
    # 복사한 뒤 로봇에서 colcon 빌드(최대 1800초)
    try:
        ssh.run(f'mkdir -p {folder}', timeout=20)
        code = subprocess.run(cmd, env=ssh.env, stdin=subprocess.DEVNULL).returncode
        if code == 0:
            print(f'[{rid}] building on the robot (the interfaces take a few minutes on a Pinky) ...', flush=True)
            # A workspace built earlier without --symlink-install cannot be rebuilt with it ("failed to create
            # symbolic link ... Is a directory"): the first deploy clears the build results of these packages.
            pkgs = ' '.join(pkgs_list)
            # [수정 2026-12-01] 팔 Pi 는 복사한 패키지만 빌드(--packages-select)
            what = (f'--packages-select {pkgs}' if packages
                    # [수정 2026-12-15] 작업 지시 59: frybot_voice 추가
                    else '--packages-up-to frybot_mobile frybot_voice')
            build = ' ; '.join([
                'set -o pipefail', f"source {cfg.get('ros_setup', '/opt/ros/jazzy/setup.bash')}", f'cd {ws}',
                f'if [ ! -f build/.frybot_symlink_install ]; then for p in {pkgs}; do rm -rf build/$p install/$p; done; '
                'echo "cleared old build results"; fi',
                f'colcon build --symlink-install {what} 2>&1 | tail -n 15 '
                '&& touch build/.frybot_symlink_install'])
            out = ssh.run(build, timeout=1800)
            for line in out.stdout.splitlines()[-15:]:
                if 'no job control' not in line and 'terminal process group' not in line:
                    print(f'[{rid}] {line}')
            code = out.returncode
        print(f'[{rid}] deploy {"finished" if code == 0 else "FAILED"}', flush=True)
        return code
    finally:
        ssh.close()


# [수정 2026-11-20] 신규: 팔 Pi 에서 serving_arm.launch.py 를 띄우는 명령
# [수정 2026-11-20] mount 인자 추가: 팔은 한 번에 한 로봇 위에만 있음
def arm_command(arm_id: str, cfg: dict, reg: dict, mount: str) -> str:
    """팔 Pi 에서 칠 셸 명령 한 줄(비밀번호 없음)을 만든다.

    팔은 자기 안, 지금 팔을 올린 로봇(mount), 관제 PC 만 탐색한다(T-38 의
    peers 방식). 관제 PC 주소를 찾지 못하면 그 자리를 빈칸으로 두고 알린다.

    Args:
        arm_id: 등록부 arms 의 팔 이름.
        cfg: 그 팔의 설정(load_arms).
        reg: 로봇 등록부(load_registry).
        mount: 지금 팔을 올린 로봇. cfg 의 mount 목록 안에 있어야 함.

    Returns:
        `ssh 계정@주소` 로 들어가 그대로 붙여 넣을 한 줄.

    Raises:
        ValueError: mount 가 켜진 로봇이 아닐 때.
    """
    if mount not in reg:
        raise ValueError(f'{arm_id}: mount {mount!r} 가 켜진 robots 에 '
                         '없습니다')
    # [수정 2026-12-01] 작업 지시 24 mobile B-5: PC 주소·python·serial_port 는
    # _arm_pi_common(cook_command 와 같이 씀)
    pc, args = _arm_pi_common(arm_id, cfg, {'robot_id': mount})
    # 탐색 상대: 지금 팔을 올린 로봇 + 관제 PC
    peers = f"{reg[mount]['host']};{pc}"
    args.update({k: str(v) for k, v in (cfg.get('launch_args') or {}).items()})
    words = ' '.join(shlex.quote(f'{k}:={v}') for k, v in args.items())
    return ' ; '.join(setup_lines(cfg, peers) + [
        f'ros2 launch frybot_mobile serving_arm.launch.py {words}'])


# [수정 2026-12-01] 작업 지시 24 mobile B-5: arm_command·cook_command 에 두 벌
# 있던 관제 PC 주소 조회와 등록부 키 -> 런치 인자 매핑을 한 곳에
def _arm_pi_common(label: str, cfg: dict, args: dict) -> tuple[str, dict]:
    """팔 Pi 명령에 공통인 관제 PC 주소와 런치 인자.

    Args:
        label: 오류 출력에 쓸 이름.
        cfg: 그 팔의 설정(load_arms).
        args: 앞에 둘 런치 인자(robot_id 또는 arm_id).

    Returns:
        (관제 PC 주소 또는 빈칸 표시, args 에 python·port 를 더한 dict).
        등록부의 baud 는 넘기지 않음(구동부 기본 1000000).
    """
    try:
        pc = pc_address(cfg['host'])
    except OSError as err:
        print(f'[{label}] 관제 PC 주소를 찾지 못함: {err}', file=sys.stderr)
        pc = '<관제 PC 주소>'
    # [수정 2026-12-17] 작업 지시 71(T-134): 매장 기동은 관제 신호 없이는 팔
    # 작업을 시작하지 않음(팔만 시험할 때는 fms_required:=false 로 고쳐 침)
    args['fms_required'] = 'true'
    for key, name in (('python', 'python'), ('serial_port', 'port')):
        if cfg.get(key):
            args[name] = str(cfg[key])
    return pc, args


# [수정 2026-12-01] 작업 지시 20: 신규. 조리 팔 Pi 에서 칠 명령
def cook_command(cook_arm: str, cfg: dict) -> str:
    """조리 팔 Pi 에서 cook_arm_driver 를 띄우는 셸 명령 한 줄(비밀번호 없음).

    팔은 자기 안과 관제 PC(Master Controller)만 탐색한다(T-38 의 peers
    방식). 백엔드는 pymycobot(실물)이라 사용자가 현장에서 직접 친다.

    Args:
        cook_arm: cook_arm_a | cook_arm_b.
        cfg: 그 팔의 설정(load_arms).

    Returns:
        팔 Pi 에서 그대로 붙여 넣을 한 줄.
    """
    # [수정 2026-12-01] 작업 지시 24 mobile B-5: _arm_pi_common
    pc, args = _arm_pi_common(cook_arm, cfg, {'arm_id': cook_arm})
    words = ' '.join(shlex.quote(f'{k}:={v}') for k, v in args.items())
    return ' ; '.join(setup_lines(cfg, pc) + [
        f'ros2 launch frybot_arm cook_arm.launch.py {words}'])


# [수정 2026-12-22] 신규(사용자 요청): 관제를 켜면 조리 팔 Pi 의 구동부도 AMR 처럼
# 같이 켬. 켜는 것은 팔 Pi 에 설치된 systemd 사용자 서비스(frybot_arm/systemd)
def arm_units(cook_arm: str) -> list:
    """조리 팔 Pi 에서 켤 서비스 이름(구동부, 손목 카메라를 쓰는 팔은 송신기도).

    Args:
        cook_arm: cook_arm_a | cook_arm_b.

    Returns:
        systemd 사용자 서비스 이름 목록.
    """
    import json

    import frybot_arm
    units = [f'frybot-cook-arm@{cook_arm}.service']
    # 카메라 설정은 frybot_arm 패키지 안(arm_data/<팔>/calib.json 의 camera)
    path = os.path.join(os.path.dirname(frybot_arm.__file__), 'arm_data', cook_arm,
                        'calib.json')
    if os.path.isfile(path):
        with open(path, encoding='utf-8') as stream:
            if json.load(stream).get('camera'):
                units.insert(0, f'frybot-arm-camera@{cook_arm}.service')
    return units


def find_cook_arm(ssh: Ssh) -> str:
    """등록부에 cook_arm 이 없을 때 팔 Pi 의 eth0 MAC 으로 어느 팔인지 알아낸다.

    Returns:
        cook_arm_a | cook_arm_b | jetcobot_aa1f(접시 이송 팔, [수정 2026-12-22]). 접속하지 못했거나 모르는 장비면 빈 문자열.
    """
    from frybot_arm.core.joint_motion import DEVICE_MAC
    try:
        out = ssh.run('cat /sys/class/net/eth0/address', timeout=15).stdout
    except subprocess.TimeoutExpired:
        return ''
    return next((arm for arm, mac in DEVICE_MAC.items() if mac in out.split()), '')


ARM_CTL = 'systemctl --user --no-ask-password --no-pager'


def arm_start_script(units: list) -> str:
    """꺼져 있는 서비스만 켜는 셸. 켜져 있던 것은 건드리지 않음(다시 켜지 않음)."""
    return ' ; '.join(
        f'if {ARM_CTL} is-active --quiet {u}; then echo "FRYBOT_ARM kept {u}"; '
        f'elif {ARM_CTL} start {u} && sleep 3 && {ARM_CTL} is-active --quiet {u}; '
        f'then echo "FRYBOT_ARM started {u}"; else echo "FRYBOT_ARM failed {u}"; '
        f'journalctl --user -u {u} -n 8 --no-pager; fi' for u in units)


def arm_follow_script(units: list) -> str:
    """서비스 로그를 보여 주며 SSH 를 붙잡고 있는 셸.

    팔 Pi 는 Linger=no 라 마지막 SSH 가 끝나면 systemd 가 서비스도 멈춘다. 그래서
    관제가 켜져 있는 동안 이 연결을 유지한다. 구동부가 꺼지면 끝난다. 연결이 끊기면
    ALIVE 를 쓰지 못해 Pi 쪽 셸도 끝난다.
    """
    logs = ' '.join(f'-u {u}' for u in units)
    return (f'journalctl --user {logs} -n 0 -f -o cat & T=$! ; '
            'trap "kill $T 2>/dev/null" EXIT ; trap exit PIPE HUP TERM ; '
            f'while {ARM_CTL} is-active --quiet {units[-1]}; do '
            'echo FRYBOT_ARM_ALIVE || break ; sleep 3; done ; echo FRYBOT_ARM_ENDED')


def arm_up(name: str, cfg: dict, a) -> int:
    """조리 팔 구동부를 켜고 Ctrl-C 까지 로그를 보여 준다(팔을 움직이지 않음).

    이미 켜져 있던 서비스는 다시 켜지 않고, 끝낼 때도 여기서 켠 것만 끈다. SSH 가
    끊기면 다시 붙되 꺼진 구동부를 스스로 다시 켜지 않는다(관제 끊김 차단이 재시작으로
    풀리지 않게).

    Args:
        name: 등록부 arms 의 팔 이름.
        cfg: 그 팔의 설정(load_arms).
        a: 명령줄 인자.

    Returns:
        종료 코드. 0 정지 요청으로 끝남, 1 켜지 못했거나 구동부가 꺼짐, 2 설정 오류.
    """
    # [수정 2026-12-22] 사용자 요청: 접시 이송 팔(role serving, aa1f)도 조리 팔처럼 켬
    allowed = {'cooking': ('cook_arm_a', 'cook_arm_b'),
               'serving': ('jetcobot_aa1f',)}.get(cfg.get('role', ''), ())
    if not allowed:
        print(f'[{name}] 구동부를 켤 수 있는 팔(role: cooking·serving)이 아닙니다', flush=True)
        return 2
    ssh = Ssh(name, cfg)
    cook = a.cook_arm or str(cfg.get('cook_arm', '')) or find_cook_arm(ssh)
    if cook not in allowed:
        print(f'[{name}] {cfg["host"]} 가 어느 팔인지 알 수 없습니다: 팔 전원·주소·계정을 '
              '확인하거나 등록부에 cook_arm 을 적으세요', flush=True)
        ssh.close()
        return 2
    units = arm_units(cook)
    if a.dry_run:
        print(f'[{name}] {ssh.target}: {arm_start_script(units)}')
        ssh.close()
        return 0
    stopping, state = threading.Event(), {'proc': None}

    def stop(*_):
        stopping.set()
        if state['proc'] is not None and state['proc'].poll() is None:
            state['proc'].terminate()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f'[{name}] {cook}: {ssh.target} 에 접속 ...', flush=True)
    started, failed, answered, ended, tries = [], False, False, False, 0
    while not stopping.is_set() and not ended and not failed:
        # 처음 한 번만 켬. 답을 받은 뒤에는 로그만 따라감
        script = arm_follow_script(units)
        if not answered:
            script = arm_start_script(units) + ' ; ' + script
        proc = state['proc'] = subprocess.Popen(
            ssh.cmd(script), env=ssh.env, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if stopping.is_set():       # 접속을 여는 사이에 정지 요청이 온 경우
            proc.terminate()
        for raw in iter(proc.stdout.readline, b''):
            line = raw.decode(errors='replace').rstrip('\r\n')
            if line.startswith('FRYBOT_ARM '):
                answered = True
                _, what, unit = line.split(' ', 2)
                if what == 'started':
                    started.append(unit)
                failed = failed or (what == 'failed' and unit == units[-1])
                print(f'[{name}] {unit}: ' + {
                    'started': '켰음', 'kept': '이미 켜져 있음(그대로 둠)'}.get(
                        what, '켜지 못함'), flush=True)
            elif line == 'FRYBOT_ARM_ENDED':
                ended = True
            elif (line and line != 'FRYBOT_ARM_ALIVE' and 'no job control' not in line
                    and 'terminal process group' not in line
                    and not (line.startswith('[') and line[1:2].isdigit()
                             and len(line) < 14)):
                print(f'[{name}] {line}', flush=True)
        proc.wait()
        if stopping.is_set() or ended or failed:
            break
        tries = 0 if answered else tries + 1
        if tries >= 5:
            print(f'[{name}] SSH 접속 실패: 팔 전원, 주소 {cfg["host"]}, 등록부의 계정을 '
                  '확인하세요', flush=True)
            failed = True
            break
        print(f'[{name}] SSH 연결이 없어 다시 붙습니다', flush=True)
        stopping.wait(4.0)
    if ended:
        print(f'[{name}] 구동부가 꺼졌습니다. 다시 켜려면 관제를 다시 켜세요', flush=True)
    # 처음 켜는 중에 정지 요청이 오면 켰다는 답을 못 받았을 수 있음: 모르면 알림
    if stopping.is_set() and not answered:
        print(f'[{name}] 켜는 중에 멈춰서 구동부 상태를 확인하지 못했습니다', flush=True)
    if started:      # 여기서 켠 것만 끔
        words = ' '.join(started)
        for _ in range(3):
            try:
                if 'FRYBOT_STOPPED' in ssh.run(
                        f'{ARM_CTL} stop {words} && echo FRYBOT_STOPPED', timeout=25).stdout:
                    print(f'[{name}] 관제가 켠 서비스를 껐음', flush=True)
                    break
            except subprocess.TimeoutExpired:
                pass
        else:
            print(f'[{name}] 끄지 못했습니다: 팔 Pi 에서 {words} 를 확인하세요', flush=True)
    ssh.close()
    return 1 if ended or failed else 0


def main(argv=None):
    """명령줄을 읽어 로봇마다 기동·점검·정지·배포하거나 팔 Pi 명령을 출력한다.

    Args:
        argv: 명령줄 인자. None 이면 sys.argv.

    Returns:
        종료 코드. 0 성공, 1 등록부 오류·작업 실패, 2 잘못된 이름·인자.
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('robots', nargs='*', help='robot ids from the registry (or --all)')
    # 등록된 로봇 전부(--arm-command 면 켜진 팔 전부)
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--robots-file', default='',
                    # [수정 2026-12-18] 작업 지시 92: 기본 위치 설명
                    help='registry yaml (default: config/registry/robots.yaml'
                         ' of frybot_bringup, else'
                         ' ~/.config/frybot/robots.yaml;'
                         ' exits with a hint if missing)')
    ap.add_argument('--map-id', default='', help='measured map id for robot.launch.py')
    # [수정 2026-11-18] --map(로봇의 지도 yaml)을 지움. map_id 지도만 씀
    ap.add_argument('--arg', action='append', default=[], help='extra robot.launch.py argument, e.g. --arg speed:=0.06')
    # [수정 2026-11-18] T-38: 로봇의 DDS 탐색 범위
    ap.add_argument('--discovery', default='peers',
                    choices=('peers', 'subnet'),
                    help='peers: the robot discovers only itself and this '
                         'PC (default); subnet: everything on the LAN, as '
                         'before 2026-11-18')
    ap.add_argument('--check', action='store_true')  # 접속·설치 점검
    ap.add_argument('--stop', action='store_true')  # 로봇 쪽 스택 정지
    ap.add_argument('--deploy', action='store_true')  # 복사 + 로봇에서 빌드
    ap.add_argument('--source', default='~/frybot_ws/src/frybot', help='source tree to deploy')
    ap.add_argument('--dry-run', action='store_true', help='print what would run')
    # [수정 2026-11-20] 팔 Pi 에서 칠 명령 출력(팔 이름을 줌)
    ap.add_argument('--arm-command', action='store_true',
                    help='print the command that starts the serving arm '
                         'driver on the arm Pi (arm ids from arms:)')
    # [수정 2026-12-22] 조리 팔 구동부를 켜고 로그를 보여 줌(real.launch 가 씀)
    ap.add_argument('--arm-driver', action='store_true',
                    help='start the cooking arm driver service on its Pi and '
                         'follow it until Ctrl-C (one arm id from arms:)')
    # [수정 2026-11-20] --arm-command 에서 지금 팔을 올린 로봇
    ap.add_argument('--mount', default='',
                    help='with --arm-command: the robot the arm sits on now '
                         '(needed when its mount lists several robots)')
    # [수정 2026-12-01] 작업 지시 20: 조리 팔(role cooking)의 관제 이름
    ap.add_argument('--cook-arm', default='',
                    choices=('', 'cook_arm_a', 'cook_arm_b'),
                    help='with --arm-command on a cooking arm: its arm_id '
                         '(cook_arm_b = wok arm, cook_arm_a = right arm); '
                         'default: the registry key cook_arm')
    a, _ = ap.parse_known_args(argv)          # ignore the --ros-args that a launch file may append
    # [수정 2026-11-18] T-30: 등록부가 없으면 traceback 대신 안내하고 1로 끝냄
    missing = registry_missing(a.robots_file)
    if missing:
        print(missing, file=sys.stderr)
        return 1
    reg = load_registry(a.robots_file)
    # [수정 2026-11-20] 등록부 arms 구역의 오류(없는 mount 등)를 traceback 대신
    # 한 줄로 알리고 1로 끝냄
    # [수정 2026-12-01] 작업 지시 24 mobile B-6: load_arms 를 한 번만
    # 읽음(전에는 검증·팔 명령·배포에서 세 번)
    try:
        arms = load_arms(a.robots_file)
    except ValueError as err:
        print(err, file=sys.stderr)
        return 1
    # [수정 2026-12-22] 조리 팔 구동부 켜기(팔 하나에 프로세스 하나)
    if a.arm_driver:
        if len(a.robots) != 1 or a.robots[0] not in arms:
            print(f'--arm-driver 에는 켜진 팔 하나를 주세요: {list(arms)}', file=sys.stderr)
            return 2
        return arm_up(a.robots[0], arms[a.robots[0]], a)
    # [수정 2026-11-20] 팔 Pi 명령 출력(실행하지 않음)
    if a.arm_command:
        ids = list(arms) if a.all else a.robots
        unknown = [x for x in ids if x not in arms]
        if unknown or not ids:
            print(f'arms {unknown or "(none given)"} are not enabled in '
                  f'{registry_file(a.robots_file)}; enabled: {list(arms)}')
            return 2
        for arm_id in ids:
            cfg = arms[arm_id]
            # [수정 2026-12-01] 작업 지시 20: 조리 팔은 cook_arm.launch.py
            if cfg.get('role') == 'cooking':
                cook = a.cook_arm or str(cfg.get('cook_arm', ''))
                if cook not in ('cook_arm_a', 'cook_arm_b'):
                    print(f'{arm_id}: 조리 팔 이름을 --cook-arm 으로 주세요 '
                          '(cook_arm_b = 웍 팔, cook_arm_a = 오른팔)',
                          file=sys.stderr)
                    return 2
                print(f"# {arm_id} = {cook}: ssh "
                      f"{cfg.get('user', 'jetcobot')}@{cfg['host']} 로 들어가 "
                      '실행')
                print(cook_command(cook, cfg))
                continue
            # [수정 2026-11-20] mount 가 여럿이면 --mount 필수
            mounts = cfg['mounts']
            mount = a.mount or (mounts[0] if len(mounts) == 1 else '')
            if not mount:
                print(f'{arm_id}: mount 후보가 여럿입니다 {mounts}. 지금 팔을 '
                      f'올린 로봇을 --mount 로 주세요 (예: --mount '
                      f'{mounts[0] if mounts else "pinky1"})', file=sys.stderr)
                return 2
            if mount not in mounts:
                print(f'{arm_id}: --mount {mount} 는 mount 목록 {mounts} 에 '
                      '없습니다', file=sys.stderr)
                return 2
            print(f"# {arm_id} on {mount}: ssh "
                  f"{cfg.get('user', 'jetcobot')}@{cfg['host']} 로 들어가 실행")
            print(arm_command(arm_id, cfg, reg, mount))
        return 0
    # [수정 2026-12-01] 작업 지시 20: 팔 이름을 주면 그 팔 Pi 에 배포
    # (role 별 패키지만 복사·빌드). --all 은 예전처럼 로봇만
    if a.deploy and a.robots and all(x in arms for x in a.robots):
        return max(deploy(x, arms[x], a,
                          DEPLOY_ARM.get(arms[x].get('role'),
                                         DEPLOY_ARM['serving']))
                   for x in a.robots)
    ids = list(reg) if a.all else a.robots
    unknown = [r for r in ids if r not in reg]
    if unknown or not ids:
        print(f'robots {unknown or "(none given)"} are not in {registry_file(a.robots_file)}; registered: {list(reg)}')
        return 2
    # 작업 하나만: --check, --stop, --deploy 순으로 우선, 없으면 기동(up)
    job = check if a.check else stop if a.stop else deploy if a.deploy else up
    if job is up and len(ids) > 1:
        print('bring-up runs one robot per process: use "ros2 launch frybot_bringup robots.launch.py" for the fleet')
        return 2
    return max(job(rid, reg[rid], a) for rid in ids)


if __name__ == '__main__':
    sys.exit(main())
