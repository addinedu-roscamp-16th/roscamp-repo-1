# [수정 2026-12-16] 작업 지시 67: 신규
"""관제 PC 에서 로봇의 카메라 허브·도킹 프로그램을 켜고 끄고, 상태를 받는다.

fleet_run.py 가 쓴다. 이 도구가 켠 것만 번호 파일(~/.frybot/fleet_run_*.pid)로
기억해 끈다. 이미 켜져 있는 것이 있으면 켜지 않고 알린다.
"""
from __future__ import annotations

import base64
import json
import os
import pathlib
import re
import shlex
import subprocess
import tempfile
import threading
import time

import yaml

PROGRAMS = {'hub': 'camera_hub.py', 'dock': 'aruco_dock_counter.py'}
# 켜기 전에 하나도 없어야 하는 것(카메라·바퀴를 함께 쓰면 안 됨)
CONFLICTS = ('[c]amera_hub.py', '[a]ruco_dock', '[c]amera_streamer',
             '[r]picam-vid', '[r]obot.launch.py', 'lib/[f]rybot_mobile')
PROBE = pathlib.Path(__file__).with_name('robot_probe.py')


class LocalShell:
    """이 PC 에서 실행하는 셸(PC 의 상태 측정, 로봇 없는 시험)."""

    def __init__(self, env: dict | None = None) -> None:
        """환경변수 env 를 더해 만든다."""
        self.env = {**os.environ, **(env or {})}

    def cmd(self, script: str) -> list[str]:
        """셸 글 script 를 실행할 명령."""
        return ['bash', '-c', script]

    def run(self, script: str, timeout: float = 30):
        """실행하고 끝날 때까지 기다린다(robot_remote.Ssh.run 과 같음)."""
        return subprocess.run(
            self.cmd(script), env=self.env, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            timeout=timeout)

    def close(self) -> None:
        """할 일 없음."""


class RobotSide:
    """로봇 한 대의 카메라 허브와 도킹 프로그램."""

    def __init__(self, rid: str, shell, folder: str,
                 setup: list[str] = ()) -> None:
        """로봇을 정한다.

        Args:
            rid: 로봇 이름.
            shell: run(script, timeout) 이 있는 셸(Ssh 또는 LocalShell).
            folder: 두 프로그램이 있는 폴더.
            setup: ROS 설정 줄(robot_remote.setup_lines).
        """
        self.rid, self.shell, self.folder = rid, shell, folder
        self.setup = list(setup)

    def _run(self, script: str, timeout: float = 30) -> str:
        try:
            return self.shell.run(script, timeout=timeout).stdout
        except subprocess.TimeoutExpired:
            return 'TIMEOUT'

    def running(self) -> list[str]:
        """카메라·바퀴를 쓰는 프로그램 중 켜져 있는 것.

        Raises:
            RuntimeError: 로봇이 답하지 않음(모르는 채로 켜지 않게).
        """
        out = self._run(' ; '.join(
            f'pgrep -f {shlex.quote(p)} >/dev/null && echo "BUSY={p}"'
            for p in CONFLICTS) + ' ; echo CHECKED')
        if 'CHECKED' not in out:
            raise RuntimeError(f'{self.rid}: 로봇이 답하지 않음')
        return [x.split('=', 1)[1].replace('[', '').replace(']', '')
                for x in out.splitlines() if x.startswith('BUSY=')]

    def start(self, name: str) -> None:
        """허브('hub')나 도킹 프로그램('dock')을 켠다.

        Raises:
            RuntimeError: 켜지지 않았거나 곧 죽었을 때(로그 끝을 담음).
        """
        program = PROGRAMS[name]
        env = f'CAMERA_HUB=1 ROBOT_ID={self.rid} ' if name == 'dock' else ''
        pid = f'$HOME/.frybot/fleet_run_{name}.pid'
        log = f'$HOME/.frybot/fleet_run_{name}.log'
        # 프로그램이 sh 자리를 이어받아(exec) 적어 둔 번호가 그대로 쓰임
        inner = (f'echo $$ > "{pid}"; exec env {env}python3 -u {program} '
                 f'> "{log}" 2>&1 < /dev/null')
        out = self._run(' ; '.join(
            (self.setup if name == 'dock' else []) + [
                'mkdir -p "$HOME/.frybot"',
                f'cd {self.folder} && setsid -f sh -c {shlex.quote(inner)}',
                'sleep 2', f'P=$(cat "{pid}")',
                f'grep -qa {program} /proc/$P/cmdline && echo STARTED '
                f'|| tail -n 5 "{log}"']))
        if 'STARTED' not in out:
            raise RuntimeError(f'{self.rid}: {program} 이 켜지지 않음: '
                               f'{out.strip()[-400:]}')

    def stop(self, name: str) -> str:
        """이 도구가 켠 프로그램만 끈다(먼저 SIGTERM, 6초 뒤 SIGKILL).

        Returns:
            STOPPED, KILLED, NONE(켠 적 없거나 이미 끝남), TIMEOUT.
        """
        program = PROGRAMS[name]
        pid = f'$HOME/.frybot/fleet_run_{name}.pid'
        alive = f'grep -qa {program} /proc/$P/cmdline 2>/dev/null'
        out = self._run(
            f'P=$(cat "{pid}" 2>/dev/null); '
            f'if [ -z "$P" ] || ! {alive}; then echo END=NONE; else '
            'kill -TERM $P; R=STOPPED; '
            f'for i in $(seq 30); do {alive} || break; sleep 0.2; done; '
            f'if {alive}; then kill -KILL $P; R=KILLED; sleep 0.3; fi; '
            f'echo END=$R; fi; rm -f "{pid}"', timeout=20)
        found = re.search(r'END=(\w+)', out)
        return found[1] if found else 'TIMEOUT'

    def kill_dock(self) -> str:
        """멈춤 명령을 듣지 않는 도킹 프로그램을 곧바로 끈다.

        먼저 SIGTERM(스스로 0 속도를 1초 동안 냄), 0.6초 뒤에도 남으면
        SIGKILL. 속도 명령이 끊기면 pinky_driver 가 0.3초 뒤 바퀴를 세운다.
        """
        pid = '$HOME/.frybot/fleet_run_dock.pid'
        alive = (f'grep -qa {PROGRAMS["dock"]} /proc/$P/cmdline '
                 '2>/dev/null')
        return self._run(
            f'P=$(cat "{pid}" 2>/dev/null); if [ -n "$P" ] && {alive}; then '
            f'kill -TERM $P; sleep 0.6; {alive} && kill -KILL $P; '
            'echo KILLED; else echo NONE; fi', timeout=10).strip()


class LineReader:
    """오래 도는 명령 하나의 출력을 줄마다 넘긴다. 끊기면 다시 띄운다."""

    def __init__(self, cmd: list[str], on_line, env: dict | None = None,
                 retry_sec: float = 3.0) -> None:
        """곧바로 시작한다.

        Args:
            cmd: 실행할 명령.
            on_line: 줄 하나를 받는 함수(다른 스레드에서 부름).
            env: 환경변수.
            retry_sec: 끝났을 때 다시 띄우기까지(초).
        """
        self.cmd, self.on_line, self.env = cmd, on_line, env
        self.retry, self.restarts = retry_sec, 0
        self._end = threading.Event()
        self.proc = None
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        while not self._end.is_set():
            self.proc = subprocess.Popen(
                self.cmd, env=self.env, stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                start_new_session=True)
            for line in self.proc.stdout:
                self.on_line(line)
            self.proc.wait()
            if not self._end.wait(self.retry):
                self.restarts += 1

    def close(self) -> None:
        """명령을 끝낸다."""
        self._end.set()
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
        self.thread.join(3.0)


def probe_reader(shell, on_data, period: float = 5.0) -> LineReader:
    """robot_probe.py 를 셸에서 띄워 값을 on_data(dict)로 준다."""
    code = base64.b64encode(PROBE.read_bytes()).decode()
    script = ('exec python3 -u -c "import base64;'
              f"exec(base64.b64decode('{code}'))\" {period}")

    def line(text: str) -> None:
        if text.startswith('{'):
            try:
                on_data(json.loads(text))
            except ValueError:
                return  # 끊기며 잘린 줄

    return LineReader(shell.cmd(script), line, shell.env)


def ping_reader(host: str, on_ping) -> LineReader:
    """1초마다 핑을 보내 on_ping(ms 또는 손실이면 None)을 부른다."""
    def line(text: str) -> None:
        found = re.search(r'time=([\d.]+) ms', text)
        if found:
            on_ping(float(found[1]))
        elif 'no answer' in text or 'Unreachable' in text:
            on_ping(None)

    return LineReader(['ping', '-n', '-O', '-i', '1', host], line,
                      {**os.environ, 'LC_ALL': 'C'})


def registry_without_arms(path: str) -> str:
    """팔을 뺀 등록부 사본을 만든다(권한 600, 쓴 뒤 지울 것).

    팔이 없으면 robot_remote 가 세 대 모두 서빙 팔 대역으로 띄운다.

    Args:
        path: 원본 등록부. 바꾸지 않는다.

    Returns:
        사본 경로.
    """
    data = yaml.safe_load(pathlib.Path(path).expanduser().read_text())
    data['arms'] = {}
    fd, copy = tempfile.mkstemp(prefix='fleet_run_', suffix='.yaml',
                                dir=os.environ.get('XDG_RUNTIME_DIR'))
    with os.fdopen(fd, 'w') as stream:  # mkstemp 의 권한은 600
        yaml.safe_dump(data, stream, allow_unicode=True)
    return copy


def wait_until(cond, timeout: float, step: float = 0.2) -> bool:
    """cond() 가 참이 될 때까지 기다린다. 시간이 지나면 False."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return bool(cond())
