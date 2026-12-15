#!/usr/bin/env python3
"""젯코봇 도구 — 브라우저 화면 + 이 PC 에서 RViz·실제 로봇 재생

  ./젯코봇도구.sh  (또는 python3 player/server.py)  → http://127.0.0.1:8765

- 동작 목록: motions/*.json (tools/motion_lib.py 형식)
- RViz: tools/play_rviz.py 를 띄움 (ROS2 Jazzy)
- 실제 로봇: SSH 로 로봇에 robot_link/agent.py 를 보내 실행 (로봇에 설치할 것 없음)
  접속은 robot_link/launch/rssh.sh — 팀 로봇(robot_link/team/robots.json)이면 팀 공용 키 + IP 자동 찾기
"""
import base64
import glob
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import motion_lib as ml  # noqa: E402

LINK = os.path.join(ROOT, "robot_link")
TEAM = os.path.join(LINK, "team")
RSSH = os.path.join(LINK, "launch", "rssh.sh")
ROS_LINK = os.path.join(HERE, "ros_link.json")                   # 연결 방식 SSH / ROS (2026-12-10)


def ros_conf():
    """ROS 연결 설정. 없거나 깨졌으면 꺼짐."""
    try:
        c = json.load(open(ROS_LINK, encoding="utf-8"))
    except Exception:
        c = {}
    c.setdefault("enabled", False)
    c.setdefault("domain_id", 42)
    c.setdefault("arms", {})
    c.setdefault("setup", ["/opt/ros/jazzy/setup.bash"])
    c.setdefault("env", {})
    return c


def ros_arm(host):
    """이 로봇을 ROS 로 연결하면 그 ROS 팔 이름, 아니면 None."""
    c = ros_conf()
    return c["arms"].get(host) if c["enabled"] else None


CELL_MOTIONS = "~/frybot_ws/install/frybot_arm/share/frybot_arm/config/cell_motions.yaml"


def ros_env():
    """ROS 명령 앞에 붙일 'source …; export …'."""
    c = ros_conf()
    src = "; ".join(f"source {shlex.quote(os.path.expanduser(f))}" for f in c["setup"])
    env = " ".join(f"{k}={shlex.quote(str(v))}" for k, v in {"ROS_DOMAIN_ID": c["domain_id"], **c["env"]}.items())
    return f"{src}; export {env}"


def _steps_key(m):
    """두 동작 파일이 같은 자세들인지 비교할 값 (자세 이름 빼고 각도·그리퍼만)."""
    out = []
    for x in m.get("pose_steps") or []:
        if isinstance(x, dict):
            out.append((tuple(round(float(v), 3) for v in x.get("angles") or []), x.get("gripper"), x.get("robot")))
    return out


def ros_jobs():
    """Master 가 아는 작업 목록 (cell_motions.yaml). 도구 동작과 내용이 같은지도 (2026-12-10)."""
    import yaml
    path = os.path.realpath(os.path.expanduser(ros_conf().get("cell_motions", CELL_MOTIONS)))
    try:
        data = yaml.safe_load(open(path, encoding="utf-8")) or {}
    except Exception as e:
        return {"error": f"Master 작업 목록을 못 읽었어요: {path} ({e})", "jobs": []}
    tool = {}
    for f in ml._files():
        try:
            tool[json.load(open(f, encoding="utf-8")).get("name")] = f
        except Exception:
            pass
    out, cache = [], {}
    for job, spec in (data.get("jobs") or {}).items():
        spec = spec or {}
        f = os.path.join(os.path.dirname(path), spec.get("file", ""))
        if f not in cache:
            try:
                rm = json.load(open(f, encoding="utf-8"))
                tf = tool.get(rm.get("name"))
                same = None if not tf else _steps_key(rm) == _steps_key(json.load(open(tf, encoding="utf-8")))
                cache[f] = (rm.get("name", ""), os.path.basename(tf) if tf else "", same)
            except Exception:
                cache[f] = ("", "", None)
        name, tfile, same = cache[f]
        g = spec.get("group")
        out.append({"job": job, "name": name, "file": tfile, "group": g if isinstance(g, list) else ([g] if g else []),
                    "arms": spec.get("arms") or {}, "same": same, "ros_file": spec.get("file", "")})
    return {"jobs": out, "path": path}


def ros_strip(m):
    """[2026-12-14] Master 동작 파일용: 0.05초 점(points)·시간 그리퍼 목록을 빼고 자세 목록(pose_steps)만 남김.
    로봇은 pose_steps 만 씀. 점이 있으면 팀원이 좌표가 1000개 넘는다고 헷갈려서 뺌 (도구 쪽 원본은 그대로)."""
    m = json.loads(json.dumps(m))
    m["format"] = "jetcobot_tool pose_steps (+ meta)"
    for k in ("points", "gripper", "joint_names"):
        m.pop(k, None)
    if isinstance(m.get("partner"), dict):
        for k in ("points", "gripper"):
            m["partner"].pop(k, None)
    m["points_removed"] = "[수정 2026-12-14] 0.05초 간격 점(points)·시간 그리퍼 목록은 뺌. 로봇은 pose_steps 만 씀. 원본(점 포함)은 젯코봇 도구 motions 폴더에 있음"
    return json.dumps(m, ensure_ascii=False, indent=1).encode("utf-8")


def ros_push(job, who=""):
    """도구 동작 → Master 동작 파일 (config/motions/…) 덮어쓰기 (2026-12-10). 옛 파일은 backup/ros_motions 에."""
    rj = ros_jobs()
    x = next((j for j in rj.get("jobs", []) if j["job"] == job), None)
    if not x:
        raise RuntimeError(f"Master 작업 목록에 {job} 이 없어요")
    if not x["file"]:
        raise RuntimeError(f"도구에 「{x['name']}」 애니메이션이 없어요")
    src = os.path.join(os.path.dirname(ml._files()[0]), x["file"])
    dst = os.path.join(os.path.dirname(rj["path"]), x["ros_file"])
    if not os.path.isfile(src) or not os.path.isfile(dst):
        raise RuntimeError(f"파일을 못 찾았어요: {src} → {dst}")
    m = json.load(open(src, encoding="utf-8"))
    if not _steps_key(m):
        raise RuntimeError(f"「{x['name']}」에 자세 단계(pose_steps)가 없어 ROS 자세 단위 실행에 못 써요")
    old = open(dst, "rb").read()
    new = ros_strip(m)                              # [2026-12-14] 점(points)은 빼고 자세 목록만
    if old == new:
        return {"same": True, "dst": dst, "jobs": [j["job"] for j in rj["jobs"] if j["ros_file"] == x["ros_file"]]}
    bdir = os.path.join(ROOT, "backup", "ros_motions")
    os.makedirs(bdir, exist_ok=True)
    bk = os.path.join(bdir, f"{os.path.splitext(os.path.basename(dst))[0]}_{time.strftime('%Y%m%d_%H%M%S')}.json")
    open(bk, "wb").write(old)
    tmp = dst + ".tmp"
    open(tmp, "wb").write(new)
    os.replace(tmp, dst)
    jobs = [j["job"] for j in rj["jobs"] if j["ros_file"] == x["ros_file"]]
    log(f"{who}ROS 에 반영: 「{x['name']}」 → {dst} (작업 {', '.join(jobs)}). 옛 파일 {bk}. Master 를 다시 켜야 적용돼요", "ok")
    return {"same": False, "dst": dst, "backup": bk, "jobs": jobs}


TEST_WS = "frybot_test_ws"                  # Pi 의 시험 폴더 (팀 공용 ~/frybot_robot_ws 는 건드리지 않음)
TEST_PKGS = ("frybot_interfaces", "frybot_arm")


class TestDeploy:
    """노트북 팀 저장소의 frybot 코드 → Pi 시험 폴더(~/frybot_test_ws) 복사·빌드 (2026-12-10)."""

    def __init__(self):
        self.st = {}                               # host → {running, step, result, t0}
        self.lock = threading.Lock()

    def state(self):
        now = time.time()
        return {h: dict(v, sec=round(now - v["t0"]) if v.get("running") else v.get("sec", 0)) for h, v in self.st.items()}

    def running(self):
        return any(v.get("running") for v in self.st.values())

    def start(self, hosts, who=""):
        repo = os.path.expanduser(ros_conf().get("repo", "~/addinedu/roscamp-repo-1"))
        src = os.path.join(repo, "frybot")
        if not all(os.path.isdir(os.path.join(src, p)) for p in TEST_PKGS):
            raise RuntimeError(f"팀 저장소를 못 찾았어요: {src} (ros_link.json 의 repo)")
        with self.lock:
            busy = [h for h in hosts if self.st.get(h, {}).get("running")]
            if busy:
                raise RuntimeError(f"{', '.join(busy)} 는 이미 배포 중이에요")
            for h in hosts:
                self.st[h] = {"running": True, "step": "준비", "result": "", "t0": time.time()}
        try:
            ver = subprocess.run(["git", "-C", repo, "log", "-1", "--format=%h %s"], capture_output=True, text=True).stdout.strip()
            dirty = subprocess.run(["git", "-C", repo, "status", "--porcelain", "--", "frybot/frybot_interfaces", "frybot/frybot_arm"],
                                   capture_output=True, text=True).stdout.strip()
            br = subprocess.run(["git", "-C", repo, "branch", "--show-current"], capture_output=True, text=True).stdout.strip()
        except Exception:
            ver, dirty, br = "?", "", "?"
        note = f"{br} {ver}" + (" + 커밋 안 한 변경" if dirty else "")
        log(f"{who}시험 폴더 배포 시작 → {', '.join(hosts)} : ~/{TEST_WS} ← {src} ({note})", "send")
        for h in hosts:
            threading.Thread(target=self._one, args=(h, src, note), daemon=True).start()
        return note

    def _ssh(self, h, cmd, timeout):
        return subprocess.run(["bash", RSSH, h, cmd], capture_output=True, text=True, timeout=timeout)

    def _one(self, h, src, note):
        st = self.st[h]
        ok, why = False, ""
        try:
            st["step"] = "구동부 확인"
            r = self._ssh(h, "pgrep -af 'frybot_arm[./][c]ook_arm_driver' | grep -v pgrep; mkdir -p ~/%s/src/frybot" % TEST_WS, 30)
            if r.returncode not in (0, 1):
                raise RuntimeError("접속 실패: " + (r.stderr.strip().splitlines() or ["?"])[-1])
            if r.stdout.strip():
                raise RuntimeError("ROS 구동부가 켜져 있어요. 그 창에서 Ctrl+C 로 끈 뒤 다시 누르세요")
            st["step"] = "복사"
            r = subprocess.run(["rsync", "-az", "--delete", "--exclude", "__pycache__", "-e", f"bash {RSSH}"]
                               + [os.path.join(src, p) for p in TEST_PKGS] + [f"{h}:{TEST_WS}/src/frybot/"],
                               capture_output=True, text=True, timeout=180)
            if r.returncode != 0:
                raise RuntimeError("복사 실패: " + (r.stderr.strip().splitlines() or ["?"])[-1])
            st["step"] = "빌드 (약 1분 반)"
            build = (f"cd ~/{TEST_WS} && source /opt/ros/jazzy/setup.bash && "
                     f"MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1 --packages-select {' '.join(TEST_PKGS)} "
                     f"> build_tool.log 2>&1; e=$?; tail -n 4 build_tool.log; "
                     f"[ $e = 0 ] && printf '%s\n' {shlex.quote(note + ' · ' + time.strftime('%Y-%m-%d %H:%M'))} > DEPLOYED.txt; exit $e")
            r = self._ssh(h, "bash -c " + shlex.quote(build), 900)
            for ln in r.stdout.strip().splitlines():
                log(f"[{h}] {ln}", "out")
            if r.returncode != 0:
                raise RuntimeError(f"빌드 실패 (Pi 의 ~/{TEST_WS}/build_tool.log 확인)")
            ok = True
        except subprocess.TimeoutExpired:
            why = "시간 초과"
        except Exception as e:      # noqa: BLE001
            why = str(e)
        st["sec"] = round(time.time() - st["t0"])
        st.update(running=False, step="", result="성공" if ok else f"실패: {why}")
        log(f"[{h}] 시험 폴더 배포 {'성공' if ok else '실패: ' + why} ({st['sec']}초)", "ok" if ok else "err")


TESTDEP = TestDeploy()


class RosJob:
    """Master 에 작업 하나 보내기 = 터미널의 ros2 action send_goal 과 똑같은 명령 (2026-12-10)."""

    def __init__(self):
        self.proc, self.job, self.result, self.t0, self.phase = None, "", "", 0.0, ""
        self.canceled = False

    def running(self):
        return bool(self.proc and self.proc.poll() is None)

    def state(self):
        return {"job": self.job, "running": self.running(), "result": self.result, "phase": self.phase,
                "sec": round(time.time() - self.t0, 1) if self.t0 else 0}

    def command(self, job):
        goal = "{task_id: tool_%s, arm_id: cook_cell, job: %s, duration: 0.0, params_json: '{}'}" % (time.strftime("%H%M%S"), job)
        return ("ros2 action send_goal --feedback /frybot_arm/arm_job frybot_interfaces/action/ArmJob " + shlex.quote(goal))

    def run(self, job, who=""):
        if self.running():
            return f"이미 ROS 작업 {self.job} 이 실행 중이에요."
        cmd = self.command(job)
        self.job, self.result, self.t0, self.phase, self.canceled = job, "", time.time(), "", False
        log(f"{who}ROS 실행 → Master: {cmd}", "send")
        self.proc = subprocess.Popen(["bash", "-c", f"{ros_env()}; exec {cmd}"], stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        return None

    def cancel(self, who=""):
        if not self.running():
            return
        log(f"{who}ROS 작업 {self.job} 취소 (Ctrl+C 와 같음)", "send")
        self.canceled = True
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
        except Exception:
            pass

    def _read(self, p):
        fb = False
        for line in p.stdout:
            ln = line.rstrip()
            if not ln or "ROS_LOCALHOST_ONLY" in ln or "localhost_only" in ln or "Executor is already spinning" in ln:
                continue
            if ln.startswith("Feedback:"):
                fb = True
                continue
            if fb and ln.strip().startswith("phase:"):
                self.phase = ln.split(":", 1)[1].strip().strip("'\"")
                continue
            if fb and ln.strip().startswith("progress:"):
                fb = False
                continue
            if ln.startswith("Waiting for an action server") or ln.startswith("Sending goal") or ln.startswith("Goal accepted"):
                log(f"[ROS] {ln}", "info")
            elif ln.strip().startswith(("success:", "reason:")) or ln.startswith(("Result:", "Goal finished", "Goal was rejected", "Canceling", "Goal canceled")):
                log(f"[ROS] {ln.strip()}", "ok" if "SUCCEEDED" in ln or "success: true" in ln else "info")
                if ln.strip().startswith("reason:"):
                    self.result = ln.split(":", 1)[1].strip().strip("'\"")
                if "rejected" in ln:
                    self.result = "거절됨"
            elif not ln.startswith("  ") and not ln.startswith("Goal ID"):
                log(f"[ROS] {ln}", "out")
        code = p.wait()
        if not self.result:
            self.result = "취소됨" if self.canceled or code in (-2, 130) else f"끝남 (코드 {code})"
        sec = time.time() - self.t0
        log(f"ROS 작업 {self.job}: {self.result} ({sec:.0f}초)", "ok" if self.result == "OK" else "err")


ROSJOB = RosJob()


def ros_cmd(arm):
    """ROS 연결 프로그램(robot_link/ros_agent.py)을 띄우는 bash 명령."""
    return f"{ros_env()}; exec python3 -u {shlex.quote(os.path.join(LINK, 'ros_agent.py'))} --arm {shlex.quote(arm)}"
PORT = int(os.environ.get("PLAYER_PORT", "8765"))
CODE_FILE = os.path.join(HERE, "access_code.txt")     # 팀 접속 코드 (저장소에 안 올림). 지우면 새로 만듦
LOCAL = ("127.0.0.1", "::1", "::ffff:127.0.0.1")


def access_code():
    if not os.path.exists(CODE_FILE):
        import random
        code = "wok" + "".join(random.choice("23456789") for _ in range(4))
        with open(CODE_FILE, "w") as f:
            f.write(code + "\n")
    return open(CODE_FILE).read().strip()


def lan_urls():
    out = subprocess.run(["ip", "-4", "-o", "addr"], capture_output=True, text=True).stdout
    urls = []
    for line in out.splitlines():
        p = line.split()
        if p[1] != "lo" and not p[1].startswith("docker"):
            urls.append({"dev": p[1], "url": f"http://{p[3].split('/')[0]}:{PORT}/"})
    return urls


LOGIN_HTML = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>젯코봇 도구</title><style>body{font:15px system-ui,sans-serif;display:grid;place-items:center;height:90vh;margin:0}
form{display:flex;gap:8px;flex-direction:column;width:260px}input,button{font:inherit;padding:8px;border-radius:7px;border:1px solid #bbb}
button{background:#2f6fed;color:#fff;border:0}p{color:#c00;margin:0}</style></head><body><form action="/login">
<b>젯코봇 도구</b><span>팀 접속 코드</span><input name="code" autofocus>%s<button>들어가기</button></form></body></html>"""
REMOTE_PY = ('P=~/venv/mycobot/bin/python; [ -x "$P" ] || P=~/venv/jetcobot/bin/python; '
             '[ -x "$P" ] || P=python3; "$P"')

LOG = []                 # [(번호, 종류, 글)]
LOG_LOCK = threading.Lock()


def log(text, kind="info"):
    with LOG_LOCK:
        LOG.append((len(LOG), kind, text.rstrip("\n")))
        if len(LOG) > 600:
            del LOG[:-500]


def find_team_key():
    """팀 공용 키가 없으면 jetcobot-team.key 를 찾아 꺼냄 (다운로드·바탕화면·이 폴더)"""
    if os.path.exists(os.path.join(TEAM, "id_team")):
        return True
    home = os.path.expanduser("~")
    for d in [ROOT, os.path.dirname(ROOT)] + [os.path.join(home, x) for x in
                                              ("Downloads", "다운로드", "Desktop", "바탕화면", "")]:
        k = os.path.join(d, "jetcobot-team.key")
        if os.path.isfile(k):
            txt = open(k).read()
            i = txt.find("-----BEGIN OPENSSH PRIVATE KEY-----")
            j = txt.find("-----END OPENSSH PRIVATE KEY-----", i)
            if i >= 0 and j > 0:
                p = os.path.join(TEAM, "id_team")
                with open(p, "w") as f:
                    f.write(txt[i:j + len("-----END OPENSSH PRIVATE KEY-----")] + "\n")
                os.chmod(p, 0o600)
                log(f"팀 공용 키를 찾았습니다: {k}")
                return True
    return False


# ───────────────────────── 실제 로봇 (SSH agent) ─────────────────────────
class Robot:
    def __init__(self, host=""):
        self.proc, self.host, self.ready, self.connected = None, host, False, False
        self.busy, self.angles, self.rec_name, self.rec_meta = "", None, None, {}
        self.coords, self.state_t, self.grip = None, 0.0, None
        self.play_rate = 1.0
        self.play_result = ""                  # 마지막 재생 결과 (재생 완료 / 정지됨 / 재생 실패)
        self.term = 0                          # 터미널에서 보낸 팔 명령(exec) 중 아직 안 끝난 수 → 그 출력은 터미널 창으로
        self.want = False                      # 사용자가 연결을 원함 (끊기 누르기 전까지) → 끊기면 자동 재연결
        self.retries = 0
        self.armed = self.failed = False       # 협동 재생: 시작 자세 도착 / 마지막 일 실패
        self.lock = threading.Lock()

    def log(self, text, kind="info"):
        log(f"[{self.host}] {text}", kind)

    def linked(self):
        return bool(self.proc and self.proc.poll() is None)

    def state(self):
        return {"host": self.host, "link": self.linked(), "connected": self.connected, "busy": self.busy,
                "angles": self.angles, "recording": self.rec_name is not None, "coords": self.coords,
                "state_t": self.state_t, "grip": self.grip, "play_result": self.play_result, "front": front_pose(self.host) if self.host else None}

    def start(self, host):
        if self.linked():
            return f"{self.host} 는 이미 연결되어 있습니다."
        self.want = True
        arm = ros_arm(host)
        if arm:                                    # ROS 방식 (2026-12-10): 이 노트북에서 ros_agent.py → Pi 의 ROS 구동부
            self.host, self.ready, self.connected, self.busy = host, False, False, "접속 중"
            if not self.retries:
                self.log(f"ROS 로 접속 중… (/{arm}, 도메인 {ros_conf()['domain_id']})", "send")
            self.proc = subprocess.Popen(["bash", "-c", ros_cmd(arm)], stdin=subprocess.PIPE,
                                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
            threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
            threading.Thread(target=self._err, args=(self.proc,), daemon=True).start()
            return None
        find_team_key()
        b64 = base64.b64encode(open(os.path.join(LINK, "agent.py"), "rb").read()).decode()
        remote = f"{REMOTE_PY} -u -c \"import base64;exec(base64.b64decode('{b64}').decode('utf-8'))\""
        self.host, self.ready, self.connected, self.busy = host, False, False, "접속 중"
        if not self.retries:
            self.log("SSH 접속 중…", "send")
        self.proc = subprocess.Popen(["bash", RSSH, host, remote], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        threading.Thread(target=self._err, args=(self.proc,), daemon=True).start()
        return None

    def send(self, **c):
        if not (self.proc and self.proc.poll() is None):
            raise RuntimeError(f"{self.host} 가 연결되어 있지 않습니다.")
        with self.lock:
            self.proc.stdin.write(json.dumps(c, ensure_ascii=False) + "\n")
            self.proc.stdin.flush()

    def stop_link(self):
        self.want = False                      # 사용자가 끊음 → 자동 재연결 안 함
        if self.busy == "재연결 기다림":
            self.busy = ""
            self.log("자동 재연결 그만둠", "info")
        if self.proc and self.proc.poll() is None:
            try:
                self.send(cmd="stop")
                self.proc.stdin.close()
            except Exception:
                pass
            threading.Timer(1.5, lambda p=self.proc: p.poll() is None and p.kill()).start()

    def _err(self, p):
        for line in p.stderr:
            if line.strip():
                if self.retries and ("connect to host" in line or "timed out" in line or "No route" in line):
                    continue                          # 자동 재연결 중 같은 오류 반복은 안 찍음
                if "ROS_LOCALHOST_ONLY is deprecated" in line or "'localhost_only' is enabled" in line:
                    continue                          # ROS 연결 프로그램의 ROS 설정 경고 (2026-12-10)
                if line.startswith("["):              # rssh.sh 의 '[로봇] 찾는 중…' 안내는 오류 아님 (이미 로봇 이름 붙음)
                    log(line, "info")
                else:
                    self.log(line, "err")

    def _read(self, p):
        buf = {"out": "", "err": ""}
        for line in p.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                self.log(line, "out")
                continue
            t = m.get("type")
            if t == "ready":
                self.ready = True
                self.log("ROS 연결 프로그램 시작 → ROS 구동부 찾기" if ros_arm(self.host) else "로봇 쪽 프로그램 시작 → 로봇 연결", "ok")
                self.send(cmd="connect")
            elif t in ("out", "err"):                 # print() 가 조각으로 오므로 줄 단위로 모아서
                buf[t] += m["text"]
                *lines, buf[t] = buf[t].split("\n")
                for ln in lines:
                    if not ln.strip():
                        continue
                    self.log(ln, ("term_" + t) if self.term and not self.busy else t)
                    if ln.startswith("▶ 1회차 재생") and self.busy == "재생 중":   # 한 대 재생 출발 (협동 재생은 go 보낼 때)
                        sync_start([self.host], self.play_rate)
                    mg = re.match(r"\s*그리퍼 (\d+) \((?:닫기|열기)\) @", ln)   # 재생 중 그리퍼 명령 → 지금 그리퍼 상태 (2026-12-04)
                    if mg:
                        self.grip = int(mg.group(1))
                    if ln.startswith("그리퍼 값:"):
                        try:
                            self.grip = int(ln.split(":")[1].strip())
                        except ValueError:
                            pass
            elif t == "play_phase":
                if self.busy != "협동 재생":
                    self.busy = "재생 중" if m.get("phase") == "playing" else "시작 자세로 이동 중"
            elif t == "armed":
                self.armed = True
                self.log("시작 자세 도착 (협동 재생 대기)", "info")
            elif t == "state":
                self.angles, self.coords, self.state_t = m.get("angles"), m.get("coords"), time.time()
            elif t == "done":
                self.failed = not m["ok"]
                if m["cmd"] == "play_traj":
                    self.play_result = "재생 완료" if m["ok"] else "정지됨" if (m.get("error") or "").strip() == "재생을 정지했습니다." else "재생 실패"
                if m["cmd"] == "exec" and self.term:
                    self.term -= 1
                    if not m["ok"] and m.get("error"):
                        self.log(m["error"].strip().splitlines()[-1], "term_err")
                        m = dict(m, error=None)
                if m["cmd"] == "connect":
                    self.connected = bool(m["ok"])
                    if m["ok"] and self.retries:
                        self.log(f"자동 재연결 성공 ({self.retries}번째 시도)", "ok")
                        self.retries = 0
                    self.log("● 로봇 연결됨" if m["ok"] else "로봇 연결 실패", "ok" if m["ok"] else "err")
                if not m["ok"] and m.get("error"):
                    self.log(m["error"], "err")
                self.busy = ""
            elif t == "traj":                       # 손으로 따기 결과
                pts = m.get("points", [])
                grips = m.get("gripper") or []           # 녹화 중 누른 그리퍼 [[시각 s, 값], ...]
                if len(pts) >= 2 and self.rec_name:
                    try:
                        ml.save(self.rec_name, pts, robot=self.rec_meta.get("robot", self.host),
                                made_by="손으로 따기 (젯코봇 도구)", status="시험",
                                author=self.rec_meta.get("author", ""), notes=self.rec_meta.get("notes", ""),
                                play_hint={"speed": 50, "lead": 0.12, "hz": 30},
                                extra={"gripper": grips} if grips else None)
                        self.log(f"저장했습니다: {self.rec_name} ({len(pts)}점" + (f", 그리퍼 {len(grips)}번" if grips else "") + ")", "ok")
                    except Exception as e:
                        self.log(f"저장 실패: {e}", "err")
                else:
                    self.log("녹화된 점이 너무 적어 저장하지 않았습니다.", "err")
                self.rec_name = None
        code = p.wait()
        if p is self.proc:
            was = self.connected
            self.ready = self.connected = False
            self.busy = ""
            if self.want:                          # 전원·Wi-Fi 가 끊긴 것 → 5초마다 다시 접속 (끊기 버튼 누르면 그만)
                self.retries = 0 if was else self.retries + 1
                if self.retries <= 1:
                    self.log(f"SSH 연결 {'끊김' if was else '실패'} (코드 {code}) — 로봇이 켜지면 자동으로 연결합니다 (그만두려면 '끊기')", "err")
                elif self.retries % 6 == 0:
                    self.log(f"자동 재연결 기다리는 중… ({self.retries}번 시도)", "info")
                self.busy = "재연결 기다림"
                threading.Timer(5.0, self._retry).start()
            else:
                self.log(f"SSH 연결 끝 (코드 {code})" + (" — 로봇 전원·Wi-Fi·키 파일을 확인하세요" if code == 255 else ""),
                    "info" if code == 0 else "err")

    def _retry(self):
        if self.want and not self.linked():
            self.busy = ""
            self.start(self.host)


class Cam:
    """로봇 USB 카메라 실시간 영상 (2026-12-15). 보는 사람이 있을 때만 로봇에서 ffmpeg 를 켜고, 모두 닫으면 10초 뒤 끔.
       USB 가 빠지거나 ssh 가 끊겨 3초 동안 화면이 안 오면 다시 접속, 로봇 쪽은 카메라가 다시 꽂힐 때까지 기다림
       (/dev/v4l/by-id 로 찾아서 video 번호가 바뀌어도 됨)."""
    REMOTE = ('for i in 1 2 3 4 5 6; do D=$(ls /dev/v4l/by-id/*video-index0 2>/dev/null | head -1); [ -n "$D" ] && break; sleep 1; done; '
              '[ -z "$D" ] && exit 3; '      # 카메라 없음 → 끝내고 노트북 쪽에서 다시 시도 (로봇에 기다리는 프로그램이 쌓이지 않게)
              'exec ffmpeg -loglevel error -f v4l2 -video_size 640x480 -framerate 15 -i "$D" -c:v mjpeg -q:v 6 -f mjpeg -')
    ALL = {}
    LOCK = threading.Lock()

    @classmethod
    def get(cls, host):
        with cls.LOCK:
            c = cls.ALL.get(host)
            if c is None:
                c = cls.ALL[host] = Cam(host)
            return c

    def __init__(self, host):
        self.host, self.frame, self.t, self.seq = host, None, 0.0, 0
        self.viewers, self.last_view, self.state = 0, time.time(), "접속 중"
        self.cond = threading.Condition()
        self.running = False

    def open(self):
        with self.cond:
            self.viewers += 1
            self.last_view = time.time()
            if not self.running:
                self.running = True
                threading.Thread(target=self._loop, daemon=True).start()

    def close(self):
        with self.cond:
            self.viewers -= 1
            self.last_view = time.time()

    def _idle(self):
        return self.viewers <= 0 and time.time() - self.last_view > 10

    def _read(self, p):
        buf = b""
        while True:
            chunk = p.stdout.read1(65536)
            if not chunk:
                return
            buf += chunk
            while True:
                s = buf.find(b"\xff\xd8")
                e = buf.find(b"\xff\xd9", s + 2) if s >= 0 else -1
                if s < 0 or e < 0:
                    buf = buf[s:] if s >= 0 else b""
                    break
                with self.cond:
                    self.frame, self.t, self.state = buf[s:e + 2], time.time(), "ok"
                    self.seq += 1
                    self.cond.notify_all()
                buf = buf[e + 2:]

    def _loop(self):
        tries = 0
        while not self._idle():
            tries += 1
            p = subprocess.Popen(["bash", RSSH, self.host, self.REMOTE], stdin=subprocess.DEVNULL,
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            threading.Thread(target=self._read, args=(p,), daemon=True).start()
            start = time.time()
            while True:
                time.sleep(0.5)
                fresh = time.time() - self.t < 3
                if self._idle() or p.poll() is not None or (not fresh and time.time() - start > 10):
                    break
                if not fresh and not self.state.startswith("카메라가"):
                    self.state = f"다시 연결하는 중 ({tries})" if tries > 1 else "접속 중"
            p.kill()
            nocam = p.wait() == 3
            if not self._idle():
                self.state = "카메라가 안 꽂혀 있어요 · 꽂히면 바로 나와요" if nocam else f"다시 연결하는 중 ({tries})"
                if tries == 1:
                    log(f"{shortname(self.host)} 카메라가 안 꽂혀 있어요 (꽂히면 바로 나와요)" if nocam
                        else f"{shortname(self.host)} 카메라 끊김 → 다시 연결 시도")
                time.sleep(1)
        with self.cond:
            self.running = False
            self.frame, self.state = None, "꺼짐"


ROBOTS = {}                # 별칭 → Robot (여러 대 동시에 연결)
SYNC = {"id": 0, "t": 0.0, "rate": 1.0, "hosts": []}   # 실제 로봇 재생이 출발한 순간 → 웹 3D 미리보기가 같이 재생


def sync_start(hosts, rate):
    SYNC.update(id=SYNC["id"] + 1, t=time.time(), rate=rate, hosts=list(hosts))


def sync_state():
    if not SYNC["id"]:
        return None
    live = any(h in ROBOTS and ROBOTS[h].busy for h in SYNC["hosts"])
    return {"id": SYNC["id"], "age": round(time.time() - SYNC["t"], 3), "rate": SYNC["rate"], "live": live}
ROBOTS_LOCK = threading.Lock()
DEFAULT_HOST = "jetcobot_aab4"


def robot(host=""):
    """요청이 가리키는 로봇. host 가 없으면 연결된 첫 로봇 (없으면 기본 로봇)"""
    host = (host or "").strip()
    with ROBOTS_LOCK:
        if not host:
            host = next((h for h, r in ROBOTS.items() if r.linked()), DEFAULT_HOST)
        if host not in ROBOTS:
            ROBOTS[host] = Robot(host)
        return ROBOTS[host]


def fleet():
    with ROBOTS_LOCK:
        return [{"host": h, "link": r.linked(), "connected": r.connected, "busy": r.busy, "play_result": r.play_result,
                 "angles": r.angles, "state_t": r.state_t, "grip": r.grip} for h, r in ROBOTS.items()]


# ───────────────────────── RViz ─────────────────────────
class Rviz:
    def __init__(self):
        self.proc = None

    def play(self, files, rate, loop, scene="", mount=""):
        self.stop()
        paths = " ".join("'" + f.replace("'", "'\\''") + "'" for f in files)
        cmd = (f"source /opt/ros/jazzy/setup.bash && exec python3 -u '{os.path.join(ROOT, 'tools', 'play_rviz.py')}' "
               f"{paths} --rate {rate}" + (" --loop" if loop else "") + (f" --scene '{scene}'" if scene else "") + (f" --mount '{mount}'" if mount else ""))
        self.proc = subprocess.Popen(["bash", "-c", cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, start_new_session=True)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()

    def _read(self, p):
        for line in p.stdout:
            if line.startswith("▶") or line.startswith("■") or "rror" in line:
                log("[RViz] " + line, "out")
        p.wait()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self):
        if self.running():
            try:
                os.killpg(self.proc.pid, 15)
            except Exception:
                pass


RVIZ = Rviz()


# ───────────────────────── HTTP ─────────────────────────
def _partner(m, step):
    """협동 동작: 같은 시간에 움직이는 다른 로봇 자리의 궤적 (미리보기 전용, 실제 로봇은 안 움직임)"""
    pa = m.get("partner")
    if not isinstance(pa, dict) or pa.get("mount") not in ("robot1", "robot2"):
        return None
    pts = []
    for p in pa.get("points", []):
        t = p["time_from_start"]
        sec = t["sec"] + t["nanosec"] * 1e-9 if isinstance(t, dict) else float(t)
        pts.append([round(sec, 4)] + [round(math.degrees(r), 2) for r in p["positions"]])
    return {"mount": pa["mount"], "points": pts[::step] + ([pts[-1]] if pts and (len(pts) - 1) % step else []),
            "gripper": pa.get("gripper") or []} if pts else None


def motions():
    out = []
    for i, p in enumerate(ml._files(), 1):
        m, pts = ml.load(p)
        step = max(1, len(pts) // 300)
        out.append({"no": i, "file": os.path.basename(p), "name": m["name"], "status": m.get("status", ""),
                    "robot": m.get("robot", ""), "made_by": m.get("made_by", ""), "author": m.get("author", ""),
                    "created": m.get("created", ""), "notes": m.get("notes", ""), "hint": m.get("play_hint", {}),
                    "dur": pts[-1][0], "n": len(pts), "scene": m.get("scene", ""), "mount": m.get("mount", ""), "points": pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else []),
                    "partner": _partner(m, step), "gripper": m.get("gripper") or [],
                    "steps": len([x for x in (m.get("pose_steps") or []) if isinstance(x, dict) and ("angles" in x or "gripper" in x)]),
                    "objects": {k: v[::step] + ([v[-1]] if (len(v) - 1) % step else []) for k, v in m.get("objects", {}).items()
                                if isinstance(v, list) and v}})
    return out


def scenes():
    """scenes/<이름>/scene.json 목록 + 내용 해시 (팀원 RViz 재생기가 바뀐 장면만 새로 받게)"""
    import hashlib
    out = []
    for d in sorted(glob.glob(os.path.join(ROOT, "scenes", "*", "scene.json"))):
        sd = os.path.dirname(d)
        h = hashlib.md5()
        for root, _, fs in os.walk(sd):
            for f in sorted(fs):
                st = os.stat(os.path.join(root, f))
                h.update(f"{f}{st.st_size}{int(st.st_mtime)}".encode())
        info = json.load(open(d, encoding="utf-8"))
        out.append({"name": os.path.basename(sd), "label": info.get("label", ""), "hash": h.hexdigest()})
    return out


ANGLE_MIN = [-168, -135, -150, -145, -165, -180]
ANGLE_MAX = [168, 135, 150, 145, 165, 180]
COORD_MIN = [-350, -350, -100, -180, -180, -180]
COORD_MAX = [350, 350, 550, 180, 180, 180]
FRONT_FILE = os.path.join(LINK, "team", "front_pose.json")    # 로봇별 '정면 대기' 자세 (그리퍼가 정면을 보게 J6 만 돌림)
FRONT_DEFAULT = {"jetcobot_aa1f": [0, 0, 0, 0, 0, 50], "jetcobot_aab4": [0, 0, 0, 0, 0, 45]}
POSES_FILE = os.path.join(ROOT, "poses.json")                 # 팀 공용 '자세 기록' (= 화면의 「새 애니메이션」 목록)
LISTS_DIR = os.path.join(ROOT, "pose_lists")                  # 애니메이션마다 자기 자세 목록 (2026-12-09): pose_lists/<애니메이션 파일>


def _jload(p, default):
    try:
        return json.load(open(p, encoding="utf-8"))
    except Exception:
        return default


def _jsave(p, obj):
    tmp = p + ".tmp"
    json.dump(obj, open(tmp, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    os.replace(tmp, p)


def list_file(name):
    """자세 목록 파일 (2026-12-09). name 이 비면 「새 애니메이션」(poses.json),
    애니메이션 파일 이름이면 그 애니메이션의 목록. 처음 열 때 애니메이션의
    pose_steps 로 만듦 (자세 없이 점만 있는 애니메이션은 빈 목록)."""
    f = os.path.basename(str(name or ""))
    if not f:
        return POSES_FILE
    mf = os.path.join(ml.MOTION_DIR, f)
    if not f.endswith(".json") or not os.path.isfile(mf):
        raise ValueError(f"애니메이션이 없어요: {f}")
    lf = os.path.join(LISTS_DIR, f)
    if not os.path.exists(lf):
        os.makedirs(LISTS_DIR, exist_ok=True)
        m = _jload(mf, {})
        mname = m.get("name", "") or f[:-5]
        out, seen = [], set()
        for x in m.get("pose_steps") or []:
            nm = str(x.get("name", "")) or "자세"
            base, n = nm, 2
            while nm in seen:
                nm, n = f"{base} {n}", n + 1
            seen.add(nm)
            p = {"name": nm, "from_motion": mname}
            for k in ("angles", "gripper", "robot", "group"):
                if k in x:
                    p[k] = x[k]
            out.append(p)
        _jsave(lf, out)
    return lf


def list_stale(f):
    """애니메이션 파일이 다른 목록에서 새로 저장되면 그 애니메이션 목록은 지움 (다시 열 때 새로 만듦)."""
    lf = os.path.join(LISTS_DIR, os.path.basename(f))
    if os.path.exists(lf):
        os.remove(lf)


def list_saved_as(src, dst):
    """목록 src 를 애니메이션 dst 로 저장한 뒤 (2026-12-09).
    같은 애니메이션이면 그대로. 다른 이름으로 저장했으면 dst 목록은 새로 만들고(저장된 자세로),
    src 가 애니메이션 목록이면 그것도 저장된 대로 되돌림 (편집은 새 애니메이션으로 옮겨 간 셈)."""
    src = os.path.basename(str(src or ""))
    if src == dst:
        return
    list_stale(dst)
    if src:
        list_stale(src)


def shortname(h):
    return str(h or "").replace("jetcobot_", "")


TIMELINES_FILE = os.path.join(ROOT, "timelines.json")         # 타임라인 탭 (2026-12-04): 로봇별 시간 막대 위 자세
TL_MOUNT = {"jetcobot_aa85": "robot1", "jetcobot_aa1f": "robot1", "jetcobot_aab4": "robot2"}   # kitchen_table_wok_v3·v4 자리
TL_BOT = {"robot1": "jetcobot_aa85", "robot2": "jetcobot_aab4"}


def keyframes(P, tol=10.0, cap=40):
    """[[t, 6각도], ...] → 자세로 남길 점 [(i, 출발 i)]. 멈춘 곳(머무름) = 자세, 멈춘 곳 사이 이동이 '부드러운 한 번 이동'(코사인)에서
    tol° 넘게 벗어나면 그 사이에 자세를 더함. 출발 i = 그 자세로 움직이기 시작한 점 (2026-12-04)"""
    n = len(P)
    still = [max(abs(P[k + 1][q] - P[k][q]) for q in range(1, 7)) < 0.05 for k in range(n - 1)] + [True]
    keys = [0]
    for k in range(1, n):
        if still[k] and not still[k - 1]:
            keys.append(k)                   # 움직이다 멈춘 곳 (머무름 시작)
        elif not still[k] and still[k - 1] and k != keys[-1]:
            keys.append(k)                   # 머무름 끝 (다시 움직이기 시작) — 같은 자세라 나중에 하나로
    if keys[-1] != n - 1:
        keys.append(n - 1)

    def ease(a, b, k):
        u = (P[k][0] - P[a][0]) / max(P[b][0] - P[a][0], 1e-9)
        f = 0.5 - 0.5 * math.cos(math.pi * u)
        return max(abs(P[k][q] - (P[a][q] + f * (P[b][q] - P[a][q]))) for q in range(1, 7))
    keep, stack = set(keys), [(a, b) for a, b in zip(keys, keys[1:])]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        best, bi = max((ease(a, b, k), k) for k in range(a + 1, b))
        if best > tol:
            keep.add(bi)
            stack += [(a, bi), (bi, b)]
    ks = sorted(keep)
    out = []
    for j, k in enumerate(ks):                   # 같은 자세 (머무름 앞뒤) 는 하나만
        if out and max(abs(P[k][q] - P[out[-1][0]][q]) for q in range(1, 7)) < 0.3:
            continue
        out.append((k, ks[j - 1] if j else 0))
    if len(out) > cap:                           # 너무 많으면 고르게
        out = [out[round(j * (len(out) - 1) / (cap - 1))] for j in range(cap)]
    return out


def _coop_launch(rs, speed, lead, rate, who):
    """두 로봇 같이 출발: 둘 다 시작 자세에 도착(armed)하면 같은 순간에 go. rs=[(로봇, [[t, 6각도]], 그리퍼)]"""
    for r, p, g in rs:
        r.armed, r.failed, r.busy, r.play_result = False, False, "협동 재생", ""
        r.send(cmd="play_traj", points=p, speed=speed, mode="lead", lead=lead,
               hz=30, rate=rate, repeat=1, sync=True, gripper=g)

    def _go(rs=rs, who=who, rate=rate):
        t0 = time.time()
        while time.time() - t0 < 90:
            if all(r.armed for r, *_ in rs):
                for r, *_ in rs:                 # 두 로봇에 연달아 (몇 ms 차이)
                    r.send(cmd="go")
                sync_start([r.host for r, *_ in rs], rate)
                log(f"{who}▶ 협동 재생 출발 ({', '.join(r.host for r, *_ in rs)})", "ok")
                while any(r.busy for r, *_ in rs):       # 재생 중 한쪽이 실패·끊김 → 다른 쪽도 바로 정지
                    if any(r.failed or not r.linked() for r, *_ in rs):
                        for r2, *_ in rs:
                            try:
                                r2.send(cmd="stop")
                            except Exception:
                                pass
                        log("협동 재생: 한 로봇이 멈춰서 다른 로봇도 정지했습니다.", "err")
                        return
                    time.sleep(0.05)
                return
            if any(not r.busy or not r.linked() for r, *_ in rs):     # 한쪽이 실패·정지 → 둘 다 멈춤
                break
            time.sleep(0.02)
        for r, *_ in rs:
            try:
                r.send(cmd="stop")
            except Exception:
                pass
        log("협동 재생 취소: 두 로봇이 함께 준비되지 않았습니다.", "err")
    threading.Thread(target=_go, daemon=True).start()


STEPS = {"stop": False, "on": False}       # 자세 단위 재생 (2026-12-09)
STEP_DWELL, STEP_GRIP = 0.5, 1.0           # 자세 도착 뒤 머무름, 그리퍼 한 번에 걸리는 시간 (애니메이션 저장 때와 같게)


def _steps_plan(m, hostmap):
    """동작 파일의 pose_steps → [(로봇, 단계)]. hostmap = {파일에 적힌 로봇 이름: 실제로 보낼 Robot}"""
    out = []
    for i, st in enumerate(m.get("pose_steps") or [], 1):
        if not isinstance(st, dict) or not ("angles" in st or "gripper" in st):
            continue
        r = hostmap.get(st.get("robot"))
        if r is None:
            raise RuntimeError(f"자세 단계 {i} ({st.get('name', '')}) 의 로봇 {st.get('robot')} 을 고른 로봇에 맞출 수 없습니다.")
        if "angles" in st:
            a = nums(st["angles"], ANGLE_MIN, ANGLE_MAX, "관절 각도")
            ml._check_limits([[0.0] + a])
            item = {"angles": a, "name": st.get("name", "")}
            if st.get("speed"):
                item["speed"] = max(1, min(100, int(st["speed"])))   # 자세 속도 (2026-12-15)
            out.append((r, item))
        else:
            out.append((r, {"gripper": max(0, min(100, int(st["gripper"]))), "name": st.get("name", "")}))
    if not any("angles" in s for _, s in out):
        raise RuntimeError("자세 단계가 없습니다.")
    return out


def _steps_launch(steps, speed, who, title):
    """자세 단위 재생 (2026-12-09): 자세마다 send_angles 1번 → 도착 확인 → 0.5초 머무름 → 다음.
    그리퍼는 set_gripper_value 1번 + 1초. 로봇마다 첫 자세는 속도 20으로 천천히. 정지 버튼이면 바로 그만."""
    if STEPS["on"]:
        raise RuntimeError("자세 단위 재생이 이미 진행 중입니다.")
    bots = list(dict.fromkeys(r for r, _ in steps))
    if any(r.busy for r in bots):
        raise RuntimeError("로봇이 아직 다른 일을 하고 있습니다.")
    STEPS.update(stop=False, on=True)
    for r in bots:
        r.busy, r.play_result, r.failed = "자세 재생 준비", "", False

    def _wait(r, limit):                       # 로봇이 이 명령을 끝낼 때까지 (done → busy 비워짐)
        t0 = time.time()
        while r.busy and time.time() - t0 < limit:
            if STEPS["stop"] or not r.linked():
                return False
            time.sleep(0.05)
        return not r.busy

    def _nap(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            if STEPS["stop"]:
                return False
            time.sleep(0.05)
        return True

    def run():
        err, first, n = "", set(), len(steps)
        log(f"{who}▶ 자세 단위 재생 시작: {title} ({n}단계, 속도 {speed})", "send")
        try:
            for k, (r, st) in enumerate(steps, 1):
                if STEPS["stop"]:
                    err = "정지"
                    break
                if not r.connected:
                    err = f"{r.host} 연결이 끊겼습니다"
                    break
                for o in bots:
                    if o is not r:
                        o.busy = f"자세 재생 {k}/{n} (다른 로봇 차례)"
                r.busy = f"자세 재생 {k}/{n} · {st['name']}"
                if "gripper" in st:
                    t0 = time.time()
                    r.send(cmd="gripper", value=st["gripper"], speed=50)
                    if not _wait(r, 10):
                        err = err or ("정지" if STEPS["stop"] else f"{r.host} 그리퍼 응답 없음")
                        break
                    if not _nap(max(0.0, STEP_GRIP - (time.time() - t0))):
                        err = "정지"
                        break
                    continue
                sp0 = st.get("speed") or speed                    # 자세에 속도가 있으면 그 속도 (2026-12-15)
                sp = sp0 if r in first else min(sp0, 20)
                first.add(r)
                r.send(cmd="angles", values=st["angles"], speed=sp)
                if not _wait(r, 60):
                    err = err or ("정지" if STEPS["stop"] else f"{r.host} 가 60초 안에 도착하지 않았습니다")
                    break
                if r.failed:
                    err = f"{r.host} 이동 실패 ({st['name']})"
                    break
                a = r.angles
                if isinstance(a, list) and len(a) == 6:
                    off = max(abs(x - y) for x, y in zip(a, st["angles"]))
                    if off > 10:                 # 관절 한계 등으로 안 움직였으면 다음으로 넘어가지 않음
                        err = f"{r.host} 가 '{st['name']}' 에 닿지 못했습니다 (최대 {off:.0f}° 차이)"
                        break
                if not _nap(STEP_DWELL):
                    err = "정지"
                    break
        except Exception as e:
            err = str(e)
        finally:
            STEPS["on"] = False
            for r in bots:
                r.busy = ""
                r.play_result = "재생 완료" if not err else "정지됨" if err == "정지" else "재생 실패"
            if err and err != "정지":
                for r in bots:
                    try:
                        r.send(cmd="stop")
                    except Exception:
                        pass
            log(f"자세 단위 재생 {'완료' if not err else '정지' if err == '정지' else '실패: ' + err} ({title})",
                "ok" if not err else "info" if err == "정지" else "err")
    threading.Thread(target=run, daemon=True).start()


def _tl_kend(k):
    s = k.get("seq") or []
    return float(k["t"]) + (float(s[-1][0]) if s else 0.0)


def _tl_klast(k):
    s = k.get("seq") or []
    return s[-1][1] if s else k["angles"]


def _tl_seqat(k, t):
    s, u = k["seq"], t - float(k["t"])
    i = 1
    while i < len(s) - 1 and float(s[i][0]) < u:
        i += 1
    (ta, qa), (tb, qb) = s[i - 1], s[i]
    f = min(1.0, max(0.0, (u - ta) / (tb - ta))) if tb > ta else 1.0
    return [x + (y - x) * f for x, y in zip(qa, qb)]


def _tl_sample(keys, T, dt=0.05):
    """타임라인 한 로봇: keys=[{t: 도착 시각, d: 이동 시간, angles}] → [[t, 6각도], ...] (처음 자세에서 시작, 자세 사이 코사인 이동, 나머지는 머무름)"""
    ks = sorted(keys, key=lambda k: float(k["t"]))
    seg = []                                     # (출발, 도착, 앞 자세, 이 자세, 연속 동작) — 연속 동작 키(seq)는 도착 뒤 그 궤적을 그대로 (2026-12-04)
    for a, b in zip(ks, ks[1:]):
        t1 = float(b["t"])
        t0 = max(_tl_kend(a), t1 - max(0.05, float(b.get("d", 2.0))))
        seg.append((t0, t1, _tl_klast(a), b["angles"], b))
    times = sorted(set([round(i * dt, 3) for i in range(int(T / dt) + 1)] + [round(T, 3)]
                       + [round(x, 3) for s_ in seg for x in s_[:2]]
                       + [round(float(k["t"]) + float(p[0]), 3) for k in ks for p in (k.get("seq") or [])]))
    out = []
    for t in times:
        q = _tl_klast(ks[0]) if not (ks[0].get("seq") and float(ks[0]["t"]) <= t < _tl_kend(ks[0])) else _tl_seqat(ks[0], t)
        for t0, t1, a0, a1, kb in seg:
            if t >= t1:
                q = _tl_seqat(kb, t) if kb.get("seq") and t < _tl_kend(kb) else _tl_klast(kb)
            elif t > t0:
                f = 0.5 - 0.5 * math.cos(math.pi * (t - t0) / (t1 - t0))
                q = [x + (y - x) * f for x, y in zip(a0, a1)]
                break
            else:
                break
        out.append([t] + [round(float(x), 2) for x in q])
    return out


def front_pose(host):
    d = {**FRONT_DEFAULT, **_jload(FRONT_FILE, {})}
    return d.get(host, [0, 0, 0, 0, 0, 0])


def _read_now(R):
    """로봇에 상태를 요청하고 새 각도가 올 때까지 (최대 4초) 기다림 — 서보 풀린 동안엔 로봇이 스스로 안 보내서 (2026-12-04)"""
    if not R.connected:
        raise RuntimeError(f"{R.host} 가 연결되어 있지 않습니다.")
    t0 = R.state_t
    R.send(cmd="state")
    for _ in range(40):
        time.sleep(0.1)
        if R.state_t != t0:
            return R.angles
    raise RuntimeError(f"{R.host} 각도를 못 읽었습니다.")


def nums(v, lo, hi, what):
    if not (isinstance(v, list) and len(v) == 6):
        raise ValueError(f"{what} 값 6개가 필요합니다.")
    out = [round(float(x), 2) for x in v]
    for i, (x, a, b) in enumerate(zip(out, lo, hi), 1):
        if not a <= x <= b:
            raise ValueError(f"{what} {i}번째 값 {x} 는 허용 범위({a}~{b}) 밖입니다.")
    return out


def robots():
    try:
        from register_robot import sync_lists
        sync_lists()
    except Exception:
        pass
    try:
        rs = json.load(open(os.path.join(TEAM, "robots.json"), encoding="utf-8"))
        return [{"alias": r["alias"], "ip": r.get("ip", "")} for r in rs]
    except Exception:
        return []


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def who(self):
        ip = self.client_address[0]
        return "" if ip in LOCAL else f"[{ip.replace('::ffff:', '')}] "

    def authed(self):
        if self.client_address[0] in LOCAL:
            return True
        ck = self.headers.get("Cookie", "")
        if f"player_code={access_code()}" in [x.strip() for x in ck.split(";")]:
            return True
        from urllib.parse import parse_qs, urlparse      # RViz 재생기·설치 스크립트는 ?code= 로
        return parse_qs(urlparse(self.path).query).get("code", [""])[0] == access_code()

    def _send(self, body, ctype, code=200, extra=()):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        for k, v in extra:
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        b = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        from urllib.parse import parse_qs, unquote, urlparse
        u = urlparse(self.path)
        if u.path == "/login":
            code = parse_qs(u.query).get("code", [""])[0].strip()
            if code == access_code():
                log(f"{self.who()}팀원 접속", "ok")
                return self._send(b"", "text/plain", 303, [("Location", "/"), (
                    "Set-Cookie", f"player_code={code}; Path=/; Max-Age=31536000; SameSite=Lax")])
            msg = "<p>코드가 틀렸습니다</p>" if code else ""
            return self._send((LOGIN_HTML % msg).encode(), "text/html; charset=utf-8")
        if not self.authed():
            if u.path in ("/", "/index.html"):
                return self._send((LOGIN_HTML % "").encode(), "text/html; charset=utf-8")
            return self._json({"ok": False, "error": "팀 접속 코드가 필요합니다. 페이지를 새로고침하세요."}, 401)
        if u.path == "/api/motion/download":              # 동작 파일을 내 컴퓨터로 받기 (2026-12-04)
            from urllib.parse import quote
            fn = os.path.basename(parse_qs(u.query).get("file", [""])[0])
            f = os.path.join(ml.MOTION_DIR, fn)
            if not fn.endswith(".json") or not os.path.isfile(f):
                return self.send_error(404)
            return self._send(open(f, "rb").read(), "application/json; charset=utf-8", 200,
                              [("Content-Disposition", f"attachment; filename=\"motion.json\"; filename*=UTF-8''{quote(fn)}")])
        if u.path.startswith(("/vendor/", "/model/", "/viewer3d.js", "/timeline.js")):   # 브라우저 3D 뷰어용 파일
            from urllib.parse import unquote
            rel = unquote(u.path)
            if rel in ("/viewer3d.js", "/timeline.js"):
                base, sub = HERE, rel[1:]
            elif rel.startswith("/vendor/"):
                base, sub = os.path.join(HERE, "vendor"), rel[len("/vendor/"):]
            elif rel.startswith("/model/robot/"):
                base, sub = os.path.join(ROOT, "robot"), rel[len("/model/robot/"):]
            elif rel.startswith("/model/scenes/"):
                base, sub = os.path.join(ROOT, "scenes"), rel[len("/model/scenes/"):]
            else:
                return self.send_error(404)
            f = os.path.realpath(os.path.join(base, sub))
            if not f.startswith(os.path.realpath(base) + os.sep) or not os.path.isfile(f):
                return self.send_error(404)
            ct = {".js": "text/javascript; charset=utf-8", ".urdf": "application/xml", ".json": "application/json",
                  ".stl": "application/octet-stream"}.get(os.path.splitext(f)[1].lower(), "application/octet-stream")
            if rel.startswith("/vendor/"):                   # three.js 는 안 바뀜 → 1시간 캐시
                return self._send(open(f, "rb").read(), ct, 200, [("Cache-Control", "max-age=3600")])
            # 장면·뷰어는 자주 바뀜 → 매번 확인, 안 바뀌었으면 304 (예전 장면이 1시간 남아 보이던 문제)
            from email.utils import formatdate, parsedate_to_datetime
            mt = int(os.path.getmtime(f))
            ims = self.headers.get("If-Modified-Since")
            try:
                if ims and int(parsedate_to_datetime(ims).timestamp()) >= mt:
                    self.send_response(304); self.send_header("Cache-Control", "no-cache"); self.end_headers()
                    return
            except (TypeError, ValueError):
                pass
            return self._send(open(f, "rb").read(), ct, 200,
                              [("Cache-Control", "no-cache"), ("Last-Modified", formatdate(mt, usegmt=True))])
        if u.path == "/rviz_install.sh":                     # 팀원 컴퓨터용 RViz 재생기 설치 스크립트
            host = self.headers.get("Host", f"127.0.0.1:{PORT}")
            sh = open(os.path.join(HERE, "rviz_client", "install.sh"), encoding="utf-8").read()
            sh = sh.replace("__SERVER__", f"http://{host}").replace("__CODE__", access_code())
            log(f"{self.who()}RViz 재생기 설치 파일 받음", "info")
            return self._send(sh.encode(), "text/x-shellscript; charset=utf-8", 200,
                              [("Content-Disposition", "attachment; filename=rviz_install.sh")])
        if u.path == "/rviz_bundle.tar.gz":                  # 설치 스크립트가 받아 가는 파일 묶음
            import io
            import tarfile
            buf = io.BytesIO()
            with tarfile.open(fileobj=buf, mode="w:gz") as t:
                t.add(os.path.join(ROOT, "tools", "play_rviz.py"), "tools/play_rviz.py")
                t.add(os.path.join(ROOT, "robot"), "robot")
                t.add(os.path.join(HERE, "rviz_client", "open.py"), "open.py")
            return self._send(buf.getvalue(), "application/gzip")
        if u.path.startswith("/motions/"):                   # 동작 파일 내려받기
            p = os.path.join(ml.MOTION_DIR, os.path.basename(unquote(u.path)))
            if not os.path.isfile(p):
                return self.send_error(404)
            from urllib.parse import quote
            return self._send(open(p, "rb").read(), "application/json; charset=utf-8", 200, [(
                "Content-Disposition", f"attachment; filename*=UTF-8''{quote(os.path.basename(p))}")])
        if u.path in ("/", "/index.html"):
            b = open(os.path.join(HERE, "index.html"), "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif u.path == "/api/cam/state":                 # 카메라 상태 (화면 위 글씨)
            h = parse_qs(u.query).get("host", [""])[0]
            c = Cam.ALL.get(h)
            return self._json({"ok": True, "state": c.state if c else "꺼짐", "age": round(time.time() - c.t, 1) if c and c.t else None})
        elif u.path == "/api/cam":                       # 카메라 실시간 영상 (MJPEG). 창을 닫으면 연결이 끊겨 로봇 쪽도 꺼짐
            h = parse_qs(u.query).get("host", [""])[0]
            if h not in [x["alias"] for x in robots()]:
                return self._json({"ok": False, "error": "모르는 로봇"}, 404)
            c = Cam.get(h)
            c.open()
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=camframe")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                seq = -1
                while True:
                    with c.cond:
                        c.cond.wait_for(lambda: c.seq != seq, timeout=5)
                        f, seq = c.frame, c.seq
                    if f is None:
                        continue
                    c.last_view = time.time()
                    self.wfile.write(b"--camframe\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(f) + f + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                c.close()
            return
        elif u.path == "/api/scenes":
            self._json(scenes())
        elif u.path.startswith("/scenes/") and u.path.endswith(".tar.gz"):     # 장면 묶음 (팀원 RViz 재생기용)
            import io
            import tarfile
            name = os.path.basename(u.path)[:-7]
            sd = os.path.join(ROOT, "scenes", name)
            if not os.path.isdir(sd):
                return self.send_error(404)
            buf = io.BytesIO()
            with tarfile.open(fileobj=buf, mode="w:gz") as t:
                t.add(sd, name)
            return self._send(buf.getvalue(), "application/gzip")
        elif u.path == "/api/poses":                     # ?list=<애니메이션 파일> 이면 그 애니메이션의 자세 목록 (2026-12-09)
            try:
                self._json(_jload(list_file((parse_qs(u.query).get("list") or [""])[0]), []))
            except ValueError as e:
                self._json({"ok": False, "error": str(e)}, 400)
        elif u.path == "/api/timelines":
            self._json(_jload(TIMELINES_FILE, []))
        elif u.path == "/api/motions":
            self._json(motions())
        elif u.path == "/api/ros/jobs":
            self._json(ros_jobs())
        elif u.path == "/api/status":
            q = parse_qs(u.query)
            since = int(q.get("since", ["0"])[0] or 0)
            with LOG_LOCK:
                lg = [x for x in LOG if x[0] >= since]
            self._json({"robot": robot(q.get("host", [""])[0]).state(), "fleet": fleet(),
                        "rviz": RVIZ.running(), "log": lg, "sync": sync_state(), "robots": robots(),
                        "local": self.client_address[0] in LOCAL, "scenes": scenes(), "urls": lan_urls(),
                        "code": access_code() if self.client_address[0] in LOCAL else "",
                        "key": os.path.exists(os.path.join(TEAM, "id_team")),
                        "ros": {k: v for k, v in ros_conf().items() if k in ("enabled", "domain_id", "arms")},
                        "rosjob": ROSJOB.state(), "rosdeploy": TESTDEP.state()})
        else:
            self.send_error(404)

    def do_POST(self):
        if not self.authed():
            return self._json({"ok": False, "error": "팀 접속 코드가 필요합니다. 페이지를 새로고침하세요."}, 401)
        n = int(self.headers.get("Content-Length", 0))
        c = json.loads(self.rfile.read(n) or b"{}")
        try:
            r = self.api(self.path, c)
            self._json({"ok": True, **(r or {})})
        except Exception as e:
            log(str(e), "err")
            self._json({"ok": False, "error": str(e)}, 400)

    def api(self, path, c):
        who = self.who()
        R = robot(c.get("host")) if path.startswith(("/api/robot/", "/api/pose/save", "/api/motion/from_poses")) else None
        if R:
            who = f"{who}[{R.host}] "
        def mfile(f):
            p = os.path.join(ml.MOTION_DIR, os.path.basename(f))
            if not os.path.isfile(p):
                raise ValueError("동작 파일이 없습니다: " + f)
            return p

        if path == "/api/rviz/play":
            files = [mfile(f) for f in c["files"]]
            scene = os.path.basename(c.get("scene", "") or "")
            mount = c.get("mount", "") if c.get("mount", "") in ("robot1", "robot2") else ""
            RVIZ.play(files, float(c.get("rate", 1.0)), bool(c.get("loop")), scene, mount)
            log(who + "RViz 재생: " + ", ".join(os.path.basename(f) for f in files), "send")
        elif path == "/api/rviz/note":                     # 팀원 컴퓨터에서 RViz 재생 (기록만)
            log(who + "RViz(내 컴퓨터) 재생: " + ", ".join(c.get("files", [])), "send")
        elif path == "/api/rviz/stop":
            RVIZ.stop()
            log(who + "RViz 닫음")
        elif path == "/api/robot/connect_all":          # 등록된 로봇을 한꺼번에 연결 (2026-12-02)
            hosts = [x["alias"] for x in robots()]
            todo = [h for h in hosts if not robot(h).linked()]
            if not todo:
                raise RuntimeError("등록된 로봇이 모두 이미 연결되어 있습니다." if hosts else "등록된 로봇이 없습니다.")
            log(f"{who}모두 연결 요청: {', '.join(todo)}", "send")
            for h in todo:                               # SSH 접속은 로봇마다 따로 돌아서 동시에 진행됨
                err = robot(h).start(h)
                if err:
                    log(f"{h}: {err}", "err")
            return {"hosts": todo}
        elif path == "/api/robot/connect":
            log(f"{who}연결 요청", "send")
            err = R.start(R.host)
            if err:
                raise RuntimeError(err)
        elif path == "/api/robot/register":              # 새 로봇 등록 (비밀번호는 키 넣을 때 한 번만, 저장 안 함)
            from register_robot import register
            log(f"{who}로봇 등록 요청: {c.get('alias', '')} ({c.get('ip', '')})", "send")
            r = register(c.get("alias", ""), c.get("ip", ""), c.get("user", "jetcobot"), c.get("password", ""),
                         log=lambda t: log(t, "ok" if "✅" in t else "info"))
            return {"robot": {"alias": r["alias"], "ip": r["ip"]}}
        elif path == "/api/robot/cmd":                   # 조작 탭: 기본 조작 명령
            if not R.connected:
                raise RuntimeError(f"먼저 {R.host} 를 연결하세요.")
            cmd, speed = c.get("cmd"), max(1, min(100, int(c.get("speed", 20))))
            if cmd == "home":
                R.send(cmd="home", speed=speed); what = "기본자세 [0,0,0,0,0,0]"
            elif cmd == "front":
                v = front_pose(R.host)
                R.send(cmd="angles", values=v, speed=speed); what = f"정면 대기 {v}"
            elif cmd == "angles":
                v = nums(c.get("values"), ANGLE_MIN, ANGLE_MAX, "관절 각도")
                R.send(cmd="angles", values=v, speed=speed); what = f"각도로 이동 {v}"
            elif cmd == "coords":
                v = nums(c.get("values"), COORD_MIN, COORD_MAX, "좌표")
                R.send(cmd="coords", values=v, speed=speed); what = f"좌표로 이동 {v}"
            elif cmd == "gripper":
                g = max(0, min(100, int(c.get("value", 100))))
                R.send(cmd="gripper", value=g, speed=speed); what = f"그리퍼 {g} (0=닫힘, 100=열림)"
            elif cmd in ("focus", "release", "state"):
                R.send(cmd=cmd); what = {"focus": "서보 고정", "release": "서보 풀기 (손으로 움직이기)", "state": "현재 상태 읽기"}[cmd]
            else:
                raise ValueError("모르는 조작: " + str(cmd))
            if cmd != "state":
                log(f"{who}{what}" + (f" · 속도 {speed}" if cmd in ("home", "front", "angles", "coords", "gripper") else ""), "send")
        elif path == "/api/robot/front_save":            # 지금 각도 칸 값을 이 로봇의 정면 대기로
            if not R.host:
                raise RuntimeError(f"먼저 {R.host} 를 연결하세요.")
            v = nums(c.get("values"), ANGLE_MIN, ANGLE_MAX, "관절 각도")
            d = _jload(FRONT_FILE, {})
            d[R.host] = v
            _jsave(FRONT_FILE, d)
            log(f"{who}정면 대기 저장 ({R.host}): {v}", "ok")
        elif path == "/api/robot/angles_now":           # 지금 각도를 로봇에서 새로 읽기 (서보 풀고 손으로 움직인 뒤, 2026-12-04)
            return {"angles": _read_now(R), "grip": R.grip}
        elif path == "/api/pose/save":
            name = (c.get("name") or "").strip()
            if c.get("live"):                            # 그 로봇의 지금 각도를 바로 읽어 저장 (로봇마다 버튼, 2026-12-04)
                c["values"] = _read_now(R)
            v = nums(c.get("values"), ANGLE_MIN, ANGLE_MAX, "관절 각도")
            ps = _jload(list_file(c.get("list")), [])
            if not name:                                 # 이름 안 적으면 '자세 N' 자동 (2026-12-04 사용자 요청)
                used = {p["name"] for p in ps}
                n = 1 + max([int(m.group(1)) for p in ps for m in [re.fullmatch(r"자세 (\d+)", p["name"])] if m] or [0])
                while f"자세 {n}" in used:
                    n += 1
                name = f"자세 {n}"
            old_g = next((p.get("group") for p in ps if p["name"] == name), None)
            old_spd = next((p.get("speed") for p in ps if p["name"] == name), None)   # 자세 속도 유지 (2026-12-15)
            ps = [p for p in ps if p["name"] != name]
            item = {"name": name, "angles": v, "robot": R.host, "by": self.who().strip("[] ") or "서버 노트북",
                    "created": time.strftime("%Y-%m-%d %H:%M")}
            names = [p["name"] for p in ps]
            after = c.get("after_name")                  # 고른 자세 바로 아래에 넣기 (2026-12-04), 없으면 맨 아래
            # [2026-12-14] 손목(J6) ±180° 경계: 같은 로봇의 바로 앞 자세와 반대 부호로 읽히면(-178.9 ↔ +179.5)
            #   로봇이 거의 한 바퀴 돌아요. 앞 자세 쪽 숫자로 바꾸고, 한계(±180)를 넘으면 ±180 에 붙여요.
            prev = [p for p in (ps[:names.index(after) + 1] if after in names else ps)
                    if p.get("angles") and p.get("robot") == R.host]
            j0 = v[5]
            j = j0 - 360 if j0 > 0 else j0 + 360
            jc = max(-180.0, min(180.0, j))
            if prev and abs(j0 - prev[-1]["angles"][5]) > 180 and abs(j - jc) <= 6.0:   # 6° 넘게 틀어지면 안 고침
                v[5] = round(jc, 2)
                item["angles"] = v
                log(f"{who}손목(J6) {j0:.1f}° → {v[5]:.1f}° (앞 자세 {prev[-1]['name']} {prev[-1]['angles'][5]:.1f}° 쪽으로, 한 바퀴 도는 것 막음)", "info")
            g = old_g or (ps[names.index(after)].get("group") if after in names else None)   # 그룹 이어받기 (2026-12-07)
            if g:
                item["group"] = g
            if old_spd:
                item["speed"] = old_spd
            if after in names:
                ps.insert(names.index(after) + 1, item)
            else:
                ps.append(item)
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 저장: {name} {v}" + (f" ({after} 아래)" if after in names else ""), "ok")
            return {"name": name}
        elif path == "/api/motion/from_poses":          # 자세 기록 여러 개 → 부드럽게 이은 동작 파일
            name = (c.get("name") or "").strip()
            if not name:
                raise ValueError("동작 이름을 적어 주세요.")
            dl = bool(c.get("download"))                 # 다운로드만: 서버 목록엔 안 넣고 파일 내용만 돌려줌 (2026-12-04)
            ow = bool(c.get("overwrite"))               # 같은 이름 덮어쓰기 (사용자가 확인함, 2026-12-04)
            if not dl and not ow and os.path.exists(os.path.join(ml.MOTION_DIR, ml.slug(name) + ".json")):
                raise ValueError("같은 이름의 동작이 있습니다.")
            import tempfile
            tmpd = tempfile.mkdtemp(prefix="motion_dl_") if dl else None

            def got():                                   # 다운로드면 만든 파일 내용 돌려주고 임시 폴더 지움
                import shutil
                f = os.path.join(tmpd, ml.slug(name) + ".json")
                txt = open(f, encoding="utf-8").read()
                shutil.rmtree(tmpd, ignore_errors=True)
                return {"file": ml.slug(name) + ".json", "content": txt}
            allp = {p["name"]: p for p in _jload(list_file(c.get("list")), [])}
            steps = [allp[n] for n in c.get("poses", []) if n in allp]
            seq = [p for p in steps if "angles" in p]       # 각도 자세 (그리퍼 단계 = {"name", "gripper": 값})
            if len(seq) < 2:
                raise ValueError("자세를 2개 이상 골라 주세요.")
            bots = list(dict.fromkeys(p.get("robot", "") for p in seq if p.get("robot")))
            seg = max(0.3, min(30.0, float(c.get("seg", 2.0))))
            hold = max(0.0, min(10.0, float(c.get("hold", 0.5))))
            GRIP_T = 1.0                                     # 그리퍼 여닫는 동안 멈춤 (초)
            if len(bots) > 2:
                raise ValueError(f"고른 자세에 로봇이 3대 섞여 있어요 ({', '.join(bots)}). 두 대까지 함께 저장할 수 있어요.")
            if len(bots) == 2:                               # 두 로봇 협동 동작 (2026-12-04): 기록 순서대로 그 로봇만 움직이고 다른 로봇은 기다림
                MOUNT = {"jetcobot_aa85": "robot1", "jetcobot_aa1f": "robot1", "jetcobot_aab4": "robot2"}   # kitchen_table_wok_v3·v4 자리
                mounts = [MOUNT.get(h) for h in bots]
                if None in mounts or mounts[0] == mounts[1]:
                    raise ValueError(f"두 로봇의 맵 자리를 정할 수 없어요 ({', '.join(bots)}). 로봇1 자리 1대 + 로봇2 자리 1대여야 해요.")
                cur = {h: next(p["angles"] for p in seq if p.get("robot") == h) for h in bots}
                tr = {h: [[0.0] + cur[h]] for h in bots}
                gr = {h: [] for h in bots}
                t, last, held, started = 0.0, None, True, set()

                def mark(tt):                                # 지금 시각에 두 로봇 다 점 찍기
                    for h in bots:
                        tr[h].append([round(tt, 3)] + cur[h])
                for p in steps:
                    if "gripper" in p:
                        h = p["robot"] if p.get("robot") in bots else (last or bots[0])   # 적힌 로봇, 없으면 바로 앞에 움직인 로봇
                        if hold and not held:
                            t += hold
                            mark(t)
                        gr[h].append([round(t, 2), int(p["gripper"])])
                        t += GRIP_T
                        mark(t)
                        held = True
                        continue
                    h, a1 = p.get("robot") or bots[0], p["angles"]
                    if h not in started:                     # 그 로봇의 첫 자세 = 시작 자세 (처음부터 거기 있음, 시간 안 씀)
                        started.add(h)
                        last = h
                        continue
                    if hold and not held:
                        t += hold
                        mark(t)
                    n = max(2, int(round(seg / 0.05)))
                    o = [x for x in bots if x != h][0]
                    for k in range(1, n + 1):
                        f = 0.5 - 0.5 * math.cos(math.pi * k / n)
                        tk = round(t + seg * k / n, 3)
                        tr[h].append([tk] + [round(x + (y - x) * f, 2) for x, y in zip(cur[h], a1)])
                        tr[o].append([tk] + cur[o])
                    t += seg
                    cur[h], held, last = a1, False, h
                if hold and not held:
                    mark(t + hold)
                main, oth = bots[0], bots[1]
                for h in bots:
                    ml._check_limits(tr[h])
                part = {"mount": MOUNT[oth], "robot": oth,
                        "points": [{"positions": [round(math.radians(v), 5) for v in q[1:]],
                                    "time_from_start": {"sec": int(q[0]), "nanosec": int(round((q[0] - int(q[0])) * 1e9))}} for q in tr[oth]]}
                if gr[oth]:
                    part["gripper"] = gr[oth]
                extra = {"scene": "kitchen_table_wok_v4", "mount": MOUNT[main], "partner": part,
                         "pose_steps": [{k: p[k] for k in ("name", "angles", "gripper", "robot", "group", "speed") if k in p} for p in steps]}
                if gr[main]:
                    extra["gripper"] = gr[main]
                ng = len(gr[main]) + len(gr[oth])
                ml.save(name, tr[main], robot=main, made_by="자세 이어 만들기 (두 로봇): " + " → ".join(p["name"] for p in steps),
                        status="시험", author=self.who().strip("[] ") or "서버 노트북",
                        notes=f"협동 동작 ({main} + {oth}, 협동 재생으로 같이 시작). 자세 사이 {seg}초, 머무름 {hold}초, 한 로봇이 움직이는 동안 다른 로봇은 기다림"
                              + (f", 그리퍼 {ng}번 (1초씩 멈춤)" if ng else "") + ". 충돌 검사 없음 — 3D 미리보기로 먼저 확인",
                        play_hint={"speed": 50, "lead": 0.12, "hz": 30}, extra=extra, out_dir=tmpd, overwrite=ow)
                if dl:
                    return got()
                log(f"{who}저장했습니다: {name} (두 로봇 {shortname(main)}+{shortname(oth)}, 자세 {len(seq)}개 → 동작 {t + (hold if not held else 0):.1f}초, 협동 재생)", "ok")
                list_saved_as(c.get("list"), ml.slug(name) + ".json")   # 다른 이름으로 저장 → 원래 애니메이션 목록은 저장된 대로 (2026-12-09)
                return {"coop": True, "file": ml.slug(name) + ".json"}
            t, pts, grips, cur, held = 0.0, [], [], None, False
            for p in steps:
                if "gripper" in p:                           # 그리퍼 단계: 지금 자세에서 머무른 뒤 열기/닫기 + 1초 멈춤
                    if cur is None:
                        grips.append([0.0, int(p["gripper"])])
                        continue
                    if hold and not held:
                        t += hold
                        pts.append([round(t, 3)] + cur)
                    grips.append([round(t, 2), int(p["gripper"])])
                    t += GRIP_T
                    pts.append([round(t, 3)] + cur)
                    held = True
                    continue
                a1 = p["angles"]
                if cur is None:
                    pts.append([0.0] + a1)
                    cur, held = a1, False
                    continue
                if hold and not held:
                    t += hold
                    pts.append([round(t, 3)] + cur)
                n = max(2, int(round(seg / 0.05)))
                for k in range(1, n + 1):                 # 처음·끝이 부드러운 (코사인) 보간
                    f = 0.5 - 0.5 * math.cos(math.pi * k / n)
                    pts.append([round(t + seg * k / n, 3)] + [round(x + (y - x) * f, 2) for x, y in zip(cur, a1)])
                t += seg
                cur, held = a1, False
            if hold and not held:
                pts.append([round(t + hold, 3)] + cur)
            host = seq[0].get("robot", "") or R.host
            mt = TL_MOUNT.get(host)                         # 한 로봇도 두 로봇 동작과 같은 맵·자리 (2026-12-09: 예전 v2·aa85 빠짐 고침)
            extra = {"scene": "kitchen_table_wok_v4", "mount": mt} if mt else {}
            extra["pose_steps"] = [{k: p[k] for k in ("name", "angles", "gripper", "robot", "group", "speed") if k in p} for p in steps]   # 자세로 다시 풀 때 그대로
            if grips:
                extra["gripper"] = grips
            ml.save(name, pts, robot=host, made_by="자세 이어 만들기: " + " → ".join(p["name"] for p in steps),
                    status="시험", author=self.who().strip("[] ") or "서버 노트북",
                    notes=f"자세 사이 {seg}초, 머무름 {hold}초" + (f", 그리퍼 {len(grips)}번 (1초씩 멈춤)" if grips else ""),
                    play_hint={"speed": 50, "lead": 0.12, "hz": 30}, extra=extra, out_dir=tmpd, overwrite=ow)
            if dl:
                return got()
            log(f"{who}저장했습니다: {name} (자세 {len(seq)}개" + (f", 그리퍼 {len(grips)}번" if grips else "") + f" → 동작 {pts[-1][0]:.1f}초)", "ok")
            list_saved_as(c.get("list"), ml.slug(name) + ".json")   # 다른 이름으로 저장 → 원래 애니메이션 목록은 저장된 대로 (2026-12-09)
            return {"file": ml.slug(name) + ".json"}
        elif path == "/api/pose/add_gripper":            # 자세 목록에 그리퍼 단계 넣기 (2026-12-04): {"value": 0~100, "after": 위치(선택)}
            g = max(0, min(100, int(c.get("value", 0))))
            ps = _jload(list_file(c.get("list")), [])
            used = {p["name"] for p in ps}
            base = "그리퍼 닫기" if g <= 10 else "그리퍼 열기" if g >= 90 else f"그리퍼 {g}"
            name, n = base, 2
            while name in used:
                name, n = f"{base} {n}", n + 1
            item = {"name": name, "gripper": g, "by": self.who().strip("[] ") or "서버 노트북", "created": time.strftime("%Y-%m-%d %H:%M")}
            at = c.get("after")
            names = [p["name"] for p in ps]
            if c.get("after_name") in names:              # 고른 자세 바로 아래 (2026-12-04)
                at = names.index(c["after_name"])
            pos = len(ps) if at is None else max(0, min(len(ps), int(at) + 1))
            if pos > 0 and ps[pos - 1].get("group"):      # 위 자세 그룹 이어받기 (2026-12-07)
                item["group"] = ps[pos - 1]["group"]
            rb = next((q["robot"] for q in reversed(ps[:pos]) if q.get("robot")), None) or c.get("host")   # 그리퍼 로봇 = 바로 위 자세 로봇 (2026-12-07)
            if rb:
                item["robot"] = rb
            ps.insert(pos, item)
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 저장: {name} (그리퍼 단계, {pos + 1}번째)", "ok")
            return {"name": name}
        elif path == "/api/pose/copy":                  # 자세 복사 (2026-12-04): 바로 아래에 '이름 복사'
            ps = _jload(list_file(c.get("list")), [])
            k = next((i for i, p in enumerate(ps) if p["name"] == c.get("name")), None)
            if k is None:
                raise ValueError(f"'{c.get('name')}' 자세가 없습니다.")
            used = {p["name"] for p in ps}
            base = f"{ps[k]['name']} 복사"
            name, n = base, 2
            while name in used:
                name, n = f"{base} {n}", n + 1
            item = {kk: v for kk, v in ps[k].items() if kk in ("angles", "gripper", "robot", "group")}
            item.update(name=name, by=self.who().strip("[] ") or "서버 노트북", created=time.strftime("%Y-%m-%d %H:%M"))
            ps.insert(k + 1, item)
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 저장: {name} ({ps[k]['name']} 복사)", "ok")
            return {"name": name}
        elif path == "/api/pose/rename":                # 자세 이름 바꾸기 (2026-12-04)
            old, new = str(c.get("name") or "").strip(), str(c.get("new") or "").strip()
            ps = _jload(list_file(c.get("list")), [])
            if not new:
                raise ValueError("새 이름을 적어 주세요.")
            if not any(p["name"] == old for p in ps):
                raise ValueError(f"'{old}' 자세가 없습니다.")
            if new != old and any(p["name"] == new for p in ps):
                raise ValueError(f"'{new}' 이름의 자세가 이미 있습니다.")
            for p in ps:
                if p["name"] == old:
                    p["name"] = new
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 이름 바꿈: {old} → {new}", "ok")
        elif path == "/api/pose/speed":                 # 자세마다 로봇 속도 (2026-12-15): {"name", "speed": 1~100 또는 비움 = 기본 속도}
            ps = _jload(list_file(c.get("list")), [])
            p = next((q for q in ps if q["name"] == c.get("name") and "angles" in q), None)
            if p is None:
                raise ValueError("그 자세가 목록에 없습니다.")
            sv = c.get("speed")
            if sv in (None, "", 0, "0"):
                p.pop("speed", None)
            else:
                p["speed"] = max(1, min(100, int(sv)))
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 속도: {p['name']} → " + (str(p["speed"]) if "speed" in p else "기본"), "ok")
        elif path == "/api/pose/order":                 # 자세 목록 순서 바꾸기 (2026-12-04): 이름 순서대로, 빠진 이름은 뒤에 그대로
            ps = _jload(list_file(c.get("list")), [])
            names = [str(n) for n in (c.get("names") or [])]
            by = {p["name"]: p for p in ps}
            new = [by[n] for n in dict.fromkeys(names) if n in by]
            new += [p for p in ps if p["name"] not in names]
            if [p["name"] for p in new] != [p["name"] for p in ps]:
                _jsave(list_file(c.get("list")), new)
                log(f"{who}자세 순서 바꿈: {' → '.join(p['name'] for p in new)}", "ok")
        elif path == "/api/pose/set_robot":             # 그리퍼 단계 로봇 바꾸기 (2026-12-07): {"name", "robot"}
            ps = _jload(list_file(c.get("list")), [])
            p = next((q for q in ps if q["name"] == c.get("name")), None)
            if not p or "gripper" not in p:
                raise ValueError("그리퍼 단계만 로봇을 바꿀 수 있어요.")
            p["robot"] = str(c.get("robot") or "")
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}그리퍼 단계 로봇: {p['name']} → {shortname(p['robot'])}", "ok")
        elif path == "/api/pose/group":                 # 자세 그룹 (2026-12-07): {"names": [...], "group": "이름" | "" (풀기), "gather": 한데 모으기}
            names = [str(n) for n in (c.get("names") or [])]
            g = str(c.get("group") or "").strip()[:40]
            ps = _jload(list_file(c.get("list")), [])
            sel = [p for p in ps if p["name"] in names]
            if not sel:
                raise ValueError("고른 자세가 없습니다.")
            for p in sel:
                if g:
                    p["group"] = g
                else:
                    p.pop("group", None)
            if g and c.get("gather"):                      # 같은 그룹을 목록에서 붙여 놓기: 이미 있는 그룹 끝(없으면 첫 자세 자리)에
                ids = {id(p) for p in sel}
                old = [i for i, p in enumerate(ps) if p.get("group") == g and id(p) not in ids]
                at = old[-1] + 1 if old else next(i for i, p in enumerate(ps) if id(p) in ids)
                rest = [p for p in ps if id(p) not in ids]
                k = sum(1 for p in ps[:at] if id(p) not in ids)
                ps = rest[:k] + sel + rest[k:]
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 그룹 " + (f"'{g}'에 넣음: " if g else "풀기: ") + (", ".join(p["name"] for p in sel) if len(sel) <= 5 else f"{len(sel)}개"), "ok")
        elif path == "/api/pose/group_rename":          # 그룹 이름 바꾸기 (2026-12-07)
            old, new = str(c.get("old") or "").strip(), str(c.get("new") or "").strip()[:40]
            if not new:
                raise ValueError("새 그룹 이름을 적어 주세요.")
            ps = _jload(list_file(c.get("list")), [])
            n = sum(1 for p in ps if p.get("group") == old)
            if not n:
                raise ValueError(f"'{old}' 그룹이 없습니다.")
            for p in ps:
                if p.get("group") == old:
                    p["group"] = new
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 그룹 이름 바꿈: {old} → {new}", "ok")
        elif path == "/api/pose/list_reset":             # 애니메이션 목록을 저장된 대로 되돌리기 (2026-12-09)
            f = os.path.basename(str(c.get("list") or ""))
            if not f:
                raise ValueError("새 애니메이션 목록은 되돌릴 저장본이 없어요.")
            list_stale(f)
            return {}
        elif path == "/api/pose/delete":                 # 한 개 {"name"} 또는 여러 개 {"names": [...]} (2026-12-04)
            names = set(c.get("names") or [c.get("name")])
            ps = _jload(list_file(c.get("list")), [])
            gone = [p["name"] for p in ps if p["name"] in names]
            _jsave(list_file(c.get("list")), [p for p in ps if p["name"] not in names])
            log(f"{who}자세 지움: " + (", ".join(gone) if len(gone) <= 5 else f"{len(gone)}개 ({gone[0]} … {gone[-1]})"), "ok")
            return {"deleted": len(gone)}
        elif path == "/api/robot/term":                  # 명령창: mc.… = 팔(연결된 로봇 프로그램), 그 외 = 로봇 라즈베리파이 셸
            line = str(c.get("line", "")).strip()
            if line.startswith("!"):                    # 주피터처럼 ! 로 시작해도 셸
                line = line[1:].strip()
            if not line:
                raise ValueError("명령이 비었습니다.")
            if line.startswith("mc."):
                if not R.connected:
                    raise RuntimeError(f"팔 명령은 먼저 {R.host} 를 연결하세요.")
                log(f"{who}>>> {line}", "term_send")
                if R.busy:
                    log(f"[{R.host}] (지금 '{R.busy}' — 끝난 뒤 실행)", "term_info")
                R.term += 1
                R.send(cmd="exec", code=line)
            else:
                host = R.host
                log(f"{who}$ {line}", "term_send")

                def _sh(host=host, line=line):
                    try:
                        p = subprocess.Popen(["bash", RSSH, host, line], stdin=subprocess.DEVNULL,
                                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                        timer = threading.Timer(30, p.kill)
                        timer.start()
                        n = 0
                        for ln in p.stdout:
                            n += 1
                            if n <= 300:
                                log(f"[{host}] {ln.rstrip()}", "term_out")
                        code = p.wait()
                        timer.cancel()
                        if n > 300:
                            log(f"[{host}] … 출력 {n}줄 중 300줄만 보임", "term_info")
                        if code:
                            log(f"[{host}] (끝, 코드 {code}" + (" — 30초 넘어서 멈춤" if code == -9 else "") + ")", "term_err")
                    except Exception as e:
                        log(f"[{host}] 명령 실패: {e}", "term_err")
                threading.Thread(target=_sh, daemon=True).start()
        elif path == "/api/ros/run":                     # Master 에 작업 보내기 (터미널 send_goal 과 같음, 2026-12-10)
            job = str(c.get("job", ""))
            if not re.fullmatch(r"[A-Z0-9_]+", job):
                raise RuntimeError("작업 이름이 이상해요")
            if job not in [j["job"] for j in ros_jobs()["jobs"]]:
                raise RuntimeError(f"Master 작업 목록에 {job} 이 없어요")
            busy = [r.host for r in list(ROBOTS.values()) if r.busy and r.host in ros_conf()["arms"]]
            if busy:
                raise RuntimeError(f"도구에서 {', '.join(busy)} 가 실행 중이에요. 먼저 정지하세요.")
            err = ROSJOB.run(job, who)
            if err:
                raise RuntimeError(err)
            return {"cmd": ROSJOB.command(job)}
        elif path == "/api/ros/push":                    # 도구 동작 → Master 파일 (2026-12-10)
            job = str(c.get("job", ""))
            if ROSJOB.running():
                raise RuntimeError("ROS 작업이 실행 중이에요. 끝난 뒤 반영하세요.")
            return ros_push(job, who)
        elif path == "/api/ros/test_deploy":             # Pi 시험 폴더에 frybot 복사·빌드 (2026-12-10)
            arms = ros_conf()["arms"]
            hosts = [h for h in (c.get("hosts") or list(arms)) if h in arms]
            if not hosts:
                raise RuntimeError("배포할 로봇이 없어요 (ros_link.json 의 arms)")
            if ROSJOB.running():
                raise RuntimeError("ROS 작업이 실행 중이에요. 끝난 뒤 배포하세요.")
            return {"note": TESTDEP.start(hosts, who), "hosts": hosts}
        elif path == "/api/ros/cancel":
            ROSJOB.cancel(who)
            return {}
        elif path == "/api/ros/mode":                    # 연결 방식 SSH / ROS 바꾸기 (2026-12-10): {"enabled": bool}
            rc = ros_conf()
            on = bool(c.get("enabled"))
            if on == rc["enabled"]:
                return {}
            raw = _jload(ROS_LINK, {})
            raw["enabled"] = on
            _jsave(ROS_LINK, raw)
            log(f"{who}연결 방식 → {'ROS (구동부, 도메인 ' + str(rc['domain_id']) + ')' if on else 'SSH (Pi 직접)'}", "send")
            again = [r for r in list(ROBOTS.values()) if r.host in rc["arms"] and (r.linked() or r.want)]
            for r in again:                         # 그 방식으로 다시 연결
                r.stop_link()

                def back(r=r):
                    for _ in range(40):
                        if not r.linked():
                            break
                        time.sleep(0.1)
                    r.retries = 0
                    r.start(r.host)
                threading.Timer(0.5, back).start()
            return {"again": [r.host for r in again]}
        elif path == "/api/robot/disconnect":
            R.stop_link()
            log(who + "연결 끊는 중…")
        elif path == "/api/robot/stop":                  # 비상 정지: all 이면 연결된 모든 로봇
            STEPS["stop"] = True                            # 자세 단위 재생도 그만
            if c.get("all"):
                ROSJOB.cancel(who)                          # ROS(Master) 작업도 취소 (2026-12-10)
            targets = [r for r in list(ROBOTS.values()) if r.linked()] if c.get("all") else [R]
            for r in targets:
                try:
                    r.send(cmd="stop")
                except Exception as e:
                    log(f"[{r.host}] 정지 실패: {e}", "err")
            log(self.who() + "■ 정지 (" + (", ".join(r.host for r in targets) or "연결된 로봇 없음") + ")", "send")
        elif path == "/api/robot/play":
            if not R.connected:
                raise RuntimeError(f"먼저 {R.host} 를 연결하세요.")
            if R.busy:
                raise RuntimeError("로봇이 다른 작업을 실행 중입니다.")
            preset = c.get("preset") == "robot2_wok"          # '로봇2 웍질 실행' 버튼 (팀 626a816)
            if preset and R.host != "jetcobot_aab4":
                raise RuntimeError("로봇2를 연결하세요.")
            items = ["2_로봇2_크랭크_웍질_1.2초x5.json"] if preset else c["files"]
            if not preset and c.get("steps") and len(items) == 1:    # 자세 단위로 보내기 (2026-12-09)
                m1, _ = ml.load(mfile(items[0]))
                if m1.get("pose_steps"):
                    if m1.get("partner"):
                        raise RuntimeError("두 로봇 동작이에요. '두 로봇 같이 재생'을 쓰세요.")
                    speed = max(1, min(100, round(int(c.get("speed") or m1.get("play_hint", {}).get("speed", 50)) * max(0.1, min(3.0, float(c.get("rate", 1.0)))))))
                    hm = {st.get("robot"): R for st in m1["pose_steps"] if isinstance(st, dict)}
                    _steps_launch(_steps_plan(m1, hm), speed, who, m1.get("name", items[0]))
                    return {}
            pts_all, grip_all = [], []
            for f in items:                                     # 여러 동작은 시간을 이어 붙여 한 번에
                m, pts = ml.load(mfile(f))
                ml._check_limits(pts)
                off = pts_all[-1][0] + 1.0 if pts_all else 0.0
                if pts_all:
                    pts_all.append([off - 0.5] + pts_all[-1][1:])   # 0.5초 머무름 후 다음 동작 첫 자세로 1초
                sh = off + (0.5 if off else 0)
                pts_all += [[round(p[0] + sh, 4)] + p[1:] for p in pts]
                grip_all += [[round(float(g[0]) + sh, 3), int(g[1])] for g in (m.get("gripper") or [])]
                hint = m.get("play_hint", {})
            speed = int(hint.get("speed", 80) if preset else c.get("speed") or hint.get("speed", 80))
            R.play_result = ""
            R.busy = "시작 자세로 이동 중"
            rate = 1.0 if preset else max(0.1, min(3.0, float(c.get("rate", 1.0))))   # 실제 로봇은 0.1~3배 (4배는 미리보기 전용, 2026-12-02 사용자 요청으로 3배 허용)
            R.play_rate = rate
            R.send(cmd="play_traj", points=pts_all, speed=speed, mode="lead", lead=float(hint.get("lead", 0.12)),
                       hz=30, rate=rate, repeat=1, gripper=grip_all)
            log(f"{who}▶ 실제 로봇 재생: {', '.join(items)} (속도 {speed}, ×{rate})", "send")
        elif path == "/api/robot/play_coop":            # 협동 동작: 동작 로봇 + 짝 로봇을 같은 순간에 출발
            m, pts = ml.load(mfile(c["file"]))
            if c.get("steps") and m.get("pose_steps"):       # 자세 단위로 보내기 (2026-12-09)
                hosts = c.get("hosts") or {}
                pf = m.get("partner") or {}
                hm = {}
                for mount, rname in ((m.get("mount"), m.get("robot")), (pf.get("mount"), pf.get("robot"))):
                    h = hosts.get(mount)
                    if rname:
                        if not h or h not in ROBOTS or not ROBOTS[h].connected:
                            raise RuntimeError(f"{'로봇1' if mount == 'robot1' else '로봇2'} 자리 로봇({h or '선택 안 함'})이 연결되어 있지 않습니다.")
                        hm[rname] = ROBOTS[h]
                if len(set(map(id, hm.values()))) != len(hm):
                    raise RuntimeError("로봇1·로봇2 자리에 서로 다른 로봇을 고르세요.")
                speed = max(1, min(100, round(int(c.get("speed") or m.get("play_hint", {}).get("speed", 50)) * max(0.1, min(3.0, float(c.get("rate", 1.0)))))))
                _steps_launch(_steps_plan(m, hm), speed, who, m.get("name", c["file"]))
                return {}
            pa = _partner(m, 1)
            if not pa or m.get("mount") not in ("robot1", "robot2"):
                raise RuntimeError("두 로봇 궤적이 함께 들어 있는 협동 동작이 아닙니다.")
            hosts = c.get("hosts") or {}
            pa_full = m.get("partner") or {}
            plan = [(m["mount"], pts, m.get("gripper") or []), (pa["mount"], pa["points"], pa_full.get("gripper") or [])]
            rs = []
            for mount, p, g in plan:
                h = hosts.get(mount)
                if not h or h not in ROBOTS or not ROBOTS[h].connected:
                    raise RuntimeError(f"{'로봇1' if mount == 'robot1' else '로봇2'} 자리 로봇({h or '선택 안 함'})이 연결되어 있지 않습니다.")
                ml._check_limits(p)
                rs.append((ROBOTS[h], p, g))
            if rs[0][0] is rs[1][0]:
                raise RuntimeError("로봇1·로봇2 자리에 서로 다른 로봇을 고르세요.")
            if any(r.busy for r, _, _ in rs):
                raise RuntimeError("한 로봇이 아직 다른 일을 하고 있습니다.")
            hint = m.get("play_hint", {})
            speed = int(c.get("speed") or hint.get("speed", 80))
            rate = max(0.1, min(3.0, float(c.get("rate", 1.0))))
            _coop_launch(rs, speed, float(hint.get("lead", 0.12)), rate, who)
            log(f"{who}협동 재생 준비: {c['file']} (로봇1 {hosts.get('robot1')}, 로봇2 {hosts.get('robot2')}, 속도 {speed}, ×{rate}) — 두 로봇이 시작 자세로 이동", "send")
        elif path == "/api/robot/play_timeline":         # 타임라인 바로 실제 로봇 재생 (2026-12-04): 저장 없이, 로봇마다 자기 시간대로
            tr = {b: t for b, t in (c.get("tracks") or {}).items() if t.get("keys")}
            if not tr:
                raise ValueError("타임라인에 자세가 없어요.")
            if len(tr) > 2:
                raise ValueError("두 대까지 같이 재생할 수 있어요.")
            T = max(max(_tl_kend(k) for k in t["keys"]) for t in tr.values())
            T = max([T] + [float(g[0]) + 1.0 for t in tr.values() for g in t.get("grips", [])]) + 0.5
            rs = []
            for b, t in tr.items():
                if b not in ROBOTS or not ROBOTS[b].connected:
                    raise RuntimeError(f"{shortname(b)} 로봇이 연결되어 있지 않습니다.")
                p = _tl_sample(t["keys"], T)
                ml._check_limits(p)
                g = [[round(float(x[0]), 2), max(0, min(100, int(x[1])))] for x in sorted(t.get("grips", []))]
                rs.append((ROBOTS[b], p, g))
            if any(r.busy for r, _, _ in rs):
                raise RuntimeError("로봇이 아직 다른 일을 하고 있습니다.")
            speed = int(c.get("speed") or 50)
            rate = max(0.1, min(3.0, float(c.get("rate", 1.0))))
            name = c.get("name") or "이름 없는 타임라인"
            if len(rs) == 1:
                r, p, g = rs[0]
                r.play_result, r.busy, r.play_rate = "", "시작 자세로 이동 중", rate
                r.send(cmd="play_traj", points=p, speed=speed, mode="lead", lead=0.12, hz=30, rate=rate, repeat=1, gripper=g)
                log(f"{who}▶ 타임라인 실제 재생: {name} ({r.host}, {T:.1f}초, 속도 {speed}, ×{rate})", "send")
            else:
                _coop_launch(rs, speed, 0.12, rate, who)
                log(f"{who}타임라인 협동 재생 준비: {name} ({', '.join(r.host for r, *_ in rs)}, {T:.1f}초, ×{rate}) — 두 로봇이 시작 자세로 이동", "send")
        elif path == "/api/robot/record_start":
            if not R.connected:
                raise RuntimeError(f"먼저 {R.host} 를 연결하세요.")
            name = (c.get("name") or "").strip()
            if not name:                                 # 이름 안 적으면 '녹화 N' 자동 (2026-12-04)
                n = 1
                while os.path.exists(os.path.join(ml.MOTION_DIR, ml.slug(f"녹화 {n}") + ".json")):
                    n += 1
                name = f"녹화 {n}"
            if os.path.exists(os.path.join(ml.MOTION_DIR, ml.slug(name) + ".json")):
                raise ValueError("같은 이름의 동작이 있습니다.")
            R.rec_name, R.rec_meta = name, {"author": c.get("author", ""), "notes": c.get("notes", ""),
                                                   "robot": R.host}
            R.busy = "녹화 중"
            R.send(cmd="record", interval=0.1, release=True)
            log(f"{who}● 손으로 따기 시작: {name} — 3초 뒤부터 기록, 끝나면 '녹화 끝'", "send")
        elif path == "/api/robot/record_gripper":       # 녹화 중 그리퍼 열기·닫기 → 실행 + 동작 파일에 시각 기록
            if not R.rec_name:
                raise RuntimeError("녹화 중이 아닙니다.")
            g = max(0, min(100, int(c.get("value", 100))))
            R.send(cmd="rec_gripper", value=g)
            log(f"{who}녹화 중 그리퍼 {g} ({'닫기' if g <= 10 else '열기'})", "send")
        elif path == "/api/robot/record_stop":
            R.send(cmd="record_stop")
            R.send(cmd="focus")                      # 녹화 끝나면 서보 다시 잠금 (팔이 처지지 않게)
            log(who + "■ 녹화 끝 → 서보 잠금", "send")
        elif path == "/api/robot/focus":
            R.send(cmd="focus")
        elif path == "/api/motion/upload":                 # 팀원이 만든 동작 파일 올리기
            m = json.loads(c["content"])
            if not (isinstance(m.get("points"), list) and len(m["points"]) >= 2 and len(m.get("joint_names", [])) == 6):
                raise ValueError("동작 파일 형식이 아닙니다 (joint_names 6개 + points 필요)")
            m.setdefault("name", os.path.splitext(os.path.basename(c.get("filename", "올린 동작")))[0])
            m.setdefault("status", "시험")
            dst = os.path.join(ml.MOTION_DIR, ml.slug(m["name"]) + ".json")
            if os.path.exists(dst) and not c.get("overwrite"):
                raise ValueError(f"같은 이름의 동작이 있습니다: {m['name']}")
            json.dump(m, open(dst, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
            list_stale(dst)                                # 덮어썼으면 자세 목록 새로 (2026-12-09)
            from make_index import make_index
            make_index(quiet=True)
            log(f"{who}저장했습니다: {m['name']} (올린 파일)", "ok")
        elif path == "/api/motion/delete":                 # 지우기 = 휴지통 폴더로 옮김 (되살릴 수 있게)
            import shutil
            src = mfile(c["file"])
            name = json.load(open(src, encoding="utf-8")).get("name", c["file"])
            trash = os.path.join(ROOT, "motions_trash")
            os.makedirs(trash, exist_ok=True)
            shutil.move(src, os.path.join(trash, time.strftime("%Y%m%d_%H%M%S_") + os.path.basename(src)))
            lf = os.path.join(LISTS_DIR, os.path.basename(src))   # 그 애니메이션의 자세 목록도 휴지통으로 (2026-12-09)
            if os.path.exists(lf):
                shutil.move(lf, os.path.join(trash, time.strftime("%Y%m%d_%H%M%S_") + os.path.basename(src)[:-5] + ".poses.json"))
            g = os.path.join(ROOT, "graphs", os.path.splitext(os.path.basename(src))[0] + ".png")
            if os.path.exists(g):
                os.remove(g)
            from make_index import make_index
            make_index(quiet=True)
            log(f"{who}지움 (휴지통으로): {name}", "ok")
        elif path == "/api/motion/to_poses":               # 동작 → 자세 목록으로 풀기 (2026-12-04): 다시 고쳐 이어 붙이기용
            m, pts = ml.load(mfile(c["file"]))
            if len(pts) < 2:
                raise ValueError("점이 너무 적습니다.")
            mname = m.get("name", "") or os.path.splitext(os.path.basename(c["file"]))[0]
            made = str(m.get("made_by", ""))
            keys = []                                     # [(이름, 각도)]
            if isinstance(m.get("pose_steps"), list) and m["pose_steps"]:   # 새 방식: 저장할 때 적어 둔 단계 그대로 (그리퍼 단계 포함)
                keys = [(x["name"], x["angles"] if "angles" in x else {"gripper": x["gripper"]}) for x in m["pose_steps"]]
                step_bot = {x["name"]: x["robot"] for x in m["pose_steps"] if x.get("robot")}
                step_grp = {x["name"]: x["group"] for x in m["pose_steps"] if x.get("group")}   # 저장 때 그룹 (2026-12-07)
                step_spd = {x["name"]: x["speed"] for x in m["pose_steps"] if x.get("speed")}   # 자세 속도 (2026-12-15)
            elif made.startswith("자세 이어 만들기:"):       # 자세를 이어 만든 동작 → 원래 자세 그대로 (시각 = k × (자세 사이 + 머무름))
                names = [x.strip() for x in made.split(":", 1)[1].split("→")]
                mm = re.search(r"자세 사이 ([\d.]+)초, 머무름 ([\d.]+)초", str(m.get("notes", "")))
                seg, hold = (float(mm.group(1)), float(mm.group(2))) if mm else (2.0, 0.5)
                for k, nm in enumerate(names):
                    t = k * (seg + hold)
                    p0 = min(pts, key=lambda q: abs(q[0] - t))
                    keys.append((nm, p0[1:]))
            else:                                         # 그 밖의 동작 → 경로를 오차 tol° 안에서 따라가는 최소한의 자세 (RDP, 2026-12-04)
                tol = {"fine": 3.0, "normal": 10.0, "rough": 20.0}.get(c.get("detail"), 10.0)

                def rdp(P):
                    return [k for k, _ in keyframes(P, tol)]

                MOUNT_BOT = {"robot1": "jetcobot_aa85", "robot2": "jetcobot_aab4"}   # kitchen_table_wok_v3·v4 자리 → 로봇
                hm = re.search(r"jetcobot_\w+", str(m.get("robot", "")))
                main_bot = hm.group(0) if hm else MOUNT_BOT.get(m.get("mount"), "")
                tracks = [(main_bot, pts)]
                pa = m.get("partner")                     # 두 로봇 동작: 짝 로봇 궤적도 같이 (2026-12-04)
                if isinstance(pa, dict) and pa.get("points"):
                    ppts = []
                    for p in pa["points"]:
                        tt = p["time_from_start"]
                        sec = tt["sec"] + tt["nanosec"] * 1e-9 if isinstance(tt, dict) else float(tt)
                        ppts.append([round(sec, 4)] + [round(math.degrees(r), 2) for r in p["positions"]])
                    tracks.append((pa.get("robot") or MOUNT_BOT.get(pa.get("mount"), ""), ppts))
                short = mname if len(mname) <= 14 else mname[:14].rstrip() + "…"   # 이름이 길면 줄임
                both = len(tracks) > 1
                ev = []                                   # (시각, 로봇 순서, 이름, 각도, 로봇)
                for r, (bot, P) in enumerate(tracks):
                    tag = f" {shortname(bot)}" if both and bot else ""
                    ev += [(P[i][0], r, f"{short}{tag} {j + 1}", P[i][1:], bot) for j, i in enumerate(rdp(P))]
                ev.sort(key=lambda e: (e[0], e[1]))
                # 그리퍼 기록도 단계로 (2026-12-04): 그 로봇의 그 시각 직전 자세 바로 뒤에 (그리퍼 단계 = 바로 앞 자세의 로봇)
                gsrc = [(tracks[0][0], m.get("gripper") or [])]
                if len(tracks) > 1:
                    gsrc.append((tracks[1][0], pa.get("gripper") or []))
                for bot, gl in gsrc:
                    for tg, gv in sorted((float(x[0]), int(x[1])) for x in gl):
                        k = max([i for i, e in enumerate(ev) if e[4] == bot and e[0] <= tg + 1e-6] or
                                [next((i for i, e in enumerate(ev) if e[4] == bot), 0)])
                        while k + 1 < len(ev) and isinstance(ev[k + 1][3], dict) and ev[k + 1][4] == bot:
                            k += 1                       # 같은 자리 그리퍼 단계가 여러 개면 시각 순서대로
                        word = "닫기" if gv <= 10 else "열기" if gv >= 90 else str(gv)
                        ev.insert(k + 1, (tg, 0, f"{short}{' ' + shortname(bot) if both else ''} 그리퍼 {word} {tg:g}s", {"gripper": gv}, bot))
                keys = [(e[2], e[3]) for e in ev]
                step_bot = {e[2]: e[4] for e in ev if e[4]}
            step_bot = locals().get("step_bot") or {}
            step_grp = locals().get("step_grp") or {}
            step_spd = locals().get("step_spd") or {}
            ps = _jload(list_file(c.get("list")), [])
            have = {p["name"]: p for p in ps}
            added, same = [], []
            pos = len(ps)                                 # 새 자세를 넣을 자리: 바로 앞 단계 뒤 (이미 있는 자세 사이 순서 유지)
            for nm, ang in keys:
                grp = step_grp.get(nm) or mname
                gbot = step_bot.get(nm)           # 그룹: 저장할 때 그룹 그대로, 없으면 동작 이름
                if isinstance(ang, dict):                     # 그리퍼 단계
                    g = int(ang["gripper"])
                    if nm in have and have[nm].get("gripper") == g:
                        same.append(nm)
                        pos = ps.index(have[nm]) + 1
                        continue
                    base, n = nm, 2
                    while nm in have:
                        nm = f"{base} ({mname})" if n == 2 else f"{base} ({mname} {n})"
                        n += 1
                    p = {"name": nm, "gripper": g, "by": self.who().strip("[] ") or "서버 노트북",
                         "created": time.strftime("%Y-%m-%d %H:%M"), "from_motion": mname, "group": grp}
                    gb = gbot or next((q.get("robot") for q in reversed(ps[:pos]) if q.get("robot")), None)
                    if gb:
                        p["robot"] = gb
                    ps.insert(pos, p)
                    pos += 1
                    have[nm] = p
                    added.append(nm)
                    continue
                ang = [round(float(x), 2) for x in ang]
                if nm in have and "angles" in have[nm] and all(abs(a - b) < 0.05 for a, b in zip(have[nm]["angles"], ang)):
                    same.append(nm)                       # 같은 이름 · 같은 각도 자세가 이미 있음
                    pos = ps.index(have[nm]) + 1
                    continue
                base, n = nm, 2
                while nm in have:                         # 이름만 같고 각도가 다르면 '이름 (동작이름)' 으로
                    nm = f"{base} ({mname})" if n == 2 else f"{base} ({mname} {n})"
                    n += 1
                rb = step_bot.get(base if nm not in step_bot else nm) or m.get("robot", "")
                rb = (re.search(r"jetcobot_\w+", str(rb)) or re.search(r".*", str(rb))).group(0)   # '로봇2 (jetcobot_aab4)' → 'jetcobot_aab4'
                p = {"name": nm, "angles": ang, "robot": rb, "by": self.who().strip("[] ") or "서버 노트북",
                     "created": time.strftime("%Y-%m-%d %H:%M"), "from_motion": mname, "group": grp}
                if step_spd.get(base):
                    p["speed"] = step_spd[base]
                ps.insert(pos, p)
                pos += 1
                have[nm] = p
                added.append(nm)
            _jsave(list_file(c.get("list")), ps)
            log(f"{who}자세 불러옴: {mname} → {len(added)}개" + (f" ({', '.join(added)})" if added else "")
                + (f", 이미 있음 {', '.join(same)}" if same else ""), "ok")
            return {"added": added, "same": same}
        elif path == "/api/timeline/save":              # 타임라인 저장 (2026-12-04): {"name", "tracks": {로봇: {"keys": [{t, d, name, angles}], "grips": [[t, 값]]}}}
            name = (c.get("name") or "").strip()
            if not name:
                raise ValueError("타임라인 이름을 적어 주세요.")
            tracks = {}
            for bot, tr in (c.get("tracks") or {}).items():
                if bot not in TL_MOUNT:
                    raise ValueError(f"타임라인에 쓸 수 없는 로봇: {bot}")
                keys = [{"t": round(float(k["t"]), 2), "d": round(float(k.get("d", 2.0)), 2), "name": str(k.get("name", ""))[:60],
                         "angles": nums(k["angles"], ANGLE_MIN, ANGLE_MAX, "각도"),
                         **({"seq": [[round(float(p[0]), 3), nums(p[1], ANGLE_MIN, ANGLE_MAX, "각도")] for p in k["seq"]]} if k.get("seq") else {})}
                        for k in tr.get("keys", [])]
                grips = [[round(float(g[0]), 2), max(0, min(100, int(g[1])))] for g in tr.get("grips", [])]
                tracks[bot] = {"keys": sorted(keys, key=lambda k: k["t"]), "grips": sorted(grips)}
            tls = [x for x in _jload(TIMELINES_FILE, []) if x.get("name") != name]
            tls.append({"name": name, "tracks": tracks, "by": self.who().strip("[] ") or "서버 노트북",
                        "updated": time.strftime("%Y-%m-%d %H:%M")})
            _jsave(TIMELINES_FILE, tls)
            return {"name": name}
        elif path == "/api/timeline/delete":
            tls = _jload(TIMELINES_FILE, [])
            _jsave(TIMELINES_FILE, [x for x in tls if x.get("name") != c.get("name")])
            log(f"{who}타임라인 지움: {c.get('name')}", "info")
            return {}
        elif path == "/api/motion/to_timeline":            # 애니메이션 → 타임라인 (2026-12-04): 로봇마다 멈춘 곳·꺾이는 곳을 시각 그대로
            m, pts = ml.load(mfile(c["file"]))
            if isinstance(m.get("timeline"), dict) and m["timeline"]:   # 타임라인에서 만든 애니메이션 → 그때 타임라인 그대로
                return {"name": m.get("name", ""), "tracks": m["timeline"], "exact": True}
            tol = {"fine": 3.0, "normal": 10.0, "rough": 20.0}.get(c.get("detail"), 10.0)
            hm = re.search(r"jetcobot_\w+", str(m.get("robot", "")))
            main_bot = hm.group(0) if hm else TL_BOT.get(m.get("mount"), "jetcobot_aab4")
            tracks = {main_bot: (pts, m.get("gripper") or [])}
            pa = m.get("partner")
            if isinstance(pa, dict) and pa.get("points"):
                ppts = []
                for p in pa["points"]:
                    tt = p["time_from_start"]
                    sec = tt["sec"] + tt["nanosec"] * 1e-9 if isinstance(tt, dict) else float(tt)
                    ppts.append([round(sec, 4)] + [round(math.degrees(r), 2) for r in p["positions"]])
                hb = re.search(r"jetcobot_\w+", str(pa.get("robot", "")))
                tracks[hb.group(0) if hb else TL_BOT.get(pa.get("mount"), "jetcobot_aa85")] = (ppts, pa.get("gripper") or [])
            out = {}
            for bot, (P, gl) in tracks.items():
                if len(P) < 2:
                    continue
                kf = keyframes(P, tol, cap=60)
                out[bot] = {"keys": [{"t": round(P[k][0], 2), "d": round(max(0.05, P[k][0] - P[d][0]), 2) if j else 2.0,
                                      "name": f"자세 {j + 1}", "angles": [round(x, 2) for x in P[k][1:]]} for j, (k, d) in enumerate(kf)],
                            "grips": [[round(float(g[0]), 2), int(g[1])] for g in gl]}
            return {"name": m.get("name", ""), "tracks": out}
        elif path == "/api/motion/from_timeline":          # 타임라인 → 애니메이션 (2026-12-04): 로봇마다 자기 시간대로 동시에 움직임
            name = (c.get("name") or "").strip()
            if not name:
                raise ValueError("애니메이션 이름을 적어 주세요.")
            dl = bool(c.get("download"))
            ow = bool(c.get("overwrite"))
            if not dl and not ow and os.path.exists(os.path.join(ml.MOTION_DIR, ml.slug(name) + ".json")):
                raise ValueError("같은 이름의 애니메이션이 있습니다.")
            tr = {b: t for b, t in (c.get("tracks") or {}).items() if t.get("keys")}
            if not tr:
                raise ValueError("타임라인에 자세가 없어요.")
            if any(b not in TL_MOUNT for b in tr):
                raise ValueError("타임라인에 쓸 수 없는 로봇이 있어요.")
            if len(tr) == 2 and len({TL_MOUNT[b] for b in tr}) < 2:
                raise ValueError("두 로봇이 같은 자리(로봇1/로봇2)예요.")
            if len(tr) > 2:
                raise ValueError("두 대까지 함께 저장할 수 있어요.")
            hold = max(0.0, min(10.0, float(c.get("hold", 0.5))))
            T = max(max(_tl_kend(k) for k in t["keys"]) for t in tr.values())
            T = max([T] + [float(g[0]) + 1.0 for t in tr.values() for g in t.get("grips", [])]) + hold
            bots = sorted(tr, key=lambda b: TL_MOUNT[b] != "robot2")     # 웍 로봇(로봇2 자리)이 주 동작
            P = {b: _tl_sample(tr[b]["keys"], T) for b in bots}
            for b in bots:
                ml._check_limits(P[b])
            G = {b: [[round(float(g[0]), 2), max(0, min(100, int(g[1])))] for g in sorted(tr[b].get("grips", []))] for b in bots}
            main = bots[0]
            extra = {"scene": "kitchen_table_wok_v4", "mount": TL_MOUNT[main], "timeline": {b: tr[b] for b in bots}}
            if G[main]:
                extra["gripper"] = G[main]
            if len(bots) == 2:
                o = bots[1]
                extra["partner"] = {"mount": TL_MOUNT[o], "robot": o,
                                    "points": [{"positions": [round(math.radians(v), 5) for v in q[1:]],
                                                "time_from_start": {"sec": int(q[0]), "nanosec": int(round((q[0] - int(q[0])) * 1e9))}} for q in P[o]]}
                if G[o]:
                    extra["partner"]["gripper"] = G[o]
            import tempfile, shutil
            tmpd = tempfile.mkdtemp(prefix="motion_dl_") if dl else None
            nk = sum(len(tr[b]["keys"]) for b in bots)
            ml.save(name, P[main], robot=main, made_by="타임라인: " + (c.get("timeline") or name),
                    status="시험", author=self.who().strip("[] ") or "서버 노트북",
                    notes=("협동 동작 (" + " + ".join(bots) + ", 협동 재생으로 같이 시작). " if len(bots) == 2 else "")
                          + f"타임라인에서 만듦: 자세 {nk}개, {T:.1f}초, 로봇마다 자기 시간대로 동시에 움직임. 충돌 검사 없음 — 3D 미리보기로 먼저 확인",
                    play_hint={"speed": 50, "lead": 0.12, "hz": 30}, extra=extra, out_dir=tmpd, overwrite=ow)
            if dl:
                f = os.path.join(tmpd, ml.slug(name) + ".json")
                txt = open(f, encoding="utf-8").read()
                shutil.rmtree(tmpd, ignore_errors=True)
                return {"file": ml.slug(name) + ".json", "content": txt}
            log(f"{who}저장했습니다: {name} (타임라인, " + "+".join(shortname(b) for b in bots) + f", {T:.1f}초)", "ok")
            if os.path.basename(str(c.get("list") or "")) != ml.slug(name) + ".json":   # 다른 목록에서 새로 저장 → 그 애니메이션 목록 새로 (2026-12-09)
                list_stale(ml.slug(name) + ".json")
            return {"coop": len(bots) == 2, "file": ml.slug(name) + ".json"}
        elif path == "/api/motion/update":                 # 이름·상태·메모 고치기 (파일 이름은 그대로)
            p = mfile(c["file"])
            m = json.load(open(p, encoding="utf-8"))
            old = m.get("name", "")
            if "name" in c:
                nm = " ".join(str(c["name"]).split())[:120]
                if not nm:
                    raise ValueError("동작 이름이 비었습니다.")
                m["name"] = nm
            for k in ("status", "notes"):
                if k in c:
                    m[k] = c[k]
            json.dump(m, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
            from make_index import make_index
            make_index(quiet=True)
            log(f"{who}고침: " + (f"{old} → 이름 '{m['name']}'" if m["name"] != old else f"{m['name']} 메모"), "ok")
        else:
            raise ValueError("모르는 요청: " + path)


def main():
    find_team_key()
    try:
        from register_robot import sync_lists
        sync_lists(log=log)                   # 테스트 도구에서 추가한 로봇도 메뉴에
    except Exception as e:
        log(f"로봇 목록 합치기 실패: {e}", "err")
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), H)
    url = f"http://127.0.0.1:{PORT}/"
    print("젯코봇 도구:", url, flush=True)
    for x in lan_urls():
        print(f"  팀원 노트북에서: {x['url']}  ({x['dev']})  접속 코드: {access_code()}", flush=True)
    log("젯코봇 도구 시작")
    if "--no-browser" not in sys.argv:
        threading.Timer(0.5, lambda: subprocess.Popen(["xdg-open", url], stdout=subprocess.DEVNULL,
                                                      stderr=subprocess.DEVNULL)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        RVIZ.stop()
        for r in list(ROBOTS.values()):
            r.stop_link()


if __name__ == "__main__":
    main()
