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
        find_team_key()
        self.want = True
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
                self.log("로봇 쪽 프로그램 시작 → 로봇 연결", "ok")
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
                if len(pts) >= 2 and self.rec_name:
                    try:
                        ml.save(self.rec_name, pts, robot=self.rec_meta.get("robot", self.host),
                                made_by="손으로 따기 (젯코봇 도구)", status="시험",
                                author=self.rec_meta.get("author", ""), notes=self.rec_meta.get("notes", ""),
                                play_hint={"speed": 50, "lead": 0.12, "hz": 30})
                        self.log(f"저장했습니다: {self.rec_name} ({len(pts)}점)", "ok")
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
        return [{"host": h, "link": r.linked(), "connected": r.connected, "busy": r.busy, "play_result": r.play_result} for h, r in ROBOTS.items()]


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
    return {"mount": pa["mount"], "points": pts[::step] + ([pts[-1]] if pts and (len(pts) - 1) % step else [])} if pts else None


def motions():
    out = []
    for i, p in enumerate(ml._files(), 1):
        m, pts = ml.load(p)
        step = max(1, len(pts) // 300)
        out.append({"no": i, "file": os.path.basename(p), "name": m["name"], "status": m.get("status", ""),
                    "robot": m.get("robot", ""), "made_by": m.get("made_by", ""), "author": m.get("author", ""),
                    "created": m.get("created", ""), "notes": m.get("notes", ""), "hint": m.get("play_hint", {}),
                    "dur": pts[-1][0], "n": len(pts), "scene": m.get("scene", ""), "mount": m.get("mount", ""), "points": pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else []),
                    "partner": _partner(m, step),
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
POSES_FILE = os.path.join(ROOT, "poses.json")                 # 팀 공용 '자세 기록'


def _jload(p, default):
    try:
        return json.load(open(p, encoding="utf-8"))
    except Exception:
        return default


def _jsave(p, obj):
    tmp = p + ".tmp"
    json.dump(obj, open(tmp, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    os.replace(tmp, p)


def front_pose(host):
    d = {**FRONT_DEFAULT, **_jload(FRONT_FILE, {})}
    return d.get(host, [0, 0, 0, 0, 0, 0])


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
        if u.path.startswith(("/vendor/", "/model/", "/viewer3d.js")):   # 브라우저 3D 뷰어용 파일
            from urllib.parse import unquote
            rel = unquote(u.path)
            if rel == "/viewer3d.js":
                base, sub = HERE, "viewer3d.js"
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
        elif u.path == "/api/poses":
            self._json(_jload(POSES_FILE, []))
        elif u.path == "/api/motions":
            self._json(motions())
        elif u.path == "/api/status":
            q = parse_qs(u.query)
            since = int(q.get("since", ["0"])[0] or 0)
            with LOG_LOCK:
                lg = [x for x in LOG if x[0] >= since]
            self._json({"robot": robot(q.get("host", [""])[0]).state(), "fleet": fleet(),
                        "rviz": RVIZ.running(), "log": lg, "sync": sync_state(), "robots": robots(),
                        "local": self.client_address[0] in LOCAL, "scenes": scenes(), "urls": lan_urls(),
                        "code": access_code() if self.client_address[0] in LOCAL else "",
                        "key": os.path.exists(os.path.join(TEAM, "id_team"))})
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
        elif path == "/api/pose/save":
            name = (c.get("name") or "").strip()
            if not name:
                raise ValueError("자세 이름을 적어 주세요.")
            v = nums(c.get("values"), ANGLE_MIN, ANGLE_MAX, "관절 각도")
            ps = [p for p in _jload(POSES_FILE, []) if p["name"] != name]
            ps.append({"name": name, "angles": v, "robot": R.host, "by": self.who().strip("[] ") or "서버 노트북",
                       "created": time.strftime("%Y-%m-%d %H:%M")})
            _jsave(POSES_FILE, ps)
            log(f"{who}자세 저장: {name} {v}", "ok")
        elif path == "/api/motion/from_poses":          # 자세 기록 여러 개 → 부드럽게 이은 동작 파일
            name = (c.get("name") or "").strip()
            if not name:
                raise ValueError("동작 이름을 적어 주세요.")
            if os.path.exists(os.path.join(ml.MOTION_DIR, ml.slug(name) + ".json")):
                raise ValueError("같은 이름의 동작이 있습니다.")
            allp = {p["name"]: p for p in _jload(POSES_FILE, [])}
            seq = [allp[n] for n in c.get("poses", []) if n in allp]
            if len(seq) < 2:
                raise ValueError("자세를 2개 이상 골라 주세요.")
            seg = max(0.3, min(30.0, float(c.get("seg", 2.0))))
            hold = max(0.0, min(10.0, float(c.get("hold", 0.5))))
            dt, t, pts = 0.05, 0.0, []
            pts.append([0.0] + seq[0]["angles"])
            for a0, a1 in zip(seq, seq[1:]):
                if hold:
                    t += hold
                    pts.append([round(t, 3)] + a0["angles"])
                n = max(2, int(round(seg / dt)))
                for k in range(1, n + 1):                 # 처음·끝이 부드러운 (코사인) 보간
                    f = 0.5 - 0.5 * __import__("math").cos(__import__("math").pi * k / n)
                    pts.append([round(t + seg * k / n, 3)] + [round(x + (y - x) * f, 2) for x, y in zip(a0["angles"], a1["angles"])])
                t += seg
            if hold:
                pts.append([round(t + hold, 3)] + seq[-1]["angles"])
            host = seq[0].get("robot", "") or R.host
            where = {"jetcobot_aab4": ("kitchen_table_wok_v2", "robot2"), "jetcobot_aa1f": ("kitchen_table_wok_v2", "robot1")}.get(host)
            extra = {"scene": where[0], "mount": where[1]} if where else {}
            ml.save(name, pts, robot=host, made_by="자세 이어 만들기: " + " → ".join(p["name"] for p in seq),
                    status="시험", author=self.who().strip("[] ") or "서버 노트북",
                    notes=f"자세 사이 {seg}초, 머무름 {hold}초", play_hint={"speed": 50, "lead": 0.12, "hz": 30}, extra=extra)
            log(f"{who}저장했습니다: {name} (자세 {len(seq)}개 → 동작 {pts[-1][0]:.1f}초)", "ok")
        elif path == "/api/pose/delete":
            ps = _jload(POSES_FILE, [])
            _jsave(POSES_FILE, [p for p in ps if p["name"] != c.get("name")])
            log(f"{who}자세 지움: {c.get('name')}", "ok")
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
        elif path == "/api/robot/disconnect":
            R.stop_link()
            log(who + "연결 끊는 중…")
        elif path == "/api/robot/stop":                  # 비상 정지: all 이면 연결된 모든 로봇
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
            for r, p, g in rs:
                r.armed, r.failed, r.busy, r.play_result = False, False, "협동 재생", ""
                r.send(cmd="play_traj", points=p, speed=speed, mode="lead", lead=float(hint.get("lead", 0.12)),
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
                                for r2, _ in rs:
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
            log(f"{who}협동 재생 준비: {c['file']} (로봇1 {hosts.get('robot1')}, 로봇2 {hosts.get('robot2')}, 속도 {speed}, ×{rate}) — 두 로봇이 시작 자세로 이동", "send")
        elif path == "/api/robot/record_start":
            if not R.connected:
                raise RuntimeError(f"먼저 {R.host} 를 연결하세요.")
            name = (c.get("name") or "").strip()
            if not name:
                raise ValueError("동작 이름을 적어 주세요.")
            if os.path.exists(os.path.join(ml.MOTION_DIR, ml.slug(name) + ".json")):
                raise ValueError("같은 이름의 동작이 있습니다.")
            R.rec_name, R.rec_meta = name, {"author": c.get("author", ""), "notes": c.get("notes", ""),
                                                   "robot": R.host}
            R.busy = "녹화 중"
            R.send(cmd="record", interval=0.1, release=True)
            log(f"{who}● 손으로 따기 시작: {name} — 3초 뒤부터 기록, 끝나면 '녹화 끝'", "send")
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
            g = os.path.join(ROOT, "graphs", os.path.splitext(os.path.basename(src))[0] + ".png")
            if os.path.exists(g):
                os.remove(g)
            from make_index import make_index
            make_index(quiet=True)
            log(f"{who}지움 (휴지통으로): {name}", "ok")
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
