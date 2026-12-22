"""One local monitor for up to three independently calibrated USB camera views."""
import hashlib
import json
import math
import os
import re
import tempfile
import threading
import time
from contextlib import asynccontextmanager, ExitStack
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse
from pydantic import BaseModel, Field

# Bound at import: tests (and tools) may replace the module's `time` to control the monotonic clock.
WALL_CLOCK = time.time


class Selection(BaseModel):
    primary: str
    secondary: str | None = None
    tertiary: str | None = Field(default=None, exclude_if=lambda value: value is None)
    preview: Literal["primary", "both", "all"] = "primary"  # "both" is the saved two-view setting

    @property
    def slots(self):
        return [(slot, camera) for slot, camera in
                (("A", self.primary), ("B", self.secondary), ("C", self.tertiary)) if camera is not None]

    @property
    def ids(self):
        return [camera for _, camera in self.slots]


def save_json(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    temp.replace(path)


NUMBERED_SEAT = re.compile(r"\s*좌석\s*([0-9]+)\s*-\s*([0-9]+)\s*")  # 좌석 n-m belongs to table n


def table_status(statuses):
    """One occupied seat occupies the table; it is empty only when every seat is."""
    if "OCCUPIED" in statuses:
        return "OCCUPIED"
    if statuses and all(s == "AVAILABLE" for s in statuses):
        return "AVAILABLE"
    return "UNKNOWN"


def shared_tables(views, *, seat_voting=False):
    """Match physical seats by name first, then combine the seats of each table."""
    by_camera = []
    for view in views:
        observed = {}
        for seat in view["seats"]:
            name = seat["name"].strip()
            status = seat["status"] if view["live"] else "UNKNOWN"
            if name in observed:
                status = "OCCUPIED" if "OCCUPIED" in (observed[name], status) else "UNKNOWN"
            observed[name] = status
        by_camera.append(observed)
    if not by_camera:
        return []
    required = min(2, len(views)) if seat_voting else len(views)
    names = sorted(set().union(*by_camera))
    groups = {}
    for name in names:
        match = re.fullmatch(r"(.+?)\s*[-/]\s*(?:좌석|seat)\s*.+", name, re.IGNORECASE)
        numbered = NUMBERED_SEAT.fullmatch(name)
        table = f"테이블 {int(numbered[1])}" if numbered else match[1].strip() if match else name
        groups.setdefault(table, []).append(name)
    result = []
    for table, members in groups.items():
        matched = [n for n in members if sum(n in camera for camera in by_camera) >= required]
        if not matched:
            continue
        votes = []
        if seat_voting:
            for seat in members:
                # An offline, pending or unmapped camera supplies no confirmed vote.
                states = {view["slot"]: (camera.get(seat, "UNMAPPED") if view["live"] else "OFFLINE")
                          for camera, view in zip(by_camera, views)}
                occupied = sum(value == "OCCUPIED" for value in states.values())
                available = sum(value == "AVAILABLE" for value in states.values())
                if occupied >= required:
                    decision = "OCCUPIED"
                elif available >= required:
                    decision = "AVAILABLE"
                else:
                    decision = "UNKNOWN"
                votes.append(dict(seat=seat, cameras=states, occupied=occupied, available=available,
                                  required=required, status=decision))
            statuses = [vote["status"] for vote in votes]
        else:
            statuses = [camera.get(n, "UNKNOWN") for n in members for camera in by_camera]
        item = dict(name=table, seats=matched, status=table_status(statuses))
        if seat_voting:
            item["votes"] = votes
        result.append(item)
    return result


@dataclass
class Vacancy:
    used: bool = False
    elapsed: float = 0
    last: float | None = None
    previous: str = "UNKNOWN"
    paused_since: float | None = None

    def update(self, status, now):
        # Count only adjacent, fresh empty observations in the same absence.
        if self.last is not None and now - self.last >= 1:
            self.previous = "UNKNOWN"
            if self.paused_since is None:
                self.paused_since = self.last
        if self.paused_since is not None and now - self.paused_since >= 30:
            self.elapsed = 0
        if status == "OCCUPIED":
            self.used, self.elapsed, self.paused_since = True, 0, None
        elif status == "AVAILABLE":
            if self.used and self.previous == "AVAILABLE":
                self.elapsed += now - self.last
            self.paused_since = None
        elif self.paused_since is None:
            self.paused_since = now
        self.last, self.previous = now, status
        remaining = max(0, math.ceil(300 - self.elapsed)) if self.used and status != "OCCUPIED" else None
        return dict(remaining=remaining, cleanable=remaining == 0 and status == "AVAILABLE")


class CameraDashboard:
    def __init__(self, devices, config_path, report_path, *, default_id, discover=None, seat_voting=False):
        self.devices = devices
        self.config_path, self.report_path = config_path, report_path
        self.selection = Selection(primary=default_id)
        if config_path.exists():
            self.selection = Selection.model_validate_json(config_path.read_text())
        self.lock = threading.RLock()
        self.scan_lock = threading.Lock()
        self.discover = discover
        self.seat_voting = seat_voting
        self.present = set(devices)
        self.workers = {}
        self.timers = {}
        self.signature = None

    def settings(self):
        with self.lock:
            return dict(selection=self.selection.model_dump(), seat_voting=self.seat_voting,
                        cameras=[d["info"] for i,d in self.devices.items() if i in self.present])

    def rescan(self):
        if self.discover:
            with self.scan_lock:
                cameras, build = self.discover()
                with self.lock:
                    self.present = {cam["id"] for cam in cameras}
                    for cam in cameras:
                        i = cam["id"]
                        if i not in self.workers:
                            self.devices[i] = build(cam)
                        else:
                            self.devices[i]["info"]["index"] = cam["index"]
                    self.select(self.selection, startup=True)
        return self.settings()

    def select(self, choice, *, startup=False):
        ids = choice.ids
        if len(set(ids)) != len(ids):
            raise HTTPException(422, "각 카메라에 서로 다른 웹캠을 선택하세요.")
        with self.lock:
            if not startup and any(i not in self.present for i in ids):
                raise HTTPException(422, "연결된 웹캠을 선택하세요.")
            wanted = set(ids) & self.present
            departing = [i for i in self.workers if i not in wanted]
            added = []
            def start(i):
                stack = ExitStack()
                stack.enter_context(self.devices[i]["capture"]())
                self.workers[i] = stack

            # A replacement webcam must fit the same three USB/GPU capture slots.
            for i in departing:
                self.workers.pop(i).close()
            try:
                for i in ids:
                    if i in wanted and i not in self.workers:
                        start(i)
                        added.append(i)
                if not startup:
                    save_json(self.config_path, choice.model_dump())
            except Exception:
                for i in reversed(added):
                    self.workers.pop(i).close()
                for i in departing:
                    if i in self.present:
                        try:
                            start(i)
                        except Exception as error:
                            print(f"카메라 {i} 복구 실패: {error}", flush=True)
                raise
            self.selection = choice
            return self.settings()

    def status(self):
        with self.lock:
            # Wall-clock moment this report starts to be built, taken *before* the seat ages are read: the ages
            # below are measured at or after it, so (generated_at - age) never claims a frame newer than it was.
            generated_at = WALL_CLOCK()
            views = []
            for slot, i in self.selection.slots:
                view = self.devices[i]["status"]() if i in self.devices else dict(live=False, seats=[], revision=None)
                views.append(dict(id=i, slot=slot, **view))
            signature = sorted((v["id"], v["revision"]) for v in views)
            if signature != self.signature:
                self.timers.clear()
                self.signature = signature
            tables = shared_tables(views, seat_voting=self.seat_voting)
            active = {}
            now = time.monotonic()
            for table in tables:
                timer = self.timers.get(table["name"]) or Vacancy()
                if len(views) >= 2:
                    table.update(timer.update(table["status"], now))
                else:
                    table.update(remaining=None, cleanable=False)
                active[table["name"]] = timer
            self.timers = active
            return dict(observed_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"), generated_at=generated_at, cameras=views, tables=tables,
                        preview=self.selection.preview, seat_voting=self.seat_voting)

    def stop(self):
        with self.lock:
            for stack in self.workers.values():
                stack.close()
            self.workers.clear()


def dashboard_app(board, *, history_path=None):
    @asynccontextmanager
    async def lifespan(app):
        board.select(board.selection, startup=True)
        stop = threading.Event()

        def observe():
            next_report = 0
            history = history_path
            while not stop.is_set():
                summary = board.status()
                now = time.monotonic()
                if now >= next_report:
                    try:
                        primary = summary["cameras"][0]
                        save_json(board.report_path, dict(**summary, live=primary["live"], seats=primary["seats"]))
                        next_report = now + 1
                    except OSError as error:
                        print(f"좌석 상태 기록 실패: {error}", flush=True)
                        next_report = now + 60
                    if history:
                        try:
                            views = [dict(id=c["id"], slot=c["slot"], live=c["live"]) for c in summary["cameras"]]
                            row = dict(time=time.time(), cameras=views, tables=summary["tables"],
                                       observed_at=summary["observed_at"], preview=summary["preview"])
                            with history.open("a", encoding="utf-8") as stream:
                                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
                        except OSError as error:
                            print(f"테이블 이력 저장 중단: {error}", flush=True)
                            history = None
                stop.wait(.2)

        thread = threading.Thread(target=observe, daemon=True)
        thread.start()
        try:
            yield
        finally:
            stop.set()
            thread.join()
            board.stop()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None)

    @app.get("/")
    @app.get("/live")
    @app.get("/setup")
    def page():
        return FileResponse(Path(__file__).with_name("camera_dashboard.html"), headers={"Cache-Control":"no-store"})

    if board.seat_voting:  # project mode: the Lab calibration page of camera A
        @app.get("/setup/lab")
        def lab_tab(request: Request):
            return RedirectResponse(request.scope["root_path"] + "/camera/" + board.selection.primary + "/compare",
                                    status_code=307)

    @app.get("/api/cameras")
    def cameras():
        return board.settings()

    @app.put("/api/cameras")
    def select(choice: Selection):
        return board.select(choice)

    @app.post("/api/cameras/rescan")
    def rescan():
        return board.rescan()

    @app.get("/api/monitor")
    def monitor(nonce: str | None = None):
        report = board.status()
        # Echo of the caller's token: proves this report was built after that request was made, whatever caches
        # or proxies sit in between and without any clock. The seat ages in it are measured when it is built.
        if nonce is not None:
            report["request_nonce"] = nonce[:64]
        return JSONResponse(report, headers={"Cache-Control":"no-store"})

    # Keep the original project's single-view operator API pointing at camera A.
    @app.api_route("/api/{rest:path}", methods=["GET","POST","PUT","PATCH","DELETE"])
    def primary_api(rest: str, request: Request):
        target = request.scope["root_path"] + "/camera/" + board.selection.primary + "/api/" + rest
        if request.url.query:
            target += "?" + request.url.query
        return RedirectResponse(target, status_code=307)

    async def selected_camera(scope, receive, send):
        camera_id = scope["path_params"]["camera_id"]
        if camera_id not in board.workers:
            if scope["type"] == "websocket":
                await send({"type":"websocket.close","code":1008})
            else:
                await JSONResponse({"detail":"Table Setup에서 먼저 이 카메라를 선택하세요."}, 409)(scope,receive,send)
            return
        await board.devices[camera_id]["editor"](scope,receive,send)

    app.mount("/camera/{camera_id}",selected_camera)
    return app


def usb_dashboard(report, session, path, report_name, build, *, seat_voting=False):
    from camera_probe import camera_history, inventory

    cameras = report.get("cameras") or [report["selected"]]
    cached = {(c.get("reported_identity", c.get("identity")), c.get("port_identity")):c for c in cameras}

    def discover():
        known = camera_history(session / "hardware.json")
        known.update(cached)
        latest = inventory(known, cached)
        for cam in latest["cameras"]:
            cached[(cam["reported_identity"],cam["port_identity"])] = cam
        save_json(session / "hardware-rescan.json", latest)
        return latest["cameras"], build

    return CameraDashboard({c["id"]:build(c) for c in cameras}, path, session / report_name,
                           default_id=report["selected"]["id"], discover=discover, seat_voting=seat_voting)


C920_PRESET = Path(__file__).resolve().parents[1] / "presets" / "c920_1920x1080"


# Existing installations predate the version marker. Keep their local edits
# until the team publishes a preset different from the original PR #26.
LEGACY_C920 = "f107135f205c9aa01a6d234199f60fc7e86da36960e1375bf304eea4856f00e5"
PRESET_MARKER = ".c920-preset"


def c920_files():
    names = ["tables.json", "compare/settings.json"]
    for number in range(1, 17):
        names.extend([f"{number}.npz", f"compare/reference/{number}.npz"])
    if not all((C920_PRESET / name).is_file() for name in names):
        raise ValueError("C920 기본 좌석 설정 또는 Lab 기준 사진이 누락되었습니다.")
    files = {}
    digest = hashlib.sha256()
    for name in sorted(names):
        files[name] = (C920_PRESET / name).read_bytes()
        digest.update(name.encode() + b"\0")
        digest.update(hashlib.sha256(files[name]).digest())
    return files, digest.hexdigest()


def initialize_c920(camera, directory):
    """Refresh only on a team preset change, preserving a complete local backup."""
    from compare_mode import load_reference, load_settings
    from project_mode import SeatMonitor

    if not re.search(r"\bC920\b", camera["name"], re.IGNORECASE):
        return
    if tuple(camera["mode"]["actual"][1:3]) != (1920, 1080):
        print(f'{camera["id"]} 기본 좌석 설정은 C920 1920x1080에서만 적용됩니다.')
        return
    files, version = c920_files()
    existing = directory.exists() and any(directory.iterdir())
    if existing:
        marker = directory / PRESET_MARKER
        previous = marker.read_text().strip() if marker.exists() else LEGACY_C920
        if previous == version:
            return

    directory.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=directory.parent) as staging:
        ready = Path(staging) / "layout"
        (ready / "compare/reference").mkdir(parents=True)
        for name, data in files.items():
            (ready / name).write_bytes(data)
        monitor = SeatMonitor(ready, (1920, 1080))
        load_settings(ready / "compare")
        if any(load_reference(ready / "compare", seat) is None for seat in monitor.seats.values()):
            raise ValueError("C920 좌석 영역과 Lab 빈 기준이 일치하지 않습니다.")
        (ready / PRESET_MARKER).write_text(version)
        if existing:
            backup = directory.with_name(f"{directory.name}.backup-{time.time_ns()}")
            directory.rename(backup)
            print(f"C920 이전 설정 백업: {backup}")
        try:
            ready.rename(directory)
        except OSError:
            if existing:
                backup.rename(directory)
            raise
    print(f"C920 기본 좌석 16개를 적용했습니다. 좌석 위치와 빈 기준을 확인하세요. {directory}")


def make_project_dashboard(report, directory, session):
    from functools import partial
    from project_mode import SeatMonitor, camera_source, capture_frames, create_app

    def build(cam):
        _, w, h, _ = cam["mode"]["actual"]
        camera_dir = directory / cam["id"] / f"{w}x{h}"
        initialize_c920(cam, camera_dir)
        monitor = SeatMonitor(camera_dir, (w,h),
                              float(os.environ.get("LAB_LEAVE_SECONDS", "12")),
                              enter_seconds=float(os.environ.get("LAB_ENTER_SECONDS", "4")),
                              recording_dir=session/"seat-recordings"/cam["id"], camera_id=cam["id"])
        source = partial(camera_source, cam)
        return dict(info=dict(id=cam["id"], name=cam["name"], index=cam["index"],
                                            port=cam.get("usb_port",""), size=[w,h]), status=monitor.status,
                                  capture=partial(capture_frames, monitor, source), editor=create_app(monitor, source))
    board = usb_dashboard(report,session,directory / "cameras.json","seat-status.json",build,seat_voting=True)
    return dashboard_app(board, history_path=session / "table-status-history.jsonl")
