"""Trial tabs for the alternative occupancy methods.

Everything here is read-only towards the RGB baseline: it shares the seat outlines,
the confirmation times and the anchor check, and keeps its own references,
settings, states and timers. Its results are never part of /api/monitor, so the
Live Monitor and occupancy_sender.py only ever see the RGB baseline.
"""
import base64
import json
import shutil
import threading
import time
from pathlib import Path
from typing import Literal

import cv2
import numpy as np
import psutil
from fastapi import HTTPException
from pydantic import BaseModel, Field

import algorithms
from camera_dashboard import NUMBERED_SEAT, table_status

INTERVAL = 0.33          # seconds between live computations of one method
STALE_AFTER = 2.0        # a longer pause restarts that method's timers
RECORD_INTERVAL = 0.2    # 5 frames per second
MAX_RECORD_SECONDS = 600
CONDITIONS = ("조명 변화", "국소 그림자", "작은 물체", "비슷한 색 물체", "정지한 점유물",
              "AMR 통과·정차", "의자 미세 이동", "점유물 제거", "기타")


class Thresholds(BaseModel, extra="forbid"):
    cell_threshold: float = Field(gt=0, le=1, allow_inf_nan=False)
    empty_max: float = Field(ge=0, lt=100, allow_inf_nan=False)
    occupied_min: float = Field(gt=0, le=100, allow_inf_nan=False)


class VariantSettings(BaseModel, extra="forbid"):
    resolution: Literal["64", "128", "original"] = "128"
    anchors: bool = True
    brightness_weight: float = Field(default=0.2, ge=0, le=1, allow_inf_nan=False)
    common: Thresholds
    seats: dict[int, Thresholds] = {}

    def thresholds(self, seat_id):
        return self.seats.get(seat_id, self.common)


class RecordingStart(BaseModel, extra="forbid"):
    purpose: Literal["calibration", "evaluation"]
    condition: str
    occupied: list[int] = []


def default_settings(variant):
    return VariantSettings(common=Thresholds(cell_threshold=algorithms.CELL_THRESHOLDS[variant],
                                             empty_max=5, occupied_min=15))


def load_settings(directory):
    path = Path(directory) / "settings.json"
    saved = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    return {v: VariantSettings.model_validate(saved[v]) if v in saved else default_settings(v)
            for v in algorithms.VARIANTS}


def seat_mask(seat):
    if seat.source_mask is not None:
        return seat.source_mask
    x0, y0, x1, y1 = seat.rect
    return np.full((y1 - y0, x1 - x0), 255, np.uint8)


def seat_crop(seat, frame):
    x0, y0, x1, y1 = seat.rect
    return frame[y0:y1, x0:x1]


def load_reference(directory, seat):
    """The saved empty crop, or None if missing or taken for a different outline."""
    path = Path(directory) / "reference" / f"{seat.number}.npz"
    if not path.exists():
        return None
    with np.load(path, allow_pickle=False) as data:
        polygon = data["polygon"].tolist()
        if tuple(data["rect"].tolist()) != tuple(seat.rect) or polygon != [list(p) for p in seat.polygon or ()]:
            return None
        return data["crop"]


def save_reference(directory, seat, frame):
    folder = Path(directory) / "reference"
    folder.mkdir(parents=True, exist_ok=True)
    temp = folder / f"{seat.number}.tmp"
    with temp.open("wb") as out:
        np.savez_compressed(out, crop=seat_crop(seat, frame), rect=seat.rect,
                            polygon=np.array(seat.polygon or (), np.int32).reshape(-1, 2))
    temp.replace(folder / f"{seat.number}.npz")


def anchor_hit(seat, frame):
    """The baseline's anchor check (RGB empty photo and pixel difference); None if unused."""
    if not seat.anchors or seat.empty is None:
        return None
    patch = seat.sample(frame)
    return seat.anchor_changed(patch, seat.change_areas(seat.change_histograms(patch)))


def classify(score, hit, thresholds):
    if score is None:
        return "UNKNOWN", "UNCOMPUTABLE"
    if score <= thresholds.empty_max:
        return "AVAILABLE", None
    if hit is False:
        return "UNKNOWN", "ANCHOR_UNCHANGED"
    if score >= thresholds.occupied_min:
        return "OCCUPIED", None
    return "UNKNOWN", "CHANGE_BAND"


class Judge:
    """The same confirmation rules as Seat.observe, with its own timers."""

    def __init__(self):
        self.confirmed = self.candidate = None
        self.since = 0.0
        self.status, self.reason = "UNKNOWN", None

    def update(self, match, reason, now, enter_seconds, leave_seconds):
        self.reason = reason
        if reason == "ANCHOR_UNCHANGED":
            self.candidate = None
            self.status = self.confirmed or "UNKNOWN"
            return self.status
        if reason:
            self.confirmed = self.candidate = None
            self.status = "UNKNOWN"
            return self.status
        if self.candidate != match:
            self.candidate, self.since = match, now
        if now - self.since >= (leave_seconds if match == "AVAILABLE" else enter_seconds):
            self.confirmed = match
        self.status = match if self.confirmed == match else "PENDING_" + match
        return self.status


class Recorder:
    """Save frames and the operator's ground truth for offline comparison."""

    def __init__(self, monitor, directory, root):
        self.monitor, self.directory, self.root = monitor, Path(directory), Path(root)
        self.lock = threading.Lock()
        self.thread = None
        self.stop_event = threading.Event()
        self.path, self.frames, self.occupied, self.error = None, 0, [], None

    def status(self):
        with self.lock:
            active = self.thread is not None and self.thread.is_alive()
            return dict(active=active, name=self.path.name if self.path else None, frames=self.frames,
                        occupied=self.occupied, error=self.error)

    def start(self, request):
        if request.condition not in CONDITIONS:
            raise HTTPException(422, "시험 조건을 선택하세요.")
        if self.status()["active"]:
            raise HTTPException(409, "이미 녹화 중입니다.")
        with self.monitor.lock:
            self.monitor.require_frame()
            seats = list(self.monitor.seats.values())
            path = self.root / time.strftime("%Y%m%d-%H%M%S")
            if path.exists():
                raise HTTPException(409, "잠시 후 다시 시작하세요.")
            (path / "frames").mkdir(parents=True)
            snapshot = path / "snapshot"
            snapshot.mkdir()
            for file in [*self.monitor.directory.glob("*.npz"), self.monitor.directory / "tables.json"]:
                if file.exists():
                    shutil.copy2(file, snapshot / file.name)
        if (self.directory / "reference").exists():
            shutil.copytree(self.directory / "reference", snapshot / "compare" / "reference")
        meta = dict(purpose=request.purpose, condition=request.condition, size=list(self.monitor.size),
                    enter_seconds=self.monitor.enter_seconds, leave_seconds=self.monitor.leave_seconds,
                    camera_directory=str(self.directory), seats={s.number: s.display_name for s in seats})
        (path / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        with self.lock:
            self.path, self.frames, self.occupied, self.error = path, 0, sorted(request.occupied), None
            self.stop_event = threading.Event()
            self.thread = threading.Thread(target=self.run, args=(path, self.stop_event), daemon=True)
            self.thread.start()

    def run(self, path, stop):
        started, last = time.monotonic(), None
        try:
            with (path / "frames.jsonl").open("w", encoding="utf-8") as log:
                while not stop.is_set() and time.monotonic() - started < MAX_RECORD_SECONDS:
                    with self.monitor.lock:
                        live = self.monitor.live(time.monotonic())
                        frame, at = self.monitor.frame, self.monitor.last_frame_at
                    if live and at != last:
                        last = at
                        name = f"{self.frames + 1:06d}.jpg"
                        if not cv2.imwrite(str(path / "frames" / name), frame, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                            raise OSError("프레임 저장 실패")
                        with self.lock:
                            self.frames += 1
                            row = dict(file=name, time=at - started, occupied=self.occupied)
                        log.write(json.dumps(row) + "\n")
                        log.flush()
                    stop.wait(RECORD_INTERVAL)
        except OSError as error:
            with self.lock:
                self.error = str(error)

    def label(self, occupied):
        with self.lock:
            self.occupied = sorted(occupied)

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=3)


class CompareSession:
    def __init__(self, monitor, trials_root):
        self.monitor = monitor
        self.directory = monitor.directory / "compare"
        self.lock = threading.Lock()
        self.recorder = Recorder(monitor, self.directory, trials_root)
        self.process = psutil.Process()
        self.process.cpu_percent()
        self.settings = None
        self.reset()

    def reset(self, variant=None):
        if variant is None:
            self.states, self.matchers = {}, {}
        else:
            self.states.pop(variant, None)
            self.matchers = {key: value for key, value in self.matchers.items() if key[0] != variant}

    def config(self, variant):
        if variant not in algorithms.VARIANTS:
            raise HTTPException(404, "없는 판정 방식입니다.")
        if self.settings is None:
            self.settings = load_settings(self.directory)
        return self.settings[variant]

    def save_settings(self, variant, settings):
        for thresholds in (settings.common, *settings.seats.values()):
            if thresholds.empty_max >= thresholds.occupied_min:
                raise HTTPException(422, "빈자리 최대 면적은 점유 최소 면적보다 작아야 합니다.")
        with self.lock:
            self.config(variant)
            self.settings[variant] = settings
            self.directory.mkdir(parents=True, exist_ok=True)
            temp = self.directory / "settings.tmp"
            temp.write_text(json.dumps({k: v.model_dump() for k, v in self.settings.items()}, indent=2), encoding="utf-8")
            temp.replace(self.directory / "settings.json")
            self.reset(variant)

    def capture_reference(self, seat_id=None):
        with self.monitor.lock:
            frame = self.monitor.require_frame()
            seats = list(self.monitor.seats.values()) if seat_id is None else [self.monitor.seat(seat_id)]
        with self.lock:
            for seat in seats:
                save_reference(self.directory, seat, frame)
            self.reset()
        return len(seats)

    def evaluate(self, variant, settings, seats, frame, now):
        previous = self.states.get(variant)
        if previous is None or now - previous["time"] > STALE_AFTER:
            previous = dict(time=now, judges={}, results={}, ms=0.0)
        elif now - previous["time"] < INTERVAL:
            return previous
        started = time.perf_counter()
        judges, results = previous["judges"], {}
        for seat in seats:
            reference = load_reference(self.directory, seat)
            if reference is None:
                judges.pop(seat.number, None)
                results[seat.number] = dict(status="UNCALIBRATED", reason=None)
                continue
            begin = time.perf_counter()
            key = (variant, seat.number, settings.resolution, seat.rect, seat.polygon)
            try:
                matcher = self.matchers.get(key)
                if matcher is None:
                    matcher = self.matchers[key] = algorithms.Matcher(variant, reference, seat_mask(seat), settings.resolution)
                thresholds = settings.thresholds(seat.number)
                measured = matcher.compare(seat_crop(seat, frame), thresholds.cell_threshold, settings.brightness_weight)
            except ValueError as error:
                judges.pop(seat.number, None)
                results[seat.number] = dict(status="UNKNOWN", reason=str(error))
                continue
            hit = anchor_hit(seat, frame) if settings.anchors else None
            match, reason = classify(measured["score"], hit, thresholds)
            judge = judges.setdefault(seat.number, Judge())
            status = judge.update(match, reason, now, self.monitor.enter_seconds, self.monitor.leave_seconds)
            results[seat.number] = dict(status=status, reason=reason, score=measured["score"], mean=measured["mean"],
                                        whole_correlation=measured["whole_correlation"], anchor_changed=hit,
                                        changed=measured["changed"], ms=(time.perf_counter() - begin) * 1000)
        state = dict(time=now, judges=judges, results=results, ms=(time.perf_counter() - started) * 1000)
        self.states[variant] = state
        return state

    def view(self, variant):
        with self.monitor.lock:
            live = self.monitor.live(time.monotonic())
            frame, now = self.monitor.frame, self.monitor.last_frame_at
            seats = sorted(self.monitor.seats.values(), key=lambda seat: seat.number)
        with self.lock:
            settings = self.config(variant)
            if live:
                state = self.evaluate(variant, settings, seats, frame, now)
            else:
                self.reset(variant)
                state = dict(results={}, ms=0.0)
            items, image, preview = [], None, None
            if live:
                width = min(self.monitor.size[0], 1024)
                preview = frame.copy()
            for seat in seats:
                result = dict(state["results"].get(seat.number, dict(status="UNKNOWN", reason="NO_FRAME")))
                changed = result.pop("changed", None)
                if preview is not None and changed is not None and changed.any():
                    x0, y0, x1, y1 = seat.rect
                    overlay = cv2.resize(changed.astype(np.uint8), (x1 - x0, y1 - y0), interpolation=cv2.INTER_NEAREST) > 0
                    region = preview[y0:y1, x0:x1]
                    region[overlay] = (region[overlay] * 0.45 + np.array((0, 0, 255)) * 0.55).astype(np.uint8)
                items.append(dict(id=seat.number, name=seat.display_name, rect=seat.rect, polygon=seat.polygon,
                                  anchors=seat.anchors, override=seat.number in settings.seats,
                                  thresholds=settings.thresholds(seat.number).model_dump(),
                                  reference=load_reference(self.directory, seat) is not None, **result))
        tables = {}
        for item in items:
            match = NUMBERED_SEAT.fullmatch(item["name"])
            if match:
                tables.setdefault(int(match[1]), []).append(item)
        if preview is not None:
            height = max(1, round(preview.shape[0] * width / preview.shape[1]))
            ok, jpeg = cv2.imencode(".jpg", cv2.resize(preview, (width, height), interpolation=cv2.INTER_AREA),
                                    [cv2.IMWRITE_JPEG_QUALITY, 78])
            image = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii") if ok else None
        return dict(live=live, size=self.monitor.size, variant=variant, image=image, seats=items,
                    tables=[dict(id=number, seat_ids=[i["id"] for i in members],
                                 status=table_status([i["status"] for i in members]))
                            for number, members in sorted(tables.items())],
                    settings=settings.model_dump(), compute_ms=state["ms"],
                    cpu_percent=self.process.cpu_percent(), memory_mb=self.process.memory_info().rss / 2**20,
                    enter_seconds=self.monitor.enter_seconds, leave_seconds=self.monitor.leave_seconds,
                    conditions=CONDITIONS, recording=self.recorder.status())


class LiveLab:
    """Lab judgement for the Live Monitor, from the Lab tab's references and settings.

    judge() returns None for a seat without a usable Lab reference, so that the RGB
    baseline keeps judging that seat. Timers stay in Seat.observe.
    """

    def __init__(self, session, variant="lab"):
        self.session, self.variant = session, variant
        self.references = {}   # seat number -> (file stamp, rect, polygon), reference crop
        self.matchers = {}

    def reference(self, seat):
        path = Path(self.session.directory) / "reference" / f"{seat.number}.npz"
        try:
            stamp = (path.stat().st_mtime_ns, seat.rect, seat.polygon)
        except OSError:
            return None
        cached = self.references.get(seat.number)
        if cached is None or cached[0] != stamp:
            cached = self.references[seat.number] = (stamp, load_reference(self.session.directory, seat))
            self.matchers = {key: value for key, value in self.matchers.items() if key[0] != seat.number}
        return cached[1]

    def judge(self, seat, frame):
        reference = self.reference(seat)
        if reference is None:
            return None
        settings = self.session.config(self.variant)
        thresholds = settings.thresholds(seat.number)
        key = (seat.number, settings.resolution)
        try:
            matcher = self.matchers.get(key)
            if matcher is None:
                matcher = self.matchers[key] = algorithms.Matcher(self.variant, reference, seat_mask(seat), settings.resolution)
            score = matcher.compare(seat_crop(seat, frame), thresholds.cell_threshold, settings.brightness_weight)["score"]
        except ValueError:
            return dict(match="UNKNOWN", reason="UNCOMPUTABLE", score=None, thresholds=thresholds)
        match, reason = classify(score, seat.anchor_hit if settings.anchors else None, thresholds)
        return dict(match=match, reason=reason, score=score, thresholds=thresholds)
