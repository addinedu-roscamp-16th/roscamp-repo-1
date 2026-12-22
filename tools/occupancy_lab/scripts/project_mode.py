"""Local seat monitoring using a pair of references or the area changed from an empty seat."""
import base64
import hashlib
import json
import math
import os
import sys
import threading
import time
import webbrowser
from contextlib import asynccontextmanager, contextmanager
from copy import copy
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path
from typing import Annotated, Literal
from uuid import UUID

import cv2
import numpy as np
import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel, Field, field_validator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "upstream/backend"))
from app.sources import FrameSource
from app.geometry import polygon_area, self_intersects
from seat_recording import SeatRecorder
from camera_dashboard import NUMBERED_SEAT, table_status

PATCH_SIZE = 64
MIN_SEPARATION = 12.0  # mean absolute BGR difference on the 0–255 scale
MAX_DISTANCE = 28.0
MAX_FRAME_GAP = 1.0
Rect = tuple[int, int, int, int]  # left/top inclusive, right/bottom exclusive
Polygon = tuple[tuple[int, int], ...]  # vertices are frame pixel coordinates
Weight = Annotated[float, Field(ge=0, le=5, allow_inf_nan=False)]
RGB = tuple[float, float, float]
MAX_DEBUG_SAMPLES = 60
MAX_EMPTY_POSES = 8
MAX_ANCHORS = 5
ANCHOR_RADIUS = 2  # in cells of the PATCH_SIZE comparison image
MEAN_CHANNELS = np.full((1, 3), 1/3, dtype=np.float32)


def resize_patch(crop):
    small = cv2.resize(crop, (PATCH_SIZE, PATCH_SIZE), interpolation=cv2.INTER_AREA)
    return cv2.GaussianBlur(small, (3, 3), 0)


def difference_percent(mean_distance):
    return 100.0 * mean_distance / 255.0


class SeatThresholds(BaseModel, extra="forbid"):
    method: Literal["reference_pair", "empty_change"] = "reference_pair"
    pixel_delta: int = Field(default=25, ge=1, le=255)
    empty_area_max_pct: float = Field(default=5., ge=0, lt=100, allow_inf_nan=False)
    occupied_area_min_pct: float = Field(default=15., gt=0, le=100, allow_inf_nan=False)
    occupied_min_override_pct: float | None = Field(default=None, ge=0, le=100, allow_inf_nan=False)
    empty_min_override_pct: float | None = Field(default=None, ge=0, le=100, allow_inf_nan=False)
    min_gap_override_pp: float | None = Field(default=None, gt=0, le=100, allow_inf_nan=False)
    weights_rgb: tuple[Weight, Weight, Weight] = (1., 1., 1.)

    @field_validator("weights_rgb")
    @classmethod
    def nonzero_weights(cls, value):
        if not any(value):
            raise ValueError("색상 가중치를 하나 이상 0보다 크게 지정하세요.")
        return value


@dataclass
class TrialScene:
    kind: str
    patch: np.ndarray
    empty_rgb: RGB
    occupied_rgb: RGB | None
    histograms: np.ndarray


@dataclass
class Seat:
    number: int
    rect: Rect
    empty: np.ndarray | None = None
    occupied: np.ndarray | None = None
    polygon: Polygon | None = None
    name: str | None = None
    occupied_min_override_pct: float | None = None
    empty_min_override_pct: float | None = None
    min_gap_override_pp: float | None = None
    weights_rgb: RGB = (1., 1., 1.)
    method: str = "reference_pair"
    pixel_delta: int = 25
    empty_area_max_pct: float = 5.
    occupied_area_min_pct: float = 15.
    extra_empty: tuple[np.ndarray, ...] = field(default=(), repr=False)
    # Frame points on a surface that things behind the chair cannot cover.
    anchors: tuple[tuple[int, int], ...] = ()
    anchor_hit: bool | None = field(default=None, init=False)
    confirmed: str | None = field(default=None, init=False)
    candidate: str | None = field(default=None, init=False)
    since: float = field(default=0, init=False)
    status: str = field(default="UNKNOWN", init=False)
    empty_rgb: RGB | None = field(default=None, init=False)
    occupied_rgb: RGB | None = field(default=None, init=False)
    pose_areas: list[float] = field(default_factory=list, init=False, repr=False)
    debug_samples: list[TrialScene] = field(default_factory=list, init=False, repr=False)
    hold_reason: str | None = field(default="WAITING_FRAME", init=False)
    # Set while the Live Monitor judges this seat with Lab instead of RGB.
    lab_score: float | None = field(default=None, init=False)
    lab_limits: object = field(default=None, init=False, repr=False)
    # Evidence behind the confirmed state, for senders that act on it (the screen may keep showing
    # the confirmed state through a hold, evidence may not). supported_at is the monotonic time of
    # the last frame whose own definite verdict *equals* the confirmed state. A frame that gives the
    # opposite verdict (a candidate still waiting for its confirmation time), a held frame
    # (ANCHOR_UNCHANGED) or a reset does not move it, and evidence_now says what the latest frame
    # did to the confirmed state: "supported", "contradicted", "held" or None (nothing to support).
    # judged_age_s is only given while the latest frame supports the confirmed state, so one
    # opposite or undecided frame ends the evidence until a supporting frame arrives again.
    supported_at: float | None = field(default=None, init=False)
    evidence_now: str | None = field(default=None, init=False)

    @property
    def display_name(self):
        return self.name or f"좌석 {self.number}"

    def threshold_changes(self, thresholds):
        changes = thresholds.model_dump(exclude_unset=True)
        low = changes.get("empty_area_max_pct", self.empty_area_max_pct)
        high = changes.get("occupied_area_min_pct", self.occupied_area_min_pct)
        if low >= high:
            raise HTTPException(422, "빈자리 최대 변화 면적은 점유 최소 변화 면적보다 작아야 합니다.")
        return changes

    @property
    def ready(self):
        return self.empty is not None and (self.method == "empty_change" or self.occupied is not None)

    @property
    def empty_poses(self):
        return (self.empty, *self.extra_empty) if self.empty is not None else ()

    @cached_property
    def extra_pose_ids(self):
        return tuple(hashlib.sha256(pose.tobytes()).hexdigest() for pose in self.extra_empty)

    @cached_property
    def source_mask(self):
        if self.polygon is None:
            return None
        x0, y0, x1, y1 = self.rect
        mask = np.zeros((y1-y0, x1-x0), np.uint8)
        points = np.array(self.polygon, np.int32) - np.array((x0, y0), np.int32)
        return cv2.fillPoly(mask, [points], 255)

    @cached_property
    def comparison_mask(self):
        if self.source_mask is None:
            return None
        # Only compare cells whose resize/blur footprint lies inside the outline.
        outside = (self.source_mask == 0).astype(np.float32)
        return (resize_patch(outside) == 0).astype(np.uint8)

    @cached_property
    def sample_count(self):
        return PATCH_SIZE**2 if self.comparison_mask is None else cv2.countNonZero(self.comparison_mask)

    def sample(self, frame):
        x0, y0, x1, y1 = self.rect
        crop = frame[y0:y1, x0:x1]
        if self.source_mask is not None:
            crop = cv2.copyTo(crop, self.source_mask)
        return resize_patch(crop)

    def channel_distances(self, a, b):
        # OpenCV uses BGR; settings, stored sample statistics and the UI use RGB.
        blue, green, red, _ = cv2.mean(cv2.absdiff(a, b), mask=self.comparison_mask)
        return red, green, blue

    @cached_property
    def reference_rgb(self):
        if self.empty is not None and self.occupied is not None:
            return self.channel_distances(self.empty, self.occupied)

    def weighted(self, channels):
        r, g, b = self.weights_rgb
        return (r * channels[0] + g * channels[1] + b * channels[2]) / (r + g + b)

    @property
    def reference_distance(self):
        return self.weighted(self.reference_rgb) if self.reference_rgb is not None else None

    @property
    def match_limits(self):
        return min(MAX_DISTANCE, 0.60 * self.reference_distance), 0.20 * self.reference_distance

    def measure(self, patch):
        self.empty_rgb = self.channel_distances(patch, self.empty) if self.empty is not None else None
        self.occupied_rgb = self.channel_distances(patch, self.occupied) if self.occupied is not None else None
        if self.method == "empty_change" and self.empty is not None:
            self.pose_areas = self.change_areas(self.change_histograms(patch))
            self.anchor_hit = self.anchor_changed(patch, self.pose_areas)

    def anchor_mask(self, point):
        """Comparison cells within a small disk around one frame point."""
        x0, y0, x1, y1 = self.rect
        centre = (int((point[0] - x0 + .5) * PATCH_SIZE / (x1 - x0)), int((point[1] - y0 + .5) * PATCH_SIZE / (y1 - y0)))
        mask = cv2.circle(np.zeros((PATCH_SIZE, PATCH_SIZE), np.uint8), centre, ANCHOR_RADIUS, 1, -1)
        return mask if self.comparison_mask is None else mask & self.comparison_mask

    def anchor_changed(self, patch, areas):
        """True if any anchor differs from the closest empty pose; None without anchors."""
        if not self.anchors:
            return None
        pose = self.empty_poses[areas.index(min(areas))]
        delta = cv2.transform(cv2.absdiff(patch, pose), MEAN_CHANNELS).reshape(PATCH_SIZE, PATCH_SIZE)
        return any(bool(np.mean(delta[self.anchor_mask(point) > 0] >= self.pixel_delta) >= .5) for point in self.anchors)

    def change_histograms(self, patch):
        histograms = []
        for pose in self.empty_poses:
            mean_delta = cv2.transform(cv2.absdiff(patch, pose), MEAN_CHANNELS)
            histograms.append(cv2.calcHist([mean_delta], [0], self.comparison_mask, [256], [0, 256]).ravel())
        return np.stack(histograms)

    def change_areas(self, histograms):
        counts = histograms[:, self.pixel_delta:].sum(axis=1, dtype=np.int32)
        return (100.0 * counts / self.sample_count).tolist()

    def trial_scene(self, kind, patch):
        occupied = self.channel_distances(patch, self.occupied) if self.occupied is not None else None
        return TrialScene(kind, patch, self.channel_distances(patch, self.empty), occupied, self.change_histograms(patch))

    def measurements(self, live):
        def similarity(channels):
            return 100.0 - difference_percent(self.weighted(channels)) if live and channels is not None else None

        areas = self.pose_areas if live and self.method == "empty_change" else []
        area = min(areas) if areas else None
        return dict(
            reference_change_pct=difference_percent(self.reference_distance) if self.reference_rgb is not None else None,
            changed_area_pct=area,
            empty_pose_count=len(self.empty_poses),
            pose_areas_pct=areas,
            matched_empty_pose=areas.index(area) + 1 if areas else None,
            anchor_changed=self.anchor_hit if areas else None,
            empty_similarity_pct=similarity(self.empty_rgb),
            occupied_similarity_pct=similarity(self.occupied_rgb),
        )

    def state(self, live, now=None):
        status = "UNCALIBRATED" if not self.ready else self.status if live else "UNKNOWN"
        reason = ("NO_FRAME" if not live else self.hold_reason) if status == "UNKNOWN" else None
        age = None
        if live and self.supported_at is not None and self.evidence_now == "supported":
            # Full precision: this value is compared against limits by senders; only a display may round it.
            age = max(0., (time.monotonic() if now is None else now) - self.supported_at)
        return dict(id=self.number, name=self.display_name, status=status, hold_reason=reason, anchors=self.anchors,
                    judged_age_s=age, evidence=self.evidence_now if live else None,
                    live_method="lab" if live and self.lab_limits is not None else "rgb",
                    lab_score_pct=self.lab_score if live else None,
                    lab_empty_max_pct=self.lab_limits.empty_max if live and self.lab_limits is not None else None,
                    lab_occupied_min_pct=self.lab_limits.occupied_min if live and self.lab_limits is not None else None,
                    min_similarity_pct=100 - difference_percent(self.match_limits[0]) if self.reference_rgb is not None else None,
                    **{key: getattr(self, key) for key in SeatThresholds.model_fields},
                    min_gap_pp=difference_percent(self.match_limits[1]) if self.reference_rgb is not None else None,
                    **self.measurements(live))

    def reset(self, reason="WAITING_FRAME"):
        self.confirmed = self.candidate = None
        self.supported_at = self.evidence_now = None
        self.status = "UNKNOWN"
        self.hold_reason = reason

    def classify(self, empty_rgb, occupied_rgb, pose_areas, anchor_hit=None):
        if not self.ready:
            return "UNKNOWN", "MISSING_REFERENCE"
        if self.method == "empty_change":
            # One complete empty pose must explain the ROI. Mixing pixels from
            # different poses can hide an object that covers part of the chair.
            area = min(pose_areas)
            if area <= self.empty_area_max_pct:
                return "AVAILABLE", None
            if anchor_hit is False:
                return "UNKNOWN", "ANCHOR_UNCHANGED"
            if area >= self.occupied_area_min_pct:
                return "OCCUPIED", None
            return "UNKNOWN", "CHANGE_BAND"
        if self.reference_distance < MIN_SEPARATION - 1e-9:
            return "UNKNOWN", "WEAK_REFERENCES"
        empty_dist, occupied_dist = self.weighted(empty_rgb), self.weighted(occupied_rgb)
        # Require both a close match and a clear lead over the other reference.
        max_distance, min_gap = self.match_limits
        limit = self.occupied_min_override_pct if occupied_dist < empty_dist else self.empty_min_override_pct
        best = min(empty_dist, occupied_dist)
        distant = best > max_distance if limit is None else 100 - difference_percent(best) < limit
        gap = abs(empty_dist - occupied_dist)
        ambiguous = gap < min_gap if self.min_gap_override_pp is None else difference_percent(gap) < self.min_gap_override_pp
        if distant or ambiguous:
            return "UNKNOWN", "LOW_AND_CLOSE" if distant and ambiguous else "LOW_MATCH" if distant else "CLOSE_MATCHES"
        return ("AVAILABLE" if empty_dist < occupied_dist else "OCCUPIED"), None

    def sample_results(self):
        tally = {kind: dict(OCCUPIED=0, AVAILABLE=0, UNKNOWN=0) for kind in ("empty", "occupied")}
        areas_by_label = {"empty": [], "occupied": []}
        for sample in self.debug_samples:
            areas = self.change_areas(sample.histograms) if self.method == "empty_change" else []
            hit = self.anchor_changed(sample.patch, areas) if areas else None
            result, _ = self.classify(sample.empty_rgb, sample.occupied_rgb, areas, hit)
            tally[sample.kind][result] += 1
            if areas:
                areas_by_label[sample.kind].append(min(areas))
        return tally, areas_by_label

    def observe(self, frame, now, enter_seconds, leave_seconds, lab=None):
        if self.empty is None and self.occupied is None:
            return
        self.measure(self.sample(frame))
        if not self.ready:
            return
        match, reason = self.classify(self.empty_rgb, self.occupied_rgb, self.pose_areas, self.anchor_hit)
        # Lab replaces the RGB verdict when this seat has a Lab reference; the anchor check stays.
        self.lab_score = self.lab_limits = None
        judged = lab.judge(self, frame) if lab is not None else None
        if judged is not None:
            match, reason = judged["match"], judged["reason"]
            self.lab_score, self.lab_limits = judged["score"], judged["thresholds"]
        if reason == "ANCHOR_UNCHANGED":
            # Something moved behind the chair: keep the last confirmed state.
            self.candidate = None
            self.status = self.confirmed or "UNKNOWN"
            self.hold_reason = None if self.confirmed else reason
            self.evidence_now = "held" if self.confirmed else None
            return
        if reason:
            self.reset(reason)
            return
        self.hold_reason = None
        if self.candidate != match:
            self.candidate, self.since = match, now
        delay = leave_seconds if match == "AVAILABLE" else enter_seconds
        if now - self.since >= delay and self.confirmed != match:
            self.confirmed = match
            print(f"{time.strftime('%Y-%m-%d %H:%M:%S')}  {self.display_name}  {match}", flush=True)
        self.status = match if self.confirmed == match else "PENDING_" + match
        if self.confirmed == match:
            self.supported_at, self.evidence_now = now, "supported"
        else:
            self.evidence_now = "contradicted" if self.confirmed else None

    def save(self, directory):
        path = directory / f"{self.number}.npz"
        tmp = path.with_suffix(".tmp")
        fields = {k: v for k, v in (("empty", self.empty), ("occupied", self.occupied)) if v is not None}
        if self.extra_empty:
            fields["extra_empty"] = np.stack(self.extra_empty)
        if self.polygon is not None:
            fields["polygon"] = self.polygon
        if self.name is not None:
            fields["name"] = self.name
        if self.anchors:
            fields["anchors"] = self.anchors
        for key in SeatThresholds.model_fields:
            if getattr(self, key) is not None:
                fields[key] = getattr(self, key)
        with tmp.open("wb") as out:
            np.savez_compressed(out, rect=self.rect, **fields)
        tmp.replace(path)


class Region(BaseModel):
    move_by: tuple[int, int] | None = None
    rect: Rect | None = None
    polygon: Polygon | None = None

    def bounds(self, size) -> Rect:
        width, height = size
        if self.polygon is None:
            if self.rect is not None:
                x0, y0, x1, y1 = self.rect
                if 0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height:
                    return self.rect
            raise ValueError("영상 안에 좌석 영역을 지정해 주세요.")
        if self.rect is not None:
            raise ValueError("한 좌석에는 영역 하나만 지정해 주세요.")
        points = self.polygon
        if not 3 <= len(points) <= 512 or len(set(points)) != len(points):
            raise ValueError("겹치지 않는 꼭짓점 3~512개로 영역을 그려 주세요.")
        if any(not (0 <= x < width and 0 <= y < height) for x, y in points):
            raise ValueError("좌석 영역은 영상 안에 그려 주세요.")
        if self_intersects(points) or polygon_area(points) == 0:
            raise ValueError("선이 교차하지 않게 의자 둘레를 따라 그려 주세요.")
        xs, ys = zip(*points)
        return min(xs), min(ys), max(xs)+1, max(ys)+1


class Reference(BaseModel):
    kind: Literal["empty", "occupied"]


class SeatName(BaseModel):
    name: str


class OccupiedThreshold(BaseModel):
    min_pct: float | None = Field(ge=0, le=100, allow_inf_nan=False)

class TableGroup(BaseModel, extra="forbid"):
    number: int = Field(ge=1, le=999)
    seat_ids: list[int]
    polygon: Polygon | None = None


class RecordingTarget(BaseModel):
    seat_id: int


class Anchors(BaseModel, extra="forbid"):
    points: list[tuple[int, int]]


class SceneMark(BaseModel):
    label: Literal["empty", "occupied", "occluded", "unmarked"]
    note: str = Field(default="", max_length=200)


class SeatMonitor:
    def __init__(self, directory, size, leave_seconds=12.0, *, enter_seconds=4.0, recording_dir=None, camera_id=None):
        self.directory, self.size = Path(directory), size
        self.enter_seconds, self.leave_seconds = enter_seconds, leave_seconds
        if not math.isfinite(leave_seconds) or leave_seconds < 0:
            raise ValueError("LAB_LEAVE_SECONDS는 0 이상의 유한한 수여야 합니다.")
        if not math.isfinite(enter_seconds) or enter_seconds < 0:
            raise ValueError("LAB_ENTER_SECONDS는 0 이상의 유한한 수여야 합니다.")
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.revision = 0
        self.frame = self.last_frame_at = None
        self.live_lab = None  # a compare_mode.LiveLab once create_app switches the Live Monitor to Lab
        self.seats = {}
        self.recorder = SeatRecorder(recording_dir or self.directory/"recordings", camera_id or self.directory.parent.name)
        for path in sorted(self.directory.glob("*.npz"), key=lambda p: int(p.stem)):
            with np.load(path, allow_pickle=False) as data:
                rect = tuple(int(i) for i in data["rect"])
                region = Region(polygon=data["polygon"].tolist()) if "polygon" in data else Region(rect=rect)
                if region.bounds(size) != rect:
                    raise ValueError(f"저장된 좌석의 범위와 외곽선이 일치하지 않습니다: {path}")
                thresholds = SeatThresholds(**{key: data[key].tolist() for key in SeatThresholds.model_fields if key in data})
                seat = Seat(int(path.stem), rect, data.get("empty"), data.get("occupied"), region.polygon,
                            **thresholds.model_dump())
                if "extra_empty" in data:
                    poses = data["extra_empty"]
                    if (seat.empty is None or poses.ndim != 4 or len(poses) >= MAX_EMPTY_POSES
                            or poses.shape[1:] != (PATCH_SIZE, PATCH_SIZE, 3) or poses.dtype != np.uint8):
                        raise ValueError(f"추가 빈 의자 기준 사진을 읽을 수 없습니다: {path}")
                    seat.extra_empty = tuple(poses)
                if "anchors" in data:
                    seat.anchors = tuple(tuple(point) for point in data["anchors"].tolist())
                if "name" in data:
                    seat.name = str(data["name"].item())
                if not seat.sample_count:
                    raise ValueError(f"비교할 수 있는 영역이 없습니다: {path}")
                for ref in (seat.empty, seat.occupied):
                    if ref is not None and (ref.shape != (PATCH_SIZE, PATCH_SIZE, 3) or ref.dtype != np.uint8):
                        raise ValueError(f"좌석 기준 사진을 읽을 수 없습니다: {path}")
                self.seats[seat.number] = seat
        # Table outlines are display only; membership comes from the seat names.
        self.tables_path = self.directory / "tables.json"
        self.tables = {}
        if self.tables_path.exists():
            for key, points in json.loads(self.tables_path.read_text(encoding="utf-8")).items():
                self.tables[int(key)] = tuple(tuple(point) for point in points)

    def table_members(self, number):
        members = []
        for seat in self.seats.values():
            match = NUMBERED_SEAT.fullmatch(seat.display_name)
            if match and int(match[1]) == number:
                members.append((int(match[2]), seat.number))
        return [seat_id for _, seat_id in sorted(members)]

    def save_tables(self, tables):
        tmp = self.tables_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(tables), encoding="utf-8")
        tmp.replace(self.tables_path)
        self.tables = tables

    def rename_seats(self, names):
        for number, name in names.items():
            updated = copy(self.seats[number])  # Keep the current observation and confirmation timers.
            updated.name = name
            updated.save(self.directory)
            self.seats[number] = updated
        self.revision += 1

    def add_table(self, group):
        if group.polygon is not None:
            Region(polygon=group.polygon).bounds(self.size)
        with self.lock:
            if len(set(group.seat_ids)) != len(group.seat_ids) or len(group.seat_ids) not in (2, 4):
                raise HTTPException(422, "의자 2개 또는 4개를 선택해 주세요.")
            for seat_id in group.seat_ids:
                seat = self.seat(seat_id)
                if NUMBERED_SEAT.fullmatch(seat.display_name):
                    raise HTTPException(409, f"{seat.display_name}은 이미 테이블에 속해 있습니다.")
            if group.number in self.tables or self.table_members(group.number):
                raise HTTPException(409, f"테이블 {group.number}이 이미 있습니다.")
            self.rename_seats({seat_id: f"좌석 {group.number}-{i}" for i, seat_id in enumerate(group.seat_ids, 1)})
            if group.polygon is not None:
                self.save_tables({**self.tables, group.number: group.polygon})

    def redraw_table(self, number, region):
        if region.polygon is None:
            raise ValueError("테이블 둘레를 그려 주세요.")
        region.bounds(self.size)
        with self.lock:
            if number not in self.tables and not self.table_members(number):
                raise HTTPException(404, "해당 테이블이 없습니다.")
            self.save_tables({**self.tables, number: region.polygon})

    def remove_table(self, number):
        with self.lock:
            members = self.table_members(number)
            if number not in self.tables and not members:
                raise HTTPException(404, "해당 테이블이 없습니다.")
            used = {seat.display_name for seat in self.seats.values()}
            names = {}
            for seat_id in members:
                label = seat_id
                while f"좌석 {label}" in used:
                    label += 1
                names[seat_id] = f"좌석 {label}"
                used.add(names[seat_id])
            self.rename_seats(names)
            self.save_tables({key: points for key, points in self.tables.items() if key != number})

    def table_views(self, live):
        grouped = {int(match[1]) for seat in self.seats.values()
                   if (match := NUMBERED_SEAT.fullmatch(seat.display_name))}
        result = []
        for number in sorted(grouped | set(self.tables)):
            members = self.table_members(number)
            statuses = [self.seats[i].state(live)["status"] for i in members]
            result.append(dict(id=number, polygon=self.tables.get(number), seat_ids=members,
                               status=table_status(statuses)))
        return result

    def live(self, now):
        return self.frame is not None and now - self.last_frame_at < MAX_FRAME_GAP

    def update(self, frame, now):
        with self.lock:
            if frame is None or frame.shape[1::-1] != self.size:
                self.frame = None
                for seat in self.seats.values():
                    seat.reset()
            else:
                if not self.live(now):
                    for seat in self.seats.values():
                        seat.reset()
                self.frame, self.last_frame_at = frame, now
                for seat in self.seats.values():
                    seat.observe(frame, now, self.enter_seconds, self.leave_seconds, self.live_lab)
            if self.recorder.active:
                self.recorder.sample(self.seats[self.recorder.seat_id], self.live(now), now, self.revision)

    def require_frame(self):
        if not self.live(time.monotonic()):
            raise HTTPException(409, "실시간 카메라 프레임을 기다려 주세요.")
        return self.frame

    def add(self, rect):
        return self.set_region(Region(rect=rect))

    def set_region(self, region, number=None):
        rect = region.bounds(self.size)
        with self.lock:
            self.require_frame()
            name = None
            if number is None:
                number = 1
                while number in self.seats:
                    number += 1
                names = {s.display_name for s in self.seats.values()}
                label_number = number
                while f"좌석 {label_number}" in names:
                    label_number += 1
                if label_number != number:
                    name = f"좌석 {label_number}"
                seat = Seat(number, rect, polygon=region.polygon, name=name)
            else:
                previous = self.seat(number)
                anchors = ()
                if region.move_by is not None:
                    dx, dy = region.move_by
                    x0, y0, x1, y1 = previous.rect
                    expected = (x0+dx, y0+dy, x1+dx, y1+dy)
                    polygon = tuple((x+dx, y+dy) for x, y in previous.polygon) if previous.polygon else None
                    if expected != rect or polygon != region.polygon:
                        raise ValueError("영역이 변경되었습니다. 새로고침한 뒤 다시 옮겨 주세요.")
                    anchors = tuple((x+dx, y+dy) for x, y in previous.anchors)
                if previous.rect == rect and previous.polygon == region.polygon:
                    return number
                seat = replace(previous, rect=rect, polygon=region.polygon, empty=None, occupied=None, extra_empty=(), anchors=anchors)
            if not seat.sample_count:
                raise ValueError("의자 안쪽이 포함되도록 영역을 조금 더 넓게 그려 주세요.")
            seat.save(self.directory)
            self.seats[number] = seat
            self.revision += 1
            return number

    def seat(self, number):
        if number not in self.seats:
            raise HTTPException(404, "해당 좌석이 없습니다.")
        return self.seats[number]

    def rename(self, number, name):
        name = name.strip()
        if not name or not name.isprintable():
            raise HTTPException(422, "좌석 이름을 한 줄로 입력해 주세요.")
        with self.lock:
            seat = self.seat(number)
            if seat.display_name == name:
                return
            if any(other.display_name == name for other in self.seats.values()):
                raise HTTPException(409, "이미 사용 중인 좌석 이름입니다.")
            updated = copy(seat)  # Keep the current observation and confirmation timers.
            updated.name = name
            updated.save(self.directory)
            self.seats[number] = updated
            self.revision += 1

    def capture(self, number, kind):
        with self.lock:
            seat = self.seat(number)
            patch = seat.sample(self.require_frame())
            other = seat.occupied if kind == "empty" else seat.empty
            if other is not None and seat.method == "reference_pair":
                separation = sum(seat.channel_distances(patch, other)) / 3
                if separation < MIN_SEPARATION:
                    raise HTTPException(422, f"두 사진이 너무 비슷합니다 (부착 전후 차이 {difference_percent(separation):.1f}%). "
                                             "인쇄물의 부착 상태와 좌석 영역을 확인해 주세요.")
            updated = replace(seat, **{kind: patch})
            updated.measure(patch)
            updated.save(self.directory)
            self.seats[number] = updated
            self.revision += 1

    def set_anchors(self, number, points):
        with self.lock:
            updated = copy(self.seat(number))  # Keep the confirmed state and timers.
            if len(points) > MAX_ANCHORS:
                raise HTTPException(422, f"확인점은 {MAX_ANCHORS}개까지 찍을 수 있습니다.")
            x0, y0, x1, y1 = updated.rect
            for x, y in points:
                inside = x0 <= x < x1 and y0 <= y < y1 and (
                    updated.source_mask is None or updated.source_mask[y-y0, x-x0])
                if not inside or cv2.countNonZero(updated.anchor_mask((x, y))) < 4:
                    raise HTTPException(422, "확인점은 좌석 영역 안쪽에, 테두리에서 조금 떨어지게 찍어 주세요.")
            updated.anchors = tuple(points)
            updated.anchor_hit = None
            updated.supported_at = updated.evidence_now = None  # the old evidence was judged with other anchors
            if self.live(time.monotonic()) and updated.empty is not None:
                updated.measure(updated.sample(self.frame))
            updated.save(self.directory)
            self.seats[number] = updated
            self.revision += 1

    def set_occupied_threshold(self, number, threshold):
        self.set_thresholds(number, SeatThresholds(occupied_min_override_pct=threshold.min_pct))

    def update_empty_pose(self, number, remove_id=None):
        with self.lock:
            seat = self.seat(number)
            if seat.empty is None:
                raise HTTPException(409, "먼저 기본 빈 의자 사진을 촬영하세요.")
            if remove_id is None:
                patch = seat.sample(self.require_frame())
                if any(np.array_equal(patch, pose) for pose in seat.empty_poses):
                    return
                if len(seat.empty_poses) >= MAX_EMPTY_POSES:
                    raise HTTPException(409, f"빈 의자 자세 {MAX_EMPTY_POSES}개가 저장되어 있습니다. 추가할 자리를 확보하려면 기존 자세를 삭제하세요.")
                poses = (*seat.extra_empty, patch)
            else:
                if remove_id not in seat.extra_pose_ids:
                    raise HTTPException(404, "삭제할 추가 빈 의자 자세가 없습니다.")
                poses = tuple(p for key, p in zip(seat.extra_pose_ids, seat.extra_empty) if key != remove_id)
            updated = replace(seat, extra_empty=poses)
            updated.debug_samples = [updated.trial_scene(sample.kind, sample.patch) for sample in seat.debug_samples]
            if self.live(time.monotonic()):
                updated.measure(updated.sample(self.frame))
            updated.save(self.directory)
            self.seats[number] = updated
            self.revision += 1

    def set_thresholds(self, number, thresholds):
        with self.lock:
            seat = self.seat(number)
            changes = seat.threshold_changes(thresholds)
            if all(getattr(seat, key) == value for key, value in changes.items()):
                return
            # Start fresh confirmation for this seat, preserving its ROI and both reference images.
            updated = replace(seat, **changes)
            updated.debug_samples = seat.debug_samples
            updated.save(self.directory)
            self.seats[number] = updated

    def debug_sample(self, number, kind):
        with self.lock:
            seat = self.seat(number)
            if kind is None:
                seat.debug_samples.clear()
                return
            frame = self.require_frame()
            if seat.empty is None:
                raise HTTPException(409, "먼저 빈 의자 기준 사진을 촬영해 주세요.")
            if len(seat.debug_samples) >= MAX_DEBUG_SAMPLES:
                raise HTTPException(409, f"시험 장면 {MAX_DEBUG_SAMPLES}개가 찼습니다. 기존 장면을 비우고 다시 시험하세요.")
            seat.debug_samples.append(seat.trial_scene(kind, seat.sample(frame)))

    def preview_thresholds(self, number, thresholds, *, record_key=None):
        with self.lock:
            seat = self.seat(number)
            # Tuning must not advance live confirmation timers.
            trial = copy(seat)
            for key, value in seat.threshold_changes(thresholds).items():
                setattr(trial, key, value)
            if not trial.ready:
                raise HTTPException(409, "이 방식은 빈 의자 기준 사진이 필요합니다." if trial.method == "empty_change"
                                    else "두 기준 사진을 촬영하거나 빈 의자 변화 면적 방식을 선택하세요.")
            live = self.live(time.monotonic())
            if live:
                trial.measure(trial.sample(self.frame))
            decision, reason = trial.classify(trial.empty_rgb, trial.occupied_rgb, trial.pose_areas, trial.anchor_hit) if live else ("UNKNOWN", "NO_FRAME")
            outcomes, scene_areas = trial.sample_results()
            result = dict(**trial.measurements(live), candidate=decision, reason=reason, live=live,
                        saved_status=seat.state(live)["status"], samples=outcomes, scene_areas_pct=scene_areas,
                        saved_samples=seat.sample_results()[0],
                        reference_change_rgb_pct=[difference_percent(x) for x in seat.reference_rgb] if seat.reference_rgb else None,
                        auto_similarity_pct=100 - difference_percent(trial.match_limits[0]) if seat.reference_rgb else None,
                        auto_gap_pp=difference_percent(trial.match_limits[1]) if seat.reference_rgb else None)
            if record_key is not None:
                self.recorder.check(record_key)
                if number != self.recorder.seat_id:
                    raise HTTPException(409, "기록 중인 좌석의 시험값을 선택하세요.")
                self.recorder.write("preview", label=self.recorder.label,
                                    settings={k: getattr(trial, k) for k in SeatThresholds.model_fields}, **result)
            return result

    def remove(self, number):
        finished = None
        with self.lock:
            self.seat(number)
            if self.recorder.active and self.recorder.seat_id == number:
                finished = self.recorder.id
                self.recorder.stop(finished, "seat_removed")
            (self.directory / f"{number}.npz").unlink()
            del self.seats[number]
            self.revision += 1
        if finished:
            self.recorder.export(finished)

    def status(self):
        with self.lock:
            live = self.live(time.monotonic())
            return dict(live=live, revision=self.revision,
                        seats=[self.seats[n].state(live) for n in sorted(self.seats)])

    def view(self):
        with self.lock:
            live = self.live(time.monotonic())
            frame = self.frame if live else None
            recording = self.recorder.status()
            seats = [dict(rect=s.rect, polygon=s.polygon, empty=s.empty is not None, occupied=s.occupied is not None,
                          extra_pose_ids=s.extra_pose_ids,
                          **s.state(live)) for s in sorted(self.seats.values(), key=lambda seat: seat.number)]
            tables = self.table_views(live)
        image = None
        if frame is not None:
            w, h = self.size
            width = min(w, 1024)
            preview = cv2.resize(frame, (width, max(1, round(h*width/w))), interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if not ok:
                raise HTTPException(503, "카메라 미리보기 생성에 실패했습니다.")
            image = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
        return dict(live=live, size=self.size, seats=seats, tables=tables, image=image, recording=recording,
                    enter_seconds=self.enter_seconds, leave_seconds=self.leave_seconds)

    def save_status(self, path):
        with self.lock:
            live = self.live(time.monotonic())
            report = dict(observed_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"), live=live,
                          seats=[self.seats[n].state(live) for n in sorted(self.seats)])
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(path)


def camera_source(selected):
    fmt, w, h, fps = selected["mode"]["actual"]
    props = [(cv2.CAP_PROP_FRAME_WIDTH, w), (cv2.CAP_PROP_FRAME_HEIGHT, h)]
    if len(fmt) == 4 and fmt.isprintable():
        props.insert(0, (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt)))
    if fps > 0:
        props.append((cv2.CAP_PROP_FPS, fps))
    link = selected.get("port_identity", selected.get("identity", ""))
    device = "/dev/" + link if link.startswith("v4l/by-") else str(selected["index"])
    return FrameSource(device, webcam_properties=tuple(props))


@contextmanager
def capture_frames(monitor, open_source, status_path=None):
    source = open_source()
    stop = threading.Event()

    def read_frames():
        next_report = 0.0
        while not stop.is_set():
            ok, frame = source.read(timeout=MAX_FRAME_GAP)
            now = time.monotonic()
            monitor.update(frame if ok else None, now)
            if status_path is not None and now >= next_report:
                try:
                    monitor.save_status(status_path)
                    next_report = now + 1
                except OSError as error:
                    print(f"좌석 상태 기록 실패: {error}", flush=True)
                    next_report = now + 60
            if not ok:
                stop.wait(0.1)

    reader = threading.Thread(target=read_frames, daemon=True)
    reader.start()
    try:
        yield
    finally:
        stop.set()
        source.release()
        reader.join(timeout=3)
        monitor.update(None, time.monotonic())
        with monitor.lock:
            key = monitor.recorder.id if monitor.recorder.active else None
            if key:
                monitor.recorder.stop(key, "camera_stopped")
        if key:
            monitor.recorder.export(key)


class ReferenceTarget(BaseModel, extra="forbid"):
    seat_id: int | None = None


class Truth(BaseModel, extra="forbid"):
    occupied: list[int]


def add_compare_routes(app, monitor):
    """Share Lab settings and reference images between calibration and live monitoring."""
    from compare_mode import CompareSession, RecordingStart, LabSettings
    # <lab-data>/project/<camera>/<size> keeps its recordings in <lab-data>/trials.
    session = CompareSession(monitor, monitor.directory.parents[2] / "trials")
    # Live Monitor and the central sender judge with Lab unless LAB_LIVE_METHOD=rgb.
    method = os.environ.get("LAB_LIVE_METHOD", "lab").strip().lower()
    if method not in ("lab", "rgb"):
        raise ValueError("LAB_LIVE_METHOD는 lab 또는 rgb여야 합니다.")
    if method == "lab":
        from compare_mode import LiveLab
        monitor.live_lab = LiveLab(session)

    @app.get("/compare")
    def compare_page():
        return FileResponse(Path(__file__).with_name("compare.html"), headers={"Cache-Control": "no-store"})

    @app.post("/api/compare/reference")
    def compare_reference(body: ReferenceTarget):
        return {"seats": session.capture_reference(body.seat_id)}

    @app.post("/api/compare/recording", status_code=204)
    def compare_record(body: RecordingStart):
        session.recorder.start(body)

    @app.put("/api/compare/recording", status_code=204)
    def compare_truth(body: Truth):
        session.recorder.label(body.occupied)

    @app.delete("/api/compare/recording", status_code=204)
    def compare_record_stop():
        session.recorder.stop()

    @app.get("/api/compare/lab")
    def compare_view():
        return JSONResponse(session.view(), headers={"Cache-Control": "no-store"})

    @app.put("/api/compare/lab/settings", status_code=204)
    def compare_settings(body: LabSettings):
        session.save_settings(body)


def create_app(monitor, open_source, status_path=None):
    @asynccontextmanager
    async def lifespan(app):
        with capture_frames(monitor, open_source, status_path):
            yield

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None)
    add_compare_routes(app, monitor)  # also switches the Live Monitor to Lab (see LAB_LIVE_METHOD)

    @app.get("/")
    @app.get("/live")
    def page():
        # no-store: browsers otherwise keep showing the page from before an update.
        return FileResponse(Path(__file__).with_name("project_mode.html"), headers={"Cache-Control": "no-store"})

    @app.get("/api/view")
    def view():
        return JSONResponse(monitor.view(), headers={"Cache-Control": "no-store"})

    @app.post("/api/recordings")
    def start_recording(target: RecordingTarget):
        with monitor.lock:
            seat = monitor.seat(target.seat_id)
            monitor.recorder.start(seat, monitor.size, monitor.enter_seconds, monitor.leave_seconds)
            now = time.monotonic()
            monitor.recorder.sample(seat, monitor.live(now), now, monitor.revision)
            return monitor.recorder.status()

    @app.post("/api/recordings/{key}/marks")
    def mark_recording(key: UUID, mark: SceneMark):
        with monitor.lock:
            monitor.recorder.mark(key.hex, mark.label, mark.note)
            return monitor.recorder.status()

    @app.post("/api/recordings/{key}/seats/{number}/preview")
    def record_preview(key: UUID, number: int, body: SeatThresholds):
        monitor.preview_thresholds(number, body, record_key=key.hex)
        return {"id": key.hex}

    @app.post("/api/recordings/{key}/stop")
    def stop_recording(key: UUID):
        with monitor.lock:
            monitor.recorder.stop(key.hex, "operator")
        monitor.recorder.export(key.hex)
        return {"id": key.hex}

    @app.get("/api/recordings/{key}/download")
    def download_recording(key: UUID):
        with monitor.lock:
            if monitor.recorder.active and monitor.recorder.id == key.hex:
                raise HTTPException(409, "기록 종료 후 JSON을 내려받을 수 있습니다.")
        path = monitor.recorder.export(key.hex)
        return FileResponse(path, media_type="application/json", filename=path.name)

    def store_region(region, number=None):
        try:
            return {"id": monitor.set_region(region, number)}
        except ValueError as error:
            raise HTTPException(422, str(error)) from error

    @app.post("/api/tables", status_code=204)
    def add_table(group: TableGroup):
        try:
            monitor.add_table(group)
        except ValueError as error:
            raise HTTPException(422, str(error)) from error

    @app.put("/api/tables/{number}/region", status_code=204)
    def redraw_table(number: int, region: Region):
        try:
            monitor.redraw_table(number, region)
        except ValueError as error:
            raise HTTPException(422, str(error)) from error

    @app.delete("/api/tables/{number}", status_code=204)
    def remove_table(number: int):
        monitor.remove_table(number)

    @app.post("/api/seats", status_code=201)
    def add(region: Region):
        return store_region(region)

    @app.put("/api/seats/{number}/region")
    def redraw(number: int, region: Region):
        result = store_region(region, number)
        if region.move_by is not None:
            result["anchors_moved"] = True
        return result

    @app.put("/api/seats/{number}/name")
    def rename(number: int, body: SeatName):
        monitor.rename(number, body.name)
        return {"id": number}

    @app.put("/api/seats/{number}/occupied-threshold")
    def set_threshold(number: int, body: OccupiedThreshold):
        monitor.set_occupied_threshold(number, body)
        return {"id": number}

    @app.patch("/api/seats/{number}/thresholds")
    def set_thresholds(number: int, body: SeatThresholds):
        monitor.set_thresholds(number, body)
        return {"id": number}

    @app.post("/api/seats/{number}/thresholds/preview")
    def preview(number: int, body: SeatThresholds):
        return monitor.preview_thresholds(number, body)

    @app.post("/api/seats/{number}/debug-samples", status_code=204)
    def debug_sample(number: int, body: Reference):
        monitor.debug_sample(number, body.kind)

    @app.delete("/api/seats/{number}/debug-samples", status_code=204)
    def clear_samples(number: int):
        monitor.debug_sample(number, None)

    @app.post("/api/seats/{number}/reference")
    def capture(number: int, reference: Reference):
        monitor.capture(number, reference.kind)
        return {"id": number}

    @app.post("/api/seats/{number}/empty-poses", status_code=204)
    def add_empty_pose(number: int):
        monitor.update_empty_pose(number)

    @app.put("/api/seats/{number}/anchors", status_code=204)
    def set_anchors(number: int, body: Anchors):
        monitor.set_anchors(number, body.points)

    @app.delete("/api/seats/{number}/empty-poses/{pose_id}", status_code=204)
    def remove_empty_pose(number: int, pose_id: str):
        monitor.update_empty_pose(number, remove_id=pose_id)

    @app.delete("/api/seats/{number}", status_code=204)
    def remove(number: int):
        monitor.remove(number)

    return app


def main():
    session = Path(sys.argv[1])
    from camera_dashboard import make_project_dashboard
    from lab_network import DASHBOARD_HOST, DASHBOARD_URL

    report = json.loads((session / "hardware.json").read_text())
    app = make_project_dashboard(report, ROOT / "lab-data/project", session)
    url = DASHBOARD_URL + "/live"
    server = uvicorn.Server(uvicorn.Config(app, host=DASHBOARD_HOST, port=5174, access_log=False))

    def open_dashboard():
        while not server.started:
            time.sleep(0.15)
        print(f"프로젝트 환경  {url}\n종료하려면 터미널에서 Ctrl+C를 누르세요.", flush=True)
        webbrowser.open(url)

    threading.Thread(target=open_dashboard, daemon=True).start()
    server.run()


if __name__ == "__main__":
    main()
