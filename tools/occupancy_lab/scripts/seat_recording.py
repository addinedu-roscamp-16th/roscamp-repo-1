"""On-demand, camera-local diagnostic recordings. The journal can be tailed during a trial."""
import json
import time
from collections import Counter
from datetime import datetime
from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4

from fastapi import HTTPException


class SeatRecorder:
    """Call mutations under the camera monitor's lock. Export a closed journal outside it."""

    def __init__(self, directory, camera_id):
        self.directory = Path(directory)
        self.camera_id = camera_id
        self.id = None
        self.seat_id = None
        self.active = False
        self.error = None
        self.label = "unmarked"
        self.count = 0

    def status(self):
        return dict(id=self.id, seat_id=self.seat_id, active=self.active, samples=self.count,
                    label=self.label, error=self.error)

    def path(self, key, suffix):
        return self.directory / f"seat-trial-{key}.{suffix}"

    def append(self, key, started, kind, fields):
        row = dict(type=kind, at=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                   elapsed_s=round(time.monotonic()-started, 3), **fields)
        payload = (json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":"))+"\n").encode("utf-8")
        with self.path(key, "jsonl").open("ab", buffering=0) as stream:
            start = stream.tell()
            try:
                if stream.write(payload) != len(payload):
                    raise OSError("저장 공간이 부족합니다.")
            except OSError:
                stream.truncate(start)
                raise

    def write(self, kind, **fields):
        self.append(self.id, self.started, kind, fields)

    def start(self, seat, size, enter, leave):
        if self.active:
            if self.seat_id != seat.number:
                raise HTTPException(409, "이 카메라에서 진행 중인 기록을 먼저 종료하세요.")
            return
        self.directory.mkdir(parents=True, exist_ok=True)
        key, started = uuid4().hex, time.monotonic()
        header = dict(camera_id=self.camera_id, seat_id=seat.number, seat_name=seat.display_name,
                      size=size, rect=seat.rect, polygon=seat.polygon, enter_seconds=enter,
                      leave_seconds=leave, sample_interval_s=1)
        self.append(key, started, "start", header)
        self.id = key
        self.seat_id, self.count, self.label, self.error = seat.number, 0, "unmarked", None
        self.started = self.next_sample = started
        self.outcomes = {}
        self.score_ranges = {}
        self.hold_reasons = Counter()
        self.active = True

    def check(self, key):
        if key != self.id or not self.active:
            raise HTTPException(409, "이 기록은 이미 종료되었습니다.")

    def mark(self, key, label, note):
        self.check(key)
        self.write("mark", label=label, note=note)
        self.label = label

    def sample(self, seat, live, now, revision):
        if not self.active or now < self.next_sample:
            return
        self.next_sample = now + 1
        state = seat.state(live)
        empty, occupied = state["empty_similarity_pct"], state["occupied_similarity_pct"]
        gap = abs(occupied-empty) if occupied is not None and empty is not None else None
        try:
            self.write("sample", label=self.label, live=live, **state, gap_pp=gap, camera_revision=revision,
                       candidate=seat.candidate if live else None,
                       empty_difference_rgb=seat.empty_rgb if live else None,
                       occupied_difference_rgb=seat.occupied_rgb if live else None,
                       reference_difference_rgb=seat.reference_rgb)
        except OSError as exc:
            self.error = "기록 쓰기 실패: " + str(exc)
            return
        self.count += 1
        self.outcomes.setdefault(self.label, Counter())[state["status"]] += 1
        if state["hold_reason"]:
            self.hold_reasons[state["hold_reason"]] += 1
        ranges = self.score_ranges.setdefault(self.label, {})
        for name, value in (("empty_similarity_pct", empty), ("occupied_similarity_pct", occupied),
                            ("gap_pp", gap), ("changed_area_pct", state["changed_area_pct"])):
            if value is not None:
                low, high = ranges.get(name, (value, value))
                ranges[name] = (min(low, value), max(high, value))

    def stop(self, key, reason):
        if not self.active and key == self.id:
            return
        self.check(key)
        self.write("stop", reason=reason, sample_count=self.count, outcomes_by_label=self.outcomes,
                   score_ranges_by_label=self.score_ranges, hold_reasons=self.hold_reasons, recording_error=self.error)
        self.active = False

    def export(self, key):
        """Publish a normal JSON document without loading all samples into memory."""
        path = self.path(key, "json")
        if path.is_file():
            return path
        journal = self.path(key, "jsonl")
        if not journal.is_file():
            raise HTTPException(404, "기록 파일을 찾을 수 없습니다.")
        tmp = None
        try:
            with journal.open(encoding="utf-8") as source, NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=self.directory, delete=False
            ) as out:
                tmp = Path(out.name)
                header = json.loads(next(source))
                out.write('{"format_version":1,"session":' + json.dumps(header, ensure_ascii=False) + ',"events":[\n')
                separator = ""
                for line in source:
                    event = json.loads(line)
                    if event["type"] == "stop":
                        summary = event
                        break
                    out.write(separator + line.rstrip("\n"))
                    separator = ",\n"
                else:
                    raise HTTPException(409, "기록 종료 후 JSON을 내려받을 수 있습니다.")
                out.write('\n],"summary":' + json.dumps(summary, ensure_ascii=False) + '}\n')
            tmp.replace(path)
        finally:
            if tmp is not None:
                tmp.unlink(missing_ok=True)
        return path
