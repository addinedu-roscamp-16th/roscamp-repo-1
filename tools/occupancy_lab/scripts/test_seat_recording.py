import json
import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace

from fastapi.testclient import TestClient

import project_mode
import seat_recording
from project_mode import SeatMonitor, create_app
from test_project_mode import RECT, scene


def test_record_mark_preview_and_export_without_view_polling(tmp_path, monkeypatch):
    now = 10.
    clock = SimpleNamespace(monotonic=lambda: now, strftime=time.strftime)
    monkeypatch.setattr(project_mode, "time", clock)
    monkeypatch.setattr(seat_recording, "time", clock)
    monkeypatch.setattr(project_mode, "capture_frames", lambda *args: nullcontext())
    directory = tmp_path/"evidence"
    monitor = SeatMonitor(tmp_path/"seats", (160,90), recording_dir=directory, camera_id="usb-A")
    monitor.update(scene(), now)
    monitor.add(RECT)
    monitor.capture(1, "empty")
    monitor.update(scene(True), now)
    monitor.capture(1, "occupied")
    with TestClient(create_app(monitor, None)) as client:
        start = client.post("/api/recordings", json={"seat_id":1}).json()
        assert start["active"] and start["samples"] == 1
        key = start["id"]
        api = "/api/recordings/"+key
        assert client.post("/api/recordings", json={"seat_id":1}).json() == start
        assert client.get(api+"/download").status_code == 409
        assert client.post(api+"/marks",json={"label":"occupied","note":"초록 면"}).is_success
        for _ in range(10):
            now += .5
            monitor.update(scene(True), now)
        trial = {"weights_rgb":[2,1,1], "occupied_min_override_pct":75}
        assert client.post(api+"/seats/1/preview",json=trial).is_success
        assert monitor.seats[1].weights_rgb == (1,1,1)
        assert client.post(api+"/marks",json={"label":"occluded"}).is_success
        now += 1
        monitor.update(None,now)
        # All periodic samples were collected on the camera worker's update path.
        journal, = directory.glob("*.jsonl")
        last = json.loads(journal.read_text().splitlines()[-1])
        assert last["hold_reason"] == "NO_FRAME" and last["gap_pp"] is None
        assert last["empty_difference_rgb"] is None and not last["live"]
        assert client.get("/api/view").json()["recording"]["samples"] == 7
        assert client.post(api+"/stop").is_success and client.post(api+"/stop").is_success
        final = client.get(api+"/download")
        doc = final.json()
        assert "attachment;" in final.headers["content-disposition"]
        assert doc == json.loads(next(directory.glob("*.json")).read_text())
        assert doc["session"]["camera_id"]=="usb-A" and doc["session"]["seat_id"]==1
        assert doc["summary"]["sample_count"] == 7
        assert doc["summary"]["outcomes_by_label"]["occupied"]["OCCUPIED"] > 0
        assert doc["summary"]["score_ranges_by_label"]["occupied"]["occupied_similarity_pct"] == [100,100]
        assert len([r for r in doc["events"] if r["type"]=="preview"]) == 1
        assert any(r.get("note")=="초록 면" for r in doc["events"])
        assert "data:image" not in final.text and '"image"' not in final.text
        new = client.post("/api/recordings",json={"seat_id":1}).json()["id"]
        assert new != key and client.post(api+"/stop").status_code == 409
        assert client.post(api+"/marks",json={"label":"empty"}).status_code == 409
        assert client.delete("/api/seats/1").is_success
        assert client.get("/api/recordings/"+new+"/download").json()["summary"]["reason"]=="seat_removed"


def test_camera_shutdown_finishes_an_active_recording(tmp_path):
    closed = threading.Event()
    class Source:
        def read(self, timeout):
            return not closed.wait(.02), scene()
        def release(self):
            closed.set()
    monitor = SeatMonitor(tmp_path, (160,90))
    monitor.update(scene(), time.monotonic())
    monitor.add(RECT)
    with TestClient(create_app(monitor, Source)) as client:
        assert client.post("/api/recordings", json={"seat_id":1}).is_success
    doc = json.loads(next((tmp_path/"recordings").glob("*.json")).read_text())
    assert doc["summary"]["reason"] == "camera_stopped"
