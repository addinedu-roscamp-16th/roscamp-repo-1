"""Project calibration, occupancy timing and the local operator API."""
import base64
import json
import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from fastapi import HTTPException
from fastapi.testclient import TestClient

from project_mode import OccupiedThreshold, Region, SeatMonitor, SeatThresholds, create_app


def scene(occupied=False):
    image = np.full((90, 160, 3), (42, 54, 65), np.uint8)
    cv2.rectangle(image, (21, 14), (70, 70), (65, 102, 145), -1)
    if occupied:
        cv2.circle(image, (44, 28), 12, (180, 190, 220), -1)
        cv2.rectangle(image, (26, 40), (62, 69), (165, 60, 30), -1)
    return image


RECT = (20, 12, 72, 72)


@pytest.fixture
def calibrated(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    now = time.monotonic()
    monitor.update(scene(), now)
    number = monitor.add(RECT)
    monitor.capture(number, "empty")
    monitor.update(scene(True), time.monotonic())
    monitor.capture(number, "occupied")
    return monitor


def test_enter_leave_and_independent_seats(calibrated):
    monitor = calibrated
    right = (90, 12, 142, 72)
    empty, occupied = scene(), scene(True)
    empty[:, 80:] = scene()[:, :80]
    occupied[:, 80:] = scene(True)[:, :80]
    monitor.update(empty, time.monotonic())
    second = monitor.add(right)
    monitor.capture(second, "empty")
    monitor.update(occupied, time.monotonic())
    monitor.capture(second, "occupied")

    start = time.monotonic()
    for t in range(25):
        monitor.update(empty, start+t/2)
    assert [s.status for s in monitor.seats.values()] == ["AVAILABLE", "AVAILABLE"]
    left_occupied = empty.copy()
    left_occupied[:, :80] = scene(True)[:, :80]
    for t in range(8):
        monitor.update(left_occupied, start+12.5+t/2)
        assert monitor.seats[1].status == "PENDING_OCCUPIED"
    monitor.update(left_occupied, start+16.5)
    assert [s.status for s in monitor.seats.values()] == ["OCCUPIED", "AVAILABLE"]
    for t in range(24):
        monitor.update(empty, start+17+t/2)
        assert monitor.seats[1].status == "PENDING_AVAILABLE"
    monitor.update(empty, start+29)
    assert monitor.seats[1].status == "AVAILABLE"


def test_unknown_and_lost_video_reset_pending_time(calibrated):
    monitor = calibrated
    seat = monitor.seats[1]
    start = time.monotonic()
    for t in range(7):
        monitor.update(scene(True), start+t/2)
    monitor.update(np.full_like(scene(), 230), start+3.5)
    assert seat.status == "UNKNOWN"
    ambiguous = cv2.addWeighted(scene(), .5, scene(True), .5, 0)
    monitor.update(ambiguous, start+4)
    assert seat.status == "UNKNOWN"
    for t in range(7):
        monitor.update(scene(True), start+4.5+t/2)
    assert seat.status == "PENDING_OCCUPIED"
    monitor.update(scene(True), start+20)
    assert seat.status == "PENDING_OCCUPIED"
    monitor.update(None, start+21)
    assert monitor.view()["live"] is False and monitor.view()["seats"][0]["status"] == "UNKNOWN"
    with pytest.raises(HTTPException, match="프레임"):
        monitor.capture(1, "empty")


def test_reference_validation_and_persistence(calibrated, tmp_path):
    monitor = calibrated
    monitor.update(scene(True), time.monotonic())
    with pytest.raises(HTTPException, match="너무 비슷"):
        monitor.capture(1, "empty")
    restored = SeatMonitor(tmp_path, (160, 90))
    seat = restored.seats[1]
    assert seat.rect == RECT and seat.ready
    np.testing.assert_array_equal(seat.empty, monitor.seats[1].empty)
    assert seat.status == "UNKNOWN"
    restored.update(np.zeros((10, 20, 3), np.uint8), time.monotonic())
    assert not restored.view()["live"]
    restored.remove(1)
    assert not SeatMonitor(tmp_path, (160, 90)).seats


def test_comparison_percentages_through_capture_and_reconnect(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    empty = np.full_like(scene(), 30)
    attached = np.full_like(empty, 81)  # 51 of 255 levels = 20%
    monitor.update(empty, time.monotonic())
    number = monitor.add(RECT)

    def read_scores(m):
        seat = m.view()["seats"][0]
        return (seat["reference_change_pct"], seat["empty_similarity_pct"], seat["occupied_similarity_pct"])

    assert read_scores(monitor) == (None, None, None)
    monitor.capture(number, "empty")
    assert read_scores(monitor) == (None, 100, None)
    monitor.update(attached, time.monotonic())
    assert read_scores(monitor) == (None, 80, None)
    monitor.capture(number, "occupied")
    assert read_scores(monitor) == (20, 80, 100)

    monitor.update(np.full_like(empty, 55), time.monotonic())
    assert monitor.view()["seats"][0]["status"] == "UNKNOWN"
    assert read_scores(monitor) == pytest.approx((20, 100 - 25*100/255, 100 - 26*100/255))
    monitor.update(np.full_like(empty, 132), time.monotonic())
    monitor.capture(number, "occupied")
    assert read_scores(monitor) == (40, 60, 100)
    with pytest.raises(HTTPException, match="부착 전후 차이 0.0%"):
        monitor.capture(number, "empty")
    assert read_scores(monitor) == (40, 60, 100)

    monitor.update(None, time.monotonic())
    assert read_scores(monitor) == (40, None, None)
    restored = SeatMonitor(tmp_path, (160, 90))
    assert read_scores(restored) == (40, None, None)
    restored.update(empty, time.monotonic())
    assert read_scores(restored) == (40, 100, 60)


def test_polygon_ignores_background_and_survives_reload(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    points = ((12, 10), (90, 10), (90, 35), (47, 35), (47, 72), (12, 72))
    mask = cv2.fillPoly(np.zeros((90, 160), np.uint8), [np.array(points, np.int32)], 255)
    empty = np.full_like(scene(), 30)
    monitor.update(empty, time.monotonic())
    number = monitor.set_region(Region(polygon=points))
    monitor.capture(number, "empty")
    background = empty.copy()
    background[mask == 0] = 245  # includes the notch inside the rectangle
    monitor.update(background, time.monotonic())
    assert monitor.view()["seats"][0]["empty_similarity_pct"] == 100
    with pytest.raises(HTTPException, match="너무 비슷"):
        monitor.capture(number, "occupied")
    attached = background.copy()
    attached[mask != 0] = 81
    monitor.update(attached, time.monotonic())
    monitor.capture(number, "occupied")
    restored = SeatMonitor(tmp_path, (160, 90))
    state = restored.view()["seats"][0]
    assert state["rect"] == (12, 10, 91, 73) and state["polygon"] == points
    assert state["reference_change_pct"] == pytest.approx(20)
    # Same seat translated three pixels right and two down.
    shifted = cv2.warpAffine(attached, np.float32([[1, 0, 3], [0, 1, 2]]), (160, 90))
    start = time.monotonic()
    for n in range(9):
        restored.update(shifted, start + n/2)
    assert restored.view()["seats"][0]["status"] == "OCCUPIED"
    for n in range(25):
        restored.update(background, start + 4.5 + n/2)
    assert restored.view()["seats"][0]["status"] == "AVAILABLE"


def test_redraw_legacy_seat_recalibrates_only_after_valid_save(calibrated, tmp_path):
    monitor = calibrated
    for points in ([(20, 12), (70, 12)], [(20, 12), (70, 70), (70, 12), (20, 70)],
                   [(20, 12), (70, 12), (160, 75)], [(20, 12), (25, 12), (28, 12)]):
        with pytest.raises(ValueError):
            monitor.set_region(Region(polygon=points), 1)
        assert monitor.seats[1].ready
    shape = Region(polygon=[(20, 12), (71, 12), (71, 71), (20, 51)])
    monitor.set_region(shape, 1)
    state = SeatMonitor(tmp_path, (160, 90)).view()["seats"][0]
    assert state["id"] == 1 and state["polygon"] == shape.polygon
    assert state["status"] == "UNCALIBRATED"
    assert state["empty"] is False and state["occupied"] is False
    assert state["reference_change_pct"] is None


def test_rename_preserves_state_and_reuses_vacant_numbers(calibrated, tmp_path):
    monitor = calibrated
    start = time.monotonic()
    for n in range(9):
        monitor.update(scene(True), start + n/2)
    previous = monitor.view()["seats"][0]
    assert previous["name"] == "좌석 1" and previous["status"] == "OCCUPIED"
    monitor.rename(1, "  창가 왼쪽  ")
    assert monitor.view()["seats"][0] == {**previous, "name": "창가 왼쪽"}
    restored = SeatMonitor(tmp_path, (160, 90))
    assert restored.seats[1].display_name == "창가 왼쪽" and restored.seats[1].ready
    monitor.set_region(Region(polygon=((20, 12), (60, 12), (35, 52))), 1)
    assert monitor.seats[1].display_name == "창가 왼쪽"
    assert monitor.add(RECT) == 2
    with pytest.raises(HTTPException, match="이미 사용"):
        monitor.rename(2, "창가 왼쪽")
    with pytest.raises(HTTPException, match="이름"):
        monitor.rename(2, " ")
    monitor.remove(1)
    assert monitor.add(RECT) == 1
    seats = monitor.view()["seats"]
    assert [s["name"] for s in seats] == ["좌석 1", "좌석 2"]
    assert not seats[0]["empty"] and not seats[0]["occupied"]
    monitor.remove(1)
    monitor.rename(2, "좌석 1")
    assert monitor.add(RECT) == 1
    assert monitor.seats[1].display_name != monitor.seats[2].display_name


def test_hold_reasons_and_local_status_report(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    def show(colour):
        frame = np.zeros_like(scene())
        frame[:] = colour
        monitor.update(frame, time.monotonic())

    show((50, 50, 50))
    monitor.add(RECT)
    monitor.capture(1, "empty")
    show((100, 100, 100))
    monitor.capture(1, "occupied")
    for colour, reason in [((75,75,75), "CLOSE_MATCHES"), ((240,240,240), "LOW_MATCH"),
                           ((0,75,150), "LOW_AND_CLOSE"), ((100,100,100), None)]:
        show(colour)
        seat = monitor.view()["seats"][0]
        assert seat["hold_reason"] == reason
        assert (seat["status"] == "UNKNOWN") == bool(reason)
        assert seat["min_similarity_pct"] == pytest.approx(100 - 28*100/255)
        assert seat["min_gap_pp"] == pytest.approx(10*100/255)
        path = tmp_path / "seat-status.json"
        monitor.save_status(path)
        report = json.loads(path.read_text())
        assert report["live"] and report["observed_at"]
        assert report["seats"][0]["hold_reason"] == reason
        assert "image" not in report and "rect" not in report["seats"][0]
    monitor.update(None, time.monotonic())
    monitor.save_status(path)
    report = json.loads(path.read_text())
    assert not report["live"] and report["seats"][0]["hold_reason"] == "NO_FRAME"
    assert report["seats"][0]["empty_similarity_pct"] is None


def test_seat_occupied_threshold_and_confirmation_after_reload(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    empty = np.full_like(scene(), 80)
    occupied = np.full_like(empty, (121,122,121))
    # Like the USB screenshot: 84.7% empty, 88.6% occupied, separation 16.2%.
    current = np.full_like(empty, (65,116,146))
    start = time.monotonic()
    monitor.update(empty, start)
    monitor.add(RECT)
    monitor.capture(1, "empty")
    monitor.update(occupied, start)
    monitor.capture(1, "occupied")
    monitor.update(current, start)
    seat = monitor.view()["seats"][0]
    assert seat["occupied_min_override_pct"] is None and seat["hold_reason"] == "LOW_MATCH"
    assert round(seat["empty_similarity_pct"],1) == 84.7
    assert round(seat["occupied_similarity_pct"],1) == 88.6
    monitor.set_occupied_threshold(1, OccupiedThreshold(min_pct=88))
    monitor = SeatMonitor(tmp_path, (160, 90))
    for n in range(9):
        monitor.update(current, start + n/2)
        assert monitor.seats[1].status == ("PENDING_OCCUPIED" if n < 8 else "OCCUPIED")
    # Same 88.6% score for the empty reference still has to meet the automatic cutoff.
    monitor.update(np.full_like(empty,(136,86,55)), start+4.1)
    assert monitor.seats[1].hold_reason == "LOW_MATCH"
    monitor.update(cv2.addWeighted(empty,.5,occupied,.5,0), start+4.2)
    assert monitor.seats[1].hold_reason == "CLOSE_MATCHES"
    for n in range(25):
        monitor.update(empty, start+4.5+n/2)
    assert monitor.seats[1].status == "AVAILABLE"
    monitor.set_occupied_threshold(1, OccupiedThreshold(min_pct=None))
    restored = SeatMonitor(tmp_path, (160, 90))
    restored.update(current, start+17)
    assert restored.seats[1].occupied_min_override_pct is None
    assert restored.seats[1].hold_reason == "LOW_MATCH"


def test_manual_gap_requires_a_clear_lead_and_restores_automatic_limit(tmp_path):
    monitor = SeatMonitor(tmp_path, (160,90))
    start = time.monotonic()
    def observe(value, when):
        monitor.update(np.full_like(scene(), value), when)

    observe(30, start)
    monitor.add(RECT)
    monitor.capture(1, "empty")
    observe(81, start)
    monitor.capture(1, "occupied")
    observe(54, start)
    # 24 versus 27 BGR levels from the two references: a 1.18 percentage point lead.
    assert monitor.seats[1].hold_reason == "CLOSE_MATCHES"
    monitor.set_thresholds(1, SeatThresholds(min_gap_override_pp=1))
    for tick in range(25):
        observe(54, start + tick/2)
    assert monitor.seats[1].status == "AVAILABLE"
    observe(55, start+12.5)
    assert monitor.seats[1].hold_reason == "CLOSE_MATCHES"  # 0.39 pp
    monitor.set_thresholds(1, SeatThresholds(min_gap_override_pp=None))
    observe(54, start+13)
    assert monitor.seats[1].hold_reason == "CLOSE_MATCHES"


def test_live_weight_preview_replays_samples_without_changing_calibration_or_timer(tmp_path):
    monitor = SeatMonitor(tmp_path, (160,90))
    start = time.monotonic()
    empty = np.full_like(scene(), (30,80,30))  # BGR
    occupied = np.full_like(empty, (150,80,150))
    shifted = np.full_like(empty, (150,80,30))  # blue agrees with occupied, red agrees with empty
    monitor.update(empty, start)
    monitor.add(RECT)
    monitor.capture(1, "empty")
    monitor.update(occupied, start)
    monitor.capture(1, "occupied")
    monitor.update(empty, start)
    monitor.debug_sample(1, "empty")
    monitor.update(shifted, start)
    monitor.debug_sample(1, "occupied")
    saved_bytes = (tmp_path/"1.npz").read_bytes()
    snapshot = monitor.status()
    seat = monitor.seats[1]
    pending = (seat.confirmed, seat.candidate, seat.since)
    blue = SeatThresholds(weights_rgb=(0,0,1))
    preview = monitor.preview_thresholds(1, blue)
    assert preview["candidate"] == "OCCUPIED" and preview["occupied_similarity_pct"] == 100
    assert preview["samples"]["occupied"] == dict(OCCUPIED=1, AVAILABLE=0, UNKNOWN=0)
    assert preview["samples"]["empty"]["AVAILABLE"] == 1
    assert preview["saved_samples"]["occupied"]["UNKNOWN"] == 1
    red = monitor.preview_thresholds(1, SeatThresholds(weights_rgb=(1,0,0)))
    assert red["candidate"] == "AVAILABLE" and red["samples"]["occupied"]["AVAILABLE"] == 1
    green = monitor.preview_thresholds(1, SeatThresholds(weights_rgb=(0,1,0)))
    assert green["candidate"] == "UNKNOWN" and green["reason"] == "WEAK_REFERENCES"
    assert preview["reference_change_rgb_pct"] == pytest.approx([120/255*100,0,120/255*100])
    assert monitor.status() == snapshot and (seat.confirmed,seat.candidate,seat.since) == pending
    assert (tmp_path/"1.npz").read_bytes() == saved_bytes

    monitor.set_thresholds(1, blue)
    for tick in range(9):
        monitor.update(shifted, start+tick/2)
    assert monitor.seats[1].status == "OCCUPIED"
    assert monitor.preview_thresholds(1, blue)["saved_samples"] == preview["samples"]
    restored = SeatMonitor(tmp_path, (160,90))
    assert restored.seats[1].weights_rgb == (0,0,1) and not restored.seats[1].debug_samples
    np.testing.assert_array_equal(restored.seats[1].occupied, seat.occupied)
    monitor.update(None, start+5)
    offline = monitor.preview_thresholds(1, blue)
    assert not offline["live"] and offline["reason"] == "NO_FRAME" and offline["occupied_similarity_pct"] is None
    assert offline["samples"] == preview["samples"]
    with pytest.raises(HTTPException, match="프레임"):
        monitor.debug_sample(1, "empty")
    monitor.update(empty, time.monotonic())
    monitor.capture(1, "empty")
    assert not monitor.seats[1].debug_samples


def test_operator_api(tmp_path):
    class Source:
        def __init__(self):
            self.frame = scene()
            self.closed = threading.Event()

        def read(self, timeout):
            self.closed.wait(.02)
            return not self.closed.is_set(), self.frame

        def release(self):
            self.closed.set()

    source = Source()
    monitor = SeatMonitor(tmp_path, (160, 90))
    report_path = tmp_path / "seat-status.json"
    with TestClient(create_app(monitor, lambda: source, report_path)) as client:
        assert "프로젝트 환경" in client.get("/live").text
        def wait_for_image(frame):
            for _ in range(40):
                data = client.get("/api/view").json()
                if data["image"]:
                    jpg = base64.b64decode(data["image"].split(",")[1])
                    preview = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    if np.allclose(preview[52, 44], frame[52, 44], atol=8):
                        return data
                time.sleep(.03)
            pytest.fail("camera preview did not update")

        assert wait_for_image(source.frame)["live"]
        assert json.loads(report_path.read_text())["live"]
        assert client.post("/api/seats", json={"rect":[0, 0, 0, 3]}).status_code == 422
        created = client.post("/api/seats", json={"rect":RECT})
        assert created.status_code == 201
        path = "/api/seats/" + str(created.json()["id"])
        polygon = [[20,12], [71,12], [71,71], [32,71], [20,49]]
        assert client.post("/api/seats", json={"polygon": polygon[:2]}).status_code == 422
        second = client.post("/api/seats", json={"polygon": polygon})
        assert second.status_code == 201
        assert client.delete("/api/seats/" + str(second.json()["id"])).status_code == 204
        assert client.put(path+"/region", json={"polygon":polygon}).status_code == 200
        assert client.get("/api/view").json()["seats"][0]["status"] == "UNCALIBRATED"
        assert client.post(path+"/reference", json={"kind":"empty"}).status_code == 200
        assert client.post(path+"/reference", json={"kind":"occupied"}).status_code == 422
        source.frame = scene(True)
        wait_for_image(source.frame)
        assert client.post(path+"/reference", json={"kind":"occupied"}).status_code == 200
        state = client.get("/api/view").json()["seats"][0]
        assert state["polygon"] == polygon
        assert state["empty"] and state["occupied"]
        assert state["occupied_similarity_pct"] == 100
        assert state["empty_similarity_pct"] == pytest.approx(100 - state["reference_change_pct"])
        assert client.put(path+"/name", json={"name":"왼쪽 의자"}).status_code == 200
        renamed = client.get("/api/view").json()["seats"][0]
        assert renamed["name"] == "왼쪽 의자" and renamed["occupied_similarity_pct"] == 100
        for bad in (-1, 101, "NaN", "abc"):
            assert client.put(path+"/occupied-threshold", json={"min_pct":bad}).status_code == 422
        assert client.put(path+"/occupied-threshold", json={"min_pct":88}).status_code == 200
        assert client.get("/api/view").json()["seats"][0]["occupied_min_override_pct"] == 88
        assert client.put(path+"/occupied-threshold", json={"min_pct":None}).status_code == 200
        assert client.get("/api/view").json()["seats"][0]["occupied_min_override_pct"] is None
        for bad in ([0,0,0],[-1,1,1],[1,1,6],[1,1],[1,"NaN",1]):
            assert client.post(path+"/thresholds/preview",json={"weights_rgb":bad}).status_code==422
            assert client.patch(path+"/thresholds",json={"weights_rgb":bad}).status_code==422
        assert client.post(path+"/debug-samples",json={"kind":"occupied"}).status_code==204
        trial = client.post(path+"/thresholds/preview",json={"weights_rgb":[2,1,1]}).json()
        assert trial["candidate"]=="OCCUPIED" and trial["samples"]["occupied"]["OCCUPIED"]==1
        assert client.get("/api/view").json()["seats"][0]["weights_rgb"]==[1,1,1]
        assert client.patch(path+"/thresholds",json={"weights_rgb":[2,1,1]}).is_success
        assert client.get("/api/view").json()["seats"][0]["weights_rgb"]==[2,1,1]
        assert client.delete(path+"/debug-samples").status_code==204
        assert not any(client.post(path+"/thresholds/preview",json={}).json()["samples"]["occupied"].values())
        assert client.delete(path).status_code == 204
        assert not client.get("/api/view").json()["seats"]
    assert source.closed.is_set()


def test_empty_change_preview_persistence_and_recording(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    now = time.monotonic()
    monitor.update(scene(), now)
    monitor.add(RECT)
    monitor.capture(1, "empty")
    monitor.debug_sample(1, "empty")
    monitor.update(scene(True), now)
    monitor.debug_sample(1, "occupied")
    trial = SeatThresholds(method="empty_change")
    prediction = monitor.preview_thresholds(1, trial)
    assert prediction["saved_status"] == "UNCALIBRATED"
    assert prediction["occupied_similarity_pct"] is None
    assert prediction["candidate"] == "OCCUPIED"
    assert prediction["changed_area_pct"] > 15
    assert prediction["samples"]["occupied"]["OCCUPIED"] == prediction["samples"]["empty"]["AVAILABLE"] == 1
    insensitive = monitor.preview_thresholds(1, SeatThresholds(method="empty_change", pixel_delta=255))
    assert insensitive["changed_area_pct"] == 0 and insensitive["samples"]["occupied"]["AVAILABLE"] == 1
    assert monitor.seats[1].method == "reference_pair"
    with pytest.raises(HTTPException, match="작아야"):
        monitor.set_thresholds(1, SeatThresholds(empty_area_max_pct=15))
    monitor.set_thresholds(1, trial)
    restored = SeatMonitor(tmp_path, monitor.size)
    seat = restored.seats[1]
    assert seat.occupied is None and seat.ready
    recorder = restored.recorder
    recorder.start(seat, restored.size, 4, 12)
    recorder.mark(recorder.id, "occupied", "")
    start = time.monotonic()
    for tick in range(9):
        restored.update(scene(True), start + tick/2)
        assert seat.status == ("PENDING_OCCUPIED" if tick < 8 else "OCCUPIED")
    recorder.mark(recorder.id, "empty", "")
    for tick in range(25):
        restored.update(scene(), start + 4.5 + tick/2)
        assert seat.status == ("PENDING_AVAILABLE" if tick < 24 else "AVAILABLE")
    restored.update(None, start+17)
    assert restored.status()["seats"][0]["changed_area_pct"] is None
    recorder.stop(recorder.id, "test")
    log = json.loads(recorder.export(recorder.id).read_text())
    ranges = log["summary"]["score_ranges_by_label"]
    assert ranges["occupied"]["changed_area_pct"] == pytest.approx([prediction["changed_area_pct"]]*2)
    assert ranges["empty"]["changed_area_pct"] == [0, 0]
    sample = next(e for e in log["events"] if e["type"] == "sample")
    assert sample["method"] == "empty_change" and sample["changed_area_pct"] > sample["occupied_area_min_pct"]


def test_change_area_uses_only_polygon_and_holds_between_limits(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    empty = np.full_like(scene(), 100)
    monitor.update(empty, time.monotonic())
    monitor.set_region(Region(polygon=[(10, 10), (90, 10), (10, 80)]))
    monitor.capture(1, "empty")
    monitor.set_thresholds(1, SeatThresholds(method="empty_change"))
    seat = monitor.seats[1]
    frame = empty.copy()
    frame[55:76, 62:85] = 240  # inside bounding rectangle, outside triangle
    def preview():
        monitor.update(frame, time.monotonic())
        return monitor.preview_thresholds(1, SeatThresholds())
    assert preview()["changed_area_pct"] == 0
    frame[16:32, 16:32] = 220
    result = preview()
    assert 5 < result["changed_area_pct"] < 15
    assert result["candidate"] == "UNKNOWN" and result["reason"] == "CHANGE_BAND"
    assert seat.status == "UNKNOWN" and seat.candidate is None


def test_empty_poses_resolve_equal_area_for_a_moved_chair_and_an_object(tmp_path, monkeypatch):
    import project_mode
    now = time.monotonic()
    monkeypatch.setattr(project_mode, "time", SimpleNamespace(monotonic=lambda: now, strftime=time.strftime))
    base = np.full((64, 64, 3), 90, np.uint8)
    base[18:46, 6:18] = 190
    moved = base.copy()
    moved[18:46, 6:18] = 90
    moved[18:46, 24:36] = 190
    occupied = base.copy()
    occupied[18:46, 24:36] = 190
    occupied[18:46, 44:56] = 190
    monitor = SeatMonitor(tmp_path, (64, 64))
    monitor.update(base, now)
    monitor.add((0, 0, 64, 64))
    monitor.capture(1, "empty")
    monitor.set_thresholds(1, SeatThresholds(method="empty_change"))
    for frame, label in [(occupied, "occupied"), (moved, "empty")]:
        monitor.update(frame, now)
        monitor.debug_sample(1, label)
    monkeypatch.setattr(project_mode, "capture_frames", lambda *args: nullcontext())
    with TestClient(create_app(monitor, None)) as client:
        url = "/api/seats/1/empty-poses"
        def preview():
            return client.post("/api/seats/1/thresholds/preview", json={}).json()
        before = preview()
        assert before["scene_areas_pct"]["empty"] == before["scene_areas_pct"]["occupied"]
        assert before["candidate"] == "OCCUPIED"
        assert client.post(url).status_code == 204
        assert client.post(url).status_code == 204  # exact retry
        after = preview()
        assert after["empty_pose_count"] == 2 and after["matched_empty_pose"] == 2
        assert after["candidate"] == "AVAILABLE"
        assert after["scene_areas_pct"]["empty"] == [0]
        assert after["scene_areas_pct"]["occupied"] == before["scene_areas_pct"]["occupied"]
        assert after["samples"]["empty"]["AVAILABLE"] == after["samples"]["occupied"]["OCCUPIED"] == 1

        restored = SeatMonitor(tmp_path, (64, 64))
        revisit = np.roll(moved, 1, axis=1) + 2  # different empty frame, modest shift and lighting change
        start = now
        for tick in range(25):
            restored.update(revisit, start+tick/2)
        seat = restored.seats[1]
        assert seat.status == "AVAILABLE" and seat.state(True)["matched_empty_pose"] == 2
        for tick in range(9):
            restored.update(occupied, start+12.5+tick/2)
        assert seat.status == "OCCUPIED"
        key, = client.get("/api/view").json()["seats"][0]["extra_pose_ids"]
        assert client.delete(url+"/invalid").status_code == 404
        monitor.update(None, now)
        assert client.post(url).status_code == 409
        offline = preview()
        assert offline["matched_empty_pose"] is None and offline["pose_areas_pct"] == []
        assert client.delete(url+"/"+key).status_code == 204
        assert preview()["scene_areas_pct"] == before["scene_areas_pct"]
        assert len(SeatMonitor(tmp_path, (64, 64)).seats[1].empty_poses) == 1
        monitor.update(moved, now)
        assert client.post(url).status_code == 204
        monitor.set_region(Region(rect=(0, 0, 62, 62)), 1)
        assert SeatMonitor(tmp_path, (64, 64)).seats[1].empty_poses == ()


# --- evidence behind the confirmed state (what a sender may act on) -----------------------------

def drive(monitor, seat, verdicts, start, step=0.2):
    """Feed one frame per verdict: 'AVAILABLE'/'OCCUPIED' (definite), 'HELD' (ANCHOR_UNCHANGED) or a reason string."""
    states = []
    for n, verdict in enumerate(verdicts):
        match, reason = (verdict, None) if verdict in ("AVAILABLE", "OCCUPIED") else \
            ("UNKNOWN", "ANCHOR_UNCHANGED" if verdict == "HELD" else verdict)
        seat.classify = lambda *a, m=match, r=reason, **k: (m, r)
        monitor.update(scene(), start + n * step)
        states.append(seat.state(True, now=start + n * step))
    return states


@pytest.mark.parametrize("confirmed, opposite", [("AVAILABLE", "OCCUPIED"), ("OCCUPIED", "AVAILABLE")])
def test_evidence_follows_the_confirmed_state_through_candidate_hold_and_recovery(calibrated, confirmed, opposite):
    monitor = calibrated
    seat = monitor.seats[1]
    start = time.monotonic()
    states = drive(monitor, seat, [confirmed] * 80, start, 0.2)          # 16 s: confirmed either way
    assert states[-1]["status"] == confirmed and states[-1]["judged_age_s"] == 0.0 and states[-1]["evidence"] == "supported"
    supported = seat.supported_at
    t = start + 80 * 0.2

    # An opposite candidate (waiting for its confirmation time) is not evidence for the confirmed state.
    states = drive(monitor, seat, [opposite] * 5, t)
    assert all(s["status"] == "PENDING_" + opposite and s["judged_age_s"] is None and s["evidence"] == "contradicted"
               for s in states)
    assert seat.supported_at == supported                                 # the old evidence time did not move
    # A held frame right after it: the screen keeps the confirmed state, the evidence does not come back.
    held = drive(monitor, seat, ["HELD"], t + 1.0)[0]
    assert held["status"] == confirmed and held["judged_age_s"] is None and held["evidence"] == "held"
    assert seat.supported_at == supported
    # Opposite frames inside a long hold (an alternation, one opposite frame per second) never bring the evidence
    # back either. The frames keep coming every 0.2 s, so the camera stays live.
    states = drive(monitor, seat, (["HELD"] * 4 + [opposite]) * 12, t + 1.2)
    assert all(s["judged_age_s"] is None and s["status"] == confirmed for s in states if s["evidence"] == "held")
    assert all(s["judged_age_s"] is None for s in states)
    assert seat.supported_at == supported
    # A frame that supports the confirmed state again restores it at once, with a fresh time.
    resume = t + 1.2 + 60 * 0.2
    back = drive(monitor, seat, [confirmed], resume)[0]
    assert back["status"] == confirmed and back["judged_age_s"] == 0.0 and back["evidence"] == "supported"
    assert seat.supported_at == resume


def test_evidence_is_dropped_by_a_reset_and_when_the_camera_is_not_live(calibrated):
    monitor = calibrated
    seat = monitor.seats[1]
    start = time.monotonic()
    drive(monitor, seat, ["AVAILABLE"] * 80, start)
    state = drive(monitor, seat, ["LOW_MATCH"], start + 17)[0]
    assert state["status"] == "UNKNOWN" and state["judged_age_s"] is None and state["evidence"] is None
    assert seat.confirmed is None and seat.supported_at is None
    drive(monitor, seat, ["AVAILABLE"] * 80, start + 20)
    assert seat.state(False, now=start + 40)["judged_age_s"] is None
    assert seat.state(False, now=start + 40)["evidence"] is None


def test_evidence_age_grows_while_no_frame_arrives_and_never_goes_negative(calibrated):
    monitor = calibrated
    seat = monitor.seats[1]
    start = time.monotonic()
    drive(monitor, seat, ["AVAILABLE"] * 80, start)
    last = start + 79 * 0.2
    assert seat.state(True, now=last + 0.7)["judged_age_s"] == pytest.approx(0.7, abs=1e-6)
    assert seat.state(True, now=last - 5)["judged_age_s"] == 0.0


def test_evidence_age_is_not_rounded_so_limits_see_the_real_value(calibrated):
    monitor = calibrated
    seat = monitor.seats[1]
    start = time.monotonic()
    drive(monitor, seat, ["AVAILABLE"] * 80, start)
    last = start + 79 * 0.2
    age = seat.state(True, now=last + 0.504)["judged_age_s"]
    assert age == pytest.approx(0.504, abs=1e-9) and age > 0.5          # a rounded 0.50 would have passed a 0.5 s limit


def test_lab_calibration_reads_legacy_settings_and_updates_live_seat(calibrated, monkeypatch):
    import project_mode

    monkeypatch.setattr(project_mode, "capture_frames", lambda *args: nullcontext())
    monkeypatch.delenv("LAB_LIVE_METHOD", raising=False)
    directory = calibrated.directory / "compare"
    directory.mkdir()
    path = directory / "settings.json"
    thresholds = {"cell_threshold": 0.05, "empty_max": 20, "occupied_min": 25}
    path.write_text(json.dumps({"legacy": {}, "lab": {"common": thresholds, "seats": {"1": thresholds}}}))
    with TestClient(create_app(calibrated, None)) as client:
        calibrated.update(scene(), time.monotonic())
        assert calibrated.status()["seats"][0]["live_method"] == "rgb"
        assert client.post("/api/compare/reference", json={}).json() == {"seats": 1}
        calibrated.update(scene(), time.monotonic())
        assert calibrated.status()["seats"][0]["live_method"] == "lab"
        preview = client.get("/api/compare/lab").json()
        assert preview["variant"] == "lab" and preview["seats"][0]["score"] == 0
        settings = preview["settings"]
        assert settings["common"] == settings["seats"]["1"] == thresholds
        settings["seats"]["1"]["empty_max"] = 18
        assert client.put("/api/compare/lab/settings", json=settings).status_code == 204
        assert json.loads(path.read_text()) == {"lab": settings}
        calibrated.update(scene(True), time.monotonic())
        seat = calibrated.status()["seats"][0]
        assert seat["lab_empty_max_pct"] == 18 and seat["lab_score_pct"] > 25
        assert client.get("/api/compare/legacy").status_code == 404
        assert client.put("/api/compare/legacy/settings", json=settings).status_code == 404


def test_move_seat_preserves_shape_name_and_anchors_until_recalibration(tmp_path):
    monitor = SeatMonitor(tmp_path, (160, 90))
    monitor.update(scene(), time.monotonic())
    points = [(20, 12), (70, 14), (65, 60), (22, 70)]
    monitor.set_region(Region(polygon=points))
    monitor.rename(1, "좌석 1-1")
    monitor.capture(1, "empty")
    monitor.set_thresholds(1, SeatThresholds(method="empty_change", pixel_delta=20))
    monitor.set_anchors(1, [(40, 30)])
    moved = [(x+8, y-3) for x, y in points]
    monitor.set_region(Region(polygon=moved, move_by=(8, -3)), 1)
    saved = SeatMonitor(tmp_path, (160, 90)).seat(1)
    assert saved.anchors == ((48, 27),)
    assert saved.display_name == "좌석 1-1" and saved.pixel_delta == 20
    assert saved.polygon == tuple(moved)
    assert saved.empty is None and not saved.ready
    assert saved.state(True)["judged_age_s"] is None
    with pytest.raises(ValueError):
        monitor.set_region(Region(polygon=points, move_by=(1, 0)), 1)
    assert monitor.seat(1).polygon == tuple(moved)


def test_group_seats_without_outline_keeps_sender_names(tmp_path):
    from project_mode import TableGroup

    monitor = SeatMonitor(tmp_path, (160, 90))
    monitor.update(scene(), time.monotonic())
    monitor.add(RECT)
    monitor.add((85, 12, 130, 72))
    monitor.add_table(TableGroup(number=3, seat_ids=[2, 1]))
    restored = SeatMonitor(tmp_path, monitor.size)
    assert restored.table_members(3) == [2, 1]
    assert [s["name"] for s in restored.status()["seats"]] == ["좌석 3-2", "좌석 3-1"]
    assert restored.table_views(True)[0]["seat_ids"] == [2, 1]
    restored.remove_table(3)
    assert not restored.table_members(3)


def test_operator_page_keeps_seat_tools_without_experiment_controls():
    from pathlib import Path

    page = Path(__file__).with_name("project_mode.html").read_text()
    for removed in ("threshold-dialog", "debug-samples", "인쇄물 부착", "hide-tables", "table-draw"):
        assert removed not in page
    for kept in ("영역 옮기기", "확인점 찍기", "빈 의자 촬영", "테이블 묶기", "묶음 해제"):
        assert kept in page
