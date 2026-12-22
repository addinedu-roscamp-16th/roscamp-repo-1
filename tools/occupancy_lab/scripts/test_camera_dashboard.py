import threading
import time
from contextlib import contextmanager

import pytest
from fastapi.testclient import TestClient

from camera_dashboard import CameraDashboard, Selection, Vacancy, make_project_dashboard, shared_tables
from camera_probe import camera_choices
from test_project_mode import RECT, scene


def observation(states, live=True):
    return dict(live=live, seats=[dict(name=k, status=v) for k,v in states.items()])


def test_only_matching_seats_and_conservative_table_status():
    a = observation({"테이블1-좌석1":"AVAILABLE","테이블1-좌석2":"AVAILABLE","다른 자리":"AVAILABLE"})
    b = observation({"테이블1-좌석1":"AVAILABLE","테이블1-좌석2":"OCCUPIED"})
    assert shared_tables([a,b]) == [dict(name="테이블1", seats=["테이블1-좌석1","테이블1-좌석2"],status="OCCUPIED")]
    b["live"] = False
    assert shared_tables([a,b])[0]["status"] == "UNKNOWN"
    b["live"] = True
    b["seats"][1]["status"] = "AVAILABLE"
    assert shared_tables([a,b])[0]["status"] == "AVAILABLE"
    b["seats"].pop()
    assert shared_tables([a,b])[0] == dict(name="테이블1", seats=["테이블1-좌석1"],status="UNKNOWN")
    assert shared_tables([a,observation({})]) == []


@pytest.mark.parametrize(("states","expected"), [
    (["OCCUPIED","AVAILABLE","OCCUPIED"], "OCCUPIED"),
    (["OCCUPIED","AVAILABLE","AVAILABLE"], "AVAILABLE"),
    (["AVAILABLE","AVAILABLE","OFFLINE"], "AVAILABLE"),
    (["OCCUPIED","UNMAPPED","OCCUPIED"], "OCCUPIED"),
    (["OCCUPIED","AVAILABLE","PENDING_AVAILABLE"], "UNKNOWN"),
    (["OCCUPIED","UNKNOWN","OFFLINE"], "UNKNOWN"),
    (["AVAILABLE","PENDING_OCCUPIED","UNCALIBRATED"], "UNKNOWN"),
    (["AVAILABLE","OCCUPIED"], "UNKNOWN"),
    (["OCCUPIED"], "OCCUPIED"),
])
def test_project_seat_votes(states, expected):
    views = []
    for slot, state in zip("ABC", states):
        seats = {} if state == "UNMAPPED" else {"테이블1-좌석1":"OCCUPIED" if state == "OFFLINE" else state}
        views.append(dict(slot=slot, **observation(seats, live=state!="OFFLINE")))
    table, = shared_tables(views, seat_voting=True)
    vote, = table["votes"]
    assert table["name"] == "테이블1" and table["status"] == vote["status"] == expected
    assert vote["required"] == min(len(states), 2)
    assert vote["occupied"] == states.count("OCCUPIED") and vote["available"] == states.count("AVAILABLE")
    assert vote["cameras"] == dict(zip("ABC", states))


def test_votes_cannot_be_combined_across_different_chairs_or_duplicate_names():
    views = [dict(slot=slot, **observation({"T-seat1":s1,"T-seat2":s2})) for slot,s1,s2 in [
        ("A","OCCUPIED","AVAILABLE"), ("B","AVAILABLE","OCCUPIED"), ("C","AVAILABLE","AVAILABLE")]]
    table, = shared_tables(views, seat_voting=True)
    assert table["status"] == "AVAILABLE" and [v["available"] for v in table["votes"]] == [2,2]
    views[0]["seats"].append(views[0]["seats"][0])
    views[2]["live"] = False
    table, = shared_tables(views, seat_voting=True)
    assert table["status"] == "UNKNOWN" and [v["occupied"] for v in table["votes"]] == [1,1]


def test_cleaning_clock_masks_occlusion_and_never_arms_on_initial_empty():
    timer = Vacancy()
    assert timer.update("AVAILABLE", 0)["remaining"] is None
    timer.update("OCCUPIED", 1)
    for n in range(401):
        state = timer.update("AVAILABLE", 2+n/2)
    assert state == dict(remaining=100,cleanable=False)
    timer.update("UNKNOWN", 202.5)
    assert timer.update("AVAILABLE", 208)["remaining"] == 100
    for n in range(1,201):
        state = timer.update("AVAILABLE", 208+n/2)
    assert state["cleanable"]
    assert not timer.update("UNKNOWN", 308.5)["cleanable"]
    assert timer.update("AVAILABLE", 340)["remaining"] == 300
    timer.update("OCCUPIED", 341)
    assert timer.update("AVAILABLE", 341.5)["remaining"] == 300


def test_distinct_capture_nodes_and_serialless_camera_history():
    alias = "v4l/by-id/same"
    def cam(port,index,key=alias):
        return dict(id="old",index=index,usb_port=port,identity=key,port_identity="v4l/by-path/"+port)
    choices = camera_choices([(9,cam("p1",2)),(8,cam("p1",3)),(10,cam("p2",4))],
                             {(alias,"v4l/by-path/p1"):cam("p1",2)})
    assert len(choices)==2 and len({c["id"] for c in choices})==2
    primary = next(c for c in choices if c["usb_port"]=="p1")
    assert primary["identity"] == alias and primary["index"] == 2
    secondary = next(c for c in choices if c["usb_port"]=="p2")
    known = {(c["reported_identity"],c["port_identity"]):c for c in choices}
    assert camera_choices([(10,cam("p2",0))],known)[0]["id"] == secondary["id"]
    three = camera_choices([(11,cam("p2",6)),(10,cam("p3",2,"usb-camera")),(9,cam("p1",4))],known)
    assert len({c["id"] for c in three}) == 3
    assert {c["usb_port"]:c["id"] for c in three if c["usb_port"]!="p3"} == {
        "p1":primary["id"], "p2":secondary["id"]}


def test_select_two_usb_workers_and_edit_same_name(tmp_path, monkeypatch):
    import project_mode
    started, stopped = [], []
    class Source:
        def __init__(self, camera):
            self.id=camera["id"]
            self.frame=scene(self.id=="b")
            self.closed=threading.Event()
            started.append(self.id)
        def read(self,timeout):
            return not self.closed.wait(.01), self.frame
        def release(self):
            self.closed.set()
            stopped.append(self.id)
    monkeypatch.setattr(project_mode,"camera_source",Source)
    cams=[dict(id=i,index=n,name="Webcam",usb_port="1-"+str(n),mode={"actual":["MJPG",160,90,30]})
          for i,n in [("a",2),("b",4)]]
    report=dict(selected=cams[0],cameras=cams)
    import camera_probe
    third=dict(id="c",index=6,name="Hotplug",usb_port="1-6",mode=cams[0]["mode"])
    found=[dict(c,reported_identity=c["id"],port_identity=c["usb_port"]) for c in [*cams,third]]
    monkeypatch.setattr(camera_probe,"inventory",lambda known,cached:dict(cameras=found,devices=[]))
    data=tmp_path/"project"
    def make():
        return make_project_dashboard(report,data,tmp_path)
    def wait_frame(client,i):
        for _ in range(50):
            v=client.get(f"/camera/{i}/api/view").json()
            if v["live"]: return v["image"]
            time.sleep(.01)
        pytest.fail("no frame")
    with TestClient(make()) as client:
        settings = client.get("/api/cameras").json()
        assert {c["index"] for c in settings["cameras"]}=={2,4}
        assert len(started)==1 and client.get("/setup").status_code==200
        lab = client.get("/setup/lab", follow_redirects=False)  # one Lab page; the numbered trial tabs are gone
        assert lab.status_code==307 and lab.headers["location"].endswith("/compare")
        assert client.get("/setup/2").status_code==404
        assert client.put("/api/cameras",json={"primary":"a","secondary":"a"}).status_code==422
        assert client.put("/api/cameras",json={"primary":"b","secondary":"missing"}).status_code==422
        assert client.put("/api/cameras",json={"primary":"a","secondary":"b"}).status_code==200
        assert started==["a","b"]
        assert wait_frame(client,"b")!=wait_frame(client,"a")
        for i in ("a","b"):
            path=f"/camera/{i}/api/seats"
            assert client.post(path,json={"rect":RECT}).status_code==201
            assert client.put(path+"/1/name",json={"name":"창가"}).status_code==200
            assert client.post(path+"/1/reference",json={"kind":"empty"}).status_code==200
        state=client.get("/api/monitor").json()
        assert [c["id"] for c in state["cameras"]]==["a","b"]
        assert state["preview"]=="primary" and [t["name"] for t in state["tables"]]==["창가"]
        assert state["tables"][0]["status"]=="UNKNOWN"
        assert client.get("/api/view").json()["seats"][0]["name"]=="창가"
        # Refreshing the list must not take a second handle to a streaming camera.
        refreshed=client.post("/api/cameras/rescan")
        assert [c["id"] for c in refreshed.json()["cameras"]]==["a","b","c"]
        assert started==["a","b"]
        assert client.put("/api/cameras",json={"primary":"b","secondary":"a","preview":"both"}).status_code==200
        assert started==["a","b"]
    assert set(stopped)=={"a","b"}
    with TestClient(make()) as client:
        assert client.get("/api/cameras").json()["selection"]==dict(primary="b",secondary="a",preview="both")
        assert client.get("/api/monitor").json()["tables"][0]["name"]=="창가"
        assert client.put("/api/cameras",json={"primary":"a"}).status_code==200
        assert client.get("/camera/b/api/view").status_code == 409
        assert client.post("/api/cameras/rescan").status_code == 200
        assert client.put("/api/cameras",json={"primary":"a","secondary":"c"}).status_code==200
        assert wait_frame(client,"c") and started[-1] == "c"
        assert client.put("/api/cameras",json=dict(primary="a",secondary="b",tertiary="a")).status_code==422
        assert client.put("/api/cameras",json=dict(primary="a",secondary="b",tertiary="c",preview="all")).status_code==200
        # Selecting all cameras restarted B. Wait for its first frame as for C.
        assert wait_frame(client, "b")
        path="/camera/c/api/seats"
        assert client.post(path,json={"rect":RECT}).status_code==201
        assert client.put(path+"/1/name",json={"name":"창가"}).status_code==200
        assert client.post(path+"/1/reference",json={"kind":"empty"}).status_code==200
        state=client.get("/api/monitor").json()
        assert [(c["slot"], c["live"]) for c in state["cameras"]]==[("A",True),("B",True),("C",True)]
        assert [t["name"] for t in state["tables"]]==["창가"]
    report["cameras"]=[*cams,third]
    with TestClient(make()) as client:
        assert client.get("/api/cameras").json()["selection"]==dict(primary="a",secondary="b",tertiary="c",preview="all")
        assert client.put("/api/cameras",json=dict(primary="a",tertiary="c")).status_code==200
        assert [c["slot"] for c in client.get("/api/monitor").json()["cameras"]]==["A","C"]
    assert (data/"a/160x90/1.npz").is_file() and (data/"b/160x90/1.npz").is_file()


@pytest.mark.parametrize("seat_voting", [False, True], ids=["legacy","project-vote"])
def test_three_camera_timer_and_failed_replacement(tmp_path,monkeypatch,seat_voting):
    from types import SimpleNamespace
    import camera_dashboard

    live_handles=set()
    @contextmanager
    def capture(i):
        if i=="d":
            assert len(live_handles)==2
            raise OSError("USB busy")
        live_handles.add(i)
        try:
            yield
        finally:
            live_handles.remove(i)

    views={i:dict(**observation({"창가":"AVAILABLE"}),revision=1) for i in "abcd"}
    devices={i:dict(info={"id":i},capture=lambda i=i:capture(i),status=lambda i=i:views[i]) for i in views}
    board=CameraDashboard(devices,tmp_path/"cameras.json",tmp_path/"report.json",default_id="a",seat_voting=seat_voting)
    choice=Selection(primary="a",secondary="b",tertiary="c",preview="all")
    board.select(choice)
    with pytest.raises(OSError):
        board.select(choice.model_copy(update={"tertiary":"d"}))
    assert board.selection==choice and live_handles=={"a","b","c"}
    now=0.
    monkeypatch.setattr(camera_dashboard,"time",SimpleNamespace(monotonic=lambda:now,strftime=lambda _: "now"))
    def table():
        return board.status()["tables"][0]
    if seat_voting:
        views["b"]["seats"][0]["status"]="OCCUPIED"
        assert table()["status"]=="AVAILABLE" and table()["remaining"] is None
    views["c"]["seats"][0]["status"]="OCCUPIED"
    assert table()["status"]=="OCCUPIED"
    views["c"]["seats"][0]["status"]="AVAILABLE"
    for tick in range(600):
        now=tick*.5
        state=table()
    assert state["remaining"]==1 and not state["cleanable"]
    views["c"]["live"]=False
    now+=.5
    state=table()
    assert state["status"]=="UNKNOWN" and state["remaining"]==1 and not state["cleanable"]
    views["c"]["live"]=True
    now+=.5
    assert not table()["cleanable"]
    now+=.5
    assert table()["cleanable"]
    if seat_voting:
        views["b"]["live"]=False
        now+=.5
        assert table()["cleanable"]  # Two confirmed empty observations still agree.
        views["b"]["live"]=True
        views["a"]["seats"][0]["status"]="OCCUPIED"
        now+=.5
        state=table()
        assert state["status"]=="OCCUPIED" and not state["cleanable"] and state["remaining"] is None
    board.stop()
    assert not live_handles


def test_three_project_cameras_with_different_lighting_and_one_shared_seat(tmp_path, monkeypatch):
    from types import SimpleNamespace
    import numpy as np
    import project_mode
    import camera_dashboard

    now = 0.
    clock = SimpleNamespace(monotonic=lambda:now, strftime=time.strftime, time=time.time)
    monkeypatch.setattr(project_mode, "time", clock)
    monkeypatch.setattr(camera_dashboard, "time", clock)
    monitors = {}

    @contextmanager
    def capture(monitor, source):
        monitors[monitor.directory.parent.name] = monitor
        yield

    monkeypatch.setattr(project_mode, "capture_frames", capture)
    cams = [dict(id=i, index=n, name=i, mode={"actual":["MJPG",160,90,30]}) for n,i in enumerate("abc")]
    report = dict(selected=cams[0], cameras=cams)
    directory = tmp_path / "project"
    baselines = dict(a=40, b=80, c=125)

    def frames(offsets):
        for (camera, monitor), offset in zip(monitors.items(), offsets):
            frame = np.full((90,160,3), np.array(offset) + baselines[camera], np.uint8)
            monitor.update(frame, now)

    def monitor_state():
        table, = client.get("/api/monitor").json()["tables"]
        return table

    with TestClient(make_project_dashboard(report, directory, tmp_path)) as client:
        assert client.put("/api/cameras",json=dict(primary="a",secondary="b",tertiary="c")).is_success
        frames([0,0,0])
        for i in "abc":
            path = f"/camera/{i}/api/seats"
            assert client.post(path,json={"rect":RECT}).is_success
            assert client.put(path+"/1/name",json={"name":"테이블1-좌석1"}).is_success
            assert client.post(path+"/1/reference",json={"kind":"empty"}).is_success
        attached = (41,42,41)
        frames([attached]*3)
        for i in "abc":
            assert client.post(f"/camera/{i}/api/seats/1/reference",json={"kind":"occupied"}).is_success
        # Identical relative colours, different absolute brightness and calibration per camera.
        for i, settings in [("a",{"occupied_min_override_pct":88}), ("b",{"occupied_min_override_pct":87.5,
                            "empty_min_override_pct":88,"min_gap_override_pp":3})]:
            assert client.patch(f"/camera/{i}/api/seats/1/thresholds",json=settings).is_success
        occupied = (-15,36,66)
        empty = (56,6,-25)
        for tick in range(25):
            now = tick / 2
            frames([occupied, occupied, 0])
        state = monitor_state()
        assert state["votes"][0]["cameras"] == {"A":"OCCUPIED","B":"OCCUPIED","C":"AVAILABLE"}
        assert state["status"] == "OCCUPIED" and state["remaining"] is None
        for tick in range(25):
            now += .5
            frames([occupied, empty, 0])
        state = monitor_state()
        assert state["status"] == "AVAILABLE" and state["remaining"] == 300
        assert state["votes"][0]["cameras"] == {"A":"OCCUPIED","B":"AVAILABLE","C":"AVAILABLE"}
        now += .5
        frames([occupied, empty, occupied])
        state = monitor_state()
        assert state["status"] == "UNKNOWN" and not state["cleanable"]
        assert state["votes"][0]["cameras"]["C"] == "UNKNOWN"
        recorder = "/camera/b/api/recordings"
        key = client.post(recorder, json={"seat_id":1}).json()["id"]
        assert client.post(f"{recorder}/{key}/stop").is_success
        document = client.get(f"{recorder}/{key}/download").json()
        assert document["session"]["camera_id"] == "b"
        assert (tmp_path/"seat-recordings"/"b"/f"seat-trial-{key}.json").is_file()
        assert client.get(f"/camera/a/api/recordings/{key}/download").status_code == 404
        for key, bad in (("min_gap_override_pp",0),("empty_min_override_pct",101)):
            assert client.patch("/camera/b/api/seats/1/thresholds", json={key:bad}).status_code == 422
    with TestClient(make_project_dashboard(report, directory, tmp_path)) as client:
        def settings(i):
            seat, = client.get(f"/camera/{i}/api/view").json()["seats"]
            return seat["occupied_min_override_pct"], seat["empty_min_override_pct"], seat["min_gap_override_pp"]
        assert [settings(i) for i in "abc"] == [(88,None,None),(87.5,88,3),(None,None,None)]
        assert client.put("/camera/b/api/seats/1/occupied-threshold",json={"min_pct":None}).is_success
        assert settings("b") == (None,88,3)
        assert client.patch("/camera/b/api/seats/1/thresholds",json={"empty_min_override_pct":None,"min_gap_override_pp":None}).is_success
        assert settings("b") == (None,None,None)


def test_monitor_report_is_dated_precisely_and_echoes_the_request_token(tmp_path):
    from contextlib import nullcontext
    from fastapi.testclient import TestClient
    import camera_dashboard
    views={"a":dict(**observation({"창가":"AVAILABLE"}),revision=1)}
    devices={"a":dict(info={"id":"a"},capture=nullcontext,status=lambda:views["a"])}
    board=CameraDashboard(devices,tmp_path/"cameras.json",tmp_path/"report.json",default_id="a")
    client=TestClient(camera_dashboard.dashboard_app(board))      # no lifespan: only the route is exercised
    before=time.time()
    plain=client.get("/api/monitor")
    echoed=client.get("/api/monitor",params={"nonce":"tok-1"})
    after=time.time()
    assert plain.headers["cache-control"]=="no-store"
    assert "request_nonce" not in plain.json()
    assert echoed.json()["request_nonce"]=="tok-1"
    for report in (plain.json(), echoed.json()):
        assert before <= report["generated_at"] <= after and isinstance(report["observed_at"], str)
    assert echoed.json()["generated_at"] >= plain.json()["generated_at"]
