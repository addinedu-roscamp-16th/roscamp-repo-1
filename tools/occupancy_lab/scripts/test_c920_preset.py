import json
import shutil

import pytest

import camera_dashboard as dashboard
from compare_mode import load_reference
from project_mode import SeatMonitor


def camera(name="HD Pro Webcam C920", size=(1920, 1080)):
    return dict(id="usb-other", name=name, index=2, mode={"actual": ["MJPG", *size, 30]})


@pytest.mark.parametrize("empty_directory", [False, True])
def test_first_start_loads_team_layout_and_preserves_edits(tmp_path, empty_directory):
    cam = camera()
    target = tmp_path / cam["id"] / "1920x1080"
    if empty_directory:
        target.mkdir(parents=True)
    dashboard.make_project_dashboard({"selected": cam}, tmp_path, tmp_path)
    monitor = SeatMonitor(target, (1920, 1080))
    assert sorted(monitor.tables) == [1, 2, 3, 4, 5, 6]
    assert [len(monitor.table_members(t)) for t in range(1, 7)] == [2, 2, 4, 4, 2, 2]
    assert len(monitor.seats) == 16
    assert any(seat.anchors for seat in monitor.seats.values())
    for seat in monitor.seats.values():
        assert load_reference(target / "compare", seat) is not None
    settings = target / "compare/settings.json"
    config = json.loads(settings.read_text())
    assert config["lab"]["common"] == {"cell_threshold": 0.05, "empty_max": 20, "occupied_min": 25}
    config["lab"]["common"]["empty_max"] = 18
    settings.write_text(json.dumps(config))
    monitor.rename(1, "수정한 의자")
    reference = target / "compare/reference/1.npz"
    reference.unlink()
    dashboard.make_project_dashboard({"selected": cam}, tmp_path, tmp_path)
    assert not reference.exists()
    assert json.loads(settings.read_text()) == config
    assert SeatMonitor(target, (1920, 1080)).seats[1].display_name == "수정한 의자"


@pytest.mark.parametrize("cam", [camera("Webcam"), camera(size=(640, 360))])
def test_incompatible_camera_keeps_manual_setup(tmp_path, cam):
    dashboard.initialize_c920(cam, tmp_path)
    assert not list(tmp_path.iterdir())


def test_partial_user_setup_is_preserved(tmp_path):
    (tmp_path / "tables.json").write_text("{}")
    dashboard.initialize_c920(camera(), tmp_path)
    assert (tmp_path / "tables.json").read_text() == "{}"
    assert not list(tmp_path.glob("*.npz"))


def test_incomplete_preset_does_not_publish_partial_settings(tmp_path, monkeypatch):
    preset = tmp_path / "broken"
    shutil.copytree(dashboard.C920_PRESET, preset)
    (preset / "compare/reference/16.npz").unlink()
    target = tmp_path / "user"
    with monkeypatch.context() as patch:
        patch.setattr(dashboard, "C920_PRESET", preset)
        with pytest.raises(ValueError, match="누락"):
            dashboard.initialize_c920(camera(), target)
    assert not target.exists()
    dashboard.initialize_c920(camera(), target)
    assert (target / "compare/reference/16.npz").is_file()
