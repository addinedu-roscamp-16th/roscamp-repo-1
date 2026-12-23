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
    assert config == json.loads((dashboard.C920_PRESET / "compare/settings.json").read_text())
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


def test_partial_user_setup_is_preserved(tmp_path, monkeypatch):
    monkeypatch.setattr(dashboard, "LEGACY_C920", dashboard.c920_files()[1])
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


def test_pull_updates_legacy_and_versioned_layout_once(tmp_path, monkeypatch):
    preset = shutil.copytree(dashboard.C920_PRESET, tmp_path / "team")
    monkeypatch.setattr(dashboard, "C920_PRESET", preset)
    target = shutil.copytree(preset, tmp_path / "1920x1080")
    settings = target / "compare/settings.json"
    for value in (17, 19):
        settings.write_text("local edits")
        config = json.loads((preset / "compare/settings.json").read_text())
        config["lab"]["common"]["empty_max"] = value
        (preset / "compare/settings.json").write_text(json.dumps(config))
        dashboard.initialize_c920(camera(), target)
        assert json.loads(settings.read_text()) == config
        settings.write_text("next edit")
        dashboard.initialize_c920(camera(), target)
        assert settings.read_text() == "next edit"
    backups = list(tmp_path.glob("1920x1080.backup-*/compare/settings.json"))
    assert len(backups) == 2
    assert all(path.read_text() == "local edits" for path in backups)


def test_broken_update_keeps_active_layout(tmp_path, monkeypatch):
    target = tmp_path / "active"
    dashboard.initialize_c920(camera(), target)
    preset = shutil.copytree(dashboard.C920_PRESET, tmp_path / "broken")
    monkeypatch.setattr(dashboard, "C920_PRESET", preset)
    (preset / "compare/reference/16.npz").unlink()
    with pytest.raises(ValueError, match="누락"):
        dashboard.initialize_c920(camera(), target)
    assert (target / "compare/reference/16.npz").is_file()
