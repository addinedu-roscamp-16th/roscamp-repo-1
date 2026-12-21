from types import SimpleNamespace

import numpy as np

from compare_mode import LiveLab, load_settings
from train_seats import ROOT


def test_live_second_pass_preserves_anchor_and_clear_results():
    settings = load_settings(ROOT)
    lab = LiveLab(SimpleNamespace(config=lambda: settings))
    ref = np.full((128, 128, 3), 130, np.uint8)
    lab.reference = lambda seat: ref
    seat = SimpleNamespace(number=1, source_mask=None, rect=(0, 0, 128, 128), anchor_hit=True)
    assert lab.judge(seat, ref)["match"] == "AVAILABLE"
    crop = ref.copy()
    crop[36:92, 36:92] = (30, 60, 200)
    result = lab.judge(seat, crop)
    assert 20 < result["score"] < 25
    assert result["match"] == "OCCUPIED"
    seat.anchor_hit = False
    assert lab.judge(seat, crop)["reason"] == "ANCHOR_UNCHANGED"
    seat.anchor_hit = True
    settings.common.occupied_min = 30
    assert lab.judge(seat, crop)["reason"] == "CHANGE_BAND"


def test_shadow_and_peripheral_change_protect_occupied_seat():
    from seat_model import refine
    ref = np.random.default_rng(15).integers(90, 220, (100, 100, 3), dtype=np.uint8)
    mask = np.full((100, 100), 255, np.uint8)
    crop = ref.copy()
    crop[25:75, 25:75] //= 2
    assert refine(ref, crop, mask, 28, "OCCUPIED", None) == ("AVAILABLE", None)
    crop = ref.copy()
    crop[:, :18] = (40, 40, 200)
    assert refine(ref, crop, mask, 22, "UNKNOWN", "CHANGE_BAND", "OCCUPIED")[0] == "UNKNOWN"
    assert refine(ref, crop, mask, 22, "UNKNOWN", "CHANGE_BAND", "AVAILABLE")[0] == "AVAILABLE"
    crop[:] = 0
    assert refine(ref, crop, mask, 100, "OCCUPIED", None)[0] == "UNKNOWN"


def test_small_central_object_and_unchanged_anchor():
    from seat_model import refine
    ref = np.full((100, 100, 3), 140, np.uint8)
    mask = np.full((100, 100), 255, np.uint8)
    crop = ref.copy()
    crop[32:68,32:68] = (30, 30, 210)
    assert refine(ref, crop, mask, 14, "AVAILABLE", None)[0] == "OCCUPIED"
    assert refine(ref, crop, mask, 24, "UNKNOWN", "ANCHOR_UNCHANGED")[0] == "UNKNOWN"
