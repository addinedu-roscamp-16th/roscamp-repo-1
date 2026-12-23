# [수정 2026-12-23] 작업 지시 97(T-156): 신규
"""guest_tracker 의 색으로 손님 고정(select_guest_color) 시험(YOLO 없이)."""

import threading

import cv2
import numpy as np
import pytest

from frybot_ai import guest_tracker as gt

ORANGE, BLUE, GREEN = (0, 120, 255), (255, 80, 0), (60, 200, 60)
GUEST_BOX, OTHER_BOX, BIG_BOX = [100, 100, 180, 300], [300, 100, 380, 300], \
    [400, 20, 600, 470]


def _frame(*boxes: tuple[list[int], tuple[int, int, int]]) -> np.ndarray:
    """회색 배경에 상자마다 색을 칠한 영상(색에 잡음을 조금 섞음)."""
    rng = np.random.default_rng(0)
    img = np.full((480, 640, 3), 128, np.uint8)
    for (x1, y1, x2, y2), bgr in boxes:
        patch = np.array(bgr, np.int16) + rng.integers(
            -20, 21, (y2 - y1, x2 - x1, 3))
        img[y1:y2, x1:x2] = np.clip(patch, 0, 255).astype(np.uint8)
    return img


def _person(box: list[int], tid: int | None, conf: float = 0.9) -> dict:
    return {'xyxy': box, 'conf': conf, 'id': tid}


def _ready(visit: int = 7, lock_id: int = 5) -> gt.ColorRef:
    """주황 손님(번호 lock_id)으로 기준 색을 다 만든 상태."""
    color = gt.ColorRef()
    img = _frame((GUEST_BOX, ORANGE))
    lock = None
    for _ in range(gt._REF_FRAMES):
        _, lock = gt.select_guest_color(
            [_person(GUEST_BOX, lock_id)], img, visit, lock, color, 0.5, 0.4)
    assert color.ready and lock == lock_id
    return color


def test_color_hist_is_normalized_and_handles_empty_box() -> None:
    """히스토그램은 18 x 8, 합 1. 빈 상자는 None."""
    hist = gt.color_hist(_frame((GUEST_BOX, ORANGE)), GUEST_BOX)
    assert hist.shape == (18, 8) and hist.sum() == pytest.approx(1.0)
    assert gt.color_hist(_frame(), [10, 10, 10, 10]) is None


def test_keeps_the_same_colored_guest_when_the_number_changes() -> None:
    """회전 뒤 번호가 5 -> 9 로 바뀌어도 같은 색이면 손님, 고정도 9 로."""
    color = _ready()
    img = _frame((GUEST_BOX, ORANGE), (OTHER_BOX, BLUE))
    people = [_person(GUEST_BOX, 9), _person(OTHER_BOX, 3)]
    guest, lock = gt.select_guest_color(people, img, 7, 5, color, 0.5, 0.4)
    assert guest['id'] == 9 and lock == 9


def test_does_not_jump_to_a_bigger_box_of_another_color() -> None:
    """더 큰(가까운) 다른 색 사람이 있어도 손님 색을 따른다."""
    color = _ready()
    img = _frame((GUEST_BOX, ORANGE), (BIG_BOX, GREEN))
    people = [_person(BIG_BOX, 3), _person(GUEST_BOX, 9)]
    guest, lock = gt.select_guest_color(people, img, 7, 5, color, 0.5, 0.4)
    assert guest['id'] == 9 and lock == 9


def test_same_result_whatever_the_numbers_are() -> None:
    """[추가 3] 번호가 프레임마다 달라도(없어도) 같은 색의 사람을 고른다."""
    color = _ready()
    img = _frame((GUEST_BOX, ORANGE), (BIG_BOX, GREEN))
    for gid, oid in ((5, 3), (11, 12), (None, 4), (40, None)):
        people = [_person(BIG_BOX, oid), _person(GUEST_BOX, gid)]
        guest, _ = gt.select_guest_color(people, img, 7, 5, color, 0.5, 0.4)
        assert guest['xyxy'] == GUEST_BOX


def test_no_similar_person_means_no_guest_and_keeps_the_lock() -> None:
    """닮은 사람이 없으면 손님 없음, 고정 번호는 그대로."""
    color = _ready()
    img = _frame((OTHER_BOX, BLUE), (BIG_BOX, GREEN))
    people = [_person(OTHER_BOX, 3), _person(BIG_BOX, 4)]
    assert gt.select_guest_color(people, img, 7, 5, color, 0.5, 0.4) == (
        None, 5)


def test_returned_lock_is_the_picked_number_for_display() -> None:
    """[추가 3] 돌려주는 번호는 고른 사람의 것(표시용), 번호가 없으면 그대로."""
    color = _ready()
    img = _frame((GUEST_BOX, ORANGE))
    assert gt.select_guest_color([_person(GUEST_BOX, 9)], img, 7, 5, color,
                                 0.5, 0.4)[1] == 9
    assert gt.select_guest_color([_person(GUEST_BOX, None)], img, 7, 5,
                                 color, 0.5, 0.4)[1] == 5


def test_reference_is_fixed_after_the_first_frames() -> None:
    """기준 색은 처음 10장 뒤로 바뀌지 않는다(다른 색이 고정 번호여도)."""
    color = _ready()
    ref = color.ref.copy()
    img = _frame((GUEST_BOX, BLUE))
    for _ in range(20):
        guest, lock = gt.select_guest_color(
            [_person(GUEST_BOX, 5)], img, 7, 5, color, 0.5, 0.4)
        assert guest is None and lock == 5
    assert np.array_equal(color.ref, ref) and color.n == gt._REF_FRAMES


def test_bigger_other_color_does_not_mix_into_the_reference() -> None:
    """[추가 3] 첫 10장 중 다른 색의 더 큰 상자가 끼어도 기준 색은 손님 색."""
    color = gt.ColorRef()
    first = _frame((GUEST_BOX, ORANGE))
    gt.select_guest_color([_person(GUEST_BOX, 5)], first, 7, None, color,
                          0.5, 0.4)
    img = _frame((GUEST_BOX, ORANGE), (BIG_BOX, GREEN))
    for k in range(gt._REF_FRAMES - 1):
        people = [_person(BIG_BOX, 20 + k), _person(GUEST_BOX, 30 + k)]
        guest, _ = gt.select_guest_color(people, img, 7, 5, color, 0.5, 0.4)
        assert guest['xyxy'] == GUEST_BOX
    assert color.ready
    orange = gt.color_hist(first, GUEST_BOX)
    assert cv2.compareHist(color.ref, orange, cv2.HISTCMP_CORREL) > 0.99


def test_first_frame_needs_a_strong_detection() -> None:
    """[추가 3] 첫 장은 점수 0.6 이상만 기준. 없으면 가장 큰 사람을 손님으로."""
    color = gt.ColorRef()
    img = _frame((GUEST_BOX, ORANGE), (BIG_BOX, GREEN))
    people = [_person(GUEST_BOX, 5, conf=0.5), _person(BIG_BOX, 3, conf=0.5)]
    guest, _ = gt.select_guest_color(people, img, 7, None, color, 0.5, 0.4)
    assert guest['xyxy'] == BIG_BOX and color.n == 0
    people[0]['conf'] = 0.9
    guest, _ = gt.select_guest_color(people, img, 7, None, color, 0.5, 0.4)
    assert guest['xyxy'] == GUEST_BOX and color.n == 1


def test_frames_without_a_similar_person_are_not_counted() -> None:
    """[추가 3] 2~10장에 닮은 사람이 없으면 장수에 세지 않는다."""
    color = gt.ColorRef()
    gt.select_guest_color([_person(GUEST_BOX, 5)], _frame((GUEST_BOX, ORANGE)),
                          7, None, color, 0.5, 0.4)
    blue = _frame((OTHER_BOX, BLUE))
    guest, _ = gt.select_guest_color([_person(OTHER_BOX, 3)], blue, 7, 5,
                                     color, 0.5, 0.4)
    assert guest is None and color.n == 1


def test_new_visit_builds_a_new_reference() -> None:
    """방문이 바뀌면 기준 색을 지우고 새 손님으로 다시 만든다."""
    color = _ready()
    img = _frame((OTHER_BOX, BLUE))
    guest, lock = gt.select_guest_color(
        [_person(OTHER_BOX, 3)], img, 8, None, color, 0.5, 0.4)
    assert guest['id'] == 3 and lock == 3
    assert color.visit == 8 and color.n == 1
    blue = gt.color_hist(img, OTHER_BOX)
    assert cv2.compareHist(color.ref, blue, cv2.HISTCMP_CORREL) == \
        pytest.approx(1.0)


def test_unlock_clears_the_reference() -> None:
    """고정이 풀리면(방문 0) 기준 색을 지운다."""
    color = _ready()
    gt.select_guest_color([], _frame(), 0, None, color, 0.5, 0.4)
    assert (color.visit, color.ref, color.n) == (0, None, 0)


def test_guest_sim_zero_is_the_old_number_behaviour() -> None:
    """guest_sim 0 이면 번호가 바뀐 손님을 다시 잡지 않는다(예전 그대로)."""
    color = _ready()
    img = _frame((GUEST_BOX, ORANGE))
    people = [_person(GUEST_BOX, 9)]
    assert gt.select_guest_color(people, img, 7, 5, color, 0.0, 0.4) == \
        gt.select_guest(people, 7, 5) == (None, 5)


def test_set_guides_clears_the_color() -> None:
    """관제가 고정을 바꾸면 카메라의 기준 색도 새로 시작한다."""
    cam = gt.parse_camera('pinky1=1.2.3.4')
    cam.color = _ready()
    tracker = gt.GuestTracker.__new__(gt.GuestTracker)
    tracker.cameras, tracker.cond = [cam], threading.Condition()
    tracker.set_guides({'pinky1': 9})
    assert cam.lock_visit == 9 and cam.color.n == 0 and cam.color.ref is None


def test_parser_default_guest_sim() -> None:
    """--guest-sim 기본 0.5."""
    args = gt.build_parser().parse_args(['--camera', 'pinky1=1.2.3.4'])
    assert args.guest_sim == 0.5
