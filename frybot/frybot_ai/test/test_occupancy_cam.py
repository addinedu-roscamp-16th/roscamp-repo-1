"""자리 점유 카메라 판정 시험(작업 지시 33).

[수정 2026-12-05] 작업 지시 33 신규. 2026-12-05 카메라 위치에서 찍은 빈 매장
사진과 인형 사진(1·4·5번 테이블에 인형, 3번·1번 테이블에 접시)으로 판정,
접시, 히스테리시스, 보내지 않는 경우를 본다.
"""
import os

import cv2
import numpy as np
import pytest

from frybot_ai import occupancy_cam as oc

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, 'data')
ZONES = os.path.join(HERE, '..', 'config', 'occupancy_zones_c920.yaml')


@pytest.fixture(scope='module')
def scene():
    """(빈 매장, 인형 사진, 화면 크기, 테이블 목록, 의자 마스크)."""
    empty = cv2.imread(os.path.join(DATA, 'occupancy_empty.jpg'))
    dolls = cv2.imread(os.path.join(DATA, 'occupancy_dolls_t1_t4_t5.jpg'))
    size, tables = oc.load_zones(ZONES)
    return empty, dolls, size, tables, oc.chair_masks(empty.shape, tables,
                                                      size)


def _judge(ref, frame, scene_):
    _, _, _, tables, masks = scene_
    p = oc.Params()
    counts = oc.measure(oc.changed_mask(ref, frame, p.diff_thr), masks)
    return oc.judge(counts, masks, tables, p)


def test_dolls_on_tables_1_4_5(scene):
    """인형 사진: 1·4·5 있음, 2·3·6 없음(의자별: 1번 1, 4번 2, 5번 1)."""
    empty, dolls = scene[0], scene[1]
    assert _judge(empty, dolls, scene) == {1: 1, 2: 0, 3: 0, 4: 2, 5: 1,
                                           6: 0}


def test_empty_photo_is_all_empty(scene):
    """빈 매장 사진은 6개 모두 없음."""
    empty = scene[0]
    assert set(_judge(empty, empty, scene).values()) == {0}


def test_plates_on_tables_are_not_people(scene):
    """기준에 없던 접시(1·3번)가 나타나도 없음.

    기준 화면에서 접시를 지우고(inpaint), 접시가 있는 빈 매장 사진을 판정.
    """
    empty = scene[0]
    ref = empty.copy()
    mask = np.zeros(empty.shape[:2], np.uint8)
    cv2.ellipse(mask, (1117, 530), (52, 25), 0, 0, 360, 255, -1)   # 3번
    cv2.ellipse(mask, (1665, 386), (45, 18), 0, 0, 360, 255, -1)   # 1번
    ref = cv2.inpaint(ref, mask, 7, cv2.INPAINT_TELEA)
    p = oc.Params()
    changed = oc.changed_mask(ref, empty, p.diff_thr)
    # 흰 접시는 흰 상판과 비슷해 음식·가장자리만 '바뀜'(약 10%)
    assert np.count_nonzero(changed[mask > 0]) > 300
    assert set(_judge(ref, empty, scene).values()) == {0}


def test_plate_moved_to_table_centres(scene):
    """3번 접시를 각 테이블 상판 가운데로 옮겨 놓아도 없음."""
    empty, _, size, tables, _ = scene
    patch = empty[505:556, 1065:1170].copy()
    frame = empty.copy()
    for t in tables:
        c = np.asarray(t.plate_area[0], float).mean(axis=0)
        h, w = patch.shape[:2]
        if t.table_id in (4, 5, 6):          # 먼 테이블은 작게
            sp = cv2.resize(patch, (w // 2, h // 2))
        else:
            sp = patch
        y0, x0 = int(c[1]) - sp.shape[0] // 2, int(c[0]) - sp.shape[1] // 2
        frame[y0:y0 + sp.shape[0], x0:x0 + sp.shape[1]] = sp
    assert set(_judge(empty, frame, scene).values()) == {0}


def test_whole_frame_brightness_change_is_ignored(scene):
    """조명 전체가 15% 어두워져도 판정이 같음(중앙값 비 보정)."""
    empty, dolls = scene[0], scene[1]
    dark = np.clip(dolls.astype(float) * 0.85, 0, 255).astype(np.uint8)
    assert _judge(empty, dark, scene) == _judge(empty, dolls, scene)


def test_hysteresis_on_and_off_delays():
    """있음은 1초, 없음은 2초 이어져야 바뀜. 한 프레임 잡음은 무시."""
    h = oc.Hysteresis(on_sec=1.0, off_sec=2.0)
    assert h.update(1, 0.0) is None            # 처음에는 모름
    assert h.update(1, 0.8) is None
    assert h.update(1, 1.0) == 1
    assert h.update(0, 1.2) == 1               # 한 프레임 놓침
    assert h.update(1, 1.4) == 1
    assert h.update(0, 2.0) == 1
    assert h.update(0, 3.8) == 1               # 1.8초: 아직 있음
    assert h.update(0, 4.0) == 0               # 2.0초: 없음
    assert h.update(1, 4.2) == 0               # 한 프레임 잡음
    assert h.update(0, 4.4) == 0
    assert h.flips == 1


def test_hysteresis_reset_forgets_value():
    """판정을 멈추면 다시 확정될 때까지 None."""
    h = oc.Hysteresis(1.0, 2.0)
    h.update(0, 0.0)
    assert h.update(0, 2.0) == 0
    h.reset()
    assert h.update(0, 3.0) is None


def _judge_obj(scene_):
    empty, _, size, tables, _ = scene_
    return oc.Judge(empty.copy(), tables, size,
                    oc.Params(on_sec=0.0, off_sec=0.0))


def test_frame_state_does_not_send_on_stale_or_missing_frame(scene):
    """프레임 없음·끊김·크기 다름이면 판정 없음(보낼 것 없음)."""
    j = _judge_obj(scene)
    dolls = scene[1]
    res, _ = oc.frame_state(j, dolls, 10.0, 10.1)
    assert res[1] == 1
    for frame, stamp, now in ((None, 0.0, 10.0), (dolls, 10.0, 11.5),
                              (dolls[:540, :960], 10.0, 10.1)):
        res, why = oc.frame_state(j, frame, stamp, now)
        assert res is None and why
        assert oc.to_send(j.tables, {}) == []
    assert all(h.value is None for h in j.hyst.values())


def test_large_change_outside_zones_is_not_judged(scene):
    """구역 밖 화면이 크게 바뀌면(카메라 이동 등) 판정하지 않음."""
    j = _judge_obj(scene)
    moved = np.roll(scene[0], 40, axis=1)
    res, why = oc.frame_state(j, moved, 1.0, 1.0)
    assert res is None and '구역 밖' in why


def test_seated_doll_does_not_fade_into_reference(scene):
    """인형이 오래 앉아 있어도 있음이 유지됨(갱신 비율을 5배로 키워 봄)."""
    empty, dolls, size, tables, _ = scene
    j = oc.Judge(empty, tables, size, oc.Params(on_sec=0.0, off_sec=2.0,
                                                ref_alpha=0.1))
    for k in range(120):                       # 기본 0.02 의 약 2분 몫
        res = j.step(dolls, k * 0.2)
    assert res == {1: 1, 2: 0, 3: 0, 4: 2, 5: 1, 6: 0}


def test_empty_table_follows_slow_light_change(scene):
    """빈 테이블 구역은 천천히 밝아지는 조명을 따라가 있음이 되지 않음."""
    empty, _, size, tables, _ = scene
    j = oc.Judge(empty, tables, size, oc.Params(on_sec=0.0, off_sec=0.0,
                                                ref_alpha=0.1))
    x0, y0, x1, y1 = 880, 400, 1340, 720       # 3번 테이블 둘레만
    for k in range(60):
        f = empty.copy()
        g = 1.0 + 0.008 * k                    # 12초에 48% 밝아짐
        f[y0:y1, x0:x1] = np.clip(f[y0:y1, x0:x1] * g, 0, 255)
        res = j.step(f, k * 0.2)
    assert res[3] == 0


def test_display_skips_without_screen(monkeypatch, scene):
    """화면이 없으면 표시만 그만두고(ok False) 예외 없이 끝남."""
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    d = oc.Display('640x360+10+20', 't', scene[3], scene[2])
    d.run()
    assert not d.ok
    assert oc.parse_geometry('640x360+1930+0') == (640, 360, 1930, 0)
    assert oc.parse_geometry('960x540') == (960, 540, 0, 0)


def test_draw_status_colours(scene):
    """있음 빨강·없음 초록·모름 회색 테두리가 그려짐."""
    empty, _, size, tables, _ = scene
    img = oc.draw_status(empty, tables, size, {1: 1, 2: 0, 3: None},
                         {1: 1, 2: 0})
    x, y = 1612, 320                             # 1번 의자 a 테두리
    assert tuple(img[y, x]) == oc.STATE_COLORS['occupied']
    assert img.shape == empty.shape


def test_to_send_skips_unknown_and_unjudged_tables(scene):
    """judge: false 테이블과 아직 모르는(None) 테이블은 보내지 않음."""
    tables = [oc.Table(1, 2, {}, []), oc.Table(2, 2, {}, [], judge=False),
              oc.Table(3, 4, {}, [])]
    out = oc.to_send(tables, {1: 0, 2: 1, 3: None})
    assert [(t.table_id, v) for t, v in out] == [(1, 0)]


def test_device_name_check(monkeypatch, tmp_path):
    """장치가 없거나 이름이 C920 이 아니면(내장 웹캠) 열지 않음."""
    dev = tmp_path / 'video9'
    assert oc.check_device(str(dev), 'C920')            # 없음
    dev.write_text('')
    monkeypatch.setattr(oc, 'device_name', lambda d: 'HD Webcam: HD Webcam')
    assert '내장' in oc.check_device(str(dev), 'C920')
    monkeypatch.setattr(oc, 'device_name', lambda d: 'HD Pro Webcam C920')
    assert oc.check_device(str(dev), 'C920') == ''


def test_run_without_reference_or_device_sends_nothing(tmp_path, capsys):
    """기준 화면·구역이 없거나 장치가 맞지 않으면 보내지 않고 로그."""
    rc = oc.main(['run', '--store-dir', str(tmp_path), '--duration', '0.1',
                  '--central-url', 'http://127.0.0.1:9/ai/result'])
    assert rc == 1 and '보내지 않음' in capsys.readouterr().out
    cv2.imwrite(str(tmp_path / 'reference.png'),
                np.zeros((10, 10, 3), np.uint8))
    with open(ZONES, encoding='utf-8') as src:
        (tmp_path / 'zones.yaml').write_text(src.read())
    rc = oc.main(['run', '--store-dir', str(tmp_path), '--duration', '0.1',
                  '--device', str(tmp_path / 'nodev')])
    assert rc == 1 and '보내지 않음' in capsys.readouterr().out
