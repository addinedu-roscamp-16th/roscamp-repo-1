"""검증 데이터와 동기화 신호의 회귀 검사. ROS 노드나 장치를 열지 않는다."""
from hashlib import sha256
import json
from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_msgs.msg import String

from frybot_arm.core import wok_sync as w
from frybot_arm.cook_arm_driver import CookArmDriver
from frybot_arm.master_controller import ArmMasterController

from extract_wok import SOURCE, OUTPUT, extract


def test_rice_order_requires_verified_preview(monkeypatch):
    master = ArmMasterController.__new__(ArmMasterController)
    # [수정 2026-12-19] 볶음밥 이름 동작 순서는 이송 팔 aa1f 도 씀
    master._arms = dict.fromkeys(list(w.ARM_IDS) + ['jetcobot_aa1f'])
    master.get_logger = Mock()
    order = 'COOK_FRIED_RICE'
    default = master._load_motions('')
    assert not default[order].get('wok_preview')
    # [수정 2026-12-19] 볶음밥이 이름 동작 순서(named)로 바뀌어 옛 50단계 기준의 양팔
    # 웍질 미리보기는 만들지 않음. 가상 시험(wok_order_sim)은 원래 동작으로 대체하지
    # 않고 볶음밥 주문을 거절(기존 원칙 그대로)
    assert default[order]['mode'] == 'named'
    sim = master._load_motions('', True)
    assert order not in sim and w.PREVIEW not in sim and w.PAIR not in sim
    assert sim['COOK_FRIED_CHICKEN'] == default['COOK_FRIED_CHICKEN']
    monkeypatch.setattr(w, 'DIGEST', 'invalid')
    assert order not in master._load_motions('', True)
    assert order in master._load_motions('')


@pytest.mark.parametrize('driver,arms', [
    ('none', ','.join(w.ARM_IDS)), ('sim', ','.join(w.ARM_IDS)), ('fake', w.A)])
def test_wok_order_launch_requires_two_fake_drivers(driver, arms):
    from launch import LaunchContext
    setup = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                               'launch/cook_cell.launch.py'))['_setup']
    context = LaunchContext()
    context.launch_configurations.update(arms=arms, arm_driver=driver, wok_order_sim='true')
    with pytest.raises(ValueError, match='arm_driver:=fake'):
        setup(context)


def test_sampled_data_and_preview():
    assert sha256(OUTPUT.read_bytes()).hexdigest() == w.DIGEST
    if SOURCE.is_file():
        assert json.loads(OUTPUT.read_text()) == extract()
    rows = w.tracks()
    preview = w.tracks(True)
    for arm in w.ARM_IDS:
        assert len(rows[arm]) == 617
        assert len(preview[arm]) == 817
        assert preview[arm][100:717] == rows[arm]
        assert preview[arm][0] == preview[arm][-1]
    assert preview[w.A][0][0] - rows[w.A][0][0] == pytest.approx(131.66)


def test_clock_ignores_old_or_invalid_messages():
    c = w.Clock()
    c.session, c.last, c.frame = 'ok', 924, -2
    for value in ('late:0', 'ok:925', 'ok:nan', 'ok:-2'):
        c.receive(String(data=value))
        assert c.frame == -2
    c.receive(String(data='ok:2'))
    stamp = c.stamp
    for value in ('ok:1', 'ok:2'):
        c.receive(String(data=value))
        assert c.frame == 2 and c.stamp == stamp


def test_both_receivers_must_acknowledge(monkeypatch):
    now = [10.]
    monkeypatch.setattr(w, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    pub = Mock()
    c = w.Conductor(pub, w.PAIR)
    c.observe(w.A, SimpleNamespace(phase='x:armed'))
    assert not c.pulse()
    pub.publish.assert_not_called()
    c.observe(w.B, SimpleNamespace(phase='x:armed'))
    assert not c.pulse() and c.frame == -1
    c.observe(w.A, SimpleNamespace(phase='x:synced'))
    now[0] += .06
    assert not c.pulse() and c.frame == -1
    c.observe(w.B, SimpleNamespace(phase='x:synced'))
    assert not c.pulse() and c.frame == 0
    now[0] += w.GAP + .01
    c.observe(w.A, SimpleNamespace(phase='x:synced'))
    assert c.pulse() == 'WOK_FEEDBACK_LOST'
    assert c.frame == 0


def test_preparation_timeout(monkeypatch):
    pub = Mock()
    c = w.Conductor(pub, w.PAIR)
    c.created -= w.WAIT + .1
    assert c.pulse() == 'WOK_SYNC_TIMEOUT'
    pub.publish.assert_not_called()


def test_preview_rejected_before_backend_use():
    driver = SimpleNamespace(backend=Mock())
    assert CookArmDriver._wok(driver, {'cell_job': w.PREVIEW}, None, None) == 'SIM_ONLY'
    assert CookArmDriver._wok(driver, {'cell_job': w.PAIR}, None, None) == 'BAD_PARAMS'
    assert not driver.backend.mock_calls
