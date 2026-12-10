"""frybot_control 시험 공용 fixture.

[수정 2026-12-01] 작업 지시 24 control B-08 신규: test_store_ops,
test_cook_cell, test_review_fixes 에 같은 autouse fixture(_map_env)가 세
벌 있던 것을 모음. 시험이 끝나면 FRYBOT_MAP_ID 를 시험 전 값으로 되돌림
(예전 두 벌은 MAP 으로 다시 덮어써 다음 시험 파일에 실측 지도가 남았음).
"""
import pytest

V06B = 'test_map_v06b'


@pytest.fixture
def v06b_map_env(monkeypatch: pytest.MonkeyPatch) -> str:
    """시험 동안 FRYBOT_MAP_ID 를 test_map_v06b 로 둔다.

    Args:
        monkeypatch: pytest 내장 fixture(끝나면 원래 값으로 되돌림).

    Returns:
        지도 이름.
    """
    monkeypatch.setenv('FRYBOT_MAP_ID', V06B)
    return V06B


# [수정 2026-12-10] 볶음밥 셀 공정이 젯코봇 도구 동작 COOK_FRIED_RICE 하나로
# 바뀜(fleet_core.COOK_FRIED_RICE_STEPS = False). 예전 5단계(STIR_FRY →
# STIR_ASSIST → STIR_FRY → PLATE → PLACE_HANDOFF)를 전제로 한 기존 시험은
# 그 공정의 복귀·재개·취소 규칙을 검사하므로, 시험 동안은 5단계 스위치를
# 켜 둔다. 새 공정은 test_cook_fried_rice_tool.py 가 스위치를 끄고 검사함
@pytest.fixture(autouse=True)
def _fried_rice_five_steps(monkeypatch: pytest.MonkeyPatch) -> None:
    """시험 동안 볶음밥 셀 공정을 예전 5단계로 둔다."""
    from frybot_control import fleet_core
    monkeypatch.setattr(fleet_core, 'COOK_FRIED_RICE_STEPS', True)
