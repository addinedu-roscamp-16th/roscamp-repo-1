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
