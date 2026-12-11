"""팔 작업(ArmJob)의 params_json 읽기.

[수정 2026-12-11] 작업 지시 48 C(R05-09, R09-22, T-113): 신규. 구동부·
Master·대역이 params_json 을 각자 json.loads 로 읽어, JSON 객체가 아닌 값
(목록·숫자·문자열)이면 뒤의 .get 에서 예외가 났음(구동부는 작업 잠금이
풀리지 않음). 한 곳에서 객체인지까지 확인한다.
"""
import json


def load(text: str) -> dict:
    """params_json 을 dict 로 읽는다(빈 문자열은 빈 dict).

    Args:
        text: ArmJob 목표의 params_json.

    Returns:
        읽은 dict.

    Raises:
        ValueError: JSON 이 아니거나 JSON 객체가 아님.
    """
    try:
        value = json.loads(text or '{}')
    except json.JSONDecodeError as e:
        raise ValueError(f'params_json 이 JSON 이 아님: {e}') from e
    if not isinstance(value, dict):
        raise ValueError(
            f'params_json 이 JSON 객체가 아님: {type(value).__name__}')
    return value


def load_or_empty(text: str) -> dict:
    """params_json 을 읽되 형식 오류면 빈 dict(값을 넘겨주기만 하는 곳).

    Args:
        text: ArmJob 목표의 params_json.

    Returns:
        읽은 dict, 형식 오류면 {}.
    """
    try:
        return load(text)
    except ValueError:
        return {}
