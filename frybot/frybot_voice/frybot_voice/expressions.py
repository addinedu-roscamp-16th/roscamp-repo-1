"""안내 이름별 LCD 표정·LED 색 표와 /voice_event 해석.

[수정 2026-12-15] 작업 지시 59: 신규. 표정과 LED 색은 이 표에서만 바꾼다.
"""
import json
from typing import NamedTuple

# LED 색(r, g, b). 사용자 결정(2026-12-15): TODO 1.2 표의 제안값
BLUE = (0, 0, 255)
GREEN = (0, 255, 0)
YELLOW = (255, 160, 0)
WHITE = (80, 80, 80)
RED = (255, 0, 0)
ORANGE = (255, 60, 0)

# 안내 이름 -> (LCD 표정, LED 색). None 이면 그대로 둠
# 표정 이름은 pinky_emotion/emotion/*.gif
EXPRESSIONS = {
    'idle': ('basic', WHITE),
    'welcome': ('hello', BLUE),
    'guide_follow': ('interest', BLUE),
    'guide_arrive': ('happy', GREEN),
    'order_received': ('happy', None),
    'serve_start': ('interest', YELLOW),
    'serve_arrive': ('happy', GREEN),
    'serve_take': ('basic', None),
    'return_done': ('happy', YELLOW),
    'go_home': ('basic', WHITE),
    'error_stop': ('sad', RED),
    'battery_low': ('bored', ORANGE),
}


class VoiceEvent(NamedTuple):
    """/voice_event 하나."""

    event: str  # 안내 이름 또는 문장
    robot_id: str = ''  # '' = 매장 공통이거나 예전 형식
    speak: bool = True
    tagged: bool = False  # 관제가 보낸 JSON 형식이면 True


def parse(data: str) -> VoiceEvent | None:
    """/voice_event 의 data 를 읽는다.

    Args:
        data: 관제의 JSON, 또는 예전 형식(안내 이름·문장만).

    Returns:
        VoiceEvent. 비었거나 잘못된 JSON 이면 None.
    """
    text = data.strip()
    if not text.startswith('{'):
        return VoiceEvent(text) if text else None
    try:
        body = json.loads(text)
    except ValueError:
        return None
    event = body.get('event')
    if not isinstance(event, str) or not event:
        return None
    return VoiceEvent(event, str(body.get('robot_id') or ''),
                      bool(body.get('speak', True)), True)
