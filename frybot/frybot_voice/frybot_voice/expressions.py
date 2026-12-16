"""안내 이름별 LCD 표정·LED 색 표와 /voice_event 해석.

[수정 2026-12-15] 작업 지시 59: 신규. 표정과 LED 색은 이 표에서만 바꾼다.
[수정 2026-12-16] 작업 지시 63: LCD 는 안내 시작·서빙 완료에만 켬.
[수정 2026-12-16] 작업 지시 66: 자리 도착에 문구를 2초 보임.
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

# [수정 2026-12-16] 작업 지시 63: (표정, LED 색) -> (한 번 재생할 표정,
# 이어서 고정할 그림, LED 색). 표정은 lcd/*.gif, 그림은 lcd/*.png 이름.
# 둘 다 None 이면 LCD 를 끔. LED 색이 None 이면 LED 는 그대로 둠
EXPRESSIONS = {
    'idle': (None, None, WHITE),
    'welcome': (None, None, BLUE),
    'guide_follow': ('happy', 'guide_follow', BLUE),
    # 멈췄던 안내를 이어 갈 때: 표정 없이 문구만(소리 없음)
    'guide_resume': (None, 'guide_follow', BLUE),
    # [수정 2026-12-16] 작업 지시 66: "좋은 시간 보내세요!"를 2초 보이고 끔
    'guide_arrive': ('guide_arrive', None, GREEN),
    'order_received': (None, None, None),
    'serve_start': (None, None, YELLOW),
    'serve_arrive': ('happy', None, GREEN),
    'serve_take': (None, None, None),
    'return_done': (None, None, YELLOW),
    'go_home': (None, None, WHITE),
    'error_stop': (None, None, RED),
    'battery_low': (None, None, ORANGE),
}


# [수정 2026-12-16] 작업 지시 66: 표정 자리에 쓰는 그림(lcd/*.png)과 보일
# 시간(초). 관제의 guide_arrive_hold(2.0)와 같음. 로봇이 스스로 끔
TIMED_STILLS = {'guide_arrive': 2.0}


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
