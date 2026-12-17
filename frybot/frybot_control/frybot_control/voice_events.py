"""관제 이벤트를 음성·표정 안내(/voice_event)로 바꾸는 표.

[수정 2026-12-15] 작업 지시 59: 신규. central_control_node 의 3줄 대응표를
단계별 표로 넓히고 로봇 한 대 제한을 없앰. ROS 없이 시험할 수 있게 나눔.

/voice_event(std_msgs/String)의 data 는 JSON 한 줄이다:
    {"event": 안내 이름, "robot_id": 로봇('' = 매장 공통), "speak": 소리 여부}
안내 이름은 frybot_voice/audio/phrases.tsv 의 이름이거나, 소리 없이 LCD·LED 만
바꾸는 idle(대기)·guide_resume(멈췄던 안내를 이어 감).
[수정 2026-12-16] 작업 지시 63: guide_resume 추가.
"""
import json

# (임무 종류, 상태) -> (안내 이름, 소리 여부)
TASK_VOICE = {
    # 접수 때는 맡을 로봇이 없어, 배정되면 그 로봇의 표정만 바꿈(소리 없음)
    ('GUIDE', 'ASSIGNED'): ('welcome', False),
    ('GUIDE', 'AT_START'): ('guide_follow', True),
    ('GUIDE', 'ARRIVED'): ('guide_arrive', True),
    ('COOK', 'COOKING'): ('cooking_start', True),
    ('COOK', 'READY'): ('cooking_done', True),
    ('SERVE', 'SERVING'): ('serve_start', True),
    ('SERVE', 'DELIVERED'): ('serve_arrive', True),
    ('COLLECT', 'COLLECTED'): ('return_done', True),
    # 관리자 이동(MOVE)은 끝난 자리에 남으므로 복귀 안내를 하지 않음
    ('GUIDE', 'DONE'): ('go_home', True),
    ('SERVE', 'DONE'): ('go_home', True),
    ('COLLECT', 'DONE'): ('go_home', True),
}
# 임무 종류와 관계없는 상태. 풀린 뒤 로봇에 오류의 빨강이 남지 않게
# RESUMED·CANCELED 는 대기로(소리 없음). 안내 중 RESUMED 는 guide_resume
STATE_VOICE = {
    'SUSPENDED': ('error_stop', True),
    'RESUMED': ('idle', False),
    'CANCELED': ('idle', False),
}
# 같은 로봇에 같은 안내가 이 시간(초) 안에 이어지면 한 번만 냄
REPEAT_SEC = 5.0
# [수정 2026-12-17] 작업 지시 78(T-139): 정지를 풀고 다시 움직일 때의 안내
RESTART = 'restart_move'


def encode(event: str, robot_id: str = '', speak: bool = True) -> str:
    """안내 하나를 /voice_event 의 data 문자열로 만든다.

    Args:
        event: 안내 이름.
        robot_id: 어느 로봇의 일인지('' = 매장 공통).
        speak: False 면 소리 없이 표정·LED 만.

    Returns:
        JSON 문자열.
    """
    return json.dumps({'event': event, 'robot_id': robot_id, 'speak': speak})


class VoiceEvents:
    """관제 이벤트에서 안내를 고르고 되풀이를 막는다."""

    def __init__(self, repeat_sec: float = REPEAT_SEC):
        """되풀이를 막을 시간(초)을 정한다."""
        self._repeat_sec = repeat_sec
        self._last: dict[str, tuple] = {}  # 로봇 -> (마지막 안내, 시각)
        # [수정 2026-12-16] 작업 지시 63: 손님을 만나(AT_START) 안내 중이거나
        # 그 안내가 보류된 로봇. 재개 때 문구를 다시 띄울지 정함
        self._guiding: set[str] = set()

    def from_task(self, task_type: str, state: str, robot_id: str,
                  now: float) -> str | None:
        """임무 이벤트(TaskEvent)의 안내.

        Args:
            task_type: GUIDE, SERVE, COLLECT, COOK, MOVE.
            state: 임무 상태.
            robot_id: 맡은 로봇(COOK 은 '').
            now: 지금 시각(초, 뒤로 가지 않는 시계).

        Returns:
            /voice_event 에 낼 문자열. 낼 것이 없으면 None.
        """
        found = TASK_VOICE.get((task_type, state)) or STATE_VOICE.get(state)
        # [수정 2026-12-16] 작업 지시 63: 안내 중 재개면 문구를 다시 띄움
        if task_type == 'GUIDE':
            if state == 'AT_START':
                self._guiding.add(robot_id)
            elif state == 'RESUMED' and robot_id in self._guiding:
                found = ('guide_resume', False)
            elif state in ('ASSIGNED', 'ARRIVED', 'DONE', 'CANCELED'):
                self._guiding.discard(robot_id)
        if found is None:
            return None
        event, speak = found
        if not robot_id and not speak:
            return None  # 표정을 바꿀 로봇이 없음
        return self._once(event, robot_id, speak, now)

    def from_log(self, row: dict, now: float) -> str | None:
        """관제 실행 로그(/frybot/event_log)의 안내.

        배터리 낮음 복귀, 안내를 빼앗겨(REASSIGN) 돌아가는 로봇, 정지를 푼
        뒤의 재출발.

        Args:
            row: 로그 한 줄(event, robot_id, reason 등).
            now: 지금 시각(초).

        Returns:
            /voice_event 에 낼 문자열. 낼 것이 없으면 None.
        """
        # [수정 2026-12-17] 작업 지시 78(T-139): 정지를 풀기 전 안내. 로봇이
        # 이 소리를 기다리므로 되풀이로 거르지 않음. 로봇 이름을 비워
        # LCD·LED 는 그대로 둠
        if row.get('event') == 'RESTART_VOICE':
            return encode(RESTART) if row.get('result') == 'WAIT' else None
        if row.get('event') != 'RETURN_HOME':
            return None
        robot_id, reason = row.get('robot_id', ''), str(row.get('reason', ''))
        # [수정 2026-12-16] 작업 지시 63: REASSIGNED 이벤트에는 놓은 로봇
        # 이름이 없음. 보류 안내를 못 받은(끊겼던) 로봇에 문구가 남지 않게 함
        if reason.startswith('released=reassigned') \
                and robot_id in self._guiding:
            self._guiding.discard(robot_id)
            return self._once('idle', robot_id, False, now)
        if not reason.startswith('low_battery'):
            return None
        return self._once('battery_low', robot_id, True, now)

    def _once(self, event, robot_id, speak, now):
        last = self._last.get(robot_id)
        if last and last[0] == event and now - last[1] < self._repeat_sec:
            return None
        self._last[robot_id] = (event, now)
        return encode(event, robot_id, speak)
