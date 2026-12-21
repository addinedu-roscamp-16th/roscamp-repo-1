"""AI 서버 대역이 깨진 프레임 하나에 죽지 않는지(작업 지시 29 11.2 C-1).

[수정 2026-12-05] 신규 (T-90, R16-43): kind 등 필수 키가 빠진 프레임 하나에
KeyError 가 나 수신 루프 전체가 끝났다. 소켓·HTTP 없이 대역으로 시험한다.
"""
import json

import pytest

from frybot_sim import ai_server


class _StopError(Exception):
    """프레임을 다 보낸 뒤 루프를 끝내는 표시."""


class _Sock:
    """recvfrom 대역: 정해진 프레임을 차례로 주고 끝나면 _StopError."""

    def __init__(self, frames):
        self.frames = list(frames)

    def recvfrom(self, n):
        """다음 프레임을 돌려준다."""
        if not self.frames:
            raise _StopError()
        return self.frames.pop(0), ('127.0.0.1', 1)

    def getsockname(self):
        """묶인 주소 대역."""
        return ('0.0.0.0', 9100)


def _server(frames):
    s = ai_server.AiInterface.__new__(ai_server.AiInterface)
    s.model = ai_server.InferenceModel()
    s.occupancy_extra = ''
    # [수정 2026-12-05] 작업 지시 33: TABLE_OCCUPANCY 송신 스위치(기본 켬)
    s.occupancy = True
    s.url = 'http://127.0.0.1:1/ai/result'
    s.sock = _Sock(frames)
    s.last = {}
    s.warned = {}
    s.posted = []
    s.post = s.posted.append
    return s


GOOD = json.dumps({'kind': 'guide', 'robot_id': 'pinky1', 'visit_id': 3,
                   'distance': 0.5, 'camera': 'cam1'}).encode()


@pytest.mark.parametrize('bad', [
    b'{"robot_id": "pinky1"}',                     # kind 없음
    b'{"kind": "fryer"}',                          # 필수 키 없음
    b'{"kind": "guide", "robot_id": "p", "visit_id": 1, '
    b'"distance": "far", "camera": "c"}',          # 숫자가 아님
    b'{"kind": "ceiling", "tables": 3, "camera": "c"}',  # 목록이 아님
    b'[1, 2]',                                     # dict 가 아님
    b'not json',
    b'\xff\xfe',                                   # UTF-8 아님
])
def test_bad_frame_is_dropped_and_next_frame_processed(bad, capsys):
    """깨진 프레임은 버리고 경고, 뒤의 정상 프레임은 처리한다."""
    s = _server([bad, GOOD])
    with pytest.raises(_StopError):
        s.run()
    assert [p['kind'] for p in s.posted] == ['GUEST_TRACK']
    assert s.posted[0]['robot_id'] == 'pinky1'


def test_repeated_bad_frames_warn_rate_limited(capsys, monkeypatch):
    """같은 종류 오류가 이어져도 경고는 간격마다 한 번."""
    monkeypatch.setattr(ai_server.time, 'monotonic', lambda: 100.0)
    s = _server([b'{"x": 1}'] * 50 + [GOOD])
    with pytest.raises(_StopError):
        s.run()
    out = capsys.readouterr().out
    assert out.count('dropped frame') == 1
    assert len(s.posted) == 1
