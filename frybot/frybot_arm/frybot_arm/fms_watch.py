"""관제 생존 신호(/fms/heartbeat) 감시: 팔 구동부가 관제 끊김·비상 정지에 섬.

[수정 2026-12-05] 작업 지시 28 10.2 2·4번 신규. ROS 없이 시험할 수
있게 메시지 대신 수신 시각과 정지 목록만 받는다.
조리 팔 Pi 에는 frybot_arm 만 배포되므로
frybot_mobile/fms_watch.py 와 같은 내용을
따로 둔다.

규칙(mobile_controller 의 fms_timeout 과 같은 방식):
  - 한 번도 받지 못했으면 막지 않음(팔 단독 시험). 구동부가 경고를 한 번 남김
  - 한 번이라도 받은 뒤 timeout 초 넘게 끊기면 FMS_LOST(timeout 0 이하면 끔)
  - [수정 2026-12-17] 작업 지시 71(T-134): required 면 작업 시작 때 첫 신호를
    FIRST_WAIT 초까지 기다리고, 없으면 FMS_LOST(매장 기동에서 켬)
  - 마지막 정지 목록에 자기 id 가 하나라도 있으면 E_STOP(timeout 과 무관)
"""
from collections.abc import Callable
from collections.abc import Iterable
import threading
import time

E_STOP = 'E_STOP'
FMS_LOST = 'FMS_LOST'
# [수정 2026-12-17] 작업 지시 71(T-134): 첫 신호를 기다리는 시간(초). DDS 연결이
# 늦는 경우 대비
FIRST_WAIT = 3.0


class FmsWatch:
    """생존 신호 수신 상태와 정지 사유 판정."""

    # [수정 2026-12-17] 작업 지시 71(T-134): required 추가
    def __init__(self, timeout: float, ids: Iterable[str],
                 required: bool = False) -> None:
        """감시를 만든다.

        Args:
            timeout: 끊김 판정 시간(초). 0 이하면 끊김은 보지 않음.
            ids: 정지 목록에서 찾을 이름들(팔 이름, 올린 로봇 이름 등).
            required: 한 번도 못 받았으면 작업을 시작하지 않을지.
        """
        self.timeout = float(timeout)
        self.required = required
        self.ids = set(ids)
        self._lock = threading.Lock()
        self._last = None       # 마지막 수신 시각(time.monotonic)
        self._estop = False     # 마지막 정지 목록에 자기 id 가 있었는지

    def beat(self, estop: Iterable[str], now: float | None = None) -> None:
        """생존 신호 한 번을 반영한다.

        Args:
            estop: 메시지의 정지 목록.
            now: 수신 시각(기본 time.monotonic()).
        """
        with self._lock:
            self._last = time.monotonic() if now is None else now
            self._estop = bool(self.ids & set(estop))

    @property
    def ever(self) -> bool:
        """한 번이라도 받았는지."""
        return self._last is not None

    # [수정 2026-12-17] 작업 지시 71(T-134): 신규
    def wait_first(self, stopped: Callable[[], bool],
                   wait: float = FIRST_WAIT) -> str:
        """작업을 시작하기 전에 첫 생존 신호를 기다린다.

        required 가 아니거나 이미 받았으면 바로 돌아온다.

        Args:
            stopped: 취소·종료로 그만 기다릴지 알려 주는 함수.
            wait: 기다릴 최대 시간(초).

        Returns:
            시작하면 안 되면 사유(FMS_LOST, E_STOP), 아니면 ''. 취소·종료도
            ''(멈춤은 부르는 쪽이 처리).
        """
        if not self.required or self.ever:
            return ''
        end = time.monotonic() + wait
        while not self.ever:
            if stopped():
                return ''
            if time.monotonic() >= end:
                return FMS_LOST
            time.sleep(0.02)
        return self.reason()

    def reason(self, now: float | None = None) -> str:
        """지금 멈춰야 하는 사유.

        Args:
            now: 판정 시각(기본 time.monotonic()).

        Returns:
            'E_STOP', 'FMS_LOST' 또는 ''(멈출 필요 없음).
        """
        with self._lock:
            if self._last is None:
                return ''
            if self._estop:
                return E_STOP
            now = time.monotonic() if now is None else now
            if self.timeout > 0 and now - self._last > self.timeout:
                return FMS_LOST
            return ''
