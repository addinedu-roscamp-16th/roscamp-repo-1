"""[신규 2026-12-22] 조리 주문 큐: 마스터가 주문을 받아 온 순서대로(FIFO) 조리를 시킴.

[수정 2026-12-23] 사용자: 관제는 볶음밥도 튀김도 한 건을 한 번만 보낸다. 마스터는 차례가 아니면 거절하거나 다시
묻게 하지 않고 큐에 쥐고 있는다. 튀김은 팔이 쉬고 있거나, 볶음밥 중 aa85 가 주걱을 잡기 전이면 넣는다.
(전에는 관제가 볶음밥을 둘로 나눠 보내고, 차례가 아니면 'WAIT' 답을 받아 1초마다 다시 물었음)
"""
import time

RICE, FRY, FRY_TOSS = 'COOK_FRIED_RICE', 'COOK_FRIED_CHICKEN', 'COOK_FRIED_CHICKEN_TOSS'
JOBS = (RICE, FRY)                  # 큐에 서는 작업
TURNER = 'MOTION_PICK_TURNER'       # 볶음밥에서 이 동작 앞까지만 튀김을 끼움
NOT_STARTED = 'NOT_STARTED'         # 큐에서 기다리다 취소됨(팔은 움직인 적 없음)
PREV_FAILED = 'PREV_FAILED'         # 앞 조리가 멈춤: 팔이 무엇을 들고 있을지 몰라 큐의 주문도 시작하지 않음
FRY_FAILED = 'FRY_FAILED'           # 끼운 튀김이 실패해 볶음밥도 주걱을 잡지 않고 멈춤


class CookOrder:
    """조리 주문 큐와 지금 하는 조리(잠금은 부르는 쪽이 잡음). key 는 주문 하나를 가리키는 값."""

    def __init__(self, clock=time.monotonic) -> None:
        self._clock = clock
        self._line = {}            # key → [작업, 받은 시각](넣은 순서 = 온 순서)
        self._task = {}            # key → 임무 번호(기다리는 것과 하는 것. 끝나거나 빠지면 지움)
        self.now = None            # 지금 하는 조리의 key
        self.inserted = None       # 볶음밥이 자리를 내준 튀김의 key(끝나면 None)
        self.insert_ok = True      # 끼운 튀김이 성공했는지
        self.halted = set()        # 앞 조리가 멈춰 시작하지 않을 key
        self._fry_end = 0.0        # 앞 튀김이 끝난 시각(튀김기는 하나)
        self._fry_from = {}        # 튀김 key → 튀기기 시작한 것으로 보는 시각

    def waiting(self) -> list:
        """기다리는 주문(온 순서)."""
        return list(self._line)

    def idle(self) -> bool:
        """하는 조리도 기다리는 주문도 없는지."""
        return self.now is None and self.inserted is None and not self._line

    def has(self, task: str) -> bool:
        """같은 임무 번호의 주문이 이미 기다리거나 조리 중인지(번호 없는 단독 시험은 False)."""
        return bool(task) and task in self._task.values()

    def add(self, key, job: str, task: str = '') -> None:
        """주문을 큐 맨 뒤에 세운다."""
        self._line[key] = [job, self._clock()]
        self._task[key] = task

    def ready(self, key) -> bool:
        """팔이 쉬고 있고 맨 앞 주문인지."""
        return (self.now is None and self.inserted is None and key not in self.halted
                and next(iter(self._line), None) == key)

    def begin(self, key) -> None:
        """차례가 된 주문을 시작한다."""
        self._start(key)
        self.now = key

    def give_fry(self):
        """볶음밥이 주걱을 잡기 직전에 부름. 기다리는 튀김 중 먼저 온 것에 자리를 내준다.

        Returns:
            그 튀김의 key. 없으면 None(볶음밥이 이어서 주걱을 잡음, 뒤에 온 튀김은 볶음밥 다음).
        """
        key = next((k for k, (job, _) in self._line.items() if job == FRY and k not in self.halted), None)
        if key is not None:
            self._start(key)
            self.inserted, self.insert_ok = key, True
        return key

    def leave(self, key) -> None:
        """시작하지 않은 주문을 뺀다(자리를 받았어도 팔이 움직이기 전이면 볶음밥은 이어서 함)."""
        self._line.pop(key, None)
        self._task.pop(key, None)
        self._fry_from.pop(key, None)
        self.halted.discard(key)
        if self.inserted == key:
            self.inserted = None
        if self.now == key:
            self.now = None

    def end(self, key, ok: bool) -> None:
        """조리가 끝났다. 실패·취소로 멈췄으면 기다리던 주문은 저절로 시작하지 않게 한다(사람이 확인)."""
        if key not in (self.now, self.inserted):
            return
        self._task.pop(key, None)
        if not ok:
            self.halted.update(self._line)
        if self._fry_from.pop(key, None) is not None:
            self._fry_end = self._clock()
        if self.inserted == key:
            self.inserted, self.insert_ok = None, ok
        if self.now == key:
            self.now = None

    def fried_sec(self, key) -> float:
        """이 튀김이 지금까지 튀겨진 시간(초). 큐에서 기다린 동안도 튀겨진 것으로 봄. 앞 튀김이 있으면 그 뒤부터."""
        start = self._fry_from.get(key)
        return 0.0 if start is None else max(0.0, self._clock() - start)

    def _start(self, key) -> None:
        job, at = self._line.pop(key)
        if job == FRY:
            self._fry_from[key] = max(at, self._fry_end)
