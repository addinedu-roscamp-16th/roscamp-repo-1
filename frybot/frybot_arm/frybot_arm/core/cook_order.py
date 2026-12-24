"""[신규 2026-12-22] 조리 주문 큐: 마스터가 주문을 받아 차례대로 조리를 시킴.

[수정 2026-12-23] 사용자: 다음 조리를 고를 때 볶음밥과 튀김이 함께 기다리고 있으면 볶음밥 먼저, 같은 메뉴끼리는 온
순서(전에는 메뉴와 상관없이 온 순서). 볶음밥은 주걱을 잡기 전에 기다리는 튀김을 모두 먼저 하게 하므로, 볶음밥이 계속
들어와도 튀김은 다음 볶음밥 하나 안에서 조리됨. 이미 시작한 튀김은 끊지 않음.

[수정 2026-12-23] 사용자: 관제는 볶음밥도 튀김도 한 건을 한 번만 보낸다. 마스터는 차례가 아니면 거절하거나 다시
묻게 하지 않고 큐에 쥐고 있는다. 튀김은 팔이 쉬고 있거나, 볶음밥 중 aa85 가 주걱을 잡기 전이면 넣는다.
(전에는 관제가 볶음밥을 둘로 나눠 보내고, 차례가 아니면 'WAIT' 답을 받아 1초마다 다시 물었음)

[수정 2026-12-23] 실패·취소 뒤에는 큐를 비우지 않고 멈춰 둠(paused). 두 팔이 빈손·대기 자세인 것이 확인되면
마스터가 풀어 이어 감. 실패한 주문은 큐에 없으므로 저절로 다시 하지 않음.
두 팔을 대기 자세로 되돌리는 순서(cell_motions.yaml 의 recover)와 구동부 계획을 읽는 함수도 여기 둠.
"""
import json
import time
from typing import NamedTuple

RICE, FRY, FRY_TOSS = 'COOK_FRIED_RICE', 'COOK_FRIED_CHICKEN', 'COOK_FRIED_CHICKEN_TOSS'
JOBS = (RICE, FRY)                  # 큐에 서는 작업
TURNER = 'MOTION_PICK_TURNER'       # 볶음밥에서 이 동작 앞까지만 튀김을 끼움
NOT_STARTED = 'NOT_STARTED'         # 관제가 칸을 돌려받아도 됨: 팔이 움직인 적 없음, 또는 접시가 인계 자리에 가기 전에 취소·정지됨
FRY_FAILED = 'FRY_FAILED'           # 끼운 튀김이 실패해 볶음밥도 주걱을 잡지 않고 멈춤
POUR = 'MOTION_WOK_TO_PLATE'        # 이 동작을 보낸 뒤에는 접시에 볶음밥이 있을 수 있음
RECOVER, RECOVER_PLAN = 'RECOVER', 'RECOVER_PLAN'   # 구동부 작업: 되돌리기, 되돌릴 계획 읽기(움직이지 않음)
# 설정의 recover 가 꼭 지켜야 할 순서(사용자 결정 7): (팔, part, 관제의 RECOVER 에서만 하는지)
RECOVER_ORDER = (('cook_arm_a', 'turner', False), ('cook_arm_b', 'wok', False), ('cook_arm_a', 'plate', False),
                 ('cook_arm_a', 'base', False), ('cook_arm_b', 'base', True))


class CookOrder:
    """조리 주문 큐와 지금 하는 조리(잠금은 부르는 쪽이 잡음). key 는 주문 하나를 가리키는 값."""

    def __init__(self, clock=time.monotonic) -> None:
        self._clock = clock
        self._line = {}            # key → [작업, 받은 시각](넣은 순서 = 온 순서)
        self._task = {}            # key → 임무 번호(기다리는 것과 하는 것. 끝나거나 빠지면 지움)
        self.now = None            # 지금 하는 조리의 key
        self.inserted = None       # 볶음밥이 자리를 내준 튀김의 key(끝나면 None)
        self.insert_ok = True      # 끼운 튀김이 성공했는지
        self.paused = False        # 조리가 실패·취소로 멈춤. 두 팔이 대기 자세인 것을 확인할 때까지 시작하지 않음
        self._moved = {}          # key → 팔에 보낸 움직이는 목표(구동부가 거절한 것은 뺌)
        self._fry_end = 0.0        # 앞 튀김이 끝난 시각(튀김기는 하나)
        self._fry_from = {}        # 튀김 key → 튀기기 시작한 것으로 보는 시각

    def waiting(self) -> list:
        """기다리는 주문(온 순서)."""
        return list(self._line)

    def cooking(self) -> bool:
        """지금 하는 조리가 있는지(기다리는 주문은 세지 않음)."""
        return self.now is not None or self.inserted is not None

    def idle(self) -> bool:
        """하는 조리도 기다리는 주문도 없는지."""
        return not self.cooking() and not self._line

    def has(self, task: str) -> bool:
        """같은 임무 번호의 주문이 이미 기다리거나 조리 중인지(번호 없는 단독 시험은 False)."""
        return bool(task) and task in self._task.values()

    def add(self, key, job: str, task: str = '') -> None:
        """주문을 큐 맨 뒤에 세운다."""
        self._line[key] = [job, self._clock()]
        self._task[key] = task

    def ready(self, key) -> bool:
        """팔이 쉬고 있고 큐가 멈춰 있지 않고 다음 차례(먼저 온 볶음밥, 없으면 먼저 온 튀김)인지."""
        first = next((k for k, (job, _) in self._line.items() if job == RICE), next(iter(self._line), None))
        return not self.cooking() and not self.paused and first == key

    def begin(self, key) -> None:
        """차례가 된 주문을 시작한다."""
        self._start(key)
        self.now = key

    def mark_moved(self, key, out: bool = True):
        """그 주문이 팔에 움직이는 목표를 보냄(보내기 직전에 부름). 구동부가 거절하면 부를 되돌리기 함수를 돌려준다.

        out: 인계 자리에 접시가 갈 수 있는 동작인지.
        """
        sent, one = self._moved.setdefault(key, set()) if key in self._task else set(), (object(), out)
        sent.add(one)
        return lambda: sent.discard(one)

    def pop_moved(self, key) -> tuple:
        """그 주문이 (팔을 움직였는지, 인계 자리에 접시가 갈 수 있는 동작까지 보냈는지) 돌려주고 잊는다."""
        sent = self._moved.pop(key, ())
        return bool(sent), any(out for _, out in sent)

    def give_fry(self):
        """볶음밥이 주걱을 잡기 직전에 부름. 기다리는 튀김 중 먼저 온 것에 자리를 내준다.

        Returns:
            그 튀김의 key. 없으면 None(볶음밥이 이어서 주걱을 잡음, 뒤에 온 튀김은 볶음밥 다음).
        """
        key = next((k for k, (job, _) in self._line.items() if job == FRY), None)
        if key is not None:
            self._start(key)
            self.inserted, self.insert_ok = key, True
        return key

    def leave(self, key) -> None:
        """시작하지 않은 주문을 뺀다(자리를 받았어도 팔이 움직이기 전이면 볶음밥은 이어서 함)."""
        self._line.pop(key, None)
        self._task.pop(key, None)
        self._fry_from.pop(key, None)
        if self.inserted == key:
            self.inserted = None
        if self.now == key:
            self.now = None

    def end(self, key, ok: bool) -> None:
        """조리가 끝났다. 실패·취소로 멈췄으면 기다리던 주문은 큐에 둔 채 멈춘다."""
        if key not in (self.now, self.inserted):
            return
        self._task.pop(key, None)
        if not ok:
            self.paused = True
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


# ---- [수정 2026-12-23] 신규: 두 팔을 대기 자세로 되돌리기 ----

class Step(NamedTuple):
    """되돌리기 순서 하나(cell_motions.yaml 의 recover 항목)."""

    name: str
    want: dict                 # 팔 id → part
    delay: tuple | None        # (기다리는 팔, 먼저 떠나는 팔, 초)
    manual_only: bool          # 관제의 RECOVER 에서만 함(마스터가 스스로 되돌릴 때는 안 함)


def recover_steps(raw, rice: dict) -> list:
    """cell_motions.yaml 의 recover 를 읽는다.

    Args:
        raw: 설정의 recover 목록.
        rice: 볶음밥 순서(tool_motion.load_named). delay_from 의 '출발 뒤 몇 초'를 여기서 읽음.

    Returns:
        Step 목록.

    Raises:
        ValueError: 형식이 틀리거나, delay_from 구간의 after 와 맞지 않거나, RECOVER_ORDER 와 다를 때.
    """
    if not isinstance(raw, list) or not raw:
        raise ValueError('recover 는 순서 목록이어야 합니다')
    steps = []
    for item in raw:
        opts = dict(item) if isinstance(item, dict) else {}
        name, src = opts.pop('name', ''), opts.pop('delay_from', None)
        manual = opts.pop('manual_only', False)
        if (not name or not opts or type(manual) is not bool
                or not all(isinstance(v, str) and v for v in opts.values())):
            raise ValueError(f'recover 항목이 잘못됐습니다: {item}')
        delay = None
        if src is not None:
            lanes = dict(rice['phases']).get(src, {})
            hits = [(arm, lead, i[-1]) for arm, lane in lanes.items() for i in lane if i[0] == 'after'
                    for lead, other in lanes.items() if ('motion', i[1]) in [o[:2] for o in other]]
            if len(hits) != 1 or set(hits[0][:2]) != set(opts):
                raise ValueError(f'recover {name}: {src} 구간의 after 와 맞지 않습니다')
            delay = hits[0]
        elif len(opts) > 1:
            raise ValueError(f'recover {name}: 두 팔이 함께 움직이려면 delay_from 이 있어야 합니다')
        steps.append(Step(name, opts, delay, manual))
    order = tuple((arm, st.want[arm], st.manual_only) for st in steps
                  for arm in ((st.delay[1], st.delay[0]) if st.delay else st.want))
    if order != RECOVER_ORDER:
        raise ValueError(f'recover 순서가 다릅니다: {order}')
    return steps


def recover_arms(steps) -> list:
    """되돌리기 순서에 나오는 팔."""
    return sorted({arm for step in steps or () for arm in step.want})


def read_plan(reason: str) -> dict:
    """RECOVER_PLAN 의 답('PLAN {...}', 앞에 'OK ' 가 붙어도 됨)을 읽는다.

    Raises:
        ValueError: 형식이 틀림.
    """
    head, mark, body = reason.partition('PLAN ')
    plan = json.loads(body) if mark and head in ('', 'OK ') else None
    if (not isinstance(plan, dict) or 'holding' not in plan or type(plan.get('auto')) is not bool
            or not isinstance(plan.get('parts'), list) or not isinstance(plan.get('skip', []), list)):
        raise ValueError(f'계획 형식이 틀림: {reason!r}')
    return plan


def recover_todo(steps: list, plans: dict, manual: bool, poured) -> dict:
    """팔마다 해야 할 part 를 고른다.

    Args:
        steps: recover_steps 의 결과.
        plans: 팔 → 계획(read_plan).
        manual: 관제의 RECOVER 인지.
        poured: 웍 붓기를 시작했는지. True, False, None(모름, 마스터를 다시 켠 경우).

    Returns:
        팔 → part 목록(그 팔 계획의 순서).
    """
    todo = {}
    for arm, plan in plans.items():
        # 계획의 skip: 웍을 부었으면 하면 안 되는 part(팔은 부었는지 모름)
        skip = set(plan.get('skip', ())) if poured is not False else set()
        skip |= {st.want[arm] for st in steps if arm in st.want and st.manual_only and not manual}
        todo[arm] = [p for p in plan['parts'] if p not in skip]
    return todo


def at_rest(plan: dict) -> bool:
    """빈손이고 대기 자세이며 사람이 할 일도 없는지(at_rest 가 없으면 아닌 것으로 봄)."""
    return plan['holding'] is None and plan.get('at_rest') is True and not plan.get('need_person')


def recover_lanes(step: Step, todo: dict) -> dict:
    """이 순서에서 지금 할 것(그 팔의 첫 part 일 때만)을 마스터의 팔별 할 일 목록으로 만든다.

    Returns:
        팔 → 할 일 목록. 이름은 'RECOVER:<part>'. 할 것이 없으면 빈 dict.
    """
    lanes = {arm: [('motion', f'{RECOVER}:{part}', 0.0)]
             for arm, part in step.want.items() if todo[arm][:1] == [part]}
    if step.delay and len(lanes) == 2:
        late, lead, sec = step.delay
        lanes[late].insert(0, ('after', lanes[lead][0][1], sec))
    return lanes
