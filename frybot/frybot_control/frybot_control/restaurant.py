"""Central Control business logic (ROS-independent): visits, tables, orders, food items.

[수정 2026-11-18] W2: State Diagram v4 는 주문·음식 상태만 정의함. 방문·테이블은
v4 에 정의가 없어("전체 생명주기는 확정하지 않는다") 자체 이름을 씀.
State names (order, item: State Diagram v4; visit, table: our own):
  visit  ASSIGNED -> GUIDING -> SEATED -> LEFT        (REJECTED, GUIDE_FAILED, CANCELED)
  table  AVAILABLE -> ASSIGNED -> IN_USE -> COLLECTING -> AVAILABLE   (VACANT_CHECK)
         [수정 2026-12-05] 착석 확인: 안내 도착(방문 SEATED) 뒤에도 테이블은
         ASSIGNED 로 남고, 도착 뒤 자리 점유 관측 '사람 있음'이
         occupancy_hold_sec 넘게 이어지거나 관리자 SEAT_CONFIRM 이 와야
         IN_USE(주문 가능)가 됨
         [수정 2026-12-02] occupancy_gate 가 켜지면 사람 없음 확인 대기:
         IN_USE -> WAIT_EMPTY_COLLECT -> COLLECTING -> WAIT_EMPTY_RELEASE -> AVAILABLE
  order  ORDERED -> COOKING -> SERVING -> COMPLETED   (ON_HOLD, CANCELED)
  item   QUEUED -> COOKING -> READY -> LOADED -> SERVING -> DELIVERED
         (ON_HOLD, CANCELED)
Safety rules kept here: no double table assignment; a table becomes AVAILABLE only after the dish return is confirmed.
"""
from .layout import TABLES, MENU
from .map_catalog import active_map_id

# [수정 2026-12-02] TABLE_OCCUPANCY 가 보낼 수 있는 테이블 번호(I/F: 1~6)
OCCUPANCY_TABLE_IDS = range(1, 7)
# [수정 2026-12-02] 사람 없음 확인을 기다리는 테이블 상태
WAIT_EMPTY_STATES = ('WAIT_EMPTY_COLLECT', 'WAIT_EMPTY_RELEASE')
# [수정 2026-12-05] 작업 지시 28 10.5 A-6: 거절된 SERVE·COLLECT 재요청 간격(초)
TASK_RETRY_SEC = 30.0


class RestaurantIO:
    """Restaurant 의 바깥 출력(관제 임무 요청, 관제 명령, 기록, DB 저장).

    central_control_node(ROS), offline_bench(모의), 시험 코드가 구현한다.
    """

    def submit_task(self, cb, **kw): ...          # cb(task_id) when the task manager accepted it
    # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 관제가 거절하면 구현이
    # Restaurant.on_task_rejected(kw, message, cb) 를 부름(응답이 오지 않은
    # 것은 거절로 보지 않음: 늦게 받아들여지면 임무가 둘이 됨)
    # [수정 2026-11-25] I/F 정의서 v0.2 이름: /fms/command ->
    # /frybot/tasks/control
    # [수정 2026-11-26] I/F v0.3 최종 판 이름:
    # /frybot/tasks/control -> /fms/command
    # fleet_command: 관제 명령(/fms/command) 보내기
    # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 관제가 ok=false 로 답하면
    # 구현이 Restaurant.on_command_refused(cmd, target, arg, message) 를 부름
    def fleet_command(self, cmd, target, arg=''): ...
    # log: 실행 로그(events.csv) 한 줄
    def log(self, event, **f): ...
    # persist: DB 표에 한 행 저장(upsert)
    def persist(self, table, row): ...


class Restaurant:
    """방문·테이블·주문·음식 항목의 상태를 가진 매장 업무 모델.

    시각은 tick() 이 넣는 self.now 를 쓴다. 실측 지도에서는 테이블 표가
    비어 있어 접수·주문을 받지 않는다.

    Args:
        io: 바깥 출력(RestaurantIO).
        vacant_sec: 자리 점유 카메라가 테이블에 사람 없음을 본 뒤 이용 종료로
            보기까지의 시간(초).
        max_qty: 한 주문에서 메뉴 하나의 최대 수량.
        tables: 테이블 번호 -> {'seats': 좌석 수}. None 이면 예전처럼
            가상 매장은 layout.TABLES, 실측 지도는 빈 표.
        occupancy_gate: True 면 식기 회수 전과 테이블을 비우기 전에
            TABLE_OCCUPANCY 의 '사람 없음'을 확인한다. False 면 예전 동작.
        occupancy_valid_sec: '사람 없음' 관측을 확인 근거로 쓰는 유효
            시간(초).
        occupancy_guide: True 면 접수 배정과 안내 전 재확인에
            TABLE_OCCUPANCY 를 씀(사람 있는 테이블 제외, 빈 테이블 우선,
            배정 뒤 사람이 앉으면 다른 테이블로). False 면 예전 동작.
        occupancy_unknown_ok: occupancy_guide 에서 관측이 없거나 오래된
            테이블을, 빈 테이블이 확인되지 않을 때 배정에 쓸지.
        occupancy_hold_sec: '사람 있음'이 이 시간(초) 넘게 이어져야
            재확인·무단 착석으로 봄.
    """

    # [수정 2026-12-01] tables 인자: 실측 지도 매장 시뮬(store_ops)에서 그
    # 지도의 테이블 표로 접수·주문을 받음. 없으면(None) 예전 동작
    # [수정 2026-12-02] occupancy_gate·occupancy_valid_sec 인자: 자리 점유
    # 카메라(TABLE_OCCUPANCY)로 사람 없음 확인. 기본 꺼짐 = 예전 동작
    # [수정 2026-12-05] 작업 지시 28 10.3: occupancy_guide·
    # occupancy_unknown_ok·occupancy_hold_sec 인자(기본 꺼짐 = 예전 동작)
    # [수정 2026-12-05] 작업 지시 28 10.6: qr_vacant_sec -> vacant_sec
    def __init__(self, io: RestaurantIO, vacant_sec=8.0, max_qty=5,
                 tables: dict | None = None, occupancy_gate=False,
                 occupancy_valid_sec=5.0, occupancy_guide: bool = False,
                 occupancy_unknown_ok: bool = True,
                 occupancy_hold_sec: float = 3.0):
        self.io = io
        self.vacant_sec, self.max_qty = vacant_sec, max_qty
        self.occupancy_gate = occupancy_gate
        self.occupancy_valid_sec = occupancy_valid_sec
        # 테이블 번호 -> (occupied_seats, 수신 시각). 마지막 TABLE_OCCUPANCY
        self.occupancy = {}
        # [수정 2026-12-05] 작업 지시 28 10.3: 자리 점유 기반 안내 상태
        self.occupancy_guide = occupancy_guide
        self.occupancy_unknown_ok = occupancy_unknown_ok
        self.occupancy_hold_sec = occupancy_hold_sec
        self.occ_since = {}      # 테이블 -> '사람 있음'이 이어진 시작 시각
        self.occ_rx = None       # 마지막 TABLE_OCCUPANCY 수신 시각
        self.occ_lost = False    # 수신 끊김 알람을 냈는지
        self.occ_alarmed = set()  # 한 번만 내는 알람 열쇠
        # 테이블 번호 -> 상태. 실측 지도(active_map_id 있음)면 빈 표
        if tables is None:
            tables = {} if active_map_id() else TABLES
        self.tables = {tid: dict(id=tid, seats=t['seats'], state='AVAILABLE', visit=0, vacant_since=None, t_end=0.0)
                       for tid, t in tables.items()}
        self.visits, self.orders, self.items = {}, {}, {}
        self.order_requests = {}
        self.incidents = []
        # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 거절된 SERVE·COLLECT 재요청
        # 목록 [시각, 임무 인자, 콜백]과 거절 알람(열쇠 -> incident)
        self.task_retry = []
        self.reject_alarm = {}
        self.seq = dict(visit=0, order=0, item=0)  # 마지막으로 쓴 번호
        self.now = 0.0  # 업무 시각(unix 초). tick() 이 갱신
        for t in self.tables.values():
            self._save_table(t)

    # ------------------------------------------------------------ reception tablet
    def check_in(self, party_size):
        """손님 접수: 맞는 빈 테이블을 배정하고 안내(GUIDE) 임무를 요청한다.

        거절해도 방문 기록(REJECTED)은 남긴다.

        Args:
            party_size: 인원.

        Returns:
            (접수 여부, 방문 번호, 테이블 번호(거절이면 0), 안내 문구).
        """
        self.seq['visit'] += 1
        vid = self.seq['visit']
        v = dict(id=vid, party=party_size, table=0, state='REJECTED', created=self.now, seated=0.0, left=0.0,
                 guide_task='', robot='')
        self.visits[vid] = v
        # [수정 2026-12-05] 작업 지시 28 10.3: 후보 고르기를 _pick_table 로
        # 옮김(occupancy_guide 가 꺼져 있으면 예전과 같은 규칙). 거절 사유를
        # no_table / occupied 로 나눔(켜졌을 때만 기록)
        t, note, why = self._pick_table(party_size)
        if party_size < 1 or t is None:
            msg = '5명 이상은 한 테이블에 앉을 수 없습니다.' if party_size > 4 else \
                  ('인원을 확인해 주세요.' if party_size < 1 else '지금은 맞는 빈 테이블이 없습니다.')
            if party_size in range(1, 5) and why == 'occupied':
                msg = '지금은 사람이 없는 빈 테이블이 없습니다.'
            reason = f'party={party_size}'
            if self.occupancy_guide:
                reason += f' {why or "no_table"}'
            self.io.log('CHECKIN_REJECT', visit_id=vid, result='REJECTED',
                        reason=reason)
            self._save_visit(v)
            return False, vid, 0, msg
        t.update(state='ASSIGNED', visit=vid, vacant_since=None)
        v.update(state='ASSIGNED', table=t['id'])
        self._save_table(t)
        self._save_visit(v)
        self.io.log('CHECKIN', visit_id=vid, zone_id=f"T{t['id']}",
                    result='ASSIGNED',
                    reason=f'party={party_size}' + (f' {note}' if note else ''))
        self.io.submit_task(lambda tid: v.update(guide_task=tid), task_type='GUIDE', visit_id=vid, table_id=t['id'])
        return True, vid, t['id'], f"{t['id']}번 테이블로 안내해 드립니다."

    # ------------------------------------------------------------ table tablet
    def place_order(self, table_id, items, *, visit_id=0, request_key=''):
        """주문 접수: 음식 한 접시마다 항목을 만들고 조리(COOK) 임무를 요청한다.

        Args:
            table_id: 테이블 번호(착석 중이어야 함).
            items: (메뉴 코드, 수량) 목록. 수량 0 이하는 빼고 본다.
            visit_id: 외부 호출자가 지정하는 ROS 방문 번호.
            request_key: 같은 방문에서 접수 결과를 재사용할 요청 키.

        Returns:
            (접수 여부, 주문 번호(거절이면 0), 안내 문구).
        """
        t = self.tables.get(table_id)
        if request_key and (not visit_id or len(request_key) > 128):
            return False, 0, '방문 번호 또는 주문 요청 키를 확인해 주세요.'
        items = [(menu, int(qty)) for menu, qty in items if int(qty) > 0]
        identity = (visit_id, request_key)
        fingerprint = (table_id, tuple(sorted(items)))
        if request_key and identity in self.order_requests:
            prior, result = self.order_requests[identity]
            if prior != fingerprint:
                return False, 0, '같은 주문 요청 키에 다른 내용이 들어왔습니다.'
            return result
        if visit_id and (not t or t['visit'] != visit_id):
            return False, 0, '현재 테이블의 방문 번호와 일치하지 않습니다.'
        # [수정 2026-12-05] 착석 확인(편집장 요청): 안내 도착만 하고 착석이
        # 확인되지 않은 테이블(ASSIGNED + 방문 SEATED)의 주문도 거절하고
        # 거절을 기록(전에는 도착만으로 IN_USE 가 되어 바로 COOK 이 나감)
        if not t or t['state'] not in ('IN_USE', 'VACANT_CHECK'):
            if t:
                why = 'seat_unconfirmed' if self._seat_waiting(t) \
                    else t['state']
                self.io.log('ORDER_REJECT', visit_id=t['visit'],
                            zone_id=f'T{table_id}', result='REJECTED',
                            reason=f'{why} {self._occupancy_note(table_id)}')
                if why == 'seat_unconfirmed':
                    return False, 0, '착석이 확인된 뒤에 주문할 수 있습니다.'
            return False, 0, '착석한 테이블에서만 주문할 수 있습니다.'
        if not items or any(m_ not in MENU or q > self.max_qty for m_, q in items):
            return False, 0, '메뉴 또는 수량을 확인해 주세요.'
        self.seq['order'] += 1
        oid = self.seq['order']
        o = dict(id=oid, visit=t['visit'], table=table_id, state='ORDERED', created=self.now, completed=0.0, items=[])
        self.orders[oid] = o
        self.io.log('ORDER', visit_id=o['visit'], order_id=oid, zone_id=f'T{table_id}', result='ORDERED',
                    reason=','.join(f'{m_}x{q}' for m_, q in items))
        for menu, qty in items:
            for _ in range(qty):                                   # one food item = one dish
                self.seq['item'] += 1
                it = dict(id=self.seq['item'], order=oid, menu=menu, state='QUEUED', cook_task='', serve_task='',
                          ready=0.0, delivered=0.0, hold_from='')
                self.items[it['id']] = it
                o['items'].append(it['id'])
                self._save_item(it)
                self.io.submit_task(lambda tid, it=it: it.update(cook_task=tid), task_type='COOK', visit_id=o['visit'],
                                    order_id=oid, item_id=it['id'], table_id=table_id, menu=menu)
        self._save_order(o)
        result = (True, oid, '주문이 접수되었습니다.')
        if request_key:
            self.order_requests[identity] = (fingerprint, result)
        return result

    def can_end_use(self, table_id):
        """이용 중인 테이블의 음식이 모두 전달(또는 취소)됐는지.

        Args:
            table_id: 테이블 번호.

        Returns:
            이용 종료를 받을 수 있으면 True.
        """
        t = self.tables[table_id]
        if t['state'] not in ('IN_USE', 'VACANT_CHECK'):
            return False
        return all(self.items[i]['state'] in ('DELIVERED', 'CANCELED')
                   for o in self.orders.values() if o['visit'] == t['visit'] for i in o['items'])

    def end_use(self, table_id, source='TABLET'):
        """이용 종료: 방문을 끝내고 식기 회수를 요청하거나 테이블을 비운다.

        Args:
            table_id: 테이블 번호.
            source: 'TABLET'(테이블 화면), 'OCCUPANCY'(자리 점유 카메라 빈자리
                판정, 2026-12-05 전 기록은 'QR'), 'ADMIN'(관리자).
                ADMIN 은 전달되지 않은 음식을 취소하고 강제로 끝낸다.

        Returns:
            (성공 여부, 안내 문구).
        """
        t = self.tables.get(table_id)
        # [수정 2026-12-05] 착석 확인(편집장 요청): 착석 확인 대기 중인
        # 테이블은 관리자만 끝낼 수 있음(손님이 앉지 않고 떠난 경우)
        if not t or t['state'] not in ('IN_USE', 'VACANT_CHECK') and not (
                source == 'ADMIN' and self._seat_waiting(t)):
            return False, '이용 중인 테이블이 아닙니다.'
        if not self.can_end_use(table_id):
            if source != 'ADMIN':
                return False, '아직 전달되지 않은 음식이 있습니다.'
            for o in self.orders.values():                         # operator forces the end: cancel the rest
                if o['visit'] == t['visit']:
                    for i in o['items']:
                        it = self.items[i]
                        if it['state'] not in ('DELIVERED', 'CANCELED'):
                            for task in (it['cook_task'], it['serve_task']):
                                if task:
                                    self.io.fleet_command('CANCEL_TASK', task, 'forced end of use')
                            it['state'] = 'CANCELED'
                            self._save_item(it)
                    self._recompute_order(o)
        v = self.visits[t['visit']]
        v.update(state='LEFT', left=self.now)
        self._save_visit(v)
        t['t_end'] = self.now
        # 전달된 음식이 있으면 식기 회수 뒤에, 없으면 바로 테이블을 비움
        used = any(self.items[i]['state'] == 'DELIVERED'
                   for o in self.orders.values() if o['visit'] == v['id'] for i in o['items'])
        self.io.log('END_USE', visit_id=v['id'], zone_id=f'T{table_id}', result=source)
        # [수정 2026-12-02] occupancy_gate 가 켜져 있으면 사람 없음이 확인될
        # 때까지 회수 요청·테이블 비우기를 미룸
        if self.occupancy_gate and not self._empty_confirmed(table_id):
            t['vacant_since'] = None
            self._wait_empty(t, 'WAIT_EMPTY_COLLECT' if used else 'WAIT_EMPTY_RELEASE')
        elif used:
            self._submit_collect(t)
        else:
            self._free_table(t)
        self._save_table(t)
        return True, '이용해 주셔서 감사합니다.'

    # [수정 2026-12-02] 식기 회수(COLLECT) 임무 요청. end_use 와 사람 없음
    # 확인 뒤(on_table_occupancy)에서 같이 씀
    def _submit_collect(self, t):
        t.update(state='COLLECTING', vacant_since=None)
        self.io.submit_task(lambda tid: None, task_type='COLLECT', visit_id=t['visit'], table_id=t['id'])
        self._save_table(t)

    # [수정 2026-12-02] 마지막 TABLE_OCCUPANCY 가 유효 시간 안의 '사람 없음'인지
    def _empty_confirmed(self, table_id):
        """테이블에 사람이 없다는 최근 관측이 있는지 본다.

        Args:
            table_id: 테이블 번호.

        Returns:
            마지막 관측이 occupied_seats == 0 이고 occupancy_valid_sec 이내면
            True. 관측이 없거나 '있음'이거나 오래됐으면 False.
        """
        obs = self.occupancy.get(table_id)
        return obs is not None and obs[0] == 0 and self.now - obs[1] <= self.occupancy_valid_sec

    # [수정 2026-12-02] 마지막 관측 요약(기록용)
    def _occupancy_note(self, table_id):
        obs = self.occupancy.get(table_id)
        if obs is None:
            return 'no observation'
        return f'occupied={obs[0]} age={self.now - obs[1]:.1f}'


    # [수정 2026-12-05] 작업 지시 28 10.3: 신규. 테이블 하나의 점유 판정
    def _occ_state(self, table_id: int) -> str:
        """마지막 TABLE_OCCUPANCY 로 테이블을 세 가지로 본다.

        Args:
            table_id: 테이블 번호.

        Returns:
            'empty'(유효 시간 안 0명), 'occupied'(유효 시간 안 1명 이상),
            'unknown'(관측 없음·occupancy_valid_sec 넘게 오래됨).
        """
        obs = self.occupancy.get(table_id)
        if obs is None or self.now - obs[1] > self.occupancy_valid_sec:
            return 'unknown'
        return 'empty' if obs[0] == 0 else 'occupied'

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규
    def _occ_held(self, table_id: int) -> bool:
        """'사람 있음'이 occupancy_hold_sec 넘게 이어졌는지.

        Args:
            table_id: 테이블 번호.

        Returns:
            지금 판정이 occupied 이고 이어진 시간이 hold 이상이면 True.
        """
        since = self.occ_since.get(table_id)
        return (self._occ_state(table_id) == 'occupied' and since is not None
                and self.now - since >= self.occupancy_hold_sec)

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규. check_in 과 배정 뒤 재확인이
    # 같은 규칙으로 고름
    def _pick_table(self, party: int,
                    exclude: tuple = ()) -> tuple[dict | None, str, str]:
        """접수 인원에 맞는 테이블을 고른다.

        후보는 AVAILABLE 이고 좌석 수가 충분한 테이블. occupancy_guide 가
        꺼져 있으면 예전처럼 작은 테이블, 번호 순. 켜져 있으면 사람 있음
        (occupied)은 빼고, 비어 있음이 확인된 테이블을 먼저, 없으면
        occupancy_unknown_ok 일 때 모름(unknown) 테이블을 쓴다.

        Args:
            party: 인원.
            exclude: 뺄 테이블 번호들.

        Returns:
            (테이블 dict 또는 None, 기록용 메모, 거절 사유 'no_table' |
            'occupied' | '').
        """
        cands = [t for t in self.tables.values()
                 if t['state'] == 'AVAILABLE' and t['seats'] >= party
                 and t['id'] not in exclude]
        key = lambda t: (t['seats'], t['id'])  # noqa: E731  작은 테이블 먼저
        if not self.occupancy_guide:
            return (min(cands, key=key), '', '') if cands else \
                (None, '', 'no_table')
        empty = [t for t in cands if self._occ_state(t['id']) == 'empty']
        unknown = [t for t in cands if self._occ_state(t['id']) == 'unknown']
        if empty:
            return min(empty, key=key), 'occupancy=empty', ''
        if unknown and self.occupancy_unknown_ok:
            return min(unknown, key=key), 'occupancy=unknown', ''
        return None, '', 'occupied' if cands else 'no_table'

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규. tick() 이 부름
    def _occupancy_tick(self) -> None:
        """배정 뒤 재확인, 무단 착석 표시, 수신 끊김 알람을 처리한다."""
        if (self.occ_rx is not None and not self.occ_lost
                and self.now - self.occ_rx > 3 * self.occupancy_valid_sec):
            self.occ_lost = True
            self._occ_alarm('OCCUPANCY_LOST',
                            f'no TABLE_OCCUPANCY for '
                            f'{self.now - self.occ_rx:.1f}s')
        for t in self.tables.values():
            held = self._occ_held(t['id'])
            intruder = held and t['state'] == 'AVAILABLE'
            if intruder and not t.get('intruder'):
                # 배정하지 않은 테이블에 사람(바뀔 때 한 번 기록)
                self.io.log('TABLE_OCCUPIED_UNASSIGNED',
                            zone_id=f"T{t['id']}",
                            reason=self._occupancy_note(t['id']))
            t['intruder'] = intruder
            if held and t['state'] == 'ASSIGNED':
                v = self.visits.get(t['visit'])
                if v is not None:
                    self._guide_table_occupied(v, t)

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규
    def _guide_table_occupied(self, v: dict, t: dict) -> None:
        """안내 방문 v 의 배정 테이블 t 에 다른 사람이 앉았을 때.

        로봇이 손님을 만나기 전(방문 ASSIGNED)이면 다른 후보로 바꾸도록
        관제에 SET_GUIDE_TABLE 을 보낸다(확인은 RETABLED 이벤트). 후보가
        없거나 이미 안내 중(GUIDING)이면 바꾸지 않고 관리자 알람만 낸다.

        Args:
            v: 방문.
            t: 그 방문에 배정된 테이블.
        """
        if v['state'] == 'ASSIGNED':
            if v.get('retable') or not v['guide_task']:
                return               # 확인 대기 중이거나 임무 번호 전
            new, note, _ = self._pick_table(v['party'], exclude=(t['id'],))
            if new is not None:
                new.update(state='ASSIGNED', visit=v['id'], vacant_since=None)
                self._save_table(new)
                v['retable'] = (t['id'], new['id'])
                self.io.log('GUIDE_RETABLE', visit_id=v['id'],
                            task_id=v['guide_task'], zone_id=f"T{t['id']}",
                            result='REQUESTED',
                            reason=f"to=T{new['id']} {note} "
                                   f"{self._occupancy_note(t['id'])}")
                # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 기록을 명령 앞으로
                # (모의 관제는 거절을 바로 돌려줘 FAIL 이 REQUESTED 앞에 찍힘)
                self.io.fleet_command('SET_GUIDE_TABLE', v['guide_task'],
                                      new['id'])
                return
            self._occ_alarm('GUIDE_TABLE_OCCUPIED', 'no other table',
                            visit=v['id'], table=t['id'],
                            task=v['guide_task'],
                            once=('noalt', v['id'], t['id']))
        elif v['state'] in ('GUIDING', 'GUIDE_FAILED'):
            self._occ_alarm('GUIDE_TABLE_OCCUPIED',
                            'guiding (destination not changed)',
                            visit=v['id'], table=t['id'],
                            task=v['guide_task'],
                            once=('guiding', v['id'], t['id']))

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규
    def _retable_event(self, v: dict, e: dict, st: str) -> bool:
        """GUIDE 이벤트 중 테이블 바꾸기와 관련된 것을 처리한다.

        RETABLED(관제가 바꿈)이면 새 테이블로 확정하고 옛 테이블을 비운다.
        바꾸기를 기다리는데 옛 테이블 번호로 AT_START 등이 오면 관제가
        바꾸지 못한 것으로 보고 새로 잡은 테이블을 놓고 알람을 낸다.
        CANCELED 면 새로 잡은 테이블도 놓는다.

        Args:
            v: 방문.
            e: TaskEvent dict.
            st: e 의 state.

        Returns:
            이 함수에서 처리를 끝냈으면(RETABLED) True.
        """
        rt = v.get('retable')
        if st == 'RETABLED':
            if rt and e['table_id'] == rt[1]:
                old = self.tables.get(rt[0])
                v.update(table=rt[1], retable=None)
                if old and old['visit'] == v['id'] \
                        and old['state'] == 'ASSIGNED':
                    self._free_table(old)
                self.io.log('GUIDE_RETABLE', visit_id=v['id'],
                            task_id=e['task_id'], zone_id=f'T{rt[1]}',
                            result='CONFIRMED', reason=f'from=T{rt[0]}')
                self._save_visit(v)
            return True
        if not rt:
            return False
        if st == 'CANCELED' or e['table_id'] == rt[0]:
            # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 정리를 _retable_failed
            # 로 옮김(관제가 명령을 거절할 때도 같은 처리)
            self._retable_failed(
                v, e['task_id'],
                None if st == 'CANCELED' else f'fleet kept T{rt[0]} ({st})')
        return False

    # [수정 2026-12-05] 작업 지시 28 10.5 A-6: _retable_event 에서 옮김
    def _retable_failed(self, v: dict, task: str, why: str | None) -> None:
        """테이블 바꾸기를 접고 새로 잡은 테이블을 놓는다.

        Args:
            v: 바꾸기를 기다리던 방문(v['retable'] = (옛, 새)).
            task: GUIDE 임무 번호.
            why: 실패 사유. None 이면(임무 취소) 기록·알람 없이 정리만.
        """
        rt = v.get('retable')
        if not rt:
            return
        new = self.tables.get(rt[1])
        v['retable'] = None
        if new and new['visit'] == v['id'] and new['state'] == 'ASSIGNED':
            self._free_table(new)
        if why is None:
            return
        self.io.log('GUIDE_RETABLE', visit_id=v['id'], task_id=task,
                    zone_id=f'T{rt[0]}', result='FAIL', reason=why)
        self._occ_alarm('GUIDE_TABLE_OCCUPIED', 'retable refused',
                        visit=v['id'], table=rt[0], task=task,
                        once=('refused', v['id'], rt[0]))

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규
    def _occ_alarm(self, code: str, note: str, visit: int = 0,
                   table: int = 0, task: str = '',
                   once: tuple | None = None) -> None:
        """자리 점유 관련 관리자 알람(incident)을 내고 기록한다.

        Args:
            code: 알람 이름(GUIDE_TABLE_OCCUPIED, OCCUPANCY_LOST).
            note: 사람이 읽을 사유.
            visit: 방문 번호(없으면 0).
            table: 테이블 번호(없으면 0).
            task: 관련 임무 번호.
            once: 주면 같은 열쇠로는 한 번만 낸다.
        """
        if once is not None:
            if once in self.occ_alarmed:
                return
            self.occ_alarmed.add(once)
        self.incidents.append(dict(t=self.now, task=task, robot='',
                                   type='OCCUPANCY', reason=code, order=0,
                                   visit=visit, table=table, resolved='',
                                   note=note))
        zone = f'T{table}' if table else ''
        self.io.log(code, visit_id=visit, task_id=task, zone_id=zone,
                    reason=note)
        self.io.log('ALERT', visit_id=visit, task_id=task, zone_id=zone,
                    result='ADMIN_NOTIFIED', reason=f'{code} {note}')

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규
    def _resolve_occ(self, visit: int, how: str, code: str = '') -> None:
        """자리 점유 알람을 해결로 표시한다.

        Args:
            visit: 이 방문의 알람만(0 이면 방문과 무관한 알람).
            how: 해결 사유(SEATED, CANCELED, RESTORED).
            code: 주면 이 이름의 알람만.
        """
        for inc in self.incidents:
            if (inc.get('type') == 'OCCUPANCY' and not inc['resolved']
                    and inc['visit'] == visit
                    and (not code or inc['reason'] == code)):
                inc['resolved'] = how

    # [수정 2026-12-05] 작업 지시 28 10.6 삭제: _qr_cross_check(의자 QR 과
    # 자리 점유 판정 엇갈림 기록). 의자 QR 을 지우고 이용 종료도 자리 점유로 봄

    # [수정 2026-12-02] 사람 없음 확인 대기 상태로 두고 기록
    def _wait_empty(self, t, state):
        t['state'] = state
        self.io.log('WAIT_EMPTY', visit_id=t['visit'], zone_id=f"T{t['id']}", result=state,
                    reason=self._occupancy_note(t['id']))
        self._save_table(t)

    # 테이블을 다시 배정 가능(AVAILABLE)으로 돌리고 회전 시간을 기록
    def _free_table(self, t):
        self.io.log('TABLE_AVAILABLE', zone_id=f"T{t['id']}", visit_id=t['visit'],
                    reason=f"turnaround={self.now - t['t_end']:.1f}" if t['t_end'] else '')
        t.update(state='AVAILABLE', visit=0, vacant_since=None)
        self._save_table(t)

    # [수정 2026-11-24] AI 서버(frybot_ai guest_tracker)의 GUEST_TRACK 에는
    # visit_id 가 없어, Central Control 이 그 로봇이 맡은 안내로 채우는 데 씀
    def guiding_visit(self, robot_id: str) -> int:
        """이 로봇이 맡아 안내하러 가거나 안내 중인 방문 번호를 찾는다.

        Args:
            robot_id: 로봇 이름(예: 'pinky1').

        Returns:
            상태가 ASSIGNED 또는 GUIDING 이고 GUIDE 임무가 이 로봇에 배정된
            방문 번호. 없으면 0.
        """
        for v in self.visits.values():
            if (v.get('robot') == robot_id
                    and v['state'] in ('ASSIGNED', 'GUIDING')):
                return v['id']
        return 0

    # [수정 2026-11-24] 손님 고정: 안내 시작(AT_START)부터 자리 안내
    # 완료(ARRIVED)까지 AI 서버가 처음 본 손님을 고정하도록 목록을 줌
    def guiding_visits(self) -> dict[str, int]:
        """안내 중인 로봇과 방문 번호를 돌려준다(AI 서버 손님 고정용).

        GUIDING(안내 시작 뒤)과 GUIDE_FAILED(보류, RESUMED 로 같은 손님을
        다시 안내할 수 있어 고정을 유지)만 넣는다. 한 로봇에 둘 다 있으면
        GUIDING 이 앞선다.

        Returns:
            {robot_id: visit_id}.
        """
        out = {}
        for v in self.visits.values():
            rid = v.get('robot')
            if not rid:
                continue
            if v['state'] == 'GUIDING' or (
                    v['state'] == 'GUIDE_FAILED' and rid not in out):
                out[rid] = v['id']
        return out

    # ------------------------------------------------------------ events from the task manager
    # [수정 2026-11-25] I/F 정의서 v0.2 이름: TaskEvent, /fms/task_events ->
    # TaskProgress, /frybot/tasks/progress
    # [수정 2026-11-26] I/F v0.3 최종 판 이름(docstring):
    # /frybot/tasks/progress -> /fms/task_events, TaskProgress -> TaskEvent
    def on_task_event(self, e):
        """관제의 임무 이벤트(/fms/task_events)로 업무 상태를 갱신한다.

        Args:
            e: TaskEvent 를 옮긴 dict(task_id, task_type, state, robot_id,
                visit_id, order_id, item_id, table_id, reason).
        """
        ty, st = e['task_type'], e['state']
        self.io.persist('task', dict(task_id=e['task_id'], task_type=ty, state=st, robot_id=e['robot_id'],
                                     visit_id=e['visit_id'], order_id=e['order_id'], item_id=e['item_id'],
                                     table_id=e['table_id'], reason=e.get('reason', ''), updated_at=self.now))
        # 임무 보류: 관리자 알람(incident)으로 남김
        if st == 'SUSPENDED':
            self.incidents.append(dict(t=self.now, task=e['task_id'], robot=e['robot_id'], type=ty,
                                       reason=e.get('reason', ''), order=e['order_id'], visit=e['visit_id'],
                                       table=e['table_id'], resolved=''))
            self.io.persist('incident', dict(source='ADMIN_STOP' if e.get('reason') in ('E_STOP', 'PAUSED') else 'DEVICE_ERROR',
                                             robot_id=e['robot_id'], task_id=e['task_id'], order_id=e['order_id'],
                                             error_code=e.get('reason', ''), failed_state=ty, occurred_at=self.now))
            self.io.log('ALERT', task_id=e['task_id'], robot_id=e['robot_id'], visit_id=e['visit_id'],
                        order_id=e['order_id'], result='ADMIN_NOTIFIED', reason=e.get('reason', ''))
        # 재개·재배정·취소되면 그 임무의 알람을 해결로 표시
        if st in ('RESUMED', 'REASSIGNED', 'CANCELED'):
            for inc in self.incidents:
                if inc['task'] == e['task_id'] and not inc['resolved']:
                    inc['resolved'] = st
        # 안내 임무: 방문과 테이블 상태
        if ty == 'GUIDE':
            v = self.visits.get(e['visit_id'])
            if not v:
                return
            # [수정 2026-12-05] 작업 지시 28 10.3: 테이블 바꾸기 확인
            # (RETABLED)·실패(옛 테이블로 AT_START 등)·취소 정리
            if self._retable_event(v, e, st):
                return
            t = self.tables[v['table']]
            if st == 'ASSIGNED':
                v['robot'] = e['robot_id']
            elif st == 'AT_START':
                v['state'] = 'GUIDING'
            elif st == 'ARRIVED':
                v.update(state='SEATED', seated=self.now)
                # [수정 2026-12-05] 착석 확인(편집장 요청): 도착만으로 IN_USE
                # 로 바꾸지 않음. 테이블은 ASSIGNED 로 두고 착석 확인
                # (_seat_observed·SEAT_CONFIRM) 뒤 IN_USE. 도착 전 관측은
                # 쓰지 않도록 이어진 '사람 있음' 기록을 여기서 비움
                t['seat_obs'] = None
                # [수정 2026-12-05] 작업 지시 28 10.3: 이 방문의 자리 알람 해결
                self._resolve_occ(v['id'], 'SEATED')
                self.io.log('SEATED', visit_id=v['id'], zone_id=f"T{t['id']}", robot_id=e['robot_id'],
                            reason=f"checkin_to_seat={self.now - v['created']:.1f}")
            elif st == 'SUSPENDED':
                v['state'] = 'GUIDE_FAILED'
            elif st == 'RESUMED':
                v['state'] = 'GUIDING'
            elif st == 'REASSIGNED':
                v['state'] = 'ASSIGNED'
            elif st == 'CANCELED':
                v.update(state='CANCELED', left=self.now)
                self._free_table(t)
                self._resolve_occ(v['id'], 'CANCELED')  # [수정 2026-12-05] 10.3
            self._save_visit(v)
            self._save_table(t)
            return
        # 식기 회수 임무: 퇴식구 반납이 확인돼야 테이블을 비움
        if ty == 'COLLECT':
            t = self.tables.get(e['table_id'])
            if t and st == 'RETURNED' and t['state'] == 'COLLECTING':   # dishes confirmed at the return window
                # [수정 2026-12-02] occupancy_gate: 사람 없음 확인 뒤에만 비움
                if self.occupancy_gate and not self._empty_confirmed(t['id']):
                    self._wait_empty(t, 'WAIT_EMPTY_RELEASE')
                else:
                    self._free_table(t)
            return
        # 나머지(COOK, SERVE): 음식 항목 상태와 주문 상태
        it = self.items.get(e['item_id'])
        if not it:
            return
        o = self.orders[it['order']]
        if st == 'SUSPENDED':
            it['hold_from'], it['state'] = it['state'], 'ON_HOLD'
        elif st in ('RESUMED', 'REASSIGNED') and it['state'] == 'ON_HOLD':
            it['state'] = it['hold_from'] or 'QUEUED'
        elif st == 'CANCELED':
            it['state'] = 'CANCELED'
        elif ty == 'COOK' and st == 'COOKING':
            it['state'] = 'COOKING'
        elif ty == 'COOK' and st == 'READY':
            it.update(state='READY', ready=self.now)
            self.io.submit_task(lambda tid, it=it: it.update(serve_task=tid), task_type='SERVE', visit_id=o['visit'],
                                order_id=o['id'], item_id=it['id'], table_id=o['table'], menu=it['menu'])
        # [수정 2026-11-18] W2: v4 에 맞춰 적재(LOADED)와 테이블 이동 시작
        # (SERVING)을 나눔. 전에는 적재 이벤트에서 바로 SERVING 이었음
        elif ty == 'SERVE' and st == 'LOADED':
            it['state'] = 'LOADED'
        elif ty == 'SERVE' and st == 'SERVING':
            it['state'] = 'SERVING'
        elif ty == 'SERVE' and st == 'DELIVERED':
            it.update(state='DELIVERED', delivered=self.now)
            self.io.log('DELIVERED', visit_id=o['visit'], order_id=o['id'], task_id=e['task_id'],
                        robot_id=e['robot_id'], zone_id=f"T{o['table']}", result=it['menu'],
                        reason=f"order_to_delivery={self.now - o['created']:.1f} ready_to_delivery={self.now - it['ready']:.1f}")
        self._save_item(it)
        self._recompute_order(o)

    # 음식 항목들의 상태로 주문 상태를 다시 정함(바뀌면 저장)
    def _recompute_order(self, o):
        st = [self.items[i]['state'] for i in o['items']]
        live = [s for s in st if s != 'CANCELED']
        if not live:
            new = 'CANCELED'
        elif 'ON_HOLD' in live:
            new = 'ON_HOLD'
        elif all(s == 'DELIVERED' for s in live):
            new = 'COMPLETED'
        # [수정 2026-11-18] W2: 주문에는 LOADED 가 없으므로 SERVING 으로 묶음
        # (주문 상태가 바뀌는 시점은 전과 같음)
        elif any(s in ('LOADED', 'SERVING', 'DELIVERED') for s in live):
            new = 'SERVING'
        elif any(s in ('COOKING', 'READY') for s in live):
            new = 'COOKING'
        else:
            new = 'ORDERED'
        if new != o['state']:
            o['state'] = new
            if new == 'COMPLETED':
                o['completed'] = self.now
                self.io.log('ORDER_COMPLETED', visit_id=o['visit'], order_id=o['id'],
                            reason=f"order_to_complete={self.now - o['created']:.1f}")
            self._save_order(o)

    # ------------------------------------------------------- task rejection
    # [수정 2026-12-05] 작업 지시 28 10.5 A-6(R16-10): 관제가 임무를 거절하면
    # 전에는 central_control 이 오류 로그만 남겨 음식 READY·테이블
    # ASSIGNED/COLLECTING 에 머물렀음. 거절을 받아 종류별로 정리한다
    def on_task_rejected(self, kw: dict, message: str, cb=None) -> None:
        """관제가 임무 요청을 거절했을 때 업무 상태를 정리한다.

        GUIDE: 방문 GUIDE_FAILED, 배정 테이블 반환. COOK: 음식 항목
        CANCELED(이용 종료를 막지 않음). SERVE·COLLECT: 상태를 그대로 두고
        TASK_RETRY_SEC 마다 다시 요청(서빙 로봇이 돌아오면 받아짐). 모두
        관리자 알람(TASK_REJECTED)과 기록(TASK_REJECT)을 남기고, 같은 대상의
        재요청 거절에는 알람을 다시 내지 않는다.

        Args:
            kw: 거절된 요청 인자(SubmitTask 필드, task_type 포함).
            message: 관제의 거절 사유.
            cb: 요청할 때 넘긴 수락 콜백(재요청에 다시 씀).
        """
        ty = kw.get('task_type', '')
        vid, tid = int(kw.get('visit_id', 0)), int(kw.get('table_id', 0))
        iid = int(kw.get('item_id', 0))
        key = (ty, vid, iid, tid)
        first = key not in self.reject_alarm
        if first:
            self.io.log('TASK_REJECT', visit_id=vid,
                        order_id=int(kw.get('order_id', 0)),
                        zone_id=f'T{tid}' if tid else '', result=ty,
                        reason=message)
        if ty == 'GUIDE':
            v = self.visits.get(vid)
            if v and v['state'] == 'ASSIGNED' and not v['guide_task']:
                v['state'] = 'GUIDE_FAILED'
                t = self.tables.get(v['table'])
                if t and t['visit'] == vid and t['state'] == 'ASSIGNED':
                    self._free_table(t)
                self._retable_failed(v, '', None)
                self._save_visit(v)
        elif ty == 'COOK':
            it = self.items.get(iid)
            if it and it['state'] == 'QUEUED' and not it['cook_task']:
                it['state'] = 'CANCELED'
                self._save_item(it)
                self._recompute_order(self.orders[it['order']])
        elif ty in ('SERVE', 'COLLECT'):
            self.task_retry.append([self.now + TASK_RETRY_SEC, dict(kw), cb])
        if first:
            inc = dict(t=self.now, task='', robot='', type=ty,
                       reason='TASK_REJECTED', order=int(kw.get('order_id', 0)),
                       visit=vid, table=tid, resolved='', note=message)
            self.reject_alarm[key] = inc
            self.incidents.append(inc)
            self.io.log('ALERT', visit_id=vid, zone_id=f'T{tid}' if tid else '',
                        result='ADMIN_NOTIFIED',
                        reason=f'TASK_REJECTED {ty} {message}')

    def on_command_refused(self, cmd: str, target: str, arg: str,
                           message: str) -> None:
        """관제가 Central Control 의 명령을 거절했을 때 정리한다.

        지금은 SET_GUIDE_TABLE 만 처리한다(새로 잡은 테이블을 놓고 알람).

        Args:
            cmd: 명령 이름.
            target: 명령 대상(SET_GUIDE_TABLE 은 GUIDE 임무 번호).
            arg: 명령 값.
            message: 관제의 거절 사유.
        """
        if cmd != 'SET_GUIDE_TABLE':
            return
        for v in self.visits.values():
            if v.get('guide_task') == str(target) and v.get('retable'):
                self._retable_failed(v, str(target), f'refused: {message}')

    # 거절된 SERVE·COLLECT 를 때가 되면 다시 요청. 그 사이 상태가 바뀌었으면
    # (취소, 관리자 테이블 해제 등) 버림
    def _retry_tick(self) -> None:
        due = [r for r in self.task_retry if r[0] <= self.now]
        if not due:
            return
        self.task_retry = [r for r in self.task_retry if r[0] > self.now]
        for _, kw, cb in due:
            ty = kw['task_type']
            key = (ty, int(kw.get('visit_id', 0)), int(kw.get('item_id', 0)),
                   int(kw.get('table_id', 0)))
            if ty == 'SERVE':
                it = self.items.get(int(kw['item_id']))
                gone = not it or it['state'] != 'READY' or it['serve_task']
            else:
                t = self.tables.get(int(kw['table_id']))
                gone = not t or t['state'] != 'COLLECTING' \
                    or t['visit'] != int(kw['visit_id'])
            if gone:                       # 취소·관리자 해제: 알람도 해결로
                inc = self.reject_alarm.pop(key, None)
                if inc and not inc['resolved']:
                    inc['resolved'] = 'CANCELED'
                continue

            def accepted(task_id, cb=cb, key=key):
                if cb:
                    cb(task_id)
                inc = self.reject_alarm.pop(key, None)
                if inc and not inc['resolved']:
                    inc.update(resolved='ACCEPTED', task=task_id)
                    self.io.log('TASK_REJECT', task_id=task_id,
                                visit_id=inc['visit'],
                                zone_id=f"T{inc['table']}" if inc['table']
                                else '', result='ACCEPTED',
                                reason=f'{key[0]} retried')
            self.io.submit_task(accepted, **dict(kw))

    # ---------------------------------------------------- AI server results
    # [수정 2026-12-05] 작업 지시 28 10.6 삭제: on_seat_qr(의자 QR 으로 빈자리
    # 판정). 실제 QR 판독 코드가 없고 같은 사실을 TABLE_OCCUPANCY 가 직접
    # 보므로 이용 종료 판정을 on_table_occupancy 로 옮김(사용자 결정)

    # [수정 2026-12-02] TABLE_OCCUPANCY 값 검증. central_control 이 이전
    # 관측을 읽기 전에 먼저 부름(잘못된 table_id 로 dict 를 조회하지 않게)
    @staticmethod
    def check_occupancy_input(table_id, seats, occupied_seats):
        """TABLE_OCCUPANCY 값의 타입과 범위를 검사한다.

        Args:
            table_id: 테이블 번호(int, 1~6).
            seats: 좌석 수(int, 1 이상).
            occupied_seats: 사람이 앉은 좌석 수(int, 0 이상).

        Raises:
            ValueError: 타입(bool·str·float·list 등)이나 범위가 잘못된 경우.
        """
        for name, val, lo in (('table_id', table_id, 1), ('seats', seats, 1),
                              ('occupied_seats', occupied_seats, 0)):
            if type(val) is not int:
                raise ValueError(f'{name} must be int, got {val!r}')
            if val < lo:
                raise ValueError(f'{name} must be >= {lo}, got {val}')
        if table_id not in OCCUPANCY_TABLE_IDS:
            raise ValueError(f'table_id out of range: {table_id}')

    # [수정 2026-12-02] AI 서버의 TABLE_OCCUPANCY(자리 점유 카메라 착석 인원)
    def on_table_occupancy(self, table_id, seats, occupied_seats):
        """테이블 사람 유무 관측을 기억하고 빈자리·확인 대기를 판정한다.

        occupied_seats == 0 이 '사람 없음'. 이용 중(IN_USE)인 테이블은
        착석 5초 뒤부터 사람 없음이면 VACANT_CHECK, 다시 사람이 보이면
        IN_USE 로 돌린다(이용 종료는 tick() 이 vacant_sec 뒤에 함).
        WAIT_EMPTY_COLLECT 는 식기 회수(COLLECT)를 요청하고,
        WAIT_EMPTY_RELEASE 는 테이블을 비운다(AVAILABLE).

        Args:
            table_id: 테이블 번호(int, 1~6).
            seats: 좌석 수(int, 1 이상).
            occupied_seats: 사람이 앉은 좌석 수(int, 0 이상).

        Returns:
            이 관측으로 바뀐 테이블 상태 이름. 바뀌지 않았거나 매장에 없는
            테이블이면 None.

        Raises:
            ValueError: 타입(bool·str·float 등)이나 범위가 잘못된 경우.
        """
        self.check_occupancy_input(table_id, seats, occupied_seats)
        t = self.tables.get(table_id)
        if t is None:                                              # not configured on this map: ignore
            return None
        prev = self.occupancy.get(table_id)
        self.occupancy[table_id] = (occupied_seats, self.now)
        # [수정 2026-12-05] 작업 지시 28 10.3: '사람 있음'이 이어진 시작
        # 시각과 수신 시각(끊김 알람·재확인용)
        if occupied_seats > 0:
            self.occ_since.setdefault(table_id, self.now)
        else:
            self.occ_since.pop(table_id, None)
        self.occ_rx = self.now
        if self.occ_lost:
            self.occ_lost = False
            self.io.log('OCCUPANCY_RESTORED', zone_id=f'T{table_id}')
            self._resolve_occ(0, 'RESTORED', code='OCCUPANCY_LOST')
        # [수정 2026-12-05] 착석 확인(편집장 요청): 안내 도착 뒤 착석 확인
        if self._seat_waiting(t):
            return 'IN_USE' if self._seat_observed(t, occupied_seats, prev) \
                else None
        # [수정 2026-12-05] 작업 지시 28 10.6: 의자 QR(on_seat_qr)에서 옮긴
        # 빈자리 판정. 규칙(착석 5초 뒤부터, 잠깐 비움은 복귀)은 그대로
        if t['state'] in ('IN_USE', 'VACANT_CHECK'):
            v = self.visits.get(t['visit'])
            if occupied_seats == 0 and v and self.now - v['seated'] > 5.0:
                if t['vacant_since'] is None:
                    t.update(vacant_since=self.now, state='VACANT_CHECK')
            elif occupied_seats > 0 and t['state'] == 'VACANT_CHECK':
                # 잠깐 자리를 비운 손님이 돌아옴
                t.update(vacant_since=None, state='IN_USE')
            return None
        if occupied_seats != 0 or t['state'] not in WAIT_EMPTY_STATES:
            return None
        # _free_table 이 t['visit'] 을 0 으로 비우므로 기록용으로 먼저 받아 둠
        vid = t['visit']
        if t['state'] == 'WAIT_EMPTY_COLLECT':
            self._submit_collect(t)
        else:
            self._free_table(t)
        self.io.log('EMPTY_CONFIRMED', visit_id=vid, zone_id=f'T{table_id}', result=t['state'])
        return t['state']

    # [수정 2026-12-05] 착석 확인(편집장 요청): 신규
    def _seat_waiting(self, t: dict) -> bool:
        """안내 도착 뒤 착석 확인을 기다리는 테이블인지.

        Args:
            t: 테이블.

        Returns:
            테이블이 ASSIGNED 이고 그 방문이 SEATED(안내 도착)이면 True.
        """
        v = self.visits.get(t['visit'])
        return (t['state'] == 'ASSIGNED' and v is not None
                and v['state'] == 'SEATED')

    # [수정 2026-12-05] 착석 확인(편집장 요청): 신규
    def _seat_observed(self, t: dict, occupied: int,
                       prev: tuple | None) -> bool:
        """착석 확인 대기 테이블의 관측 하나로 착석을 판정한다.

        안내 도착 뒤에 받은 '사람 있음'만 센다. 관측 사이가
        occupancy_valid_sec 를 넘거나 '사람 없음'이 오면 처음부터 다시
        센다. 처음 받은 시각부터 occupancy_hold_sec 이상 이어지면 확인.

        Args:
            t: 착석 확인 대기 테이블.
            occupied: 이번 관측의 착석 인원.
            prev: 이번 관측 전의 마지막 관측(인원, 수신 시각) 또는 None.

        Returns:
            착석을 확인해 IN_USE 로 바꿨으면 True.
        """
        if occupied <= 0:
            t['seat_obs'] = None
            return False
        since = t.get('seat_obs')
        if since is None or prev is None or prev[0] <= 0 \
                or self.now - prev[1] > self.occupancy_valid_sec:
            since = t['seat_obs'] = self.now
        if self.now - since < self.occupancy_hold_sec:
            return False
        self._confirm_seat(t, 'OCCUPANCY')
        return True

    # [수정 2026-12-05] 착석 확인(편집장 요청): 신규
    def _confirm_seat(self, t: dict, source: str) -> None:
        """착석을 확인해 테이블을 이용 중(IN_USE, 주문 가능)으로 바꾼다.

        Args:
            t: 착석 확인 대기 테이블.
            source: 'OCCUPANCY'(자리 점유 관측) 또는 'ADMIN'(관리자).
        """
        v = self.visits[t['visit']]
        t.update(state='IN_USE', seat_obs=None)
        self._save_table(t)
        self.io.log('SEAT_CONFIRMED', visit_id=v['id'], zone_id=f"T{t['id']}",
                    result=source,
                    reason=f"arrived_to_confirm={self.now - v['seated']:.1f} "
                           f"{self._occupancy_note(t['id'])}")

    def tick(self, now):
        """업무 시각을 갱신하고 빈자리 판정이 끝난 테이블을 이용 종료한다.

        VACANT_CHECK 가 vacant_sec 이상 이어지면 end_use('OCCUPANCY'). 음식이
        남아 거절되면 판정 시각을 다시 센다. VACANT_CHECK 중 관측이
        occupancy_valid_sec 넘게 없으면 확인 없이 끝내지 않고 IN_USE 로
        되돌린다.

        Args:
            now: 현재 시각(unix 초).
        """
        self.now = now
        # [수정 2026-12-05] 작업 지시 28 10.6: 출처 'QR' -> 'OCCUPANCY',
        # 관측이 끊기면 빈자리 판정을 거둠(확인 없는 종료 금지)
        for t in self.tables.values():
            if t['state'] != 'VACANT_CHECK':
                continue
            obs = self.occupancy.get(t['id'])
            if obs is None or now - obs[1] > self.occupancy_valid_sec:
                t.update(vacant_since=None, state='IN_USE')
            elif now - t['vacant_since'] >= self.vacant_sec:
                ok, _ = self.end_use(t['id'], 'OCCUPANCY')
                if not ok:
                    t['vacant_since'] = now
        # [수정 2026-12-05] 작업 지시 28 10.3: 배정 뒤 재확인·무단 착석·끊김
        if self.occupancy_guide:
            self._occupancy_tick()
        # [수정 2026-12-05] 작업 지시 28 10.5 A-6: 거절된 임무 재요청
        self._retry_tick()

    # ------------------------------------------------------------ operator
    def admin(self, cmd, target, arg=''):
        """매장 쪽 관리자 명령(SET_TABLE, END_USE)을 처리한다.

        Args:
            cmd: 명령 이름.
            target: 테이블 번호(문자열).
            arg: SET_TABLE 의 값('AVAILABLE' 또는 'CLOSED').

        Returns:
            (성공 여부, 안내 문구). 매장 명령이 아니면 None.
        """
        # [수정 2026-12-05] 작업 지시 28 A-5: 숫자가 아닌 target·없는 테이블은
        # 예외(int() 의 ValueError) 대신 거절과 안내 문구(R16-11)
        # [수정 2026-12-05] 착석 확인(편집장 요청): SEAT_CONFIRM(관리자가
        # 손님 착석을 눈으로 확인, 자리 점유 카메라가 없거나 못 볼 때)
        if cmd in ('SET_TABLE', 'END_USE', 'SEAT_CONFIRM'):
            tid = self._admin_table(target)
            if tid is None:
                return False, f'없는 테이블입니다: {target!r}'
        if cmd == 'SEAT_CONFIRM':
            t = self.tables[tid]
            if not self._seat_waiting(t):
                return False, (f"착석 확인 대기 중인 테이블이 아닙니다: "
                               f"T{tid} {t['state']}")
            self._confirm_seat(t, 'ADMIN')
            return True, f'table {tid} -> IN_USE (착석 확인)'
        if cmd == 'SET_TABLE':
            if arg not in ('AVAILABLE', 'CLOSED'):
                return False, ('SET_TABLE 값은 AVAILABLE 또는 CLOSED 입니다: '
                               f'{arg!r}')
            t = self.tables[tid]
            # [수정 2026-12-02] 사람 없음 확인 대기(WAIT_EMPTY_*)도 관리자가
            # 강제로 비울 수 있음(확인이 영영 안 와 테이블이 갇히지 않게)
            if arg == 'AVAILABLE' and t['state'] in ('COLLECTING',) + WAIT_EMPTY_STATES \
                    or arg == 'CLOSED' and t['state'] == 'AVAILABLE':
                if arg == 'AVAILABLE':
                    if t['state'] in WAIT_EMPTY_STATES:
                        self.io.log('EMPTY_OVERRIDE', visit_id=t['visit'], zone_id=f"T{t['id']}", result='ADMIN',
                                    reason=f"{t['state']} {self._occupancy_note(t['id'])}")
                    self._free_table(t)
                else:
                    t['state'] = 'CLOSED'
                self._save_table(t)
                return True, f"table {t['id']} -> {t['state']}"
            if arg == 'AVAILABLE' and t['state'] == 'CLOSED':
                t['state'] = 'AVAILABLE'
                # [수정 2026-11-17] T-28: 사용 재개가 DB 에 저장되지 않았음
                self._save_table(t)
                return True, f"table {t['id']} -> AVAILABLE"
            return False, '이 상태에서는 바꿀 수 없습니다 (중복 배정 방지).'
        if cmd == 'END_USE':
            return self.end_use(tid, 'ADMIN')
        return None

    # [수정 2026-12-05] 작업 지시 28 A-5: 신규
    def _admin_table(self, target: str) -> int | None:
        """관리자 명령의 target 을 있는 테이블 번호로 바꾼다.

        Args:
            target: 테이블 번호 문자열(앞뒤 공백 허용).

        Returns:
            테이블 번호. 정수가 아니거나 매장에 없는 테이블이면 None.
        """
        try:
            tid = int(str(target).strip())
        except ValueError:
            return None
        return tid if tid in self.tables else None

    # ------------------------------------------------------------ persistence + snapshot
    # 아래 _save_* 는 업무 상태를 db.SCHEMA 의 표 형식으로 저장
    def _save_table(self, t):
        self.io.persist('dining_table', dict(table_id=t['id'], seats=t['seats'], status=t['state'], visit_id=t['visit'],
                                             updated_at=self.now))

    def _save_visit(self, v):
        self.io.persist('visit', dict(visit_id=v['id'], party_size=v['party'], table_id=v['table'] or None,
                                      status=v['state'], created_at=v['created'], seated_at=v['seated'], ended_at=v['left']))

    def _save_order(self, o):
        self.io.persist('orders', dict(order_id=o['id'], visit_id=o['visit'], table_id=o['table'], status=o['state'],
                                       created_at=o['created'], completed_at=o['completed']))

    def _save_item(self, it):
        self.io.persist('order_item', dict(item_id=it['id'], order_id=it['order'], menu=it['menu'], status=it['state'],
                                           cook_task_id=it['cook_task'], serve_task_id=it['serve_task'],
                                           ready_at=it['ready'], delivered_at=it['delivered']))

    # [수정 2026-11-25] I/F 정의서 v0.2 이름: /frybot/state ->
    # /frybot/central/view_state
    # [수정 2026-11-26] I/F v0.3 최종 판 이름(docstring):
    # /frybot/central/view_state -> /frybot/state
    def snapshot(self):
        """화면용 업무 상태(/frybot/state 의 본문)를 돌려준다.

        Returns:
            테이블 전체, 최근 방문·주문 30건, 최근 알람 20건, 메뉴를 담은 dict.
        """
        # [수정 2026-12-02] 테이블마다 마지막 TABLE_OCCUPANCY(occupied, age 초).
        # 관측이 없으면 None
        def occ(tid):
            obs = self.occupancy.get(tid)
            return None if obs is None else dict(occupied=obs[0], age=round(self.now - obs[1], 1))
        # [수정 2026-12-05] 작업 지시 28 10.3: 테이블 판정(occ_state:
        # empty·occupied·unknown), 무단 착석(intruder), 설정·끊김(occupancy_cfg)
        return {
            'now': self.now,
            'tables': [dict(id=t['id'], seats=t['seats'], state=t['state'], visit=t['visit'],
                            can_end=self.can_end_use(t['id']),
                            occupancy=occ(t['id']),
                            occ_state=self._occ_state(t['id']),
                            # [수정 2026-12-05] 착석 확인(편집장 요청)
                            seat_wait=self._seat_waiting(t),
                            intruder=bool(t.get('intruder')))
                       for t in self.tables.values()],
            'occupancy_cfg': dict(guide=self.occupancy_guide,
                                  gate=self.occupancy_gate,
                                  valid_sec=self.occupancy_valid_sec,
                                  hold_sec=self.occupancy_hold_sec,
                                  unknown_ok=self.occupancy_unknown_ok,
                                  lost=self.occ_lost),
            'visits': [dict(v) for v in list(self.visits.values())[-30:]],
            'orders': [dict(id=o['id'], visit=o['visit'], table=o['table'], state=o['state'],
                            age=round(self.now - o['created'], 1),
                            items=[dict(id=i, menu=self.items[i]['menu'], name=MENU[self.items[i]['menu']]['name'],
                                        state=self.items[i]['state']) for i in o['items']])
                       for o in list(self.orders.values())[-30:]],
            'incidents': self.incidents[-20:],
            'menu': MENU,
        }
