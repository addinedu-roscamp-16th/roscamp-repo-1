# FryBot API: the only door between ROS (laptop) and MySQL. ROS never touches the DB directly.
import hashlib
import math
import json
import os
import time
from contextlib import contextmanager
from datetime import UTC, datetime
from typing import Literal
from urllib.request import Request, urlopen
from uuid import uuid4
from zoneinfo import ZoneInfo

import pymysql
from fastapi import FastAPI, HTTPException, Query
import dashboard
import fleet_stop
import provenance
import logging
import threading
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

app = FastAPI(title='FryBot API')
app.include_router(fleet_stop.app.router)
# intent_matcher menu key -> menu.name in DB (SR-009 seed: 치킨, 볶음밥)
MENU_KEY_TO_NAME = {'chicken': '치킨', 'fried_rice': '볶음밥'}


FINAL = os.getenv('FRYBOT_SCHEMA') == 'final'
DATA_SOURCE = provenance.configured_source(os.environ) if FINAL else None
GUIDE = FINAL or os.getenv('FRYBOT_SCHEMA') == 'guide'
SIM_ADMIN = os.getenv('FRYBOT_SIM_ADMIN') == '1'
QTY_COLUMN = 'quantity' if GUIDE else 'qty'
TABLE_STATES = {'ASSIGNED': 'RESERVED', 'IN_USE': 'OCCUPIED'} if GUIDE and not FINAL else {}
API_STATES = {v: k for k, v in TABLE_STATES.items()}


def guide_item(cur, order_id, menu_id, price, qty):
    if qty < 1 or qty > 1000 or price * qty >= 10**10:
        raise HTTPException(422, 'invalid order quantity or subtotal')
    cur.execute('INSERT INTO order_item (order_id,menu_id,quantity,unit_price,subtotal) '
                'VALUES (%s,%s,%s,%s,%s)', (order_id, menu_id, qty, price, price * qty))
    item_id = cur.lastrowid
    cur.executemany("INSERT INTO food_unit (order_item_id,unit_no,status) VALUES (%s,%s,'ORDERED')",
                    [(item_id, n) for n in range(1, qty + 1)])


@contextmanager
def db():
    conn = pymysql.connect(host=os.environ.get('DB_HOST', 'db'), user=os.environ['DB_USER'],
                           password=os.environ['DB_PASSWORD'], database=os.environ.get('DB_NAME', 'frybot'),
                           charset='utf8mb4', cursorclass=pymysql.cursors.DictCursor, autocommit=False)
    try:
        if FINAL:
            with conn.cursor() as cur:
                cur.execute('SET @frybot_source=%s', (DATA_SOURCE,))
        yield conn
        conn.commit()
    except Exception:
        conn.rollback()
        raise
    finally:
        conn.close()


class VoiceCommand(BaseModel):
    table_id: int
    intent: str
    menu: list[str] = []
    qty: int | None = None
    text: str = ''
    normalized: str = ''


@app.get('/api/health')
@app.get('/health')
def health():
    with db() as c, c.cursor() as cur:
        cur.execute('SELECT MAX(version) AS v FROM schema_version')
        version = cur.fetchone()['v']
        if (FINAL and version != 4) or (not GUIDE and version != 3):
            raise HTTPException(503, 'DB schema does not match FRYBOT_SCHEMA')
        try:
            cur.execute(f'SELECT {QTY_COLUMN} FROM order_item LIMIT 0')
            if FINAL:
                cur.execute('SELECT data_source, robot_id, observed_at_utc FROM robot_latest LIMIT 0')
                cur.execute('SELECT quantity, unit_price, subtotal, data_source FROM order_item LIMIT 0')
                cur.execute('SELECT food_unit_id, order_item_id, unit_no FROM food_unit LIMIT 0')
        except pymysql.MySQLError as exc:
            raise HTTPException(503, 'Required DB columns unavailable') from exc
        return {'ok': True, 'schema_version': version}


@app.get('/tables')
def tables():
    with db() as c, c.cursor() as cur:
        cur.execute('SELECT * FROM v_table_board ORDER BY table_id')
        return cur.fetchall()


@app.get('/orders/{order_id}')
def order(order_id: int):
    with db() as c, c.cursor() as cur:
        cur.execute('SELECT * FROM v_order_progress WHERE order_id=%s', (order_id,))
        row = cur.fetchone()
        if not row:
            raise HTTPException(404, 'order not found')
        cur.execute(f'SELECT m.name, oi.{QTY_COLUMN} AS qty FROM order_item oi JOIN menu m USING (menu_id) WHERE order_id=%s',
                    (order_id,))
        row['items'] = cur.fetchall()
        return row



def web_table(row):
    return {
        'table_id': row['table_id'], 'code': row.get('table_code', f"T{row['table_id']}"),
        'seats': row['seats'], 'status': API_STATES.get(row['table_status'], row['table_status']),
        'visit_id': str(row['visit_id']) if row['visit_id'] is not None else None,
    }


def web_time(value):
    if value is None:
        return None
    zone = ZoneInfo(os.environ.get('DB_TIME_ZONE', 'Asia/Seoul'))
    return value.replace(tzinfo=zone).isoformat()


def ros_api(path, body=None):
    base = os.environ['FRYBOT_ROS_WEB_URL'].rstrip('/')
    if FINAL and body is not None:
        ros_api('/api/state')
    request = Request(
        base + path, data=json.dumps(body).encode() if body is not None else None,
        headers={'Content-Type': 'application/json'},
    )
    try:
        with urlopen(request, timeout=6) as reply:
            result = json.load(reply)
            if FINAL and path == '/api/state' and not provenance.matches(result, DATA_SOURCE):
                raise WebError(503, 'RESULT_UNCONFIRMED', 'ROS 데이터 출처 불일치')
            return result
    except (OSError, ValueError) as exc:
        raise WebError(503, 'RESULT_UNCONFIRMED') from exc


# [수정 2026-12-10] 작업 지시 44: 관제 접수로 만든 웹 방문의 관제 연결
def ros_visit_link(cur, visit_id):
    """웹 방문 번호로 관제 방문 연결을 찾는다.

    Args:
        cur: DB 커서.
        visit_id: 웹 방문 번호.

    Returns:
        방문 접수 요청(web_request operation='visit')의 operation_result
        {'ros_visit_id', 'session', 'table_id'}. 관제 접수가 아니면 None.
    """
    cur.execute(
        "SELECT operation_result FROM web_request WHERE operation='visit' "
        "AND JSON_UNQUOTE(JSON_EXTRACT(response, '$.visit_id'))=%s "
        'AND operation_result IS NOT NULL', (str(visit_id),),
    )
    row = cur.fetchone()
    return json.loads(row['operation_result']) if row else None


# [수정 2026-12-10] 작업 지시 44: 관제 상태 → 웹 방문·테이블 동기화.
# 관제 방문 상태 → 화면 안내 단계, 관제 테이블 상태 → 웹 테이블 상태
# (그 밖의 COLLECTING·WAIT_EMPTY_*·CLOSED 는 CLEANING)
ROS_GUIDE = {'ASSIGNED': 'TO_ENTRANCE', 'GUIDING': 'GUIDING',
             'SEATED': 'ARRIVED', 'GUIDE_FAILED': 'EXCEPTION'}
ROS_TABLE = {'AVAILABLE': 'AVAILABLE', 'ASSIGNED': 'ASSIGNED',
             'IN_USE': 'IN_USE', 'VACANT_CHECK': 'IN_USE'}
ROS_VISIT_LINKS = (
    'SELECT v.visit_id, v.status, v.table_id, w.operation_result '
    'FROM web_request w JOIN visit v ON v.visit_id = CAST('
    "JSON_UNQUOTE(JSON_EXTRACT(w.response, '$.visit_id')) AS UNSIGNED) "
    "WHERE w.operation='visit' AND w.operation_result IS NOT NULL "
    "AND v.status<>'END_OF_USE'"
)


def sync_ros_visits(cur, snapshot=None):
    """관제 /api/state 로 연결된 웹 방문·테이블 상태를 맞춘다.

    Args:
        cur: DB 커서.

    Returns:
        {웹 방문 번호: 안내 진행(dict)}. 관제 주소가 없거나 관제가 답하지
        않으면 None(화면은 DB 값 그대로). 관제 세션이 바뀐 방문은 안내
        단계를 EXCEPTION 으로 둔다(매핑이 깨짐, 다시 맞추지 않음).
    """
    if not os.environ.get('FRYBOT_ROS_WEB_URL'):
        return None
    try:
        state = ros_api('/api/state')
        rest = state.get('rest') or {}
        if abs(time.time()-rest.get('now',0)) > 5:
            return None
        session = ros_api('/api/order-state?order_id=0').get('session')
        if not isinstance(session, str) or not session:
            return None
    except WebError:
        return None
    if snapshot is not None:
        snapshot.update(state, session=session)
    ros_tables = {t['id']: t for t in rest.get('tables', [])}
    ros_visits = {v['id']: v for v in rest.get('visits', [])}
    cur.execute('SELECT table_id FROM dining_table')
    for row in cur.fetchall():
        t = ros_tables.get(row['table_id'])
        if t is not None:
            status = ROS_TABLE.get(t['state'], 'CLEANING')
            status = TABLE_STATES.get(status, status)
            if FINAL:
                cur.execute('UPDATE dining_table SET status=%s, data_source=@frybot_source '
                            'WHERE table_id=%s AND (status<>%s OR data_source<>@frybot_source)',
                            (status, row['table_id'], status))
            else:
                cur.execute('UPDATE dining_table SET status=%s WHERE table_id=%s AND status<>%s',
                            (status, row['table_id'], status))
    cur.execute(ROS_VISIT_LINKS + (' AND v.data_source=@frybot_source AND w.data_source=@frybot_source' if FINAL else ''))
    guides = {}
    for row in cur.fetchall():
        link = json.loads(row['operation_result'])
        guide = {'state': 'EXCEPTION', 'robot_id': None,
                 'queue_position': None, 'eta_sec': None, 'progress': None}
        guides[row['visit_id']] = guide
        rv = ros_visits.get(link['ros_visit_id'])
        if link.get('session') != session or rv is None:
            continue
        guide['state'] = ROS_GUIDE.get(rv['state'], 'ARRIVED')
        guide['progress'] = 1 if guide['state'] == 'ARRIVED' else None
        if rv['state'] in ('LEFT', 'CANCELED', 'REJECTED'):
            cur.execute("UPDATE visit SET status='END_OF_USE', "
                        'ended_at=NOW(3) WHERE visit_id=%s',
                        (row['visit_id'],))
            continue
        table_id = rv.get('table') or row['table_id']
        t = ros_tables.get(table_id) or {}
        status = row['status']
        if (status == 'ASSIGNED' and t.get('visit') == rv['id']
                and t.get('state') in ('IN_USE', 'VACANT_CHECK')):
            status = 'IN_USE'
        if (status, table_id) != (row['status'], row['table_id']):
            cur.execute(
                'UPDATE visit SET status=%s, table_id=%s WHERE visit_id=%s',
                (status, table_id, row['visit_id']))
    return guides


def ros_order_binding(visit_id):
    try:
        bindings = json.loads(os.environ.get('FRYBOT_ROS_VISIT_BINDINGS') or '{}')
    except ValueError as exc:
        raise WebError(503, 'RESULT_UNCONFIRMED') from exc
    binding = bindings.get(str(visit_id)) if isinstance(bindings, dict) else None
    if (not isinstance(binding, dict) or not isinstance(binding.get('session'), str)
            or not binding['session'] or type(binding.get('visit_id')) is not int or binding['visit_id'] <= 0):
        raise WebError(503, 'RESULT_UNCONFIRMED')
    return binding


def sync_ros_order_status(cur, orders, *, overview=None):
    """Only the admin overview may display unresolved orders from DB.
    Keep customer reads and end-of-visit checks strict.
    """
    if not orders or not os.environ.get('FRYBOT_ROS_WEB_URL'):
        return
    if overview is not None and not overview.get('session'):
        return  # ROS unavailable. The dashboard reports ros_connected=False.
    ids = [order['order_id'] for order in orders if not FINAL or order['data_source']==DATA_SOURCE]
    if not ids:
        return
    placeholders = ','.join('%s' for _ in ids)
    cur.execute(
        "SELECT operation_result FROM web_request WHERE operation='order' "
        "AND JSON_UNQUOTE(JSON_EXTRACT(response, '$.order_id')) IN (" + placeholders + ') '
        'AND operation_result IS NOT NULL', ids,
    )
    links = {}
    for row in cur.fetchall():
        link = json.loads(row['operation_result'])
        links[link['web_order_id']] = link
    if not links:
        return
    for order in orders:
        link = links.get(order['order_id'])
        if link is None or order['status'] in ('COMPLETED', 'CANCELED'):
            continue
        try:
            # ROS can reuse order IDs after a restart. Never rebind by ID alone.
            if overview is not None and link['session'] != overview['session']:
                raise WebError(503, 'RESULT_UNCONFIRMED')
            snapshot = ros_api(f"/api/order-state?order_id={link['ros_order_id']}")
            if (not isinstance(snapshot, dict) or
                    (snapshot.get('session'), snapshot.get('visit_id')) != (link['session'], link['visit_id'])):
                raise WebError(503, 'RESULT_UNCONFIRMED')
            status = snapshot.get('status')
            if status not in ('ORDERED', 'COOKING', 'READY', 'SERVING', 'ARRIVED', 'COMPLETED', 'ON_HOLD', 'CANCELED'):
                raise WebError(503, 'RESULT_UNCONFIRMED')
        except WebError as error:
            if overview is None or error.code != 'RESULT_UNCONFIRMED':
                raise
            overview.setdefault('unconfirmed_orders', set()).add(order['order_id'])
            continue
        if status == 'ARRIVED':
            order['delivery_step'] = snapshot.get('delivery_step')
        if FINAL and status != order['status']:
            cur.execute("UPDATE food_unit f JOIN order_item i USING(order_item_id) SET f.status=%s WHERE i.order_id=%s",
                        ('DELIVERED' if status=='COMPLETED' else status, order['order_id']))
            if status in ('READY','SERVING','ARRIVED','COMPLETED'):
                cur.execute("UPDATE order_item SET ready_at=COALESCE(ready_at,NOW(3)) WHERE order_id=%s",(order['order_id'],))
            if status not in ('COMPLETED','CANCELED','ON_HOLD'):
                cur.execute("UPDATE orders SET status=%s WHERE order_id=%s AND status NOT IN ('COMPLETED','CANCELED')",
                            (status,order['order_id']))
        order['status'] = status
        if status in ('COMPLETED', 'CANCELED'):
            cur.execute(
                "UPDATE orders SET status=%s, hold_from_status=NULL, completed_at=NOW(3), "
                "received_by=IF(%s='COMPLETED', COALESCE(received_by, 'AUTO'), received_by) WHERE order_id=%s",
                (status, status, order['order_id']),
            )


def web_orders(cur, condition, args=(), *, overview=None):
    origin = 'o.data_source' if FINAL else 'NULL'
    subtotal = 'i.subtotal' if FINAL else 'NULL'
    # Conditions are fixed SQL fragments from the two read routes.
    cur.execute(
        'SELECT o.order_id, o.visit_id, o.table_id, o.status, o.created_at, '
        f'{origin} AS data_source, i.order_item_id, i.menu_id, i.{QTY_COLUMN} AS qty, i.ready_at, m.name, {subtotal} AS subtotal '
        'FROM orders o LEFT JOIN order_item i USING (order_id) '
        'LEFT JOIN menu m USING (menu_id) WHERE ' + condition +
        ' ORDER BY o.created_at, o.order_id, i.order_item_id', args,
    )
    orders = {}
    for row in cur.fetchall():
        order_id = str(row['order_id'])
        order = orders.setdefault(order_id, {
            **({'data_source': row['data_source']} if FINAL else {}),
            'order_id': order_id, 'visit_id': str(row['visit_id']),
            'table_id': row['table_id'], 'status': row['status'],
            'created_at': web_time(row['created_at']), 'eta_at': None,
            'delivery_step': None, 'items': [],
        })
        if row['order_item_id'] is not None:
            if FINAL:
                order['amount'] = order.get('amount', 0) + int(row['subtotal'])
            order['items'].append({
                'order_item_id': str(row['order_item_id']), 'menu_id': row['menu_id'],
                'name': row['name'], 'qty': row['qty'], 'ready_at': web_time(row['ready_at']),
            })
    result = list(orders.values())
    sync_ros_order_status(cur, result, overview=overview)
    return result


@app.get('/api/tables')
def web_tables():
    # [수정 2026-12-10] 작업 지시 44: 관제 연동이면 테이블 상태를 먼저 맞춤
    if os.environ.get('FRYBOT_ROS_WEB_URL'):
        with db() as c, c.cursor() as cur:
            sync_ros_visits(cur)
    return [web_table(row) for row in tables()]


# [수정 2026-12-11] 작업 지시 46(T-106): 메뉴 이름 → 사진 경로. 사진은
# frontend/public/menu/ 에 있음. DB 에 컬럼을 더하지 않고 이름으로 고름
MENU_IMAGES = {
    '치킨': '/menu/chicken.webp',
    '볶음밥': '/menu/fried-rice.webp',
}


@app.get('/api/menu')
def web_menu(table_id: int | None = None):
    # The DB shares one menu across all dining tables.
    with db() as c, c.cursor() as cur:
        price = 'price' if GUIDE else 'NULL'
        cur.execute(f'SELECT menu_id, name, is_available, {price} AS price FROM menu ORDER BY menu_id')
        # [수정 2026-12-11] 작업 지시 46(T-106): image_url(모르는 이름은 None)
        return [
            {**row, 'is_available': bool(row['is_available']),
             'image_url': MENU_IMAGES.get(row['name'])}
            for row in cur.fetchall()
        ]


@app.get('/api/visits/{visit_id}/status')
def web_visit_status(visit_id: int, order_id: str | None = None):
    with db() as c, c.cursor() as cur:
        # [수정 2026-12-10] 작업 지시 44: 관제 방문 상태·안내 단계 동기화
        guides = sync_ros_visits(cur)
        cur.execute(
            'SELECT visit_id, status, party_size, table_id, queue_no' +
            (', data_source' if FINAL else '') + ' FROM visit WHERE visit_id=%s',
            (visit_id,),
        )
        visit = cur.fetchone()
        if visit is None:
            return JSONResponse(status_code=404, content={'error': {'code': 'NOT_FOUND'}})
        orders = web_orders(cur, 'o.visit_id=%s', (visit_id,))
        can_end = visit['status'] == 'IN_USE' and all(
            order['status'] in ('COMPLETED', 'CANCELED') for order in orders
        )
        for item in orders:
            del item['visit_id']
        if order_id is not None:
            orders = [item for item in orders if item['order_id'] == order_id]
        return {
            # [수정 2026-12-10] 작업 지시 44: 관제 연결 방문은 관제 안내 단계
            **visit, 'visit_id': str(visit_id),
            'guide': (guides[visit_id] if guides and visit_id in guides
                      else web_visit_guide(visit)),
            'can_end': can_end,
            'orders': orders, 'version': time.time_ns() // 1000,
        }


@app.get('/api/admin/overview')
def web_admin_overview():
    with db() as c, c.cursor() as cur:
        # [수정 2026-12-10] 작업 지시 44: 관제 연동이면 먼저 동기화
        snapshot = {}
        sync_ros_visits(cur, snapshot)
        cur.execute(
            'SELECT t.*, v.created_at FROM v_table_board t '
            'LEFT JOIN visit v USING (visit_id) ORDER BY t.table_id'
        )
        table_rows = []
        for row in cur.fetchall():
            table = web_table(row)
            table['visit'] = {
                'visit_id': table['visit_id'], 'party_size': row['party_size'],
                'status': row['visit_status'], 'checked_in_at': web_time(row['created_at']),
                'seated_at': None, 'ended_at': None,
            } if table['visit_id'] is not None else None
            table_rows.append(table)
        orders = web_orders(
            cur, "o.status NOT IN ('COMPLETED', 'CANCELED') OR o.order_id IN "
                 "(SELECT order_id FROM (SELECT order_id FROM orders ORDER BY order_id DESC LIMIT 200) recent)",
            overview=snapshot,
        )
        return {
            **({'data_source': DATA_SOURCE} if FINAL else {}),
            'server_time': datetime.now(UTC).isoformat(),
            'tables': table_rows, 'orders': orders,
            **dashboard.overview(snapshot, table_rows, orders, ros_api, cur),
            'version': time.time_ns() // 1000,
        }


@app.get('/api/admin/events')
def admin_events(start: datetime = Query(alias='from'), to: datetime = Query()):
    rows = ros_api(f'/api/events?since={start.timestamp()}&until={to.timestamp()}&limit=2000')
    return dashboard.events(rows.get('events', []))


@app.get('/api/admin/replay')
def admin_replay(start: datetime = Query(alias='from'), to: datetime = Query()):
    return dashboard.playback(start.timestamp(), to.timestamp())


@app.on_event('startup')
def start_recorder():
    health()
    if not os.environ.get('FRYBOT_ROS_WEB_URL'):
        return
    def sample():
        while True:
            try:
                state = ros_api('/api/state')
                dashboard.record(state)
                if FINAL:
                    with db() as c, c.cursor() as cur:
                        provenance.save_latest(cur, state, DATA_SOURCE)
            except pymysql.MySQLError:
                logging.exception('robot_latest write failed')
                time.sleep(5)
            except (WebError, ValueError, KeyError, TypeError):
                pass
            time.sleep(1)
    threading.Thread(target=sample,daemon=True).start()


class WebError(Exception):
    # [수정 2026-12-10] 작업 지시 44: 관제 거절 사유(message)를 함께 돌려줌
    def __init__(self, status, code, message=None):
        self.status = status
        self.code = code
        self.message = message


@app.exception_handler(WebError)
def web_error_response(request, error):
    body = {'code': error.code}
    if error.message:
        body['message'] = error.message
    return JSONResponse(status_code=error.status, content={'error': body})


class WebRequest(BaseModel):
    request_key: str = Field(min_length=1, max_length=128)


class VisitRequest(WebRequest):
    request_key: str = Field(min_length=1, max_length=100 if FINAL else 128)
    party_size: int = Field(ge=1, le=4)


class OrderLine(BaseModel):
    menu_id: int = Field(gt=0, le=2147483647)
    qty: int = Field(gt=0, le=2147483647)


class OrderRequest(WebRequest):
    request_key: str = Field(min_length=1, max_length=100 if FINAL else 128)
    visit_id: str = Field(pattern=r'^[1-9][0-9]{0,18}$')
    table_id: int = Field(gt=0, le=2147483647)
    items: list[OrderLine] = Field(min_length=1)


class AdminOperationRequest(WebRequest):
    kind: Literal['GO_HOME', 'PAUSE', 'RESUME', 'REASSIGN', 'E_STOP', 'SET_TABLE_STATUS',
                  'INCIDENT_RETRY', 'INCIDENT_STOP', 'ACK_ALARM']
    target_id: str = Field(min_length=1, max_length=128)
    params: dict = Field(default_factory=dict)


def web_request(cur, operation, request, extra=None):
    payload = request.model_dump(exclude={'request_key'})
    if extra is not None:
        payload.update(extra)
    digest = hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).digest()
    cur.execute(
        'INSERT INTO web_request (operation, request_key, request_hash) VALUES (%s,%s,%s) '
        'ON DUPLICATE KEY UPDATE request_key=request_key',
        (operation, request.request_key, digest),
    )
    cur.execute(
        'SELECT request_hash, response FROM web_request WHERE operation=%s AND request_key=%s' +
        (' AND data_source=@frybot_source' if FINAL else '') + ' FOR UPDATE',
        (operation, request.request_key),
    )
    record = cur.fetchone()
    if not record or record['request_hash'] != digest:
        raise WebError(409, 'REQUEST_KEY_CONFLICT')
    return json.loads(record['response']) if record['response'] is not None else None


def web_save_request(cur, operation, request, response, result=None):
    cur.execute(
        'UPDATE web_request SET response=%s, operation_id=%s, operation_result=%s '
        'WHERE operation=%s AND request_key=%s',
        (json.dumps(response), response.get('operation_id'), json.dumps(result) if result else None,
         operation, request.request_key),
    )
    return response


def web_simulation():
    return (os.environ.get('FRYBOT_WEB_SIMULATION') == '1'
            and os.environ.get('DB_NAME') == 'frybot_ui_test')


def insert_visit(cur, request, table_id, status):
    if FINAL:
        cur.execute('INSERT INTO visit (party_size,table_id,status,request_key) VALUES (%s,%s,%s,%s)',
                    (request.party_size,table_id,status,request.request_key))
    else:
        cur.execute('INSERT INTO visit (party_size,table_id,status) VALUES (%s,%s,%s)',
                    (request.party_size,table_id,status))


@app.post('/api/visits', status_code=201)
def web_create_visit(request: VisitRequest):
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'visit', request)
        if cached is not None:
            return cached
        # [수정 2026-12-10] 작업 지시 44: 관제 연동이면 관제 접수(CheckIn)가
        # 테이블을 정하고 GUIDE 임무를 냄. 웹 방문은 그 테이블로 만들고
        # 관제 방문 번호·세션을 이 요청 기록에 남겨 주문·종료에 씀
        if os.environ.get('FRYBOT_ROS_WEB_URL'):
            return web_create_ros_visit(cur, request)
        cur.execute(
            "SELECT table_id FROM dining_table WHERE status='AVAILABLE' AND seats >= %s "
            'ORDER BY seats, table_id LIMIT 1 FOR UPDATE', (request.party_size,),
        )
        table = cur.fetchone()
        table_id = table['table_id'] if table else None
        queue_no = None
        status = 'ASSIGNED' if table else 'WAITING'
        seated_status = 'IN_USE' if table and web_simulation() else status
        insert_visit(cur, request, table_id, seated_status)
        visit_id = cur.lastrowid
        if table is not None:
            cur.execute('UPDATE dining_table SET status=%s WHERE table_id=%s', (TABLE_STATES.get(seated_status, seated_status), table_id))
        else:
            queue_no = visit_id
            cur.execute('UPDATE visit SET queue_no=%s WHERE visit_id=%s', (queue_no, visit_id))
        return web_save_request(cur, 'visit', request, {
            'visit_id': str(visit_id), 'status': status, 'table_id': table_id, 'queue_no': queue_no,
        })


# [수정 2026-12-11] 작업 지시 45 B-17(T-105): 웹 자체 주문 거절의 이유 문구
def order_refusal(visit, table_id):
    """주문을 받을 수 없는 방문의 이유 문구.

    Args:
        visit: visit 행(table_id, status) 또는 None.
        table_id: 주문 요청의 테이블 번호.

    Returns:
        손님 화면에 보일 문구.
    """
    if visit is None:
        return '방문 정보를 찾지 못했습니다. 직원을 불러 주세요.'
    if visit['table_id'] != table_id:
        return '이 테이블의 방문이 아닙니다. 직원을 불러 주세요.'
    if visit['status'] in ('CHECK_IN', 'WAITING', 'ASSIGNED'):
        return '자리에 앉으신 것이 확인된 뒤 주문할 수 있습니다.'
    return '이용이 끝난 방문입니다.'


# [수정 2026-12-10] 작업 지시 44: 관제 접수로 웹 방문 만들기
def web_create_ros_visit(cur, request):
    """관제 접수(CheckIn)로 테이블을 받고 웹 방문을 만든다.

    Args:
        cur: DB 커서.
        request: 방문 접수 요청.

    Returns:
        화면에 돌려줄 접수 결과(ASSIGNED).

    Raises:
        WebError: 관제 거절(409, 사유 포함), 관제 응답 이상·웹 DB 에
            그 테이블이 없음(503).
    """
    if FINAL:
        cur.execute("SELECT visit_id FROM visit WHERE active_table_id IS NOT NULL AND data_source<>@frybot_source LIMIT 1")
        if cur.fetchone():
            raise WebError(409, 'VISIT_NOT_ALLOWED', '다른 출처의 방문이 진행 중입니다')
    session = ros_api('/api/order-state?order_id=0').get('session')
    result = ros_api('/api/visits', {'party_size': request.party_size})
    if not result.get('ok'):
        raise WebError(409, 'VISIT_NOT_ALLOWED', result.get('message'))
    table_id = result.get('table_id')
    ros_visit_id = result.get('visit_id')
    if (not isinstance(session, str) or not session
            or type(table_id) is not int or type(ros_visit_id) is not int
            or table_id <= 0 or ros_visit_id <= 0):
        raise WebError(503, 'RESULT_UNCONFIRMED')
    cur.execute('SELECT table_id FROM dining_table WHERE table_id=%s '
                'FOR UPDATE', (table_id,))
    if cur.fetchone() is None:
        raise WebError(503, 'RESULT_UNCONFIRMED',
                       f'웹 DB 에 테이블 {table_id} 이 없습니다')
    # 관제가 이 테이블을 새로 배정했으므로 웹에 남은 옛 방문은 끝난 것으로 봄
    cur.execute("UPDATE visit SET status='END_OF_USE', ended_at=NOW(3) "
                'WHERE active_table_id=%s' + (' AND data_source=@frybot_source' if FINAL else ''), (table_id,))
    insert_visit(cur, request, table_id, 'ASSIGNED')
    visit_id = cur.lastrowid
    cur.execute('UPDATE dining_table SET status=%s WHERE table_id=%s',
                (TABLE_STATES.get('ASSIGNED', 'ASSIGNED'), table_id))
    return web_save_request(cur, 'visit', request, {
        'visit_id': str(visit_id), 'status': 'ASSIGNED',
        'table_id': table_id, 'queue_no': None,
    }, {'ros_visit_id': ros_visit_id, 'session': session,
        'table_id': table_id})


@app.post('/api/orders')
def web_create_order(request: OrderRequest):
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'order', request)
        if cached is not None:
            return cached
        # [수정 2026-12-10] 작업 지시 44: 착석 확인(관제 IN_USE)을 먼저 반영
        sync_ros_visits(cur)
        cur.execute('SELECT table_id, status FROM visit WHERE visit_id=%s' +
                    (' AND data_source=@frybot_source' if FINAL else '') + ' FOR UPDATE', (int(request.visit_id),))
        visit = cur.fetchone()
        if visit is None or visit['status'] != 'IN_USE' or visit['table_id'] != request.table_id:
            # [수정 2026-12-11] 작업 지시 45 B-17(T-105): 거절 이유를 화면에
            raise WebError(409, 'VISIT_NOT_ALLOWED',
                           order_refusal(visit, request.table_id))
        menu_ids = [item.menu_id for item in request.items]
        if len(set(menu_ids)) != len(menu_ids):
            raise WebError(400, 'INVALID_INPUT')
        markers = ','.join('%s' for _ in menu_ids)
        price = 'price' if GUIDE else 'NULL'
        cur.execute(f'SELECT menu_id, name, {price} AS price FROM menu WHERE is_available=TRUE AND menu_id IN ({markers}) FOR SHARE', menu_ids)
        menu_rows = cur.fetchall()
        if len(menu_rows) != len(menu_ids):
            raise WebError(409, 'MENU_UNAVAILABLE')
        if GUIDE:
            prices = {row['menu_id']: row['price'] for row in menu_rows}
            if any(item.qty > 1000 or prices[item.menu_id] * item.qty >= 10**10 for item in request.items):
                raise WebError(400, 'INVALID_INPUT')
        link = None
        if os.environ.get('FRYBOT_ROS_WEB_URL'):
            # [수정 2026-12-10] 작업 지시 44: 관제 접수 방문은 자동 연결,
            # 없으면 예전처럼 FRYBOT_ROS_VISIT_BINDINGS
            visit_link = ros_visit_link(cur, request.visit_id)
            binding = ({'visit_id': visit_link['ros_visit_id'],
                        'session': visit_link['session']}
                       if visit_link else ros_order_binding(request.visit_id))
            codes = {'치킨': 'FRIED', '볶음밥': 'FRIED_RICE'}
            menu_codes = {row['menu_id']: codes.get(row['name']) for row in menu_rows}
            if any(code is None for code in menu_codes.values()):
                raise WebError(409, 'MENU_UNAVAILABLE')
            result = ros_api('/api/orders', {
                'table_id': request.table_id, 'visit_id': binding['visit_id'],
                'session': binding['session'], 'request_key': request.request_key,
                'items': [{'menu': menu_codes[i.menu_id], 'qty': i.qty} for i in request.items],
            })
            if not result.get('ok'):
                # [수정 2026-12-10] 작업 지시 44: 관제 거절 사유 전달
                raise WebError(409, 'VISIT_NOT_ALLOWED', result.get('message'))
            if not isinstance(result.get('order_id'), int) or result['order_id'] <= 0:
                raise WebError(503, 'RESULT_UNCONFIRMED')
            link = {**binding, 'ros_order_id': result['order_id']}
        cur.execute('INSERT INTO orders (visit_id, table_id) VALUES (%s,%s)', (int(request.visit_id), request.table_id))
        order_id = cur.lastrowid
        if GUIDE:
            for item in request.items:
                guide_item(cur, order_id, item.menu_id, prices[item.menu_id], item.qty)
        else:
            cur.executemany('INSERT INTO order_item (order_id, menu_id, qty) VALUES (%s,%s,%s)',
                            [(order_id, item.menu_id, item.qty) for item in request.items])
        if FINAL:
            cur.execute("INSERT INTO order_request (visit_id,order_id,request_key,input_hash,status,response_result,requested_at) "
                        "SELECT %s,%s,request_key,LOWER(HEX(request_hash)),'ORDERED',%s,NOW() FROM web_request "
                        "WHERE operation='order' AND request_key=%s",
                        (request.visit_id,order_id,json.dumps(dict(order_id=str(order_id),status='ORDERED')),request.request_key))
        if link is not None:
            link['web_order_id'] = str(order_id)
        return web_save_request(
            cur, 'order', request, {'order_id': str(order_id), 'status': 'ORDERED'}, link,
        )


@app.post('/api/visits/{visit_id}/end')
def web_end_visit(visit_id: int, request: WebRequest):
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'end', request, {'visit_id': visit_id})
        if cached is not None:
            return cached
        # [수정 2026-12-10] 작업 지시 44: 관제 상태를 먼저 반영
        sync_ros_visits(cur)
        cur.execute('SELECT table_id, status FROM visit WHERE visit_id=%s' +
                    (' AND data_source=@frybot_source' if FINAL else '') + ' FOR UPDATE', (visit_id,))
        visit = cur.fetchone()
        if visit is None:
            raise WebError(404, 'NOT_FOUND')
        if visit['status'] != 'IN_USE':
            raise WebError(409, 'VISIT_NOT_ALLOWED')
        cur.execute("SELECT status FROM orders WHERE visit_id=%s AND status<>'CANCELED' FOR UPDATE", (visit_id,))
        orders = cur.fetchall()
        if os.environ.get('FRYBOT_ROS_WEB_URL'):
            orders = [o for o in web_orders(cur, 'o.visit_id=%s', (visit_id,)) if o['status'] != 'CANCELED']
        if any(order['status'] != 'COMPLETED' for order in orders):
            raise WebError(409, 'VISIT_NOT_ALLOWED')
        # [수정 2026-12-10] 작업 지시 44: 관제 접수 방문이면 관제 이용
        # 종료(EndUse, source TABLET)로 회수를 요청하고, 거절이면 사유 전달
        if (os.environ.get('FRYBOT_ROS_WEB_URL')
                and ros_visit_link(cur, visit_id)):
            result = ros_api('/api/end_use', {
                'table_id': visit['table_id'], 'source': 'TABLET'})
            if not result.get('ok'):
                raise WebError(409, 'VISIT_NOT_ALLOWED', result.get('message'))
        cur.execute("UPDATE visit SET status='END_OF_USE', ended_at=NOW(3) WHERE visit_id=%s", (visit_id,))
        cur.execute("UPDATE dining_table SET status='CLEANING' WHERE table_id=%s", (visit['table_id'],))
        return web_save_request(cur, 'end', request, {'result': 'ACCEPTED', 'collect_required': bool(orders)})


def simulate_admin_operation(cur, request):
    if request.kind != 'SET_TABLE_STATUS':
        return 'FAILED', '이 시뮬레이션에서 지원하지 않는 조작입니다'
    status = request.params.get('status')
    if status not in ('AVAILABLE', 'CLEANING') or not request.target_id.isascii() or not request.target_id.isdecimal() or len(request.target_id) > 10:
        return 'FAILED', '테이블 또는 상태가 올바르지 않습니다'
    cur.execute('SELECT table_id FROM dining_table WHERE table_id=%s FOR UPDATE', (int(request.target_id),))
    if cur.fetchone() is None:
        return 'FAILED', '테이블을 찾을 수 없습니다'
    cur.execute('SELECT visit_id FROM visit WHERE active_table_id=%s', (int(request.target_id),))
    if cur.fetchone() is not None:
        return 'FAILED', '이용 중인 테이블은 변경할 수 없습니다'
    cur.execute('UPDATE dining_table SET status=%s WHERE table_id=%s', (status, int(request.target_id)))
    return 'SUCCEEDED', None


def admin_command(cur, request):
    kind, target = request.kind, request.target_id
    if kind == 'ACK_ALARM':
        cur.execute("INSERT INTO web_request(operation,request_key,request_hash,operation_result) "
                    "VALUES ('ack',%s,%s,%s)",(request.request_key,hashlib.sha256(target.encode()).digest(),
                                             json.dumps(dict(alarm_id=target))))
        return 'SUCCEEDED', '확인'
    state = ros_api('/api/state')
    fms = state.get('fms') or {}
    now = fms.get('now') if isinstance(fms, dict) else None
    if (not state.get('world') or type(now) not in (int, float)
            or not math.isfinite(now) or abs(time.time() - now) > 5):
        return 'FAILED', '시뮬레이션 연결을 확인하세요'
    cmd = {'GO_HOME':'GO_HOME','E_STOP':'ESTOP','RESUME':'RESUME','PAUSE':'PAUSE','REASSIGN':'REASSIGN'}.get(kind)
    arg = 'admin'
    if kind == 'SET_TABLE_STATUS':
        tables = (state.get('rest') or {}).get('tables') or []
        current = next((t for t in tables if str(t.get('id')) == target and t.get('state')), None)
        if current is None: return 'FAILED','테이블을 찾지 못했습니다'
        cmd = 'SET_TABLE'
        if request.params.get('status')=='AVAILABLE':
            arg='AVAILABLE'
        elif current['state'] == 'AVAILABLE':
            arg='CLOSED'
        elif current['state'] in ('IN_USE','VACANT_CHECK'):
            cmd='END_USE'
        else:
            return 'FAILED','현재 상태에서는 변경할 수 없습니다'
    if kind == 'REASSIGN':
        target = next((t.get('id') for t in fms.get('tasks') or [] if t.get('robot') == target and t.get('state') == 'SUSPENDED'), '')
    if not target or not cmd:
        return 'FAILED','ROS 상세 관제에서 임무 상태를 확인하세요'
    result = ros_api('/api/admin/operations',dict(command=cmd,target=target,arg=arg))
    return ('SUCCEEDED' if result.get('ok') else 'FAILED'),result.get('message','')


@app.post('/api/admin/operations')
def web_request_admin_operation(request: AdminOperationRequest):
    if not web_simulation() and not SIM_ADMIN:
        raise WebError(503, 'RESULT_UNCONFIRMED')
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'admin', request)
        if cached is not None:
            return cached
        operation_id = str(uuid4())
        if SIM_ADMIN:
            status, message = admin_command(cur, request)
        else:
            status, message = simulate_admin_operation(cur, request)
        return web_save_request(cur, 'admin', request,
                                {'operation_id': operation_id, 'result': 'ACCEPTED', 'reason': None},
                                {'operation_id': operation_id, 'status': status, 'message': message})


@app.get('/api/admin/operations/{operation_id}')
def web_admin_operation_result(operation_id: str):
    if not web_simulation() and not SIM_ADMIN:
        raise WebError(503, 'RESULT_UNCONFIRMED')
    with db() as c, c.cursor() as cur:
        cur.execute('SELECT operation_result FROM web_request WHERE operation_id=%s' +
                    (' AND data_source=@frybot_source' if FINAL else ''), (operation_id,))
        record = cur.fetchone()
        if record is None:
            return {'operation_id': operation_id, 'status': 'UNKNOWN', 'message': None}
        return json.loads(record['operation_result'])


def web_visit_guide(visit):
    if web_simulation() and visit['status'] == 'IN_USE':
        return {'state': 'ARRIVED', 'robot_id': None, 'queue_position': None,
                'eta_sec': None, 'progress': 1}
    return None


def log(cur, entity, entity_id, to_state, message, detail):
    cur.execute('INSERT INTO event_log (entity, entity_id, to_state, actor, message, detail) '
                'VALUES (%s,%s,%s,%s,%s,%s)',
                (entity, str(entity_id), to_state, 'TABLE_UI', message[:500], json.dumps(detail, ensure_ascii=False)))


@app.post('/voice/command')
def voice_command(cmd: VoiceCommand):
    """Voice result from ROS. 'order' creates an order; other intents are logged for the workflow."""
    with db() as c, c.cursor() as cur:
        if cmd.intent != 'order':
            log(cur, 'TABLE', cmd.table_id, None, f'voice:{cmd.intent} "{cmd.text}"', cmd.model_dump())
            return {'accepted': True, 'intent': cmd.intent, 'order_id': None}

        names = [MENU_KEY_TO_NAME[k] for k in cmd.menu if k in MENU_KEY_TO_NAME]
        if not names:
            raise HTTPException(422, f'menu not on sale: {cmd.menu}')
        # SR-004: order belongs to the group currently seated at that table
        cur.execute("SELECT visit_id FROM visit WHERE active_table_id=%s AND status='IN_USE'" +
                    (' AND data_source=@frybot_source' if FINAL else ''), (cmd.table_id,))
        visit = cur.fetchone()
        if not visit:
            raise HTTPException(409, f'no seated customer (IN_USE visit) at table {cmd.table_id}')
        cur.execute('INSERT INTO orders (visit_id, table_id) VALUES (%s,%s)', (visit['visit_id'], cmd.table_id))
        order_id = cur.lastrowid
        for name in names:
            if GUIDE:
                cur.execute('SELECT menu_id,price FROM menu WHERE name=%s AND is_available FOR SHARE', (name,))
                menus = cur.fetchall()
                if len(menus) != 1:
                    raise HTTPException(409, 'menu unavailable or ambiguous')
                guide_item(cur, order_id, menus[0]['menu_id'], menus[0]['price'],
                           1 if cmd.qty is None else cmd.qty)
                continue
            cur.execute('INSERT INTO order_item (order_id, menu_id, qty) SELECT %s, menu_id, %s FROM menu WHERE name=%s',
                        (order_id, cmd.qty or 1, name))
        log(cur, 'ORDER', order_id, 'ORDERED', f'voice order "{cmd.text}"', cmd.model_dump())
        return {'accepted': True, 'intent': 'order', 'order_id': order_id, 'items': names, 'qty': cmd.qty or 1}
