# FryBot API: the only door between ROS (laptop) and MySQL. ROS never touches the DB directly.
import hashlib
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
from fastapi import FastAPI, HTTPException
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

app = FastAPI(title='FryBot API')
# intent_matcher menu key -> menu.name in DB (SR-009 seed: 치킨, 볶음밥)
MENU_KEY_TO_NAME = {'chicken': '치킨', 'fried_rice': '볶음밥'}


@contextmanager
def db():
    conn = pymysql.connect(host=os.environ.get('DB_HOST', 'db'), user=os.environ['DB_USER'],
                           password=os.environ['DB_PASSWORD'], database=os.environ.get('DB_NAME', 'frybot'),
                           charset='utf8mb4', cursorclass=pymysql.cursors.DictCursor, autocommit=False)
    try:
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
        return {'ok': True, 'schema_version': cur.fetchone()['v']}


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
        cur.execute('SELECT m.name, oi.qty FROM order_item oi JOIN menu m USING (menu_id) WHERE order_id=%s',
                    (order_id,))
        row['items'] = cur.fetchall()
        return row



def web_table(row):
    return {
        'table_id': row['table_id'], 'code': row['table_code'],
        'seats': row['seats'], 'status': row['table_status'],
        'visit_id': str(row['visit_id']) if row['visit_id'] is not None else None,
    }


def web_time(value):
    if value is None:
        return None
    zone = ZoneInfo(os.environ.get('DB_TIME_ZONE', 'Asia/Seoul'))
    return value.replace(tzinfo=zone).isoformat()


def ros_api(path, body=None):
    base = os.environ['FRYBOT_ROS_WEB_URL'].rstrip('/')
    request = Request(
        base + path, data=json.dumps(body).encode() if body is not None else None,
        headers={'Content-Type': 'application/json'},
    )
    try:
        with urlopen(request, timeout=6) as reply:
            return json.load(reply)
    except (OSError, ValueError) as exc:
        raise WebError(503, 'RESULT_UNCONFIRMED') from exc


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


def sync_ros_order_status(cur, orders):
    if not orders or not os.environ.get('FRYBOT_ROS_WEB_URL'):
        return
    ids = [order['order_id'] for order in orders]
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
        snapshot = ros_api(f"/api/order-state?order_id={link['ros_order_id']}")
        if (snapshot.get('session'), snapshot.get('visit_id')) != (link['session'], link['visit_id']):
            raise WebError(503, 'RESULT_UNCONFIRMED')
        status = snapshot.get('status')
        allowed = ('ORDERED', 'COOKING', 'READY', 'SERVING', 'ARRIVED', 'COMPLETED', 'ON_HOLD', 'CANCELED')
        if status not in allowed:
            raise WebError(503, 'RESULT_UNCONFIRMED')
        if status == 'ARRIVED':
            order['delivery_step'] = snapshot.get('delivery_step')
        order['status'] = status
        if status in ('COMPLETED', 'CANCELED'):
            cur.execute(
                "UPDATE orders SET status=%s, hold_from_status=NULL, completed_at=NOW(3), "
                "received_by=IF(%s='COMPLETED', COALESCE(received_by, 'AUTO'), received_by) WHERE order_id=%s",
                (status, status, order['order_id']),
            )


def web_orders(cur, condition, args=()):
    # Conditions are fixed SQL fragments from the two read routes.
    cur.execute(
        'SELECT o.order_id, o.visit_id, o.table_id, o.status, o.created_at, '
        'i.order_item_id, i.menu_id, i.qty, i.ready_at, m.name '
        'FROM orders o LEFT JOIN order_item i USING (order_id) '
        'LEFT JOIN menu m USING (menu_id) WHERE ' + condition +
        ' ORDER BY o.created_at, o.order_id, i.order_item_id', args,
    )
    orders = {}
    for row in cur.fetchall():
        order_id = str(row['order_id'])
        order = orders.setdefault(order_id, {
            'order_id': order_id, 'visit_id': str(row['visit_id']),
            'table_id': row['table_id'], 'status': row['status'],
            'created_at': web_time(row['created_at']), 'eta_at': None,
            'delivery_step': None, 'items': [],
        })
        if row['order_item_id'] is not None:
            order['items'].append({
                'order_item_id': str(row['order_item_id']), 'menu_id': row['menu_id'],
                'name': row['name'], 'qty': row['qty'], 'ready_at': web_time(row['ready_at']),
            })
    result = list(orders.values())
    sync_ros_order_status(cur, result)
    return result


@app.get('/api/tables')
def web_tables():
    return [web_table(row) for row in tables()]


@app.get('/api/menu')
def web_menu(table_id: int | None = None):
    # The DB shares one menu across all dining tables.
    with db() as c, c.cursor() as cur:
        cur.execute('SELECT menu_id, name, is_available FROM menu ORDER BY menu_id')
        return [
            {**row, 'is_available': bool(row['is_available']), 'price': None}
            for row in cur.fetchall()
        ]


@app.get('/api/visits/{visit_id}/status')
def web_visit_status(visit_id: int, order_id: str | None = None):
    with db() as c, c.cursor() as cur:
        cur.execute(
            'SELECT visit_id, status, party_size, table_id, queue_no FROM visit WHERE visit_id=%s',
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
            **visit, 'visit_id': str(visit_id), 'guide': web_visit_guide(visit), 'can_end': can_end,
            'orders': orders, 'version': time.time_ns() // 1000,
        }


@app.get('/api/admin/overview')
def web_admin_overview():
    with db() as c, c.cursor() as cur:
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
            cur, "o.status NOT IN ('COMPLETED', 'CANCELED') OR "
                 "COALESCE(o.completed_at, o.created_at) >= NOW() - INTERVAL 30 MINUTE",
        )
        return {
            'server_time': datetime.now(UTC).isoformat(), 'ros_connected': False,
            'tables': table_rows, 'orders': orders, 'robots': [], 'tasks': [],
            'alarms': [], 'version': time.time_ns() // 1000,
        }



class WebError(Exception):
    def __init__(self, status, code):
        self.status = status
        self.code = code


@app.exception_handler(WebError)
def web_error_response(request, error):
    return JSONResponse(status_code=error.status, content={'error': {'code': error.code}})


class WebRequest(BaseModel):
    request_key: str = Field(min_length=1, max_length=128)


class VisitRequest(WebRequest):
    party_size: int = Field(ge=1, le=4)


class OrderLine(BaseModel):
    menu_id: int = Field(gt=0, le=2147483647)
    qty: int = Field(gt=0, le=2147483647)


class OrderRequest(WebRequest):
    visit_id: str = Field(pattern=r'^[1-9][0-9]{0,18}$')
    table_id: int = Field(gt=0, le=2147483647)
    items: list[OrderLine] = Field(min_length=1)


class AdminOperationRequest(WebRequest):
    kind: Literal['PAUSE', 'RESUME', 'REASSIGN', 'E_STOP', 'SET_TABLE_STATUS',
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
        'SELECT request_hash, response FROM web_request WHERE operation=%s AND request_key=%s FOR UPDATE',
        (operation, request.request_key),
    )
    record = cur.fetchone()
    if record['request_hash'] != digest:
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


@app.post('/api/visits', status_code=201)
def web_create_visit(request: VisitRequest):
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'visit', request)
        if cached is not None:
            return cached
        cur.execute(
            "SELECT table_id FROM dining_table WHERE status='AVAILABLE' AND seats >= %s "
            'ORDER BY seats, table_id LIMIT 1 FOR UPDATE', (request.party_size,),
        )
        table = cur.fetchone()
        table_id = table['table_id'] if table else None
        queue_no = None
        status = 'ASSIGNED' if table else 'WAITING'
        seated_status = 'IN_USE' if table and web_simulation() else status
        cur.execute('INSERT INTO visit (party_size, table_id, status) VALUES (%s,%s,%s)',
                    (request.party_size, table_id, seated_status))
        visit_id = cur.lastrowid
        if table is not None:
            cur.execute('UPDATE dining_table SET status=%s WHERE table_id=%s', (seated_status, table_id))
        else:
            queue_no = visit_id
            cur.execute('UPDATE visit SET queue_no=%s WHERE visit_id=%s', (queue_no, visit_id))
        return web_save_request(cur, 'visit', request, {
            'visit_id': str(visit_id), 'status': status, 'table_id': table_id, 'queue_no': queue_no,
        })


@app.post('/api/orders')
def web_create_order(request: OrderRequest):
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'order', request)
        if cached is not None:
            return cached
        cur.execute('SELECT table_id, status FROM visit WHERE visit_id=%s FOR UPDATE', (int(request.visit_id),))
        visit = cur.fetchone()
        if visit is None or visit['status'] != 'IN_USE' or visit['table_id'] != request.table_id:
            raise WebError(409, 'VISIT_NOT_ALLOWED')
        menu_ids = [item.menu_id for item in request.items]
        if len(set(menu_ids)) != len(menu_ids):
            raise WebError(400, 'INVALID_INPUT')
        markers = ','.join('%s' for _ in menu_ids)
        cur.execute(f'SELECT menu_id, name FROM menu WHERE is_available=TRUE AND menu_id IN ({markers}) FOR SHARE', menu_ids)
        menu_rows = cur.fetchall()
        if len(menu_rows) != len(menu_ids):
            raise WebError(409, 'MENU_UNAVAILABLE')
        link = None
        if os.environ.get('FRYBOT_ROS_WEB_URL'):
            binding = ros_order_binding(request.visit_id)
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
                raise WebError(409, 'VISIT_NOT_ALLOWED')
            if not isinstance(result.get('order_id'), int) or result['order_id'] <= 0:
                raise WebError(503, 'RESULT_UNCONFIRMED')
            link = {**binding, 'ros_order_id': result['order_id']}
        cur.execute('INSERT INTO orders (visit_id, table_id) VALUES (%s,%s)', (int(request.visit_id), request.table_id))
        order_id = cur.lastrowid
        cur.executemany('INSERT INTO order_item (order_id, menu_id, qty) VALUES (%s,%s,%s)',
                        [(order_id, item.menu_id, item.qty) for item in request.items])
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
        cur.execute('SELECT table_id, status FROM visit WHERE visit_id=%s FOR UPDATE', (visit_id,))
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


@app.post('/api/admin/operations')
def web_request_admin_operation(request: AdminOperationRequest):
    if not web_simulation():
        raise WebError(503, 'RESULT_UNCONFIRMED')
    with db() as c, c.cursor() as cur:
        cached = web_request(cur, 'admin', request)
        if cached is not None:
            return cached
        operation_id = str(uuid4())
        status, message = simulate_admin_operation(cur, request)
        return web_save_request(cur, 'admin', request,
                                {'operation_id': operation_id, 'result': 'ACCEPTED', 'reason': None},
                                {'operation_id': operation_id, 'status': status, 'message': message})


@app.get('/api/admin/operations/{operation_id}')
def web_admin_operation_result(operation_id: str):
    if not web_simulation():
        raise WebError(503, 'RESULT_UNCONFIRMED')
    with db() as c, c.cursor() as cur:
        cur.execute('SELECT operation_result FROM web_request WHERE operation_id=%s', (operation_id,))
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
        cur.execute("SELECT visit_id FROM visit WHERE active_table_id=%s AND status='IN_USE'", (cmd.table_id,))
        visit = cur.fetchone()
        if not visit:
            raise HTTPException(409, f'no seated customer (IN_USE visit) at table {cmd.table_id}')
        cur.execute('INSERT INTO orders (visit_id, table_id) VALUES (%s,%s)', (visit['visit_id'], cmd.table_id))
        order_id = cur.lastrowid
        for name in names:
            cur.execute('INSERT INTO order_item (order_id, menu_id, qty) SELECT %s, menu_id, %s FROM menu WHERE name=%s',
                        (order_id, cmd.qty or 1, name))
        log(cur, 'ORDER', order_id, 'ORDERED', f'voice order "{cmd.text}"', cmd.model_dump())
        return {'accepted': True, 'intent': 'order', 'order_id': order_id, 'items': names, 'qty': cmd.qty or 1}
