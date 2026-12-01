# FryBot API: the only door between ROS (laptop) and MySQL. ROS never touches the DB directly.
import json
import os
import time
from contextlib import contextmanager
from datetime import UTC, datetime
from zoneinfo import ZoneInfo

import pymysql
from fastapi import FastAPI, HTTPException
from fastapi.responses import JSONResponse
from pydantic import BaseModel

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
    return list(orders.values())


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
            **visit, 'visit_id': str(visit_id), 'guide': None, 'can_end': can_end,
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
