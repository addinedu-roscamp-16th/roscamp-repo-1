from localdb import *
p=base/'api/main.py'
s=Path('migration/main.py').read_text()
def sub(a,b):
 global s
 assert a in s,a
 s=s.replace(a,b)
sub("from fastapi import FastAPI, HTTPException","from fastapi import FastAPI, HTTPException, Query\nimport dashboard\nimport threading")
sub("GUIDE = os.getenv('FRYBOT_SCHEMA') == 'guide'", """FINAL = os.getenv('FRYBOT_SCHEMA') == 'final'
GUIDE = FINAL or os.getenv('FRYBOT_SCHEMA') == 'guide'
SIM_ADMIN = os.getenv('FRYBOT_SIM_ADMIN') == '1'""")
sub("if GUIDE else {}","if GUIDE and not FINAL else {}")
sub("def sync_ros_visits(cur):","def sync_ros_visits(cur, snapshot=None):")
sub("rest = ros_api('/api/state').get('rest') or {}","state = ros_api('/api/state')\n        rest = state.get('rest') or {}")
sub("    ros_tables = ", """    if snapshot is not None:
        snapshot.update(state, session=session)
    ros_tables = """)
sub('ros_connected = sync_ros_visits(cur) is not None',"snapshot = {}\n        sync_ros_visits(cur, snapshot)")
sub("""cur, "o.status NOT IN ('COMPLETED', 'CANCELED') OR "
                 "COALESCE(o.completed_at, o.created_at) >= NOW() - INTERVAL 30 MINUTE",""", """cur, "o.status NOT IN ('COMPLETED', 'CANCELED') OR o.order_id IN "
                 "(SELECT order_id FROM (SELECT order_id FROM orders ORDER BY order_id DESC LIMIT 200) recent)",""")
i=s.index('            # [수정',s.index("'server_time': datetime.now",s.index('def web_admin_overview')))
j=s.index('class WebError',i)
s=s[:i]+'''            'tables': table_rows, 'orders': orders,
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
    if not os.environ.get('FRYBOT_ROS_WEB_URL'):
        return
    def sample():
        while True:
            try:
                dashboard.record(ros_api('/api/state'))
            except (WebError, ValueError, KeyError, TypeError):
                pass
            time.sleep(1)
    threading.Thread(target=sample,daemon=True).start()


'''+s[j:]
sub("class VisitRequest(WebRequest):","class VisitRequest(WebRequest):\n    request_key: str = Field(min_length=1, max_length=100 if FINAL else 128)")
sub("class OrderRequest(WebRequest):","class OrderRequest(WebRequest):\n    request_key: str = Field(min_length=1, max_length=100 if FINAL else 128)")
sub("""        cur.execute('INSERT INTO visit (party_size, table_id, status) VALUES (%s,%s,%s)',
                    (request.party_size, table_id, seated_status))""","""        insert_visit(cur, request, table_id, seated_status)""")
sub("""    cur.execute('INSERT INTO visit (party_size, table_id, status) '
                "VALUES (%s,%s,'ASSIGNED')", (request.party_size, table_id))""","""    insert_visit(cur, request, table_id, 'ASSIGNED')""")
sub("@app.post('/api/visits',",'''def insert_visit(cur, request, table_id, status):
    if FINAL:
        cur.execute('INSERT INTO visit (party_size,table_id,status,request_key) VALUES (%s,%s,%s,%s)',
                    (request.party_size,table_id,status,request.request_key))
    else:
        cur.execute('INSERT INTO visit (party_size,table_id,status) VALUES (%s,%s,%s)',
                    (request.party_size,table_id,status))


@app.post('/api/visits',''')
sub("        if link is not None:\n            link['web_order_id']",'''        if FINAL:
            cur.execute("INSERT INTO order_request (visit_id,order_id,request_key,input_hash,status,response_result,requested_at) "
                        "SELECT %s,%s,request_key,LOWER(HEX(request_hash)),'ORDERED',%s,NOW() FROM web_request "
                        "WHERE operation='order' AND request_key=%s",
                        (request.visit_id,order_id,json.dumps(dict(order_id=str(order_id),status='ORDERED')),request.request_key))
        if link is not None:
            link['web_order_id']''')
sub("        order['status'] = status\n",'''        if FINAL and status != order['status']:
            cur.execute("UPDATE food_unit f JOIN order_item i USING(order_item_id) SET f.status=%s WHERE i.order_id=%s",
                        ('DELIVERED' if status=='COMPLETED' else status, order['order_id']))
            if status in ('READY','SERVING','ARRIVED','COMPLETED'):
                cur.execute("UPDATE order_item SET ready_at=COALESCE(ready_at,NOW(3)) WHERE order_id=%s",(order['order_id'],))
            if status not in ('COMPLETED','CANCELED','ON_HOLD'):
                cur.execute("UPDATE orders SET status=%s WHERE order_id=%s AND status NOT IN ('COMPLETED','CANCELED')",
                            (status,order['order_id']))
        order['status'] = status
''')
sub("if not web_simulation():\n        raise WebError(503, 'RESULT_UNCONFIRMED')","if not web_simulation() and not SIM_ADMIN:\n        raise WebError(503, 'RESULT_UNCONFIRMED')")
sub('        status, message = simulate_admin_operation(cur, request)', '''        if SIM_ADMIN:
            status, message = admin_command(cur, request)
        else:
            status, message = simulate_admin_operation(cur, request)''')
sub("@app.post('/api/admin/operations')",'''def admin_command(cur, request):
    kind, target = request.kind, request.target_id
    if kind == 'ACK_ALARM':
        cur.execute("INSERT INTO web_request(operation,request_key,request_hash,operation_result) "
                    "VALUES ('ack',%s,%s,%s)",(request.request_key,hashlib.sha256(target.encode()).digest(),
                                             json.dumps(dict(alarm_id=target))))
        return 'SUCCEEDED', '확인'
    state = ros_api('/api/state')
    if not state.get('world') or abs(time.time()-state['fms']['now'])>5:
        return 'FAILED', '시뮬레이션 연결을 확인하세요'
    cmd = {'E_STOP':'ESTOP','RESUME':'RESUME','PAUSE':'PAUSE','REASSIGN':'REASSIGN'}.get(kind)
    arg = 'admin'
    if kind == 'SET_TABLE_STATUS':
        current = next((t for t in state['rest']['tables'] if str(t['id'])==target),None)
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
        target = next((t['id'] for t in state['fms']['tasks'] if t['robot']==target and t['state']=='SUSPENDED'),'')
    if not target or not cmd:
        return 'FAILED','ROS 상세 관제에서 임무 상태를 확인하세요'
    result = ros_api('/api/admin/operations',dict(command=cmd,target=target,arg=arg))
    return ('SUCCEEDED' if result.get('ok') else 'FAILED'),result.get('message','')


@app.post('/api/admin/operations')''')
p.write_text(s)
