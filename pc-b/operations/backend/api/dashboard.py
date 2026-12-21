"""Translate a ROS simulation snapshot into the React admin API."""
import time
from collections import deque
from datetime import datetime, UTC
from threading import Lock

frames = deque(maxlen=3600)
lock = Lock()
last_positions = {}
layout = {}


def stamp(t):
    return datetime.fromtimestamp(t, UTC).isoformat()


def record(state):
    fleet = state.get('fms') or {}
    ts = fleet.get('now', 0)
    if not ts or abs(time.time()-ts) > 5:
        return
    with lock:
        if frames and ts - frames[-1][0] < .85:
            return
        bots = []
        for r in fleet.get('robots', []):
            if not r['online']:
                continue
            bots.append(dict(robot_id=r['id'], x=r['x'], y=r['y'], state=r['state']))
            last_positions[r['id']] = (ts, r['dist'])
        frames.append((ts, dict(t=stamp(ts), robots=bots)))


def playback(start, end):
    with lock:
        return [f for ts, f in frames if start <= ts <= end]


def events(rows):
    result = []
    for i, e in enumerate(rows):
        kind = e['event']
        entity, key = next(((a, e[b]) for a,b in [('TASK','task_id'),('ORDER','order_id'),
            ('VISIT','visit_id'),('ROBOT','robot_id'),('TABLE','zone_id')]
            if e.get(b) not in (None, '', '0')), ('ROBOT','SYSTEM'))
        if 'ERROR' in kind or 'FAIL' in kind:
            entity = 'INCIDENT'
        msg = ' · '.join(str(e[k]) for k in ('event','task_id','robot_id','zone_id','result','reason') if e.get(k))
        result.append(dict(log_id=f"{e['run_id']}-{e['timestamp']}-{i}",entity=entity,entity_id=key,
            from_state=None,to_state=e.get('result') or kind,actor='WORKFLOW',message=msg,
            created_at=stamp(float(e['timestamp'])),detail={'task_type':{'G':'GUIDE','S':'SERVE','C':'COOK'}.get(e['task_id'][:1])} if e.get('task_id') else None))
    return result


def overview(state, tables, orders, ros_api, cur):
    f = state.get('fms') or {}
    rest = state.get('rest') or {}
    ts = f.get('now',0)
    if not ts or abs(time.time()-ts)>5:
        return dict(robots=[],tasks=[],alarms=[],ros_connected=False)
    if not layout:
        layout.update(ros_api('/api/layout')['nodes'])
    data = {r['id']:r for r in rest.get('tables',[])}
    visits = {v['id']:v for v in rest.get('visits',[])}
    by_visit = {}
    for t in tables:
        raw = data.get(t['table_id'],{})
        t['ros_state'] = raw.get('state')
        t['occupancy'] = raw.get('occupancy') if raw.get('occ_state') != 'unknown' else None
        t['seat_wait'] = raw.get('seat_wait',False)
        if t['visit'] and raw.get('visit'):
            by_visit[raw['visit']] = t['visit_id']
            seated = visits.get(raw['visit'],{}).get('seated')
            if seated:
                t['visit']['seated_at'] = stamp(seated)
    cur.execute("SELECT operation_result FROM web_request WHERE operation='order' AND operation_result IS NOT NULL")
    import json
    links = [json.loads(row['operation_result']) for row in cur.fetchall()]
    unresolved = state.get('unconfirmed_orders', ())
    by_order = {r['ros_order_id']: r['web_order_id'] for r in links
                if r.get('session') == state.get('session') and 'ros_order_id' in r
                and r['web_order_id'] not in unresolved}
    for order in orders:
        order['ros_order_id'] = next((rid for rid,oid in by_order.items() if oid==order['order_id']),None)
    tasks = []
    for j in f.get('tasks',[]):
        if j['state'] in ('DONE','CANCELED','FAILED'):
            continue
        kind = j['type']
        created = stamp(ts-j['age'])
        status = 'ON_HOLD' if j['state']=='SUSPENDED' else ('COOK_TASK' if kind=='COOK' else kind+('_REQ' if j['robot'] else '_PENDING'))
        tasks.append(dict(task_id=j['id'],task_type=kind,state=status,robot_id=j['robot'] or None,
            visit_id=by_visit.get(j['visit']),order_id=by_order.get(j['order']),table_id=j['table'] or None,
            party_size=visits.get(j['visit'],{}).get('party'),pickup=('FRY' if j['menu']=='FRIED' else 'WOK') if j['menu'] else None,
            created_at=created,assigned_at=created if j['robot'] else None,finished_at=None,robot_states=[],ros_state=j['state']))
    bots, alarms = [], []
    def alarm(source, code, message, level='ERROR', at=ts, key=None):
        alarms.append(dict(alarm_id=f"{rest.get('run_id')}-{key or source}-{code}",level=level,source=source,
            code=code,message=message,occurred_at=stamp(at or ts),acked=False,incident=None))
    for oid in sorted(unresolved):
        alarm('SYSTEM', 'ORDER_UNCONFIRMED',
              f'주문 {oid}의 ROS 상태를 확인할 수 없습니다. 마지막 DB 상태를 표시합니다.', 'WARN', key=f'order-{oid}')
    for r in f.get('robots',[]):
        rid=r['id']
        raw=r['state']
        status=raw if raw in ('IDLE','E_STOP','TO_ENTRANCE','GUIDING','PAUSED','ARRIVED','RETURNING','CHARGING','TO_PICKUP','QUEUED','DOCKED','SERVING') else 'IDLE'
        status = {'TO_START':'TO_ENTRANCE','SUSPENDED':'PAUSED','MOVING':'MOVING','TO_TABLE':'COLLECTING',
                  'TO_DISH_RETURN':'COLLECTING','COLLECTING':'COLLECTING','RETURNING_DISHES':'COLLECTING',
                  'LOADING':'DOCKED','UNLOADING':'ARRIVED'}.get(raw,status)
        if r['paused']: status='PAUSED'
        if not r['online']: alarm(rid,'OFFLINE','상태 수신 지연')
        elif r['error']: alarm(rid,r['error'],r['error'])
        elif r['battery']<20: alarm(rid,'LOW_BATTERY','배터리 부족','WARN')
        prev=last_positions.get(rid)
        speed=max(0,(r['dist']-prev[1])/(ts-prev[0])) if prev and ts>prev[0] else 0
        bots.append(dict(type='AMR',robot_id=rid,state=status,ros_state=raw,hold_state=None,task_id=r.get('task') or None,
            last_seen_at=stamp(ts if r['online'] else 0),pose={k:r[k] for k in ('x','y','yaw')},
            battery_pct=r['battery'],is_charging=r['charging'],speed=round(speed,2),
            path=[layout[k] for k in r['route'] if k in layout]))
    cooking=f.get('cooking',{})
    for rid,a in cooking.get('arms',{}).items():
        fry=rid=='cook_arm_a'
        j=next((job for job in cooking['jobs'] if (job['menu']=='FRIED')==fry),None)
        if a.get('offline') or a.get('error') not in (None,'','NO_ERROR'):
            alarm(rid,a.get('error') or 'OFFLINE',a.get('ko') or '장비 상태 확인')
        steps = ['PICK_CHICKEN','FRYING','WAIT_TIMER','LIFT_AND_DRAIN','ON_HANDOFF'] if fry else ['PICK_INGREDIENTS','STIR_FRYING','PLATING','ON_HANDOFF']
        cook=None
        if j:
            cook=dict(order_id=by_order.get(j['order'],str(j['order'])),name='치킨' if fry else '볶음밥',
                      qty=1,step=(steps.index(a['state'])+1 if a['state'] in steps else 0),steps=len(steps),remaining_sec=-1,phase=j['step'])
        bots.append(dict(type='ARM',robot_id=rid,cook_type='FRY' if fry else 'WOK',state=a['state'],
                         hold_state=None,task_id=j['task'] if j else None,last_seen_at=stamp(0 if a.get('offline') else ts),cook=cook))
    for incident in rest.get('incidents',[]):
        if not incident.get('resolved'):
            alarm(incident.get('robot') or 'SYSTEM',incident.get('reason','INCIDENT'),incident.get('note') or incident.get('reason','알람'),at=incident.get('t'))
    for j in tasks:
        if j['state']=='ON_HOLD': alarm(j['task_id'],'ON_HOLD','임무 중단')
    if alarms:
        cur.execute("SELECT operation_result->>'$.alarm_id' AS id FROM web_request WHERE operation='ack'")
        seen={r['id'] for r in cur.fetchall()}
        for item in alarms: item['acked']=item['alarm_id'] in seen
    return dict(all_stopped=f.get('all_stopped',False),robots=bots,tasks=tasks,alarms=alarms,ros_connected=True,slots=cooking.get('slots',{}),run_id=rest.get('run_id'))
