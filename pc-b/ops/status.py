"""Read-only checks on PC B. REAL readiness is independent of SIM health."""
import json
import socket
import sys
from urllib.request import urlopen

def get(path):
    with urlopen('http://127.0.0.1:' + path,timeout=4) as reply:
        return json.load(reply)

def check():
    with socket.socket() as sock:
        sock.settimeout(1)
        off = sock.connect_ex(('127.0.0.1',8095)) != 0
    with urlopen('http://127.0.0.1:5173/admin',timeout=4) as r:
        admin = r.status == 200 and b'id="root"' in r.read()
    api = get('5173/api/health')
    ui = get('5173/api/admin/overview')
    sim = get('8080/api/state')
    robots = sim['fms']['robots']
    sim_ok = (admin and off and api['ok'] and api['schema_version']==4
              and ui['data_source']=='SIM' and ui['ros_connected']
              and ui['run_id']==sim['rest']['run_id'] and bool(sim['world'])
              and len(robots)==3 and all(r['online'] and not r['error'] for r in robots))
    print('SIM',sim_ok,ui['run_id'],'admin',admin,'DB',api['schema_version'],'8095 off',off)
    hw = get('8181/status')
    ros = hw['ros']
    # [수정 2026-12-24] pinky1 사용 불가(사용자 지시): 실물 점검에서 뺌
    missing = sorted({'pinky2','pinky3'} -
                     {d['name'] for d in hw['devices'] if d['kind']=='robot' and d['age']<3 and not d.get('error')})
    fms = ros['channels'].get('fms',0)
    print('REAL',ros['domain'],'missing or faulted',missing,'FMS publishers',fms,'monitoring',hw.get('monitoring'), 'control',hw['control'])
    if not sim_ok:
        return 1
    return 0 if ros['domain']==73 and not missing and fms==1 and hw['control'] else 2

if __name__=='__main__':
    sys.exit(check())
