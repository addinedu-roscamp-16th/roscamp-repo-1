#!/bin/bash
set -e
cd "$HOME/FryBot"
source ros-docker/host-env.bash 73
echo 'ROS 73 | 10초간 발행자와 실제 상태 수신 대조 (제어 명령 없음)'
rc=0
timeout 18 status73/build/status73 || rc=$?
python3 - <<'PY'
import json, urllib.request
from http.client import HTTPException
def read(port,path):
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}/{path}',timeout=3) as res:
            return json.load(res)
    except (OSError, ValueError, HTTPException) as e:
        print(port, '조회 실패', e)
        return {}
s=read(8181,'status')
if s:
    print('8181 devices',s.get('devices'),'control',s.get('control'))
    print('8181 ROS',s.get('ros'))
    print('Pinky IDs', [d['name'] for d in s.get('devices',[]) if d['kind']=='robot'])
state=read(8180,'api/state')
if state:
    run=(state.get('rest') or {}).get('run_id') or ''
    print('8180 run_id',run,'world',bool(state.get('world')),'hardware73',run.startswith('hardware73_') and not state.get('world'))
PY
exit "$rc"
