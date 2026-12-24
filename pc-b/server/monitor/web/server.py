import json, time, threading, os, urllib.request as req, socket
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
cache={}
def poll(key,url,delay):
 while True:
  start=time.time()
  try:
   if key=='Lenovo':
    with socket.socket(socket.AF_UNIX) as s:
     s.settimeout(1)
     s.connect('/metrics/lenovo.sock')
     with s.makefile('rb') as f:raw=f.read(5000000)
   else:
    with req.urlopen('http://127.0.0.1:'+url,timeout=2) as r:
     raw=r.read(5000000)
   if key in ['C920','LKZC','Lenovo']:
    assert raw.startswith(b'\xff\xd8') and raw.endswith(b'\xff\xd9')
    data=raw
   else:
    d=json.loads(raw)
    if key=='hardware':
     data={k:d.get(k) for k in ('devices','ros','control','monitoring')}
     assert data['ros']['domain']==73
    elif key=='ros':
     f,t=d['fms'],d['rest']
     data=dict(robots=f['robots'],arms=f['cooking']['arms'],jobs=f['cooking']['jobs'],tasks=f['tasks'][-20:],orders=t['orders'],tables=t['tables'],stop=f['all_stopped'],clock=f['now'])
    else: data=bool(d.get('ok'))
   cache[key]=(time.time(),data,'')
  except Exception as e: cache[key]=(0,None,type(e).__name__)
  time.sleep(max(.1,delay-time.time()+start))
def state():
 now=time.time()
 try:
  p=Path('/metrics/status.json')
  m=json.loads(p.read_text()) if now-p.stat().st_mtime<20 else {}
 except Exception: m={}
 out={'time':now,'docker':m}
 for k in ['hardware','api','ros','C920','LKZC','Lenovo']:
  ts,v,err=cache.get(k,(0,None,'starting'))
  out[k]=dict(ok=now-ts<5 and v is not False,error=err,data=v if k in ['hardware','api','ros'] and now-ts<5 else None)
 try:
  f=Path('/metrics/duplicates73')
  if now-f.stat().st_mtime<30:out['duplicates73']=[x.split(': ',1)[1] for x in f.read_text().splitlines() if x.startswith('DUPLICATE ID: ')]
 except OSError:pass
 hw=out['hardware']
 v=hw.get('data') or {}
 ros=v.get('ros',{})
 ch=ros.get('channels',{})
 elapsed=max(0,now-cache.get('hardware',(0,))[0])
 dev={x['name']:x for x in v.get('devices',[]) if x['age']+elapsed<3}
 rows=[]
 # [수정 2026-12-24] pinky1 사용 불가(사용자 지시): 늘 보이는 목록에서 뺌
 for k in dict.fromkeys(['cook_arm_a','cook_arm_b','pinky2','pinky3',*dev]):
  x=dev.get(k)
  j=ros.get('joints',{}).get(k)
  text='미수신' if not x else f"{x['state']} · {x['age']+elapsed:.1f}초 전 {x.get('job','')} {x.get('task','')} {x.get('error','')}"
  if x and 'battery' in x:text+=f" · 위치 ({x['x']}, {x['y']}) · 배터리 {x['battery']}%"
  if k.startswith('cook_arm'):
   text+=' · 관절 '+(', '.join(map(str,j['deg']))+'°' if j and j['age']+elapsed<3 else '미수신')
  if k in out.get('duplicates73',[]):text+=' · ID 중복 감지'
  if ch.get(k,0)>1:text+=' · 액션 발행자 중복'
  rows.append(dict(name=k,text=text,live=bool(x),warn=not x or bool(x.get('error')) or '중복' in text or '미수신' in text))
 out['equipment']=dict(rows=rows,summary=('관측기 연결 실패' if not hw['ok'] else f"상태 수신 {len(dev)}대 · FMS 발행자 {ch.get('fms','?')} · 실물 관제 "+('연결' if v.get('control') else '연결 · 조회 전용' if v.get('monitoring') else '미연결'))+(' · 중복 검사 대기' if 'duplicates73' not in out else ''))
 return json.dumps(out,ensure_ascii=False).encode()
class Handler(BaseHTTPRequestHandler):
 def log_message(self,*a): pass
 def do_GET(self):
  if self.client_address[0] not in ['127.0.0.1',os.environ.get('PC_A_IP'),os.environ['PC_B_IP']] or self.headers.get('Host') not in ['127.0.0.1:8787','localhost:8787',os.environ['PC_B_IP']+':8787'] or self.headers.get('Sec-Fetch-Site')=='cross-site':
   return self.send_error(403)
  path=self.path.split('?')[0]
  if path=='/': body,mime=Path('index.html').read_bytes(),'text/html; charset=utf-8'
  elif path=='/equipment': body,mime=json.dumps(json.loads(state())['equipment']).encode(),'application/json'
  elif path=='/state': body,mime=state(),'application/json'
  elif path in ['/C920','/LKZC','/Lenovo']:
   ts,body,_=cache.get(path[1:],(0,None,''))
   if not body or time.time()-ts>4:return self.send_error(503)
   mime='image/jpeg'
  else:return self.send_error(404)
  self.send_response(200)
  if path=='/equipment' and self.headers.get('Origin') in ('http://127.0.0.1:5173','http://localhost:5173'):
   self.send_header('Access-Control-Allow-Origin',self.headers['Origin'])
  self.send_header('Cache-Control','no-store')
  self.send_header('Content-Security-Policy',"default-src 'self'; img-src 'self' blob: data:; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'")
  self.send_header('Content-Type',mime)
  self.send_header('Content-Length',str(len(body)))
  self.end_headers()
  self.wfile.write(body)
for args in [('hardware','8181/status',1),('ros','8080/api/state',1),('api','8000/health',4),('C920','5174/preview/C920',.5),('LKZC','5174/preview/LKZC',.5),('Lenovo','',.5)]:
 threading.Thread(target=poll,args=args,daemon=True).start()
def serve(ip):
 while True:
  try:ThreadingHTTPServer((ip,8787),Handler).serve_forever()
  except OSError:time.sleep(4)
threading.Thread(target=serve,args=(os.environ['PC_B_IP'],),daemon=True).start()
serve('127.0.0.1')
