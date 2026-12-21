from localdb import *
import subprocess,os,time,json,secrets,urllib.request as req,urllib.error
name='check'+secrets.token_hex(6)
pw=secrets.token_hex(20)
def api(path,data=None):
 r=req.Request('http://127.0.0.1:18024'+path, None if data is None else json.dumps(data).encode(),{'Content-Type':'application/json'})
 with req.urlopen(r,timeout=5) as resp:return json.load(resp)
with db() as c,c.cursor() as q:
 q.execute('CREATE DATABASE '+name+' CHARACTER SET utf8mb4')
 proc=None
 try:
  for sql in (base/'db/guide/schema.sql').read_text().split(';')[1:]:
   if sql.strip():q.execute(sql.replace('frybot_db',name))
  q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(name,pw))
  q.execute(f"GRANT SELECT,INSERT,UPDATE,DELETE ON {name}.* TO '{name}'@'%'")
  proc=subprocess.Popen([os.path.abspath('checkenv/bin/uvicorn'),'main:app','--port','18024','--log-level','error'],cwd=base/'api',env=dict(os.environ,DB_HOST='127.0.0.1',DB_USER=name,DB_PASSWORD=pw,DB_NAME=name,FRYBOT_SCHEMA='guide',FRYBOT_ROS_WEB_URL=''))
  for i in range(50):
   try:api('/health');break
   except urllib.error.URLError:time.sleep(.1)
  assert proc.poll() is None
  v=api('/api/visits',dict(party_size=2,request_key='v'));print(v)
  assert api('/api/tables')[0]['status']=='ASSIGNED'
  o=dict(request_key='order1',visit_id=v['visit_id'],table_id=1,items=[dict(menu_id=1,qty=2),dict(menu_id=2,qty=1)])
  try:api('/api/orders',o);raise AssertionError
  except urllib.error.HTTPError as e:assert e.code==409
  q.execute("UPDATE visit SET status='IN_USE' WHERE visit_id=1")
  q.execute("UPDATE dining_table SET status='OCCUPIED' WHERE table_id=1")
  a=api('/api/orders',o);assert a==api('/api/orders',o)
  q.execute('SELECT SUM(subtotal) FROM order_item');assert q.fetchone()[0]==45000
  assert api('/orders/1')['food_count']==3
  assert api('/api/visits/1/status')['orders'][0]['items'][0]['qty']==2
  assert api('/voice/command',dict(intent='order',menu=['chicken'],qty=2,table_id=1))['accepted']
  assert len(api('/api/admin/overview')['orders'])==2
  print('PASS')
 finally:
  if proc:proc.terminate();proc.wait()
  q.execute('DROP DATABASE '+name)
  q.execute(f"DROP USER IF EXISTS '{name}'@'%'")
